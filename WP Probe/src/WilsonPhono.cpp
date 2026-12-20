// The Wilson Phono Preamp Mark 1 - MPC insert effect by Belaire Electronics (MPC Sample: Knob FX / Input FX)
//
// A component-level model of the corrected two-stage NE5532 moving-magnet phono stage
// (see Docs/corrected_schematic.svg in the desktop project), running at 2x the host rate.
//
// Signal flow, per channel:
//   in -> 2x upsample -> [cartridge 500 mH into 47k || LOAD]
//      -> U1A first stage: PHONO = RIAA 3180/318 us + 75 us pole, COLOR = flat, same level
//      -> U1B gain stage (GAIN 30..50 dB, 40 dB = unity) -> U2A 15 Hz subsonic (SUBSONIC)
//      -> op-amp rail clipping after every stage -> output coupling
//      -> OUTPUT trim -> warm ceiling (v1.3, anti-aliased) -> 2x downsample -> peak guard
//      -> MONO sum -> out
//
// Parameters (order and ids are permanent - append new ones at the end):
//   0 Output    output trim, -24..+24 dB (v1.3; was +12), into a warm ceiling: untouched below -4 dBFS, never above -0.2 dBFS
//               (parameter 0: the MPC nudges it on load; harmless)
//   1 Gain      circuit gain 30/35/40/45/50 dB in the first third of the turn; 40 dB = unity at 1 kHz
//   2 Load      cartridge loading Ideal, 47..330 pF, in the first third of the turn
//   3 Mode      Color = flat, Phono = RIAA playback; flips to Phono after a small turn (10 %)
//   4 Subsonic  15 Hz 12 dB/oct high-pass; on after a small turn (10 %)
//   5 Mono      sums left and right; on after a small turn (10 %)
//
// MPC Sample knobs:  K1 Gain, K2 Load, K3 Output   |  SHIFT: K1 Mode, K2 Subsonic, K3 Mono

#include "mpc_plugin.h"
#include "phono_dsp.h"
#include "qol_probe.h"
#include <cstdio>

#include <cmath>
#include <string>

namespace {

enum ParamIndex
{
    kOutput = 0,
    kGain,
    kLoad,
    kMode,
    kSubsonic,
    kMono,
    kNumParams
};

constexpr int kMaxChannels = 2;

// Knob layout (v1.1): the stepped knobs use only the first third of the turn, so each step
// is a short turn; past that the knob stays on the last step. Switches flip at 10 %.
constexpr int   kGainSteps = 5;
constexpr int   kLoadSteps = 6;
constexpr float kStepSpan  = 1.0f / 3.0f;
constexpr float kSwitchAt  = 0.10f;
constexpr float kOff = 0.0f, kOn = 0.25f;   // switch positions used by the built-in programs

inline int stepOf(float pos, int steps)
{
    const int k = (int)(pos / (kStepSpan / (float)steps));
    return k < 0 ? 0 : (k >= steps ? steps - 1 : k);
}
inline float stepCentre(int step, int steps) { return ((float)step + 0.5f) * kStepSpan / (float)steps; }
inline bool  isOn(float pos) { return pos >= kSwitchAt; }

struct Smoother
{
    float value = 0.0f;
    float rate = 0.002f;
    void snap(float v) { value = v; }
    float next(float target) { value += rate * (target - value); return value; }
};

} // namespace

class WilsonPhono : public mpc::Plugin
{
public:
    WilsonPhono() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam("output", "Output", -24.0f, 24.0f, 0.0f, "dB", 1));
        // v1.1: Gain and Load step within the first third of the knob's turn, and the three
        // switches flip after a small turn (10 %). They are plain 0..1 knobs to the host; the
        // plugin turns the position into a step (see stepOf / isOn) and shows the step's text.
        // New ids, so projects saved with v1.0 load these at their defaults instead of odd values.
        addParam(mpc::floatParam("gain_k", "Gain", 0.0f, 1.0f, stepCentre(2, kGainSteps), "", 3));
        addParam(mpc::floatParam("load_k", "Load", 0.0f, 1.0f, stepCentre(0, kLoadSteps), "", 3));
        addParam(mpc::floatParam("mode_k", "Mode", 0.0f, 1.0f, 0.0f, "", 3));
        addParam(mpc::floatParam("subsonic_k", "Subsonic", 0.0f, 1.0f, 0.0f, "", 3));
        addParam(mpc::floatParam("mono_k", "Mono", 0.0f, 1.0f, 0.0f, "", 3));

        //            Output  Gain                       Load                       Mode  Sub   Mono
        addProgram("Color",      {  0.0f, stepCentre(2, kGainSteps), stepCentre(0, kLoadSteps), kOff, kOff, kOff });
        addProgram("Color Warm", { -5.0f, stepCentre(3, kGainSteps), stepCentre(4, kLoadSteps), kOff, kOff, kOff });
        addProgram("Color Hot",  {-10.0f, stepCentre(4, kGainSteps), stepCentre(5, kLoadSteps), kOff, kOn,  kOff });
        addProgram("Phono Flat", {  0.0f, stepCentre(2, kGainSteps), stepCentre(0, kLoadSteps), kOn,  kOn,  kOff });
        addProgram("Phono Mono", {  0.0f, stepCentre(2, kGainSteps), stepCentre(2, kLoadSteps), kOn,  kOn,  kOn  });
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        for (auto& c : circuit_) { c.setSettings(readSettings()); c.prepare(2.0 * sampleRate); }
        for (auto& o : os_) o.prepare();
        reset();
    }

    void reset() override
    {
        for (auto& c : circuit_) { c.setSettings(readSettings()); c.reset(); }
        for (auto& o : os_) o.reset();
        for (auto& c : ceiling_) c.reset();
        output_.snap(dbToGain(get(kOutput)));
        mono_.snap(isOn(get(kMono)) ? 1.0f : 0.0f);
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int n = ctx.numFrames;
        const int numOut = mpc::clamp(ctx.numOutputs, 0, kMaxChannels);
        if (numOut <= 0) return;

        const huss::Settings s = readSettings();
        for (auto& c : circuit_) c.setSettings(s);
        const float targetOut = dbToGain(get(kOutput));
        const float targetMono = isOn(get(kMono)) ? 1.0f : 0.0f;

        for (int i = 0; i < n; ++i)
        {
            const float g = output_.next(targetOut);
            float y[kMaxChannels] = { 0.0f, 0.0f };
            for (int ch = 0; ch < numOut; ++ch)
            {
                // read before writing: inputs and outputs are usually the same buffer
                const int inCh = ctx.numInputs > ch ? ch : ctx.numInputs - 1;
                const float x = (ctx.inputs != nullptr && inCh >= 0 && ctx.inputs[inCh] != nullptr) ? ctx.inputs[inCh][i] : 0.0f;
                float u0, u1;
                os_[ch].upsample(x, u0, u1);
                // output trim and the warm ceiling run oversampled, so the rounding adds no aliasing
                const float v0 = ceiling_[ch].process((float)circuit_[ch].process((double)u0) * g);
                const float v1 = ceiling_[ch].process((float)circuit_[ch].process((double)u1) * g);
                y[ch] = huss::peakGuard(os_[ch].downsample(v0, v1));
            }
            const float m = mono_.next(targetMono);
            if (numOut == 2 && m > 0.0f)
            {
                const float sum = 0.5f * (y[0] + y[1]);
                y[0] += (sum - y[0]) * m;
                y[1] += (sum - y[1]) * m;
            }
            for (int ch = 0; ch < numOut; ++ch) ctx.outputs[ch][i] = y[ch];
        }
    }

    void parameterChanged(int index, float plainValue) override
    {
        (void)index; (void)plainValue;   // everything is read per block; nothing to do here (parameter 0 safe)
    }

    // value text: the step or switch state the knob position selects, drawn with plain ASCII
    // (the MPC Sample's screen font has no other characters; anything else shows as dots).
    //   steps:    "40 [--#--]"   the # moves along, like the stock source selector
    //   switches: "[#-] Off"     / "[-#] On", like the stock two-position controls
    bool formatValue(int index, float plainValue, std::string& out) override
    {
        // QOL probe: K3 and the three SHIFT knobs show SampQOL values (read-only) instead
        if (index == kOutput || index == kMode || index == kSubsonic || index == kMono)
        {
            const qolprobe::Probe& q = qolprobe::get();
            char b[40];
            if (q.state != qolprobe::kOk && index == kOutput)
            {
                std::snprintf(b, sizeof b, "%s %+.1f", q.state == qolprobe::kNone ? "noQOL" : "QOL?", (double)plainValue);
                out = b; return true;
            }
            if (q.state == qolprobe::kOk) switch (index)
            {
                case kOutput:   std::snprintf(b, sizeof b, "o%d e%d %08X", q.fnOpen(), q.fnEditing(), q.u32(0x694)); break;
                case kMode:     std::snprintf(b, sizeof b, "%08X %08X", q.u32(0x680), q.u32(0x684)); break;
                case kSubsonic: std::snprintf(b, sizeof b, "%016llX", (unsigned long long)q.u64(0x688)); break;
                default:        std::snprintf(b, sizeof b, "%08X s%d", q.u32(0x690), q.fnSlot()); break;
            }
            if (q.state == qolprobe::kOk) { out = b; return true; }
        }
        static const char* kGainNum[kGainSteps] = { "30", "35", "40", "45", "50" };
        static const char* kLoadNum[kLoadSteps] = { "ID", "47", "100", "150", "220", "330" };
        auto segs = [](int lit, int n) {
            std::string r = "[";
            for (int i = 0; i < n; ++i) r += (i == lit ? '#' : '-');
            return r + "]";
        };
        const bool on = isOn(plainValue);
        switch (index)
        {
            case kGain: { const int k = stepOf(plainValue, kGainSteps); out = std::string(kGainNum[k]) + " " + segs(k, kGainSteps); return true; }
            case kLoad: { const int k = stepOf(plainValue, kLoadSteps); out = std::string(kLoadNum[k]) + " " + segs(k, kLoadSteps); return true; }
            case kMode:     out = on ? "[-#] Phono" : "[#-] Color"; return true;
            case kSubsonic:
            case kMono:     out = on ? "[-#] On" : "[#-] Off";      return true;
            default:        return false;
        }
    }

private:
    huss::Settings readSettings() const
    {
        huss::Settings s;
        s.gainIndex = stepOf(get(kGain), kGainSteps);
        s.loadIndex = stepOf(get(kLoad), kLoadSteps);
        s.phono = isOn(get(kMode));
        s.subsonic = isOn(get(kSubsonic));
        return s;
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name = "Wilson Phono QOL Probe";
        info.vendor = "Belaire Electronics";
        info.uniqueId = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);
        info.version = 10;
        info.isInstrument = false;
        info.numInputs = 2;
        info.numOutputs = 2;
        info.latencySamples = huss::Halfband2x::latencyBase();   // 63 samples (1.4 ms) from the oversampler
        info.tailSamples = 4410;                                  // subsonic/coupling filters ring briefly
        return info;
    }

    static constexpr char kUid[5] = "H1CP";
    static float dbToGain(float dB) { return std::pow(10.0f, dB / 20.0f); }

    huss::PhonoChannel circuit_[kMaxChannels];
    huss::Halfband2x os_[kMaxChannels];
    huss::OutputCeiling ceiling_[kMaxChannels];
    Smoother output_, mono_;
};

MPC_PLUGIN_ENTRY(WilsonPhono)
