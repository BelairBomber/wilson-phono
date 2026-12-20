// phono_dsp.h - Wilson Phono circuit model, MPC edition.
//
// SPDX-License-Identifier: MIT
//
// Same corrected NE5532 MM stage as the desktop plugin (component names match
// Docs/corrected_schematic.svg), trimmed for the MPC's ARM CPUs:
//   * runs at 2x the host rate (88.2 kHz) through a linear-phase halfband FIR
//   * the 75 us pole uses a biquad fitted offline for 88.2 kHz (error < 0.0001 dB)
//   * two first stages, crossfaded by MODE:
//       PHONO  U1A with the RIAA network (3180 / 318 us) + R6/C5 75 us pole
//       COLOR  U1A with a plain feedback resistor: same level and the same op-amp
//              headroom at 1 kHz, but flat, for audio that is already equalised
//              (phone playback, streams, files)
//
// Signal chain per channel (at 2x):
//   cartridge/load (LOAD) -> C1/R1 coupling -> U1A (PHONO or COLOR) -> clip
//   -> U1B gain stage (GAIN) -> clip -> U2A 15 Hz Sallen-Key (SUBSONIC) -> clip
//   -> R11/C9 output coupling
//
// No allocation, locks or I/O anywhere below: everything is fixed-size.

#pragma once
#include <cmath>
#include <algorithm>

namespace huss {

constexpr double kPi = 3.14159265358979323846;

struct Components
{
    static constexpr double R1 = 47.0e3, C1 = 47.0e-6;
    static constexpr double R3 = 31.8e3, C3 = 100.0e-9, R4 = 3.16e3, R5 = 383.0, C4 = 470.0e-6;
    static constexpr double R6 = 7.50e3, C5 = 10.0e-9;
    static constexpr double R8 = 1.00e3, C6 = 220.0e-6;
    static constexpr double C7 = 220.0e-9, C8 = 220.0e-9, R9 = 34.0e3, R10 = 68.1e3;
    static constexpr double R11 = 100.0, C9 = 22.0e-6, R12 = 100.0e3, Rext = 47.0e3;
    static constexpr double Lcart = 0.50, Rcart = 600.0, Rload = 47.0e3;
    static constexpr double railV = 13.5;
    static constexpr double inputVoltsPerUnit = 0.050, outputVoltsPerUnit = 5.0;
};
static constexpr double kGainR7[5] = { 2.37e3, 4.99e3, 9.76e3, 18.2e3, 33.2e3 };      // 30..50 dB
static constexpr double kLoadC[6]  = { 0.0, 47e-12, 100e-12, 150e-12, 220e-12, 330e-12 };

struct Biquad
{
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    inline double process(double x)
    {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void reset() { z1 = z2 = 0; }
    void setAnalog(double n0, double n1, double n2, double d0, double d1, double d2, double fs, double prewarpHz = 0)
    {
        double K = 2.0 * fs;
        if (prewarpHz > 0 && prewarpHz < 0.45 * fs) { const double w = 2 * kPi * prewarpHz; K = w / std::tan(w / (2 * fs)); }
        const double K2 = K * K;
        const double A0 = d0 + d1 * K + d2 * K2;
        b0 = (n0 + n1 * K + n2 * K2) / A0; b1 = (2 * n0 - 2 * n2 * K2) / A0; b2 = (n0 - n1 * K + n2 * K2) / A0;
        a1 = (2 * d0 - 2 * d2 * K2) / A0;  a2 = (d0 - d1 * K + d2 * K2) / A0;
    }
    // 1 / (1 + s tau): fitted biquad at 88.2 kHz, otherwise a matched pole with the
    // magnitude exact at DC and Nyquist.
    void set75us(double tau, double fs)
    {
        if (std::fabs(fs - 88200.0) < 0.5 && std::fabs(tau - 75e-6) < 1e-9)
        {   // least-squares + minimax fit, poles 0.201 / 0.860, zeros 0.311 / 0.045 (all inside)
            b0 = 0.12290708398715947; b1 = 0.043856472966231366; b2 = 0.0017375377881805162;
            a1 = -0.65869189923642391; a2 = -0.17280676591808058;
            return;
        }
        const double p = std::exp(-1.0 / (tau * fs));
        const double hN = 1.0 / std::sqrt(1.0 + std::pow(kPi * fs * tau, 2.0));
        b0 = 0.5 * ((1 - p) + hN * (1 + p)); b1 = 0.5 * ((1 - p) - hN * (1 + p)); b2 = 0; a1 = -p; a2 = 0;
    }
    double magnitude(double f, double fs) const
    {
        const double w = 2 * kPi * f / fs;
        const double cr = std::cos(w), ci = -std::sin(w), c2r = std::cos(2 * w), c2i = -std::sin(2 * w);
        const double nr = b0 + b1 * cr + b2 * c2r, ni = b1 * ci + b2 * c2i;
        const double dr = 1 + a1 * cr + a2 * c2r, di = a1 * ci + a2 * c2i;
        return std::sqrt((nr * nr + ni * ni) / (dr * dr + di * di));
    }
};

// NE5532 rail model: linear below 90 % of the rail, tanh knee above, never past the rail.
inline double opampSaturate(double v)
{
    constexpr double rail = Components::railV, knee = 0.9 * rail;
    const double a = std::fabs(v);
    if (a <= knee) return v;
    const double y = knee + (rail - knee) * std::tanh((a - knee) / (rail - knee));
    return v < 0 ? -y : y;
}

// Output ceiling (v1.3): leaves the signal alone up to -4 dBFS, then rounds the peaks off
// smoothly (the same tanh knee as the op-amp rails) so pushing Output gives a warm, rounded
// loudness instead of the MPC's hard clip at 0 dBFS. Two parts:
//   OutputCeiling - runs at the 2x rate with first-order antiderivative anti-aliasing (ADAA),
//                   so hard pushing on bright material does not fold harsh tones back down.
//                   Peaks approach -1.5 dBFS.
//   peakGuard     - at the host rate after the downsampler: catches the downsampler's small
//                   overshoot (up to ~1 dB on squared-off waves). Untouched below -1 dBFS,
//                   never above -0.2 dBFS.
namespace ceiling_detail
{
    inline double knee(double v, double k, double c)
    {
        const double a = std::fabs(v);
        if (a <= k) return v;
        const double y = k + (c - k) * std::tanh((a - k) / (c - k));
        return v < 0 ? -y : y;
    }
    inline double logCosh(double z)   // ln(cosh z) for z >= 0, without overflow
    {
        return z + std::log1p(std::exp(-2.0 * z)) - 0.69314718055994531;
    }
    // antiderivative of knee(): even, continuous, exact
    inline double kneeIntegral(double v, double k, double c)
    {
        const double a = std::fabs(v);
        if (a <= k) return 0.5 * a * a;
        const double w = c - k;
        return 0.5 * k * k + k * (a - k) + w * w * logCosh((a - k) / w);
    }
}

struct OutputCeiling
{
    static constexpr double kKnee = 0.63095734448019325;   // -4 dBFS
    static constexpr double kCeil = 0.84139514164519513;   // -1.5 dBFS

    void reset() { prev = 0.0; prevF = 0.0; }

    float process(float in)
    {
        using namespace ceiling_detail;
        const double x = in;
        const double F = kneeIntegral(x, kKnee, kCeil);
        const double dx = x - prev;
        double y;
        if (std::fabs(dx) > 1e-6)
            y = (F - prevF) / dx;
        else
            y = knee(0.5 * (x + prev), kKnee, kCeil);
        prev = x; prevF = F;
        return (float)y;
    }

    double prev = 0.0, prevF = 0.0;
};

inline float peakGuard(float v)
{
    return (float)ceiling_detail::knee(v, 0.89125093813374556 /* -1 dBFS */, 0.97723722095581067 /* -0.2 dBFS */);
}

struct Settings
{
    int gainIndex = 2;      // 30..50 dB
    int loadIndex = 0;      // Ideal, 47..330 pF
    bool phono = false;     // false = COLOR (flat), true = PHONO (RIAA)
    bool subsonic = false;
};

class PhonoChannel
{
public:
    void prepare(double fsOversampled)
    {
        fs = fsOversampled;
        using C = Components;
        inputHP.setAnalog(0, C::R1 * C::C1, 0, 1, C::R1 * C::C1, 0, fs);
        const double T1 = C::R3 * C::C3, Tg = C::R5 * C::C4;
        stage1Riaa.setAnalog(1.0, Tg + T1 + C::C4 * (C::R3 + C::R4), Tg * T1 + C::C4 * C::R4 * T1,
                             1.0, Tg + T1, Tg * T1, fs);
        rc75.set75us(C::R6 * C::C5, fs);
        // COLOR feedback resistor: same 1 kHz level as PHONO stage 1 + 75 us pole
        {
            const double w = 2 * kPi * 1000.0, s2 = -w * w;
            const double nr = 1.0 + s2 * (Tg * T1 + C::C4 * C::R4 * T1), ni = w * (Tg + T1 + C::C4 * (C::R3 + C::R4));
            const double dr = 1.0 + s2 * Tg * T1, di = w * (Tg + T1);
            const double g1 = std::sqrt((nr * nr + ni * ni) / (dr * dr + di * di));
            const double g75 = 1.0 / std::sqrt(1.0 + std::pow(w * C::R6 * C::C5, 2.0));
            const double Rf = (g1 * g75 - 1.0) * C::R5;
            stage1Color.setAnalog(1, C::C4 * (C::R5 + Rf), 0, 1, C::C4 * C::R5, 0, fs);
        }
        const double w0 = 1.0 / std::sqrt(C::R9 * C::R10 * C::C7 * C::C8);
        const double Q = std::sqrt(C::R9 * C::R10 * C::C7 * C::C8) / (C::R9 * (C::C7 + C::C8));
        subsonicHP.setAnalog(0, 0, 1, w0 * w0, w0 / Q, 1, fs);
        const double Rl = C::R12 * C::Rext / (C::R12 + C::Rext);
        const double Tout = C::C9 * (C::R11 + Rl);
        outputHP.setAnalog(0, Tout, 0, 1, Tout, 0, fs);
        outputScale = Rl / (C::R11 + Rl);
        currentR7 = targetR7 = kGainR7[settings.gainIndex];
        updateStage2();
        setCartridge(cartNow, settings.loadIndex);
        cartFade = 1.0;
        phonoMix = settings.phono ? 1.0 : 0.0;
        subsonicMix = settings.subsonic ? 1.0 : 0.0;
        fadeStep = 1.0 / (0.010 * fs);
        glideK = std::exp(-16.0 / (0.015 * fs));
        reset();
    }

    void reset()
    {
        inputHP.reset(); stage1Riaa.reset(); rc75.reset(); stage1Color.reset(); stage2.reset();
        subsonicHP.reset(); outputHP.reset(); cartNow.reset(); cartOld.reset();
    }

    void setSettings(const Settings& s)
    {
        targetR7 = kGainR7[std::clamp(s.gainIndex, 0, 4)];
        const int li = std::clamp(s.loadIndex, 0, 5);
        if (li != settings.loadIndex)
        {
            cartOld = cartNow; oldLoad = settings.loadIndex;
            setCartridge(cartNow, li);
            cartFade = 0.0;
        }
        settings = s; settings.gainIndex = std::clamp(s.gainIndex, 0, 4); settings.loadIndex = li;
    }

    inline double process(double x)
    {
        using C = Components;
        double v = x * C::inputVoltsPerUnit;
        {
            const double now = settings.loadIndex == 0 ? v : cartNow.process(v);
            if (cartFade < 1.0)
            {
                const double old = oldLoad == 0 ? v : cartOld.process(v);
                cartFade = std::min(1.0, cartFade + fadeStep);
                v = old + (now - old) * cartFade;
            }
            else v = now;
        }
        v = inputHP.process(v);

        // both first stages always run, so MODE switches without clicks or thumps
        const double riaa  = rc75.process(opampSaturate(stage1Riaa.process(v)));
        const double color = opampSaturate(stage1Color.process(v));
        const double tm = settings.phono ? 1.0 : 0.0;
        if (phonoMix != tm) phonoMix = tm > phonoMix ? std::min(tm, phonoMix + fadeStep) : std::max(tm, phonoMix - fadeStep);
        v = color + (riaa - color) * phonoMix;

        if (currentR7 != targetR7 && ++coefCounter >= 16)
        {
            coefCounter = 0;
            currentR7 = std::exp(std::log(targetR7) + (std::log(currentR7) - std::log(targetR7)) * glideK);
            if (std::fabs(currentR7 / targetR7 - 1.0) < 1e-4) currentR7 = targetR7;
            updateStage2();
        }
        v = opampSaturate(stage2.process(v));

        const double hp = opampSaturate(subsonicHP.process(v));
        const double ts = settings.subsonic ? 1.0 : 0.0;
        if (subsonicMix != ts) subsonicMix = ts > subsonicMix ? std::min(ts, subsonicMix + fadeStep) : std::max(ts, subsonicMix - fadeStep);
        v = v + (hp - v) * subsonicMix;

        v = outputHP.process(v * outputScale);
        return v / C::outputVoltsPerUnit;
    }

    // linear magnitude at the current settings (tests)
    double magnitude(double f) const
    {
        using C = Components;
        auto mag1 = [&](const Biquad& b) { return b.magnitude(f, fs); };
        double h = mag1(inputHP) * mag1(stage2) * mag1(outputHP) * outputScale;
        h *= settings.phono ? mag1(stage1Riaa) * mag1(rc75) : mag1(stage1Color);
        if (settings.loadIndex != 0) h *= mag1(cartNow);
        if (settings.subsonic) h *= mag1(subsonicHP);
        return h * C::inputVoltsPerUnit / C::outputVoltsPerUnit;
    }

private:
    void updateStage2()
    {
        using C = Components;
        stage2.setAnalog(1, C::C6 * (C::R8 + currentR7), 0, 1, C::C6 * C::R8, 0, fs);
    }
    void setCartridge(Biquad& bq, int loadIndex)
    {
        using C = Components;
        if (loadIndex <= 0) return;
        const double Cl = kLoadC[loadIndex];
        const double d2 = C::Lcart * C::Rload * Cl, d1 = C::Lcart + C::Rcart * C::Rload * Cl, d0 = C::Rcart + C::Rload;
        const double f0 = 1.0 / (2 * kPi * std::sqrt(C::Lcart * Cl));
        bq.setAnalog(d0, 0, 0, d0, d1, d2, fs, std::min(f0, 0.4 * fs));
    }

    double fs = 88200.0;
    Settings settings;
    Biquad cartNow, cartOld, inputHP, stage1Riaa, rc75, stage1Color, stage2, subsonicHP, outputHP;
    double outputScale = 1.0, currentR7 = 9.76e3, targetR7 = 9.76e3;
    double cartFade = 1.0, phonoMix = 0.0, subsonicMix = 0.0, fadeStep = 0.001, glideK = 0.99;
    int coefCounter = 0, oldLoad = 0;
};

// ---------------------------------------------------------------------------
// 2x oversampling: linear-phase halfband FIR (Kaiser window), polyphase.
// Passband to 20 kHz (0.001 dB), stopband from 24.1 kHz at 44.1 kHz. Fixed size, no allocation.
// ---------------------------------------------------------------------------
class Halfband2x
{
public:
    static constexpr int kTaps = 127;                // odd; centre at 63
    static constexpr int kHalf = (kTaps - 1) / 2;    // 63
    static constexpr int kOdd = (kTaps + 1) / 4;     // non-zero side taps per side (32)
    static constexpr int latencyBase() { return kHalf; }   // up + down, in host samples

    static void design(float* h)   // full kTaps-long prototype, unity DC gain
    {
        const double beta = 8.5;
        auto i0 = [](double x) { double s = 1, t = 1; for (int k = 1; k < 40; ++k) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; } return s; };
        double sum = 0, tmp[kTaps];
        for (int n = 0; n < kTaps; ++n)
        {
            const int m = n - kHalf;
            const double sinc = m == 0 ? 0.5 : std::sin(kPi * m * 0.5) / (kPi * m);
            const double r = (double)m / kHalf;
            tmp[n] = sinc * i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0(beta);
            if (m != 0 && (m % 2) == 0) tmp[n] = 0;   // exact halfband zeros
            sum += tmp[n];
        }
        for (int n = 0; n < kTaps; ++n) h[n] = (float)(tmp[n] / sum);
    }

    void prepare()
    {
        float h[kTaps]; design(h);
        // odd-offset taps (m = +-1, +-3, ...) around the centre, mirrored
        for (int k = 0; k < kOdd; ++k) side[k] = h[kHalf + 2 * k + 1];
        centre = h[kHalf];
        reset();
    }
    void reset() { for (float& v : up) v = 0; for (float& v : dn) v = 0; upPos = dnPos = 0; }

    // one host sample in -> two oversampled samples out
    inline void upsample(float x, float& y0, float& y1)
    {
        // history of host samples
        upPos = (upPos + 1) & (kBuf - 1);
        up[upPos] = x;
        // phase A: pure delay through the centre tap (x2 for interpolation gain)
        y0 = 2.0f * centre * at(up, upPos, kOdd);
        // phase B: symmetric odd taps
        float acc = 0;
        for (int k = 0; k < kOdd; ++k)
            acc += side[k] * (at(up, upPos, kOdd - 1 - k) + at(up, upPos, kOdd + k));
        y1 = 2.0f * acc;
    }
    // two oversampled samples in -> one host sample out
    inline float downsample(float u0, float u1)
    {
        dnPos = (dnPos + 1) & (kBuf - 1);
        dnA[dnPos] = u0; dn[dnPos] = u1;
        float acc = centre * at(dnA, dnPos, kOdd - 1);
        for (int k = 0; k < kOdd; ++k)
            acc += side[k] * (at(dn, dnPos, kOdd - 1 - k) + at(dn, dnPos, kOdd + k));
        return acc;
    }

private:
    static constexpr int kBuf = 128;  // power of two >= 2*kOdd + 1
    static inline float at(const float* b, int pos, int back) { return b[(pos - back) & (kBuf - 1)]; }
    float side[kOdd] = {}, centre = 0.5f;
    float up[kBuf] = {}, dn[kBuf] = {}, dnA[kBuf] = {};
    int upPos = 0, dnPos = 0;
};

} // namespace huss
