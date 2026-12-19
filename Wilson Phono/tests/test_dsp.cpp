// Full-path test of the MPC DSP at the MPC's 44.1 kHz: upsample -> circuit -> downsample.
// g++ -O2 -std=c++17 -I../src test_dsp.cpp -o test_dsp && ./test_dsp
#include "phono_dsp.h"
#include <cstdio>
#include <complex>
#include <vector>
#include <chrono>
using namespace huss;
static const double FS = 44100.0;
static double riaaDb(double f) {
    auto h=[](double fr){ std::complex<double> s(0,2*kPi*fr); return std::abs((1.0+s*318e-6)/((1.0+s*3180e-6)*(1.0+s*75e-6))); };
    return 20*std::log10(h(f)/h(1000)); }
struct Path { PhonoChannel c; Halfband2x os;
    void prep(const Settings& s){ c.setSettings(s); c.prepare(2*FS); os.prepare(); }
    float run(float x){ float a,b; os.upsample(x,a,b); float p=(float)c.process(a), q=(float)c.process(b); return os.downsample(p,q);} };
// steady-state gain (dB) of a sine through the whole path, measured by correlation
static double toneDb(const Settings& s, double f, double amp=0.05) {
    Path p; p.prep(s);
    const int settle=(int)(FS*(f<100?3.0:0.5)), n=(int)(FS*1.0);
    double sr=0, si=0;
    for(int i=0;i<settle+n;i++){ double x=amp*std::sin(2*kPi*f*i/FS); double y=p.run((float)x);
        if(i>=settle){ sr+=y*std::sin(2*kPi*f*i/FS); si+=y*std::cos(2*kPi*f*i/FS);} }
    return 20*std::log10(2*std::sqrt(sr*sr+si*si)/n/amp); }
int main(){
    int fails=0;
    // 1. latency: impulse through the oversampler alone must peak at 47 samples
    { Halfband2x o; o.prepare(); int peak=0; float best=0;
      for(int i=0;i<200;i++){ float a,b; o.upsample(i==0?1.f:0.f,a,b); float y=o.downsample(a,b); if(std::fabs(y)>best){best=std::fabs(y);peak=i;} }
      std::printf("oversampler latency %d samples (expect %d), peak %.4f\n",peak,Halfband2x::latencyBase(),best);
      if(peak!=Halfband2x::latencyBase()) fails++; }
    // 2. oversampler passband flatness and image/alias rejection
    { double worst=0; for(double f: {100.,1000.,5000.,10000.,15000.,18000.,20000.}){
        Halfband2x o; o.prepare(); double sr=0,si=0; int n=44100;
        for(int i=0;i<n+400;i++){ float a,b; o.upsample((float)std::sin(2*kPi*f*i/FS),a,b); double y=o.downsample(a,b);
            if(i>=400){ int k=i-Halfband2x::latencyBase(); sr+=y*std::sin(2*kPi*f*k/FS); si+=y*std::cos(2*kPi*f*k/FS);} }
        double g=20*std::log10(2*std::sqrt(sr*sr+si*si)/n); worst=std::max(worst,std::fabs(g)); }
      std::printf("oversampler passband 100 Hz-20 kHz worst %.3f dB\n",worst); if(worst>0.05) fails++;
      float h[Halfband2x::kTaps]; Halfband2x::design(h);
      double stop=0; for(double f=0.273;f<=0.5;f+=0.0005){ std::complex<double> acc=0; for(int n=0;n<Halfband2x::kTaps;n++) acc+=std::polar((double)h[n],-2*kPi*f*n); stop=std::max(stop,std::abs(acc)); }
      std::printf("halfband stopband (>= 24.1 kHz at 2x) %.1f dB\n",20*std::log10(stop)); if(20*std::log10(stop)>-70) fails++; }
    // 3. PHONO: RIAA accuracy through the full path, at every gain step
    const double gains[5]={30,35,40,45,50};
    for(int g=0;g<5;g++){ Settings s; s.phono=true; s.gainIndex=g; double ref=toneDb(s,1000); double worst=0;
        for(double f: {20.,30.,50.,100.,200.,500.,1000.,2000.,5000.,10000.,15000.,20000.}){ double e=toneDb(s,f)-ref-riaaDb(f); worst=std::max(worst,std::fabs(e)); }
        bool ok = worst<0.08 && std::fabs(ref-(gains[g]-40))<0.15; fails+=!ok;
        std::printf("PHONO gain %2.0f dB: 1 kHz %+6.2f dB, max RIAA error 20 Hz-20 kHz %.3f dB %s\n",gains[g],ref,worst,ok?"OK":"FAIL"); }
    // 4. COLOR: flat, same 1 kHz level as PHONO
    { Settings s; s.phono=false; double ref=toneDb(s,1000); double worst=0;
      for(double f: {30.,50.,100.,1000.,5000.,10000.,15000.,20000.}) worst=std::max(worst,std::fabs(toneDb(s,f)-ref));
      Settings sp; sp.phono=true; double refp=toneDb(sp,1000);
      bool ok = worst<0.15 && std::fabs(ref-refp)<0.05; fails+=!ok;
      std::printf("COLOR: flatness 30 Hz-20 kHz %.3f dB, 1 kHz %+5.2f dB vs PHONO %+5.2f dB %s\n",worst,ref,refp,ok?"OK":"FAIL"); }
    // 5. LOAD colour in COLOR mode
    for(int li=1;li<6;li++){ Settings s; s.loadIndex=li; double r=toneDb(s,1000);
        std::printf("COLOR load %d: 10k %+5.2f  15k %+5.2f  20k %+5.2f dB\n",li,toneDb(s,10000)-r,toneDb(s,15000)-r,toneDb(s,20000)-r); }
    // 6. saturation: COLOR, 50 dB gain, loud input -> bounded, harmonics appear
    { Settings s; s.gainIndex=4; Path p; p.prep(s); double pk=0;
      for(int i=0;i<44100;i++){ double y=p.run((float)(0.9*std::sin(2*kPi*100*i/FS))); if(i>22050) pk=std::max(pk,std::fabs(y)); }
      std::printf("COLOR 50 dB, 0.9 in: out peak %.3f (rail limit %.3f)\n",pk,13.5/5.0); if(pk>2.7001) fails++; }
    // 7. stress: random settings + noise, must stay finite
    { Path p; Settings s; p.prep(s); unsigned r=1; bool bad=false;
      for(int i=0;i<44100*5;i++){ r=r*1664525u+1013904223u; if(i%3000==0){ s.gainIndex=(r>>3)%5; s.loadIndex=(r>>7)%6; s.phono=(r>>11)&1; s.subsonic=(r>>13)&1; p.c.setSettings(s);} 
        float y=p.run(((r>>8)/16777216.0f-0.5f)); if(!std::isfinite(y)||std::fabs(y)>10) bad=true; }
      std::printf("stress: %s\n",bad?"FAIL":"OK"); fails+=bad; }
    // 8. speed (this machine, indicative only)
    { Path p[2]; Settings s; s.phono=true; s.loadIndex=3; s.subsonic=true; p[0].prep(s); p[1].prep(s);
      auto t0=std::chrono::steady_clock::now(); float acc=0; const int n=44100*10;
      for(int i=0;i<n;i++){ float x=(float)std::sin(i*0.01); acc+=p[0].run(x)+p[1].run(x); }
      double sec=std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();
      std::printf("speed: 10 s of stereo audio in %.3f s (%.2f%% of one core here) [%g]\n",sec,100*sec/10,acc*0); }
    std::printf(fails?"\n%d FAILURES\n":"\nALL TESTS PASSED\n",fails); return fails?1:0; }
