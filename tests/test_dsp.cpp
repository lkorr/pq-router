// Unit tests + benchmark for the DSP core. Build: see CMakeLists.txt (eqr_tests).
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../dsp/engine.hpp"
#include "../dsp/sampleconv.hpp"

using namespace eqr;

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { ++failures; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static std::vector<float> noise(size_t n, unsigned seed, float amp = 1.f) {
    std::mt19937 g(seed);
    std::normal_distribution<float> d(0.f, amp);
    std::vector<float> v(n);
    for (auto& x : v) x = d(g);
    return v;
}

static std::vector<double> directConv(const std::vector<float>& x, const std::vector<float>& h) {
    std::vector<double> y(x.size(), 0.0);
    for (size_t n = 0; n < x.size(); ++n)
        for (size_t k = 0; k < h.size() && k <= n; ++k) y[n] += double(h[k]) * x[n - k];
    return y;
}

static void testConvolver(size_t B, size_t irLen) {
    auto hL = noise(irLen, 1, 0.05f), hR = noise(irLen / 2 + 3, 2, 0.05f);
    const size_t n = B * 40;
    auto xL = noise(n, 3), xR = noise(n, 4);
    auto yL = directConv(xL, hL), yR = directConv(xR, hR);
    StereoConvolver c(B, hL, hR);
    std::vector<float> L = xL, R = xR;
    for (size_t o = 0; o < n; o += B) c.processBlock(&L[o], &R[o]);
    double errL = 0, errR = 0, ref = 0;
    for (size_t i = 0; i < n; ++i) {
        errL = std::max(errL, std::abs(L[i] - yL[i]));
        errR = std::max(errR, std::abs(R[i] - yR[i]));
        ref = std::max(ref, std::abs(yL[i]));
    }
    CHECK(errL < 1e-4 * ref && errR < 1e-4 * ref, "convolver B=%zu ir=%zu: max err L %.3g R %.3g (ref %.3g)",
          B, irLen, errL, errR, ref);
    std::printf("  convolver B=%-4zu ir=%-5zu partitions=%-3zu max rel err %.2e\n", B, irLen, c.partitions(),
                std::max(errL, errR) / ref);
}

static double biquadMagDb(const BiquadCoefs& c, double f, double sr) {
    const std::complex<double> z = std::polar(1.0, -2 * M_PI * f / sr);
    const auto num = c.b0 + c.b1 * z + c.b2 * z * z;
    const auto den = 1.0 + c.a1 * z + c.a2 * z * z;
    return 20 * std::log10(std::abs(num / den));
}

static void testBiquads() {
    const double sr = 44100;
    auto pk = designBiquad({FilterType::Peak, 1000, -6, 2}, sr);
    CHECK(std::abs(biquadMagDb(pk, 1000, sr) + 6) < 1e-9, "peak gain at fc");
    CHECK(std::abs(biquadMagDb(pk, 20, sr)) < 0.01, "peak flat far away");
    auto ls = designBiquad({FilterType::LowShelf, 100, 5, 0.707}, sr);
    CHECK(std::abs(biquadMagDb(ls, 10, sr) - 5) < 0.05, "low shelf plateau %.3f", biquadMagDb(ls, 10, sr));
    CHECK(std::abs(biquadMagDb(ls, 100, sr) - 2.5) < 0.01, "low shelf midpoint");
    auto hs = designBiquad({FilterType::HighShelf, 8000, -3, 0.707}, sr);
    CHECK(std::abs(biquadMagDb(hs, 20000, sr) + 3) < 0.15, "high shelf plateau %.3f", biquadMagDb(hs, 20000, sr));

    // Time-domain cascade agrees with the analytic response (steady-state sine).
    PeqSpec spec; spec.preampDb = -2; spec.bands = {{FilterType::Peak, 1000, 6, 1.0}};
    BiquadCascade bc(spec, sr);
    const size_t n = 44100;
    std::vector<float> L(n), R(n);
    for (size_t i = 0; i < n; ++i) L[i] = R[i] = float(std::sin(2 * M_PI * 1000 * i / sr));
    bc.process(L.data(), R.data(), n);
    float peak = 0; for (size_t i = n / 2; i < n; ++i) peak = std::max(peak, std::abs(L[i]));
    CHECK(std::abs(20 * std::log10(peak) - 4.0) < 0.01, "cascade 1 kHz gain %.4f dB (want 4)", 20 * std::log10(peak));
    std::printf("  biquads ok\n");
}

static void testParser() {
    const char* txt =
        "Preamp: -6.2 dB\n"
        "Filter 1: ON LSC Fc 105 Hz Gain 5.5 dB Q 0.70\n"
        "Filter 2: ON PK Fc 150 Hz Gain -3.4 dB Q 0.55\n"
        "Filter 3: OFF PK Fc 3000 Hz Gain 9 dB Q 1\n"
        "Filter 4: ON HSC Fc 10000 Hz Gain -2.1 dB Q 0.70\n"
        "Filter 5: ON PK Fc 2234.5 Hz Gain 1.25 dB Q 3.01  # comment\n";
    PeqSpec s; std::string err;
    CHECK(parsePeqText(txt, s, err), "parse: %s", err.c_str());
    CHECK(s.bands.size() == 4, "parsed %zu bands", s.bands.size());
    CHECK(std::abs(s.preampDb + 6.2) < 1e-12, "preamp");
    CHECK(s.bands[0].type == FilterType::LowShelf && s.bands[2].type == FilterType::HighShelf, "types");
    CHECK(std::abs(s.bands[3].fc - 2234.5) < 1e-9 && std::abs(s.bands[3].q - 3.01) < 1e-9, "values");
    PeqSpec bad;
    CHECK(!parsePeqText("Filter 1: ON XX Fc 100 Hz", bad, err), "rejects unknown type");

    // Writer round trip (what the app's editor saves), every filter type.
    PeqSpec w;
    w.preampDb = -3.4;
    w.bands = {{FilterType::Peak, 1000, 2.5, 1.41}, {FilterType::LowShelf, 80, 4, 0.7},
               {FilterType::HighShelf, 9000, -2, 0.7}, {FilterType::LowPass, 18000, 0, 0.71},
               {FilterType::HighPass, 25, 0, 0.5}, {FilterType::Notch, 60, 0, 10}};
    PeqSpec back;
    const std::string written = formatPeqText(w, {"EQ Router preset", "Based on: x"});
    CHECK(parsePeqText(written, back, err), "parse written: %s", err.c_str());
    bool same = back.bands.size() == w.bands.size() && std::abs(back.preampDb - w.preampDb) < 1e-9;
    for (size_t i = 0; same && i < w.bands.size(); ++i)
        same = back.bands[i].type == w.bands[i].type && std::abs(back.bands[i].fc - w.bands[i].fc) < 1e-9 &&
               std::abs(back.bands[i].gainDb - w.bands[i].gainDb) < 1e-9 && std::abs(back.bands[i].q - w.bands[i].q) < 1e-9;
    CHECK(same, "PEQ writer round trip:\n%s", written.c_str());
    std::printf("  parser ok\n");
}

static void testEngine() {
    const double sr = 44100; const size_t host = 128, B = chooseBlock(host);
    CHECK(chooseBlock(128) == 128 && chooseBlock(160) == 32 && chooseBlock(96) == 32 && chooseBlock(1024) == 512,
          "chooseBlock");
    Engine e(2, 4096, sr);
    auto ir = noise(3000, 9, 0.02f);
    const size_t blocks = 200;
    auto in = noise(host * blocks, 11, 0.3f);

    // Reference: processor alone.
    auto ref = Processor::fromFir(ir, ir, B);
    std::vector<float> rL = in, rR = in;
    ref->process(rL.data(), rR.data(), rL.size());

    e.setProfile(0, Processor::fromFir(ir, ir, B));
    e.setEnabled(0, true);
    e.setProfile(1, Processor::fromFir(ir, ir, B));  // pair 1 stays disabled -> dry
    std::vector<float> ch[4];
    for (auto& c : ch) c.resize(host);
    double maxErrOn = 0, maxErrOff = 0;
    bool finite = true;
    for (size_t b = 0; b < blocks; ++b) {
        for (int c = 0; c < 4; ++c) std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, ch[c].begin());
        float* p[4] = {ch[0].data(), ch[1].data(), ch[2].data(), ch[3].data()};
        e.process(p, 4, host);
        for (size_t i = 0; i < host; ++i) {
            const size_t g = b * host + i;
            if (g > sr * 0.02) maxErrOn = std::max(maxErrOn, double(std::abs(ch[0][i] - rL[g])));
            maxErrOff = std::max(maxErrOff, double(std::abs(ch[2][i] - in[g])));
            finite &= std::isfinite(ch[0][i]) && std::isfinite(ch[1][i]);
        }
        if (b == 100) { e.setProfile(0, Processor::fromFir(ir, ir, B)); }  // hot swap to identical filter
        e.collectGarbage();
    }
    CHECK(finite, "non-finite output");
    CHECK(maxErrOn < 1e-5, "enabled pair should match the processor after the fade-in (err %.3g)", maxErrOn);
    CHECK(maxErrOff == 0.0, "disabled pair must be bit-exact dry (err %.3g)", maxErrOff);

    // Swap to a very different profile: output must stay continuous (no click).
    Engine e2(1, 4096, sr);
    PeqSpec loud; loud.bands = {{FilterType::Peak, 1000, 12, 1}};
    e2.setProfile(0, Processor::fromPeq(PeqSpec{}, B, sr));
    e2.setEnabled(0, true);
    std::vector<float> L(host), R(host);
    float prev = 0, maxJump = 0;
    for (size_t b = 0; b < 400; ++b) {
        for (size_t i = 0; i < host; ++i) L[i] = R[i] = float(0.5 * std::sin(2 * M_PI * 1000 * double(b * host + i) / sr));
        if (b == 200) e2.setProfile(0, Processor::fromPeq(loud, B, sr));
        if (b == 300) e2.setEnabled(0, false);
        float* p[2] = {L.data(), R.data()};
        e2.process(p, 2, host);
        for (size_t i = 0; i < host; ++i) { maxJump = std::max(maxJump, std::abs(L[i] - prev)); prev = L[i]; }
        e2.collectGarbage();
    }
    // A 1 kHz sine at amplitude 0.5*4 (12 dB) has max per-sample step ~0.285; a click would exceed it.
    CHECK(maxJump < 0.3f, "switch/bypass produced a discontinuity: max step %.3f", maxJump);
    std::printf("  engine ok (enabled err %.2e, disabled bit-exact, max step on switch %.3f)\n", maxErrOn, maxJump);
}


static void testSampleConv() {
    std::mt19937 g(7);
    // 24-bit audio in Int32 containers (what interfaces deliver) survives float round-trips bit-exactly.
    std::vector<int32_t> a(4096), b(4096);
    for (auto& v : a) v = int32_t(g() & 0xFFFFFF00u);
    std::vector<float> f(a.size());
    toFloat(a.data(), SampleFmt::Int32, f.data(), long(a.size()));
    fromFloat(f.data(), SampleFmt::Int32, b.data(), long(b.size()));
    CHECK(a == b, "Int32 (24-bit content) round trip not exact");
    // Packed 24-bit.
    std::vector<uint8_t> p(3 * 1000), q(3 * 1000);
    for (auto& v : p) v = uint8_t(g());
    std::vector<float> f2(1000);
    toFloat(p.data(), SampleFmt::Int24, f2.data(), 1000);
    fromFloat(f2.data(), SampleFmt::Int24, q.data(), 1000);
    CHECK(p == q, "Int24 round trip not exact");
    // Int16.
    std::vector<int16_t> s16(1000), t16(1000);
    for (auto& v : s16) v = int16_t(g());
    std::vector<float> f3(1000);
    toFloat(s16.data(), SampleFmt::Int16, f3.data(), 1000);
    fromFloat(f3.data(), SampleFmt::Int16, t16.data(), 1000);
    CHECK(s16 == t16, "Int16 round trip not exact");
    // Clipping saturates instead of wrapping.
    float over[2] = {1.5f, -1.5f};
    int32_t o[2];
    fromFloat(over, SampleFmt::Int32, o, 2);
    CHECK(o[0] == INT32_MAX && o[1] == INT32_MIN, "Int32 clip saturation (%d, %d)", o[0], o[1]);

    // Driver buffer path: Int32 buffers, pair 0 on with a unity FIR, pair 1 bypassed.
    const size_t host = 128;
    Engine e(2, host, 44100);
    std::vector<float> delta(64, 0.f); delta[0] = 1.f;
    e.setProfile(0, Processor::fromFir(delta, delta, chooseBlock(host)));
    e.setEnabled(0, true);
    std::vector<int32_t> buf[4], orig[4];
    std::vector<float> sc[4];
    float* ptr[4];
    bool untouched1 = true;
    double maxErr0 = 0;
    for (int blk = 0; blk < 50; ++blk) {
        for (int c = 0; c < 4; ++c) {
            buf[c].resize(host); sc[c].resize(host); ptr[c] = sc[c].data();
            for (auto& v : buf[c]) v = int32_t(g() & 0x7FFFFF00u) - 0x40000000;
            orig[c] = buf[c];
            toFloat(buf[c].data(), SampleFmt::Int32, sc[c].data(), long(host));
        }
        e.process(ptr, 4, host);
        for (int c = 0; c < 4; ++c)
            if (!e.wasIdle(size_t(c / 2))) fromFloat(sc[c].data(), SampleFmt::Int32, buf[c].data(), long(host));
        if (blk > 10)
            for (int c = 0; c < 2; ++c)
                for (size_t i = 0; i < host; ++i)
                    maxErr0 = std::max(maxErr0, std::abs(double(buf[c][i]) - double(orig[c][i])) / 2147483648.0);
        for (int c = 2; c < 4; ++c) untouched1 &= buf[c] == orig[c];
    }
    const double errDb = 20 * std::log10(std::max(maxErr0, 1e-30));
    CHECK(errDb < -120, "unity FIR error through the Int32 path too large: %.1f dBFS", errDb);
    CHECK(untouched1, "bypassed pair must not be written");
    std::printf("  sample conversion ok (Int16/24/32 round trips exact; unity FIR max error %.1f dBFS; bypass untouched)\n", errDb);
}


static void testDryWet() {
    // At wet = w the output must equal (1-w)*dry + w*processed once the ramp has settled.
    const double sr = 44100; const size_t host = 128, B = chooseBlock(host);
    auto ir = noise(500, 41, 0.05f);
    auto in = noise(host * 100, 42, 0.3f);
    auto ref = Processor::fromFir(ir, ir, B);
    std::vector<float> wL = in, wR = in;
    ref->process(wL.data(), wR.data(), wL.size());
    Engine e(1, host, sr);
    e.setProfile(0, Processor::fromFir(ir, ir, B));
    e.setEnabled(0, true);
    e.setWet(0, 0.35f);
    std::vector<float> L(host), R(host);
    double maxErr = 0;
    for (size_t b = 0; b < 100; ++b) {
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, L.begin());
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, R.begin());
        float* p[2] = {L.data(), R.data()};
        e.process(p, 2, host);
        if (b > 20)
            for (size_t i = 0; i < host; ++i) {
                const size_t g = b * host + i;
                maxErr = std::max(maxErr, double(std::abs(L[i] - (0.65f * in[g] + 0.35f * wL[g]))));
            }
        e.collectGarbage();
    }
    CHECK(maxErr < 1e-5, "dry/wet blend error %.3g", maxErr);
    CHECK(!e.wasIdle(0), "partially wet pair is not idle");
    e.setWet(0, 0.f);
    for (int b = 0; b < 10; ++b) { float* p[2] = {L.data(), R.data()}; e.process(p, 2, host); }
    CHECK(e.wasIdle(0), "wet 0 should become idle (bit-exact passthrough)");
    std::printf("  dry/wet ok (blend err %.2e, wet=0 goes bit-exact)\n", maxErr);
}

static void testExtras() {
    const double sr = 48000; const size_t host = 128, B = chooseBlock(host);
    const auto grid = logGrid(480);
    const std::vector<PeqBand> shelf{{FilterType::LowShelf, 105, 6, 0.71}};
    std::vector<std::complex<double>> H;

    // On a flat profile a +6 dB shelf is pulled down by its own peak boost: the sum peaks at 0 dB.
    const double g = extrasGain(grid, {}, {}, shelf, sr, H);
    double peak = 0;
    for (size_t i = 0; i < grid.size(); ++i) peak = std::max(peak, g * std::abs(H[i]));
    CHECK(std::abs(peak - 1) < 1e-9 && g < std::pow(10.0, -5.5 / 20), "flat + shelf: gain %.2f dB, peak %.4f",
          20 * std::log10(g), peak);

    // On a profile that already cuts the bass by 6 dB the shelf only fills it in: no reduction.
    auto base = Processor::fromPeq(PeqSpec{0, {{FilterType::LowShelf, 105, -6, 0.71}}}, B, sr);
    CHECK(extrasGain(grid, base->responseL(), base->responseR(), shelf, sr, H) > 0.999, "extras under the profile's peak");

    // Engine: profile then extras, at full wet, equals the two run in series.
    const PeqSpec prof{-2, {{FilterType::Peak, 1000, 2, 1.0}}};
    auto refBase = Processor::fromPeq(prof, B, sr);
    auto refX = Processor::extras(refBase->responseL(), refBase->responseR(), shelf, B, sr);
    CHECK(refX->dryGain() < 1.f && refX->dryGain() > 0.3f, "extras dry gain %.3f", refX->dryGain());
    auto in = noise(host * 120, 61, 0.2f);
    std::vector<float> wL = in, wR = in;
    refBase->process(wL.data(), wR.data(), wL.size());
    refX->process(wL.data(), wR.data(), wL.size());
    Engine e(1, host, sr);
    e.setProfile(0, Processor::fromPeq(prof, B, sr));
    e.setExtras(0, Processor::extras(refBase->responseL(), refBase->responseR(), shelf, B, sr));
    e.setEnabled(0, true);
    std::vector<float> L(host), R(host);
    double maxErr = 0;
    for (size_t b = 0; b < 60; ++b) {
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, L.begin());
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, R.begin());
        float* p[2] = {L.data(), R.data()};
        e.process(p, 2, host);
        e.collectGarbage();
        if (b > 10)
            for (size_t i = 0; i < host; ++i) maxErr = std::max(maxErr, double(std::abs(L[i] - wL[b * host + i])));
    }
    CHECK(maxErr < 1e-5, "profile + extras in the engine vs in series: err %.3g", maxErr);

    // Adding and removing extras crossfades: on a 100 Hz sine the per-sample step never exceeds
    // what the steady signal before and after has (a click would).
    Engine e2(1, host, sr);
    e2.setEnabled(0, true);
    const std::vector<PeqBand> loud{{FilterType::LowShelf, 105, 12, 0.71}};
    float prev = 0, steady = 0, trans = 0;
    for (size_t b = 0; b < 300; ++b) {
        if (b == 100) e2.setExtras(0, Processor::extras({}, {}, loud, B, sr));
        if (b == 200) e2.setExtras(0, nullptr);
        for (size_t i = 0; i < host; ++i) L[i] = R[i] = float(0.5 * std::sin(2 * M_PI * 100 * double(b * host + i) / sr));
        float* p[2] = {L.data(), R.data()};
        e2.process(p, 2, host);
        e2.collectGarbage();
        const bool transition = (b >= 100 && b < 140) || (b >= 200 && b < 240);
        for (size_t i = 0; i < host; ++i) {
            if (b > 20) (transition ? trans : steady) = std::max(transition ? trans : steady, std::abs(L[i] - prev));
            prev = L[i];
        }
    }
    CHECK(trans <= steady * 1.05f, "extras add/remove discontinuity: step %.4f vs steady %.4f", trans, steady);
    std::printf("  extras ok (flat + 6 dB shelf -> %.2f dB gain, engine err %.2e, add/remove step %.4f vs %.4f)\n",
                20 * std::log10(g), maxErr, trans, steady);
}

static void testLevelMatch() {
    // The dry path is attenuated to the correction's loudness: bypassed output = dryGain * input.
    // A -6 dB preamp with a +6 dB bass shelf is louder than the preamp alone, quieter than unity.
    const double sr = 44100; const size_t host = 128, B = chooseBlock(host);
    PeqSpec spec; spec.preampDb = -6; spec.bands = {{FilterType::LowShelf, 105, 6, 0.7}};
    const float g = Processor::fromPeq(spec, B, sr)->dryGain();
    CHECK(g > float(std::pow(10.0, -6 / 20.0)) && g < 1.f, "loudness match between preamp and unity (%.3f)", g);
    PeqSpec flat; flat.preampDb = -3;
    CHECK(std::abs(Processor::fromPeq(flat, B, sr)->dryGain() - float(std::pow(10.0, -3 / 20.0))) < 1e-4f,
          "pure gain loudness-matches to itself");
    auto in = noise(host * 60, 51, 0.3f);
    Engine e(1, host, sr);
    e.setProfile(0, Processor::fromPeq(spec, B, sr));  // disabled
    std::vector<float> L(host), R(host);
    double maxErr = 0;
    auto run = [&](size_t b) {
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, L.begin());
        std::copy(in.begin() + b * host, in.begin() + (b + 1) * host, R.begin());
        float* p[2] = {L.data(), R.data()};
        e.process(p, 2, host);
        e.collectGarbage();
    };
    for (size_t b = 0; b < 30; ++b) {
        run(b);
        if (b > 5)
            for (size_t i = 0; i < host; ++i) maxErr = std::max(maxErr, double(std::abs(L[i] - g * in[b * host + i])));
    }
    CHECK(maxErr < 1e-6, "bypassed PEQ pair should be level-matched (err %.3g)", maxErr);
    CHECK(!e.wasIdle(0), "level-matched bypass must be written back");
    // Clearing the profile ramps back to unity and goes bit-exact idle.
    e.setProfile(0, nullptr);
    for (size_t b = 30; b < 60; ++b) run(b);
    CHECK(e.wasIdle(0) && L[5] == in[59 * host + 5], "no profile -> unity, bit-exact idle");

    // FIR headroom: attenuate by the larger channel's peak boost; never boost a cut-only FIR.
    std::vector<float> d2(64, 0.f), dHalf(64, 0.f);
    d2[0] = 2.f; dHalf[0] = 0.5f;
    CHECK(std::abs(firHeadroomGain(d2, dHalf) - 0.5f) < 1e-6f, "FIR headroom for +6 dB peak");
    CHECK(firHeadroomGain(dHalf, dHalf) == 1.f, "cut-only FIR needs no headroom");
    std::printf("  level-matched bypass ok (err %.2e)\n", maxErr);
}

// Max magnitude difference (dB) between two FIRs' responses over [20 Hz, hi], and max phase
// difference as time (us) above 1 kHz (below that, a hundredth of a degree reads as microseconds).
static void compareFirs(const std::vector<float>& a, double srA, const std::vector<float>& b, double srB, double hi,
                        double& magDb, double& phaseUs) {
    const auto f = logGrid(400, 20, hi);
    const auto A = firResponse(a, srA, f), B = firResponse(b, srB, f);
    magDb = phaseUs = 0;
    for (size_t i = 0; i < f.size(); ++i) {
        magDb = std::max(magDb, std::abs(20 * std::log10(std::abs(B[i]) / std::abs(A[i]))));
        if (f[i] >= 1000) phaseUs = std::max(phaseUs, 1e6 * std::abs(std::arg(B[i] / A[i])) / (2 * M_PI * f[i]));
    }
}

static void testResample() {
    // A minimum-phase correction: PEQ impulse response at 44.1 kHz.
    PeqSpec spec;
    spec.preampDb = -4;
    spec.bands = {{FilterType::LowShelf, 80, 4, 0.7}, {FilterType::Peak, 250, -5, 3}, {FilterType::Peak, 3000, 3, 1.5},
                  {FilterType::HighShelf, 9000, -3, 0.7}, {FilterType::Peak, 16000, 2, 2}};
    const size_t len = 8192;
    std::vector<float> h(len, 0.f), dummy(len, 0.f);
    h[0] = 1;
    BiquadCascade(spec, 44100).process(h.data(), dummy.data(), len);
    CHECK(isMinimumPhase(h, 44100), "PEQ impulse response is minimum phase");

    double mag, ph;
    for (double to : {48000.0, 96000.0}) {
        const auto h2 = resampleFir(h, 44100, to, true);
        compareFirs(h, 44100, h2, to, 20000, mag, ph);
        size_t pk = 0;
        for (size_t i = 0; i < h2.size(); ++i) if (std::abs(h2[i]) > std::abs(h2[pk])) pk = i;
        CHECK(mag < 0.02 && ph < 2.0 && pk == 0, "min-phase 44.1k -> %.0f: %.4f dB, %.3f us, peak at %zu", to, mag,
              ph, pk);
        std::printf("  min-phase resample 44.1k -> %.0fk: %zu taps, max err %.4f dB / %.3f us\n", to / 1000,
                    h2.size(), mag, ph);
    }
    {   // downsampling: compare up to the new band's hold point
        std::vector<float> g(len, 0.f), d2(len, 0.f);
        g[0] = 1;
        BiquadCascade(spec, 48000).process(g.data(), d2.data(), len);
        const auto g2 = resampleFir(g, 48000, 44100, true);
        compareFirs(g, 48000, g2, 44100, 20000, mag, ph);
        CHECK(mag < 0.02 && ph < 2.0, "min-phase 48k -> 44.1k: %.4f dB, %.3f us", mag, ph);
        std::printf("  min-phase resample 48k -> 44.1k: max err %.4f dB / %.3f us\n", mag, ph);
    }
    {   // not minimum phase (2000-sample delay): time-domain path keeps the delay
        std::vector<float> d(len + 2000, 0.f);
        std::copy(h.begin(), h.end(), d.begin() + 2000);
        CHECK(!isMinimumPhase(d, 44100), "delayed FIR is not minimum phase");
        const auto d2 = resampleFir(d, 44100, 48000, false);
        compareFirs(d, 44100, d2, 48000, 19000, mag, ph);
        CHECK(mag < 0.05 && ph < 1.0, "sinc 44.1k -> 48k: %.4f dB, %.3f us", mag, ph);
        std::printf("  sinc resample 44.1k -> 48k (delayed FIR): max err %.4f dB / %.3f us\n", mag, ph);
    }
}

static void testWavFromPython(const char* path) {
    WavData w; std::string err;
    if (!readWav(path, w, err)) { std::printf("  (skipping python FIR load: %s)\n", err.c_str()); return; }
    CHECK(w.channels.size() == 2 && w.channels[0].size() == 8192 && w.sampleRate == 44100, "python FIR shape");
    auto p = Processor::fromFile(path, 128, 44100, err);
    CHECK(p != nullptr, "load python FIR: %s", err.c_str());
    auto p48 = Processor::fromFile(path, 128, 48000, err);
    CHECK(p48 != nullptr, "load python FIR at 48 kHz (resampled): %s", err.c_str());
    CHECK(isMinimumPhase(w.channels[0], w.sampleRate), "python FIR should be minimum phase");
    std::printf("  loaded measured FIR from python (%zu taps, %u Hz)\n", w.channels[0].size(), w.sampleRate);
}

static void benchmark() {
    const double sr = 44100; const size_t host = 128, B = 128, pairs = 3;
    Engine e(pairs, 4096, sr);
    PeqSpec peq; for (int i = 0; i < 10; ++i) peq.bands.push_back({FilterType::Peak, 50.0 * (i + 1), 1.5, 2});
    for (size_t k = 0; k < pairs; ++k) {
        e.setProfile(k, Processor::fromFir(noise(8192, 20 + k, 0.01f), noise(8192, 30 + k, 0.01f), B));
        e.setEnabled(k, true);
    }
    std::vector<float> buf[6];
    for (auto& b : buf) b = noise(host, 5, 0.1f);
    float* p[6]; for (int i = 0; i < 6; ++i) p[i] = buf[i].data();
    const size_t iters = 20000;
    auto t0 = std::chrono::steady_clock::now();
    for (size_t i = 0; i < iters; ++i) e.process(p, 6, host);
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double perBlockUs = 1e6 * s / iters;
    const double budgetUs = 1e6 * host / sr;
    std::printf("  benchmark: %zu stereo pairs x 8192-tap FIR @ %zu-sample blocks: %.1f us/block "
                "(%.2f%% of the %.0f us real-time budget, one core)\n",
                pairs, host, perBlockUs, 100 * perBlockUs / budgetUs, budgetUs);
}

int main(int argc, char** argv) {
    std::printf("DSP tests\n");
    for (size_t B : {32, 128, 512})
        for (size_t len : {1, 100, 8192, 8195}) testConvolver(B, len);
    testBiquads();
    testParser();
    testEngine();
    testSampleConv();
    testDryWet();
    testLevelMatch();
    testExtras();
    testResample();
    if (argc > 1) testWavFromPython(argv[1]);
    benchmark();
    std::printf(failures ? "\n%d FAILURE(S)\n" : "\nALL PASS\n", failures);
    return failures ? 1 : 0;
}
