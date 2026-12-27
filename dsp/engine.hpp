// The real-time engine: one Slot per stereo output pair (outputs 1/2, 3/4, 5/6...).
//
// Threading model
//   * Audio thread: Engine::process() only. Never allocates, locks or frees.
//   * Control thread: builds Processor objects (allocates), hands them over with
//     Engine::setProfile(), toggles with setEnabled(), and calls collectGarbage()
//     to free processors the audio thread has finished with.
//
// Switching profiles crossfades old -> new over ~10 ms; enabling/disabling ramps
// between dry and corrected. Processors keep running while bypassed, so turning a
// profile back on is click-free. The dry path is attenuated to the corrected signal's
// loudness (Processor::dryGain), so bypass and dry/wet are loudness-matched.
#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "biquad.hpp"
#include "convolver.hpp"
#include "resample.hpp"
#include "wav.hpp"

namespace eqr {

// A loaded correction for one stereo pair: optional FIR, optional PEQ, run in that order.
class Processor {
public:
    std::string name;

    // block: processing block size (power of two). sr: device sample rate.
    static std::unique_ptr<Processor> fromFile(const std::filesystem::path& path, size_t block, double sr,
                                               std::string& err) {
        auto p = std::make_unique<Processor>();
        p->block_ = block;
        const std::string ext = upper(path.extension().string());
        const auto u8 = path.filename().u8string();
        p->name.assign(u8.begin(), u8.end());
        if (ext == ".WAV") {
            WavData w;
            if (!readWav(path, w, err)) return nullptr;
            if (w.channels.empty() || w.channels[0].empty()) { err = p->name + ": empty FIR"; return nullptr; }
            std::vector<float> l = w.channels[0];
            std::vector<float> r = w.channels.size() > 1 ? w.channels[1] : w.channels[0];
            if (std::abs(double(w.sampleRate) - sr) > 0.5) {
                // Same method for both channels so their relative phase is kept.
                const bool mp = isMinimumPhase(l, w.sampleRate) && isMinimumPhase(r, w.sampleRate);
                l = resampleFir(l, w.sampleRate, sr, mp);
                r = resampleFir(r, w.sampleRate, sr, mp);
            }
            // Like a PEQ preamp: never boost above unity.
            const float headroom = firHeadroomGain(l, r);
            for (float& v : l) v *= headroom;
            for (float& v : r) v *= headroom;
            p->respL_ = firResponse(l, sr, loudnessGrid());
            p->respR_ = firResponse(r, sr, loudnessGrid());
            p->dryGain_ = loudnessMatch(p->respL_, p->respR_, sr);
            p->conv_ = std::make_unique<StereoConvolver>(block, l, r);
        } else {
            PeqSpec spec;
            if (!loadPeqFile(path, spec, err)) return nullptr;
            p->setPeq(spec, sr);
        }
        return p;
    }

    static std::unique_ptr<Processor> fromPeq(const PeqSpec& spec, size_t block, double sr) {
        auto p = std::make_unique<Processor>();
        p->block_ = block;
        p->setPeq(spec, sr);
        return p;
    }

    // Extra bands run after a profile whose response is baseL/baseR (responseL/R of its
    // processor; empty = no profile), with the gain that keeps the sum from boosting
    // (extrasGain). Its dryGain is the loudness of profile and extras together.
    static std::unique_ptr<Processor> extras(const std::vector<std::complex<double>>& baseL,
                                             const std::vector<std::complex<double>>& baseR,
                                             const std::vector<PeqBand>& bands, size_t block, double sr) {
        auto p = std::make_unique<Processor>();
        p->block_ = block;
        std::vector<std::complex<double>> H;
        const double g = extrasGain(loudnessGrid(), baseL, baseR, bands, sr, H);
        p->peq_ = BiquadCascade(PeqSpec{20 * std::log10(g), bands}, sr);
        p->respL_.resize(H.size());
        p->respR_.resize(H.size());
        for (size_t i = 0; i < H.size(); ++i) {
            p->respL_[i] = g * H[i] * (baseL.empty() ? 1.0 : baseL[i]);
            p->respR_[i] = g * H[i] * (baseR.empty() ? 1.0 : baseR[i]);
        }
        p->dryGain_ = loudnessMatch(p->respL_, p->respR_, sr);
        return p;
    }

    // Gain the engine applies to the dry signal (bypassed or dry/wet blend) so that
    // toggling and dry/wet compare tone, not loudness: the correction's K-weighted
    // loudness change for pink noise (preamp / FIR headroom included). Never boosts.
    float dryGain() const { return dryGain_; }
    // Complex response on the 480-point 20 Hz - 20 kHz log grid (for extras' auto gain).
    const std::vector<std::complex<double>>& responseL() const { return respL_; }
    const std::vector<std::complex<double>>& responseR() const { return respR_; }
    static std::unique_ptr<Processor> fromFir(const std::vector<float>& l, const std::vector<float>& r, size_t block) {
        auto p = std::make_unique<Processor>();
        p->block_ = block;
        p->conv_ = std::make_unique<StereoConvolver>(block, l, r);
        return p;
    }

    // n must be a multiple of the block size.
    void process(float* L, float* R, size_t n) {
        if (conv_)
            for (size_t o = 0; o < n; o += block_) conv_->processBlock(L + o, R + o);
        if (!peq_.empty()) peq_.process(L, R, n);
    }

    size_t block() const { return block_; }
    // Samples a freshly built processor runs on the live signal before it is faded in: the FIR
    // history, or for a PEQ enough for low bands to settle from zero state (~20 ms), so
    // dragging a band in the editor doesn't thump.
    size_t warmup() const {
        if (conv_) return conv_->partitions() * conv_->blockSize();
        return peq_.empty() ? 0 : 1024;
    }

private:
    static const std::vector<double>& loudnessGrid() {
        static const std::vector<double> g = logGrid(480);
        return g;
    }
    static float loudnessMatch(const std::vector<std::complex<double>>& L, const std::vector<std::complex<double>>& R,
                               double sr) {
        std::vector<double> pl(L.size()), pr(R.size());
        for (size_t i = 0; i < L.size(); ++i) { pl[i] = std::norm(L[i]); pr[i] = std::norm(R[i]); }
        return float(std::min(1.0, loudnessGain(loudnessGrid(), pl, pr, sr)));
    }
    void setPeq(const PeqSpec& spec, double sr) {
        peq_ = BiquadCascade(spec, sr);
        const auto& f = loudnessGrid();
        std::vector<BiquadCoefs> bq;
        for (const auto& b : spec.bands) bq.push_back(designBiquad(b, sr));
        respL_.assign(f.size(), std::pow(10.0, spec.preampDb / 20.0));
        for (size_t i = 0; i < f.size(); ++i)
            for (const auto& q : bq) respL_[i] *= evalBiquad(q, f[i], sr);
        respR_ = respL_;
        dryGain_ = loudnessMatch(respL_, respR_, sr);
    }

    size_t block_ = 0;
    float dryGain_ = 1.f;
    std::vector<std::complex<double>> respL_, respR_;
    std::unique_ptr<StereoConvolver> conv_;
    BiquadCascade peq_;
};

// Single-producer single-consumer ring of pointers (audio thread -> control thread).
template <typename T, size_t N>
class SpscRing {
public:
    bool push(T v) {
        const size_t h = head_.load(std::memory_order_relaxed);
        const size_t n = (h + 1) % N;
        if (n == tail_.load(std::memory_order_acquire)) return false;
        buf_[h] = v;
        head_.store(n, std::memory_order_release);
        return true;
    }
    bool pop(T& v) {
        const size_t t = tail_.load(std::memory_order_relaxed);
        if (t == head_.load(std::memory_order_acquire)) return false;
        v = buf_[t];
        tail_.store((t + 1) % N, std::memory_order_release);
        return true;
    }
private:
    T buf_[N]{};
    std::atomic<size_t> head_{0}, tail_{0};
};

// Largest power of two (<= cap) that divides the host buffer size: zero added latency.
inline size_t chooseBlock(size_t hostFrames, size_t cap = 512) {
    size_t b = 1;
    while (b * 2 <= cap && hostFrames % (b * 2) == 0) b *= 2;
    return b;
}

class Engine {
public:
    Engine(size_t numPairs, size_t maxFrames, double sampleRate)
        : slots_(numPairs), maxFrames_(maxFrames), sr_(sampleRate),
          fadeLen_(std::max<size_t>(1, size_t(sampleRate * 0.010))) {
        for (auto& s : slots_) {
            s.dryL.assign(maxFrames, 0.f); s.dryR.assign(maxFrames, 0.f);
            for (Stage* st : {&s.base, &s.extra}) { st->oldL.assign(maxFrames, 0.f); st->oldR.assign(maxFrames, 0.f); }
        }
    }
    ~Engine() {
        for (auto& s : slots_)
            for (Stage* st : {&s.base, &s.extra}) {
                delete st->cur; delete st->prev;
                Processor* in = st->incoming.exchange(nullptr);
                if (in != &clearMarker_) delete in;
            }
        collectGarbage();
    }

    size_t numPairs() const { return slots_.size(); }
    double sampleRate() const { return sr_; }
    size_t maxFrames() const { return maxFrames_; }

    // ---- control thread -------------------------------------------------------------
    // Takes ownership. nullptr means "no correction loaded" (pure passthrough).
    void setProfile(size_t pair, std::unique_ptr<Processor> p) {
        if (pair < slots_.size()) hand(slots_[pair].base, std::move(p));
    }
    // Extra filters, run after the profile (Processor::extras). Their processor's dryGain
    // replaces the profile's, so they must be rebuilt whenever the profile changes.
    // nullptr = none.
    void setExtras(size_t pair, std::unique_ptr<Processor> p) {
        if (pair < slots_.size()) hand(slots_[pair].extra, std::move(p));
    }
    void setEnabled(size_t pair, bool on) {
        if (pair < slots_.size()) slots_[pair].enabled.store(on, std::memory_order_release);
    }
    // Dry/wet amount while enabled: 0 = dry, 1 = fully corrected. Ramped on the audio thread.
    void setWet(size_t pair, float wet) {
        if (pair < slots_.size()) slots_[pair].wet.store(std::clamp(wet, 0.f, 1.f), std::memory_order_release);
    }
    bool enabled(size_t pair) const { return pair < slots_.size() && slots_[pair].enabled.load(); }
    // Audio thread: true if the last process() left this pair fully bypassed (output == input).
    bool wasIdle(size_t pair) const { return pair >= slots_.size() || slots_[pair].lastIdle; }

    void collectGarbage() {
        Processor* p;
        while (retired_.pop(p)) delete p;
    }

    // ---- audio thread -----------------------------------------------------------------
    // ch: per-channel float buffers (n frames). Pair k uses channels 2k and 2k+1.
    // n must be a multiple of every loaded processor's block size (true when the
    // processors were built with chooseBlock(n)) and <= maxFrames.
    void process(float* const* ch, size_t numChannels, size_t n) {
        for (size_t k = 0; k < slots_.size() && 2 * k + 1 < numChannels; ++k)
            processSlot(slots_[k], ch[2 * k], ch[2 * k + 1], n);
    }

private:
    // A processor replaced by crossfading: the old one keeps running until the new one's
    // history is full (Processor::warmup), then fades out.
    struct Stage {
        std::atomic<Processor*> incoming{nullptr};
        Processor* cur = nullptr;
        Processor* prev = nullptr;
        size_t xfade = 0;   // samples into the prev->cur crossfade
        size_t xfadeLen = 1;
        bool fading = false;  // crossfading from prev (or from passthrough when there was none)
        std::vector<float> oldL, oldR;
    };
    struct Slot {
        Stage base, extra;  // the profile, then the extra filters
        std::atomic<bool> enabled{false};
        std::atomic<float> wet{1.f};
        float mix = 0.f;    // current wet amount (ramps toward enabled ? 1 : 0)
        float dryGain = 1.f;  // current level-match gain on the dry path (ramps toward the processors' dryGain)
        bool lastIdle = true;
        std::vector<float> dryL, dryR;
    };

    void hand(Stage& st, std::unique_ptr<Processor> p) {
        Processor* raw = p ? p.release() : &clearMarker_;
        Processor* stale = st.incoming.exchange(raw, std::memory_order_acq_rel);
        if (stale && stale != &clearMarker_) delete stale;  // never seen by the audio thread
    }

    void retire(Processor* p) {
        if (p && !retired_.push(p)) { /* ring full: leak rather than free on the audio thread */ }
    }

    // audible: the wet path is being heard. A processor arriving where there was none then fades
    // in from passthrough once warm; otherwise the dry->wet ramp covers its start.
    void take(Stage& st, bool audible) {
        if (Processor* in = st.incoming.exchange(nullptr, std::memory_order_acq_rel)) {
            if (st.prev) retire(st.prev);  // a crossfade was still running: drop its source
            st.prev = st.cur;
            st.cur = (in == &clearMarker_) ? nullptr : in;
            st.xfade = 0;
            // Run the old processor until the new one's FIR history is full, then fade.
            st.xfadeLen = (st.cur ? st.cur->warmup() : 0) + fadeLen_;
            st.fading = st.prev || (st.cur && audible);
        }
    }

    // Runs the stage in place on L/R (no processor = passthrough), crossfading from the previous one.
    void run(Stage& st, float* L, float* R, size_t n) {
        if (st.fading) {
            std::copy(L, L + n, st.oldL.begin());
            std::copy(R, R + n, st.oldR.begin());
            if (st.prev) st.prev->process(st.oldL.data(), st.oldR.data(), n);
        }
        if (st.cur) st.cur->process(L, R, n);
        if (!st.fading) return;
        const float inv = 1.f / float(fadeLen_);
        const size_t hold = st.xfadeLen - fadeLen_;  // old processor only, while new warms up
        for (size_t i = 0; i < n; ++i) {
            const size_t t = st.xfade + i;
            const float g = t < hold ? 0.f : std::min(1.f, float(t - hold) * inv);
            L[i] = st.oldL[i] + g * (L[i] - st.oldL[i]);
            R[i] = st.oldR[i] + g * (R[i] - st.oldR[i]);
        }
        st.xfade += n;
        if (st.xfade >= st.xfadeLen) {
            retire(st.prev);
            st.prev = nullptr;
            st.fading = false;
        }
    }

    void processSlot(Slot& s, float* L, float* R, size_t n) {
        take(s.base, s.mix > 0.f);
        take(s.extra, s.mix > 0.f);
        const float target = s.enabled.load(std::memory_order_acquire) ? s.wet.load(std::memory_order_acquire) : 0.f;
        const float dryTarget = s.extra.cur ? s.extra.cur->dryGain() : s.base.cur ? s.base.cur->dryGain() : 1.f;
        const bool idle = s.mix == 0.f && target == 0.f && !s.base.fading && !s.extra.fading && s.dryGain == 1.f &&
                          dryTarget == 1.f;
        s.lastIdle = idle;

        std::copy(L, L + n, s.dryL.begin());
        std::copy(R, R + n, s.dryR.begin());
        if (s.dryGain != 1.f || dryTarget != 1.f) {  // level-matched dry path
            const float step = 1.f / float(fadeLen_);
            float dg = s.dryGain;
            for (size_t i = 0; i < n; ++i) {
                dg = dryTarget > dg ? std::min(dryTarget, dg + step) : std::max(dryTarget, dg - step);
                s.dryL[i] *= dg;
                s.dryR[i] *= dg;
            }
            s.dryGain = dg;
        }

        // Keep processors warm even while bypassed so re-enabling is seamless.
        run(s.base, L, R, n);  // wet now in L/R (dry if no processor)
        run(s.extra, L, R, n);

        if (idle) {  // fully bypassed: output dry
            std::copy(s.dryL.begin(), s.dryL.begin() + n, L);
            std::copy(s.dryR.begin(), s.dryR.begin() + n, R);
            return;
        }
        if (s.mix == 1.f && target == 1.f) return;  // fully on: output is already wet

        const float step = 1.f / float(fadeLen_);
        float m = s.mix;
        for (size_t i = 0; i < n; ++i) {
            m = target > m ? std::min(target, m + step) : std::max(target, m - step);
            L[i] = s.dryL[i] + m * (L[i] - s.dryL[i]);
            R[i] = s.dryR[i] + m * (R[i] - s.dryR[i]);
        }
        s.mix = m;
    }

    std::vector<Slot> slots_;
    size_t maxFrames_;
    double sr_;
    size_t fadeLen_;
    SpscRing<Processor*, 64> retired_;
    Processor clearMarker_;  // sentinel meaning "unload"
};

}  // namespace eqr
