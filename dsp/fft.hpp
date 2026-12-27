// Small radix-2 complex FFT with precomputed twiddles and bit-reversal table.
// Sized once at setup; transform() never allocates.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <vector>

namespace eqr {

using cfloat = std::complex<float>;

// T = float for the real-time convolver, double for offline filter design.
template <typename T>
class BasicFFT {
public:
    using C = std::complex<T>;
    explicit BasicFFT(size_t n = 0) { init(n); }

    void init(size_t n) {
        n_ = n;
        if (n == 0) return;
        bitrev_.resize(n);
        int bits = 0;
        while ((size_t(1) << bits) < n) ++bits;
        for (size_t i = 0; i < n; ++i) {
            size_t r = 0;
            for (int b = 0; b < bits; ++b) r |= ((i >> b) & 1u) << (bits - 1 - b);
            bitrev_[i] = r;
        }
        tw_.resize(n / 2);
        for (size_t k = 0; k < n / 2; ++k) {
            double a = -2.0 * M_PI * double(k) / double(n);
            tw_[k] = C(T(std::cos(a)), T(std::sin(a)));
        }
    }

    size_t size() const { return n_; }

    // In-place. inverse=true computes the unscaled inverse (caller scales by 1/n).
    void transform(C* x, bool inverse) const {
        const size_t n = n_;
        for (size_t i = 0; i < n; ++i)
            if (i < bitrev_[i]) std::swap(x[i], x[bitrev_[i]]);
        for (size_t len = 2; len <= n; len <<= 1) {
            const size_t half = len >> 1, step = n / len;
            for (size_t i = 0; i < n; i += len) {
                for (size_t j = 0; j < half; ++j) {
                    C w = tw_[j * step];
                    if (inverse) w = std::conj(w);
                    // manual complex multiply (std::complex operator* is slow without -ffast-math)
                    const C b = x[i + j + half];
                    const C t(w.real() * b.real() - w.imag() * b.imag(),
                              w.real() * b.imag() + w.imag() * b.real());
                    const C a = x[i + j];
                    x[i + j] = C(a.real() + t.real(), a.imag() + t.imag());
                    x[i + j + half] = C(a.real() - t.real(), a.imag() - t.imag());
                }
            }
        }
    }

private:
    size_t n_ = 0;
    std::vector<size_t> bitrev_;
    std::vector<C> tw_;
};
using FFT = BasicFFT<float>;

// Largest magnitude (linear) of an FIR's frequency response, sampled finely enough
// (>= 64k bins, >= 2x the length) to catch narrow peaks.
inline double firPeakMagnitude(const std::vector<float>& h) {
    size_t n = 1;
    while (n < std::max<size_t>(65536, 2 * h.size())) n <<= 1;
    FFT fft(n);
    std::vector<cfloat> buf(n);
    for (size_t i = 0; i < h.size(); ++i) buf[i] = cfloat(h[i], 0.f);
    fft.transform(buf.data(), false);
    double peak = 0;
    for (size_t k = 0; k <= n / 2; ++k) peak = std::max(peak, double(std::abs(buf[k])));
    return peak;
}

// Complex response of an FIR at the given frequencies (fine FFT, linear interpolation between bins).
inline std::vector<std::complex<double>> firResponse(const std::vector<float>& h, double sr,
                                                     const std::vector<double>& freqs) {
    size_t n = 1;
    while (n < std::max<size_t>(65536, 2 * h.size())) n <<= 1;
    FFT fft(n);
    std::vector<cfloat> buf(n);
    for (size_t i = 0; i < h.size(); ++i) buf[i] = cfloat(h[i], 0.f);
    fft.transform(buf.data(), false);
    std::vector<std::complex<double>> out(freqs.size());
    for (size_t g = 0; g < freqs.size(); ++g) {
        const double pos = freqs[g] * double(n) / sr;
        const size_t k = std::min(size_t(pos), n / 2 - 1);
        const double t = pos - double(k);
        const std::complex<double> a(buf[k]), b(buf[k + 1]);
        out[g] = a + t * (b - a);
    }
    return out;
}

// Attenuation that keeps a stereo FIR from boosting anywhere (both channels by the same
// amount, so the balance is kept). 1 if it never boosts.
inline float firHeadroomGain(const std::vector<float>& l, const std::vector<float>& r) {
    const double pk = std::max(firPeakMagnitude(l), firPeakMagnitude(r));
    return pk > 1.0 ? float(1.0 / pk) : 1.f;
}

}  // namespace eqr
