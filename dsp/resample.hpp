// Sample-rate conversion of a correction FIR, done once when a profile loads.
//
// Minimum-phase FIRs (SoundID's zero-latency filters, measure_soundid.py's output) are
// redesigned at the new rate from their magnitude response: same magnitude, still minimum
// phase, so still zero latency. When upsampling, the band above the source's Nyquist has
// no data; the response there is held at its value just below (resampleHoldFrac).
// Other FIRs (linear or mixed phase) are resampled in the time domain with a
// Kaiser-windowed sinc, which keeps their delay.
#pragma once
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>

#include "fft.hpp"

namespace eqr {

// Fraction of the lower Nyquist below which the source response is used as is.
constexpr double resampleHoldFrac = 0.95;

namespace detail {
using cdouble = std::complex<double>;

inline size_t designSize(size_t len) {
    size_t n = 1;
    while (n < std::max<size_t>(65536, 4 * len)) n <<= 1;
    return n;
}

inline std::vector<cdouble> spectrum(const std::vector<float>& h, size_t n) {
    std::vector<cdouble> X(n);
    for (size_t i = 0; i < h.size() && i < n; ++i) X[i] = h[i];
    BasicFFT<double>(n).transform(X.data(), false);
    return X;
}

// Full n-bin minimum-phase spectrum with magnitude mag[0..n/2] (folded real cepstrum).
inline std::vector<cdouble> minPhaseSpectrum(const std::vector<double>& mag, size_t n) {
    BasicFFT<double> fft(n);
    std::vector<cdouble> c(n);
    for (size_t k = 0; k <= n / 2; ++k) c[k] = std::log(std::max(mag[k], 1e-7));  // floor at -140 dB
    for (size_t k = n / 2 + 1; k < n; ++k) c[k] = c[n - k];
    fft.transform(c.data(), true);
    const double s = 1.0 / double(n);
    c[0] = c[0].real() * s;
    c[n / 2] = c[n / 2].real() * s;
    for (size_t i = 1; i < n / 2; ++i) c[i] = 2 * s * c[i].real();
    for (size_t i = n / 2 + 1; i < n; ++i) c[i] = 0;
    fft.transform(c.data(), false);
    for (auto& v : c) v = std::exp(v);
    return c;
}

inline double besselI0(double x) {
    double sum = 1, term = 1;
    for (int k = 1; k < 64 && term > 1e-12 * sum; ++k) {
        term *= (x / (2 * k)) * (x / (2 * k));
        sum += term;
    }
    return sum;
}
}  // namespace detail

// True if h's response matches the minimum-phase response with the same magnitude
// (complex error below -30 dB over 20 Hz .. 20 kHz).
inline bool isMinimumPhase(const std::vector<float>& h, double sr) {
    const size_t n = detail::designSize(h.size());
    const auto X = detail::spectrum(h, n);
    std::vector<double> mag(n / 2 + 1);
    for (size_t k = 0; k <= n / 2; ++k) mag[k] = std::abs(X[k]);
    const auto M = detail::minPhaseSpectrum(mag, n);
    const double hi = std::min(20000.0, 0.9 * sr / 2);
    double err = 0, ref = 0;
    for (size_t k = 0; k <= n / 2; ++k) {
        const double f = double(k) * sr / double(n);
        if (f < 20 || f > hi) continue;
        err += std::norm(X[k] - M[k]);
        ref += std::norm(X[k]);
    }
    return ref > 0 && err < 1e-3 * ref;
}

// Minimum-phase redesign of h (rate `from`) at rate `to`.
inline std::vector<float> resampleFirMinPhase(const std::vector<float>& h, double from, double to) {
    const size_t outLen = std::max<size_t>(1, size_t(std::ceil(double(h.size()) * to / from)));
    const size_t n1 = detail::designSize(h.size()), n2 = detail::designSize(outLen);
    const auto X = detail::spectrum(h, n1);
    const double fHold = std::min(resampleHoldFrac * from / 2, to / 2);
    std::vector<double> mag(n2 / 2 + 1);
    for (size_t j = 0; j <= n2 / 2; ++j) {
        const double pos = std::min(double(j) * to / double(n2), fHold) * double(n1) / from;
        const size_t k = std::min(size_t(pos), n1 / 2 - 1);
        const double t = pos - double(k);
        mag[j] = (1 - t) * std::abs(X[k]) + t * std::abs(X[k + 1]);
    }
    auto M = detail::minPhaseSpectrum(mag, n2);
    BasicFFT<double>(n2).transform(M.data(), true);
    std::vector<float> out(outLen);
    for (size_t i = 0; i < outLen; ++i) out[i] = float(M[i].real() / double(n2));
    return out;
}

// Band-limited time-domain resampling (keeps the filter's delay). Cutoff at the lower Nyquist.
inline std::vector<float> resampleFirSinc(const std::vector<float>& h, double from, double to) {
    const double fc = std::min(from, to) / 2;
    const double halfWidth = 64 / (2 * fc);  // seconds: 64 zero crossings each side
    const double beta = 9;
    const double i0beta = detail::besselI0(beta);
    const size_t outLen = size_t(std::ceil((double(h.size()) / from + halfWidth) * to));
    std::vector<float> out(outLen);
    for (size_t m = 0; m < outLen; ++m) {
        const double t = double(m) / to;
        const long lo = std::max(0L, long(std::ceil((t - halfWidth) * from)));
        const long hi = std::min(long(h.size()) - 1, long(std::floor((t + halfWidth) * from)));
        double acc = 0;
        for (long n = lo; n <= hi; ++n) {
            const double u = t - double(n) / from;
            const double x = 2 * fc * u;
            const double sinc = std::abs(x) < 1e-12 ? 1.0 : std::sin(M_PI * x) / (M_PI * x);
            const double r = u / halfWidth;
            const double w = detail::besselI0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0beta;
            acc += h[size_t(n)] * sinc * w;
        }
        out[m] = float(acc * 2 * fc / to);  // 2fc/from (kernel) * from/to (keeps the discrete gain)
    }
    return out;
}

inline std::vector<float> resampleFir(const std::vector<float>& h, double from, double to, bool minPhase) {
    return minPhase ? resampleFirMinPhase(h, from, to) : resampleFirSinc(h, from, to);
}

}  // namespace eqr
