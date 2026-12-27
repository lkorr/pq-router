#!/usr/bin/env python3
"""
Measure a SoundID Reference correction as a black box and turn it into an FIR.

How it works
------------
A log sweep is played into Windows (default: "Voicemeeter Input") and the
interface's digital loopback is recorded. That is done twice: once with SoundID's
calibration ON and once BYPASSED. Dividing the two captures cancels the sweep,
Voicemeeter and the loopback path, leaving only SoundID's correction:

    R(f) = Y_on(f) / Y_off(f)

|R| does not depend on when each recording started, so run-to-run latency jitter
doesn't matter. The FIR is built as a minimum-phase filter from |R| (SoundID's
Zero Latency mode is expected to be minimum-phase); the script reports how
closely the measured phase agrees, so that assumption is checked, not trusted.

Usage
-----
  python measure_soundid.py devices
  python measure_soundid.py measure --name speakers   (prompts you to toggle SoundID)
  python measure_soundid.py verify  --name speakers   (re-measures the chain now and
                                                        compares it to the saved SoundID-on capture)
  python measure_soundid.py selftest                  (no audio hardware; checks the math)

Outputs go to ./captures/<name>/ (raw WAVs) and ../profiles/<name>.wav
(stereo float32 FIR: ch1 = left correction, ch2 = right correction).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import signal

HERE = Path(__file__).resolve().parent
PROFILES = HERE.parent / "profiles"
CAPTURES = HERE / "captures"

F_LO, F_HI = 20.0, 20000.0


# ----------------------------------------------------------------------------- signals
def log_sweep(sr: int, seconds: float, f1=10.0, f2=None, level_db=-12.0, fade=0.05):
    f2 = f2 or 0.48 * sr
    t = np.arange(int(seconds * sr)) / sr
    k = np.log(f2 / f1)
    x = np.sin(2 * np.pi * f1 * seconds / k * (np.exp(t * k / seconds) - 1.0))
    n = int(fade * sr)
    win = np.ones_like(x)
    win[:n] = 0.5 - 0.5 * np.cos(np.pi * np.arange(n) / n)
    win[-n:] = win[:n][::-1]
    return (x * win * 10 ** (level_db / 20)).astype(np.float64)


def next_pow2(n: int) -> int:
    return 1 << (int(n) - 1).bit_length()


# ----------------------------------------------------------------------------- analysis
def transfer_ratio(y_on: np.ndarray, y_off: np.ndarray, nfft: int, sr: int):
    """Per-channel complex ratio Y_on/Y_off, regularized outside F_LO..F_HI."""
    f = np.fft.rfftfreq(nfft, 1 / sr)
    Yon = np.fft.rfft(y_on, nfft, axis=0)
    Yoff = np.fft.rfft(y_off, nfft, axis=0)
    eps = 1e-12 * np.max(np.abs(Yoff) ** 2, axis=0, keepdims=True)
    R = Yon * np.conj(Yoff) / (np.abs(Yoff) ** 2 + eps)
    # Outside the band the ratio is noise: clamp magnitude to the band edges.
    lo = np.searchsorted(f, F_LO)
    hi = np.searchsorted(f, F_HI)
    mag = np.abs(R)
    mag[:lo] = mag[lo]
    mag[hi:] = mag[hi - 1]
    return f, R, mag


def remove_delay(f, R, sr):
    """Remove the pure delay from R (fit linear phase over 100 Hz..10 kHz, weighted)."""
    out = np.empty_like(R)
    delays = []
    band = (f > 100) & (f < 10000)
    for c in range(R.shape[1]):
        ph = np.unwrap(np.angle(R[:, c]))
        w = np.abs(R[band, c])
        A = np.vstack([f[band], np.ones(band.sum())]).T
        slope, _ = np.linalg.lstsq(A * w[:, None], ph[band] * w, rcond=None)[0]
        tau = -slope / (2 * np.pi)
        delays.append(tau)
        out[:, c] = R[:, c] * np.exp(2j * np.pi * f * tau)
    return out, delays


def min_phase_from_mag(mag: np.ndarray, nfft: int) -> np.ndarray:
    """Minimum-phase spectrum (rfft layout) from a magnitude, via the real cepstrum."""
    full = np.concatenate([mag, mag[-2:0:-1]])
    logm = np.log(np.maximum(full, 1e-8))
    cep = np.fft.ifft(logm).real
    fold = np.zeros(nfft)
    fold[0] = cep[0]
    fold[1 : nfft // 2] = 2 * cep[1 : nfft // 2]
    fold[nfft // 2] = cep[nfft // 2]
    return np.exp(np.fft.fft(fold))[: nfft // 2 + 1]


def design_fir(mag: np.ndarray, nfft: int, taps: int) -> np.ndarray:
    """Truncated, tail-windowed minimum-phase FIR (taps x channels)."""
    firs = []
    for c in range(mag.shape[1]):
        H = min_phase_from_mag(mag[:, c], nfft)
        h = np.fft.irfft(H, nfft)[:taps]
        tail = taps // 4
        h[-tail:] *= 0.5 + 0.5 * np.cos(np.pi * np.arange(tail) / tail)
        firs.append(h)
    return np.stack(firs, axis=1)


def smooth_octave(f, x_db, frac=12):
    out = np.empty_like(x_db)
    for i, fc in enumerate(f):
        if fc <= 0:
            out[i] = x_db[i]
            continue
        lo, hi = fc * 2 ** (-0.5 / frac), fc * 2 ** (0.5 / frac)
        a, b = np.searchsorted(f, lo), np.searchsorted(f, hi, side="right")
        out[i] = x_db[a:max(b, a + 1)].mean()
    return out


def report(f, target_R, fir, sr, nfft, label=""):
    """Compare an FIR against the measured (delay-removed) correction."""
    H = np.fft.rfft(fir, nfft, axis=0)
    band = (f >= F_LO) & (f <= F_HI)
    # Fit one pure delay to the ratio FIR/measured and remove it: what's left is the real mismatch.
    ratio, _ = remove_delay(f, H / target_R, sr)
    res = {}
    for c in range(fir.shape[1]):
        err_db = 20 * np.log10(np.abs(ratio[:, c]))
        err_sm = smooth_octave(f[band], err_db[band], 24)
        dph = np.angle(ratio[:, c], deg=True)
        mid = (f > 50) & (f < 15000)
        res[f"ch{c+1}"] = {
            "max_abs_err_db_raw": float(np.max(np.abs(err_db[band]))),
            "max_abs_err_db_1_24oct": float(np.max(np.abs(err_sm))),
            "rms_err_db": float(np.sqrt(np.mean(err_db[band] ** 2))),
            "max_phase_err_deg_50_15k": float(np.max(np.abs(dph[mid]))),
        }
    if label:
        print(f"\n[{label}]")
    for ch, r in res.items():
        print(
            f"  {ch}: magnitude max |err| {r['max_abs_err_db_1_24oct']:.3f} dB (1/24 oct), "
            f"{r['max_abs_err_db_raw']:.3f} dB raw, rms {r['rms_err_db']:.3f} dB; "
            f"phase max |err| {r['max_phase_err_deg_50_15k']:.2f} deg (50 Hz-15 kHz)"
        )
    return res


# ----------------------------------------------------------------------------- audio I/O
def _sd():
    import sounddevice as sd  # imported lazily so selftest runs without PortAudio
    return sd


def find_device(name: str, kind: str, hostapi: str | None):
    sd = _sd()
    want = name.lower()
    for i, d in enumerate(sd.query_devices()):
        api = sd.query_hostapis(d["hostapi"])["name"]
        if hostapi and hostapi.lower() not in api.lower():
            continue
        ch = d["max_output_channels"] if kind == "output" else d["max_input_channels"]
        if ch > 0 and want in d["name"].lower():
            return i, d, api
    raise SystemExit(f"No {kind} device matching '{name}'" + (f" on {hostapi}" if hostapi else ""))


def play_record(x, sr, play_dev, rec_dev, rec_channels, hostapi, tail=1.5, pre=0.5):
    """Play mono x on both output channels, record the loopback on separate devices."""
    sd = _sd()
    pi, pd, papi = find_device(play_dev, "output", hostapi)
    ri, rd, rapi = find_device(rec_dev, "input", hostapi)
    out = np.zeros((int(pre * sr) + len(x) + int(tail * sr), 2), np.float32)
    out[int(pre * sr) : int(pre * sr) + len(x), :] = x[:, None]
    rec = np.zeros((len(out) + int(0.5 * sr), max(rec_channels) + 1), np.float32)
    pos = {"p": 0, "r": 0}

    def ocb(outdata, frames, t, status):
        a = pos["p"]
        chunk = out[a : a + frames]
        outdata[: len(chunk)] = chunk
        outdata[len(chunk) :] = 0
        pos["p"] += frames

    def icb(indata, frames, t, status):
        a = pos["r"]
        n = min(frames, len(rec) - a)
        if n > 0:
            rec[a : a + n] = indata[:n, : rec.shape[1]]
        pos["r"] += frames

    print(f"  play  -> [{papi}] {pd['name']}\n  record <- [{rapi}] {rd['name']} ch {rec_channels}")
    with sd.InputStream(device=ri, channels=rec.shape[1], samplerate=sr, callback=icb), \
         sd.OutputStream(device=pi, channels=2, samplerate=sr, callback=ocb):
        sd.sleep(int(1000 * len(rec) / sr) + 300)
    y = rec[:, rec_channels].astype(np.float64)
    peak = np.max(np.abs(y))
    if peak < 1e-4:
        raise SystemExit("Recorded silence: check the loopback routing (Mix C) and device names.")
    if peak > 0.98:
        raise SystemExit("Recording clipped: lower --level.")
    return y


def capture(args, sr, x, tag):
    ys = [play_record(x, sr, args.play, args.rec, args.rec_ch, args.hostapi) for _ in range(args.avg)]
    n = min(len(y) for y in ys)
    return np.mean([y[:n] for y in ys], axis=0)


def save_wav(path: Path, data, sr):
    import soundfile as sf
    path.parent.mkdir(parents=True, exist_ok=True)
    sf.write(str(path), np.asarray(data, np.float32), sr, subtype="FLOAT")


def load_wav(path: Path):
    import soundfile as sf
    d, sr = sf.read(str(path), dtype="float64", always_2d=True)
    return d, sr


# ----------------------------------------------------------------------------- commands
def finish(name, y_on, y_off, sr, taps, out_dir: Path):
    n = max(len(y_on), len(y_off))
    y_on = np.pad(y_on, ((0, n - len(y_on)), (0, 0)))
    y_off = np.pad(y_off, ((0, n - len(y_off)), (0, 0)))
    nfft = next_pow2(4 * n)
    f, R, mag = transfer_ratio(y_on, y_off, nfft, sr)
    _, delays = remove_delay(f, R, sr)
    fir = design_fir(mag, nfft, taps)
    stats = report(f, R, fir, sr, nfft, label=f"{name}: {taps}-tap min-phase FIR vs measured SoundID correction")
    gain_db = [float(20 * np.log10(np.mean(mag[(f > 500) & (f < 2000), c]))) for c in range(mag.shape[1])]
    print(f"  broadband gain around 1 kHz: {', '.join(f'{g:+.2f} dB' for g in gain_db)}")
    worst_phase = max(v["max_phase_err_deg_50_15k"] for v in stats.values())
    if worst_phase > 10:
        print("  NOTE: phase differs from minimum phase by >10 deg. SoundID may not be in Zero Latency mode,"
              " or the bypass capture changed level/latency mid-sweep. Re-check and re-measure.")
    out = out_dir / f"{name}.wav"
    save_wav(out, fir, sr)
    meta = {"name": name, "sr": sr, "taps": taps, "delay_s": delays, "gain_db_1k": gain_db, "match": stats}
    (out_dir / f"{name}.json").write_text(json.dumps(meta, indent=2))
    print(f"  wrote {out}")
    return stats


def cmd_measure(args):
    sr = args.sr
    x = log_sweep(sr, args.seconds, level_db=args.level)
    d = CAPTURES / args.name
    print(f"\n== {args.name} ==")
    print("SoundID calibration ON for this output (correct preset selected). Press Enter to record.")
    input()
    y_on = capture(args, sr, x, "on")
    save_wav(d / "on.wav", y_on, sr)
    print("Now BYPASS SoundID (click 'Calibration Enabled' so it reads Disabled). Press Enter to record.")
    input()
    y_off = capture(args, sr, x, "off")
    save_wav(d / "off.wav", y_off, sr)
    save_wav(d / "sweep.wav", x, sr)
    finish(args.name, y_on, y_off, sr, args.taps, PROFILES)


def cmd_rebuild(args):
    d = CAPTURES / args.name
    y_on, sr = load_wav(d / "on.wav")
    y_off, _ = load_wav(d / "off.wav")
    finish(args.name, y_on, y_off, sr, args.taps, PROFILES)


def cmd_verify(args):
    """Capture the chain now (e.g. EQ Router on, SoundID off) and compare it to the saved SoundID-on capture."""
    d = CAPTURES / args.name
    y_on, sr = load_wav(d / "on.wav")
    x = log_sweep(sr, args.seconds, level_db=args.level)
    print(f"\n== verify {args.name}: set the chain to the configuration under test, press Enter ==")
    input()
    y_new = capture(args, sr, x, "verify")
    save_wav(d / "verify.wav", y_new, sr)
    n = max(len(y_on), len(y_new))
    y_on = np.pad(y_on, ((0, n - len(y_on)), (0, 0)))
    y_new = np.pad(y_new, ((0, n - len(y_new)), (0, 0)))
    nfft = next_pow2(4 * n)
    f, R, mag = transfer_ratio(y_new, y_on, nfft, sr)  # ~1 everywhere if they match
    Rz, _ = remove_delay(f, R, sr)
    band = (f >= F_LO) & (f <= F_HI)
    mid = (f > 50) & (f < 15000)
    for c in range(Rz.shape[1]):
        e = 20 * np.log10(np.abs(Rz[band, c]))
        p = np.angle(Rz[mid, c], deg=True)
        print(f"  ch{c+1}: max |diff| {np.max(np.abs(smooth_octave(f[band], e, 24))):.3f} dB (1/24 oct), "
              f"rms {np.sqrt(np.mean(e**2)):.3f} dB, max phase diff {np.max(np.abs(p)):.2f} deg")


def cmd_devices(args):
    sd = _sd()
    for i, d in enumerate(sd.query_devices()):
        api = sd.query_hostapis(d["hostapi"])["name"]
        print(f"{i:3d} [{api}] {d['name']}  in={d['max_input_channels']} out={d['max_output_channels']}")


def cmd_selftest(args):
    """Simulate the chain: random latency per run, a known minimum-phase EQ, a little noise."""
    rng = np.random.default_rng(1)
    sr = 44100
    x = log_sweep(sr, 4.0)
    # A believable correction: low-shelf cut, two peaks, HF tilt (all min-phase biquads).
    def peq(fc, g, q):
        A = 10 ** (g / 40); w = 2 * np.pi * fc / sr; al = np.sin(w) / (2 * q)
        b = [1 + al * A, -2 * np.cos(w), 1 - al * A]; a = [1 + al / A, -2 * np.cos(w), 1 - al / A]
        return np.array(b) / a[0], np.array(a) / a[0]
    sos = [peq(63, 6.5, 4.0), peq(110, -9.0, 3.0), peq(2400, 2.5, 1.2), peq(9000, -3.0, 0.7)]
    def chain(sig, eq, lat):
        y = np.concatenate([np.zeros(lat), sig, np.zeros(sr)])
        if eq:
            for b, a in sos:
                y = signal.lfilter(b, a, y)
            y *= 10 ** (-6 / 20)  # SoundID output gain
        return np.stack([y, 0.97 * y], 1) + 1e-6 * rng.standard_normal((len(y), 2))
    y_on = chain(x, True, 1234)
    y_off = chain(x, False, 1777)  # different latency on purpose
    out = HERE / "selftest_out"
    stats = finish("selftest", y_on, y_off, sr, 8192, out)
    ok = all(v["max_abs_err_db_1_24oct"] < 0.1 and v["max_phase_err_deg_50_15k"] < 2 for v in stats.values())
    print("\nSELFTEST", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(sp):
        sp.add_argument("--name", required=True, help="profile name, e.g. speakers or hd600")
        sp.add_argument("--play", default="Voicemeeter Input", help="playback device name (substring)")
        sp.add_argument("--rec", default="Loopback", help="loopback capture device name (substring)")
        sp.add_argument("--rec-ch", type=int, nargs=2, default=[0, 1], help="capture channel indices (L R)")
        sp.add_argument("--hostapi", default="Windows WASAPI", help="host API substring, or ''")
        sp.add_argument("--sr", type=int, default=44100)
        sp.add_argument("--seconds", type=float, default=8.0)
        sp.add_argument("--level", type=float, default=-12.0, help="sweep level dBFS")
        sp.add_argument("--avg", type=int, default=2, help="averages per capture")
        sp.add_argument("--taps", type=int, default=8192)

    for name, fn in [("measure", cmd_measure), ("verify", cmd_verify)]:
        sp = sub.add_parser(name); common(sp); sp.set_defaults(fn=fn)
    sp = sub.add_parser("rebuild"); sp.add_argument("--name", required=True)
    sp.add_argument("--taps", type=int, default=8192); sp.set_defaults(fn=cmd_rebuild)
    sub.add_parser("devices").set_defaults(fn=cmd_devices)
    sub.add_parser("selftest").set_defaults(fn=cmd_selftest)
    args = p.parse_args()
    if getattr(args, "hostapi", None) == "":
        args.hostapi = None
    args.fn(args)


if __name__ == "__main__":
    main()
