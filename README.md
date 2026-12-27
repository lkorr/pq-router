# EQ Router

Per-output correction for the Scarlett 4i4: speakers on outputs 1-2, headphones on 3-4,
both corrected at the same time, each with its own profile, toggled and switched on the fly.

Three parts:

| Part | What it does |
|---|---|
| `measure/measure_soundid.py` | Sweeps the current SoundID chain on vs. bypassed and turns the difference into a correction FIR (`profiles/<name>.wav`). Also verifies a replacement against the saved SoundID capture. |
| `driver/` → `eqrouter_asio.dll` | An ASIO driver called **EQ Router** that wraps *Focusrite USB ASIO*. Voicemeeter uses it as A1. It filters each output pair in place inside the audio callback: one clock, no resampling, no added buffering. |
| `app/` → `eqrouter.exe` | Control window: per-pair on/off, profile browser, dry/wet, live response curves and output meters. Lives in the tray when closed; hotkeys below. |

DSP: zero-latency uniformly partitioned convolution (stereo pair per FFT) and/or biquads.
Measured on one core: 3 stereo pairs × 8192-tap FIR at 128-sample buffers ≈ 2% CPU.

## 1. Measure the SoundID corrections

```
pip install numpy scipy sounddevice soundfile
cd measure
python measure_soundid.py devices          # find the 4i4 loopback capture device name
```

The sweep plays into **Voicemeeter Input** (the Windows default) and is recorded from the 4i4's
digital **Loopback** input. In Focusrite Control 2 → Routing, *Loopback* currently takes Mix C.

**Speakers**
1. SoundID: select the speaker preset (Output 1 & Output 2), Zero Latency filter.
2. Focusrite Control 2 → Routing → Loopback → *Playback (DAW) → Playback 1-2*.
3. `python measure_soundid.py measure --name speakers --rec "Loopback"`
   It asks you to record with Calibration **Enabled**, then again with it **Disabled**.

**Headphones**
1. SoundID: select the HD 600 preset (Output 3 & Output 4).
2. Loopback → *Playback 3-4*.
3. `python measure_soundid.py measure --name hd600 --rec "Loopback"`

Each run prints how well the FIR matches what was measured (magnitude error in dB, phase
error in degrees), so check it there. Expect a few hundredths of a dB. If it warns that phase
differs from minimum phase, SoundID wasn't in Zero Latency mode or something changed between
the two captures; re-measure.

Keep other audio quiet while measuring (mic strips muted, nothing else playing).

Note on level: if SoundID still applies its output volume while bypassed, that volume is
not part of the measured correction; `verify` (step 4) will show it as a flat offset.

## 2. Build (Windows, Visual Studio 2022)

1. Download the free **ASIO SDK** from Steinberg (steinberg.net/developers) and unzip it.
2. From a Developer PowerShell:
   ```
   cmake -B build -A x64 -DASIOSDK_DIR="C:\path\to\asiosdk"
   cmake --build build --config Release
   build\Release\eqr_tests.exe                     # DSP tests + benchmark
   ```
3. Register the driver (**admin** terminal):
   ```
   regsvr32 build\Release\eqrouter_asio.dll
   ```
   (Unregister: `regsvr32 /u ...`.) It wraps "Focusrite USB ASIO" by default; to wrap another
   driver set `HKCU\Software\EQRouter\TargetDriver` to its ASIO name.

## 3. Switch over

1. Copy `profiles\speakers.wav` and `profiles\hd600.wav` to `%APPDATA%\EQRouter\profiles`
   (the app has an *Open profiles folder* button).
2. Quit the SoundID standalone app from its tray icon.
3. Voicemeeter x64: A1 → ASIO → **EQ Router**. Keep A1 *Stereo Repeat* on (it feeds outputs 3-4).
4. Run `eqrouter.exe`. Each output pair has a card:
   - **ON/OFF** pill (or click the plot) for a quick A/B.
   - **◀ profile ▶**: step through the profiles folder; click the name for the full list; mouse wheel works too.
   - **Dry/Wet** slider (wheel = ±5%). The plot shows what's applied now (bold; left solid, right dashed)
     over the full correction (faint). Partial mixes are drawn as the true complex blend, so any
     phase interaction between dry and corrected signal shows up in the curve.
   - For parametric EQ (`.txt`) profiles, each band is drawn faintly with a marker at its Fc; hover a
     marker for its type, frequency, gain and Q.
   - **Editing parametric EQ.** Drag a band marker (left/right = frequency, up/down = gain), mouse
     wheel on a marker = Q, *Del* on a hovered marker removes it, *Ctrl+Z* undoes. Right-click a
     marker for *Edit values…* (exact numbers), *Type* and *Delete band*; right-click empty plot
     space to add a band there. Changes are heard live (the driver reloads a profile whenever its
     file changes) and the preamp is recomputed so the total never boosts above 0 dB.
     Editing a profile the app didn't create (the bundled AutoEQ files, anything you dropped in
     the folder) never touches it: the first edit saves a new preset, `<name> (edit).txt`, and
     switches to it. Presets keep using the original's `.csv` measurement. The profile dropdown
     has *New parametric preset* (flat), *Duplicate as new preset*, and for your own presets
     *Rename* and *Delete* (which switches back to the profile it was edited from).
   - **Extra filters** go on top of whatever profile a pair uses (a FIR or a parametric preset), e.g. a
     bass shelf over the speaker correction. Add one with the card's *+ Extra filter* button, or
     right-click empty plot space (*Add extra … at*). They are drawn as filled markers and edit like
     preset bands (drag, wheel = Q, right-click, Del, Ctrl+Z). They belong to the output pair, not the
     profile, so they stay when you switch profiles; *Bypass* and *Remove all* are in the button's menu.
     Gain is automatic: only as much as needed to keep profile + extras from boosting above 0 dB
     (a shelf that fills in a dip the correction already cuts gets none), and bypass/dry stay
     loudness-matched to the combined result. Stored in `%APPDATA%\EQRouter\extras\pair<N>.txt`.
   - If `<profile name>.csv` sits next to the profile (AutoEQ result CSV, REW export, or plain
     `freq,dB` rows), a second plot shows the measured response, the target (if the CSV has a
     `target` column) and the expected response with the correction as currently applied
     (on/off and dry/wet included), level-aligned over 300 Hz–3 kHz.
     A FIR profile without a CSV gets this plot anyway: a SoundID correction is the inverse of
     what SoundID measured against a flat target, so the uncorrected response is inferred as the
     inverted FIR, per channel. At 100% wet the result is flat by construction.
   - Headroom: a correction never boosts above unity. PEQ profiles use their `Preamp`; FIR profiles
     are attenuated by their peak boost when loaded (shown as *headroom* on the card). Bypass and the
     dry side of dry/wet are attenuated to the correction's loudness (K-weighted, as a LUFS meter
     measures it, on pink noise), so toggling and the dry/wet slider change tone, not loudness.
     Make up the level with the interface's analog volume knob.
   - After rebuilding the driver, fully quit and restart Voicemeeter. *Restart Audio Engine* keeps
     the already-loaded DLL.
   - Output meters per channel, and load errors, if any.
   Closing the window keeps it in the tray. *Start with Windows* adds it to your login items (starts in the tray).
   Pair names come from `state.ini` (`[pair0] label=Speakers`); show more pairs with `[ui] pairs=3`.

Hotkeys:

| Keys | Action |
|---|---|
| Ctrl+Alt+1 / 2 | toggle outputs 1-2 / 3-4 |
| Ctrl+Alt+Shift+1 / 2 | cycle that pair's profile |
| Ctrl+Alt+0 | all off / all back on |

Profiles can be measured FIRs (`.wav`, mono or stereo, any sample rate; see Notes) or
parametric EQ text (`.txt`, REW / AutoEQ / Equalizer APO format: `Preamp:` and
`Filter N: ON PK|LSC|HSC|LP|HP|NO Fc … Gain … Q …`). Switching crossfades; toggling ramps
over 10 ms. Bypassed pairs are passed through untouched (bit-identical).

## 4. Verify against SoundID

With EQ Router running (and SoundID closed), set the loopback to the pair under test and run:

```
python measure_soundid.py verify --name speakers --rec "Loopback"
python measure_soundid.py verify --name hd600 --rec "Loopback"
```

It sweeps the new chain and compares it with the saved SoundID-on capture: max magnitude
difference (dB) and phase difference (degrees). Expect ≈ ±0.05 dB. It won't be
bit-identical: SoundID's own filter design and float rounding differ from ours.

## Notes

- The x64 DLL is for Voicemeeter x64. A 32-bit host would need a Win32 build registered with
  `C:\Windows\SysWOW64\regsvr32.exe`.
- A FIR measured at another rate than the device's is converted when it loads (the card shows
  e.g. *44.1 → 48.0 kHz*). Minimum-phase FIRs (SoundID zero latency, `measure_soundid.py`) are
  redesigned from their magnitude response: same magnitude (±0.003 dB on `speakers.wav`), still
  zero latency, phase within a fraction of a microsecond. Above the measured rate's Nyquist
  (22.05 kHz for 44.1 kHz) there is no data; the correction is held at its 21 kHz value there.
  Other FIRs are resampled with a windowed sinc. Re-measuring at the device rate is still the
  most accurate option.
- Debug output goes to `OutputDebugString` (view with DebugView); the app window shows the
  driver's status and any per-pair load errors.
