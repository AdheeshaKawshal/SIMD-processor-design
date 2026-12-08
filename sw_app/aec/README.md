# Acoustic echo canceller on the SIMD processor

The audio is processed twice, by the ARM alone and by the ARM with the SIMD processor, and the two outputs are
compared sample by sample. The board has no file system, so the audio goes in and out of DDR over JTAG.

| File | Runs on | Purpose |
|---|---|---|
| `aec_main.c` | board | The application |
| `dtd.c`, `dtd.h` | board | Double-talk detector |
| `make_test_data.py` | PC | Makes the echo and microphone signals from the far-end and near-end speech |
| `prepare_audio.py` | PC | Makes `run/audio_in.bin` and WAV files |
| `show_results.py` | PC | Makes `cancelled.wav`, `aec_result.png` and a level table |
| `data/` | PC | Test audio, see below |

The PC scripts need Python with `numpy`, `scipy` and `matplotlib`. The folder `run/` is created by the scripts.
The results of a 60 s board run are stored in git:

| File in `run/` | Contents |
|---|---|
| `audio_in.bin` | Input to the board |
| `audio_out.bin` | Output from the board |
| `cancelled.wav` | Echo-cancelled audio |
| `aec_result.png` | Result graph |

## Test data

60 s at 8 kHz, mono. The room echo is simulated, so the echo is known separately. The near-end voice joins
after 20 s.

| File in `data/` | Contents |
|---|---|
| `far_end.wav` | What the loudspeaker plays |
| `microphone.wav` | What the microphone records: echo, near-end speech and noise |
| `echo.wav` | The echo alone (used only for the graph) |
| `near_end.wav` | The near-end voice alone |

## Two versions of the processor program

| | Version 1: `e`, `g` in the processor | Version 2: `e`, `g` on the ARM |
|---|---|---|
| Command | `python prepare_audio.py --eg-on-simd` | `python prepare_audio.py` |
| Processor computes | `g * x`, new weights, `y`, `e = d - y`, `g = mu * e` | `g * x`, new weights, `y` |
| ARM computes | Double-talk detection, sample window | Double-talk detection, sample window, `e`, `g` |
| ARM sends each sample | `d`, `mu` (0 during double talk) and the new window | `g` and the new window |
| Looping program | 22 instructions | 13 instructions |
| Overflow of `e` and `g` | Wraps around | Saturated |

The choice is stored in the header of `audio_in.bin`, so the same build runs both.

### Measured on the Zybo Z7-10 (60 s of audio, -O0, PL at 50 MHz)

Times are per sample in ns. All runs had 0 differing outputs.

| Weights, mu | Version | ARM alone | ARM + SIMD | Processor busy | Speed-up |
|---|---|---|---|---|---|
| 64, 0.05 | 1 | 13620 | 13263 | 5201 | 1.02 |
| 64, 0.05 | 2 | 13559 | 12144 | 4142 | 1.11 |
| 256, 0.02 | 1 | 34865 | 16631 | 5879 | 2.09 |
| 256, 0.02 | 2 | 34829 | 16565 | 5853 | 2.10 |
| 1024, 0.02 | 1 | 119957 | 34178 | 12672 | 3.50 |
| 1024, 0.02 | 2 | 119933 | 33803 | 12305 | 3.54 |

Version 1 is never faster (clearly slower at 64 weights, only slightly at 256 and 1024): it adds a transfer and
three single-value operations, while the time the ARM spends outside the processor hardly changes. Version 2 is
therefore the default.

## Build in Vitis

Create an empty application with `../accel.h`, `../driver.c`, `../ops.c`, `aec_main.c`, `dtd.c` and `dtd.h`,
optimisation **None (-O0)**. See [../README.md](../README.md) for the platform.

## Run

Replace `<repo>` with the path of this repository, using forward slashes in the console commands.

**1. PC terminal**, in this folder, for version 1 or version 2:

```
python prepare_audio.py --eg-on-simd
python prepare_audio.py
```

Run one of the two commands, then continue with the steps below.

**2. Vitis:** run the application with FPGA programming enabled. Open the serial terminal (115200 baud).

**3. XSCT / XSDB console**, when the serial terminal asks for the audio:

```tcl
connect
targets -set -filter {name =~ "*Cortex-A9*#0"}
stop
dow -data {<repo>/sw_app/aec/run/audio_in.bin} 0x10000000
con
```

**4. Serial terminal:** press any key (in the Vitis Serial Monitor, type a letter and press Send). Wait for
`FINISHED` and save the output.

**5. XSCT / XSDB console**, to read the result back. Use the command the program prints, with the full path:

```tcl
stop
mrd -bin -file {<repo>/sw_app/aec/run/audio_out.bin} 0x12000000 240000
```

`240000` is for 60 s of audio.

**6. PC terminal:**

```
python show_results.py
```

Listen to `run/microphone.wav` (with echo) and then `run/cancelled.wav`.

**Program the FPGA again before every new run.** The processor runs in a `JUMP` loop that never ends.

## Options

| Command | Meaning |
|---|---|
| `python prepare_audio.py` | The test data in `data/`, 60 s, 64 weights, mu = 0.05, version 2 |
| `python prepare_audio.py --eg-on-simd` | Version 1; can be combined with the options below |
| `python prepare_audio.py --taps 256 --mu 0.02` | 256 weights |
| `python prepare_audio.py --taps 1024 --mu 0.02` | 1024 weights |
| `python prepare_audio.py --seconds 10` | A shorter run |
| `python prepare_audio.py --far far.wav --mic mic.wav` | Your own recordings, made at the same time |
| `python show_results.py --near-start 0` | No "near-end voice starts" line in the graph (for your own recordings) |

Filter lengths must be a multiple of 16, at most 1024. At most 120 s of audio.

Each run of `prepare_audio.py` overwrites `audio_in.bin` and the WAV files in `run/`. Run `show_results.py`
before preparing the next case, and copy any files you want to keep.

## Output on the serial port

| Line | Meaning |
|---|---|
| e = d - y and g = mu * e are computed by | Which version of the program is running |
| ARM alone | Time per sample without the processor |
| ARM + SIMD | Time per sample with the processor, including the ARM's own work |
| processor busy | `START` or `GO` to `DONE` |
| outputs that differ | Samples where the two versions disagree; 0 for `PASS` |

The limit for real time at 8 kHz is 125000 ns per sample.

## Problems

| Message | What to do |
|---|---|
| `processor is still in an earlier loop` | Program the FPGA again |
| `no valid audio at that address` | Repeat step 3, check the file path, press a key |
| `targets` selects nothing | Run `targets` and select the first Cortex-A9 by its number |
