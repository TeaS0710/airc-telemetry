# AI_RC telemetry stack

Onboard telemetry, logging and pilot-assistance software for two radio-controlled cars:
a 1/7 speedrun car built for 350 km/h (two ESCs and two 1600 kV motors on a common shaft,
runs of about 10 s over at most 1000 m) and a touring car (100 to 150 km/h, sessions of
several minutes). One set of software serves both, differentiated by a configuration profile.

Side project, August 2026. Code and documentation are in French by project convention
(see [Language](#language)). About 70,000 lines across C99, C++ and Python, tests included.

**The safety rule comes before every other requirement.** The system reads, records,
computes, transmits and alerts. It never touches the throttle or the steering. If it crashes
mid-run, the driver keeps full control.

## How it is split

```
VEHICLE                                    GROUND                          LAPTOP
LilyGO T-Beam Supreme (ESP32-S3, 8 MB PSRAM) LilyGO T3-S3 (ESP32-S3)
  QMI8658 IMU    4 kHz accel / 1 kHz gyro     SX1262 LoRa receiver            ingest, raw bytes kept as-is
  MAX-M10S GNSS  10 Hz                        CRC check, RSSI, link quality   ESKF fusion, physics (CdA, C_rr)
  BME280, AXP2101 PMU, PCF8563 RTC            OLED + buttons                  alert rules (EICAS-style levels)
  SX1262 LoRa    915 MHz  ---- LoRa ---->     USB CDC bridge (COBS) ------>   live dashboard (HTTP, local)
  microSD, PSRAM ring buffer                                                  run report
```

The firmware does what a laptop cannot: be on board, on time, and never miss a sample. It
keeps only what must survive a radio drop: the sampling clock, the time base, the log and the
emergency detections. Everything heavy (state estimation, physics, rule engine, dashboard,
report) runs in Python on the laptop and reloads in seconds without touching the boards.

## Design choices

**One protocol definition, compiled everywhere.** [`firmware/commun/`](firmware/commun/) is a
dependency-free C99 module: frames and streaming parser, CRC16/CRC32, plausibility bounds,
source registry, causal EKF. The vehicle encodes with it, the ground station validates with it,
the laptop decodes with it through `cffi`, and a desktop fuzzer hammers it. No decoder is
written by hand anywhere, so the emitter and the parser cannot drift apart silently.

**Two cores, one rule.** Core 1 samples, timestamps and runs the emergency detections; it never
writes to flash or SD, never allocates, never touches WiFi or Bluetooth. Core 0 owns the ring
buffer, the radio, the SD card, the OLED and the USB console. A lock-free queue links them.

**Two log modes from one ring buffer.** BURST for the speedrun: everything stays in PSRAM,
zero SD writes during the run, flushed after the finish line. CONTINUOUS for touring: PSRAM
absorbs, core 0 writes 32 kB blocks to SD. The ring buffer also gives pre-trigger for free:
the seconds before the launch are already there.

**A radio budget that was computed, then tested.** LoRa SF7 / BW500: 25 Hz position packets,
5 Hz status packets and event packets on demand occupy 47.6 % of the air time, and an alarm
waits at most 32.1 ms for the current packet to end.
[`test_radio.cpp`](firmware/vehicule/tests/test_radio.cpp) recomputes these figures from the
packets actually emitted. The radio sits behind an abstract interface so the SX1262 can switch
to GFSK (up to 300 kbps) when external sensors arrive.

**Failure classes are test cases.** Mute sensor, clipping, GNSS fix loss, frame corruption,
clock drift, voltage sag, missing blocks, gyro bias drift, truncated log, unknown frame type:
each has a reference log produced by a physically coherent simulator (the accelerometer reads
the specific force the trajectory really induces, the GNSS the matching Doppler speed) and a
set of expected indicators. [`sim/replay.py`](sim/replay.py) pushes all of them through the
real PC chain and fails loudly on the first divergence. The corpus regenerates bit for bit
(SHA-256 in [`sim/corpus/manifeste.json`](sim/corpus/manifeste.json)).

**Requirements first.** The specification ([`docs/CDC.md`](docs/CDC.md), revision G) was
frozen before the first line of code. Every requirement is numbered and carries its
verification method (test, analysis, inspection or demonstration). Scripts enforce the naming
conventions and the module boundaries (`pc/test_conventions.py`, `pc/test_cloison.py`), and a
size test checks that the `cffi` declarations match the C structs byte for byte.

## Verified state

Fresh checkout on 31 August 2026 (Linux x86-64, gcc 15.2, Python 3.12, PlatformIO 6.1):

| Command | Result |
|---|---|
| `make -C firmware/commun/tests test` (ASan + UBSan, `-Werror -Wconversion`) | 184 passed, 0 failed |
| `make -C firmware/commun/tests fuzz` | 10^6 random inputs, 12.5 M frames extracted, no crash |
| `pio run` in `firmware/vehicule/` | SUCCESS, RAM 14.8 %, Flash 13.1 % |
| `pio run` in `firmware/sol/` | SUCCESS, RAM 12.3 %, Flash 25.1 % |
| `python sim/replay.py` | 12 logs, 2,906 indicators, 0 divergence |
| `python pc/test_integration.py` | ground truth recovered on every checked point (97 s) |
| `python pc/test_tailles.py` | 341 checks, 0 divergence |
| `python pc/test_conventions.py` | 461 checks, 0 divergence |
| `python pc/test_cloison.py` | 521 functions, 11 boundaries, 0 violation; one check still flags a test file (`test_tampon.cpp`) that names an experimental flag |

## Hardware status

Both boards are flashed and boot. The LoRa link, GNSS, OLED, PSRAM and I2C bus were confirmed
at first power-on (4 and 5 August 2026), and the boards corrected three claims of the project
notes along the way ([`docs/materiel-verifie.md`](docs/materiel-verifie.md)). No run has been
recorded yet: the firmware refuses to arm until its self-test passes, and two items are still
open on the vehicle board, both pushed to the hardware side by measurement:

- the component on the IMU chip-select answers and decodes register addresses, but not with
  the QMI8658 identity;
- the microSD card mounted once (it was GPT-partitioned and SdFat only follows the MBR, fixed),
  then started identifying itself as a 121 MiB SDSC in SPI mode while the laptop sees a 29 GB
  SDXC. A manual CMD0 / CMD8 / ACMD41 / CMD58 dialogue shows a clean bus and a degenerate
  answer from the card. SPI mode is optional since SD 2.0 and this card does not honour it: the
  card gets replaced, not the code. The diagnostic tools stay in the firmware.

## Layout

```
firmware/commun/     C99 shared core: frames, CRC, plausibility, source registry, causal EKF.
                     tests/ has the ASan/UBSan test suite and the fuzzer.
firmware/vehicule/   T-Beam Supreme firmware (PlatformIO, Arduino-ESP32): sensor drivers,
                     ring buffer, journal, radio, state machine, self-test, on-board
                     detections, OLED. Host-side tests run against fake HAL headers.
firmware/sol/        T3-S3 ground station: LoRa receive, link quality, COBS USB bridge,
                     OLED presentation, buttons. Host-side tests.
pc/                  protocole.py (cffi over libairc.so), ingest.py, analyse/ (ESKF fusion,
                     physics, dynamics, track), alertes/moteur.py, dashboard/, rapport.py,
                     banc_performance.py and the test_*.py suites.
sim/                 fake_vehicule.py (physically coherent simulator, encodes with the real
                     C codec), generer_corpus.py, replay.py, corpus/ (12 reference logs).
config/              vehicle, track and alert configuration files, CRC32-signed.
docs/                the French design documents (list below).
preparer-sd.sh       prepares a microSD card: tree, configuration files, CRC32.
```

## Running it without hardware

Requirements: gcc and make, Python 3.11+, PlatformIO for the firmware.

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt              # numpy, cffi
make -C firmware/commun                      # builds libairc.so for the PC side
make -C firmware/commun/tests test           # C core under ASan/UBSan
make -C firmware/commun/tests fuzz           # 10^6 random inputs

python sim/replay.py                                    # non-regression corpus, exit code 1 on any drift
python sim/fake_vehicule.py --sortie runs/essai.bin     # a 54 s simulated speedrun, 8,263 frames, about 4 s to produce
python pc/dashboard/serveur.py --source runs/essai.bin  # dashboard fed from that log, http://127.0.0.1:8770
python sim/fake_vehicule.py --pty --temps-reel          # or live: prints a /dev/pts/N to pass to --source
```

Run reports are produced by `rapport.generer_rapport()`; `sim/replay.py` shows the full call
sequence:

```python
import sys; sys.path.insert(0, "pc")
from pathlib import Path
import rapport
donnees = rapport.charger_journal(Path("runs/essai.bin"))
rapport.generer_rapport(donnees, Path("rapport.html"), rapport.ParametresRapport())
```

`pc/rapport.py`, `pc/ingest.py` and `pc/dashboard/serveur.py --verifier` run their own
self-checks when executed directly.

Firmware, with the boards on USB:

```bash
pip install platformio
(cd firmware/sol      && pio run -t upload && pio device monitor)
(cd firmware/vehicule && pio run -t upload)
```

[`docs/tutoriel.md`](docs/tutoriel.md) walks through the toolchain from scratch;
[`docs/premier-allumage.md`](docs/premier-allumage.md) is the first power-on procedure.

## Language

Identifiers, comments and documents are in French, on purpose (CDC §0.1): the project is read
and operated by French speakers, and one language everywhere beats a mix. Identifiers stay in
plain ASCII. The documents in `docs/`:

| Document | What it holds |
|---|---|
| [`vue-densemble.md`](docs/vue-densemble.md) | the original overview: architecture, data rates, log modes, radio math |
| [`CDC.md`](docs/CDC.md), [`CDC-H.md`](docs/CDC-H.md) | the requirements, revision G (frozen) and the proposed revision H delta |
| [`baseline.md`](docs/baseline.md) | the 116 functions, from raw signal to learned function, with the energy budget |
| [`signaux.md`](docs/signaux.md) | everything two sensors can yield: derivation tree and cross-checks |
| [`materiel.md`](docs/materiel.md), [`materiel-verifie.md`](docs/materiel-verifie.md) | the real hardware and the frequencies it imposes; what the boards said when interrogated |
| [`stack.md`](docs/stack.md), [`decoupage.md`](docs/decoupage.md) | the embedded stack layer by layer; the four execution contexts and their budgets |
| [`robustesse.md`](docs/robustesse.md) | errors, outliers, degraded modes, tests |
| [`features.md`](docs/features.md), [`usage.md`](docs/usage.md), [`exploitation.md`](docs/exploitation.md) | functions per phase; the field sequence; formats, fusion, analysis, dashboard, alerts |
| [`plan-de-build.md`](docs/plan-de-build.md), [`tutoriel.md`](docs/tutoriel.md), [`premier-allumage.md`](docs/premier-allumage.md) | 8 milestones with exit criteria; from the box to the first flash; first power-on |
| [`firmware/sol/ECRAN.md`](firmware/sol/ECRAN.md) | design of the ground-station OLED display |

## Not in this repo

The parent AI_RC project's hardware shopping list (`BUILD.md`), its initial architecture study
(`docs/architecture.md`) and the mechanical CAD, all cited by name in the French documents;
a few dated working notes (`phase-0.md`, `etat-defauts.md`) referenced in places; and real run
logs, since none exist yet.

## License

MIT.
