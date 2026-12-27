# TB376FC Audio Drivers (Quad Speakers & Dual Microphones)

This directory contains the freestanding XNU audio drivers for the **Lenovo Xiaoxin Pad Pro 13 (TB376FC / Qualcomm SM8735P)**:

- **Quad-Speaker Output (`Tb376fcAudio*`)**:
  - Dual-PAS ADSP remoteproc boot (`dtb_pas=36` -> `adsp_pas=1`), SMP2P handshake, and SMEM/GLINK `"adsp_apps"` transport (`Tb376fcAudioStageA1.cpp`).
  - AudioReach SPF / GPR v0 session controller with 3-way concurrent GPR port demultiplexing: Speaker RX (`0x2001`), Microphone TX (`0x2002`), and DisplayPort Audio (`0x2005`), `apps_smmu` CB11 DMA mapping, idle safety-net SPF quiesce (`tb376fc_audio_idle_needs_spf_quiesce()`, bounded to one balanced-RPMh attempt per stream cycle even when `hwMuted` or after an aborted `stopIO->startIO->stopIO`), and per-consumer Audio RPMh stream holds (`tb376fc_audio_rpmh_stream_hold()` for DisplayPort and `tb376fc_audio_rpmh_mic_hold()` for Microphone TX) with `tb376fc_audio_rpmh_guard_should_wake()` preventing spurious idle-worker wakeups (`Tb376fcAudioSpf.cpp`, `Tb376fcAudioDownstream.h`).
  - Quad Awinic AW88461 (`0x2308`) SmartPA I2C driver over LPI/TLMM bit-banged open-drain bus, external `aw882xx_acf.bin` profile loading (UFS `SHNGFW01` first, `--firmware-dir` `libtb376fc_external_blobs.a` fallback, weak 0 B in-repo stub in `Tb376fcAudioAcfBlob.c`), paced pop-free unmute/mute, partial Phase-1 `PWDN` power-on tracking with rollback and single-chip I2C fault isolation during disable, and silent safety-mute policy (`Tb376fcAudioAw882xx.cpp`, `Tb376fcAudioAcfBlob.c`).
  - Pure-integer DSP pipeline (`-mgeneral-regs-only`, 0 FP/SIMD): -6 dBFS peak limiter, logarithmic volume curve, 4-speaker IMU orientation matrix (`Tb376fcAudioMatrix.h`), crystal-locked ZeroTimeStamp PLL (`Tb376fcAudioZeroTs.h`), and optional startup PCM/timeline diagnostics (`Tb376fcAudioTap.h`, `Tb376fcAudioQaProbe.h`).
  - Native `IOAudio2Device` subclass (`Tb376fcAudioDevice.cpp`) and XNU runtime worker (`Tb376fcAudio.cpp`).

- **Microphone Capture (`Tb376fcMicTx*`)**:
  - Qualcomm WCD939x analog microphone codec (AMIC1 + AMIC3) over SoundWire TX master `swr2` (`0x07630000`) and LPASS VA/TX macro routing (`Tb376fcMicTxCodec.cpp`).
  - AudioReach SPF TX capture graph multiplexed cleanly over `Tb376fcAudio`'s GPR/SMMU bridge with zero interference to speaker playback (`Tb376fcMicTxSpf.cpp`, `Tb376fcMicTxDsp.cpp`).
  - Native `IOAudio2Device` input subclass (`Tb376fcMicTxDevice.cpp`) and XNU capture runtime (`Tb376fcMicTx.cpp`) holding a dedicated Audio RPMh stream reference (`tb376fc_audio_rpmh_mic_hold()`, gated by `tb376fc_mic_should_hold_rpmh()`) across Gate 3B, live capture, and in-flight buffer drain so screen-off recording prevents mid-capture S2Idle RPMh drops and avoids 500 Hz worker wakeups.

## Boot Arguments

- `tb376fc-audio=0|1|2` — Disable (`0`), enable silent-default active audio (`1`), or enable boot chime (`2`).
- `tb376fc-audio-probe=1` — Read-only hardware probe mode.
- `tb376fc-audio-hw-mute=1` — Latch AW88461 amplifiers hardware-muted with zero unmute I2C writes.
- `tb376fc-mic=0|1` / `tb376fc-mic-probe=1` — Control or read-only probe Microphone TX capture.
- `tb376fc-periph=0` — Disable secondary peripheral worker launches from the audio launcher thread.

## Host ASan + UBSan Unit Tests

From the repository root (all suites compile with `-Wall -Wextra -Werror -fsanitize=address,undefined`, or run `python3 -B tools/test.py --suite audio`):

```bash
# Speaker audio & 3-way GPR demux suite (19 suites)
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -c drivers/audio/Tb376fcAudioAcfBlob.c -o /tmp/acf.o
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_AUDIO_HOST_TEST=1 -DTB376FC_IPC2_HOST_TEST=1 \
  -Idrivers/audio -Idrivers/common \
  drivers/audio/test_audio.cpp \
  drivers/audio/Tb376fcAudioAw882xx.cpp \
  drivers/audio/Tb376fcAudioDsp.cpp \
  drivers/audio/Tb376fcAudioSpf.cpp \
  drivers/audio/Tb376fcAudioStageA1.cpp \
  drivers/common/Tb376fcQcomIpcSmmu.cpp \
  /tmp/acf.o \
  -o /tmp/test_audio && /tmp/test_audio

# Microphone TX codec, SPF & DSP suite (9 suites)
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -DTB376FC_MIC_HOST_TEST=1 \
  -Idrivers/audio -Idrivers/common \
  drivers/audio/test_mic_tx.cpp \
  drivers/audio/Tb376fcMicTxCodec.cpp \
  drivers/audio/Tb376fcMicTxDsp.cpp \
  drivers/audio/Tb376fcMicTxSpf.cpp \
  drivers/audio/Tb376fcMicTx.cpp \
  -o /tmp/test_mic_tx && /tmp/test_mic_tx
```
