# TB376FC VideoToolbox Hardware Decoder Bridge (`H8.videodecoder`)

Userspace iPadOS 27 (`24A446`) VideoToolbox hardware decode bridge connecting Apple's `VideoToolbox.framework` (`CMBaseObject` / `VTVideoDecoder` vtable with arm64e PAC discriminators, `VTRegisterVideoDecoderWithInfo`, `VTDecoderSession*`, `IOSurface`-backed NV12 `'420v'`/`'420f'` `CVPixelBuffer`) to the Qualcomm Iris 3.3 VPU kernel driver (`Tb376fcIrisVpuService` / `Tb376fcIrisVpuUserClient`).

## Architecture

- **`Tb376fcVpuIpcClient.{h,cpp}`**: Mockable userspace IOKit client for `Tb376fcIrisVpuUserClient` selectors `0..7` (`IOConnectCallMethod` with automatic out-of-band `structureInputDescriptor` for >4 KiB bitstreams, read-only `IOConnectMapMemory64(type=1)` for decoded linear NV12 output, and automatic `map_generation` remap across PSC resolution changes).
- **`Tb376fcVpuVtCore.{h,cpp}`**: Platform-neutral H.264 (`'avc1'`) and HEVC (`'hvc1'`/`'hev1'`) 8-bit 4:2:0 decoder session engine with strict RBSP SPS/PPS/VPS validation (fail-closed rejection of 10-bit/HDR10, 4:2:2/4:4:4, interlaced, unsupported profiles, and >4K), SPS display-crop preservation across macroblock-padded PSC updates, AVCC/HVCC-to-Annex-B packetization, `memcpy` NV12 row copy into `IOSurface` planes, bounded B-frame PTS/POC reordering with exact `frame_refcon` pairing, EOS/delayed-frame drain, and clean seek/discontinuity DPB reset.
- **`Tb376fcVpuVtPlugin.{h,mm}` + `Info.plist`**: 4 KiB-signed arm64e VideoToolbox decoder dylib (`/System/Library/VideoDecoders/H8.videodecoder`, staged in `NGPUADD2` + TrustCache and mounted via read-only overlay bind-mount over the cryptex system path when `tb376fc-vpu >= 2`) implementing the iPadOS 27 (`24A446`) `CMBaseObject` / `VTVideoDecoder` ABI with arm64e PAC vtable pointers — including synchronous `CMBaseVTable.invalidate` (`0x3af8`) teardown under a recursive instance mutex and exact `CVPixelBuffer` dimension matching — and exporting `H8Register()` (automatic `VideoToolbox.framework` discovery inside `videocodecd` and sandboxed apps via read-only IORegistry readiness check), `Tb376fcVpuVTDecoderFactory`, `tb376fc_vpu_vt_register_decoders`, and `tb376fc_vpu_vt_is_hw_ready`.
- **`vpu_vt_probe.mm`**: Strictly verify-only standalone arm64e CLI probe (never shipped in `--mode prod`; enforced by `tools/pack.py` prod guards and `tests/test_vpu_vt_pack.py`) supporting `--direct`, `--vt`, `--all`, and `--mode <direct|vt|all|multi|1080p|hevc|full>` (10-frame sequential IDR+9P session, `1920x1080` Main Level 4.0 CABAC IDR, and `128x128` 8-bit Main HEVC IDR with pixel, latency, and session-leak checks).

## Live-Silicon Verification

Verified on TB376FC (`SM8735P`, Iris 3.3 `hw=0x80120002`, Lucid Evo `VIDEO_CC_PLL0` locked at `576 MHz`, iPadOS 27.0.1 `24A446`) across cold boot (`sid=1` selftest) and 6 consecutive post-`idle_collapse` re-wake sessions with zero `apps_smmu` CB12 faults (`fsr12=0x400`):

- **`vpu_vt_probe --direct`**: Direct `Tb376fcIrisVpuUserClient` boot, session creation, read-only `IOConnectMapMemory64(type=1)`, H.264 Annex-B decode, and `IOSurface`-backed `'420v'` verification (`128x128`, `24576 B`, `y0=135, uv=(170,81)`).
- **`vpu_vt_probe --vt`**: Automatic `VideoToolbox.framework` discovery of `/System/Library/VideoDecoders/H8.videodecoder` (`auto=(1,1) hw=1 iosurf=1 128x128 y0=135 uv=(170,81)`).
- **`vpu_vt_probe --mode multi`**: 10 sequential `128x128` H.264 Baseline frames (IDR + 9 P-frames) in one `VTDecompressionSession` (`10/10`, `total=64.43 ms`, `avg=6.44 ms` / `~155 FPS`, `max=10.28 ms`, `y=[40..220]`, `leak=0`).
- **`vpu_vt_probe --mode 1080p`**: `1920x1080` H.264 Main Level 4.0 CABAC IDR with exact `HFI_PROP_CROP_OFFSETS` display height (`1920x1080`, `y=(148,148,148)`, `uv=(96,176)`, `23.45 ms`, clean `idle_collapse`).
- **`vpu_vt_probe --mode hevc`**: `128x128` HEVC 8-bit Main IDR (`VPS+SPS+PPS+IDR_N_LP`, `y=(142,142)`, `uv=(180,76)`, `9.81 ms`, `leak=0`).

## Build & Host Verification

```bash
# Host ASan+UBSan video core (17 suites) + pack.py packaging & prod-guard unit tests
python3 -B tools/test.py --suite video

# Cross-compile arm64e iOS decoder dylib + verify-only probe (2x bit-exact)
python3 -B tools/build.py --only vpu-vt --verify-determinism
```
