# TB376FC VideoToolbox Hardware Decoder Bridge (`Tb376fcVpuVT`)

Userspace iPadOS 27 (`24A446`) VideoToolbox hardware decode bridge connecting Apple's `VideoToolbox.framework` (`VTRegisterVideoDecoderWithInfo`, `VTDecoderSession*`, `CVPixelBuffer` `'420v'`/`'420f'`) to the Qualcomm Iris 3.3 VPU kernel driver (`Tb376fcIrisVpuService` / `Tb376fcIrisVpuUserClient`).

## Architecture

- **`Tb376fcVpuIpcClient.{h,cpp}`**: Mockable userspace IOKit client for `Tb376fcIrisVpuUserClient` selectors `0..7` (`IOConnectCallMethod` with automatic out-of-band `structureInputDescriptor` for >4 KiB bitstreams, read-only `IOConnectMapMemory64(type=1)` for decoded linear NV12 output, and automatic `map_generation` remap across PSC resolution changes).
- **`Tb376fcVpuVtCore.{h,cpp}`**: Platform-neutral H.264 (`'avc1'`) and HEVC (`'hvc1'`/`'hev1'`, Main & Main10) decoder session state machine using `drivers/power/Tb376fcVpuFmt.cpp` for AVCC/HVCC-to-Annex-B packetization and stride-adjusted linear NV12-to-`'420v'`/`'420f'` planar copy.
- **`Tb376fcVpuVtPlugin.{h,mm}` + `Info.plist`**: Apple `arm64e` VideoToolbox decoder bundle (`Tb376fcVpuVT.dylib`) exporting `Tb376fcVpuVTDecoderFactory` and `tb376fc_vpu_vt_register_decoders()`.
- **`vpu_vt_probe.mm`**: Standalone `arm64e` iOS verification CLI testing both direct `Tb376fcIrisVpuUserClient` decode (`--direct`) and in-process `VTRegisterVideoDecoderWithInfo` + `VTDecompressionSessionCreate(RequireHardwareAcceleratedVideoDecoder=true)` (`--vt` / `--all`).

## Build & Host Verification

```bash
# Host ASan+UBSan unit test suite (8 suites)
python3 -B tools/test.py --suite video

# Cross-compile arm64e iOS plugin dylib + vpu_vt_probe CLI (with determinism check)
python3 -B tools/build.py --only vpu-vt --verify-determinism
```
