/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Lenovo TB376FC (SM8735P) IMU — ADSP FastRPC apps_remotectl & apps_std
 * Reverse-RPC Handler (verifies & serves TB376FC sensor registry to sensorspd).
 */
#ifndef TB376FC_IMU_APPS_STD_H
#define TB376FC_IMU_APPS_STD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "Tb376fcImuFastRpc.h"
#include "Tb376fcImuVfs.h"

namespace tb376fc_imu_apps_std {

static constexpr uint32_t kHandleAppsStd     = 0x101u;
static constexpr int32_t  kAeeSuccess        = 0;
static constexpr int32_t  kAeeEnoent         = 2;
static constexpr int32_t  kAeeEbadf          = 9;
static constexpr int32_t  kAeeEbadparm       = 14;
static constexpr int32_t  kAeeEunsupported   = 20;
static constexpr uint32_t kMaxSingleOutSlice = 32768u;

static inline void copyCStr(char *dst, size_t dstCap, const uint8_t *src, uint32_t srcLen) {
    if (!dst || dstCap == 0u) return;
    tb376fc_imu_frpc::zeroMem(dst, dstCap);
    if (!src || srcLen == 0u) return;
    size_t n = 0u;
    while (n < srcLen && n + 1u < dstCap && src[n] != 0u) {
        dst[n] = static_cast<char>(src[n]);
        ++n;
    }
    dst[n] = '\0';
}

struct Server {
    tb376fc_imu_vfs::VirtualFs vfs;
    uint32_t totalCalls;
    uint32_t remotectlOpens;
    uint32_t openOk;
    uint32_t openMiss;
    uint32_t readCalls;
    uint32_t writeCalls;
    uint32_t statCalls;
    uint32_t dirCalls;
    uint32_t unknownCalls;
    uint32_t lastUnknownHandle;
    uint32_t lastUnknownSc;
    char     lastModName[64];
    char     firstMissPath[64];
    char     lastMissPath[64];
    char     lastOpenPath[64];

    void init() {
        tb376fc_imu_frpc::zeroMem(this, sizeof(*this));
        vfs.init();
    }

    const uint8_t *fdData(const tb376fc_imu_vfs::OpenFd &f, uint32_t *outSize) const {
        if (f.isScratch) {
            const tb376fc_imu_vfs::ScratchFile &sf = vfs.scratch[f.targetIdx];
            if (outSize) *outSize = sf.size;
            return sf.data;
        }
        if (f.targetIdx < 0 || static_cast<uint32_t>(f.targetIdx) >= vfs.roFileCount) {
            if (outSize) *outSize = 0u;
            return nullptr;
        }
        const Tb376fcImuRegFileView &re = vfs.roFiles[f.targetIdx];
        if (outSize) *outSize = re.size;
        return re.data;
    }

    int32_t handleRemotectl(uint32_t sc, const tb376fc_imu_frpc::UnpackedCall &c,
                            uint8_t *outBufs[], const uint32_t outLens[]) {
        const uint32_t m = tb376fc_imu_frpc::scMethod(sc);
        if ((m == 0u || m == 2u) && c.inCount >= 2u && c.outCount >= 2u && outLens[0] >= 8u) {
            ++remotectlOpens;
            char mod[64];
            copyCStr(mod, sizeof(mod), c.inPtr[1], c.inLen[1]);
            tb376fc_imu_frpc::copyMem(lastModName, mod, sizeof(lastModName));
            if (tb376fc_imu_vfs::strContains(mod, "apps_std")) {
                tb376fc_imu_frpc::wr32(outBufs[0] + 0u, kHandleAppsStd);
                tb376fc_imu_frpc::wr32(outBufs[0] + 4u, 0u);
                return kAeeSuccess;
            }
            ++unknownCalls;
            lastUnknownHandle = 0u;
            lastUnknownSc = sc;
            return kAeeEunsupported;
        }
        if (m == 1u || m == 3u) {
            return kAeeSuccess;
        }
        ++unknownCalls;
        lastUnknownHandle = 0u;
        lastUnknownSc = sc;
        return kAeeEunsupported;
    }

    int32_t handleAppsStd(uint32_t sc, const tb376fc_imu_frpc::UnpackedCall &c,
                          uint8_t *outBufs[], const uint32_t outLens[]) {
        const uint32_t m = tb376fc_imu_frpc::scMethod(sc);
        if (m == 0u || m == 19u) { /* fopen / fopen_with_env */
            const uint32_t nameIdx = (m == 0u) ? 1u : 3u;
            const uint32_t modeIdx = (m == 0u) ? 2u : 4u;
            if (c.inCount <= modeIdx || c.outCount < 1u || outLens[0] < 4u) return kAeeEbadparm;
            char path[tb376fc_imu_vfs::kMaxPathLen];
            char mode[16];
            copyCStr(path, sizeof(path), c.inPtr[nameIdx], c.inLen[nameIdx]);
            copyCStr(mode, sizeof(mode), c.inPtr[modeIdx], c.inLen[modeIdx]);
            int32_t fd = vfs.openFile(path, mode);
            if (fd < 0 && m == 19u && path[0] != '/') {
                /* Try standard sensor registry search paths for relative names */
                static const char *const kPrefixes[] = {
                    "/mnt/vendor/persist/sensors/registry/registry/",
                    "/mnt/vendor/persist/sensors/registry/",
                    "/vendor/etc/sensors/config/",
                    "/vendor/etc/sensors/",
                };
                for (uint32_t pi = 0u; pi < 4u && fd < 0; ++pi) {
                    char full[tb376fc_imu_vfs::kMaxPathLen];
                    tb376fc_imu_frpc::zeroMem(full, sizeof(full));
                    const size_t pl = tb376fc_imu_vfs::strLen(kPrefixes[pi]);
                    const size_t nl = tb376fc_imu_vfs::strLen(path);
                    if (pl + nl + 1u < sizeof(full)) {
                        tb376fc_imu_frpc::copyMem(full, kPrefixes[pi], pl);
                        tb376fc_imu_frpc::copyMem(full + pl, path, nl);
                        fd = vfs.openFile(full, mode);
                    }
                }
            }
            if (fd < 0) {
                ++openMiss;
                if (firstMissPath[0] == '\0') {
                    copyCStr(firstMissPath, sizeof(firstMissPath),
                             reinterpret_cast<const uint8_t *>(path), static_cast<uint32_t>(tb376fc_imu_vfs::strLen(path)));
                }
                copyCStr(lastMissPath, sizeof(lastMissPath),
                         reinterpret_cast<const uint8_t *>(path), static_cast<uint32_t>(tb376fc_imu_vfs::strLen(path)));
                return kAeeEnoent;
            }
            ++openOk;
            copyCStr(lastOpenPath, sizeof(lastOpenPath),
                     reinterpret_cast<const uint8_t *>(path), static_cast<uint32_t>(tb376fc_imu_vfs::strLen(path)));
            tb376fc_imu_frpc::wr32(outBufs[0], static_cast<uint32_t>(fd));
            return kAeeSuccess;
        }
        if (m == 2u || m == 3u || m == 11u || m == 14u) { /* fflush, fclose, rewind, clearerr */
            if (c.inCount < 1u || c.inLen[0] < 4u) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0]);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            if (m == 3u) (void)vfs.closeFd(fd);
            else if (m == 11u) { vfs.fds[fd - 1u].pos = 0u; vfs.fds[fd - 1u].eofFlag = false; }
            else if (m == 14u) { vfs.fds[fd - 1u].eofFlag = false; }
            return kAeeSuccess;
        }
        if (m == 4u) { /* fread */
            ++readCalls;
            if (c.inCount < 1u || c.inLen[0] < 8u || c.outCount < 2u || outLens[0] < 8u) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0] + 0u);
            const uint32_t req = tb376fc_imu_frpc::rd32(c.inPtr[0] + 4u);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            tb376fc_imu_vfs::OpenFd &f = vfs.fds[fd - 1u];
            uint32_t sz = 0u;
            const uint8_t *src = fdData(f, &sz);
            const uint32_t avail = (f.pos < sz) ? (sz - f.pos) : 0u;
            uint32_t n = (req < avail) ? req : avail;
            if (n > outLens[1]) n = outLens[1];
            if (n > 0u) tb376fc_imu_frpc::copyMem(outBufs[1], src + f.pos, n);
            f.pos += n;
            const uint32_t eof = (n < req || f.pos >= sz) ? 1u : 0u;
            if (eof) f.eofFlag = true;
            tb376fc_imu_frpc::wr32(outBufs[0] + 0u, n);
            tb376fc_imu_frpc::wr32(outBufs[0] + 4u, eof);
            return kAeeSuccess;
        }
        if (m == 5u) { /* fwrite */
            ++writeCalls;
            if (c.inCount < 2u || c.inLen[0] < 8u || c.outCount < 1u || outLens[0] < 8u) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0] + 0u);
            const uint32_t len = tb376fc_imu_frpc::rd32(c.inPtr[0] + 4u);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            tb376fc_imu_vfs::OpenFd &f = vfs.fds[fd - 1u];
            if (!f.isScratch || !f.writable) {
                tb376fc_imu_frpc::wr32(outBufs[0] + 0u, 0u);
                tb376fc_imu_frpc::wr32(outBufs[0] + 4u, 1u);
                return kAeeEbadf;
            }
            const uint32_t w = (len <= c.inLen[1]) ? len : c.inLen[1];
            uint32_t written = 0u;
            tb376fc_imu_vfs::ScratchFile &sf = vfs.scratch[f.targetIdx];
            if (f.pos < tb376fc_imu_vfs::kScratchFileCap) {
                const uint32_t space = tb376fc_imu_vfs::kScratchFileCap - f.pos;
                const uint32_t toCopy = (w <= space) ? w : space;
                if (toCopy > 0u) tb376fc_imu_frpc::copyMem(sf.data + f.pos, c.inPtr[1], toCopy);
                f.pos += toCopy;
                if (f.pos > sf.size) sf.size = f.pos;
                written = toCopy;
            }
            tb376fc_imu_frpc::wr32(outBufs[0] + 0u, written);
            tb376fc_imu_frpc::wr32(outBufs[0] + 4u, (written < w) ? 1u : 0u);
            return kAeeSuccess;
        }
        return handleAppsStdPart2(m, sc, c, outBufs, outLens);
    }
    int32_t handleAppsStdPart2(uint32_t m, uint32_t sc, const tb376fc_imu_frpc::UnpackedCall &c,
                               uint8_t *outBufs[], const uint32_t outLens[]) {
        if (m == 8u || m == 10u || m == 12u || m == 13u) { /* ftell, flen, feof, ferror */
            const uint32_t needOut = (m == 10u) ? 8u : 4u;
            if (c.inCount < 1u || c.inLen[0] < 4u || c.outCount < 1u || outLens[0] < needOut) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0]);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            const tb376fc_imu_vfs::OpenFd &f = vfs.fds[fd - 1u];
            uint32_t sz = 0u;
            (void)fdData(f, &sz);
            if (m == 10u) tb376fc_imu_frpc::wr64(outBufs[0], static_cast<uint64_t>(sz));
            else if (m == 8u) tb376fc_imu_frpc::wr32(outBufs[0], f.pos);
            else if (m == 12u) tb376fc_imu_frpc::wr32(outBufs[0], f.eofFlag ? 1u : 0u);
            else tb376fc_imu_frpc::wr32(outBufs[0], 0u);
            return kAeeSuccess;
        }
        if (m == 9u) { /* fseek */
            if (c.inCount < 1u || c.inLen[0] < 12u) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0] + 0u);
            const int32_t off = static_cast<int32_t>(tb376fc_imu_frpc::rd32(c.inPtr[0] + 4u));
            const uint32_t wh = tb376fc_imu_frpc::rd32(c.inPtr[0] + 8u);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            tb376fc_imu_vfs::OpenFd &f = vfs.fds[fd - 1u];
            uint32_t sz = 0u;
            (void)fdData(f, &sz);
            int64_t base = (wh == 1u) ? static_cast<int64_t>(f.pos)
                         : ((wh == 2u) ? static_cast<int64_t>(sz) : 0ll);
            int64_t np = base + static_cast<int64_t>(off);
            if (np < 0ll) np = 0ll;
            if (np > static_cast<int64_t>(sz)) np = static_cast<int64_t>(sz);
            f.pos = static_cast<uint32_t>(np);
            f.eofFlag = false;
            return kAeeSuccess;
        }
        if (m == 16u) { /* getenv */
            if (c.inCount < 2u || c.outCount < 2u || outLens[0] < 4u) return kAeeEbadparm;
            char k[64];
            copyCStr(k, sizeof(k), c.inPtr[1], c.inLen[1]);
            const char *val = nullptr;
            if (tb376fc_imu_vfs::strEq(k, "ADSP_LIBRARY_PATH") || tb376fc_imu_vfs::strEq(k, "DSP_LIBRARY_PATH")) {
                val = "/vendor/etc/sensors/config;/mnt/vendor/persist/sensors/registry";
            }
            if (!val) return kAeeEnoent;
            const uint32_t vlen = static_cast<uint32_t>(tb376fc_imu_vfs::strLen(val)) + 1u;
            tb376fc_imu_frpc::wr32(outBufs[0], vlen);
            if (outLens[1] >= vlen) tb376fc_imu_frpc::copyMem(outBufs[1], val, vlen);
            return kAeeSuccess;
        }
        if (m == 20u) { /* fgets */
            ++readCalls;
            if (c.inCount < 1u || c.inLen[0] < 8u || c.outCount < 2u || outLens[0] < 4u) return kAeeEbadparm;
            const uint32_t fd = tb376fc_imu_frpc::rd32(c.inPtr[0] + 0u);
            const uint32_t cap = tb376fc_imu_frpc::rd32(c.inPtr[0] + 4u);
            if (fd == 0u || fd > tb376fc_imu_vfs::kMaxFds || !vfs.fds[fd - 1u].used) return kAeeEbadf;
            tb376fc_imu_vfs::OpenFd &f = vfs.fds[fd - 1u];
            uint32_t sz = 0u;
            const uint8_t *src = fdData(f, &sz);
            if (f.pos >= sz) {
                f.eofFlag = true;
                tb376fc_imu_frpc::wr32(outBufs[0], 1u);
                if (outLens[1] > 0u) outBufs[1][0] = 0u;
                return kAeeSuccess;
            }
            uint32_t maxCh = (cap < outLens[1]) ? cap : outLens[1];
            uint32_t w = 0u;
            while (f.pos < sz && w + 1u < maxCh) {
                const uint8_t ch = src[f.pos++];
                outBufs[1][w++] = ch;
                if (ch == '\n') break;
            }
            if (maxCh > 0u) outBufs[1][w] = 0u;
            tb376fc_imu_frpc::wr32(outBufs[0], 0u);
            return kAeeSuccess;
        }
        if (m == 22u) { /* fileExists */
            if (c.inCount < 2u || c.outCount < 1u || outLens[0] < 1u) return kAeeEbadparm;
            char path[tb376fc_imu_vfs::kMaxPathLen];
            copyCStr(path, sizeof(path), c.inPtr[1], c.inLen[1]);
            outBufs[0][0] = vfs.statPath(path, nullptr, nullptr, nullptr) ? 1u : 0u;
            return kAeeSuccess;
        }
        if (m == 24u) { /* fremove */
            if (c.inCount < 2u) return kAeeEbadparm;
            char path[tb376fc_imu_vfs::kMaxPathLen];
            copyCStr(path, sizeof(path), c.inPtr[1], c.inLen[1]);
            (void)vfs.removePath(path);
            return kAeeSuccess;
        }
        if (m == 26u) { /* opendir */
            ++dirCalls;
            if (c.inCount < 2u || c.outCount < 1u || outLens[0] < 8u) return kAeeEbadparm;
            char path[tb376fc_imu_vfs::kMaxPathLen];
            copyCStr(path, sizeof(path), c.inPtr[1], c.inLen[1]);
            const uint64_t dh = vfs.openDir(path);
            if (dh == 0ull) return kAeeEnoent;
            tb376fc_imu_frpc::wr64(outBufs[0], dh);
            return kAeeSuccess;
        }
        if (m == 27u) { /* closedir */
            if (c.inCount < 1u || c.inLen[0] < 8u) return kAeeEbadparm;
            const uint64_t dh = tb376fc_imu_frpc::rd64(c.inPtr[0]);
            if (dh == 0ull || dh > tb376fc_imu_vfs::kMaxDirs) return kAeeEbadf;
            vfs.dirs[dh - 1u].used = false;
            return kAeeSuccess;
        }
        if (m == 28u) { /* readdir: out[0] (0x108 B) = { i32 ino (+0), char name[256] (+4), u32 bEOF (+0x104) } */
            if (c.inCount < 1u || c.inLen[0] < 8u || c.outCount < 1u || outLens[0] < 0x108u) return kAeeEbadparm;
            const uint64_t dh = tb376fc_imu_frpc::rd64(c.inPtr[0]);
            int32_t ino = 0;
            char nm[256];
            bool eof = true;
            if (!vfs.readDirNext(dh, &ino, nm, &eof)) return kAeeEbadf;
            tb376fc_imu_frpc::wr32(outBufs[0] + 0u, static_cast<uint32_t>(ino));
            tb376fc_imu_frpc::copyMem(outBufs[0] + 4u, nm, 256u);
            tb376fc_imu_frpc::wr32(outBufs[0] + 0x104u, eof ? 1u : 0u);
            return kAeeSuccess;
        }
        if (m == 29u || m == 30u) { /* mkdir / rmdir */
            return kAeeSuccess;
        }
        if (m == 31u && c.inCount >= 1u && c.inLen[0] >= 4u) { /* Extended methods */
            const uint32_t sub = tb376fc_imu_frpc::rd32(c.inPtr[0]);
            if (sub == 0x1Fu && c.inCount >= 2u && c.outCount >= 1u && outLens[0] >= 0x60u) { /* apps_std_stat */
                ++statCalls;
                char path[tb376fc_imu_vfs::kMaxPathLen];
                copyCStr(path, sizeof(path), c.inPtr[1], c.inLen[1]);
                bool isDir = false;
                uint64_t sz = 0ull, ino = 1ull;
                if (!vfs.statPath(path, &isDir, &sz, &ino)) return kAeeEnoent;
                /* Exact 96-byte (0x60) apps_std_STAT verified in libsdsprpc.so @ 0x583d0..0x583f4 */
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x00u, 0ull);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x08u, 1ull);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x10u, ino);
                tb376fc_imu_frpc::wr32(outBufs[0] + 0x18u, isDir ? 0040755u : 0100644u);
                tb376fc_imu_frpc::wr32(outBufs[0] + 0x1Cu, 1u);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x20u, 0ull);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x28u, sz);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x30u, vfs.roMtimeSec);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x38u, 0ull);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x40u, vfs.roMtimeSec);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x48u, 0ull);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x50u, vfs.roMtimeSec);
                tb376fc_imu_frpc::wr64(outBufs[0] + 0x58u, 0ull);
                return kAeeSuccess;
            }
            if (sub == 0x20u) { /* ftrunc */
                return kAeeSuccess;
            }
            if (sub == 0x21u && c.inCount >= 3u) { /* frename */
                char o[tb376fc_imu_vfs::kMaxPathLen], n[tb376fc_imu_vfs::kMaxPathLen];
                copyCStr(o, sizeof(o), c.inPtr[1], c.inLen[1]);
                copyCStr(n, sizeof(n), c.inPtr[2], c.inLen[2]);
                (void)vfs.renamePath(o, n);
                return kAeeSuccess;
            }
        }
        ++unknownCalls;
        lastUnknownHandle = kHandleAppsStd;
        lastUnknownSc = sc;
        return kAeeEunsupported;
    }

    int32_t dispatch(uint32_t handle, uint32_t sc,
                     const uint8_t *inBufs, uint32_t inBufsLen,
                     uint8_t *outBufsDst, uint32_t outBufsCap,
                     uint32_t *outBufsLen) {
        ++totalCalls;
        if (outBufsLen) *outBufsLen = 0u;
        tb376fc_imu_frpc::UnpackedCall call;
        if (!tb376fc_imu_frpc::unpackListenerInBufs(sc, inBufs, inBufsLen, &call)) {
            return kAeeEbadparm;
        }
        /* Pre-allocate exact outCap[j] slices directly inside outBufsDst (matches libsdsprpc.so 0x52a34) */
        uint8_t *outPtrs[tb376fc_imu_frpc::kMaxReverseBufs];
        uint32_t outLens[tb376fc_imu_frpc::kMaxReverseBufs];
        uint32_t pos = 0u;
        if (call.outCount > 0u && !outBufsDst) return kAeeEbadparm;
        for (uint32_t j = 0u; j < call.outCount; ++j) {
            uint32_t cap = call.outCap[j];
            if (cap > kMaxSingleOutSlice) return kAeeEbadparm;
            if (pos + 4u > outBufsCap) return kAeeEbadparm;
            tb376fc_imu_frpc::wr32(outBufsDst + pos, cap);
            pos += 4u;
            outLens[j] = cap;
            if (cap > 0u) {
                const uint32_t aligned = (pos + 7u) & ~7u;
                if (aligned > outBufsCap || cap > outBufsCap - aligned) return kAeeEbadparm;
                while (pos < aligned) outBufsDst[pos++] = 0u;
                outPtrs[j] = outBufsDst + pos;
                tb376fc_imu_frpc::zeroMem(outPtrs[j], cap);
                pos += cap;
            } else {
                outPtrs[j] = nullptr;
            }
        }
        if (outBufsLen) *outBufsLen = pos;

        if (handle == 0u) return handleRemotectl(sc, call, outPtrs, outLens);
        if (handle == kHandleAppsStd) return handleAppsStd(sc, call, outPtrs, outLens);
        ++unknownCalls;
        lastUnknownHandle = handle;
        lastUnknownSc = sc;
        return kAeeEunsupported;
    }
};

}  // namespace tb376fc_imu_apps_std

#endif /* TB376FC_IMU_APPS_STD_H */
