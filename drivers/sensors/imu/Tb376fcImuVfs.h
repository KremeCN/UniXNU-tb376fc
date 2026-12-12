/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Lenovo TB376FC (SM8735P) IMU — Freestanding Virtual Sensor Registry FS
 * for ADSP FastRPC apps_std (RO external TBQSHRG1 registry image + RAM scratch slots).
 */
#ifndef TB376FC_IMU_VFS_H
#define TB376FC_IMU_VFS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "Tb376fcImuFastRpc.h"
#include "Tb376fcImuRegData.h"

namespace tb376fc_imu_vfs {

static constexpr uint32_t kMaxFds          = 16u;
static constexpr uint32_t kMaxDirs         = 8u;
static constexpr uint32_t kMaxScratch      = 4u;
static constexpr uint32_t kScratchFileCap  = 16384u;
static constexpr uint32_t kMaxPathLen      = 160u;

static inline size_t strLen(const char *s) {
    if (!s) return 0u;
    size_t n = 0u;
    while (s[n] != '\0') ++n;
    return n;
}

static inline bool strEq(const char *a, const char *b) {
    if (!a || !b) return false;
    size_t i = 0u;
    while (a[i] != '\0' && b[i] != '\0') {
        if (a[i] != b[i]) return false;
        ++i;
    }
    return a[i] == b[i];
}

static inline bool strStartsWith(const char *s, const char *prefix) {
    if (!s || !prefix) return false;
    size_t i = 0u;
    while (prefix[i] != '\0') {
        if (s[i] != prefix[i]) return false;
        ++i;
    }
    return true;
}

static inline bool strEndsWith(const char *s, const char *suffix) {
    const size_t sl = strLen(s);
    const size_t xl = strLen(suffix);
    if (xl > sl) return false;
    return strEq(s + (sl - xl), suffix);
}

static inline bool strContains(const char *s, const char *sub) {
    if (!s || !sub || sub[0] == '\0') return false;
    const size_t sl = strLen(s);
    const size_t xl = strLen(sub);
    if (xl > sl) return false;
    for (size_t i = 0u; i + xl <= sl; ++i) {
        bool ok = true;
        for (size_t j = 0u; j < xl; ++j) {
            if (s[i + j] != sub[j]) { ok = false; break; }
        }
        if (ok) return true;
    }
    return false;
}

/* Collapse duplicate '/' and strip trailing '/' (keeping "/" itself) */
static inline void normalizePath(const char *in, char *out, size_t outCap) {
    if (!out || outCap == 0u) return;
    out[0] = '\0';
    if (!in) return;
    size_t w = 0u;
    bool prevSlash = false;
    for (size_t i = 0u; in[i] != '\0' && w + 1u < outCap; ++i) {
        const char c = in[i];
        if (c == '/') {
            if (!prevSlash) out[w++] = '/';
            prevSlash = true;
        } else {
            out[w++] = c;
            prevSlash = false;
        }
    }
    while (w > 1u && out[w - 1u] == '/') --w;
    out[w] = '\0';
}

struct ScratchFile {
    bool     used;
    bool     unlinked;
    char     path[kMaxPathLen];
    uint32_t size;
    uint8_t  data[kScratchFileCap];
};

struct OpenFd {
    bool     used;
    bool     isScratch;
    bool     writable;
    bool     eofFlag;
    int32_t  targetIdx; /* RO index or ScratchFile index */
    uint32_t pos;
};

struct OpenDir {
    bool     used;
    char     dirPath[kMaxPathLen];
    uint32_t roCursor;
    uint32_t scratchCursor;
};

struct VirtualFs {
    ScratchFile           scratch[kMaxScratch];
    OpenFd                fds[kMaxFds];
    OpenDir               dirs[kMaxDirs];
    const uint8_t        *roBlob;
    uint32_t              roBlobLen;
    uint32_t              roFileCount;
    uint64_t              roMtimeSec;
    Tb376fcImuRegFileView roFiles[TB376FC_IMU_REG_MAX_FILES];

    bool bindRegistryImage(const uint8_t *blob, size_t blobLen) {
        roBlob = nullptr;
        roBlobLen = 0u;
        roFileCount = 0u;
        roMtimeSec = TB376FC_IMU_REG_MTIME_SEC;
        tb376fc_imu_frpc::zeroMem(roFiles, sizeof(roFiles));

        if (!blob || blobLen < TB376FC_QSH_REG_HEADER_BYTES || blobLen > TB376FC_QSH_REG_MAX_BLOB_BYTES) {
            return false;
        }
        static const uint8_t kExpectedMagic[8] = { 'T', 'B', 'Q', 'S', 'H', 'R', 'G', '1' };
        for (uint32_t i = 0u; i < 8u; ++i) {
            if (blob[i] != kExpectedMagic[i]) return false;
        }
        const uint32_t ver        = tb376fc_imu_frpc::rd32(blob + 0x08u);
        const uint32_t fileCount  = tb376fc_imu_frpc::rd32(blob + 0x0Cu);
        const uint32_t totalBytes = tb376fc_imu_frpc::rd32(blob + 0x10u);
        const uint32_t mtimeLo    = tb376fc_imu_frpc::rd32(blob + 0x14u);
        if (ver != TB376FC_QSH_REG_VERSION ||
            totalBytes != static_cast<uint32_t>(blobLen) ||
            fileCount > TB376FC_IMU_REG_MAX_FILES) {
            return false;
        }
        const uint32_t tableEnd = TB376FC_QSH_REG_HEADER_BYTES + fileCount * TB376FC_QSH_REG_ENTRY_BYTES;
        if (tableEnd > totalBytes) {
            return false;
        }

        for (uint32_t i = 0u; i < fileCount; ++i) {
            const uint8_t *ent = blob + TB376FC_QSH_REG_HEADER_BYTES + i * TB376FC_QSH_REG_ENTRY_BYTES;
            const uint32_t nameOff = tb376fc_imu_frpc::rd32(ent + 0x00u);
            const uint16_t nameLen = static_cast<uint16_t>(ent[0x04u]) |
                                     static_cast<uint16_t>(static_cast<uint16_t>(ent[0x05u]) << 8);
            const uint16_t dirId   = static_cast<uint16_t>(ent[0x06u]) |
                                     static_cast<uint16_t>(static_cast<uint16_t>(ent[0x07u]) << 8);
            const uint32_t dataOff = tb376fc_imu_frpc::rd32(ent + 0x08u);
            const uint32_t dataLen = tb376fc_imu_frpc::rd32(ent + 0x0Cu);

            if (dirId >= TB376FC_IMU_REG_DIR_COUNT || nameLen == 0u || nameLen >= 128u) {
                tb376fc_imu_frpc::zeroMem(roFiles, sizeof(roFiles));
                return false;
            }
            if (nameOff < tableEnd || nameOff > totalBytes - (static_cast<uint32_t>(nameLen) + 1u) ||
                blob[nameOff + nameLen] != 0u) {
                tb376fc_imu_frpc::zeroMem(roFiles, sizeof(roFiles));
                return false;
            }
            for (uint32_t k = 0u; k < nameLen; ++k) {
                const uint8_t ch = blob[nameOff + k];
                if (ch == 0u || ch == '/') {
                    tb376fc_imu_frpc::zeroMem(roFiles, sizeof(roFiles));
                    return false;
                }
            }
            if (dataLen > 65535u || dataOff < tableEnd || dataOff > totalBytes - dataLen) {
                tb376fc_imu_frpc::zeroMem(roFiles, sizeof(roFiles));
                return false;
            }

            roFiles[i].name   = reinterpret_cast<const char *>(blob + nameOff);
            roFiles[i].data   = blob + dataOff;
            roFiles[i].size   = dataLen;
            roFiles[i].dir_id = static_cast<uint8_t>(dirId);
        }

        roBlob      = blob;
        roBlobLen   = totalBytes;
        roFileCount = fileCount;
        roMtimeSec  = (mtimeLo != 0u) ? static_cast<uint64_t>(mtimeLo) : TB376FC_IMU_REG_MTIME_SEC;
        return true;
    }

    void init() {
        tb376fc_imu_frpc::zeroMem(this, sizeof(*this));
        roMtimeSec = TB376FC_IMU_REG_MTIME_SEC;
        if (tb376fc_qsh_reg_bytes >= TB376FC_QSH_REG_HEADER_BYTES &&
            tb376fc_qsh_reg_bytes <= TB376FC_QSH_REG_MAX_BLOB_BYTES) {
            (void)bindRegistryImage(tb376fc_qsh_reg_blob, static_cast<size_t>(tb376fc_qsh_reg_bytes));
        }
    }

    static bool matchRoEntry(const Tb376fcImuRegFileView &e, const char *normPath) {
        if (!e.name || e.dir_id >= TB376FC_IMU_REG_DIR_COUNT) return false;
        const char *dir = kTb376fcImuRegDirs[e.dir_id];
        const size_t dlen = strLen(dir);
        if (!strStartsWith(normPath, dir) || normPath[dlen] != '/') return false;
        return strEq(normPath + dlen + 1u, e.name);
    }

    int32_t findRo(const char *normPath) const {
        for (uint32_t i = 0u; i < roFileCount; ++i) {
            if (matchRoEntry(roFiles[i], normPath)) return static_cast<int32_t>(i);
        }
        return -1;
    }

    int32_t findScratch(const char *normPath) const {
        for (uint32_t i = 0u; i < kMaxScratch; ++i) {
            if (scratch[i].used && !scratch[i].unlinked && strEq(scratch[i].path, normPath)) {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    bool scratchInUseByOpenFd(int32_t si) const {
        for (uint32_t i = 0u; i < kMaxFds; ++i) {
            if (fds[i].used && fds[i].isScratch && fds[i].targetIdx == si) {
                return true;
            }
        }
        return false;
    }

    bool closeFd(uint32_t fd) {
        if (fd == 0u || fd > kMaxFds || !fds[fd - 1u].used) return false;
        const bool wasScratch = fds[fd - 1u].isScratch;
        const int32_t si = fds[fd - 1u].targetIdx;
        fds[fd - 1u].used = false;
        if (wasScratch && si >= 0 && si < static_cast<int32_t>(kMaxScratch) &&
            scratch[si].unlinked && !scratchInUseByOpenFd(si)) {
            scratch[si].used = false;
            scratch[si].unlinked = false;
            scratch[si].size = 0u;
            scratch[si].path[0] = '\0';
        }
        return true;
    }

    static bool isKnownDir(const char *p) {
        return strEq(p, "/") || strEq(p, "/vendor") || strEq(p, "/vendor/etc") ||
               strEq(p, "/vendor/etc/sensors") || strEq(p, "/vendor/etc/sensors/config") ||
               strEq(p, "/mnt") || strEq(p, "/mnt/vendor") || strEq(p, "/mnt/vendor/persist") ||
               strEq(p, "/mnt/vendor/persist/sensors") ||
               strEq(p, "/mnt/vendor/persist/sensors/registry") ||
               strEq(p, "/mnt/vendor/persist/sensors/registry/registry");
    }

    static bool isVirtualConfigJson(const char *p) {
        return strStartsWith(p, "/vendor/etc/sensors/config/") && strEndsWith(p, ".json");
    }

    bool statPath(const char *rawPath, bool *outIsDir, uint64_t *outSize, uint64_t *outIno) const {
        char p[kMaxPathLen];
        normalizePath(rawPath, p, sizeof(p));
        const int32_t si = findScratch(p);
        if (si >= 0) {
            if (outIsDir) *outIsDir = false;
            if (outSize)  *outSize  = scratch[si].size;
            if (outIno)   *outIno   = static_cast<uint64_t>(5000 + si);
            return true;
        }
        const int32_t ri = findRo(p);
        if (ri >= 0) {
            if (outIsDir) *outIsDir = false;
            if (outSize)  *outSize  = roFiles[ri].size;
            if (outIno)   *outIno   = static_cast<uint64_t>(100 + ri);
            return true;
        }
        if (isKnownDir(p)) {
            if (outIsDir) *outIsDir = true;
            if (outSize)  *outSize  = 4096ull;
            if (outIno)   *outIno   = 50ull;
            return true;
        }
        if (isVirtualConfigJson(p)) {
            if (outIsDir) *outIsDir = false;
            if (outSize)  *outSize  = 1024ull;
            if (outIno)   *outIno   = 9000ull;
            return true;
        }
        return false;
    }

    int32_t openFile(const char *rawPath, const char *mode) {
        char p[kMaxPathLen];
        normalizePath(rawPath, p, sizeof(p));
        bool wantWrite = false, wantTrunc = false, wantAppend = false;
        if (mode) {
            for (size_t i = 0u; mode[i] != '\0'; ++i) {
                if (mode[i] == 'w') { wantWrite = true; wantTrunc = true; }
                else if (mode[i] == 'a') { wantWrite = true; wantAppend = true; }
                else if (mode[i] == '+') { wantWrite = true; }
            }
        }
        int32_t fdIdx = -1;
        for (uint32_t i = 0u; i < kMaxFds; ++i) {
            if (!fds[i].used) { fdIdx = static_cast<int32_t>(i); break; }
        }
        if (fdIdx < 0) return -1;

        if (wantWrite) {
            int32_t si = findScratch(p);
            if (si < 0) {
                for (uint32_t i = 0u; i < kMaxScratch; ++i) {
                    if (!scratch[i].used) { si = static_cast<int32_t>(i); break; }
                }
                if (si < 0) {
                    /* Recycle a scratch slot ONLY if no open fd currently references it. */
                    for (uint32_t i = 0u; i < kMaxScratch; ++i) {
                        if (!scratchInUseByOpenFd(static_cast<int32_t>(i))) {
                            si = static_cast<int32_t>(i);
                            break;
                        }
                    }
                    if (si < 0) return -1;
                }
                scratch[si].used = true;
                scratch[si].unlinked = false;
                tb376fc_imu_frpc::zeroMem(scratch[si].path, sizeof(scratch[si].path));
                const size_t pl = strLen(p);
                tb376fc_imu_frpc::copyMem(scratch[si].path, p, (pl < kMaxPathLen) ? pl : (kMaxPathLen - 1u));
                scratch[si].size = 0u;
                if (!wantTrunc) {
                    const int32_t ri = findRo(p);
                    if (ri >= 0 && roFiles[ri].size <= kScratchFileCap && roFiles[ri].data != nullptr) {
                        scratch[si].size = roFiles[ri].size;
                        tb376fc_imu_frpc::copyMem(scratch[si].data, roFiles[ri].data, scratch[si].size);
                    }
                }
            } else if (wantTrunc) {
                scratch[si].size = 0u;
            }
            fds[fdIdx] = { true, true, true, false, si, wantAppend ? scratch[si].size : 0u };
            return fdIdx + 1;
        }

        const int32_t si = findScratch(p);
        if (si >= 0) {
            fds[fdIdx] = { true, true, false, false, si, 0u };
            return fdIdx + 1;
        }
        const int32_t ri = findRo(p);
        if (ri >= 0) {
            fds[fdIdx] = { true, false, false, false, ri, 0u };
            return fdIdx + 1;
        }
        return -1;
    }

    bool removePath(const char *rawPath) {
        char p[kMaxPathLen];
        normalizePath(rawPath, p, sizeof(p));
        const int32_t si = findScratch(p);
        if (si >= 0) {
            if (scratchInUseByOpenFd(si)) {
                scratch[si].unlinked = true;
                scratch[si].path[0] = '\0';
            } else {
                scratch[si].used = false;
                scratch[si].unlinked = false;
                scratch[si].size = 0u;
            }
            return true;
        }
        return true;
    }

    bool renamePath(const char *oldRaw, const char *newRaw) {
        char o[kMaxPathLen], n[kMaxPathLen];
        normalizePath(oldRaw, o, sizeof(o));
        normalizePath(newRaw, n, sizeof(n));
        const int32_t oi = findScratch(o);
        if (oi >= 0) {
            const int32_t ni = findScratch(n);
            if (ni >= 0 && ni != oi) {
                if (scratchInUseByOpenFd(ni)) {
                    scratch[ni].unlinked = true;
                    scratch[ni].path[0] = '\0';
                } else {
                    scratch[ni].used = false;
                    scratch[ni].unlinked = false;
                    scratch[ni].size = 0u;
                }
            }
            tb376fc_imu_frpc::zeroMem(scratch[oi].path, sizeof(scratch[oi].path));
            const size_t nl = strLen(n);
            tb376fc_imu_frpc::copyMem(scratch[oi].path, n, (nl < kMaxPathLen) ? nl : (kMaxPathLen - 1u));
        }
        return true;
    }

    uint64_t openDir(const char *rawPath) {
        char p[kMaxPathLen];
        normalizePath(rawPath, p, sizeof(p));
        if (!isKnownDir(p)) return 0ull;
        for (uint32_t i = 0u; i < kMaxDirs; ++i) {
            if (!dirs[i].used) {
                dirs[i].used = true;
                tb376fc_imu_frpc::zeroMem(dirs[i].dirPath, sizeof(dirs[i].dirPath));
                const size_t pl = strLen(p);
                tb376fc_imu_frpc::copyMem(dirs[i].dirPath, p, (pl < kMaxPathLen) ? pl : (kMaxPathLen - 1u));
                dirs[i].roCursor = 0u;
                dirs[i].scratchCursor = 0u;
                return static_cast<uint64_t>(i + 1u);
            }
        }
        return 0ull;
    }

    bool readDirNext(uint64_t handle, int32_t *outIno, char outName[256], bool *outEof) {
        if (handle == 0ull || handle > kMaxDirs || !dirs[handle - 1u].used) return false;
        OpenDir &d = dirs[handle - 1u];
        const size_t dlen = strLen(d.dirPath);
        while (d.roCursor < roFileCount) {
            const uint32_t idx = d.roCursor++;
            const Tb376fcImuRegFileView &e = roFiles[idx];
            if (e.name && e.dir_id < TB376FC_IMU_REG_DIR_COUNT && strEq(kTb376fcImuRegDirs[e.dir_id], d.dirPath)) {
                tb376fc_imu_frpc::zeroMem(outName, 256u);
                const size_t bl = strLen(e.name);
                tb376fc_imu_frpc::copyMem(outName, e.name, (bl < 255u) ? bl : 255u);
                *outIno = static_cast<int32_t>(100u + idx);
                *outEof = false;
                return true;
            }
        }
        while (d.scratchCursor < kMaxScratch) {
            const uint32_t si = d.scratchCursor++;
            if (!scratch[si].used || scratch[si].unlinked) continue;
            const char *fp = scratch[si].path;
            if (findRo(fp) >= 0) continue;
            if (strStartsWith(fp, d.dirPath) && fp[dlen] == '/') {
                const char *base = fp + dlen + 1u;
                if (!strContains(base, "/")) {
                    tb376fc_imu_frpc::zeroMem(outName, 256u);
                    const size_t bl = strLen(base);
                    tb376fc_imu_frpc::copyMem(outName, base, (bl < 255u) ? bl : 255u);
                    *outIno = static_cast<int32_t>(5000u + si);
                    *outEof = false;
                    return true;
                }
            }
        }
        tb376fc_imu_frpc::zeroMem(outName, 256u);
        *outIno = 0;
        *outEof = true;
        return true;
    }
};

}  // namespace tb376fc_imu_vfs

#endif /* TB376FC_IMU_VFS_H */
