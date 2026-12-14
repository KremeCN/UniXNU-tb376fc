// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP, WCN7750 Orne BT 6.0)
// Freestanding HCI Scanner, BLE HOGP (0x1812) + Classic HID (0x0011/0x0013)
// Host Engine, SMP Just-Works AES-128 Crypto, HID Translator & Shadow HCI Bridge.

#include "Tb376fcBtEngine.h"

namespace {

// ===========================================================================
// Zero-FP/SIMD Byte, Endian & String Primitives
// ===========================================================================
inline void btZero(void *dst, size_t n) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < n; ++i) {
        p[i] = 0U;
    }
}

inline void btCopy(void *dst, const void *src, size_t n) {
    uint8_t *d = static_cast<uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0U; i < n; ++i) {
        d[i] = s[i];
    }
}

inline bool btEq(const uint8_t *a, const uint8_t *b, size_t n) {
    for (size_t i = 0U; i < n; ++i) {
        if (a[i] != b[i]) return false;
    }
    return true;
}

inline size_t btStrLen(const char *s) {
    if (!s) return 0U;
    size_t n = 0U;
    while (s[n] != '\0') ++n;
    return n;
}

inline char btToLower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c + ('a' - 'A')) : c;
}

inline bool btStartsWithCaseInsensitive(const char *str, const char *prefix) {
    if (!str || !prefix) return false;
    size_t i = 0U;
    while (prefix[i] != '\0') {
        if (str[i] == '\0') return false;
        if (btToLower(str[i]) != btToLower(prefix[i])) return false;
        ++i;
    }
    return true;
}

inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8U));
}

inline uint32_t rdLe24(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U);
}

inline void wrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void wrLe32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

// Lightweight integer-only formatter (zero stdlib snprintf / va_list FP save)
struct StrBuilder {
    char  *buf;
    size_t cap;
    size_t pos;

    void init(char *b, size_t c) {
        buf = b;
        cap = c;
        pos = 0U;
        if (buf && cap > 0U) buf[0] = '\0';
    }
    void putc(char c) {
        if (!buf || cap == 0U) return;
        if (pos + 1U < cap) {
            buf[pos++] = c;
            buf[pos] = '\0';
        }
    }
    void puts(const char *s) {
        if (!s) return;
        while (*s != '\0') putc(*s++);
    }
    void putJsonEscaped(const char *s) {
        if (!s) return;
        for (size_t i = 0U; s[i] != '\0'; ++i) {
            const unsigned char c = static_cast<unsigned char>(s[i]);
            if (c == '"' || c == '\\') {
                putc('\\');
                putc(static_cast<char>(c));
            } else if (c >= 0x20U && c < 0x7FU) {
                putc(static_cast<char>(c));
            }
        }
    }
    void putU64(uint64_t v) {
        char tmp[24];
        size_t n = 0U;
        if (v == 0ULL) {
            putc('0');
            return;
        }
        while (v > 0ULL && n < sizeof(tmp)) {
            tmp[n++] = static_cast<char>('0' + (v % 10ULL));
            v /= 10ULL;
        }
        while (n > 0U) {
            putc(tmp[--n]);
        }
    }
    void putI32(int32_t v) {
        if (v < 0) {
            putc('-');
            const uint64_t mag = static_cast<uint64_t>(-(static_cast<int64_t>(v)));
            putU64(mag);
        } else {
            putU64(static_cast<uint64_t>(v));
        }
    }
    void putHexByte(uint8_t b, bool upper) {
        const char *lut = upper ? "0123456789ABCDEF" : "0123456789abcdef";
        putc(lut[(b >> 4U) & 0x0FU]);
        putc(lut[b & 0x0FU]);
    }
    void putHex16(uint16_t v) {
        puts("0x");
        putHexByte(static_cast<uint8_t>((v >> 8U) & 0xFFU), false);
        putHexByte(static_cast<uint8_t>(v & 0xFFU), false);
    }
    void putMacMsb(const uint8_t lsb[6], bool upper) {
        for (int i = 5; i >= 0; --i) {
            if (i < 5) putc(':');
            putHexByte(lsb[i], upper);
        }
    }
};

void emitLog(Tb376fcBtEngine *eng, const char *line) {
    if (eng && eng->cb.onLogLine && line) {
        eng->cb.onLogLine(eng->cb.ctx, line);
    }
}

uint64_t nextRand64(Tb376fcBtEngine *eng) {
    uint64_t x = eng->prngState;
    if (x == 0ULL) x = 0x9E3779B97F4A7C15ULL;
    x ^= x >> 12U;
    x ^= x << 25U;
    x ^= x >> 27U;
    eng->prngState = x;
    return x * 0x2545F4914F6CDD1DULL;
}

void fillRandBytes(Tb376fcBtEngine *eng, uint8_t *out, size_t n) {
    size_t i = 0U;
    while (i < n) {
        const uint64_t r = nextRand64(eng);
        for (unsigned b = 0U; b < 8U && i < n; ++b, ++i) {
            out[i] = static_cast<uint8_t>((r >> (b * 8U)) & 0xFFU);
        }
    }
}

// ===========================================================================
// AES-128 Encryption Table (FIPS-197, Pure Integer, 0 FP/SIMD)
// ===========================================================================
static const uint8_t kAesSbox[256] = {
    0x63U,0x7cU,0x77U,0x7bU,0xf2U,0x6bU,0x6fU,0xc5U,0x30U,0x01U,0x67U,0x2bU,0xfeU,0xd7U,0xabU,0x76U,
    0xcaU,0x82U,0xc9U,0x7dU,0xfaU,0x59U,0x47U,0xf0U,0xadU,0xd4U,0xa2U,0xafU,0x9cU,0xa4U,0x72U,0xc0U,
    0xb7U,0xfdU,0x93U,0x26U,0x36U,0x3fU,0xf7U,0xccU,0x34U,0xa5U,0xe5U,0xf1U,0x71U,0xd8U,0x31U,0x15U,
    0x04U,0xc7U,0x23U,0xc3U,0x18U,0x96U,0x05U,0x9aU,0x07U,0x12U,0x80U,0xe2U,0xebU,0x27U,0xb2U,0x75U,
    0x09U,0x83U,0x2cU,0x1aU,0x1bU,0x6eU,0x5aU,0xa0U,0x52U,0x3bU,0xd6U,0xb3U,0x29U,0xe3U,0x2fU,0x84U,
    0x53U,0xd1U,0x00U,0xedU,0x20U,0xfcU,0xb1U,0x5bU,0x6aU,0xcbU,0xbeU,0x39U,0x4aU,0x4cU,0x58U,0xcfU,
    0xd0U,0xefU,0xaaU,0xfbU,0x43U,0x4dU,0x33U,0x85U,0x45U,0xf9U,0x02U,0x7fU,0x50U,0x3cU,0x9fU,0xa8U,
    0x51U,0xa3U,0x40U,0x8fU,0x92U,0x9dU,0x38U,0xf5U,0xbcU,0xb6U,0xdaU,0x21U,0x10U,0xffU,0xf3U,0xd2U,
    0xcdU,0x0cU,0x13U,0xecU,0x5fU,0x97U,0x44U,0x17U,0xc4U,0xa7U,0x7eU,0x3dU,0x64U,0x5dU,0x19U,0x73U,
    0x60U,0x81U,0x4fU,0xdcU,0x22U,0x2aU,0x90U,0x88U,0x46U,0xeeU,0xb8U,0x14U,0xdeU,0x5eU,0x0bU,0xdbU,
    0xe0U,0x32U,0x3aU,0x0aU,0x49U,0x06U,0x24U,0x5cU,0xc2U,0xd3U,0xacU,0x62U,0x91U,0x95U,0xe4U,0x79U,
    0xe7U,0xc8U,0x37U,0x6dU,0x8dU,0xd5U,0x4eU,0xa9U,0x6cU,0x56U,0xf4U,0xeaU,0x65U,0x7aU,0xaeU,0x08U,
    0xbaU,0x78U,0x25U,0x2eU,0x1cU,0xa6U,0xb4U,0xc6U,0xe8U,0xddU,0x74U,0x1fU,0x4bU,0xbdU,0x8bU,0x8aU,
    0x70U,0x3eU,0xb5U,0x66U,0x48U,0x03U,0xf6U,0x0eU,0x61U,0x35U,0x57U,0xb9U,0x86U,0xc1U,0x1dU,0x9eU,
    0xe1U,0xf8U,0x98U,0x11U,0x69U,0xd9U,0x8eU,0x94U,0x9bU,0x1eU,0x87U,0xe9U,0xceU,0x55U,0x28U,0xdfU,
    0x8cU,0xa1U,0x89U,0x0dU,0xbfU,0xe6U,0x42U,0x68U,0x41U,0x99U,0x2dU,0x0fU,0xb0U,0x54U,0xbbU,0x16U
};

static const uint8_t kAesRcon[10] = {
    0x01U, 0x02U, 0x04U, 0x08U, 0x10U, 0x20U, 0x40U, 0x80U, 0x1bU, 0x36U
};

inline uint8_t aesXtime(uint8_t a) {
    return static_cast<uint8_t>(((a & 0x80U) != 0U) ? (((a << 1U) ^ 0x1bU) & 0xFFU) : ((a << 1U) & 0xFFU));
}

// ===========================================================================
// HCI / L2CAP / ATT / SMP / HIDP Protocol Constants
// ===========================================================================
constexpr uint8_t  kH4Cmd = 0x01U;
constexpr uint8_t  kH4Acl = 0x02U;
constexpr uint8_t  kH4Sco = 0x03U;
constexpr uint8_t  kH4Evt = 0x04U;
constexpr uint8_t  kH4Iso = 0x05U;

// HCI Commands
constexpr uint16_t kHciOpInquiry                 = 0x0401U;
constexpr uint16_t kHciOpInquiryCancel           = 0x0402U;
constexpr uint16_t kHciOpCreateConnection        = 0x0405U;
constexpr uint16_t kHciOpDisconnect              = 0x0406U;
constexpr uint16_t kHciOpAcceptConnReq           = 0x0409U;
constexpr uint16_t kHciOpLinkKeyReqReply         = 0x040BU;
constexpr uint16_t kHciOpLinkKeyReqNegReply      = 0x040CU;
constexpr uint16_t kHciOpPinCodeReqReply         = 0x040DU;
constexpr uint16_t kHciOpAuthRequested           = 0x0411U;
constexpr uint16_t kHciOpSetConnEncryption       = 0x0413U;
constexpr uint16_t kHciOpRemoteNameReq           = 0x0419U;
constexpr uint16_t kHciOpIoCapReqReply           = 0x042BU;
constexpr uint16_t kHciOpUserConfirmReqReply     = 0x042CU;

constexpr uint16_t kHciOpSetEventMask            = 0x0C01U;
constexpr uint16_t kHciOpReadLocalName           = 0x0C14U;
constexpr uint16_t kHciOpWriteInquiryMode        = 0x0C45U;
constexpr uint16_t kHciOpWriteSimplePairingMode  = 0x0C56U;
constexpr uint16_t kHciOpWriteLeHostSupport      = 0x0C6DU;

constexpr uint16_t kHciOpReadLocalVer            = 0x1001U;
constexpr uint16_t kHciOpReadLocalCommands       = 0x1002U;
constexpr uint16_t kHciOpReadLocalFeatures       = 0x1003U;
constexpr uint16_t kHciOpReadBufferSize          = 0x1005U;
constexpr uint16_t kHciOpReadBdAddr              = 0x1009U;

constexpr uint16_t kHciOpLeSetEventMask          = 0x2001U;
constexpr uint16_t kHciOpLeReadBufferSize        = 0x2002U;
constexpr uint16_t kHciOpLeReadLocalFeatures     = 0x2003U;
constexpr uint16_t kHciOpLeSetRandomAddr         = 0x2005U;
constexpr uint16_t kHciOpLeSetScanParams         = 0x200BU;
constexpr uint16_t kHciOpLeSetScanEnable         = 0x200CU;
constexpr uint16_t kHciOpLeCreateConn            = 0x200DU;
constexpr uint16_t kHciOpLeReadFilterListSize    = 0x200FU;
constexpr uint16_t kHciOpLeEnableEncryption      = 0x2019U;
constexpr uint16_t kHciOpLeConnParamReqReply     = 0x2020U;
constexpr uint16_t kHciOpLeSetExtScanParams      = 0x2041U;
constexpr uint16_t kHciOpLeSetExtScanEnable      = 0x2042U;
constexpr uint16_t kHciOpLeExtCreateConn         = 0x2043U;

// HCI Events
constexpr uint8_t  kHciEvtInquiryComplete        = 0x01U;
constexpr uint8_t  kHciEvtInquiryResult          = 0x02U;
constexpr uint8_t  kHciEvtConnComplete           = 0x03U;
constexpr uint8_t  kHciEvtConnRequest            = 0x04U;
constexpr uint8_t  kHciEvtDisconnComplete        = 0x05U;
constexpr uint8_t  kHciEvtAuthComplete           = 0x06U;
constexpr uint8_t  kHciEvtRemoteNameComplete     = 0x07U;
constexpr uint8_t  kHciEvtEncryptionChange       = 0x08U;
constexpr uint8_t  kHciEvtCmdComplete            = 0x0EU;
constexpr uint8_t  kHciEvtCmdStatus              = 0x0FU;
constexpr uint8_t  kHciEvtNumCompPkts            = 0x13U;
constexpr uint8_t  kHciEvtPinCodeReq             = 0x16U;
constexpr uint8_t  kHciEvtLinkKeyReq             = 0x17U;
constexpr uint8_t  kHciEvtLinkKeyNotif           = 0x18U;
constexpr uint8_t  kHciEvtInquiryResultRssi      = 0x22U;
constexpr uint8_t  kHciEvtExtInquiryResult       = 0x2FU;
constexpr uint8_t  kHciEvtEncKeyRefresh          = 0x30U;
constexpr uint8_t  kHciEvtIoCapReq               = 0x31U;
constexpr uint8_t  kHciEvtUserConfirmReq         = 0x33U;
constexpr uint8_t  kHciEvtLeMeta                 = 0x3EU;

constexpr uint8_t  kLeSubConnComplete            = 0x01U;
constexpr uint8_t  kLeSubAdvReport               = 0x02U;
constexpr uint8_t  kLeSubRemoteConnParamReq      = 0x06U;
constexpr uint8_t  kLeSubEnhConnComplete         = 0x0AU;
constexpr uint8_t  kLeSubExtAdvReport            = 0x0DU;

// L2CAP Fixed & Dynamic CIDs / PSMs
constexpr uint16_t kL2capCidClassicSig           = 0x0001U;
constexpr uint16_t kL2capCidAtt                  = 0x0004U;
constexpr uint16_t kL2capCidLeSig                = 0x0005U;
constexpr uint16_t kL2capCidSmp                  = 0x0006U;
constexpr uint16_t kPsmHidControl                = 0x0011U;
constexpr uint16_t kPsmHidInterrupt              = 0x0013U;
constexpr uint16_t kLocalCidHidCtrl              = 0x0040U;
constexpr uint16_t kLocalCidHidIntr              = 0x0041U;

// ATT Opcodes & GATT UUIDs
constexpr uint8_t  kAttErrorRsp                  = 0x01U;
constexpr uint8_t  kAttExchangeMtuReq            = 0x02U;
constexpr uint8_t  kAttExchangeMtuRsp            = 0x03U;
constexpr uint8_t  kAttFindInfoReq               = 0x04U;
constexpr uint8_t  kAttFindInfoRsp               = 0x05U;
constexpr uint8_t  kAttReadByTypeReq             = 0x08U;
constexpr uint8_t  kAttReadByTypeRsp             = 0x09U;
constexpr uint8_t  kAttReadReq                   = 0x0AU;
constexpr uint8_t  kAttReadRsp                   = 0x0BU;
constexpr uint8_t  kAttReadBlobReq               = 0x0CU;
constexpr uint8_t  kAttReadBlobRsp               = 0x0DU;
constexpr uint8_t  kAttReadByGroupTypeReq        = 0x10U;
constexpr uint8_t  kAttReadByGroupTypeRsp        = 0x11U;
constexpr uint8_t  kAttWriteReq                  = 0x12U;
constexpr uint8_t  kAttWriteRsp                  = 0x13U;
constexpr uint8_t  kAttHandleValueNotif          = 0x1BU;
constexpr uint8_t  kAttHandleValueInd            = 0x1DU;
constexpr uint8_t  kAttHandleValueCfm            = 0x1EU;

constexpr uint16_t kUuidPrimaryService           = 0x2800U;
constexpr uint16_t kUuidCharacteristic           = 0x2803U;
constexpr uint16_t kUuidCccd                     = 0x2902U;
constexpr uint16_t kUuidReportRef                = 0x2908U;
constexpr uint16_t kUuidHogpService              = 0x1812U;
constexpr uint16_t kUuidClassicHidSvc            = 0x1124U;
constexpr uint16_t kUuidBootKbdInput             = 0x2A22U;
constexpr uint16_t kUuidBootMouseInput           = 0x2A33U;
constexpr uint16_t kUuidReportMap                = 0x2A4BU;
constexpr uint16_t kUuidReportChar               = 0x2A4DU;
constexpr uint16_t kUuidProtocolMode             = 0x2A4EU;

// SMP Opcodes
constexpr uint8_t  kSmpPairingReq                = 0x01U;
constexpr uint8_t  kSmpPairingRsp                = 0x02U;
constexpr uint8_t  kSmpPairingConfirm            = 0x03U;
constexpr uint8_t  kSmpPairingRandom             = 0x04U;
constexpr uint8_t  kSmpPairingFailed             = 0x05U;
constexpr uint8_t  kSmpEncryptInfo               = 0x06U;
constexpr uint8_t  kSmpMasterIdent               = 0x07U;
constexpr uint8_t  kSmpSecurityReq               = 0x0BU;

} // namespace

// ===========================================================================
// Exported Descriptors (Keyboard+Consumer 87B, Mouse+Pointer+Scroll 75B)
// ===========================================================================
extern "C" {

const uint8_t tb376fc_bt_eng_kbd_consumer_descriptor[TB376FC_BT_ENG_KBD_CONS_DESC_BYTES] = {
    // Report ID 1: Standard 6KRO Keyboard (Generic Desktop 0x01 / Keyboard 0x06) -> 9 bytes
    0x05U, 0x01U,       // Usage Page (Generic Desktop = 0x01)
    0x09U, 0x06U,       // Usage (Keyboard = 0x06)
    0xA1U, 0x01U,       // Collection (Application)
    0x85U, 0x01U,       //   Report ID (1)
    0x05U, 0x07U,       //   Usage Page (Keyboard/Keypad = 0x07)
    0x19U, 0xE0U,       //   Usage Minimum (Left Control = 0xE0)
    0x29U, 0xE7U,       //   Usage Maximum (Right GUI = 0xE7)
    0x15U, 0x00U,       //   Logical Minimum (0)
    0x25U, 0x01U,       //   Logical Maximum (1)
    0x75U, 0x01U,       //   Report Size (1)
    0x95U, 0x08U,       //   Report Count (8)
    0x81U, 0x02U,       //   Input (Data, Var, Abs)
    0x75U, 0x08U,       //   Report Size (8)
    0x95U, 0x01U,       //   Report Count (1)
    0x81U, 0x03U,       //   Input (Const, Var, Abs)
    0x15U, 0x00U,       //   Logical Minimum (0)
    0x26U, 0xE7U, 0x00U,//   Logical Maximum (231)
    0x19U, 0x00U,       //   Usage Minimum (0)
    0x2AU, 0xE7U, 0x00U,//   Usage Maximum (231)
    0x75U, 0x08U,       //   Report Size (8)
    0x95U, 0x06U,       //   Report Count (6)
    0x81U, 0x00U,       //   Input (Data, Ary, Abs)
    0xC0U,              // End Collection
    // Report ID 3: Safe Consumer Media Keys (0x0C / 0x01 — 0x40 Menu STRICTLY ABSENT!) -> 2 bytes
    0x05U, 0x0CU,       // Usage Page (Consumer = 0x0C)
    0x09U, 0x01U,       // Usage (Consumer Control = 0x01)
    0xA1U, 0x01U,       // Collection (Application)
    0x85U, 0x03U,       //   Report ID (3)
    0x15U, 0x00U,       //   Logical Minimum (0)
    0x25U, 0x01U,       //   Logical Maximum (1)
    0x75U, 0x01U,       //   Report Size (1)
    0x95U, 0x07U,       //   Report Count (7)
    0x09U, 0xE9U,       //   Usage (Volume Increment = 0xE9)
    0x09U, 0xEAU,       //   Usage (Volume Decrement = 0xEA)
    0x09U, 0xE2U,       //   Usage (Mute = 0xE2)
    0x09U, 0xCDU,       //   Usage (Play/Pause = 0xCD)
    0x09U, 0xB5U,       //   Usage (Scan Next Track = 0xB5)
    0x09U, 0xB6U,       //   Usage (Scan Previous Track = 0xB6)
    0x0AU, 0x21U, 0x02U,//   Usage (AC Search = 0x0221)
    0x81U, 0x02U,       //   Input (Data, Var, Abs)
    0x75U, 0x01U,       //   Report Size (1)
    0x95U, 0x01U,       //   Report Count (1)
    0x81U, 0x03U,       //   Input (Const, Var, Abs)
    0xC0U               // End Collection
};

const uint8_t tb376fc_bt_eng_mouse_pointer_descriptor[TB376FC_BT_ENG_MOUSE_DESC_BYTES] = {
    // Report ID 2: 5-Button Relative Mouse + 16-bit X/Y + Vertical Wheel + Horizontal AC Pan -> 8 bytes
    0x05U, 0x01U,       // Usage Page (Generic Desktop = 0x01)
    0x09U, 0x02U,       // Usage (Mouse = 0x02)
    0xA1U, 0x01U,       // Collection (Application)
    0x85U, 0x02U,       //   Report ID (2)
    0x09U, 0x01U,       //   Usage (Pointer = 0x01)
    0xA1U, 0x00U,       //   Collection (Physical)
    0x05U, 0x09U,       //     Usage Page (Button = 0x09)
    0x19U, 0x01U,       //     Usage Minimum (Button 1)
    0x29U, 0x05U,       //     Usage Maximum (Button 5)
    0x15U, 0x00U,       //     Logical Minimum (0)
    0x25U, 0x01U,       //     Logical Maximum (1)
    0x75U, 0x01U,       //     Report Size (1)
    0x95U, 0x05U,       //     Report Count (5)
    0x81U, 0x02U,       //     Input (Data, Var, Abs)
    0x75U, 0x03U,       //     Report Size (3)
    0x95U, 0x01U,       //     Report Count (1)
    0x81U, 0x03U,       //     Input (Const, Var, Abs)
    0x05U, 0x01U,       //     Usage Page (Generic Desktop = 0x01)
    0x16U, 0x01U, 0xF8U,//     Logical Minimum (-2047)
    0x26U, 0xFFU, 0x07U,//     Logical Maximum (+2047)
    0x75U, 0x10U,       //     Report Size (16)
    0x95U, 0x02U,       //     Report Count (2)
    0x09U, 0x30U,       //     Usage (X = 0x30)
    0x09U, 0x31U,       //     Usage (Y = 0x31)
    0x81U, 0x06U,       //     Input (Data, Var, Rel)
    0x15U, 0x81U,       //     Logical Minimum (-127)
    0x25U, 0x7FU,       //     Logical Maximum (+127)
    0x75U, 0x08U,       //     Report Size (8)
    0x95U, 0x01U,       //     Report Count (1)
    0x09U, 0x38U,       //     Usage (Wheel = 0x38)
    0x81U, 0x06U,       //     Input (Data, Var, Rel)
    0x05U, 0x0CU,       //     Usage Page (Consumer = 0x0C)
    0x0AU, 0x38U, 0x02U,//     Usage (AC Pan = 0x0238)
    0x95U, 0x01U,       //     Report Count (1)
    0x81U, 0x06U,       //     Input (Data, Var, Rel)
    0xC0U,              //   End Collection (Physical)
    0xC0U               // End Collection (Application)
};

int tb376fc_bt_eng_validate_hid_descriptor(const uint8_t *desc, size_t len) {
    if (!desc || len < 8U) return TB376FC_BT_ENG_ERR_ARG;
    uint32_t usagePage = 0U;
    int32_t  collDepth = 0;
    uint32_t topColls  = 0U;
    size_t i = 0U;
    while (i < len) {
        const uint8_t prefix = desc[i++];
        if (prefix == 0xFEU) return TB376FC_BT_ENG_ERR_PROTO; // no long items expected
        const uint8_t szCode = prefix & 0x03U;
        const size_t  dlen   = (szCode == 3U) ? 4U : static_cast<size_t>(szCode);
        if (i + dlen > len) return TB376FC_BT_ENG_ERR_PROTO;
        uint32_t val = 0U;
        for (size_t k = 0U; k < dlen; ++k) {
            val |= (static_cast<uint32_t>(desc[i + k]) << (8U * k));
        }
        const uint8_t tagType = static_cast<uint8_t>(prefix & 0xFCU);
        if (tagType == 0x04U) { // Usage Page
            usagePage = val;
        } else if (tagType == 0x08U) { // Usage
            if (usagePage == 0x0CU && val == 0x40U) {
                return TB376FC_BT_ENG_ERR_FORBIDDEN_MENU;
            }
        } else if (tagType == 0xA0U) { // Collection
            if (collDepth == 0) ++topColls;
            ++collDepth;
        } else if (tagType == 0xC0U) { // End Collection
            --collDepth;
            if (collDepth < 0) return TB376FC_BT_ENG_ERR_PROTO;
        }
        i += dlen;
    }
    return (collDepth == 0 && topColls > 0U) ? TB376FC_BT_ENG_OK : TB376FC_BT_ENG_ERR_PROTO;
}

// ===========================================================================
// AES-128 & Bluetooth SMP c1 / s1 Crypto (0 FP/SIMD)
// ===========================================================================
void tb376fc_bt_eng_aes128_be(const uint8_t keyBe[16], const uint8_t plainBe[16], uint8_t outBe[16]) {
    if (!keyBe || !plainBe || !outBe) return;
    uint8_t rk[176];
    btCopy(rk, keyBe, 16U);
    for (unsigned w = 4U; w < 44U; ++w) {
        uint8_t t0 = rk[(w - 1U) * 4U + 0U];
        uint8_t t1 = rk[(w - 1U) * 4U + 1U];
        uint8_t t2 = rk[(w - 1U) * 4U + 2U];
        uint8_t t3 = rk[(w - 1U) * 4U + 3U];
        if ((w & 3U) == 0U) {
            const uint8_t u0 = static_cast<uint8_t>(kAesSbox[t1] ^ kAesRcon[(w >> 2U) - 1U]);
            const uint8_t u1 = kAesSbox[t2];
            const uint8_t u2 = kAesSbox[t3];
            const uint8_t u3 = kAesSbox[t0];
            t0 = u0; t1 = u1; t2 = u2; t3 = u3;
        }
        rk[w * 4U + 0U] = static_cast<uint8_t>(rk[(w - 4U) * 4U + 0U] ^ t0);
        rk[w * 4U + 1U] = static_cast<uint8_t>(rk[(w - 4U) * 4U + 1U] ^ t1);
        rk[w * 4U + 2U] = static_cast<uint8_t>(rk[(w - 4U) * 4U + 2U] ^ t2);
        rk[w * 4U + 3U] = static_cast<uint8_t>(rk[(w - 4U) * 4U + 3U] ^ t3);
    }

    uint8_t st[16];
    for (unsigned i = 0U; i < 16U; ++i) {
        st[i] = static_cast<uint8_t>(plainBe[i] ^ rk[i]);
    }
    for (unsigned rnd = 1U; rnd <= 10U; ++rnd) {
        uint8_t sr[16];
        sr[0]  = kAesSbox[st[0]];  sr[1]  = kAesSbox[st[5]];  sr[2]  = kAesSbox[st[10]]; sr[3]  = kAesSbox[st[15]];
        sr[4]  = kAesSbox[st[4]];  sr[5]  = kAesSbox[st[9]];  sr[6]  = kAesSbox[st[14]]; sr[7]  = kAesSbox[st[3]];
        sr[8]  = kAesSbox[st[8]];  sr[9]  = kAesSbox[st[13]]; sr[10] = kAesSbox[st[2]];  sr[11] = kAesSbox[st[7]];
        sr[12] = kAesSbox[st[12]]; sr[13] = kAesSbox[st[1]];  sr[14] = kAesSbox[st[6]];  sr[15] = kAesSbox[st[11]];

        if (rnd < 10U) {
            for (unsigned c = 0U; c < 4U; ++c) {
                const uint8_t s0 = sr[4U * c + 0U];
                const uint8_t s1 = sr[4U * c + 1U];
                const uint8_t s2 = sr[4U * c + 2U];
                const uint8_t s3 = sr[4U * c + 3U];
                const uint8_t x  = static_cast<uint8_t>(s0 ^ s1 ^ s2 ^ s3);
                st[4U * c + 0U] = static_cast<uint8_t>(s0 ^ x ^ aesXtime(static_cast<uint8_t>(s0 ^ s1)));
                st[4U * c + 1U] = static_cast<uint8_t>(s1 ^ x ^ aesXtime(static_cast<uint8_t>(s1 ^ s2)));
                st[4U * c + 2U] = static_cast<uint8_t>(s2 ^ x ^ aesXtime(static_cast<uint8_t>(s2 ^ s3)));
                st[4U * c + 3U] = static_cast<uint8_t>(s3 ^ x ^ aesXtime(static_cast<uint8_t>(s3 ^ s0)));
            }
        } else {
            btCopy(st, sr, 16U);
        }
        const unsigned rkOff = rnd * 16U;
        for (unsigned i = 0U; i < 16U; ++i) {
            st[i] = static_cast<uint8_t>(st[i] ^ rk[rkOff + i]);
        }
    }
    btCopy(outBe, st, 16U);
}

void tb376fc_bt_eng_smp_e_le(const uint8_t keyLe[16], const uint8_t plainLe[16], uint8_t outLe[16]) {
    if (!keyLe || !plainLe || !outLe) return;
    uint8_t kBe[16], pBe[16], oBe[16];
    for (unsigned i = 0U; i < 16U; ++i) {
        kBe[i] = keyLe[15U - i];
        pBe[i] = plainLe[15U - i];
    }
    tb376fc_bt_eng_aes128_be(kBe, pBe, oBe);
    for (unsigned i = 0U; i < 16U; ++i) {
        outLe[i] = oBe[15U - i];
    }
}

void tb376fc_bt_eng_smp_c1_le(
    const uint8_t kLe[16],
    const uint8_t rLe[16],
    const uint8_t preqWire[7],
    const uint8_t presWire[7],
    uint8_t iat,
    const uint8_t iaLe[6],
    uint8_t rat,
    const uint8_t raLe[6],
    uint8_t outConfirmLe[16]) {
    if (!kLe || !rLe || !preqWire || !presWire || !iaLe || !raLe || !outConfirmLe) return;
    uint8_t p1[16], p2[16], t1[16], e1[16], t2[16];
    p1[0] = static_cast<uint8_t>(iat & 1U);
    p1[1] = static_cast<uint8_t>(rat & 1U);
    btCopy(p1 + 2U, preqWire, 7U);
    btCopy(p1 + 9U, presWire, 7U);

    btCopy(p2 + 0U, raLe, 6U);
    btCopy(p2 + 6U, iaLe, 6U);
    p2[12] = 0U; p2[13] = 0U; p2[14] = 0U; p2[15] = 0U;

    for (unsigned i = 0U; i < 16U; ++i) t1[i] = static_cast<uint8_t>(rLe[i] ^ p1[i]);
    tb376fc_bt_eng_smp_e_le(kLe, t1, e1);
    for (unsigned i = 0U; i < 16U; ++i) t2[i] = static_cast<uint8_t>(e1[i] ^ p2[i]);
    tb376fc_bt_eng_smp_e_le(kLe, t2, outConfirmLe);
}

void tb376fc_bt_eng_smp_s1_le(
    const uint8_t kLe[16],
    const uint8_t r1SrandLe[16],
    const uint8_t r2MrandLe[16],
    uint8_t outStkLe[16]) {
    if (!kLe || !r1SrandLe || !r2MrandLe || !outStkLe) return;
    uint8_t rPrime[16];
    btCopy(rPrime + 0U, r2MrandLe, 8U);
    btCopy(rPrime + 8U, r1SrandLe, 8U);
    tb376fc_bt_eng_smp_e_le(kLe, rPrime, outStkLe);
}

// ===========================================================================
// H4 Framing & Stateful Stream Deframing + MAC String Helpers
// ===========================================================================
void tb376fc_bt_eng_h4_init(struct Tb376fcBtH4Stream *st) {
    if (!st) return;
    btZero(st, sizeof(*st));
}

int tb376fc_bt_eng_h4_feed_byte(struct Tb376fcBtH4Stream *st, uint8_t byte, struct Tb376fcBtEngH4Packet *outPkt) {
    if (!st || !outPkt) return TB376FC_BT_ENG_ERR_ARG;
    if (st->state == 0U) {
        if (byte == 0xFCU || byte == 0xFDU || byte == 0xFEU) {
            st->ibsBytes++;
            return 0;
        }
        uint8_t hdrLen = 0U;
        if (byte == kH4Evt) hdrLen = 2U;
        else if (byte == kH4Acl || byte == kH4Iso) hdrLen = 4U;
        else if (byte == kH4Cmd || byte == kH4Sco) hdrLen = 3U;
        else {
            st->syncDrops++;
            return TB376FC_BT_ENG_ERR_PROTO;
        }
        st->pktType   = byte;
        st->hdrTarget = static_cast<uint8_t>(1U + hdrLen);
        st->wireBuf[0] = byte;
        st->wirePos    = 1U;
        st->wireTarget = 0U;
        st->state      = 1U;
        return 0;
    }
    if (st->state == 1U) {
        st->wireBuf[st->wirePos++] = byte;
        if (st->wirePos < st->hdrTarget) return 0;
        uint16_t plen = 0U;
        if (st->pktType == kH4Evt) plen = st->wireBuf[2];
        else if (st->pktType == kH4Cmd || st->pktType == kH4Sco) plen = st->wireBuf[3];
        else if (st->pktType == kH4Acl) plen = rdLe16(st->wireBuf + 3U);
        else plen = static_cast<uint16_t>(rdLe16(st->wireBuf + 3U) & 0x3FFFU);

        const uint32_t total = static_cast<uint32_t>(st->hdrTarget) + static_cast<uint32_t>(plen);
        if (total > TB376FC_BT_ENG_H4_MAX_WIRE) {
            st->syncDrops++;
            st->state = 0U;
            return TB376FC_BT_ENG_ERR_OVERFLOW;
        }
        st->wireTarget = static_cast<uint16_t>(total);
        if (plen == 0U) {
            outPkt->type       = st->pktType;
            outPkt->hdrLen     = static_cast<uint8_t>(st->hdrTarget - 1U);
            outPkt->payloadLen = 0U;
            outPkt->wireLen    = st->wireTarget;
            btCopy(outPkt->wire, st->wireBuf, st->wireTarget);
            st->packetsOk++;
            st->state = 0U;
            return 1;
        }
        st->state = 2U;
        return 0;
    }

    st->wireBuf[st->wirePos++] = byte;
    if (st->wirePos < st->wireTarget) return 0;
    outPkt->type       = st->pktType;
    outPkt->hdrLen     = static_cast<uint8_t>(st->hdrTarget - 1U);
    outPkt->payloadLen = static_cast<uint16_t>(st->wireTarget - st->hdrTarget);
    outPkt->wireLen    = st->wireTarget;
    btCopy(outPkt->wire, st->wireBuf, st->wireTarget);
    st->packetsOk++;
    st->state = 0U;
    return 1;
}

int tb376fc_bt_eng_pack_cmd(uint16_t opcode, const uint8_t *params, uint8_t paramLen,
                           uint8_t *outWire, size_t cap, uint16_t *outLen) {
    if (!outWire || !outLen || (paramLen > 0U && !params)) return TB376FC_BT_ENG_ERR_ARG;
    const uint16_t total = static_cast<uint16_t>(4U + paramLen);
    if (cap < total) return TB376FC_BT_ENG_ERR_OVERFLOW;
    outWire[0] = kH4Cmd;
    wrLe16(outWire + 1U, opcode);
    outWire[3] = paramLen;
    if (paramLen > 0U) btCopy(outWire + 4U, params, paramLen);
    *outLen = total;
    return TB376FC_BT_ENG_OK;
}

int tb376fc_bt_eng_pack_acl(uint16_t handle, uint8_t pbFlag, uint16_t l2capCid,
                           const uint8_t *pdu, uint16_t pduLen,
                           uint8_t *outWire, size_t cap, uint16_t *outLen) {
    if (!outWire || !outLen || (pduLen > 0U && !pdu)) return TB376FC_BT_ENG_ERR_ARG;
    const uint32_t aclLen32 = 4U + static_cast<uint32_t>(pduLen);
    const uint32_t total32  = 5U + aclLen32;
    if (aclLen32 > 0xFFFFU || total32 > 0xFFFFU || cap < static_cast<size_t>(total32)) {
        return TB376FC_BT_ENG_ERR_OVERFLOW;
    }
    const uint16_t aclLen = static_cast<uint16_t>(aclLen32);
    const uint16_t total  = static_cast<uint16_t>(total32);
    outWire[0] = kH4Acl;
    const uint16_t hFlags = static_cast<uint16_t>((handle & 0x0FFFU) | (static_cast<uint16_t>(pbFlag & 0x03U) << 12U));
    wrLe16(outWire + 1U, hFlags);
    wrLe16(outWire + 3U, aclLen);
    wrLe16(outWire + 5U, pduLen);
    wrLe16(outWire + 7U, l2capCid);
    if (pduLen > 0U) btCopy(outWire + 9U, pdu, pduLen);
    *outLen = total;
    return TB376FC_BT_ENG_OK;
}

static int parseHexNib(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

bool tb376fc_bt_eng_parse_mac_str(const char *str, uint8_t outLsb[6]) {
    if (!str || !outLsb) return false;
    uint8_t msb[6];
    size_t pos = 0U;
    for (unsigned i = 0U; i < 6U; ++i) {
        const int hi = parseHexNib(str[pos]);
        const int lo = (hi >= 0) ? parseHexNib(str[pos + 1U]) : -1;
        if (hi < 0 || lo < 0) return false;
        msb[i] = static_cast<uint8_t>((hi << 4) | lo);
        pos += 2U;
        if (i < 5U) {
            if (str[pos] == ':' || str[pos] == '-') ++pos;
        }
    }
    if (str[pos] != '\0' && str[pos] != ' ' && str[pos] != '\n' && str[pos] != '\r') return false;
    for (unsigned i = 0U; i < 6U; ++i) {
        outLsb[i] = msb[5U - i];
    }
    return true;
}

void tb376fc_bt_eng_format_mac_msb(const uint8_t addrLsb[6], char outStr[18]) {
    if (!addrLsb || !outStr) return;
    StrBuilder sb{};
    sb.init(outStr, 18U);
    sb.putMacMsb(addrLsb, true);
}

} // extern "C"

namespace {

// ===========================================================================
// TX Ring Queue, HCI Command Flow Control & Fragmented L2CAP Enqueue
// ===========================================================================
bool pushRawTx(Tb376fcBtEngine *eng, const uint8_t *wire, uint16_t len) {
    if (!eng || !wire || len == 0U || len > TB376FC_BT_ENG_MAX_TX_WIRE) return false;
    if (eng->txCount >= TB376FC_BT_ENG_MAX_TX_QUEUE) return false;
    Tb376fcBtTxFrame &slot = eng->txQueue[eng->txTail];
    slot.len = len;
    btCopy(slot.wire, wire, len);
    eng->txTail = static_cast<uint8_t>((eng->txTail + 1U) % TB376FC_BT_ENG_MAX_TX_QUEUE);
    eng->txCount++;
    return true;
}

bool queueHciCmd(Tb376fcBtEngine *eng, uint16_t opcode, const uint8_t *params, uint8_t paramLen, uint64_t nowMs) {
    uint8_t wire[TB376FC_BT_ENG_MAX_TX_WIRE];
    uint16_t wlen = 0U;
    if (tb376fc_bt_eng_pack_cmd(opcode, params, paramLen, wire, sizeof(wire), &wlen) != TB376FC_BT_ENG_OK) {
        return false;
    }
    if (!pushRawTx(eng, wire, wlen)) return false;
    if (eng->pendingCmdSentMs == 0ULL) {
        eng->pendingCmdSentMs = (nowMs != 0ULL) ? nowMs : 1ULL;
    }
    return true;
}

bool queueL2capPdu(Tb376fcBtEngine *eng, uint16_t cid, const uint8_t *pdu, uint16_t pduLen) {
    if (!eng || eng->connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE || (pduLen > 0U && !pdu)) return false;
    uint16_t maxPayload = eng->connIsBle ? eng->leAclMaxLen : eng->classicAclMaxLen;
    if (maxPayload < 27U) maxPayload = 27U;
    if (maxPayload > (TB376FC_BT_ENG_MAX_TX_WIRE - 5U)) {
        maxPayload = static_cast<uint16_t>(TB376FC_BT_ENG_MAX_TX_WIRE - 5U);
    }

    uint8_t sdu[TB376FC_BT_ENG_L2CAP_MAX_SDU + 4U];
    const uint32_t totalL2 = 4U + static_cast<uint32_t>(pduLen);
    if (totalL2 > sizeof(sdu)) return false;
    if (!tb376fc_bt_eng_l2cap_tx_fits(eng->txCount, pduLen, maxPayload)) {
        return false;
    }
    wrLe16(sdu + 0U, pduLen);
    wrLe16(sdu + 2U, cid);
    if (pduLen > 0U) btCopy(sdu + 4U, pdu, pduLen);

    uint32_t off = 0U;
    bool first = true;
    while (off < totalL2) {
        uint16_t chunk = static_cast<uint16_t>((totalL2 - off > maxPayload) ? maxPayload : (totalL2 - off));
        uint8_t wire[TB376FC_BT_ENG_MAX_TX_WIRE];
        wire[0] = kH4Acl;
        const uint8_t pb = first ? (eng->connIsBle ? 0x00U : 0x02U) : 0x01U;
        const uint16_t hf = static_cast<uint16_t>((eng->connHandle & 0x0FFFU) | (static_cast<uint16_t>(pb) << 12U));
        wrLe16(wire + 1U, hf);
        wrLe16(wire + 3U, chunk);
        btCopy(wire + 5U, sdu + off, chunk);
        if (!pushRawTx(eng, wire, static_cast<uint16_t>(5U + chunk))) return false;
        if (eng->aclInFlight < 0xFFU) eng->aclInFlight++;
        off += chunk;
        first = false;
    }
    return true;
}

// ===========================================================================
// Bond Cache Helpers (BLE LTK / Classic Link Key)
// ===========================================================================
Tb376fcBtBondEntry *findBond(Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t isBle) {
    for (unsigned i = 0U; i < TB376FC_BT_ENG_MAX_BONDS; ++i) {
        if (eng->bonds[i].valid && eng->bonds[i].isBle == isBle && btEq(eng->bonds[i].bdAddr, addrLsb, 6U)) {
            return &eng->bonds[i];
        }
    }
    return nullptr;
}

Tb376fcBtBondEntry *allocBond(Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t isBle, uint8_t addrType) {
    Tb376fcBtBondEntry *existing = findBond(eng, addrLsb, isBle);
    if (existing) return existing;
    for (unsigned i = 0U; i < TB376FC_BT_ENG_MAX_BONDS; ++i) {
        if (!eng->bonds[i].valid) {
            btZero(&eng->bonds[i], sizeof(eng->bonds[i]));
            eng->bonds[i].valid    = 1U;
            eng->bonds[i].isBle    = isBle;
            eng->bonds[i].addrType = addrType;
            btCopy(eng->bonds[i].bdAddr, addrLsb, 6U);
            return &eng->bonds[i];
        }
    }
    btZero(&eng->bonds[0], sizeof(eng->bonds[0]));
    eng->bonds[0].valid    = 1U;
    eng->bonds[0].isBle    = isBle;
    eng->bonds[0].addrType = addrType;
    btCopy(eng->bonds[0].bdAddr, addrLsb, 6U);
    return &eng->bonds[0];
}

// ===========================================================================
// AD / EIR Parsing, Device Deduplication & Clean [tb376fc-bt-scan] Logging
// ===========================================================================
bool isZeroMac(const uint8_t a[6]) {
    for (unsigned i = 0U; i < 6U; ++i) {
        if (a[i] != 0U) return false;
    }
    return true;
}

void addDevUuid16(Tb376fcBtDiscoveredDev *dev, uint16_t uuid16) {
    if (uuid16 == 0U) return;
    if (uuid16 == kUuidHogpService) {
        dev->hasHogp1812 = 1U;
        dev->isHid = 1U;
    } else if (uuid16 == kUuidClassicHidSvc) {
        dev->hasClassic1124 = 1U;
        dev->isHid = 1U;
    }
    for (uint8_t i = 0U; i < dev->uuid16Count; ++i) {
        if (dev->uuid16List[i] == uuid16) return;
    }
    if (dev->uuid16Count < TB376FC_BT_ENG_MAX_UUID16) {
        dev->uuid16List[dev->uuid16Count++] = uuid16;
    }
}

bool extractBtSigUuid16(const uint8_t *u128, uint16_t *outUuid16) {
    static const uint8_t kBtBaseTail[12] = {
        0xFBU, 0x34U, 0x9BU, 0x5FU, 0x80U, 0x00U,
        0x00U, 0x80U, 0x00U, 0x10U, 0x00U, 0x00U
    };
    if (!btEq(u128, kBtBaseTail, 12U)) return false;
    if (u128[14] != 0x00U || u128[15] != 0x00U) return false;
    *outUuid16 = rdLe16(u128 + 12U);
    return true;
}

void updateDevName(Tb376fcBtDiscoveredDev *dev, const uint8_t *raw, size_t rawLen, bool isComplete) {
    if (!dev || !raw || rawLen == 0U) return;
    if (dev->nameIsComplete && !isComplete && dev->name[0] != '\0') return;
    char clean[TB376FC_BT_ENG_MAX_NAME_LEN];
    size_t outPos = 0U;
    for (size_t i = 0U; i < rawLen && outPos + 1U < sizeof(clean); ++i) {
        const uint8_t c = raw[i];
        if (c == 0x00U) break;
        if (c < 0x20U || c == 0x7FU) {
            clean[outPos++] = ' ';
        } else {
            clean[outPos++] = static_cast<char>(c);
        }
    }
    while (outPos > 0U && clean[outPos - 1U] == ' ') --outPos;
    clean[outPos] = '\0';
    if (outPos == 0U) return;

    if (isComplete || dev->name[0] == '\0' || outPos > btStrLen(dev->name)) {
        btCopy(dev->name, clean, outPos + 1U);
        if (isComplete) dev->nameIsComplete = 1U;
    }
}

void parseAdOrEirBytes(Tb376fcBtDiscoveredDev *dev, const uint8_t *data, size_t len) {
    if (!dev || !data || len == 0U) return;
    size_t pos = 0U;
    while (pos < len) {
        const uint8_t flen = data[pos];
        if (flen == 0U) break;
        if (pos + 1U + flen > len) break;
        const uint8_t adType  = data[pos + 1U];
        const uint8_t *field  = data + pos + 2U;
        const size_t  payLen  = static_cast<size_t>(flen - 1U);

        if (adType == 0x02U || adType == 0x03U) {
            for (size_t k = 0U; k + 2U <= payLen; k += 2U) {
                addDevUuid16(dev, rdLe16(field + k));
            }
        } else if (adType == 0x06U || adType == 0x07U) {
            for (size_t k = 0U; k + 16U <= payLen; k += 16U) {
                uint16_t u16 = 0U;
                if (extractBtSigUuid16(field + k, &u16)) addDevUuid16(dev, u16);
            }
        } else if (adType == 0x16U && payLen >= 2U) {
            addDevUuid16(dev, rdLe16(field));
        } else if (adType == 0x08U) {
            updateDevName(dev, field, payLen, false);
        } else if (adType == 0x09U) {
            updateDevName(dev, field, payLen, true);
        } else if (adType == 0x19U && payLen >= 2U) {
            dev->appearance = rdLe16(field);
            if ((dev->appearance & 0xFFC0U) == 0x03C0U) {
                dev->isHid = 1U;
            }
        } else if (adType == 0x0AU && payLen >= 1U) {
            dev->txPowerDbm = static_cast<int8_t>(field[0]);
        }
        pos += 1U + static_cast<size_t>(flen);
    }
}

Tb376fcBtDiscoveredDev *upsertDevice(Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t addrType, uint8_t transportBit, uint64_t nowMs) {
    if (!eng || !addrLsb || isZeroMac(addrLsb)) return nullptr;
    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        Tb376fcBtDiscoveredDev &d = eng->devs[i];
        if (d.valid && btEq(d.bdAddr, addrLsb, 6U)) {
            d.transportMask = static_cast<uint8_t>(d.transportMask | transportBit);
            if (transportBit == TB376FC_BT_ENG_DEV_TYPE_BLE) d.addrType = addrType;
            d.seenCount++;
            d.lastSeenMs = nowMs;
            return &d;
        }
    }
    if (eng->devCount >= TB376FC_BT_ENG_MAX_DEVICES) return nullptr;
    Tb376fcBtDiscoveredDev &nd = eng->devs[eng->devCount];
    btZero(&nd, sizeof(nd));
    nd.valid         = 1U;
    nd.devIndex      = static_cast<uint8_t>(eng->devCount + 1U);
    btCopy(nd.bdAddr, addrLsb, 6U);
    nd.addrType      = addrType;
    nd.transportMask = transportBit;
    nd.rssiDbm       = -127;
    nd.txPowerDbm    = 127;
    nd.seenCount     = 1U;
    nd.lastSeenMs    = nowMs;
    eng->devCount++;
    return &nd;
}

const char *transportLabel(uint8_t mask) {
    if (mask == TB376FC_BT_ENG_DEV_TYPE_DUAL) return "DUAL";
    if ((mask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) != 0U) return "CLASSIC";
    return "BLE";
}

void maybeLogDevice(Tb376fcBtEngine *eng, Tb376fcBtDiscoveredDev *dev) {
    if (!eng || !dev) return;
    const bool hasName = (dev->name[0] != '\0');
    if (dev->loggedOnce && (!hasName || dev->loggedWithName)) return;

    char line[240];
    StrBuilder sb{};
    sb.init(line, sizeof(line));
    sb.puts("[tb376fc-bt-scan] dev#");
    sb.putU64(dev->devIndex);
    sb.puts(" addr=");
    sb.putMacMsb(dev->bdAddr, true);
    sb.puts(" rssi=");
    sb.putI32(dev->rssiDbm);
    sb.puts("dBm type=");
    sb.puts(transportLabel(dev->transportMask));
    sb.puts(" hid=");
    sb.putU64(dev->isHid ? 1ULL : 0ULL);
    if (dev->hasHogp1812) sb.puts(" uuid=0x1812");
    else if (dev->hasClassic1124) sb.puts(" uuid=0x1124");
    if (dev->appearance != 0U) {
        sb.puts(" app=");
        sb.putHex16(dev->appearance);
    }
    if (dev->classOfDevice != 0U) {
        sb.puts(" cod=0x");
        sb.putHexByte(static_cast<uint8_t>((dev->classOfDevice >> 16U) & 0xFFU), false);
        sb.putHexByte(static_cast<uint8_t>((dev->classOfDevice >> 8U) & 0xFFU), false);
        sb.putHexByte(static_cast<uint8_t>(dev->classOfDevice & 0xFFU), false);
    }
    sb.puts(" name=\"");
    sb.putJsonEscaped(dev->name);
    sb.putc('"');
    emitLog(eng, line);

    dev->loggedOnce = 1U;
    if (hasName) dev->loggedWithName = 1U;
}

void logScanSummary(Tb376fcBtEngine *eng) {
    uint32_t bleCnt = 0U, classicCnt = 0U, hidCnt = 0U;
    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        if ((eng->devs[i].transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) != 0U) ++bleCnt;
        if ((eng->devs[i].transportMask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) != 0U) ++classicCnt;
        if (eng->devs[i].isHid) ++hidCnt;
    }
    char line[200];
    StrBuilder sb{};
    sb.init(line, sizeof(line));
    sb.puts("[tb376fc-bt-scan] summary cycle=");
    sb.putU64(eng->scanCyclesCompleted);
    sb.puts(" unique_devs=");
    sb.putU64(eng->devCount);
    sb.puts(" ble=");
    sb.putU64(bleCnt);
    sb.puts(" classic=");
    sb.putU64(classicCnt);
    sb.puts(" hid=");
    sb.putU64(hidCnt);
    sb.puts(" adv_pkts=");
    sb.putU64(eng->advReportsParsed);
    sb.puts(" inq_pkts=");
    sb.putU64(eng->inqReportsParsed);
    emitLog(eng, line);
}

} // namespace

namespace {

// ===========================================================================
// Forward Declarations for Scanner + Connection + GATT/SMP/L2CAP State Machine
// ===========================================================================
void issueActiveConnectCmd(Tb376fcBtEngine *eng, uint64_t nowMs);
void maybeAutoConnectDev(Tb376fcBtEngine *eng, Tb376fcBtDiscoveredDev *dev, uint64_t nowMs);
void startBleGattDiscovery(Tb376fcBtEngine *eng, uint64_t nowMs);
void advanceGattStep(Tb376fcBtEngine *eng, uint64_t nowMs);
void sendL2capConnReq(Tb376fcBtEngine *eng, uint16_t psm, uint16_t scid);
void sendL2capCfgReq(Tb376fcBtEngine *eng, uint16_t dcid);

// ===========================================================================
// Post-FW Init & BLE/Classic Scanner Commands
// ===========================================================================
void sendBleScanParamCmd(Tb376fcBtEngine *eng, uint64_t nowMs) {
    const uint8_t ownAddrType = eng->randAddrSet ? 0x01U : 0x00U;
    if (eng->useExtScan) {
        // HCI_LE_Set_Extended_Scan_Parameters (0x2041):
        // Own_Address_Type, Filter_Policy=0x00, Scanning_PHYs=0x01 (LE 1M),
        // Scan_Type=0x01 (Active), Interval=0x0060 (60ms), Window=0x0030 (30ms)
        const uint8_t p[8] = { ownAddrType, 0x00U, 0x01U, 0x01U, 0x60U, 0x00U, 0x30U, 0x00U };
        queueHciCmd(eng, kHciOpLeSetExtScanParams, p, sizeof(p), nowMs);
    } else {
        // HCI_LE_Set_Scan_Parameters (0x200B):
        // Scan_Type=0x01 (Active), Interval=0x0060, Window=0x0030, Own_Addr_Type, Filter=0x00
        const uint8_t p[7] = { 0x01U, 0x60U, 0x00U, 0x30U, 0x00U, ownAddrType, 0x00U };
        queueHciCmd(eng, kHciOpLeSetScanParams, p, sizeof(p), nowMs);
    }
    eng->scanState      = TB376FC_BT_ENG_SCAN_BLE_SET_PARAM;
    eng->stateEnteredMs = nowMs;
}

void sendBleScanEnableCmd(Tb376fcBtEngine *eng, bool enable, uint64_t nowMs) {
    if (eng->useExtScan) {
        // HCI_LE_Set_Extended_Scan_Enable (0x2042):
        // Enable, Filter_Duplicates=0x00 (so SCAN_RSP names arrive after ADV_IND!), Duration=0, Period=0
        const uint8_t p[6] = { static_cast<uint8_t>(enable ? 1U : 0U), 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        queueHciCmd(eng, kHciOpLeSetExtScanEnable, p, sizeof(p), nowMs);
    } else {
        // HCI_LE_Set_Scan_Enable (0x200C): Enable, Filter_Duplicates=0x00
        const uint8_t p[2] = { static_cast<uint8_t>(enable ? 1U : 0U), 0x00U };
        queueHciCmd(eng, kHciOpLeSetScanEnable, p, sizeof(p), nowMs);
    }
    eng->stateEnteredMs = nowMs;
}

void sendClassicInquiryCmd(Tb376fcBtEngine *eng, uint64_t nowMs) {
    // HCI_Inquiry (0x0401): GIAC 0x9E8B33 -> LSB wire [0x33, 0x8B, 0x9E], Length=N*1.28s, Num_Responses=0
    uint8_t inqLen = eng->classicInquiryLen128;
    if (inqLen == 0U) inqLen = 3U; // 3 * 1.28s = 3.84s
    if (inqLen > 8U)  inqLen = 8U;
    const uint8_t p[5] = { 0x33U, 0x8BU, 0x9EU, inqLen, 0x00U };
    queueHciCmd(eng, kHciOpInquiry, p, sizeof(p), nowMs);
    eng->scanState      = TB376FC_BT_ENG_SCAN_CLASSIC_INQUIRY;
    eng->stateEnteredMs = nowMs;
}

bool maybeRequestNextClassicRnr(Tb376fcBtEngine *eng, uint64_t nowMs) {
    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        Tb376fcBtDiscoveredDev &d = eng->devs[i];
        if (!d.valid || d.rnrRequested || d.name[0] != '\0') continue;
        if ((d.transportMask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) == 0U) continue;
        if (!d.isHid && eng->devCount > 4U) continue; // prioritize unnamed Classic HID or top nearby
        d.rnrRequested = 1U;
        uint8_t p[10];
        btCopy(p, d.bdAddr, 6U);
        p[6] = 0x01U; // Page_Scan_Repetition_Mode R1
        p[7] = 0x00U; // Reserved
        p[8] = 0x00U; // Clock_Offset lo
        p[9] = 0x00U; // Clock_Offset hi
        queueHciCmd(eng, kHciOpRemoteNameReq, p, sizeof(p), nowMs);
        eng->scanState      = TB376FC_BT_ENG_SCAN_CLASSIC_RNR;
        eng->stateEnteredMs = nowMs;
        return true;
    }
    return false;
}

void finishScanCycle(Tb376fcBtEngine *eng, uint64_t nowMs) {
    eng->bleScanActiveOnCtrl  = 0U;
    eng->inquiryActiveOnCtrl  = 0U;
    eng->initialScanCompleted = 1U;
    eng->scanCyclesCompleted++;
    eng->scanState            = TB376FC_BT_ENG_SCAN_IDLE;
    eng->stateEnteredMs       = nowMs;
    logScanSummary(eng);
}

void advanceInitSequence(Tb376fcBtEngine *eng, uint64_t nowMs) {
    switch (eng->scanState) {
    case TB376FC_BT_ENG_SCAN_INIT_EVT_MASK: {
        // Enable Inquiry/Conn/Auth/Enc/RNR/RSSI/EIR/SSP/LE-Meta events
        const uint8_t mask[8] = { 0xFFU, 0xFFU, 0xFBU, 0xFFU, 0x07U, 0xF8U, 0xBFU, 0x3DU };
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_LE_MASK;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpSetEventMask, mask, sizeof(mask), nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_LE_MASK: {
        // Enable LE Conn Complete (bit0), Adv Report (bit1), Conn Param Req (bit5),
        // Enhanced Conn Complete (bit9), Extended Adv Report (bit12) -> 0x000000000000123F
        const uint8_t leMask[8] = { 0x3FU, 0x12U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_SSP_MODE;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpLeSetEventMask, leMask, sizeof(leMask), nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_SSP_MODE: {
        const uint8_t ssp = 0x01U;
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_INQ_MODE;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpWriteSimplePairingMode, &ssp, 1U, nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_INQ_MODE: {
        const uint8_t inqMode = 0x02U; // Inquiry Result with RSSI or Extended Inquiry Result
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_LE_HOST;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpWriteInquiryMode, &inqMode, 1U, nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_LE_HOST: {
        const uint8_t leHost[2] = { 0x01U, 0x00U }; // LE_Supported_Host=1, Simultaneous=0
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_LE_BUF;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpWriteLeHostSupport, leHost, sizeof(leHost), nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_LE_BUF: {
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_ACL_BUF;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpLeReadBufferSize, nullptr, 0U, nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_ACL_BUF: {
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_LE_FEAT;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpReadBufferSize, nullptr, 0U, nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_LE_FEAT: {
        eng->scanState      = TB376FC_BT_ENG_SCAN_INIT_RAND_ADDR;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpLeReadLocalFeatures, nullptr, 0U, nowMs);
        break;
    }
    case TB376FC_BT_ENG_SCAN_INIT_RAND_ADDR: {
        eng->scanState      = TB376FC_BT_ENG_SCAN_IDLE;
        eng->stateEnteredMs = nowMs;
        queueHciCmd(eng, kHciOpLeSetRandomAddr, eng->localRandAddr, 6U, nowMs);
        break;
    }
    default:
        break;
    }
}

// ===========================================================================
// BLE & Classic Connection + SMP + ATT/GATT + L2CAP HIDP Engine
// ===========================================================================
void issueActiveConnectCmd(Tb376fcBtEngine *eng, uint64_t nowMs) {
    if (!eng) return;
    eng->aclReasmLen  = 0U;
    eng->aclReasmHave = 0U;
    eng->connEncrypted = 0U;

    char line[160];
    StrBuilder sb{};
    sb.init(line, sizeof(line));
    sb.puts("[tb376fc-bt-hid] connecting ");
    sb.puts(eng->connIsBle ? "BLE" : "CLASSIC");
    sb.puts(" peer=");
    sb.putMacMsb(eng->connPeerAddr, true);
    if (eng->connPeerName[0] != '\0') {
        sb.puts(" name=\"");
        sb.putJsonEscaped(eng->connPeerName);
        sb.putc('"');
    }
    emitLog(eng, line);

    if (eng->connIsBle) {
        const uint8_t ownType  = eng->randAddrSet ? 0x01U : 0x00U;
        const uint8_t peerType = static_cast<uint8_t>(eng->connPeerAddrType & 0x01U);
        if (eng->useExtScan) {
            // Must use LE_Extended_Create_Connection (0x2043) once Extended LE scan was used!
            uint8_t p[26];
            p[0] = 0x00U; // Initiator_Filter_Policy
            p[1] = ownType;
            p[2] = peerType;
            btCopy(p + 3U, eng->connPeerAddr, 6U);
            p[9] = 0x01U; // LE 1M PHY
            wrLe16(p + 10U, 0x0060U); // Scan_Interval 60ms
            wrLe16(p + 12U, 0x0030U); // Scan_Window 30ms
            wrLe16(p + 14U, 0x000CU); // Conn_Interval_Min 15ms
            wrLe16(p + 16U, 0x0018U); // Conn_Interval_Max 30ms
            wrLe16(p + 18U, 0x0000U); // Max_Latency 0
            wrLe16(p + 20U, 0x0190U); // Supervision_Timeout 4.0s
            wrLe16(p + 22U, 0x0000U);
            wrLe16(p + 24U, 0x0000U);
            queueHciCmd(eng, kHciOpLeExtCreateConn, p, sizeof(p), nowMs);
        } else {
            uint8_t p[25];
            wrLe16(p + 0U, 0x0060U);
            wrLe16(p + 2U, 0x0030U);
            p[4] = 0x00U;
            p[5] = peerType;
            btCopy(p + 6U, eng->connPeerAddr, 6U);
            p[12] = ownType;
            wrLe16(p + 13U, 0x000CU);
            wrLe16(p + 15U, 0x0018U);
            wrLe16(p + 17U, 0x0000U);
            wrLe16(p + 19U, 0x0190U);
            wrLe16(p + 21U, 0x0000U);
            wrLe16(p + 23U, 0x0000U);
            queueHciCmd(eng, kHciOpLeCreateConn, p, sizeof(p), nowMs);
        }
        eng->connState   = TB376FC_BT_ENG_CONN_WAIT_LE_COMPLETE;
        eng->connStateMs = nowMs;
    } else {
        // Classic HCI_Create_Connection (0x0405)
        uint8_t p[13];
        btCopy(p + 0U, eng->connPeerAddr, 6U);
        wrLe16(p + 6U, 0xCC18U); // Packet_Type DM1|DH1|DM3|DH3|DM5|DH5
        p[8]  = 0x01U;           // Page_Scan_Repetition_Mode R1
        p[9]  = 0x00U;           // Reserved
        wrLe16(p + 10U, 0x0000U);// Clock_Offset
        p[12] = 0x01U;           // Allow_Role_Switch
        queueHciCmd(eng, kHciOpCreateConnection, p, sizeof(p), nowMs);
        eng->connState   = TB376FC_BT_ENG_CONN_WAIT_CLASSIC;
        eng->connStateMs = nowMs;
    }
}

void beginConnectTarget(Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t isBle, uint8_t addrType, const char *name, uint64_t nowMs) {
    eng->connIsBle        = isBle ? 1U : 0U;
    eng->connPeerAddrType = addrType;
    btCopy(eng->connPeerAddr, addrLsb, 6U);
    btZero(eng->connPeerName, sizeof(eng->connPeerName));
    if (name && name[0] != '\0') {
        const size_t n = btStrLen(name);
        btCopy(eng->connPeerName, name, (n < sizeof(eng->connPeerName) - 1U) ? n : (sizeof(eng->connPeerName) - 1U));
    }

    // Stop active BLE scan or Classic Inquiry cleanly before creating connection
    if (eng->bleScanActiveOnCtrl) {
        sendBleScanEnableCmd(eng, false, nowMs);
        eng->bleScanActiveOnCtrl = 0U;
        eng->scanState           = TB376FC_BT_ENG_SCAN_IDLE;
        eng->connState           = TB376FC_BT_ENG_CONN_STOPPING_SCAN;
        eng->connStateMs         = nowMs;
        return;
    }
    if (eng->inquiryActiveOnCtrl) {
        queueHciCmd(eng, kHciOpInquiryCancel, nullptr, 0U, nowMs);
        eng->inquiryActiveOnCtrl = 0U;
        eng->scanState           = TB376FC_BT_ENG_SCAN_IDLE;
        eng->connState           = TB376FC_BT_ENG_CONN_STOPPING_SCAN;
        eng->connStateMs         = nowMs;
        return;
    }
    issueActiveConnectCmd(eng, nowMs);
}

void maybeAutoConnectDev(Tb376fcBtEngine *eng, Tb376fcBtDiscoveredDev *dev, uint64_t nowMs) {
    if (!eng || !dev || eng->connState != TB376FC_BT_ENG_CONN_IDLE) return;
    bool match = false;
    if (eng->hasTargetMac && btEq(dev->bdAddr, eng->targetMac, 6U)) {
        match = true;
    } else if (eng->targetNamePrefix[0] != '\0' && dev->name[0] != '\0' &&
               btStartsWithCaseInsensitive(dev->name, eng->targetNamePrefix)) {
        match = true;
    } else if (eng->autoConnectHid && dev->isHid) {
        if ((dev->transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) != 0U && dev->connectable) match = true;
        else if ((dev->transportMask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) != 0U) match = true;
    }
    if (!match) return;

    const uint8_t useBle = ((dev->transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) != 0U &&
                            (dev->connectable || (dev->transportMask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) == 0U))
                           ? 1U : 0U;
    beginConnectTarget(eng, dev->bdAddr, useBle, dev->addrType, dev->name, nowMs);
}

void sendSmpPairingReq(Tb376fcBtEngine *eng, uint64_t nowMs) {
    eng->smpInitiated    = 1U;
    eng->smpHaveSconfirm = 0U;
    eng->smpHavePeerLtk  = 0U;
    // Pairing_Request: NoInputNoOutput (0x03), OOB=0, AuthReq=0x01 (Bonding, Just-Works Legacy),
    // MaxKeySize=16, InitKeyDist=0x01 (EncKey), RespKeyDist=0x03 (EncKey|IdKey)
    eng->smpPreq[0] = kSmpPairingReq;
    eng->smpPreq[1] = 0x03U;
    eng->smpPreq[2] = 0x00U;
    eng->smpPreq[3] = 0x01U;
    eng->smpPreq[4] = 0x10U;
    eng->smpPreq[5] = 0x01U;
    eng->smpPreq[6] = 0x03U;
    eng->connState   = TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING;
    eng->connStateMs = nowMs;
    queueL2capPdu(eng, kL2capCidSmp, eng->smpPreq, 7U);
}

void startBleGattDiscovery(Tb376fcBtEngine *eng, uint64_t nowMs) {
    eng->attMtu              = 23U;
    eng->hogpSvcCount        = 0U;
    eng->hogpCurSvcIdx       = 0U;
    eng->gattCursorHandle    = 0x0001U;
    eng->protoModeValHandle  = 0U;
    eng->reportMapValHandle  = 0U;
    eng->reportMapLen        = 0U;
    eng->inputCharCount      = 0U;
    eng->curCharIdx          = 0U;
    btZero(eng->inputChars, sizeof(eng->inputChars));
    btZero(&eng->hidLayout, sizeof(eng->hidLayout));

    const uint8_t mtuReq[3] = { kAttExchangeMtuReq, 0xF7U, 0x00U }; // Client Rx MTU = 247
    eng->connState   = TB376FC_BT_ENG_CONN_GATT_MTU;
    eng->connStateMs = nowMs;
    queueL2capPdu(eng, kL2capCidAtt, mtuReq, sizeof(mtuReq));
}

void advanceGattStep(Tb376fcBtEngine *eng, uint64_t nowMs) {
    eng->connStateMs = nowMs;
    if (eng->connState == TB376FC_BT_ENG_CONN_GATT_PRIM_SVC) {
        uint8_t req[7];
        req[0] = kAttReadByGroupTypeReq;
        wrLe16(req + 1U, eng->gattCursorHandle);
        wrLe16(req + 3U, 0xFFFFU);
        wrLe16(req + 5U, kUuidPrimaryService);
        queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
        return;
    }
    if (eng->connState == TB376FC_BT_ENG_CONN_GATT_CHARS) {
        if (eng->hogpSvcCount == 0U) {
            eng->hogpStartHandles[0] = 0x0001U;
            eng->hogpEndHandles[0]   = 0xFFFFU;
            eng->hogpSvcCount        = 1U;
            eng->gattCursorHandle    = 0x0001U;
        }
        while (eng->hogpCurSvcIdx < eng->hogpSvcCount) {
            const uint16_t endH = eng->hogpEndHandles[eng->hogpCurSvcIdx];
            if (eng->gattCursorHandle != 0U && eng->gattCursorHandle <= endH) {
                uint8_t req[7];
                req[0] = kAttReadByTypeReq;
                wrLe16(req + 1U, eng->gattCursorHandle);
                wrLe16(req + 3U, endH);
                wrLe16(req + 5U, kUuidCharacteristic);
                queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
                return;
            }
            eng->hogpCurSvcIdx++;
            if (eng->hogpCurSvcIdx < eng->hogpSvcCount) {
                eng->gattCursorHandle = eng->hogpStartHandles[eng->hogpCurSvcIdx];
            }
        }
        if (eng->reportMapValHandle != 0U) {
            eng->connState = TB376FC_BT_ENG_CONN_GATT_REPORT_MAP;
            uint8_t req[3];
            req[0] = kAttReadReq;
            wrLe16(req + 1U, eng->reportMapValHandle);
            queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
            return;
        }
        eng->connState  = TB376FC_BT_ENG_CONN_GATT_FIND_DESC;
        eng->curCharIdx = 0U;
        if (eng->inputCharCount > 0U) {
            eng->gattCursorHandle = static_cast<uint16_t>(eng->inputChars[0].valueHandle + 1U);
        }
    }
    if (eng->connState == TB376FC_BT_ENG_CONN_GATT_FIND_DESC) {
        while (eng->curCharIdx < eng->inputCharCount) {
            Tb376fcBtGattInputChar &ch = eng->inputChars[eng->curCharIdx];
            if (eng->gattCursorHandle != 0U && eng->gattCursorHandle <= ch.endScanHandle) {
                uint8_t req[5];
                req[0] = kAttFindInfoReq;
                wrLe16(req + 1U, eng->gattCursorHandle);
                wrLe16(req + 3U, ch.endScanHandle);
                queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
                return;
            }
            eng->curCharIdx++;
            if (eng->curCharIdx < eng->inputCharCount) {
                eng->gattCursorHandle = static_cast<uint16_t>(eng->inputChars[eng->curCharIdx].valueHandle + 1U);
            }
        }
        eng->connState  = TB376FC_BT_ENG_CONN_GATT_READ_RPT_REF;
        eng->curCharIdx = 0U;
    }
    if (eng->connState == TB376FC_BT_ENG_CONN_GATT_READ_RPT_REF) {
        while (eng->curCharIdx < eng->inputCharCount) {
            Tb376fcBtGattInputChar &ch = eng->inputChars[eng->curCharIdx];
            if (ch.reportRefHandle != 0U && ch.reportType == 0U) {
                uint8_t req[3];
                req[0] = kAttReadReq;
                wrLe16(req + 1U, ch.reportRefHandle);
                queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
                return;
            }
            eng->curCharIdx++;
        }
        eng->connState  = TB376FC_BT_ENG_CONN_GATT_SUB_CCCD;
        eng->curCharIdx = 0U;
    }
    if (eng->connState == TB376FC_BT_ENG_CONN_GATT_SUB_CCCD) {
        while (eng->curCharIdx < eng->inputCharCount) {
            Tb376fcBtGattInputChar &ch = eng->inputChars[eng->curCharIdx];
            const bool isInput = (ch.reportType == 0U || ch.reportType == 1U);
            if (!ch.subscribed && isInput && ch.cccdHandle != 0U) {
                const uint16_t cccdVal = ((ch.properties & 0x10U) != 0U) ? 0x0001U : 0x0002U;
                uint8_t req[5];
                req[0] = kAttWriteReq;
                wrLe16(req + 1U, ch.cccdHandle);
                wrLe16(req + 3U, cccdVal);
                queueL2capPdu(eng, kL2capCidAtt, req, sizeof(req));
                return;
            }
            eng->curCharIdx++;
        }
        eng->connState = TB376FC_BT_ENG_CONN_BLE_READY;
        char line[180];
        StrBuilder sb{};
        sb.init(line, sizeof(line));
        sb.puts("[tb376fc-bt-hid] BLE HOGP ready handle=");
        sb.putHex16(eng->connHandle);
        sb.puts(" peer=");
        sb.putMacMsb(eng->connPeerAddr, true);
        sb.puts(" subscribed_chars=");
        sb.putU64(eng->inputCharCount);
        sb.puts(" report_map_bytes=");
        sb.putU64(eng->reportMapLen);
        emitLog(eng, line);
    }
}

void handleSmpPdu(Tb376fcBtEngine *eng, const uint8_t *pdu, uint16_t len, uint64_t nowMs) {
    if (!pdu || len < 1U) return;
    const uint8_t code = pdu[0];
    static const uint8_t kZeroTk[16] = {0};
    const uint8_t iat = eng->randAddrSet ? 0x01U : 0x00U;
    const uint8_t *ia = eng->randAddrSet ? eng->localRandAddr : eng->localBdAddr;
    const uint8_t rat = static_cast<uint8_t>(eng->connPeerAddrType & 0x01U);
    const uint8_t *ra = eng->connPeerAddr;

    if (code == kSmpSecurityReq && len >= 2U) {
        if (!eng->connEncrypted && eng->connState != TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING) {
            sendSmpPairingReq(eng, nowMs);
        }
        return;
    }
    if (code == kSmpPairingRsp && len >= 7U) {
        btCopy(eng->smpPres, pdu, 7U);
        fillRandBytes(eng, eng->smpMrand, 16U);
        uint8_t mConfirm[16];
        tb376fc_bt_eng_smp_c1_le(kZeroTk, eng->smpMrand, eng->smpPreq, eng->smpPres, iat, ia, rat, ra, mConfirm);
        uint8_t out[17];
        out[0] = kSmpPairingConfirm;
        btCopy(out + 1U, mConfirm, 16U);
        queueL2capPdu(eng, kL2capCidSmp, out, sizeof(out));
        return;
    }
    if (code == kSmpPairingConfirm && len >= 17U) {
        btCopy(eng->smpSconfirm, pdu + 1U, 16U);
        eng->smpHaveSconfirm = 1U;
        uint8_t out[17];
        out[0] = kSmpPairingRandom;
        btCopy(out + 1U, eng->smpMrand, 16U);
        queueL2capPdu(eng, kL2capCidSmp, out, sizeof(out));
        return;
    }
    if (code == kSmpPairingRandom && len >= 17U && eng->smpHaveSconfirm) {
        btCopy(eng->smpSrand, pdu + 1U, 16U);
        uint8_t expectedConfirm[16];
        tb376fc_bt_eng_smp_c1_le(kZeroTk, eng->smpSrand, eng->smpPreq, eng->smpPres, iat, ia, rat, ra, expectedConfirm);
        if (!btEq(expectedConfirm, eng->smpSconfirm, 16U)) {
            const uint8_t fail[2] = { kSmpPairingFailed, 0x04U }; // Confirm Value Failed
            queueL2capPdu(eng, kL2capCidSmp, fail, sizeof(fail));
            emitLog(eng, "[tb376fc-bt-hid] SMP confirm mismatch -> aborting");
            return;
        }
        tb376fc_bt_eng_smp_s1_le(kZeroTk, eng->smpSrand, eng->smpMrand, eng->smpStk);
        uint8_t keySize = (eng->smpPreq[4] < eng->smpPres[4]) ? eng->smpPreq[4] : eng->smpPres[4];
        if (keySize >= 7U && keySize < 16U) {
            for (uint8_t k = keySize; k < 16U; ++k) eng->smpStk[k] = 0U;
        }
        uint8_t encCmd[28];
        wrLe16(encCmd + 0U, eng->connHandle);
        btZero(encCmd + 2U, 10U); // Rand[8]=0, EDIV[2]=0 for STK
        btCopy(encCmd + 12U, eng->smpStk, 16U);
        eng->connState   = TB376FC_BT_ENG_CONN_BLE_WAIT_ENCRYPT;
        eng->connStateMs = nowMs;
        queueHciCmd(eng, kHciOpLeEnableEncryption, encCmd, sizeof(encCmd), nowMs);
        return;
    }
    if (code == kSmpPairingFailed) {
        // Proceed to GATT discovery if peripheral operates without SMP bonding
        if (eng->connState == TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING) {
            startBleGattDiscovery(eng, nowMs);
        }
        return;
    }
    if (code == kSmpEncryptInfo && len >= 17U) {
        btCopy(eng->smpPeerLtk, pdu + 1U, 16U);
        eng->smpHavePeerLtk = 1U;
        Tb376fcBtBondEntry *b = allocBond(eng, eng->connPeerAddr, 1U, eng->connPeerAddrType);
        btCopy(b->key, eng->smpPeerLtk, 16U);
        return;
    }
    if (code == kSmpMasterIdent && len >= 11U) {
        Tb376fcBtBondEntry *b = allocBond(eng, eng->connPeerAddr, 1U, eng->connPeerAddrType);
        b->ediv = rdLe16(pdu + 1U);
        btCopy(b->rand8, pdu + 3U, 8U);
        if (eng->smpHavePeerLtk) btCopy(b->key, eng->smpPeerLtk, 16U);
        // Distribute initiator LTK if requested by responder
        if ((eng->smpPres[5] & 0x01U) != 0U) {
            uint8_t localLtk[17];
            localLtk[0] = kSmpEncryptInfo;
            fillRandBytes(eng, localLtk + 1U, 16U);
            queueL2capPdu(eng, kL2capCidSmp, localLtk, sizeof(localLtk));
            uint8_t masterId[11];
            masterId[0] = kSmpMasterIdent;
            fillRandBytes(eng, masterId + 1U, 10U);
            queueL2capPdu(eng, kL2capCidSmp, masterId, sizeof(masterId));
        }
        return;
    }
}

void handleAttPdu(Tb376fcBtEngine *eng, const uint8_t *pdu, uint16_t len, uint64_t nowMs) {
    if (!pdu || len < 1U) return;
    const uint8_t op = pdu[0];

    if ((op == kAttHandleValueNotif || op == kAttHandleValueInd) && len >= 3U) {
        const uint16_t attrHandle = rdLe16(pdu + 1U);
        if (op == kAttHandleValueInd) {
            const uint8_t cfm = kAttHandleValueCfm;
            queueL2capPdu(eng, kL2capCidAtt, &cfm, 1U);
        }
        eng->hogpNotifsRx++;
        uint16_t charUuid = kUuidReportChar;
        uint8_t  rptId    = 0U;
        for (uint8_t i = 0U; i < eng->inputCharCount; ++i) {
            if (eng->inputChars[i].valueHandle == attrHandle) {
                charUuid = eng->inputChars[i].uuid16;
                rptId    = eng->inputChars[i].reportId;
                break;
            }
        }
        tb376fc_bt_eng_translate_hid_input(eng, charUuid, rptId, pdu + 3U, static_cast<size_t>(len - 3U));
        return;
    }

    if (op == kAttExchangeMtuReq && len >= 3U) {
        const uint16_t peerMtu = rdLe16(pdu + 1U);
        eng->attMtu = (peerMtu < 23U) ? 23U : ((peerMtu > 247U) ? 247U : peerMtu);
        const uint8_t rsp[3] = { kAttExchangeMtuRsp, 0xF7U, 0x00U };
        queueL2capPdu(eng, kL2capCidAtt, rsp, sizeof(rsp));
        return;
    }

    if (op == kAttErrorRsp && len >= 5U) {
        const uint8_t reqOp = pdu[1];
        const uint8_t err   = pdu[4];
        if ((err == 0x05U || err == 0x08U || err == 0x0FU) && !eng->connEncrypted) {
            sendSmpPairingReq(eng, nowMs);
            return;
        }
        if (eng->connState == TB376FC_BT_ENG_CONN_GATT_MTU) {
            eng->connState        = TB376FC_BT_ENG_CONN_GATT_PRIM_SVC;
            eng->gattCursorHandle = 0x0001U;
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_PRIM_SVC && reqOp == kAttReadByGroupTypeReq) {
            eng->connState        = TB376FC_BT_ENG_CONN_GATT_CHARS;
            eng->hogpCurSvcIdx    = 0U;
            eng->gattCursorHandle = (eng->hogpSvcCount > 0U) ? eng->hogpStartHandles[0] : 0x0001U;
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_CHARS && reqOp == kAttReadByTypeReq) {
            eng->gattCursorHandle = 0U; // advance to next HOGP service or Report Map
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_REPORT_MAP) {
            if (eng->reportMapLen > 0U) {
                tb376fc_bt_eng_parse_report_map(eng->reportMap, eng->reportMapLen, &eng->hidLayout);
            }
            eng->connState  = TB376FC_BT_ENG_CONN_GATT_FIND_DESC;
            eng->curCharIdx = 0U;
            if (eng->inputCharCount > 0U) {
                eng->gattCursorHandle = static_cast<uint16_t>(eng->inputChars[0].valueHandle + 1U);
            }
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_FIND_DESC) {
            eng->gattCursorHandle = 0U;
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_READ_RPT_REF) {
            if (eng->curCharIdx < eng->inputCharCount) eng->inputChars[eng->curCharIdx].reportType = 1U;
            eng->curCharIdx++;
            advanceGattStep(eng, nowMs);
        } else if (eng->connState == TB376FC_BT_ENG_CONN_GATT_SUB_CCCD) {
            if (eng->curCharIdx < eng->inputCharCount) eng->inputChars[eng->curCharIdx].subscribed = 1U;
            eng->curCharIdx++;
            advanceGattStep(eng, nowMs);
        }
        return;
    }

    if (op == kAttExchangeMtuRsp && len >= 3U) {
        uint16_t peerMtu = rdLe16(pdu + 1U);
        if (peerMtu < 23U) peerMtu = 23U;
        if (peerMtu > 247U) peerMtu = 247U;
        eng->attMtu           = peerMtu;
        eng->connState        = TB376FC_BT_ENG_CONN_GATT_PRIM_SVC;
        eng->gattCursorHandle = 0x0001U;
        advanceGattStep(eng, nowMs);
        return;
    }

    if (op == kAttReadByGroupTypeRsp && len >= 6U && eng->connState == TB376FC_BT_ENG_CONN_GATT_PRIM_SVC) {
        const uint8_t elemLen = pdu[1];
        if (elemLen != 6U && elemLen != 20U) {
            eng->connState        = TB376FC_BT_ENG_CONN_GATT_CHARS;
            eng->hogpCurSvcIdx    = 0U;
            eng->gattCursorHandle = (eng->hogpSvcCount > 0U) ? eng->hogpStartHandles[0] : 0x0001U;
            advanceGattStep(eng, nowMs);
            return;
        }
        uint16_t lastEnd = 0U;
        for (uint16_t pos = 2U; pos + elemLen <= len; pos = static_cast<uint16_t>(pos + elemLen)) {
            const uint16_t sh = rdLe16(pdu + pos);
            const uint16_t eh = rdLe16(pdu + pos + 2U);
            uint16_t u16 = 0U;
            if (elemLen == 6U) u16 = rdLe16(pdu + pos + 4U);
            else extractBtSigUuid16(pdu + pos + 4U, &u16);
            if (u16 == kUuidHogpService && eng->hogpSvcCount < 4U) {
                eng->hogpStartHandles[eng->hogpSvcCount] = sh;
                eng->hogpEndHandles[eng->hogpSvcCount]   = eh;
                eng->hogpSvcCount++;
            }
            lastEnd = eh;
        }
        if (lastEnd == 0U || lastEnd == 0xFFFFU || eng->hogpSvcCount >= 4U) {
            eng->connState        = TB376FC_BT_ENG_CONN_GATT_CHARS;
            eng->hogpCurSvcIdx    = 0U;
            eng->gattCursorHandle = (eng->hogpSvcCount > 0U) ? eng->hogpStartHandles[0] : 0x0001U;
        } else {
            eng->gattCursorHandle = static_cast<uint16_t>(lastEnd + 1U);
        }
        advanceGattStep(eng, nowMs);
        return;
    }

    if (op == kAttReadByTypeRsp && len >= 4U && eng->connState == TB376FC_BT_ENG_CONN_GATT_CHARS) {
        const uint8_t elemLen = pdu[1];
        if (elemLen != 7U && elemLen != 21U) {
            eng->gattCursorHandle = 0U;
            advanceGattStep(eng, nowMs);
            return;
        }
        const uint16_t svcEnd = eng->hogpEndHandles[eng->hogpCurSvcIdx];
        uint16_t lastDecl = 0U;
        for (uint16_t pos = 2U; pos + elemLen <= len; pos = static_cast<uint16_t>(pos + elemLen)) {
            const uint16_t declH = rdLe16(pdu + pos);
            const uint8_t  prop  = pdu[pos + 2U];
            const uint16_t valH  = rdLe16(pdu + pos + 3U);
            uint16_t u16 = 0U;
            if (elemLen == 7U) u16 = rdLe16(pdu + pos + 5U);
            else extractBtSigUuid16(pdu + pos + 5U, &u16);

            // Tighten previous input characteristic's descriptor scan upper bound
            if (eng->inputCharCount > 0U && declH > 0U) {
                Tb376fcBtGattInputChar &prev = eng->inputChars[eng->inputCharCount - 1U];
                if (prev.declHandle < declH && prev.endScanHandle >= declH) {
                    prev.endScanHandle = static_cast<uint16_t>(declH - 1U);
                }
            }

            if (u16 == kUuidProtocolMode) {
                eng->protoModeValHandle = valH;
            } else if (u16 == kUuidReportMap && eng->reportMapValHandle == 0U) {
                eng->reportMapValHandle = valH;
            } else if ((u16 == kUuidReportChar || u16 == kUuidBootKbdInput || u16 == kUuidBootMouseInput) &&
                       (prop & 0x30U) != 0U && eng->inputCharCount < TB376FC_BT_ENG_MAX_INPUT_CHARS) {
                Tb376fcBtGattInputChar &ch = eng->inputChars[eng->inputCharCount++];
                btZero(&ch, sizeof(ch));
                ch.declHandle    = declH;
                ch.valueHandle   = valH;
                ch.endScanHandle = svcEnd;
                ch.uuid16        = u16;
                ch.properties    = prop;
                ch.reportType    = (u16 == kUuidBootKbdInput || u16 == kUuidBootMouseInput) ? 1U : 0U;
            }
            lastDecl = declH;
        }
        if (lastDecl == 0U || lastDecl >= svcEnd) {
            eng->gattCursorHandle = 0U;
        } else {
            eng->gattCursorHandle = static_cast<uint16_t>(lastDecl + 1U);
        }
        advanceGattStep(eng, nowMs);
        return;
    }

    if ((op == kAttReadRsp || op == kAttReadBlobRsp) && eng->connState == TB376FC_BT_ENG_CONN_GATT_REPORT_MAP) {
        const uint16_t chunkLen = static_cast<uint16_t>(len - 1U);
        if (chunkLen > 0U && eng->reportMapLen < TB376FC_BT_ENG_REPORT_MAP_MAX) {
            const uint16_t copyN = (eng->reportMapLen + chunkLen <= TB376FC_BT_ENG_REPORT_MAP_MAX)
                                   ? chunkLen
                                   : static_cast<uint16_t>(TB376FC_BT_ENG_REPORT_MAP_MAX - eng->reportMapLen);
            btCopy(eng->reportMap + eng->reportMapLen, pdu + 1U, copyN);
            eng->reportMapLen = static_cast<uint16_t>(eng->reportMapLen + copyN);
        }
        if (chunkLen >= static_cast<uint16_t>(eng->attMtu - 1U) &&
            eng->reportMapLen < TB376FC_BT_ENG_REPORT_MAP_MAX) {
            uint8_t blobReq[5];
            blobReq[0] = kAttReadBlobReq;
            wrLe16(blobReq + 1U, eng->reportMapValHandle);
            wrLe16(blobReq + 3U, eng->reportMapLen);
            queueL2capPdu(eng, kL2capCidAtt, blobReq, sizeof(blobReq));
            return;
        }
        tb376fc_bt_eng_parse_report_map(eng->reportMap, eng->reportMapLen, &eng->hidLayout);
        eng->connState  = TB376FC_BT_ENG_CONN_GATT_FIND_DESC;
        eng->curCharIdx = 0U;
        if (eng->inputCharCount > 0U) {
            eng->gattCursorHandle = static_cast<uint16_t>(eng->inputChars[0].valueHandle + 1U);
        }
        advanceGattStep(eng, nowMs);
        return;
    }

    if (op == kAttFindInfoRsp && len >= 6U && eng->connState == TB376FC_BT_ENG_CONN_GATT_FIND_DESC) {
        const uint8_t fmt = pdu[1];
        const uint8_t step = (fmt == 0x01U) ? 4U : ((fmt == 0x02U) ? 18U : 0U);
        if (step == 0U || eng->curCharIdx >= eng->inputCharCount) {
            eng->gattCursorHandle = 0U;
            advanceGattStep(eng, nowMs);
            return;
        }
        Tb376fcBtGattInputChar &ch = eng->inputChars[eng->curCharIdx];
        uint16_t lastH = 0U;
        for (uint16_t pos = 2U; pos + step <= len; pos = static_cast<uint16_t>(pos + step)) {
            const uint16_t h = rdLe16(pdu + pos);
            uint16_t u16 = 0U;
            if (step == 4U) u16 = rdLe16(pdu + pos + 2U);
            else extractBtSigUuid16(pdu + pos + 2U, &u16);
            if (u16 == kUuidCccd) ch.cccdHandle = h;
            else if (u16 == kUuidReportRef) ch.reportRefHandle = h;
            lastH = h;
        }
        if (lastH == 0U || lastH >= ch.endScanHandle) {
            eng->gattCursorHandle = 0U;
        } else {
            eng->gattCursorHandle = static_cast<uint16_t>(lastH + 1U);
        }
        advanceGattStep(eng, nowMs);
        return;
    }

    if (op == kAttReadRsp && eng->connState == TB376FC_BT_ENG_CONN_GATT_READ_RPT_REF) {
        if (eng->curCharIdx < eng->inputCharCount) {
            Tb376fcBtGattInputChar &ch = eng->inputChars[eng->curCharIdx];
            if (len >= 3U) {
                ch.reportId   = pdu[1];
                ch.reportType = pdu[2];
            } else {
                ch.reportType = 1U;
            }
            eng->curCharIdx++;
        }
        advanceGattStep(eng, nowMs);
        return;
    }

    if (op == kAttWriteRsp && eng->connState == TB376FC_BT_ENG_CONN_GATT_SUB_CCCD) {
        if (eng->curCharIdx < eng->inputCharCount) {
            eng->inputChars[eng->curCharIdx].subscribed = 1U;
            eng->curCharIdx++;
        }
        advanceGattStep(eng, nowMs);
        return;
    }
}

void handleLeSigPdu(Tb376fcBtEngine *eng, const uint8_t *pdu, uint16_t len) {
    // L2CAP Connection Parameter Update Request (0x12) -> Accept Response (0x13)
    if (len >= 12U && pdu[0] == 0x12U) {
        uint8_t rsp[6];
        rsp[0] = 0x13U;
        rsp[1] = pdu[1]; // Identifier
        wrLe16(rsp + 2U, 2U);
        wrLe16(rsp + 4U, 0x0000U); // Accepted
        queueL2capPdu(eng, kL2capCidLeSig, rsp, sizeof(rsp));
    }
}

// ===========================================================================
// Classic BR/EDR L2CAP Signaling (CID 0x0001) & HIDP (PSM 0x0011 / 0x0013)
// ===========================================================================
uint8_t nextL2capIdent(Tb376fcBtEngine *eng) {
    eng->l2capNextIdent = static_cast<uint8_t>((eng->l2capNextIdent == 0U || eng->l2capNextIdent == 0xFFU)
                                               ? 1U : (eng->l2capNextIdent + 1U));
    return eng->l2capNextIdent;
}

void sendL2capConnReq(Tb376fcBtEngine *eng, uint16_t psm, uint16_t scid) {
    uint8_t sig[8];
    sig[0] = 0x02U; // L2CAP_Connection_Req
    sig[1] = nextL2capIdent(eng);
    wrLe16(sig + 2U, 4U);
    wrLe16(sig + 4U, psm);
    wrLe16(sig + 6U, scid);
    queueL2capPdu(eng, kL2capCidClassicSig, sig, sizeof(sig));
}

void sendL2capCfgReq(Tb376fcBtEngine *eng, uint16_t dcid) {
    uint8_t sig[12];
    sig[0] = 0x04U; // L2CAP_Configuration_Req
    sig[1] = nextL2capIdent(eng);
    wrLe16(sig + 2U, 8U);
    wrLe16(sig + 4U, dcid);
    wrLe16(sig + 6U, 0x0000U); // Flags
    sig[8] = 0x01U;            // Option Type: MTU
    sig[9] = 0x02U;            // Option Len: 2
    wrLe16(sig + 10U, 256U);   // MTU = 256
    queueL2capPdu(eng, kL2capCidClassicSig, sig, sizeof(sig));
}

void checkClassicChannelsReady(Tb376fcBtEngine *eng, uint64_t nowMs) {
    if (eng->hidCtrlRemoteCid != 0U && eng->hidCtrlCfgLocalDone && eng->hidCtrlCfgRemoteDone &&
        eng->hidIntrRemoteCid == 0U && eng->connState == TB376FC_BT_ENG_CONN_L2CAP_CTRL_CFG) {
        eng->hidIntrLocalCid = kLocalCidHidIntr;
        eng->connState       = TB376FC_BT_ENG_CONN_L2CAP_INTR_OPEN;
        eng->connStateMs     = nowMs;
        sendL2capConnReq(eng, kPsmHidInterrupt, kLocalCidHidIntr);
        return;
    }
    if (eng->hidIntrRemoteCid != 0U && eng->hidIntrCfgLocalDone && eng->hidIntrCfgRemoteDone &&
        eng->connState != TB376FC_BT_ENG_CONN_CLASSIC_READY) {
        eng->connState   = TB376FC_BT_ENG_CONN_CLASSIC_READY;
        eng->connStateMs = nowMs;
        char line[160];
        StrBuilder sb{};
        sb.init(line, sizeof(line));
        sb.puts("[tb376fc-bt-hid] Classic HIDP ready handle=");
        sb.putHex16(eng->connHandle);
        sb.puts(" peer=");
        sb.putMacMsb(eng->connPeerAddr, true);
        sb.puts(" ctrlCid=");
        sb.putHex16(eng->hidCtrlRemoteCid);
        sb.puts(" intrCid=");
        sb.putHex16(eng->hidIntrRemoteCid);
        emitLog(eng, line);
    }
}

void handleClassicL2capSigPdu(Tb376fcBtEngine *eng, const uint8_t *pdu, uint16_t len, uint64_t nowMs) {
    size_t pos = 0U;
    while (pos + 4U <= len) {
        const uint8_t  code = pdu[pos];
        const uint8_t  ident = pdu[pos + 1U];
        const uint16_t dlen = rdLe16(pdu + pos + 2U);
        if (pos + 4U + dlen > len) break;
        const uint8_t *d = pdu + pos + 4U;

        if (code == 0x02U && dlen >= 4U) { // Peer-initiated Connection Req
            const uint16_t psm  = rdLe16(d + 0U);
            const uint16_t scid = rdLe16(d + 2U);
            uint16_t localCid = 0U;
            uint16_t result   = 0x0002U; // PSM not supported
            if (psm == kPsmHidControl) {
                localCid = kLocalCidHidCtrl;
                eng->hidCtrlLocalCid  = localCid;
                eng->hidCtrlRemoteCid = scid;
                result = 0x0000U;
            } else if (psm == kPsmHidInterrupt) {
                localCid = kLocalCidHidIntr;
                eng->hidIntrLocalCid  = localCid;
                eng->hidIntrRemoteCid = scid;
                result = 0x0000U;
            }
            uint8_t rsp[12];
            rsp[0] = 0x03U;
            rsp[1] = ident;
            wrLe16(rsp + 2U, 8U);
            wrLe16(rsp + 4U, localCid);
            wrLe16(rsp + 6U, scid);
            wrLe16(rsp + 8U, result);
            wrLe16(rsp + 10U, 0x0000U);
            queueL2capPdu(eng, kL2capCidClassicSig, rsp, sizeof(rsp));
            if (result == 0x0000U) sendL2capCfgReq(eng, scid);
        } else if (code == 0x03U && dlen >= 8U) { // Connection Rsp
            const uint16_t dcid   = rdLe16(d + 0U);
            const uint16_t scid   = rdLe16(d + 2U);
            const uint16_t result = rdLe16(d + 4U);
            if (result == 0x0000U) { // Success (0x0001 = Pending -> wait for final 0x0000)
                if (scid == kLocalCidHidCtrl) {
                    eng->hidCtrlRemoteCid = dcid;
                    eng->connState        = TB376FC_BT_ENG_CONN_L2CAP_CTRL_CFG;
                    sendL2capCfgReq(eng, dcid);
                } else if (scid == kLocalCidHidIntr) {
                    eng->hidIntrRemoteCid = dcid;
                    eng->connState        = TB376FC_BT_ENG_CONN_L2CAP_INTR_CFG;
                    sendL2capCfgReq(eng, dcid);
                }
            }
        } else if (code == 0x04U && dlen >= 4U) { // Configuration Req from peer
            const uint16_t localCid = rdLe16(d + 0U);
            uint16_t remoteCid = 0U;
            if (localCid == kLocalCidHidCtrl) {
                remoteCid = eng->hidCtrlRemoteCid;
                eng->hidCtrlCfgRemoteDone = 1U;
            } else if (localCid == kLocalCidHidIntr) {
                remoteCid = eng->hidIntrRemoteCid;
                eng->hidIntrCfgRemoteDone = 1U;
            }
            uint8_t rsp[10];
            rsp[0] = 0x05U;
            rsp[1] = ident;
            wrLe16(rsp + 2U, 6U);
            wrLe16(rsp + 4U, remoteCid);
            wrLe16(rsp + 6U, 0x0000U); // Flags
            wrLe16(rsp + 8U, 0x0000U); // Success
            queueL2capPdu(eng, kL2capCidClassicSig, rsp, sizeof(rsp));
            checkClassicChannelsReady(eng, nowMs);
        } else if (code == 0x05U && dlen >= 6U) { // Configuration Rsp to our Cfg Req
            const uint16_t localCid = rdLe16(d + 0U);
            const uint16_t result   = rdLe16(d + 4U);
            if (result == 0x0000U) {
                if (localCid == kLocalCidHidCtrl) eng->hidCtrlCfgLocalDone = 1U;
                else if (localCid == kLocalCidHidIntr) eng->hidIntrCfgLocalDone = 1U;
                checkClassicChannelsReady(eng, nowMs);
            }
        } else if (code == 0x06U && dlen >= 4U) { // Disconnection Req
            const uint16_t dcid = rdLe16(d + 0U);
            const uint16_t scid = rdLe16(d + 2U);
            if (dcid == kLocalCidHidCtrl) {
                eng->hidCtrlRemoteCid     = 0U;
                eng->hidCtrlCfgLocalDone  = 0U;
                eng->hidCtrlCfgRemoteDone = 0U;
            } else if (dcid == kLocalCidHidIntr) {
                eng->hidIntrRemoteCid     = 0U;
                eng->hidIntrCfgLocalDone  = 0U;
                eng->hidIntrCfgRemoteDone = 0U;
            }
            uint8_t rsp[8];
            rsp[0] = 0x07U;
            rsp[1] = ident;
            wrLe16(rsp + 2U, 4U);
            wrLe16(rsp + 4U, dcid);
            wrLe16(rsp + 6U, scid);
            queueL2capPdu(eng, kL2capCidClassicSig, rsp, sizeof(rsp));
        } else if (code == 0x0AU && dlen >= 2U) { // Information Req (Extended Features / Fixed Channels)
            const uint16_t infoType = rdLe16(d + 0U);
            if (infoType == 0x0002U) {
                uint8_t rsp[12];
                rsp[0] = 0x0BU;
                rsp[1] = ident;
                wrLe16(rsp + 2U, 8U);
                wrLe16(rsp + 4U, infoType);
                wrLe16(rsp + 6U, 0x0000U);
                wrLe32(rsp + 8U, 0x00000080U); // Fixed Channels supported
                queueL2capPdu(eng, kL2capCidClassicSig, rsp, sizeof(rsp));
            } else {
                uint8_t rsp[8];
                rsp[0] = 0x0BU;
                rsp[1] = ident;
                wrLe16(rsp + 2U, 4U);
                wrLe16(rsp + 4U, infoType);
                wrLe16(rsp + 6U, 0x0001U); // Not supported
                queueL2capPdu(eng, kL2capCidClassicSig, rsp, sizeof(rsp));
            }
        }
        pos += 4U + dlen;
    }
}

void handleL2capFrame(Tb376fcBtEngine *eng, uint16_t cid, const uint8_t *pdu, uint16_t len, uint64_t nowMs) {
    if (cid == kL2capCidAtt) {
        handleAttPdu(eng, pdu, len, nowMs);
    } else if (cid == kL2capCidSmp) {
        handleSmpPdu(eng, pdu, len, nowMs);
    } else if (cid == kL2capCidLeSig) {
        handleLeSigPdu(eng, pdu, len);
    } else if (cid == kL2capCidClassicSig) {
        handleClassicL2capSigPdu(eng, pdu, len, nowMs);
    } else if ((cid == kLocalCidHidIntr || cid == kLocalCidHidCtrl) && len >= 2U) {
        // HIDP header: upper nibble 0xA0 = DATA, lower nibble 0x01 = INPUT report -> 0xA1
        if (pdu[0] == 0xA1U) {
            eng->hidpInputsRx++;
            tb376fc_bt_eng_translate_hid_input(eng, 0U, 0U, pdu + 1U, static_cast<size_t>(len - 1U));
        }
    }
}

void handleAclPacket(Tb376fcBtEngine *eng, const uint8_t *wire, uint16_t wireLen, uint64_t nowMs) {
    if (wireLen < 5U) return;
    const uint16_t hf     = rdLe16(wire + 1U);
    const uint16_t handle = static_cast<uint16_t>(hf & 0x0FFFU);
    const uint8_t  pb     = static_cast<uint8_t>((hf >> 12U) & 0x03U);
    const uint16_t aclLen = rdLe16(wire + 3U);
    if (5U + aclLen > wireLen || aclLen == 0U) return;
    if (eng->connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE || handle != eng->connHandle) return;
    const uint8_t *aclBody = wire + 5U;

    if (pb == 0x02U || pb == 0x00U) {
        if (aclLen < 4U) return;
        const uint16_t l2Len = rdLe16(aclBody + 0U);
        const uint32_t total = 4U + static_cast<uint32_t>(l2Len);
        if (total > sizeof(eng->aclReasmBuf)) {
            eng->aclReasmLen  = 0U;
            eng->aclReasmHave = 0U;
            return;
        }
        if (static_cast<uint32_t>(aclLen) >= total) {
            const uint16_t cid = rdLe16(aclBody + 2U);
            handleL2capFrame(eng, cid, aclBody + 4U, l2Len, nowMs);
            eng->aclReasmLen  = 0U;
            eng->aclReasmHave = 0U;
            return;
        }
        eng->aclReasmLen  = static_cast<uint16_t>(total);
        eng->aclReasmHave = aclLen;
        btCopy(eng->aclReasmBuf, aclBody, aclLen);
    } else if (pb == 0x01U && eng->aclReasmLen > 0U) {
        const uint16_t need = static_cast<uint16_t>(eng->aclReasmLen - eng->aclReasmHave);
        const uint16_t take = (aclLen < need) ? aclLen : need;
        btCopy(eng->aclReasmBuf + eng->aclReasmHave, aclBody, take);
        eng->aclReasmHave = static_cast<uint16_t>(eng->aclReasmHave + take);
        if (eng->aclReasmHave >= eng->aclReasmLen) {
            const uint16_t l2Len = rdLe16(eng->aclReasmBuf + 0U);
            const uint16_t cid   = rdLe16(eng->aclReasmBuf + 2U);
            handleL2capFrame(eng, cid, eng->aclReasmBuf + 4U, l2Len, nowMs);
            eng->aclReasmLen  = 0U;
            eng->aclReasmHave = 0U;
        }
    }
}

// ===========================================================================
// HCI Event Dispatcher
// ===========================================================================
void handleHciEvent(Tb376fcBtEngine *eng, const uint8_t *wire, uint16_t wireLen, uint64_t nowMs) {
    if (wireLen < 3U) return;
    const uint8_t evtCode = wire[1];
    const uint8_t plen    = wire[2];
    if (3U + plen > wireLen) return;
    const uint8_t *p = wire + 3U;
    eng->hciEvtsParsed++;

    if (evtCode == kHciEvtCmdComplete && plen >= 4U) {
        eng->cmdCredits = (p[0] > 0U) ? p[0] : 1U;
        const uint16_t op     = rdLe16(p + 1U);
        const uint8_t  status = p[3];
        eng->pendingCmdSentMs = 0ULL;

        if (op == kHciOpReadBdAddr && status == 0x00U && plen >= 10U) {
            btCopy(eng->localBdAddr, p + 4U, 6U);
        } else if (op == kHciOpLeReadBufferSize && status == 0x00U && plen >= 7U) {
            const uint16_t mlen = rdLe16(p + 4U);
            if (mlen > 0U) {
                eng->leAclMaxLen    = mlen;
                eng->leAclTotalPkts = p[6];
            }
        } else if (op == kHciOpReadBufferSize && status == 0x00U && plen >= 11U) {
            const uint16_t clen = rdLe16(p + 4U);
            if (clen > 0U) {
                eng->classicAclMaxLen    = clen;
                eng->classicAclTotalPkts = rdLe16(p + 7U);
                if (eng->leAclMaxLen == 0U) eng->leAclMaxLen = clen;
            }
        } else if (op == kHciOpLeReadLocalFeatures && status == 0x00U && plen >= 12U) {
            uint64_t feat = 0ULL;
            for (unsigned b = 0U; b < 8U; ++b) {
                feat |= (static_cast<uint64_t>(p[4U + b]) << (b * 8U));
            }
            eng->leFeaturesMask    = feat;
            // Bit 12 (byte 1 bit 4 = 0x1000) is LE Extended Advertising!
            eng->leExtAdvSupported = ((feat & (1ULL << 12U)) != 0ULL) ? 1U : 0U;
            eng->useExtScan        = eng->leExtAdvSupported;
        } else if (op == kHciOpLeSetRandomAddr) {
            if (status == 0x00U) eng->randAddrSet = 1U;
            if (!eng->initDone) {
                eng->initDone = 1U;
                if (eng->scanEnabledCfg) {
                    sendBleScanParamCmd(eng, nowMs);
                }
                return;
            }
        }

        if (!eng->initDone && eng->scanState >= TB376FC_BT_ENG_SCAN_INIT_LE_MASK &&
            eng->scanState <= TB376FC_BT_ENG_SCAN_INIT_RAND_ADDR) {
            advanceInitSequence(eng, nowMs);
            return;
        }

        if (op == kHciOpLeSetExtScanParams) {
            if (status != 0x00U) {
                // Automatic fallback to Legacy LE Scan Parameters (0x200B)!
                eng->useExtScan = 0U;
                sendBleScanParamCmd(eng, nowMs);
                return;
            }
            eng->scanState = TB376FC_BT_ENG_SCAN_BLE_SET_ENABLE;
            sendBleScanEnableCmd(eng, true, nowMs);
            return;
        }
        if (op == kHciOpLeSetScanParams) {
            if (status == 0x00U) {
                eng->scanState = TB376FC_BT_ENG_SCAN_BLE_SET_ENABLE;
                sendBleScanEnableCmd(eng, true, nowMs);
            } else {
                sendClassicInquiryCmd(eng, nowMs);
            }
            return;
        }
        if (op == kHciOpLeSetExtScanEnable || op == kHciOpLeSetScanEnable) {
            if (eng->connState == TB376FC_BT_ENG_CONN_STOPPING_SCAN) {
                issueActiveConnectCmd(eng, nowMs);
                return;
            }
            if (eng->scanState == TB376FC_BT_ENG_SCAN_BLE_SET_ENABLE) {
                if (status == 0x00U) {
                    eng->bleScanActiveOnCtrl = 1U;
                    eng->scanState           = TB376FC_BT_ENG_SCAN_BLE_ACTIVE;
                    eng->stateEnteredMs      = nowMs;
                    emitLog(eng, eng->useExtScan
                        ? "[tb376fc-bt-scan] BLE Extended Active Scan started (LE 1M, 60ms/30ms)"
                        : "[tb376fc-bt-scan] BLE Legacy Active Scan started (60ms/30ms)");
                } else {
                    sendClassicInquiryCmd(eng, nowMs);
                }
                return;
            }
            if (eng->scanState == TB376FC_BT_ENG_SCAN_BLE_DISABLE) {
                eng->bleScanActiveOnCtrl = 0U;
                sendClassicInquiryCmd(eng, nowMs);
                return;
            }
        }
        if (op == kHciOpInquiryCancel && eng->connState == TB376FC_BT_ENG_CONN_STOPPING_SCAN) {
            issueActiveConnectCmd(eng, nowMs);
            return;
        }
        return;
    }

    if (evtCode == kHciEvtCmdStatus && plen >= 4U) {
        const uint8_t  status = p[0];
        eng->cmdCredits       = (p[1] > 0U) ? p[1] : 1U;
        const uint16_t op     = rdLe16(p + 2U);
        eng->pendingCmdSentMs = 0ULL;

        if (op == kHciOpInquiry) {
            if (status == 0x00U) {
                eng->inquiryActiveOnCtrl = 1U;
                eng->scanState           = TB376FC_BT_ENG_SCAN_CLASSIC_WAIT;
                eng->stateEnteredMs      = nowMs;
                emitLog(eng, "[tb376fc-bt-scan] Classic GIAC (0x9E8B33) Inquiry started");
            } else {
                finishScanCycle(eng, nowMs);
            }
        } else if ((op == kHciOpLeExtCreateConn || op == kHciOpLeCreateConn || op == kHciOpCreateConnection) &&
                   status != 0x00U) {
            eng->connState  = TB376FC_BT_ENG_CONN_IDLE;
            eng->connHandle = TB376FC_BT_ENG_CONN_HANDLE_NONE;
        } else if (op == kHciOpRemoteNameReq && status != 0x00U &&
                   eng->scanState == TB376FC_BT_ENG_SCAN_CLASSIC_RNR) {
            if (!maybeRequestNextClassicRnr(eng, nowMs)) finishScanCycle(eng, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtNumCompPkts && plen >= 1U) {
        // BT Core Spec Vol 4 Part E §7.7.19: parallel arrays
        // Connection_Handle[0..numH-1] followed by Num_Completed_Packets[0..numH-1].
        const uint8_t numH = p[0];
        if (static_cast<size_t>(1U + static_cast<size_t>(numH) * 4U) <= plen) {
            for (uint8_t i = 0U; i < numH; ++i) {
                const uint16_t hdl  = static_cast<uint16_t>(rdLe16(p + 1U + static_cast<size_t>(i) * 2U) & 0x0FFFU);
                const uint16_t done = rdLe16(p + 1U + static_cast<size_t>(numH) * 2U + static_cast<size_t>(i) * 2U);
                if (hdl == eng->connHandle) {
                    eng->aclInFlight = (eng->aclInFlight > done) ? static_cast<uint8_t>(eng->aclInFlight - done) : 0U;
                }
            }
        }
        return;
    }

    if (evtCode == kHciEvtInquiryResult && plen >= 15U) {
        const uint8_t num = p[0];
        for (uint8_t i = 0U; i < num && (1U + (i + 1U) * 14U) <= plen; ++i) {
            const uint8_t *rec = p + 1U + i * 14U;
            eng->inqReportsParsed++;
            Tb376fcBtDiscoveredDev *dev = upsertDevice(eng, rec, 0U, TB376FC_BT_ENG_DEV_TYPE_CLASSIC, nowMs);
            if (!dev) continue;
            dev->connectable   = 1U;
            dev->classOfDevice = rdLe24(rec + 9U);
            if (((dev->classOfDevice >> 8U) & 0x1FU) == 0x05U) dev->isHid = 1U;
            maybeLogDevice(eng, dev);
            maybeAutoConnectDev(eng, dev, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtInquiryResultRssi && plen >= 15U) {
        const uint8_t num  = p[0];
        const size_t  step = (num > 0U && (plen - 1U) == static_cast<size_t>(num) * 15U) ? 15U : 14U;
        for (uint8_t i = 0U; i < num && (1U + (i + 1U) * step) <= plen; ++i) {
            const uint8_t *rec = p + 1U + i * step;
            eng->inqReportsParsed++;
            Tb376fcBtDiscoveredDev *dev = upsertDevice(eng, rec, 0U, TB376FC_BT_ENG_DEV_TYPE_CLASSIC, nowMs);
            if (!dev) continue;
            dev->connectable   = 1U;
            const size_t codOff = (step == 15U) ? 9U : 8U;
            dev->classOfDevice = rdLe24(rec + codOff);
            dev->rssiDbm       = static_cast<int8_t>(rec[step - 1U]);
            if (((dev->classOfDevice >> 8U) & 0x1FU) == 0x05U) dev->isHid = 1U;
            maybeLogDevice(eng, dev);
            maybeAutoConnectDev(eng, dev, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtExtInquiryResult && plen >= 15U) {
        eng->inqReportsParsed++;
        Tb376fcBtDiscoveredDev *dev = upsertDevice(eng, p + 1U, 0U, TB376FC_BT_ENG_DEV_TYPE_CLASSIC, nowMs);
        if (dev) {
            dev->connectable   = 1U;
            dev->classOfDevice = rdLe24(p + 9U);
            dev->rssiDbm       = static_cast<int8_t>(p[14]);
            if (((dev->classOfDevice >> 8U) & 0x1FU) == 0x05U) dev->isHid = 1U;
            if (plen > 15U) parseAdOrEirBytes(dev, p + 15U, static_cast<size_t>(plen - 15U));
            maybeLogDevice(eng, dev);
            maybeAutoConnectDev(eng, dev, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtInquiryComplete) {
        eng->inquiryActiveOnCtrl = 0U;
        if (eng->connState == TB376FC_BT_ENG_CONN_STOPPING_SCAN) {
            issueActiveConnectCmd(eng, nowMs);
            return;
        }
        if (!maybeRequestNextClassicRnr(eng, nowMs)) {
            finishScanCycle(eng, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtRemoteNameComplete && plen >= 7U) {
        if (p[0] == 0x00U && plen > 7U) {
            Tb376fcBtDiscoveredDev *dev = upsertDevice(eng, p + 1U, 0U, TB376FC_BT_ENG_DEV_TYPE_CLASSIC, nowMs);
            if (dev) {
                updateDevName(dev, p + 7U, static_cast<size_t>(plen - 7U), true);
                maybeLogDevice(eng, dev);
                maybeAutoConnectDev(eng, dev, nowMs);
            }
        }
        if (eng->scanState == TB376FC_BT_ENG_CONN_IDLE || eng->scanState == TB376FC_BT_ENG_SCAN_CLASSIC_RNR) {
            if (eng->scanState == TB376FC_BT_ENG_SCAN_CLASSIC_RNR) {
                if (!maybeRequestNextClassicRnr(eng, nowMs)) finishScanCycle(eng, nowMs);
            }
        }
        return;
    }

    if (evtCode == kHciEvtConnRequest && plen >= 10U) {
        // Auto-accept incoming Classic ACL reconnect from a Peripheral (0x05xx) when idle
        const uint32_t cod = rdLe24(p + 6U);
        const uint8_t linkType = p[9];
        if (linkType == 0x01U && eng->connState == TB376FC_BT_ENG_CONN_IDLE &&
            (((cod >> 8U) & 0x1FU) == 0x05U || (eng->hasTargetMac && btEq(p, eng->targetMac, 6U)))) {
            btCopy(eng->connPeerAddr, p, 6U);
            eng->connIsBle    = 0U;
            eng->connState    = TB376FC_BT_ENG_CONN_WAIT_CLASSIC;
            eng->connStateMs  = nowMs;
            uint8_t acc[7];
            btCopy(acc, p, 6U);
            acc[6] = 0x00U; // Become Master
            queueHciCmd(eng, kHciOpAcceptConnReq, acc, sizeof(acc), nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtConnComplete && plen >= 11U) {
        if (eng->cmdCredits == 0U) eng->cmdCredits = 1U;
        const uint8_t  status   = p[0];
        const uint16_t handle   = static_cast<uint16_t>(rdLe16(p + 1U) & 0x0FFFU);
        const uint8_t  linkType = p[9];
        if (linkType != 0x01U) return; // ACL only
        if (status != 0x00U) {
            eng->connState  = TB376FC_BT_ENG_CONN_IDLE;
            eng->connHandle = TB376FC_BT_ENG_CONN_HANDLE_NONE;
            return;
        }
        eng->connHandle            = handle;
        eng->connIsBle             = 0U;
        btZero(&eng->hidLayout, sizeof(eng->hidLayout));
        btCopy(eng->connPeerAddr, p + 3U, 6U);
        eng->hidCtrlLocalCid       = kLocalCidHidCtrl;
        eng->hidCtrlRemoteCid      = 0U;
        eng->hidCtrlCfgLocalDone   = 0U;
        eng->hidCtrlCfgRemoteDone  = 0U;
        eng->hidIntrLocalCid       = kLocalCidHidIntr;
        eng->hidIntrRemoteCid      = 0U;
        eng->hidIntrCfgLocalDone   = 0U;
        eng->hidIntrCfgRemoteDone  = 0U;
        eng->connState             = TB376FC_BT_ENG_CONN_CLASSIC_AUTH;
        eng->connStateMs           = nowMs;
        uint8_t authP[2];
        wrLe16(authP, handle);
        queueHciCmd(eng, kHciOpAuthRequested, authP, sizeof(authP), nowMs);
        return;
    }

    if (evtCode == kHciEvtLinkKeyReq && plen >= 6U) {
        Tb376fcBtBondEntry *b = findBond(eng, p, 0U);
        if (b) {
            uint8_t rep[22];
            btCopy(rep, p, 6U);
            btCopy(rep + 6U, b->key, 16U);
            queueHciCmd(eng, kHciOpLinkKeyReqReply, rep, sizeof(rep), nowMs);
        } else {
            queueHciCmd(eng, kHciOpLinkKeyReqNegReply, p, 6U, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtPinCodeReq && plen >= 6U) {
        uint8_t rep[23];
        btZero(rep, sizeof(rep));
        btCopy(rep, p, 6U);
        rep[6] = 4U;
        rep[7] = '0'; rep[8] = '0'; rep[9] = '0'; rep[10] = '0';
        queueHciCmd(eng, kHciOpPinCodeReqReply, rep, sizeof(rep), nowMs);
        return;
    }

    if (evtCode == kHciEvtIoCapReq && plen >= 6U) {
        uint8_t rep[9];
        btCopy(rep, p, 6U);
        rep[6] = 0x03U; // NoInputNoOutput
        rep[7] = 0x00U; // OOB not present
        rep[8] = 0x04U; // Dedicated Bonding - MITM not required (Just-Works)
        queueHciCmd(eng, kHciOpIoCapReqReply, rep, sizeof(rep), nowMs);
        return;
    }

    if (evtCode == kHciEvtUserConfirmReq && plen >= 6U) {
        queueHciCmd(eng, kHciOpUserConfirmReqReply, p, 6U, nowMs);
        return;
    }

    if (evtCode == kHciEvtLinkKeyNotif && plen >= 22U) {
        Tb376fcBtBondEntry *b = allocBond(eng, p, 0U, 0U);
        btCopy(b->key, p + 6U, 16U);
        eng->classicPairingsOk++;
        return;
    }

    if (evtCode == kHciEvtAuthComplete && plen >= 3U) {
        if (eng->cmdCredits == 0U) eng->cmdCredits = 1U;
        const uint8_t  status = p[0];
        const uint16_t handle = static_cast<uint16_t>(rdLe16(p + 1U) & 0x0FFFU);
        if (handle != eng->connHandle) return;
        if (status == 0x00U) {
            eng->connState   = TB376FC_BT_ENG_CONN_CLASSIC_ENCRYPT;
            eng->connStateMs = nowMs;
            uint8_t encP[3];
            wrLe16(encP, handle);
            encP[2] = 0x01U;
            queueHciCmd(eng, kHciOpSetConnEncryption, encP, sizeof(encP), nowMs);
        } else {
            // Open L2CAP HID Control directly for non-authenticated peripherals
            eng->connState   = TB376FC_BT_ENG_CONN_L2CAP_CTRL_OPEN;
            eng->connStateMs = nowMs;
            sendL2capConnReq(eng, kPsmHidControl, kLocalCidHidCtrl);
        }
        return;
    }

    if ((evtCode == kHciEvtEncryptionChange && plen >= 4U) ||
        (evtCode == kHciEvtEncKeyRefresh && plen >= 3U)) {
        const uint8_t  status = p[0];
        const uint16_t handle = static_cast<uint16_t>(rdLe16(p + 1U) & 0x0FFFU);
        if (handle != eng->connHandle) return;
        if (status == 0x00U) {
            eng->connEncrypted = (evtCode == kHciEvtEncKeyRefresh) ? 1U : (p[3] ? 1U : 0U);
            if (eng->connIsBle) {
                eng->smpPairingsOk++;
                if (eng->connState < TB376FC_BT_ENG_CONN_GATT_MTU) {
                    startBleGattDiscovery(eng, nowMs);
                }
            } else if (eng->connState == TB376FC_BT_ENG_CONN_CLASSIC_ENCRYPT) {
                eng->connState   = TB376FC_BT_ENG_CONN_L2CAP_CTRL_OPEN;
                eng->connStateMs = nowMs;
                sendL2capConnReq(eng, kPsmHidControl, kLocalCidHidCtrl);
            }
        } else if (eng->connIsBle) {
            // Cached LTK stale -> run fresh SMP Just-Works pairing
            sendSmpPairingReq(eng, nowMs);
        }
        return;
    }

    if (evtCode == kHciEvtDisconnComplete && plen >= 4U) {
        const uint16_t handle = static_cast<uint16_t>(rdLe16(p + 1U) & 0x0FFFU);
        if (handle == eng->connHandle) {
            char line[128];
            StrBuilder sb{};
            sb.init(line, sizeof(line));
            sb.puts("[tb376fc-bt-hid] disconnected handle=");
            sb.putHex16(handle);
            sb.puts(" reason=0x");
            sb.putHexByte(p[3], false);
            emitLog(eng, line);
            eng->connHandle           = TB376FC_BT_ENG_CONN_HANDLE_NONE;
            eng->connEncrypted        = 0U;
            eng->connState            = TB376FC_BT_ENG_CONN_IDLE;
            eng->aclInFlight          = 0U;
            eng->aclReasmLen          = 0U;
            eng->aclReasmHave         = 0U;
            eng->hidCtrlRemoteCid     = 0U;
            eng->hidIntrRemoteCid     = 0U;
            eng->hidCtrlCfgLocalDone  = 0U;
            eng->hidCtrlCfgRemoteDone = 0U;
            eng->hidIntrCfgLocalDone  = 0U;
            eng->hidIntrCfgRemoteDone = 0U;
            btZero(&eng->hidLayout, sizeof(eng->hidLayout));
        }
        return;
    }

    if (evtCode == kHciEvtLeMeta && plen >= 1U) {
        const uint8_t  sub    = p[0];
        const uint8_t *sp     = p + 1U;
        const size_t   subLen = static_cast<size_t>(plen - 1U);

        if (sub == kLeSubAdvReport && subLen >= 1U) {
            const uint8_t num = sp[0];
            size_t pos = 1U;
            for (uint8_t r = 0U; r < num && pos + 9U <= subLen; ++r) {
                const uint8_t  evType   = sp[pos + 0U];
                const uint8_t  addrType = sp[pos + 1U];
                const uint8_t *addr     = sp + pos + 2U;
                const uint8_t  dlen     = sp[pos + 8U];
                if (pos + 9U + dlen + 1U > subLen) break;
                const uint8_t *adData   = sp + pos + 9U;
                const int8_t   rssi     = static_cast<int8_t>(sp[pos + 9U + dlen]);
                pos += 10U + dlen;

                eng->advReportsParsed++;
                Tb376fcBtDiscoveredDev *dev = upsertDevice(eng, addr, addrType, TB376FC_BT_ENG_DEV_TYPE_BLE, nowMs);
                if (!dev) continue;
                if (evType == 0x00U || evType == 0x01U) dev->connectable = 1U;
                if (rssi != 127) dev->rssiDbm = rssi;
                if (dlen > 0U) parseAdOrEirBytes(dev, adData, dlen);
                maybeLogDevice(eng, dev);
                maybeAutoConnectDev(eng, dev, nowMs);
            }
            return;
        }

        if (sub == kLeSubExtAdvReport && subLen >= 1U) {
            const uint8_t num = sp[0];
            size_t pos = 1U;
            for (uint8_t r = 0U; r < num && pos + 24U <= subLen; ++r) {
                const uint16_t evType   = rdLe16(sp + pos + 0U);
                const uint8_t  addrType = sp[pos + 2U];
                const uint8_t *addr     = sp + pos + 3U;
                const int8_t   txPwr    = static_cast<int8_t>(sp[pos + 12U]);
                const int8_t   rssi     = static_cast<int8_t>(sp[pos + 13U]);
                const uint8_t  dlen     = sp[pos + 23U];
                if (pos + 24U + dlen > subLen) break;
                const uint8_t *adData   = sp + pos + 24U;
                pos += 24U + dlen;

                if (addrType == 0xFFU && isZeroMac(addr)) continue;
                eng->advReportsParsed++;
                Tb376fcBtDiscoveredDev *dev = upsertDevice(
                    eng, addr, static_cast<uint8_t>(addrType & 0x03U), TB376FC_BT_ENG_DEV_TYPE_BLE, nowMs);
                if (!dev) continue;
                if ((evType & 0x0001U) != 0U) dev->connectable = 1U;
                if (txPwr != 127) dev->txPowerDbm = txPwr;
                if (rssi != 127)  dev->rssiDbm    = rssi;
                if (dlen > 0U) parseAdOrEirBytes(dev, adData, dlen);
                maybeLogDevice(eng, dev);
                maybeAutoConnectDev(eng, dev, nowMs);
            }
            return;
        }

        if ((sub == kLeSubConnComplete || sub == kLeSubEnhConnComplete || sub == 0x29U) && subLen >= 11U) {
            const uint8_t status = sp[0];
            if (status != 0x00U) {
                eng->connState  = TB376FC_BT_ENG_CONN_IDLE;
                eng->connHandle = TB376FC_BT_ENG_CONN_HANDLE_NONE;
                return;
            }
            eng->connHandle        = static_cast<uint16_t>(rdLe16(sp + 1U) & 0x0FFFU);
            eng->connIsBle         = 1U;
            eng->connPeerAddrType  = sp[4];
            btCopy(eng->connPeerAddr, sp + 5U, 6U);
            eng->bleScanActiveOnCtrl = 0U;

            Tb376fcBtBondEntry *bond = findBond(eng, eng->connPeerAddr, 1U);
            if (bond) {
                uint8_t encCmd[28];
                wrLe16(encCmd + 0U, eng->connHandle);
                btCopy(encCmd + 2U, bond->rand8, 8U);
                wrLe16(encCmd + 10U, bond->ediv);
                btCopy(encCmd + 12U, bond->key, 16U);
                eng->connState   = TB376FC_BT_ENG_CONN_BLE_WAIT_ENCRYPT;
                eng->connStateMs = nowMs;
                queueHciCmd(eng, kHciOpLeEnableEncryption, encCmd, sizeof(encCmd), nowMs);
            } else {
                sendSmpPairingReq(eng, nowMs);
            }
            return;
        }

        if (sub == kLeSubRemoteConnParamReq && subLen >= 10U) {
            uint8_t rep[14];
            btCopy(rep, sp, 10U); // Handle[2], IntMin[2], IntMax[2], Latency[2], Timeout[2]
            wrLe16(rep + 10U, 0x0000U);
            wrLe16(rep + 12U, 0x0000U);
            queueHciCmd(eng, kHciOpLeConnParamReqReply, rep, sizeof(rep), nowMs);
            return;
        }
    }
}

} // namespace

namespace {

static volatile uint32_t g_btEngExportScanCount    = 0U;
static volatile uint32_t g_btEngExportHidConnected = 0U;

void syncExportCounters(const Tb376fcBtEngine *eng) {
    if (!eng) return;
    g_btEngExportScanCount = eng->devCount;
    g_btEngExportHidConnected =
        (eng->connState == TB376FC_BT_ENG_CONN_BLE_READY ||
         eng->connState == TB376FC_BT_ENG_CONN_CLASSIC_READY) ? 1U : 0U;
}

uint32_t extractUnsignedBits(const uint8_t *buf, size_t len, uint16_t bitOff, uint8_t width) {
    if (!buf || width == 0U || width > 24U) return 0U;
    const size_t endBit = static_cast<size_t>(bitOff) + static_cast<size_t>(width);
    if ((endBit + 7U) / 8U > len) return 0U;
    uint32_t raw = 0U;
    for (uint8_t b = 0U; b < width; ++b) {
        const size_t idx = static_cast<size_t>(bitOff) + b;
        if ((buf[idx >> 3U] & (1U << (idx & 7U))) != 0U) {
            raw |= (1U << b);
        }
    }
    return raw;
}

int32_t extractSignedBits(const uint8_t *buf, size_t len, uint16_t bitOff, uint8_t width) {
    if (width == 0U || width > 24U) return 0;
    uint32_t raw = extractUnsignedBits(buf, len, bitOff, width);
    const uint32_t signBit = 1U << (width - 1U);
    if ((raw & signBit) != 0U) {
        const uint32_t mask = (1U << width) - 1U;
        raw |= ~mask;
    }
    return static_cast<int32_t>(raw);
}

int16_t clampMouse16(int32_t v) {
    if (v < -2047) return -2047;
    if (v >  2047) return  2047;
    return static_cast<int16_t>(v);
}

int8_t clampWheel8(int32_t v) {
    if (v < -127) return -127;
    if (v >  127) return  127;
    return static_cast<int8_t>(v);
}

uint8_t mapConsumerUsageToMask(uint16_t usage) {
    // Strictly map ONLY safe media/search usages; Consumer Menu (0x0040) is NEVER mapped!
    switch (usage) {
    case 0x00E9U: return TB376FC_BT_ENG_MEDIA_VOL_UP;
    case 0x00EAU: return TB376FC_BT_ENG_MEDIA_VOL_DOWN;
    case 0x00E2U: return TB376FC_BT_ENG_MEDIA_MUTE;
    case 0x00CDU:
    case 0x00B0U:
    case 0x00B1U: return TB376FC_BT_ENG_MEDIA_PLAY_PAUSE;
    case 0x00B5U: return TB376FC_BT_ENG_MEDIA_NEXT_TRACK;
    case 0x00B6U: return TB376FC_BT_ENG_MEDIA_PREV_TRACK;
    case 0x0221U: return TB376FC_BT_ENG_MEDIA_SEARCH;
    default:      return 0U;
    }
}

void emitCanonicalKbd(Tb376fcBtEngine *eng, uint8_t mod, const uint8_t keys6[6]) {
    uint8_t rpt[TB376FC_BT_ENG_KBD_REPORT_BYTES];
    rpt[0] = TB376FC_BT_ENG_REPORT_ID_KBD;
    rpt[1] = mod;
    rpt[2] = 0x00U;
    for (unsigned i = 0U; i < 6U; ++i) rpt[3U + i] = keys6 ? keys6[i] : 0U;
    eng->kbdReportsEmitted++;
    if (eng->cb.onKbdReport) eng->cb.onKbdReport(eng->cb.ctx, rpt);
}

void emitCanonicalMouse(Tb376fcBtEngine *eng, uint8_t buttons, int16_t dx, int16_t dy, int8_t wheel, int8_t pan) {
    uint8_t rpt[TB376FC_BT_ENG_MOUSE_REPORT_BYTES];
    rpt[0] = TB376FC_BT_ENG_REPORT_ID_MOUSE;
    rpt[1] = static_cast<uint8_t>(buttons & 0x1FU);
    wrLe16(rpt + 2U, static_cast<uint16_t>(dx));
    wrLe16(rpt + 4U, static_cast<uint16_t>(dy));
    rpt[6] = static_cast<uint8_t>(wheel);
    rpt[7] = static_cast<uint8_t>(pan);
    eng->mouseReportsEmitted++;
    if (eng->cb.onMouseReport) eng->cb.onMouseReport(eng->cb.ctx, rpt);
}

void emitCanonicalConsumer(Tb376fcBtEngine *eng, uint8_t mask) {
    uint8_t rpt[TB376FC_BT_ENG_CONS_REPORT_BYTES];
    rpt[0] = TB376FC_BT_ENG_REPORT_ID_CONSUMER;
    rpt[1] = static_cast<uint8_t>(mask & 0x7FU);
    eng->consReportsEmitted++;
    if (eng->cb.onConsumerReport) eng->cb.onConsumerReport(eng->cb.ctx, rpt);
}

struct RptBitCursor {
    uint8_t  used;
    uint8_t  rptId;
    uint16_t bitOff;
};

uint16_t *findRptBitOff(RptBitCursor *slots, size_t nSlots, uint8_t rptId) {
    for (size_t i = 0U; i < nSlots; ++i) {
        if (slots[i].used && slots[i].rptId == rptId) return &slots[i].bitOff;
    }
    for (size_t i = 0U; i < nSlots; ++i) {
        if (!slots[i].used) {
            slots[i].used   = 1U;
            slots[i].rptId  = rptId;
            slots[i].bitOff = 0U;
            return &slots[i].bitOff;
        }
    }
    return &slots[0].bitOff;
}

const char *skipSpaces(const char *s) {
    while (s && (*s == ' ' || *s == '\t')) ++s;
    return s;
}

bool parseSignedIntToken(const char **ps, int32_t *outVal) {
    const char *s = skipSpaces(*ps);
    if (!s || *s == '\0' || *s == '\n' || *s == '\r') return false;
    bool neg = false;
    if (*s == '-') { neg = true; ++s; }
    else if (*s == '+') { ++s; }

    int base = 10;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16;
        s += 2;
    }
    int64_t acc = 0;
    bool any = false;
    while (*s != '\0' && *s != ' ' && *s != '\t' && *s != '\n' && *s != '\r') {
        const int nib = parseHexNib(*s);
        if (nib < 0 || nib >= base) return false;
        acc = acc * base + nib;
        any = true;
        ++s;
    }
    if (!any) return false;
    *outVal = static_cast<int32_t>(neg ? -acc : acc);
    *ps = s;
    return true;
}

bool appendH4Evt(uint8_t *out, size_t cap, size_t *ioPos, uint8_t evtCode, const uint8_t *params, uint8_t plen) {
    if (*ioPos + 3U + plen > cap) return false;
    out[*ioPos + 0U] = kH4Evt;
    out[*ioPos + 1U] = evtCode;
    out[*ioPos + 2U] = plen;
    if (plen > 0U && params) btCopy(out + *ioPos + 3U, params, plen);
    *ioPos += 3U + plen;
    return true;
}

bool appendCmdComplete(uint8_t *out, size_t cap, size_t *ioPos, uint16_t opcode, uint8_t status, const uint8_t *retExtra, uint8_t extraLen) {
    uint8_t p[252];
    if (4U + extraLen > sizeof(p)) return false;
    p[0] = 0x01U; // Num_HCI_Command_Packets
    wrLe16(p + 1U, opcode);
    p[3] = status;
    if (extraLen > 0U && retExtra) btCopy(p + 4U, retExtra, extraLen);
    return appendH4Evt(out, cap, ioPos, kHciEvtCmdComplete, p, static_cast<uint8_t>(4U + extraLen));
}

} // namespace

extern "C" {

// ===========================================================================
// Public Engine Lifecycle, Event/UART Feed, Tick & TX Drain
// ===========================================================================
void tb376fc_bt_eng_engine_init(
    struct Tb376fcBtEngine *eng,
    const uint8_t localBdAddrLsb[6],
    uint64_t seed,
    const struct Tb376fcBtCallbacks *cb) {
    if (!eng) return;
    btZero(eng, sizeof(*eng));
    if (cb) eng->cb = *cb;
    tb376fc_bt_eng_h4_init(&eng->rxH4);

    static const uint8_t kDefaultBdLsb[6] = { 0xC0U, 0x6FU, 0x37U, 0x00U, 0x00U, 0x02U };
    btCopy(eng->localBdAddr, localBdAddrLsb ? localBdAddrLsb : kDefaultBdLsb, 6U);
    btCopy(eng->localRandAddr, eng->localBdAddr, 6U);
    // Static random address requires two MSBs of MSB byte ([5]) = 0b11 (>= 0xC0)
    eng->localRandAddr[5] = static_cast<uint8_t>((eng->localRandAddr[5] ^ 0x1FU) | 0xC0U);

    eng->prngState            = (seed != 0ULL) ? seed : 0x5442333736464337ULL;
    eng->cmdCredits           = 1U;
    eng->leAclMaxLen          = 251U;
    eng->classicAclMaxLen     = 339U;
    eng->attMtu               = 23U;
    eng->scanEnabledCfg       = 1U;   // Default ON for persistent HCI scanner
    eng->bleScanWindowMs      = 2400U;// 2.4s active BLE window + 3.84s GIAC Classic Inquiry
    eng->classicInquiryLen128 = 3U;
    eng->scanState            = TB376FC_BT_ENG_SCAN_UNINIT;
    eng->connState            = TB376FC_BT_ENG_CONN_IDLE;
    eng->connHandle           = TB376FC_BT_ENG_CONN_HANDLE_NONE;
    syncExportCounters(eng);
}

void tb376fc_bt_eng_start_post_fw_init(struct Tb376fcBtEngine *eng, uint64_t nowMs) {
    if (!eng) return;
    eng->cmdCredits = 1U;
    eng->initDone   = 0U;
    eng->scanState  = TB376FC_BT_ENG_SCAN_INIT_EVT_MASK;
    advanceInitSequence(eng, nowMs);
}

int tb376fc_bt_eng_trigger_scan(struct Tb376fcBtEngine *eng, uint32_t bleWindowMs, uint64_t nowMs) {
    if (!eng) return TB376FC_BT_ENG_ERR_ARG;
    if (bleWindowMs >= 200U && bleWindowMs <= 30000U) {
        eng->bleScanWindowMs = bleWindowMs;
    }
    eng->scanEnabledCfg = 1U;
    if (!eng->initDone) {
        if (eng->scanState == TB376FC_BT_ENG_SCAN_UNINIT) {
            tb376fc_bt_eng_start_post_fw_init(eng, nowMs);
        }
        return TB376FC_BT_ENG_OK;
    }
    if (eng->scanState != TB376FC_BT_ENG_SCAN_IDLE) {
        return TB376FC_BT_ENG_ERR_BUSY;
    }
    sendBleScanParamCmd(eng, nowMs);
    return TB376FC_BT_ENG_OK;
}

int tb376fc_bt_eng_connect_addr(struct Tb376fcBtEngine *eng, const uint8_t addrLsb[6], uint8_t isBle, uint8_t addrType, uint64_t nowMs) {
    if (!eng || !addrLsb || isZeroMac(addrLsb)) return TB376FC_BT_ENG_ERR_ARG;
    if (eng->connState != TB376FC_BT_ENG_CONN_IDLE) return TB376FC_BT_ENG_ERR_BUSY;

    const char *knownName = nullptr;
    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        if (eng->devs[i].valid && btEq(eng->devs[i].bdAddr, addrLsb, 6U)) {
            knownName = eng->devs[i].name;
            break;
        }
    }
    beginConnectTarget(eng, addrLsb, isBle, addrType, knownName, nowMs);
    return TB376FC_BT_ENG_OK;
}

int tb376fc_bt_eng_connect_by_name(struct Tb376fcBtEngine *eng, const char *prefix, uint64_t nowMs) {
    if (!eng || !prefix || prefix[0] == '\0') return TB376FC_BT_ENG_ERR_ARG;
    const size_t plen = btStrLen(prefix);
    btZero(eng->targetNamePrefix, sizeof(eng->targetNamePrefix));
    btCopy(eng->targetNamePrefix, prefix, (plen < sizeof(eng->targetNamePrefix) - 1U) ? plen : (sizeof(eng->targetNamePrefix) - 1U));

    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        Tb376fcBtDiscoveredDev &d = eng->devs[i];
        if (d.valid && d.name[0] != '\0' && btStartsWithCaseInsensitive(d.name, eng->targetNamePrefix)) {
            if (eng->connState != TB376FC_BT_ENG_CONN_IDLE) return TB376FC_BT_ENG_ERR_BUSY;
            const uint8_t useBle = ((d.transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) != 0U) ? 1U : 0U;
            beginConnectTarget(eng, d.bdAddr, useBle, d.addrType, d.name, nowMs);
            return TB376FC_BT_ENG_OK;
        }
    }
    // Not yet discovered -> trigger an immediate scan so maybeAutoConnectDev picks it up!
    if (eng->initDone && eng->scanState == TB376FC_BT_ENG_SCAN_IDLE) {
        sendBleScanParamCmd(eng, nowMs);
    }
    return TB376FC_BT_ENG_ERR_NOT_FOUND;
}

int tb376fc_bt_eng_disconnect(struct Tb376fcBtEngine *eng, uint64_t nowMs) {
    if (!eng) return TB376FC_BT_ENG_ERR_ARG;
    if (eng->connHandle == TB376FC_BT_ENG_CONN_HANDLE_NONE) {
        eng->connState = TB376FC_BT_ENG_CONN_IDLE;
        syncExportCounters(eng);
        return TB376FC_BT_ENG_OK;
    }
    uint8_t p[3];
    wrLe16(p, eng->connHandle);
    p[2] = 0x13U; // Remote User Terminated Connection
    queueHciCmd(eng, kHciOpDisconnect, p, sizeof(p), nowMs);
    return TB376FC_BT_ENG_OK;
}

void tb376fc_bt_eng_feed_uart_rx(struct Tb376fcBtEngine *eng, const uint8_t *bytes, size_t len, uint64_t nowMs) {
    if (!eng || !bytes || len == 0U) return;
    Tb376fcBtEngH4Packet pkt;
    for (size_t z = 0U; z < sizeof(pkt); ++z) {
        reinterpret_cast<uint8_t *>(&pkt)[z] = 0U;
    }
    for (size_t i = 0U; i < len; ++i) {
        const int rc = tb376fc_bt_eng_h4_feed_byte(&eng->rxH4, bytes[i], &pkt);
        if (rc == 1) {
            if (pkt.type == kH4Evt) {
                handleHciEvent(eng, pkt.wire, pkt.wireLen, nowMs);
            } else if (pkt.type == kH4Acl) {
                handleAclPacket(eng, pkt.wire, pkt.wireLen, nowMs);
            }
        }
    }
    syncExportCounters(eng);
}

void tb376fc_bt_eng_tick(struct Tb376fcBtEngine *eng, uint64_t nowMs) {
    if (!eng) return;

    // Failsafe HCI command credit recovery if controller swallowed a command >1500 ms.
    // Re-arm pendingCmdSentMs whenever cmdCredits == 0 && pendingCmdSentMs == 0
    // (e.g. when a pipelined command was popped after an earlier command's CC cleared it).
    if (eng->cmdCredits == 0U) {
        if (eng->pendingCmdSentMs == 0ULL) {
            eng->pendingCmdSentMs = (nowMs != 0ULL) ? nowMs : 1ULL;
        } else if (nowMs > eng->pendingCmdSentMs && (nowMs - eng->pendingCmdSentMs) >= 1500ULL) {
            eng->cmdCredits       = 1U;
            eng->pendingCmdSentMs = 0ULL;
        }
    }

    // BLE Active Scan window completion -> disable BLE scan & transition to Classic GIAC Inquiry
    if (eng->scanState == TB376FC_BT_ENG_SCAN_BLE_ACTIVE &&
        nowMs >= eng->stateEnteredMs &&
        (nowMs - eng->stateEnteredMs) >= static_cast<uint64_t>(eng->bleScanWindowMs)) {
        eng->scanState = TB376FC_BT_ENG_SCAN_BLE_DISABLE;
        sendBleScanEnableCmd(eng, false, nowMs);
    }

    // Classic Inquiry timeout failsafe ((N * 1280 ms) + 2500 ms)
    if (eng->scanState == TB376FC_BT_ENG_SCAN_CLASSIC_WAIT &&
        nowMs >= eng->stateEnteredMs) {
        const uint64_t maxInqMs = static_cast<uint64_t>(eng->classicInquiryLen128) * 1300ULL + 2500ULL;
        if ((nowMs - eng->stateEnteredMs) >= maxInqMs) {
            queueHciCmd(eng, kHciOpInquiryCancel, nullptr, 0U, nowMs);
            finishScanCycle(eng, nowMs);
        }
    }

    // Remote Name Request timeout failsafe (2500 ms per device)
    if (eng->scanState == TB376FC_BT_ENG_SCAN_CLASSIC_RNR &&
        nowMs >= eng->stateEnteredMs && (nowMs - eng->stateEnteredMs) >= 2500ULL) {
        if (!maybeRequestNextClassicRnr(eng, nowMs)) {
            finishScanCycle(eng, nowMs);
        }
    }

    // BLE SMP pairing response timeout -> proceed to unencrypted GATT discovery if peer stayed silent
    if (eng->connState == TB376FC_BT_ENG_CONN_BLE_SMP_PAIRING &&
        nowMs >= eng->connStateMs && (nowMs - eng->connStateMs) >= 3000ULL) {
        startBleGattDiscovery(eng, nowMs);
    }

    syncExportCounters(eng);
}

bool tb376fc_bt_eng_pop_tx(struct Tb376fcBtEngine *eng, uint8_t *outWire, size_t cap, uint16_t *outLen) {
    if (!eng || !outWire || !outLen || eng->txCount == 0U) return false;
    const Tb376fcBtTxFrame &front = eng->txQueue[eng->txHead];
    if (front.len == 0U || front.len > cap) return false;
    if (front.wire[0] == kH4Cmd) {
        if (eng->cmdCredits == 0U) return false;
        eng->cmdCredits--;
        eng->pendingCmdOpcode = rdLe16(front.wire + 1U);
    }
    *outLen = front.len;
    btCopy(outWire, front.wire, front.len);
    eng->txHead = static_cast<uint8_t>((eng->txHead + 1U) % TB376FC_BT_ENG_MAX_TX_QUEUE);
    eng->txCount--;
    return true;
}

bool tb376fc_bt_eng_is_busy(const struct Tb376fcBtEngine *eng) {
    if (!eng) return false;
    if (eng->txCount > 0U) return true;
    if (eng->scanState != TB376FC_BT_ENG_SCAN_UNINIT && eng->scanState != TB376FC_BT_ENG_SCAN_IDLE) return true;
    if (eng->connState != TB376FC_BT_ENG_CONN_IDLE) return true;
    return false;
}

// ===========================================================================
// Remote Report Map Parser & Universal HID Report Translator
// ===========================================================================
void tb376fc_bt_eng_parse_report_map(const uint8_t *mapBytes, size_t mapLen, struct Tb376fcBtHidLayout *outLayout) {
    if (!outLayout) return;
    btZero(outLayout, sizeof(*outLayout));
    if (!mapBytes || mapLen < 6U) return;

    RptBitCursor cursors[12];
    btZero(cursors, sizeof(cursors));

    uint32_t usagePage   = 0U;
    uint32_t reportSize  = 0U;
    uint32_t reportCount = 0U;
    uint8_t  reportId    = 0U;
    uint32_t appUsagePage = 0U;
    uint32_t appUsage     = 0U;
    int32_t  collDepth    = 0;

    uint32_t localUsages[16];
    uint8_t  localUsageCount = 0U;
    uint32_t usageMin = 0U, usageMax = 0U;
    bool     hasUsageRange = false;

    size_t i = 0U;
    while (i < mapLen) {
        const uint8_t prefix = mapBytes[i++];
        if (prefix == 0xFEU) { // Long item skip
            if (i + 2U > mapLen) break;
            const uint8_t dsz = mapBytes[i];
            i += 2U + dsz;
            continue;
        }
        const uint8_t szCode = prefix & 0x03U;
        const size_t  dlen   = (szCode == 3U) ? 4U : static_cast<size_t>(szCode);
        if (i + dlen > mapLen) break;
        uint32_t val = 0U;
        for (size_t k = 0U; k < dlen; ++k) {
            val |= (static_cast<uint32_t>(mapBytes[i + k]) << (8U * k));
        }
        i += dlen;

        const uint8_t tagType = static_cast<uint8_t>(prefix & 0xFCU);
        switch (tagType) {
        case 0x04U: // Usage Page (Global)
            usagePage = val;
            break;
        case 0x74U: // Report Size (Global)
            reportSize = val;
            break;
        case 0x94U: // Report Count (Global)
            reportCount = val;
            break;
        case 0x84U: // Report ID (Global)
            reportId = static_cast<uint8_t>(val & 0xFFU);
            outLayout->usesReportIds = 1U;
            break;
        case 0x08U: // Usage (Local)
            if (localUsageCount < 16U) localUsages[localUsageCount++] = val;
            break;
        case 0x18U: // Usage Minimum (Local)
            usageMin = val;
            hasUsageRange = true;
            break;
        case 0x28U: // Usage Maximum (Local)
            usageMax = val;
            hasUsageRange = true;
            break;
        case 0xA0U: { // Collection (Main)
            if (collDepth == 0) {
                appUsagePage = usagePage;
                appUsage     = (localUsageCount > 0U) ? localUsages[0] : usageMin;
            }
            ++collDepth;
            localUsageCount = 0U;
            hasUsageRange   = false;
            break;
        }
        case 0xC0U: // End Collection (Main)
            if (collDepth > 0) --collDepth;
            if (collDepth == 0) { appUsagePage = 0U; appUsage = 0U; }
            localUsageCount = 0U;
            hasUsageRange   = false;
            break;
        case 0x80U: { // Input (Main)
            uint16_t *pBitOff = findRptBitOff(cursors, 12U, reportId);
            const uint16_t startBit = *pBitOff;
            const uint64_t totalBits64 = static_cast<uint64_t>(reportSize) * static_cast<uint64_t>(reportCount);
            const bool isConst = ((val & 0x01U) != 0U);
            const bool isVar   = ((val & 0x02U) != 0U);
            const bool fieldSane = (reportCount <= 256U && reportSize <= 32U && totalBits64 <= 4096ULL);

            if (!isConst && totalBits64 > 0ULL && fieldSane) {
                const uint32_t totalBits = static_cast<uint32_t>(totalBits64);
                if (usagePage == 0x07U || (appUsagePage == 0x01U && appUsage == 0x06U && usagePage == 0x07U)) {
                    outLayout->kbdPresent    = 1U;
                    outLayout->kbdReportId   = reportId;
                    outLayout->parsedFromMap = 1U;
                } else if (appUsagePage == 0x0CU && appUsage == 0x01U) {
                    outLayout->consPresent   = 1U;
                    outLayout->consReportId  = reportId;
                    outLayout->consIsArray16 = (!isVar && reportSize >= 12U) ? 1U : 0U;
                    outLayout->parsedFromMap = 1U;
                } else if (appUsagePage == 0x01U && (appUsage == 0x02U || appUsage == 0x01U)) {
                    Tb376fcBtMouseFieldSpec &m = outLayout->mouse;
                    if (!m.present || m.reportId == reportId) {
                        m.present  = 1U;
                        m.reportId = reportId;
                        outLayout->parsedFromMap = 1U;
                        if (usagePage == 0x09U && m.buttonBits == 0U) {
                            m.buttonBitOff = startBit;
                            m.buttonBits   = static_cast<uint8_t>((totalBits > 8U) ? 8U : totalBits);
                        } else if (usagePage == 0x01U) {
                            for (uint32_t idx = 0U; idx < reportCount; ++idx) {
                                uint32_t u = 0U;
                                if (idx < localUsageCount) u = localUsages[idx];
                                else if (hasUsageRange && usageMin <= usageMax && idx <= (usageMax - usageMin)) u = usageMin + idx;
                                else if (localUsageCount > 0U) u = localUsages[localUsageCount - 1U];
                                const uint16_t fOff = static_cast<uint16_t>(startBit + idx * reportSize);
                                if (u == 0x30U) {
                                    m.xyBits = static_cast<uint8_t>(reportSize);
                                    m.xBitOff = fOff;
                                } else if (u == 0x31U) {
                                    m.xyBits = static_cast<uint8_t>(reportSize);
                                    m.yBitOff = fOff;
                                } else if (u == 0x38U) {
                                    m.wheelBits   = static_cast<uint8_t>(reportSize);
                                    m.wheelBitOff = fOff;
                                }
                            }
                        } else if (usagePage == 0x0CU) {
                            for (uint32_t idx = 0U; idx < reportCount; ++idx) {
                                const uint32_t u = (idx < localUsageCount) ? localUsages[idx] : 0U;
                                if (u == 0x0238U) {
                                    m.panBits   = static_cast<uint8_t>(reportSize);
                                    m.panBitOff = static_cast<uint16_t>(startBit + idx * reportSize);
                                }
                            }
                        }
                    }
                }
            }
            if (totalBits64 <= 4096ULL && static_cast<uint32_t>(startBit) + static_cast<uint32_t>(totalBits64) <= 4096U) {
                *pBitOff = static_cast<uint16_t>(startBit + static_cast<uint32_t>(totalBits64));
            } else {
                *pBitOff = 4096U;
            }
            localUsageCount = 0U;
            hasUsageRange   = false;
            break;
        }
        case 0x90U: // Output (Main)
        case 0xB0U: // Feature (Main)
            localUsageCount = 0U;
            hasUsageRange   = false;
            break;
        default:
            break;
        }
    }
}

int tb376fc_bt_eng_translate_hid_input(
    struct Tb376fcBtEngine *eng,
    uint16_t charUuid16,
    uint8_t explicitReportId,
    const uint8_t *data,
    size_t len) {
    if (!eng || !data || len == 0U) return TB376FC_BT_ENG_ERR_ARG;

    // 1. BLE Boot Keyboard Input (0x2A22)
    if (charUuid16 == kUuidBootKbdInput) {
        if (len < 8U) return TB376FC_BT_ENG_ERR_PROTO;
        emitCanonicalKbd(eng, data[0], data + 2U);
        return TB376FC_BT_ENG_OK;
    }

    // 2. BLE Boot Mouse Input (0x2A33)
    if (charUuid16 == kUuidBootMouseInput) {
        if (len < 3U) return TB376FC_BT_ENG_ERR_PROTO;
        const int8_t dx8    = static_cast<int8_t>(data[1]);
        const int8_t dy8    = static_cast<int8_t>(data[2]);
        const int8_t wheel8 = (len >= 4U) ? static_cast<int8_t>(data[3]) : 0;
        emitCanonicalMouse(eng, data[0], dx8, dy8, wheel8, 0);
        return TB376FC_BT_ENG_OK;
    }

    // Determine effective Report ID & payload slice
    uint8_t rptId = explicitReportId;
    const uint8_t *pay = data;
    size_t payLen = len;

    if (rptId == 0U && charUuid16 != kUuidReportChar) {
        // Classic HIDP (0xA1) or composite stream with leading Report ID byte
        if (eng->hidLayout.usesReportIds && len >= 2U) {
            rptId  = data[0];
            pay    = data + 1U;
            payLen = len - 1U;
        } else if (!eng->hidLayout.parsedFromMap && len >= 2U &&
                   ((data[0] == 0x01U && len == 9U) ||
                    (data[0] == 0x02U && (len >= 4U && len <= 8U)) ||
                    (data[0] == 0x03U && (len == 2U || len == 3U)))) {
            rptId  = data[0];
            pay    = data + 1U;
            payLen = len - 1U;
        }
    } else if (rptId == 0U && charUuid16 == kUuidReportChar && eng->hidLayout.usesReportIds && len >= 2U) {
        // Defensive strip if a peripheral redundantly prefixed Report ID inside 0x2A4D
        if ((eng->hidLayout.kbdPresent && eng->hidLayout.kbdReportId != 0U && data[0] == eng->hidLayout.kbdReportId) ||
            (eng->hidLayout.mouse.present && eng->hidLayout.mouse.reportId != 0U && data[0] == eng->hidLayout.mouse.reportId) ||
            (eng->hidLayout.consPresent && eng->hidLayout.consReportId != 0U && data[0] == eng->hidLayout.consReportId)) {
            rptId  = data[0];
            pay    = data + 1U;
            payLen = len - 1U;
        }
    }

    // 3. Parsed Report Map Mouse (handles 8-bit, 12-bit Logitech/MS, and 16-bit BLE mice!)
    const Tb376fcBtMouseFieldSpec &ms = eng->hidLayout.mouse;
    if (eng->hidLayout.parsedFromMap && ms.present && ms.xyBits >= 8U && rptId == ms.reportId) {
        const uint8_t  btns  = (ms.buttonBits > 0U)
                               ? static_cast<uint8_t>(extractUnsignedBits(pay, payLen, ms.buttonBitOff, ms.buttonBits))
                               : 0U;
        const int16_t  dx    = clampMouse16(extractSignedBits(pay, payLen, ms.xBitOff, ms.xyBits));
        const int16_t  dy    = clampMouse16(extractSignedBits(pay, payLen, ms.yBitOff, ms.xyBits));
        const int8_t   wheel = (ms.wheelBits > 0U)
                               ? clampWheel8(extractSignedBits(pay, payLen, ms.wheelBitOff, ms.wheelBits))
                               : 0;
        const int8_t   pan   = (ms.panBits > 0U)
                               ? clampWheel8(extractSignedBits(pay, payLen, ms.panBitOff, ms.panBits))
                               : 0;
        emitCanonicalMouse(eng, btns, dx, dy, wheel, pan);
        return TB376FC_BT_ENG_OK;
    }

    // 4. Parsed Report Map Keyboard (6KRO standard or 7-byte compact [mod, k0..k5], with or without Report ID)
    if (eng->hidLayout.parsedFromMap && eng->hidLayout.kbdPresent && rptId == eng->hidLayout.kbdReportId) {
        if (payLen >= 8U) {
            emitCanonicalKbd(eng, pay[0], pay + 2U);
            return TB376FC_BT_ENG_OK;
        }
        if (payLen == 7U) {
            emitCanonicalKbd(eng, pay[0], pay + 1U);
            return TB376FC_BT_ENG_OK;
        }
    }

    // 5. Parsed Report Map Consumer Control (16-bit usage code array or bitmap; 0x0C/0x40 rejected!)
    if ((eng->hidLayout.parsedFromMap && eng->hidLayout.consPresent && rptId == eng->hidLayout.consReportId) ||
        rptId == TB376FC_BT_ENG_REPORT_ID_CONSUMER) {
        uint8_t mask = 0U;
        if ((eng->hidLayout.parsedFromMap && eng->hidLayout.consIsArray16 && payLen >= 2U) ||
            (!eng->hidLayout.parsedFromMap && payLen >= 2U)) {
            for (size_t k = 0U; k + 2U <= payLen; k += 2U) {
                mask = static_cast<uint8_t>(mask | mapConsumerUsageToMask(rdLe16(pay + k)));
            }
        } else if (payLen >= 1U) {
            mask = static_cast<uint8_t>(pay[0] & 0x7FU);
        }
        emitCanonicalConsumer(eng, mask);
        return TB376FC_BT_ENG_OK;
    }

    // 6. Heuristic Fallback for Unmapped / Classic HID Reports
    if (rptId == TB376FC_BT_ENG_REPORT_ID_KBD || (rptId == 0U && payLen == 8U)) {
        if (payLen >= 8U) {
            emitCanonicalKbd(eng, pay[0], pay + 2U);
            return TB376FC_BT_ENG_OK;
        }
    }
    if (rptId == TB376FC_BT_ENG_REPORT_ID_MOUSE || (rptId == 0U && payLen >= 3U && payLen <= 7U)) {
        if (payLen == 7U) {
            // Canonical 16-bit X/Y + Wheel + Pan ([btn, dxLo, dxHi, dyLo, dyHi, wheel, pan])
            const int16_t dx = clampMouse16(static_cast<int16_t>(rdLe16(pay + 1U)));
            const int16_t dy = clampMouse16(static_cast<int16_t>(rdLe16(pay + 3U)));
            emitCanonicalMouse(eng, pay[0], dx, dy, static_cast<int8_t>(pay[5]), static_cast<int8_t>(pay[6]));
            return TB376FC_BT_ENG_OK;
        }
        if (payLen >= 3U) {
            const int8_t dx    = static_cast<int8_t>(pay[1]);
            const int8_t dy    = static_cast<int8_t>(pay[2]);
            const int8_t wheel = (payLen >= 4U) ? static_cast<int8_t>(pay[3]) : 0;
            const int8_t pan   = (payLen >= 5U) ? static_cast<int8_t>(pay[4]) : 0;
            emitCanonicalMouse(eng, pay[0], dx, dy, wheel, pan);
            return TB376FC_BT_ENG_OK;
        }
    }
    return TB376FC_BT_ENG_ERR_PROTO;
}

// ===========================================================================
// JSON Telemetry & Live Runtime Control Command Handler
// ===========================================================================
int tb376fc_bt_eng_format_status_json(const struct Tb376fcBtEngine *eng, char *outBuf, size_t cap) {
    if (!eng || !outBuf || cap < 32U) return TB376FC_BT_ENG_ERR_ARG;
    StrBuilder sb{};
    sb.init(outBuf, cap);
    sb.puts("{\"local_bd_addr\":\"");
    sb.putMacMsb(eng->localBdAddr, true);
    sb.puts("\",\"init_done\":");
    sb.putU64(eng->initDone);
    sb.puts(",\"ext_scan\":");
    sb.putU64(eng->useExtScan);
    sb.puts(",\"scan_state\":");
    sb.putU64(eng->scanState);
    sb.puts(",\"scan_cycles\":");
    sb.putU64(eng->scanCyclesCompleted);
    sb.puts(",\"dev_count\":");
    sb.putU64(eng->devCount);
    sb.puts(",\"conn_state\":");
    sb.putU64(eng->connState);
    sb.puts(",\"conn_handle\":");
    sb.putU64(eng->connHandle);
    sb.puts(",\"conn_encrypted\":");
    sb.putU64(eng->connEncrypted);
    sb.puts(",\"conn_peer\":\"");
    if (eng->connState != TB376FC_BT_ENG_CONN_IDLE) sb.putMacMsb(eng->connPeerAddr, true);
    sb.puts("\",\"kbd_reports\":");
    sb.putU64(eng->kbdReportsEmitted);
    sb.puts(",\"mouse_reports\":");
    sb.putU64(eng->mouseReportsEmitted);
    sb.puts(",\"cons_reports\":");
    sb.putU64(eng->consReportsEmitted);
    sb.puts(",\"devices\":[");
    for (uint32_t i = 0U; i < eng->devCount; ++i) {
        const Tb376fcBtDiscoveredDev &d = eng->devs[i];
        if (i > 0U) sb.putc(',');
        sb.puts("{\"idx\":");
        sb.putU64(d.devIndex);
        sb.puts(",\"addr\":\"");
        sb.putMacMsb(d.bdAddr, true);
        sb.puts("\",\"type\":\"");
        sb.puts(transportLabel(d.transportMask));
        sb.puts("\",\"rssi\":");
        sb.putI32(d.rssiDbm);
        sb.puts(",\"hid\":");
        sb.putU64(d.isHid);
        sb.puts(",\"hogp\":");
        sb.putU64(d.hasHogp1812);
        sb.puts(",\"name\":\"");
        sb.putJsonEscaped(d.name);
        sb.puts("\"}");
    }
    sb.puts("]}\n");
    return static_cast<int>(sb.pos);
}

int tb376fc_bt_eng_handle_control_cmd(
    struct Tb376fcBtEngine *eng,
    const char *cmdLine,
    uint64_t nowMs,
    char *replyBuf,
    size_t replyCap,
    uint32_t *outSelftestReq) {
    if (!eng || !cmdLine || !replyBuf || replyCap < 16U) return TB376FC_BT_ENG_ERR_ARG;
    if (outSelftestReq) *outSelftestReq = 0U;
    const char *s = skipSpaces(cmdLine);

    if (btStartsWithCaseInsensitive(s, "STATUS") || btStartsWithCaseInsensitive(s, "SCAN_JSON")) {
        return tb376fc_bt_eng_format_status_json(eng, replyBuf, replyCap);
    }

    StrBuilder sb{};
    sb.init(replyBuf, replyCap);

    if (btStartsWithCaseInsensitive(s, "SCAN")) {
        const char *rest = s + 4U;
        int32_t winMs = 0;
        (void)parseSignedIntToken(&rest, &winMs);
        const int rc = tb376fc_bt_eng_trigger_scan(eng, (winMs > 0) ? static_cast<uint32_t>(winMs) : 0U, nowMs);
        sb.puts(rc == TB376FC_BT_ENG_OK ? "OK SCAN_TRIGGERED\n" : "ERR SCAN_BUSY\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "CONNECT_NAME")) {
        const char *arg = skipSpaces(s + 12U);
        char prefix[32];
        size_t k = 0U;
        while (arg[k] != '\0' && arg[k] != '\n' && arg[k] != '\r' && k + 1U < sizeof(prefix)) {
            prefix[k] = arg[k];
            ++k;
        }
        prefix[k] = '\0';
        const int rc = tb376fc_bt_eng_connect_by_name(eng, prefix, nowMs);
        sb.puts(rc == TB376FC_BT_ENG_OK ? "OK CONNECTING_BY_NAME\n" : "OK QUEUED_NAME_TARGET\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "CONNECT")) {
        const char *arg = skipSpaces(s + 7U);
        uint8_t macLsb[6];
        if (!tb376fc_bt_eng_parse_mac_str(arg, macLsb)) {
            sb.puts("ERR BAD_MAC\n");
            return static_cast<int>(sb.pos);
        }
        while (*arg != '\0' && *arg != ' ' && *arg != '\t') ++arg;
        arg = skipSpaces(arg);
        uint8_t isBle = 1U;
        uint8_t addrType = 0U;
        if (btStartsWithCaseInsensitive(arg, "CLASSIC")) {
            isBle = 0U;
            arg = skipSpaces(arg + 7U);
        } else if (btStartsWithCaseInsensitive(arg, "BLE")) {
            isBle = 1U;
            arg = skipSpaces(arg + 3U);
        } else {
            for (uint32_t i = 0U; i < eng->devCount; ++i) {
                if (eng->devs[i].valid && btEq(eng->devs[i].bdAddr, macLsb, 6U)) {
                    isBle = ((eng->devs[i].transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) != 0U) ? 1U : 0U;
                    addrType = eng->devs[i].addrType;
                    break;
                }
            }
        }
        int32_t explicitType = -1;
        if (parseSignedIntToken(&arg, &explicitType) && explicitType >= 0 && explicitType <= 3) {
            addrType = static_cast<uint8_t>(explicitType);
        }
        eng->hasTargetMac = 1U;
        btCopy(eng->targetMac, macLsb, 6U);
        const int rc = tb376fc_bt_eng_connect_addr(eng, macLsb, isBle, addrType, nowMs);
        sb.puts(rc == TB376FC_BT_ENG_OK ? "OK CONNECTING\n" : "ERR CONNECT_BUSY\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "DISCONNECT")) {
        tb376fc_bt_eng_disconnect(eng, nowMs);
        sb.puts("OK DISCONNECTING\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "AUTOCONNECT")) {
        const char *arg = s + 11U;
        int32_t v = 1;
        (void)parseSignedIntToken(&arg, &v);
        eng->autoConnectHid = (v != 0) ? 1U : 0U;
        sb.puts(eng->autoConnectHid ? "OK AUTOCONNECT=1\n" : "OK AUTOCONNECT=0\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "SELFTEST")) {
        if (outSelftestReq) *outSelftestReq = 1U;
        sb.puts("OK SELFTEST_QUEUED\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "INJECT_KEY")) {
        const char *arg = s + 10U;
        int32_t mod = 0, key = 0;
        if (!parseSignedIntToken(&arg, &mod) || !parseSignedIntToken(&arg, &key)) {
            sb.puts("ERR USAGE: INJECT_KEY <mod> <hid_usage>\n");
            return static_cast<int>(sb.pos);
        }
        uint8_t keysDown[6] = { static_cast<uint8_t>(key & 0xFFU), 0U, 0U, 0U, 0U, 0U };
        uint8_t keysUp[6]   = { 0U, 0U, 0U, 0U, 0U, 0U };
        emitCanonicalKbd(eng, static_cast<uint8_t>(mod & 0xFFU), keysDown);
        emitCanonicalKbd(eng, 0U, keysUp);
        sb.puts("OK KEY_INJECTED\n");
        return static_cast<int>(sb.pos);
    }

    if (btStartsWithCaseInsensitive(s, "INJECT_MOUSE")) {
        const char *arg = s + 12U;
        int32_t btn = 0, dx = 0, dy = 0, wheel = 0, pan = 0;
        if (!parseSignedIntToken(&arg, &btn) || !parseSignedIntToken(&arg, &dx) || !parseSignedIntToken(&arg, &dy)) {
            sb.puts("ERR USAGE: INJECT_MOUSE <btn> <dx> <dy> [wheel] [pan]\n");
            return static_cast<int>(sb.pos);
        }
        (void)parseSignedIntToken(&arg, &wheel);
        (void)parseSignedIntToken(&arg, &pan);
        emitCanonicalMouse(eng, static_cast<uint8_t>(btn & 0x1FU), clampMouse16(dx), clampMouse16(dy),
                           clampWheel8(wheel), clampWheel8(pan));
        sb.puts("OK MOUSE_INJECTED\n");
        return static_cast<int>(sb.pos);
    }

    sb.puts("ERR UNKNOWN_CMD (use STATUS|SCAN|CONNECT|CONNECT_NAME|DISCONNECT|AUTOCONNECT|SELFTEST|INJECT_KEY|INJECT_MOUSE)\n");
    return static_cast<int>(sb.pos);
}

// ===========================================================================
// Shadow Virtual HCI Responder for Stock 24A446 bluetoothd (mode=2)
// ===========================================================================
size_t tb376fc_bt_eng_shadow_hci_handle_cmd(
    const struct Tb376fcBtEngine *eng,
    const uint8_t *h4Cmd,
    size_t cmdLen,
    uint8_t *outH4Evts,
    size_t outCap) {
    if (!eng || !h4Cmd || cmdLen < 4U || h4Cmd[0] != kH4Cmd || !outH4Evts || outCap < 16U) {
        return 0U;
    }
    const uint16_t op   = rdLe16(h4Cmd + 1U);
    const uint8_t  plen = h4Cmd[3];
    const uint8_t *p    = (cmdLen >= 4U + plen) ? (h4Cmd + 4U) : nullptr;
    size_t pos = 0U;

    // 1. Absorb all Vendor-Specific OGF 0x3F (0xFC00..0xFFFF) commands that stock Broadcom bluetoothd probes!
    if ((op >> 10U) == 0x3FU) {
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, nullptr, 0U);
        return pos;
    }

    switch (op) {
    case kHciOpReadBdAddr:
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, eng->localBdAddr, 6U);
        break;
    case kHciOpReadLocalVer: {
        // HCI 5.4 (0x0D), Rev 0x0001, LMP 5.4 (0x0D), Qualcomm 0x001D, Subv 0x3602
        const uint8_t ver[8] = { 0x0DU, 0x01U, 0x00U, 0x0DU, 0x1DU, 0x00U, 0x02U, 0x36U };
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, ver, sizeof(ver));
        break;
    }
    case kHciOpReadLocalFeatures: {
        const uint8_t feat[8] = { 0xFFU, 0xFEU, 0x8FU, 0xFEU, 0xD8U, 0x3FU, 0x5BU, 0x87U };
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, feat, sizeof(feat));
        break;
    }
    case kHciOpReadLocalCommands: {
        uint8_t cmds[64];
        btZero(cmds, sizeof(cmds));
        for (unsigned i = 0U; i < 42U; ++i) cmds[i] = 0xFFU;
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, cmds, sizeof(cmds));
        break;
    }
    case kHciOpReadLocalName: {
        uint8_t nameBuf[248];
        btZero(nameBuf, sizeof(nameBuf));
        const char *nm = "iPad (TB376FC Orne)";
        btCopy(nameBuf, nm, btStrLen(nm));
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, nameBuf, sizeof(nameBuf));
        break;
    }
    case kHciOpReadBufferSize: {
        const uint8_t bs[7] = { 0x53U, 0x01U, 0x40U, 0x08U, 0x00U, 0x08U, 0x00U };
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, bs, sizeof(bs));
        break;
    }
    case kHciOpLeReadBufferSize: {
        const uint8_t lbs[3] = { 0xFBU, 0x00U, 0x08U };
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, lbs, sizeof(lbs));
        break;
    }
    case kHciOpLeReadLocalFeatures: {
        const uint8_t lf[8] = { 0xFFU, 0x1FU, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, lf, sizeof(lf));
        break;
    }
    case kHciOpLeReadFilterListSize: {
        const uint8_t fls = 32U;
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, &fls, 1U);
        break;
    }
    case kHciOpLeSetScanEnable:
    case kHciOpLeSetExtScanEnable: {
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, nullptr, 0U);
        const bool en = (p && plen >= 1U && p[0] != 0U);
        if (en) {
            // Replay cached discovered BLE devices as LE_Advertising_Report (0x02) meta events
            for (uint32_t i = 0U; i < eng->devCount; ++i) {
                const Tb376fcBtDiscoveredDev &d = eng->devs[i];
                if (!d.valid || (d.transportMask & TB376FC_BT_ENG_DEV_TYPE_BLE) == 0U) continue;
                uint8_t ad[48];
                uint8_t adLen = 0U;
                ad[adLen++] = 0x02U; ad[adLen++] = 0x01U; ad[adLen++] = 0x06U; // Flags
                if (d.hasHogp1812) {
                    ad[adLen++] = 0x03U; ad[adLen++] = 0x03U; ad[adLen++] = 0x12U; ad[adLen++] = 0x18U;
                }
                const size_t nlen = btStrLen(d.name);
                if (nlen > 0U && adLen + 2U + nlen <= sizeof(ad)) {
                    ad[adLen++] = static_cast<uint8_t>(1U + nlen);
                    ad[adLen++] = 0x09U;
                    btCopy(ad + adLen, d.name, nlen);
                    adLen = static_cast<uint8_t>(adLen + nlen);
                }
                uint8_t meta[64];
                meta[0] = kLeSubAdvReport;
                meta[1] = 0x01U; // Num_Reports
                meta[2] = d.connectable ? 0x00U : 0x03U;
                meta[3] = static_cast<uint8_t>(d.addrType & 0x01U);
                btCopy(meta + 4U, d.bdAddr, 6U);
                meta[10] = adLen;
                btCopy(meta + 11U, ad, adLen);
                meta[11U + adLen] = static_cast<uint8_t>(d.rssiDbm);
                if (!appendH4Evt(outH4Evts, outCap, &pos, kHciEvtLeMeta, meta, static_cast<uint8_t>(12U + adLen))) break;
            }
        }
        break;
    }
    case kHciOpInquiry: {
        const uint8_t cs[4] = { 0x00U, 0x01U, static_cast<uint8_t>(op & 0xFFU), static_cast<uint8_t>(op >> 8U) };
        appendH4Evt(outH4Evts, outCap, &pos, kHciEvtCmdStatus, cs, sizeof(cs));
        for (uint32_t i = 0U; i < eng->devCount; ++i) {
            const Tb376fcBtDiscoveredDev &d = eng->devs[i];
            if (!d.valid || (d.transportMask & TB376FC_BT_ENG_DEV_TYPE_CLASSIC) == 0U) continue;
            uint8_t rssiRec[15];
            rssiRec[0] = 0x01U;
            btCopy(rssiRec + 1U, d.bdAddr, 6U);
            rssiRec[7] = 0x01U;
            rssiRec[8] = 0x00U;
            rssiRec[9]  = static_cast<uint8_t>(d.classOfDevice & 0xFFU);
            rssiRec[10] = static_cast<uint8_t>((d.classOfDevice >> 8U) & 0xFFU);
            rssiRec[11] = static_cast<uint8_t>((d.classOfDevice >> 16U) & 0xFFU);
            rssiRec[12] = 0x00U;
            rssiRec[13] = 0x00U;
            rssiRec[14] = static_cast<uint8_t>(d.rssiDbm);
            if (!appendH4Evt(outH4Evts, outCap, &pos, kHciEvtInquiryResultRssi, rssiRec, sizeof(rssiRec))) break;
        }
        const uint8_t done = 0x00U;
        appendH4Evt(outH4Evts, outCap, &pos, kHciEvtInquiryComplete, &done, 1U);
        break;
    }
    default:
        appendCmdComplete(outH4Evts, outCap, &pos, op, 0x00U, nullptr, 0U);
        break;
    }
    return pos;
}

uint32_t tb376fc_bt_eng_get_scan_count(void) {
    return g_btEngExportScanCount;
}

uint32_t tb376fc_bt_eng_get_hid_connected(void) {
    return g_btEngExportHidConnected;
}

} // extern "C"
