/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef TB376FC_NT36536_PROTOCOL_H
#define TB376FC_NT36536_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SPI bus & framing constants (NT36536 cascade, TB376FC QUPv3_1 SE4). */
#define TB376FC_NT36536_SPI_MODE 0u
#define TB376FC_NT36536_SPI_MAX_HZ 9600000u
#define TB376FC_NT36536_CS_SETUP_NS 300u
#define TB376FC_NT36536_CS_HOLD_NS 300u
#define TB376FC_NT36536_TRANSFER_LEN 15360u
#define TB376FC_NT36536_SPI_BUF_LEN 15362u
#define TB376FC_NT36536_RBUF_LEN 6144u
#define TB376FC_NT36536_STACK_CHUNK_LEN 4096u
#define TB376FC_NT36536_STACK_FALLBACK_LEN 128u
#define TB376FC_NT36536_XDATA_PAGE_SIZE 128u
#define TB376FC_NT36536_SPI_RETRY_COUNT 5u

#define TB376FC_NT36536_CMD_SET_PAGE 0xFFu
#define TB376FC_NT36536_WRITE_MASK 0x80u
#define TB376FC_NT36536_OFFSET_MASK 0x7Fu

/* Hardware control & NT36536 cascade memory map registers. */
#define TB376FC_NT36536_ENG_RST_ADDR 0x7FFF80u
#define TB376FC_NT36536_CHIP_VER_TRIM_ADDR 0x1FB104u
#define TB376FC_NT36536_ENB_CASC_REG 0x1FB12Cu
#define TB376FC_NT36536_ENB_CASC_MASK 0x01u
#define TB376FC_NT36536_SWRST_SIF_ADDR 0x1FB43Eu
#define TB376FC_NT36536_BOOT_RDY_ADDR 0x1FB50Du
#define TB376FC_NT36536_BLD_DES_ADDR 0x1FB514u
#define TB376FC_NT36536_BLD_LENGTH_ADDR 0x1FB518u
#define TB376FC_NT36536_DMA_CRC_EN_ADDR 0x1FB51Bu
#define TB376FC_NT36536_BLD_ILM_DLM_CRC_ADDR 0x1FB532u
#define TB376FC_NT36536_DMA_CRC_FLAG_ADDR 0x1FB534u
#define TB376FC_NT36536_BLD_SPE_PUPS_ADDR 0x1FB535u
#define TB376FC_NT36536_ACI_ERR_CLR_ADDR 0x1FB605u
#define TB376FC_NT36536_SPI_DMA_TX_INFO 0x1FC814u
#define TB376FC_NT36536_TX_AUTO_COPY_EN 0x1FC825u
#define TB376FC_NT36536_ILM_DES_ADDR 0x1FCC30u
#define TB376FC_NT36536_ILM_LENGTH_ADDR 0x1FCC34u
#define TB376FC_NT36536_G_ILM_CHECKSUM_ADDR 0x1FCC38u
#define TB376FC_NT36536_DLM_DES_ADDR 0x1FCC40u
#define TB376FC_NT36536_DLM_LENGTH_ADDR 0x1FCC44u
#define TB376FC_NT36536_G_DLM_CHECKSUM_ADDR 0x1FCC48u
#define TB376FC_NT36536_R_ILM_CHECKSUM_ADDR 0x1FCC7Cu
#define TB376FC_NT36536_R_DLM_CHECKSUM_ADDR 0x1FCC80u

/* Event buffer & sub-map. */
#define TB376FC_NT36536_EVENT_BUF_ADDR 0x130900u
#define TB376FC_NT36536_EVENT_MAP_HOST_CMD 0x50u
#define TB376FC_NT36536_EVENT_MAP_HANDSHAKING 0x51u
#define TB376FC_NT36536_EVENT_MAP_RESET_COMPLETE 0x60u
#define TB376FC_NT36536_EVENT_MAP_FWINFO 0x78u
#define TB376FC_NT36536_EVENT_MAP_PROJECTID 0x9Au

#define TB376FC_NT36536_EVENT_PACKET_LEN 108u
#define TB376FC_NT36536_EVENT_BUF_BYTES 109u
#define TB376FC_NT36536_MAX_FINGERS 10u

/* Reset, bootloader & handshake constants. */
#define TB376FC_NT36536_ENG_RST_VAL 0x5Au
#define TB376FC_NT36536_SWRST_BLD_VAL 0x69u
#define TB376FC_NT36536_SWRST_SW_VAL 0x55u
#define TB376FC_NT36536_SWRST_IDLE_VAL 0xAAu
#define TB376FC_NT36536_AUTO_COPY_START_VAL 0x56u
#define TB376FC_NT36536_BOOT_RDY_VAL 0x01u
#define TB376FC_NT36536_FW_CRC_ENABLE_VAL 0xAEu

#define TB376FC_NT36536_RESET_STATE_INIT 0xA0u
#define TB376FC_NT36536_RESET_STATE_REK 0xA1u
#define TB376FC_NT36536_RESET_STATE_REK_FINISH 0xA2u
#define TB376FC_NT36536_RESET_STATE_NORMAL_MIN 0xA3u
#define TB376FC_NT36536_RESET_STATE_MAX 0xAFu

#define TB376FC_NT36536_AUTO_COPY_POLL_MAX 200u
#define TB376FC_NT36536_AUTO_COPY_POLL_US 1000u
#define TB376FC_NT36536_RESET_POLL_MAX 20u
#define TB376FC_NT36536_RESET_POLL_US 10000u

/* Firmware image layout constants. */
#define TB376FC_NT36536_FW_HEADER_SIZE 256u
#define TB376FC_NT36536_FW_H1_OFFSET 0x0000u
#define TB376FC_NT36536_FW_H2_OFFSET 0x0100u
#define TB376FC_NT36536_FW_H3A_OFFSET 0x0200u
#define TB376FC_NT36536_FW_H3A_SIZE 0x20u
#define TB376FC_NT36536_FW_H3B_OFFSET 0x0220u
#define TB376FC_NT36536_FW_H3B_SIZE 0x30u
#define TB376FC_NT36536_FW_MIN_SIZE 0x2000u
#define TB376FC_NT36536_FW_INFO_TAIL_OFF 4096u
#define TB376FC_NT36536_FW_FLAG_CASCADE_H2 0x02u

/* Raw touch coordinate & TB376FC safe GOP viewport constants. */
#define TB376FC_NT36536_RAW_MAX_X 21900u
#define TB376FC_NT36536_RAW_MAX_Y 35040u
#define TB376FC_NT36536_PANEL_SHORT_PX 2190u
#define TB376FC_NT36536_PANEL_LONG_PX 3504u
#define TB376FC_NT36536_DISP_RDUMP_TOP_ROWS 600u
#define TB376FC_NT36536_VIEWPORT_WIDTH 3504u
#define TB376FC_NT36536_VIEWPORT_HEIGHT 1590u

typedef enum Tb376fcNt36536Status {
    TB376FC_NT36536_OK = 0,
    TB376FC_NT36536_ERR_PARAM = -1,
    TB376FC_NT36536_ERR_IO = -2,
    TB376FC_NT36536_ERR_BAD_MAGIC = -3,
    TB376FC_NT36536_ERR_BAD_VERSION = -4,
    TB376FC_NT36536_ERR_BAD_CRC = -5,
    TB376FC_NT36536_ERR_BAD_HEADER = -6,
    TB376FC_NT36536_ERR_CHIP_ID = -7,
    TB376FC_NT36536_ERR_NOT_CASCADE = -8,
    TB376FC_NT36536_ERR_AUTO_COPY_TIMEOUT = -9,
    TB376FC_NT36536_ERR_RESET_TIMEOUT = -10,
    TB376FC_NT36536_ERR_FW_VER_MISMATCH = -11,
    TB376FC_NT36536_ERR_BAD_CHECKSUM = -12
} Tb376fcNt36536Status;

typedef struct Tb376fcNt36536Bus {
    void *ctx;
    int (*xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len);
    void (*delayUs)(void *ctx, uint32_t us);
    uint8_t *scratchBuf;
    size_t scratchBufSize;
    uint16_t maxChunk;
    uint8_t pageValid;
    uint32_t cachedPage;
} Tb376fcNt36536Bus;

typedef struct Tb376fcNt36536FwInfo {
    uint8_t fwVer;
    uint8_t fwVerInv;
    uint8_t xNum;
    uint8_t yNum;
    uint8_t maxTouchNum;
    uint8_t flags;
    uint8_t cascadeHeaderPresent;
    uint8_t ovlySecNum;
    uint8_t spiDmaDivCnt;

    uint32_t ilmBinOffset;
    uint32_t ilmSramAddr;
    uint32_t ilmSizeReg;
    uint32_t ilmLen;

    uint32_t dlmBinOffset;
    uint32_t dlmSramAddr;
    uint32_t dlmSizeReg;
    uint32_t dlmLen;

    uint32_t header1BinOffset;
    uint32_t header1SramAddr;
    uint32_t header1SizeReg;
    uint32_t header1Len;

    uint32_t header2BinOffset;
    uint32_t header2SramAddr;
    uint32_t header2SizeReg;
    uint32_t header2Len;

    uint32_t goldenIlmCrc;
    uint32_t goldenDlmCrc;
    uint32_t calcIlmCrc;
    uint32_t calcDlmCrc;

    uint32_t h1Crc;
    uint32_t h2Crc;
    uint32_t h3aCrc;
    uint32_t h3bCrc;

    const uint8_t *ilmData;
    const uint8_t *dlmData;
    const uint8_t *header1Data;
    const uint8_t *header2Data;
    size_t totalSize;
} Tb376fcNt36536FwInfo;

typedef struct Tb376fcNt36536Diag {
    uint8_t chipId[6];
    uint8_t enbCascRaw;
    uint8_t isCascade;
    uint8_t resetState;
    uint8_t fwVer;
    uint8_t fwVerInv;
    uint8_t xNum;
    uint8_t yNum;
    uint16_t nvtPid;
    uint8_t bldCrcStatus[2];
    uint32_t autoCopyPolls;
    uint32_t resetPolls;
    uint32_t ilmBytesWritten;
    uint32_t dlmBytesWritten;
    uint32_t headerBytesWritten;
    uint32_t readIlmCrc;
    uint32_t readDlmCrc;
} Tb376fcNt36536Diag;

typedef struct Tb376fcNt36536ViewportConfig {
    uint16_t rawMaxX;
    uint16_t rawMaxY;
    uint16_t panelShortPx;
    uint16_t panelLongPx;
    uint16_t viewportWidth;
    uint16_t viewportHeight;
    uint16_t topOffset;
    bool swapXY;
    bool invertDispX;
    bool invertDispY;
} Tb376fcNt36536ViewportConfig;

typedef enum Tb376fcNt36536PacketType {
    TB376FC_NT36536_PKT_NORMAL = 0,
    TB376FC_NT36536_PKT_IDLE = 1,
    TB376FC_NT36536_PKT_ESD_RESET = 2,
    TB376FC_NT36536_PKT_HOSTDL_REQ = 3
} Tb376fcNt36536PacketType;

typedef struct Tb376fcNt36536Finger {
    uint8_t id;          /* 1..10 */
    uint8_t slot;        /* 0..9 */
    uint8_t status;      /* 1 or 2 */
    uint8_t touchMajor;  /* 1..255 */
    uint8_t pressure;    /* 1 while active */
    bool inViewport;
    uint16_t rawX;       /* 0..21900 */
    uint16_t rawY;       /* 0..35040 */
    uint16_t dispX;      /* 0..3503 */
    uint16_t dispY;      /* 0..2189 */
    uint16_t viewportX;  /* 0..3503 */
    uint16_t viewportY;  /* 0..1589 */
} Tb376fcNt36536Finger;

typedef struct Tb376fcNt36536Pen {
    bool active;
    uint8_t toolType;    /* 0x01 pen, 0x02 rubber */
    uint8_t buttons;     /* bit0=stylus, bit1=stylus2 */
    uint8_t touchInfo;
    uint8_t battery;
    int8_t tiltX;
    int8_t tiltY;
    bool inViewport;
    uint16_t rawX;
    uint16_t rawY;
    uint16_t pressure;
    uint16_t distance;
    uint16_t viewportX;
    uint16_t viewportY;
} Tb376fcNt36536Pen;

typedef struct Tb376fcNt36536EventFrame {
    Tb376fcNt36536PacketType packetType;
    uint8_t checksum;
    uint8_t fingerCount;
    Tb376fcNt36536Finger fingers[TB376FC_NT36536_MAX_FINGERS];
    Tb376fcNt36536Pen pen;
} Tb376fcNt36536EventFrame;

static inline uint16_t tb376fcNt36536ReadLe16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint16_t tb376fcNt36536ReadBe16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t tb376fcNt36536ReadLe32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void tb376fcNt36536WriteLe24(uint8_t *p, uint32_t val) {
    p[0] = (uint8_t)(val & 0xFFu);
    p[1] = (uint8_t)((val >> 8) & 0xFFu);
    p[2] = (uint8_t)((val >> 16) & 0xFFu);
}

static inline void tb376fcNt36536WriteLe32(uint8_t *p, uint32_t val) {
    p[0] = (uint8_t)(val & 0xFFu);
    p[1] = (uint8_t)((val >> 8) & 0xFFu);
    p[2] = (uint8_t)((val >> 16) & 0xFFu);
    p[3] = (uint8_t)((val >> 24) & 0xFFu);
}

static inline void tb376fcNt36536InvalidatePage(Tb376fcNt36536Bus *bus) {
    if (bus != NULL) {
        bus->pageValid = 0u;
        bus->cachedPage = 0u;
    }
}

static inline int tb376fcNt36536BusXferRetry(Tb376fcNt36536Bus *bus,
                                             const uint8_t *tx,
                                             uint8_t *rx,
                                             size_t len) {
    if (bus == NULL || bus->xfer == NULL || tx == NULL || len == 0u) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    for (unsigned attempt = 0u; attempt < TB376FC_NT36536_SPI_RETRY_COUNT; ++attempt) {
        if (bus->xfer(bus->ctx, tx, rx, len) == 0) {
            return TB376FC_NT36536_OK;
        }
    }
    return TB376FC_NT36536_ERR_IO;
}

static inline int tb376fcNt36536SetPage(Tb376fcNt36536Bus *bus, uint32_t addr) {
    if (bus == NULL || bus->xfer == NULL) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    uint32_t page = addr >> 7;
    if (bus->pageValid != 0u && bus->cachedPage == page) {
        return TB376FC_NT36536_OK;
    }
    uint8_t tx[3];
    tx[0] = TB376FC_NT36536_CMD_SET_PAGE;
    tx[1] = (uint8_t)((addr >> 15) & 0xFFu);
    tx[2] = (uint8_t)((addr >> 7) & 0xFFu);
    int rc = tb376fcNt36536BusXferRetry(bus, tx, NULL, sizeof(tx));
    if (rc != TB376FC_NT36536_OK) {
        bus->pageValid = 0u;
        return rc;
    }
    bus->pageValid = 1u;
    bus->cachedPage = page;
    return TB376FC_NT36536_OK;
}

static inline size_t tb376fcNt36536EffectiveChunkCap(const Tb376fcNt36536Bus *bus) {
    size_t cap = TB376FC_NT36536_STACK_FALLBACK_LEN;
    if (bus->scratchBuf != NULL && bus->scratchBufSize >= 2u) {
        cap = bus->scratchBufSize - 1u;
    }
    if (cap > TB376FC_NT36536_TRANSFER_LEN) {
        cap = TB376FC_NT36536_TRANSFER_LEN;
    }
    if (bus->maxChunk != 0u && (size_t)bus->maxChunk < cap) {
        cap = (size_t)bus->maxChunk;
    }
    return cap;
}

static inline int tb376fcNt36536WriteBytes(Tb376fcNt36536Bus *bus,
                                           uint32_t addr,
                                           const uint8_t *data,
                                           size_t len) {
    if (bus == NULL || bus->xfer == NULL || (data == NULL && len > 0u)) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    if (len == 0u) {
        return TB376FC_NT36536_OK;
    }

    size_t chunkCap = tb376fcNt36536EffectiveChunkCap(bus);
    uint8_t stackBuf[TB376FC_NT36536_STACK_FALLBACK_LEN + 1u];
    uint8_t *tx = stackBuf;
    if (bus->scratchBuf != NULL && bus->scratchBufSize >= 2u) {
        tx = bus->scratchBuf;
    }

    size_t offset = 0u;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > chunkCap) {
            chunk = chunkCap;
        }
        uint32_t curAddr = addr + (uint32_t)offset;
        int rc = tb376fcNt36536SetPage(bus, curAddr);
        if (rc != TB376FC_NT36536_OK) {
            return rc;
        }
        tx[0] = (uint8_t)((curAddr & TB376FC_NT36536_OFFSET_MASK) | TB376FC_NT36536_WRITE_MASK);
        memcpy(tx + 1, data + offset, chunk);
        rc = tb376fcNt36536BusXferRetry(bus, tx, NULL, chunk + 1u);
        if (rc != TB376FC_NT36536_OK) {
            return rc;
        }
        /* Multi-byte writes may cross 128-byte XDATA pages in SRAM; force re-sync if > 1 page. */
        if (((curAddr & TB376FC_NT36536_OFFSET_MASK) + chunk) > TB376FC_NT36536_XDATA_PAGE_SIZE) {
            bus->pageValid = 0u;
        }
        offset += chunk;
    }
    return TB376FC_NT36536_OK;
}

static inline int tb376fcNt36536ReadBytes(Tb376fcNt36536Bus *bus,
                                          uint32_t addr,
                                          uint8_t *out,
                                          size_t len) {
    if (bus == NULL || bus->xfer == NULL || (out == NULL && len > 0u)) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    if (len == 0u) {
        return TB376FC_NT36536_OK;
    }

    /* 1 addr byte + 1 dummy byte (0x00) + payload */
    uint8_t stackTx[256u + 2u];
    uint8_t stackRx[256u + 2u];
    size_t chunkCap = sizeof(stackTx) - 2u;

    size_t offset = 0u;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > chunkCap) {
            chunk = chunkCap;
        }
        uint32_t curAddr = addr + (uint32_t)offset;
        int rc = tb376fcNt36536SetPage(bus, curAddr);
        if (rc != TB376FC_NT36536_OK) {
            return rc;
        }
        memset(stackTx, 0, chunk + 2u);
        stackTx[0] = (uint8_t)(curAddr & TB376FC_NT36536_OFFSET_MASK);
        stackTx[1] = 0x00u; /* 1 dummy byte */
        rc = tb376fcNt36536BusXferRetry(bus, stackTx, stackRx, chunk + 2u);
        if (rc != TB376FC_NT36536_OK) {
            return rc;
        }
        memcpy(out + offset, stackRx + 2u, chunk);
        if (((curAddr & TB376FC_NT36536_OFFSET_MASK) + chunk) > TB376FC_NT36536_XDATA_PAGE_SIZE) {
            bus->pageValid = 0u;
        }
        offset += chunk;
    }
    return TB376FC_NT36536_OK;
}

static inline int tb376fcNt36536WriteReg8(Tb376fcNt36536Bus *bus, uint32_t addr, uint8_t val) {
    return tb376fcNt36536WriteBytes(bus, addr, &val, 1u);
}

static inline int tb376fcNt36536ReadReg8(Tb376fcNt36536Bus *bus, uint32_t addr, uint8_t *out) {
    return tb376fcNt36536ReadBytes(bus, addr, out, 1u);
}

static inline int tb376fcNt36536ReadEventPacket(Tb376fcNt36536Bus *bus,
                                                uint8_t *buf,
                                                size_t bufLen) {
    if (bus == NULL || buf == NULL || bufLen < TB376FC_NT36536_EVENT_BUF_BYTES) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    buf[0] = 0x00u;
    return tb376fcNt36536ReadBytes(bus,
                                  TB376FC_NT36536_EVENT_BUF_ADDR,
                                  buf + 1u,
                                  TB376FC_NT36536_EVENT_PACKET_LEN);
}

static inline uint32_t tb376fcNt36536Crc32Mpeg2(const uint8_t *data, size_t len) {
    if (data == NULL && len > 0u) {
        return 0u;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0u; i < len; i += 4u) {
        for (int j = 3; j >= 0; --j) {
            uint8_t b = ((i + (size_t)j) < len) ? data[i + (size_t)j] : 0u;
            crc ^= ((uint32_t)b) << 24;
            for (int bit = 0; bit < 8; ++bit) {
                if ((crc & 0x80000000u) != 0u) {
                    crc = (crc << 1) ^ 0x04C11DB7u;
                } else {
                    crc <<= 1;
                }
            }
        }
    }
    return crc;
}

static inline int tb376fcNt36536ParseFirmware(const uint8_t *bin,
                                              size_t len,
                                              Tb376fcNt36536FwInfo *out) {
    if (bin == NULL || out == NULL || len < TB376FC_NT36536_FW_MIN_SIZE) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    memset(out, 0, sizeof(*out));
    out->totalSize = len;

    /* Tail magic "NVT" at last 3 bytes of firmware payload. */
    if (bin[len - 3u] != 'N' || bin[len - 2u] != 'V' || bin[len - 1u] != 'T') {
        return TB376FC_NT36536_ERR_BAD_MAGIC;
    }

    /* Firmware info block at (fw_need_write_size - 4096). */
    size_t infoOff = len - TB376FC_NT36536_FW_INFO_TAIL_OFF;
    if (infoOff < (TB376FC_NT36536_FW_H3B_OFFSET + TB376FC_NT36536_FW_H3B_SIZE)) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }
    uint8_t fwVer = bin[infoOff + 0u];
    uint8_t fwVerInv = bin[infoOff + 1u];
    if ((uint8_t)(fwVer + fwVerInv) != 0xFFu) {
        return TB376FC_NT36536_ERR_BAD_VERSION;
    }
    out->fwVer = fwVer;
    out->fwVerInv = fwVerInv;
    out->xNum = bin[infoOff + 2u];
    out->yNum = bin[infoOff + 3u];
    out->maxTouchNum = bin[infoOff + 9u];

    /* Primary 256-byte header (h1 @ 0x0000..0x00FF, CRC @ +0xFC). */
    const uint8_t *h1 = bin + TB376FC_NT36536_FW_H1_OFFSET;
    uint32_t h1ExpectedCrc = tb376fcNt36536ReadLe32(h1 + 0xFCu);
    uint32_t h1CalcCrc = tb376fcNt36536Crc32Mpeg2(h1, 0xFCu);
    if (h1CalcCrc != h1ExpectedCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }
    out->h1Crc = h1CalcCrc;

    out->ilmBinOffset = tb376fcNt36536ReadLe32(h1 + 0x00u);
    out->ilmSramAddr = tb376fcNt36536ReadLe32(h1 + 0x04u);
    out->ilmSizeReg = tb376fcNt36536ReadLe32(h1 + 0x08u);
    out->dlmBinOffset = tb376fcNt36536ReadLe32(h1 + 0x0Cu);
    out->dlmSramAddr = tb376fcNt36536ReadLe32(h1 + 0x10u);
    out->dlmSizeReg = tb376fcNt36536ReadLe32(h1 + 0x14u);
    out->goldenIlmCrc = tb376fcNt36536ReadLe32(h1 + 0x18u);
    out->goldenDlmCrc = tb376fcNt36536ReadLe32(h1 + 0x1Cu);
    out->flags = h1[0x20u];
    out->cascadeHeaderPresent = (uint8_t)(((out->flags & TB376FC_NT36536_FW_FLAG_CASCADE_H2) != 0u) ? 1u : 0u);
    out->ovlySecNum = h1[0x28u];
    out->spiDmaDivCnt = h1[0x29u];

    if (out->cascadeHeaderPresent == 0u) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }
    if (out->ilmSizeReg == UINT32_MAX || out->dlmSizeReg == UINT32_MAX) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }
    out->ilmLen = out->ilmSizeReg + 1u;
    out->dlmLen = out->dlmSizeReg + 1u;

    /* Cascade 2nd-IC 256-byte header (h2 @ 0x0100..0x01FF, CRC @ +0xFC). */
    const uint8_t *h2 = bin + TB376FC_NT36536_FW_H2_OFFSET;
    uint32_t h2ExpectedCrc = tb376fcNt36536ReadLe32(h2 + 0xFCu);
    uint32_t h2CalcCrc = tb376fcNt36536Crc32Mpeg2(h2, 0xFCu);
    if (h2CalcCrc != h2ExpectedCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }
    out->h2Crc = h2CalcCrc;

    if (tb376fcNt36536ReadLe32(h2 + 0x00u) != out->ilmBinOffset ||
        tb376fcNt36536ReadLe32(h2 + 0x04u) != out->ilmSramAddr ||
        tb376fcNt36536ReadLe32(h2 + 0x08u) != out->ilmSizeReg ||
        tb376fcNt36536ReadLe32(h2 + 0x0Cu) != out->dlmBinOffset ||
        tb376fcNt36536ReadLe32(h2 + 0x10u) != out->dlmSramAddr ||
        tb376fcNt36536ReadLe32(h2 + 0x14u) != out->dlmSizeReg ||
        tb376fcNt36536ReadLe32(h2 + 0x18u) != out->goldenIlmCrc ||
        tb376fcNt36536ReadLe32(h2 + 0x1Cu) != out->goldenDlmCrc) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }

    /* Parse Header 1 (h1+0xF0) & Header 2 (h2+0xF0) SRAM partitions (nvt_bin_header_parser). */
    out->header1SramAddr = tb376fcNt36536ReadLe32(h1 + 0xF0u);
    out->header1SizeReg = tb376fcNt36536ReadLe32(h1 + 0xF4u);
    out->header1BinOffset = tb376fcNt36536ReadLe32(h1 + 0xF8u);
    if (out->header1SizeReg != 0u) {
        if (out->header1SizeReg == UINT32_MAX) {
            return TB376FC_NT36536_ERR_BAD_HEADER;
        }
        out->header1Len = out->header1SizeReg + 1u;
        if (out->header1BinOffset > infoOff || (size_t)out->header1Len > (infoOff - (size_t)out->header1BinOffset)) {
            return TB376FC_NT36536_ERR_BAD_HEADER;
        }
        out->header1Data = bin + out->header1BinOffset;
    }

    out->header2SramAddr = tb376fcNt36536ReadLe32(h2 + 0xF0u);
    out->header2SizeReg = tb376fcNt36536ReadLe32(h2 + 0xF4u);
    out->header2BinOffset = tb376fcNt36536ReadLe32(h2 + 0xF8u);
    if (out->header2SizeReg != 0u) {
        if (out->header2SizeReg == UINT32_MAX) {
            return TB376FC_NT36536_ERR_BAD_HEADER;
        }
        out->header2Len = out->header2SizeReg + 1u;
        if (out->header2BinOffset > infoOff || (size_t)out->header2Len > (infoOff - (size_t)out->header2BinOffset)) {
            return TB376FC_NT36536_ERR_BAD_HEADER;
        }
        out->header2Data = bin + out->header2BinOffset;
    }

    /* Additional metadata blocks h3a (0x0200..0x021F) and h3b (0x0220..0x024F). */
    const uint8_t *h3a = bin + TB376FC_NT36536_FW_H3A_OFFSET;
    uint32_t h3aExpectedCrc = tb376fcNt36536ReadLe32(h3a + 0x1Cu);
    uint32_t h3aCalcCrc = tb376fcNt36536Crc32Mpeg2(h3a, 0x1Cu);
    if (h3aCalcCrc != h3aExpectedCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }
    out->h3aCrc = h3aCalcCrc;

    const uint8_t *h3b = bin + TB376FC_NT36536_FW_H3B_OFFSET;
    uint32_t h3bExpectedCrc = tb376fcNt36536ReadLe32(h3b + 0x2Cu);
    uint32_t h3bCalcCrc = tb376fcNt36536Crc32Mpeg2(h3b, 0x2Cu);
    if (h3bCalcCrc != h3bExpectedCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }
    out->h3bCrc = h3bCalcCrc;

    /* Bounds checks for ILM and DLM payloads (overflow-safe). */
    size_t payloadStart = TB376FC_NT36536_FW_H3B_OFFSET + TB376FC_NT36536_FW_H3B_SIZE;
    if (out->ilmBinOffset < payloadStart || out->ilmBinOffset > infoOff ||
        out->ilmLen == 0u || (size_t)out->ilmLen > (infoOff - (size_t)out->ilmBinOffset)) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }
    if (out->dlmBinOffset < payloadStart || out->dlmBinOffset > infoOff ||
        out->dlmLen == 0u || (size_t)out->dlmLen > (infoOff - (size_t)out->dlmBinOffset)) {
        return TB376FC_NT36536_ERR_BAD_HEADER;
    }

    out->ilmData = bin + out->ilmBinOffset;
    out->dlmData = bin + out->dlmBinOffset;

    out->calcIlmCrc = tb376fcNt36536Crc32Mpeg2(out->ilmData, out->ilmLen);
    if (out->calcIlmCrc != out->goldenIlmCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }
    out->calcDlmCrc = tb376fcNt36536Crc32Mpeg2(out->dlmData, out->dlmLen);
    if (out->calcDlmCrc != out->goldenDlmCrc) {
        return TB376FC_NT36536_ERR_BAD_CRC;
    }

    return TB376FC_NT36536_OK;
}

static inline bool tb376fcNt36536MatchChipTrimId(const uint8_t id[6]) {
    /* NT36536 trim_id_table entries [1], [2], [3]: id[3..5] == {0x23, 0x65, 0x03}. */
    if (id[3] != 0x23u || id[4] != 0x65u || id[5] != 0x03u) {
        return false;
    }
    if (id[0] == 0x14u) {
        return true;
    }
    if (id[0] == 0x15u) {
        return true;
    }
    return false;
}

static inline void tb376fcNt36536DelayUs(Tb376fcNt36536Bus *bus, uint32_t us) {
    if (bus != NULL && bus->delayUs != NULL && us > 0u) {
        bus->delayUs(bus->ctx, us);
    }
}

static inline int tb376fcNt36536EngReset(Tb376fcNt36536Bus *bus) {
    int rc = tb376fcNt36536WriteReg8(bus,
                                     TB376FC_NT36536_ENG_RST_ADDR,
                                     TB376FC_NT36536_ENG_RST_VAL);
    tb376fcNt36536InvalidatePage(bus);
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }
    tb376fcNt36536DelayUs(bus, 1000u);
    return TB376FC_NT36536_OK;
}

static inline int tb376fcNt36536BootloaderReset(Tb376fcNt36536Bus *bus) {
    int rc = tb376fcNt36536WriteReg8(bus,
                                     TB376FC_NT36536_SWRST_SIF_ADDR,
                                     TB376FC_NT36536_SWRST_BLD_VAL);
    tb376fcNt36536InvalidatePage(bus);
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }
    tb376fcNt36536DelayUs(bus, 5000u);
    return TB376FC_NT36536_OK;
}

static inline int tb376fcNt36536SetBldCrcBank(Tb376fcNt36536Bus *bus,
                                               uint32_t desAddr,
                                               uint32_t sramAddr,
                                               uint32_t lenAddr,
                                               uint32_t sizeReg,
                                               uint32_t crcAddr,
                                               uint32_t goldenCrc) {
    uint8_t buf3[3];
    uint8_t buf4[4];

    tb376fcNt36536WriteLe24(buf3, sramAddr);
    int rc = tb376fcNt36536WriteBytes(bus, desAddr, buf3, sizeof(buf3));
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }

    tb376fcNt36536WriteLe24(buf3, sizeReg);
    rc = tb376fcNt36536WriteBytes(bus, lenAddr, buf3, sizeof(buf3));
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }

    tb376fcNt36536WriteLe32(buf4, goldenCrc);
    return tb376fcNt36536WriteBytes(bus, crcAddr, buf4, sizeof(buf4));
}

static inline int tb376fcNt36536FwCrcEnable(Tb376fcNt36536Bus *bus) {
    int rc = tb376fcNt36536SetPage(bus, TB376FC_NT36536_EVENT_BUF_ADDR);
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }

    static const uint8_t clearReset[6] = {0u, 0u, 0u, 0u, 0u, 0u};
    rc = tb376fcNt36536WriteBytes(bus,
                                  TB376FC_NT36536_EVENT_BUF_ADDR + TB376FC_NT36536_EVENT_MAP_RESET_COMPLETE,
                                  clearReset,
                                  sizeof(clearReset));
    if (rc != TB376FC_NT36536_OK) {
        return rc;
    }

    static const uint8_t crcEnableCmd[2] = {TB376FC_NT36536_FW_CRC_ENABLE_VAL, 0x00u};
    return tb376fcNt36536WriteBytes(bus,
                                  TB376FC_NT36536_EVENT_BUF_ADDR + TB376FC_NT36536_EVENT_MAP_HOST_CMD,
                                  crcEnableCmd,
                                  sizeof(crcEnableCmd));
}

static inline int tb376fcNt36536BringupAndDownload(Tb376fcNt36536Bus *bus,
                                                    const Tb376fcNt36536FwInfo *fw,
                                                    Tb376fcNt36536Diag *diag) {
    if (bus == NULL || bus->xfer == NULL || fw == NULL ||
        fw->ilmData == NULL || fw->dlmData == NULL ||
        fw->ilmLen == 0u || fw->dlmLen == 0u) {
        return TB376FC_NT36536_ERR_PARAM;
    }

    Tb376fcNt36536Diag localDiag;
    memset(&localDiag, 0, sizeof(localDiag));
    bool autoCopyDone = false;
    bool resetDone = false;
    bool chipIdMatched = false;
    tb376fcNt36536InvalidatePage(bus);

    /* 1. SPI engineering reset (0x5A -> 0x7FFF80, 1 ms + 10 ms settle matching nvt_ts_probe). */
    int rc = tb376fcNt36536EngReset(bus);
    if (rc != TB376FC_NT36536_OK) {
        goto done;
    }
    tb376fcNt36536DelayUs(bus, 10000u);

    /* 2. Bootloader reset & 6-byte chip_ver_trim_addr (0x1FB104) read (up to 3 tries, matching nvt_ts_check_chip_ver_trim_loop). */
    static const uint8_t zeros6[6] = {0u, 0u, 0u, 0u, 0u, 0u};
    for (uint32_t attempt = 0u; attempt < 3u; ++attempt) {
        rc = tb376fcNt36536BootloaderReset(bus);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        rc = tb376fcNt36536WriteBytes(bus, TB376FC_NT36536_CHIP_VER_TRIM_ADDR, zeros6, sizeof(zeros6));
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        rc = tb376fcNt36536ReadBytes(bus,
                                     TB376FC_NT36536_CHIP_VER_TRIM_ADDR,
                                     localDiag.chipId,
                                     sizeof(localDiag.chipId));
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        if (tb376fcNt36536MatchChipTrimId(localDiag.chipId)) {
            chipIdMatched = true;
            break;
        }
        tb376fcNt36536DelayUs(bus, 10000u);
    }
    if (!chipIdMatched) {
        rc = TB376FC_NT36536_ERR_CHIP_ID;
        goto done;
    }

    /* 3. Read & verify ENB_CASC_REG (0x1FB12C): bit 0 == 0 selects NT36536 cascade memory map. */
    rc = tb376fcNt36536ReadReg8(bus, TB376FC_NT36536_ENB_CASC_REG, &localDiag.enbCascRaw);
    if (rc != TB376FC_NT36536_OK) {
        goto done;
    }
    localDiag.isCascade = (uint8_t)(((localDiag.enbCascRaw & TB376FC_NT36536_ENB_CASC_MASK) == 0u) ? 1u : 0u);
    if (localDiag.isCascade == 0u) {
        rc = TB376FC_NT36536_ERR_NOT_CASCADE;
        goto done;
    }

    /* 4. HW-CRC cascade SRAM download sequence (up to 2 attempts, matching nvt_update_firmware). */
    for (uint32_t dlAttempt = 0u; dlAttempt < 2u; ++dlAttempt) {
        autoCopyDone = false;
        resetDone = false;

        rc = tb376fcNt36536BootloaderReset(bus);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }

        rc = tb376fcNt36536SetBldCrcBank(bus,
                                         TB376FC_NT36536_ILM_DES_ADDR,
                                         fw->ilmSramAddr,
                                         TB376FC_NT36536_ILM_LENGTH_ADDR,
                                         fw->ilmSizeReg,
                                         TB376FC_NT36536_G_ILM_CHECKSUM_ADDR,
                                         fw->goldenIlmCrc);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }

        rc = tb376fcNt36536SetBldCrcBank(bus,
                                         TB376FC_NT36536_DLM_DES_ADDR,
                                         fw->dlmSramAddr,
                                         TB376FC_NT36536_DLM_LENGTH_ADDR,
                                         fw->dlmSizeReg,
                                         TB376FC_NT36536_G_DLM_CHECKSUM_ADDR,
                                         fw->goldenDlmCrc);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }

        /* nvt_tx_auto_copy_mode(): 0x56 -> 0x1FC825. */
        rc = tb376fcNt36536WriteReg8(bus,
                                     TB376FC_NT36536_TX_AUTO_COPY_EN,
                                     TB376FC_NT36536_AUTO_COPY_START_VAL);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }

        /* nvt_write_firmware(): chunked writes <= 15,360 B for ILM, DLM, Header 1 & Header 2. */
        rc = tb376fcNt36536WriteBytes(bus, fw->ilmSramAddr, fw->ilmData, fw->ilmLen);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        localDiag.ilmBytesWritten = fw->ilmLen;

        rc = tb376fcNt36536WriteBytes(bus, fw->dlmSramAddr, fw->dlmData, fw->dlmLen);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        localDiag.dlmBytesWritten = fw->dlmLen;

        localDiag.headerBytesWritten = 0u;
        if (fw->header1Data != NULL && fw->header1Len > 0u) {
            rc = tb376fcNt36536WriteBytes(bus, fw->header1SramAddr, fw->header1Data, fw->header1Len);
            if (rc != TB376FC_NT36536_OK) {
                goto done;
            }
            localDiag.headerBytesWritten += fw->header1Len;
        }
        if (fw->header2Data != NULL && fw->header2Len > 0u) {
            rc = tb376fcNt36536WriteBytes(bus, fw->header2SramAddr, fw->header2Data, fw->header2Len);
            if (rc != TB376FC_NT36536_OK) {
                goto done;
            }
            localDiag.headerBytesWritten += fw->header2Len;
        }

        /* nvt_wait_auto_copy(): poll 0x1FC825 == 0x00 (up to 200 x 1 ms). */
        for (uint32_t i = 0u; i < TB376FC_NT36536_AUTO_COPY_POLL_MAX; ++i) {
            uint8_t status = 0xFFu;
            rc = tb376fcNt36536ReadReg8(bus, TB376FC_NT36536_TX_AUTO_COPY_EN, &status);
            if (rc != TB376FC_NT36536_OK) {
                goto done;
            }
            localDiag.autoCopyPolls = i + 1u;
            if (status == 0x00u) {
                autoCopyDone = true;
                break;
            }
            tb376fcNt36536DelayUs(bus, TB376FC_NT36536_AUTO_COPY_POLL_US);
        }
        if (!autoCopyDone) {
            rc = TB376FC_NT36536_ERR_AUTO_COPY_TIMEOUT;
            goto done;
        }

        /* nvt_fw_crc_enable() -> 0x01 -> BOOT_RDY_ADDR (0x1FB50D), 5 ms. */
        rc = tb376fcNt36536FwCrcEnable(bus);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        rc = tb376fcNt36536WriteReg8(bus, TB376FC_NT36536_BOOT_RDY_ADDR, TB376FC_NT36536_BOOT_RDY_VAL);
        tb376fcNt36536InvalidatePage(bus);
        if (rc != TB376FC_NT36536_OK) {
            goto done;
        }
        tb376fcNt36536DelayUs(bus, 5000u);

        /* Poll RESET_COMPLETE (0x130960) in [0xA0..0xAF] every 10 ms. */
        for (uint32_t i = 0u; i < TB376FC_NT36536_RESET_POLL_MAX; ++i) {
            uint8_t state = 0u;
            rc = tb376fcNt36536ReadReg8(bus,
                                        TB376FC_NT36536_EVENT_BUF_ADDR + TB376FC_NT36536_EVENT_MAP_RESET_COMPLETE,
                                        &state);
            if (rc != TB376FC_NT36536_OK) {
                goto done;
            }
            localDiag.resetPolls = i + 1u;
            localDiag.resetState = state;
            if (state >= TB376FC_NT36536_RESET_STATE_INIT && state <= TB376FC_NT36536_RESET_STATE_MAX) {
                resetDone = true;
                break;
            }
            tb376fcNt36536DelayUs(bus, TB376FC_NT36536_RESET_POLL_US);
        }

        /* Read post-boot-ready HW-CRC status & results (matching nvt_read_bld_hw_crc). */
        uint8_t crcBuf[4];
        (void)tb376fcNt36536ReadBytes(bus, TB376FC_NT36536_BLD_ILM_DLM_CRC_ADDR, localDiag.bldCrcStatus, 2u);
        if (tb376fcNt36536ReadBytes(bus, TB376FC_NT36536_R_ILM_CHECKSUM_ADDR, crcBuf, 4u) == TB376FC_NT36536_OK) {
            localDiag.readIlmCrc = tb376fcNt36536ReadLe32(crcBuf);
        }
        if (tb376fcNt36536ReadBytes(bus, TB376FC_NT36536_R_DLM_CHECKSUM_ADDR, crcBuf, 4u) == TB376FC_NT36536_OK) {
            localDiag.readDlmCrc = tb376fcNt36536ReadLe32(crcBuf);
        }

        if (resetDone) {
            break;
        }
    }
    if (!resetDone) {
        rc = TB376FC_NT36536_ERR_RESET_TIMEOUT;
        goto done;
    }

    /* Verify FWINFO (0x130978): fw_ver == fw->fwVer and fw_ver + ~fw_ver == 0xFF. */
    uint8_t fwInfoBuf[8];
    rc = tb376fcNt36536ReadBytes(bus,
                                 TB376FC_NT36536_EVENT_BUF_ADDR + TB376FC_NT36536_EVENT_MAP_FWINFO,
                                 fwInfoBuf,
                                 sizeof(fwInfoBuf));
    if (rc != TB376FC_NT36536_OK) {
        goto done;
    }
    localDiag.fwVer = fwInfoBuf[0];
    localDiag.fwVerInv = fwInfoBuf[1];
    localDiag.xNum = fwInfoBuf[2];
    localDiag.yNum = fwInfoBuf[3];

    uint8_t pidBuf[2];
    if (tb376fcNt36536ReadBytes(bus,
                                 TB376FC_NT36536_EVENT_BUF_ADDR + TB376FC_NT36536_EVENT_MAP_PROJECTID,
                                 pidBuf,
                                 sizeof(pidBuf)) == TB376FC_NT36536_OK) {
        localDiag.nvtPid = tb376fcNt36536ReadLe16(pidBuf);
    }

    if ((uint8_t)(localDiag.fwVer + localDiag.fwVerInv) != 0xFFu ||
        localDiag.fwVer != fw->fwVer) {
        rc = TB376FC_NT36536_ERR_FW_VER_MISMATCH;
        goto done;
    }

    rc = TB376FC_NT36536_OK;

done:
    if (diag != NULL) {
        *diag = localDiag;
    }
    return rc;
}

static inline Tb376fcNt36536ViewportConfig tb376fcNt36536DefaultViewportConfig(void) {
    Tb376fcNt36536ViewportConfig cfg;
    cfg.rawMaxX = TB376FC_NT36536_RAW_MAX_X;
    cfg.rawMaxY = TB376FC_NT36536_RAW_MAX_Y;
    cfg.panelShortPx = TB376FC_NT36536_PANEL_SHORT_PX;
    cfg.panelLongPx = TB376FC_NT36536_PANEL_LONG_PX;
    cfg.viewportWidth = TB376FC_NT36536_VIEWPORT_WIDTH;
    cfg.viewportHeight = TB376FC_NT36536_VIEWPORT_HEIGHT;
    cfg.topOffset = TB376FC_NT36536_DISP_RDUMP_TOP_ROWS;
    cfg.swapXY = true;
    cfg.invertDispX = false;
    // Verified on TB376FC Run 16/17: rawX=0 is bottom of landscape display (viewportY=1589),
    // rawX=15890..21900 is top black 600-row rdump region (dispY=0..599).
    cfg.invertDispY = true;
    return cfg;
}

static inline void tb376fcNt36536MapToViewport(uint16_t rawX,
                                               uint16_t rawY,
                                               const Tb376fcNt36536ViewportConfig *cfg,
                                               uint16_t *outDispX,
                                               uint16_t *outDispY,
                                               uint16_t *outViewportX,
                                               uint16_t *outViewportY,
                                               bool *outInViewport) {
    Tb376fcNt36536ViewportConfig localCfg = (cfg != NULL) ? *cfg : tb376fcNt36536DefaultViewportConfig();

    uint32_t clampedRawX = (rawX > localCfg.rawMaxX) ? localCfg.rawMaxX : rawX;
    uint32_t clampedRawY = (rawY > localCfg.rawMaxY) ? localCfg.rawMaxY : rawY;

    uint32_t px = (localCfg.rawMaxX > 0u)
                      ? ((clampedRawX * (uint32_t)localCfg.panelShortPx) / (uint32_t)localCfg.rawMaxX)
                      : 0u;
    if (px >= localCfg.panelShortPx && localCfg.panelShortPx > 0u) {
        px = localCfg.panelShortPx - 1u;
    }

    uint32_t py = (localCfg.rawMaxY > 0u)
                      ? ((clampedRawY * (uint32_t)localCfg.panelLongPx) / (uint32_t)localCfg.rawMaxY)
                      : 0u;
    if (py >= localCfg.panelLongPx && localCfg.panelLongPx > 0u) {
        py = localCfg.panelLongPx - 1u;
    }

    uint32_t dispW = localCfg.swapXY ? localCfg.panelLongPx : localCfg.panelShortPx;
    uint32_t dispH = localCfg.swapXY ? localCfg.panelShortPx : localCfg.panelLongPx;
    uint32_t dispX = localCfg.swapXY ? py : px;
    uint32_t dispY = localCfg.swapXY ? px : py;

    if (localCfg.invertDispX && dispW > 0u) {
        dispX = (dispW - 1u) - dispX;
    }
    if (localCfg.invertDispY && dispH > 0u) {
        dispY = (dispH - 1u) - dispY;
    }

    uint32_t vx = dispX;
    if (vx >= localCfg.viewportWidth && localCfg.viewportWidth > 0u) {
        vx = localCfg.viewportWidth - 1u;
    }

    bool inVp = false;
    uint32_t vy = 0u;
    if (dispY >= localCfg.topOffset &&
        dispY < ((uint32_t)localCfg.topOffset + (uint32_t)localCfg.viewportHeight) &&
        dispX < localCfg.viewportWidth) {
        inVp = true;
        vy = dispY - localCfg.topOffset;
    } else if (dispY >= ((uint32_t)localCfg.topOffset + (uint32_t)localCfg.viewportHeight) &&
               localCfg.viewportHeight > 0u) {
        vy = localCfg.viewportHeight - 1u;
    }

    if (outDispX != NULL) {
        *outDispX = (uint16_t)dispX;
    }
    if (outDispY != NULL) {
        *outDispY = (uint16_t)dispY;
    }
    if (outViewportX != NULL) {
        *outViewportX = (uint16_t)vx;
    }
    if (outViewportY != NULL) {
        *outViewportY = (uint16_t)vy;
    }
    if (outInViewport != NULL) {
        *outInViewport = inVp;
    }
}

static inline uint8_t tb376fcNt36536EventChecksum(const uint8_t *buf) {
    uint32_t sum = 0u;
    for (size_t i = 1u; i <= 64u; ++i) {
        sum += buf[i];
    }
    return (uint8_t)((0u - sum) & 0xFFu);
}

static inline int tb376fcNt36536ParseEventPacketWithConfig(const uint8_t *buf,
                                                            size_t len,
                                                            const Tb376fcNt36536ViewportConfig *cfg,
                                                            Tb376fcNt36536EventFrame *out) {
    if (buf == NULL || out == NULL || len < TB376FC_NT36536_EVENT_PACKET_LEN) {
        return TB376FC_NT36536_ERR_PARAM;
    }
    memset(out, 0, sizeof(*out));

    /* Special packet headers in buf[1..6]. */
    bool all77 = true;
    bool allRecovery = true;
    for (size_t i = 1u; i <= 6u; ++i) {
        if (buf[i] != 0x77u) {
            all77 = false;
        }
        if (buf[i] != 0xFDu && buf[i] != 0xFEu) {
            allRecovery = false;
        }
    }
    if (all77) {
        out->packetType = TB376FC_NT36536_PKT_IDLE;
        return TB376FC_NT36536_OK;
    }
    if (allRecovery) {
        out->packetType = TB376FC_NT36536_PKT_ESD_RESET;
        return TB376FC_NT36536_OK;
    }
    if (tb376fcNt36536ReadLe32(buf + 17u) == 0x5555AAAAu) {
        out->packetType = TB376FC_NT36536_PKT_HOSTDL_REQ;
        return TB376FC_NT36536_OK;
    }

    /* Validate buf[65] two's-complement checksum over buf[1..64]. */
    uint8_t expected = tb376fcNt36536EventChecksum(buf);
    out->checksum = buf[65];
    if (buf[65] != expected) {
        return TB376FC_NT36536_ERR_BAD_CHECKSUM;
    }

    out->packetType = TB376FC_NT36536_PKT_NORMAL;

    /* Decode up to 10 finger slots in buf[1..60] (6 bytes/slot). */
    for (size_t s = 0u; s < TB376FC_NT36536_MAX_FINGERS; ++s) {
        size_t off = 1u + (s * 6u);
        uint8_t b0 = buf[off + 0u];
        uint8_t id = (uint8_t)(b0 >> 3);
        uint8_t status = (uint8_t)(b0 & 0x07u);
        if (id < 1u || id > TB376FC_NT36536_MAX_FINGERS || (status != 1u && status != 2u)) {
            continue;
        }

        uint16_t rawX = tb376fcNt36536ReadBe16(buf + off + 1u);
        uint16_t rawY = tb376fcNt36536ReadBe16(buf + off + 3u);
        if (rawX > TB376FC_NT36536_RAW_MAX_X || rawY > TB376FC_NT36536_RAW_MAX_Y) {
            continue;
        }

        uint8_t touchMajor = buf[off + 5u];
        if (touchMajor == 0u) {
            touchMajor = 1u;
        }

        Tb376fcNt36536Finger *f = &out->fingers[out->fingerCount];
        f->id = id;
        f->slot = (uint8_t)(id - 1u);
        f->status = status;
        f->touchMajor = touchMajor;
        f->pressure = 1u;
        f->rawX = rawX;
        f->rawY = rawY;
        tb376fcNt36536MapToViewport(rawX,
                                    rawY,
                                    cfg,
                                    &f->dispX,
                                    &f->dispY,
                                    &f->viewportX,
                                    &f->viewportY,
                                    &f->inViewport);
        out->fingerCount++;
    }

    /* Decode active stylus / pen sub-packet in buf[66..78]. */
    uint8_t penType = buf[66];
    if (penType == 0x01u || penType == 0x02u) {
        uint16_t rawX = tb376fcNt36536ReadBe16(buf + 67u);
        uint16_t rawY = tb376fcNt36536ReadBe16(buf + 69u);
        if (rawX <= TB376FC_NT36536_RAW_MAX_X && rawY <= TB376FC_NT36536_RAW_MAX_Y) {
            out->pen.active = true;
            out->pen.toolType = penType;
            out->pen.rawX = rawX;
            out->pen.rawY = rawY;
            out->pen.pressure = tb376fcNt36536ReadBe16(buf + 71u);
            out->pen.tiltX = (int8_t)buf[73];
            out->pen.tiltY = (int8_t)buf[74];
            out->pen.distance = tb376fcNt36536ReadBe16(buf + 75u);
            out->pen.buttons = (uint8_t)(buf[77] & 0x03u);
            out->pen.touchInfo = (uint8_t)((buf[77] >> 2) & 0x3Fu);
            out->pen.battery = buf[78];
            tb376fcNt36536MapToViewport(rawX,
                                        rawY,
                                        cfg,
                                        NULL,
                                        NULL,
                                        &out->pen.viewportX,
                                        &out->pen.viewportY,
                                        &out->pen.inViewport);
        }
    }

    return TB376FC_NT36536_OK;
}

static inline int tb376fcNt36536ParseEventPacket(const uint8_t *buf,
                                                 size_t len,
                                                 Tb376fcNt36536EventFrame *out) {
    Tb376fcNt36536ViewportConfig cfg = tb376fcNt36536DefaultViewportConfig();
    return tb376fcNt36536ParseEventPacketWithConfig(buf, len, &cfg, out);
}

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_NT36536_PROTOCOL_H */
