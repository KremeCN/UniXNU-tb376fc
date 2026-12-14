// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 ASan+UBSan Unit Test Suite (8 Suites) for 10-Finger Parallel Mode Multi-Touch HID
// Reporting and Stylus/Palm-Rejection Concurrency (verified against 24A446 IOHIDEventDriver).
#include "Tb376fcBenchGestures.h"
#include "Tb376fcNt36536Protocol.h"
#include "Tb376fcStylus.h"
#include "Tb376fcTouchFilter.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

static uint16_t readLe16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8U));
}

static void putBe16(uint8_t *dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    dst[1] = static_cast<uint8_t>(v & 0xFFU);
}

// ============================================================================
// Minimal USB HID Short-Item Descriptor Parser (verifies descriptor contract)
// ============================================================================
struct ParsedHidField {
    uint8_t reportId;
    uint16_t usagePage;
    uint16_t usage;
    uint8_t collectionDepth;
    uint8_t collectionType;
    uint16_t collectionUsage;
    int32_t logicalMin;
    int32_t logicalMax;
    int32_t physicalMin;
    int32_t physicalMax;
    uint32_t unit;
    uint8_t unitExponent;
    uint32_t reportSize;
    uint32_t reportCount;
    uint8_t inputFlags;
    uint8_t isFeature;
};

struct ParsedHidDescriptor {
    uint32_t appCollections;
    uint32_t fingerCollections;
    uint32_t featureCount;
    uint32_t totalInputBits;
    uint32_t fieldCount;
    ParsedHidField fields[128];
};

static ParsedHidDescriptor parseHidDescriptor(const uint8_t *desc, size_t len) {
    ParsedHidDescriptor out{};
    uint16_t usagePage = 0U;
    int32_t logMin = 0;
    int32_t logMax = 0;
    int32_t physMin = 0;
    int32_t physMax = 0;
    uint32_t unit = 0U;
    uint8_t unitExp = 0U;
    uint32_t repSize = 0U;
    uint32_t repCount = 0U;
    uint8_t repId = 0U;

    uint16_t localUsages[16]{};
    uint32_t localUsageCount = 0U;

    uint8_t collTypeStack[8]{};
    uint16_t collUsageStack[8]{};
    uint8_t collDepth = 0U;

    size_t pos = 0U;
    while (pos < len) {
        const uint8_t prefix = desc[pos++];
        assert(prefix != 0xFEU);  // No long items expected
        const uint8_t sizeCode = prefix & 0x03U;
        const size_t dataLen = (sizeCode == 3U) ? 4U : sizeCode;
        assert(pos + dataLen <= len);

        uint32_t uval = 0U;
        for (size_t i = 0U; i < dataLen; ++i) {
            uval |= (static_cast<uint32_t>(desc[pos + i]) << (8U * i));
        }
        int32_t sval = static_cast<int32_t>(uval);
        if (dataLen == 1U && (uval & 0x80U) != 0U) {
            sval = static_cast<int32_t>(uval | 0xFFFFFF00U);
        } else if (dataLen == 2U && (uval & 0x8000U) != 0U) {
            sval = static_cast<int32_t>(uval | 0xFFFF0000U);
        }
        pos += dataLen;

        const uint8_t type = (prefix >> 2U) & 0x03U;
        const uint8_t tag = (prefix >> 4U) & 0x0FU;

        if (type == 1U) {  // Global
            switch (tag) {
                case 0x0U: usagePage = static_cast<uint16_t>(uval); break;
                case 0x1U: logMin = sval; break;
                case 0x2U: logMax = sval; break;
                case 0x3U: physMin = sval; break;
                case 0x4U: physMax = sval; break;
                case 0x5U: unitExp = static_cast<uint8_t>(uval & 0x0FU); break;
                case 0x6U: unit = uval; break;
                case 0x7U: repSize = uval; break;
                case 0x8U: repId = static_cast<uint8_t>(uval); break;
                case 0x9U: repCount = uval; break;
                default: assert(false && "Unexpected HID global tag"); break;
            }
        } else if (type == 2U) {  // Local
            if (tag == 0x0U) {
                assert(localUsageCount < 16U);
                localUsages[localUsageCount++] = static_cast<uint16_t>(uval);
            } else {
                assert(false && "Unexpected HID local tag");
            }
        } else if (type == 0U) {  // Main
            if (tag == 0xAU) {  // Collection
                assert(collDepth < 8U);
                const uint16_t cu = (localUsageCount > 0U) ? localUsages[0] : 0U;
                collTypeStack[collDepth] = static_cast<uint8_t>(uval);
                collUsageStack[collDepth] = cu;
                collDepth++;
                if (uval == 0x01U && usagePage == 0x0DU && cu == 0x04U) {
                    out.appCollections++;
                }
                if (uval == 0x00U && usagePage == 0x0DU && cu == 0x22U) {
                    out.fingerCollections++;
                }
            } else if (tag == 0xCU) {  // End Collection
                assert(collDepth > 0U);
                collDepth--;
            } else if (tag == 0x8U || tag == 0xBU) {  // Input or Feature
                const bool isFeature = (tag == 0xBU);
                if (isFeature) {
                    out.featureCount++;
                } else {
                    out.totalInputBits += repSize * repCount;
                }
                const bool isConst = ((uval & 0x01U) != 0U);
                const uint32_t emitCount = isConst ? 1U : repCount;
                for (uint32_t k = 0U; k < emitCount; ++k) {
                    assert(out.fieldCount < 128U);
                    ParsedHidField &f = out.fields[out.fieldCount++];
                    f.reportId = repId;
                    f.usagePage = usagePage;
                    f.usage = isConst ? 0U
                                      : ((k < localUsageCount) ? localUsages[k]
                                                               : (localUsageCount > 0U ? localUsages[localUsageCount - 1U] : 0U));
                    f.collectionDepth = collDepth;
                    f.collectionType = (collDepth > 0U) ? collTypeStack[collDepth - 1U] : 0xFFU;
                    f.collectionUsage = (collDepth > 0U) ? collUsageStack[collDepth - 1U] : 0U;
                    f.logicalMin = logMin;
                    f.logicalMax = logMax;
                    f.physicalMin = physMin;
                    f.physicalMax = physMax;
                    f.unit = unit;
                    f.unitExponent = unitExp;
                    f.reportSize = repSize;
                    f.reportCount = isConst ? repCount : 1U;
                    f.inputFlags = static_cast<uint8_t>(uval);
                    f.isFeature = isFeature ? 1U : 0U;
                }
            } else {
                assert(false && "Unexpected HID main tag");
            }
            localUsageCount = 0U;
        }
    }
    assert(collDepth == 0U);
    return out;
}

// ============================================================================
// Faithful 24A446 IOHIDEventDriver Multi-Touch Collection Behavioral Model
// Mirrors:
//   - handleDigitizerCollectionReport (0xfffffe000a21d230)
//   - createDigitizerTransducerEventForReport (0xfffffe000a21e158)
//   - tb376fcEdgeDispatchEvent per-contact palm-cancel wrapper
// ============================================================================
struct Sim24A446ChildEvent {
    uint8_t contactId;
    uint8_t transducerType;  // 2 = Finger, 3 = Hand/Palm
    uint8_t touch;
    uint8_t range;
    uint16_t x;
    uint16_t y;
    uint32_t eventMask;
};

struct Sim24A446CollectionEvent {
    bool emitted;
    uint8_t touch;
    uint8_t range;
    uint32_t eventMask;
    uint32_t childEventMask;
    uint8_t childCount;
    Sim24A446ChildEvent children[TB376FC_TOUCH_FILTER_MAX_CONTACTS];
};

struct Sim24A446EventDriver {
    struct ElementCache {
        uint8_t flags;
        uint8_t contactId;
        uint16_t x;
        uint16_t y;
        bool initialized;
    };
    struct TransducerState {
        bool used;
        uint8_t contactId;
        uint8_t lastTouch;
        uint8_t lastRange;
        uint16_t lastX;
        uint16_t lastY;
    };

    ElementCache elem[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
    TransducerState states[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
    uint32_t stateOverloads{0U};
    uint32_t zeroIdLookups{0U};

    TransducerState *findOrAllocState(uint8_t cid) {
        if (cid == 0U) {
            zeroIdLookups++;
        }
        for (uint32_t i = 0U; i < TB376FC_TOUCH_FILTER_MAX_CONTACTS; ++i) {
            if (states[i].used && states[i].contactId == cid) {
                return &states[i];
            }
        }
        for (uint32_t i = 0U; i < TB376FC_TOUCH_FILTER_MAX_CONTACTS; ++i) {
            if (!states[i].used) {
                states[i].used = true;
                states[i].contactId = cid;
                states[i].lastTouch = 0U;
                states[i].lastRange = 0U;
                states[i].lastX = 0U;
                states[i].lastY = 0U;
                return &states[i];
            }
        }
        stateOverloads++;
        return nullptr;
    }

    uint32_t activeTouchCount() const {
        uint32_t cnt = 0U;
        for (uint32_t i = 0U; i < TB376FC_TOUCH_FILTER_MAX_CONTACTS; ++i) {
            if (states[i].used && states[i].lastTouch != 0U) {
                cnt++;
            }
        }
        return cnt;
    }

    Sim24A446CollectionEvent handleReport(const uint8_t *report, size_t len, uint32_t palmCancelIdMask) {
        assert(len == TB376FC_TOUCH_FILTER_HID_REPORT_BYTES);
        assert(report[0] == TB376FC_TOUCH_FILTER_HID_REPORT_ID);

        Sim24A446CollectionEvent out{};
        for (uint32_t s = 0U; s < TB376FC_TOUCH_FILTER_MAX_CONTACTS; ++s) {
            const size_t off = 1U + (s * TB376FC_TOUCH_FILTER_HID_FINGER_BYTES);
            const uint8_t flags = report[off + 0U];
            const uint8_t cid = report[off + 1U];
            const uint16_t x = readLe16(report + off + 2U);
            const uint16_t y = readLe16(report + off + 4U);

            const uint8_t tip = flags & 0x01U;
            const uint8_t inRange = (flags >> 1U) & 0x01U;
            const uint8_t conf = (flags >> 2U) & 0x01U;

            // IOHIDElementPrivate change tracking + 0a21e5ac (TipSwitch==1 forces changed=1)
            bool changed = !elem[s].initialized ||
                           elem[s].flags != flags ||
                           elem[s].contactId != cid ||
                           elem[s].x != x ||
                           elem[s].y != y ||
                           (tip != 0U);
            elem[s].flags = flags;
            elem[s].contactId = cid;
            elem[s].x = x;
            elem[s].y = y;
            elem[s].initialized = true;

            if (!changed) {
                continue;
            }

            // 0a21e820 -> 0a21e9fc: Confidence==1 -> Finger(2), Confidence==0 -> Hand(3)
            const uint8_t trType = (conf != 0U) ? 2U : 3U;

            TransducerState *st = findOrAllocState(cid);
            assert(st != nullptr);

            // 0a21ed30..0a21ed48: drop idle slot iff lastTouch==0 && newTouch==0 && newRange==0
            const bool touchChanged = (st->lastTouch != tip);
            if (!touchChanged && tip == 0U && inRange == 0U) {
                st->lastRange = 0U;
                continue;
            }

            uint32_t evMask = 0U;
            if (st->lastRange != inRange) {
                evMask |= 0x01U;  // Range
            }
            if (touchChanged) {
                evMask |= 0x02U;  // Touch
            }
            if (inRange != 0U && (st->lastX != x || st->lastY != y)) {
                evMask |= 0x04U;  // Position
            }

            st->lastTouch = tip;
            st->lastRange = inRange;
            st->lastX = x;
            st->lastY = y;

            Sim24A446ChildEvent &ch = out.children[out.childCount++];
            ch.contactId = cid;
            ch.transducerType = trType;
            ch.touch = tip;
            ch.range = inRange;
            ch.x = x;
            ch.y = y;
            ch.eventMask = evMask;

            out.touch |= tip;
            out.range |= inRange;
            out.eventMask |= evMask;
            out.childEventMask |= evMask;
        }

        if (out.childCount > 0U) {
            out.emitted = true;
            // Apply tb376fcEdgeDispatchEvent per-contact palm-cancel semantics
            if (palmCancelIdMask != 0U) {
                uint32_t cancelledChildren = 0U;
                for (uint8_t i = 0U; i < out.childCount; ++i) {
                    Sim24A446ChildEvent &ch = out.children[i];
                    const bool idMatch =
                        (ch.contactId >= 1U && ch.contactId <= TB376FC_TOUCH_FILTER_MAX_CONTACTS &&
                         ((palmCancelIdMask & (1U << (ch.contactId - 1U))) != 0U));
                    if (idMatch || ch.transducerType == 3U) {
                        ch.transducerType = 3U;
                        ch.touch = 0U;
                        ch.range = 0U;
                        ch.eventMask |= TB376FC_HID_DIG_EVT_CANCEL;
                        cancelledChildren++;
                    }
                }
                if (cancelledChildren > 0U) {
                    if (out.touch == 0U) {
                        out.eventMask |= TB376FC_HID_DIG_EVT_CANCEL;
                    }
                    out.childEventMask |= TB376FC_HID_DIG_EVT_CANCEL;
                }
            }
        }
        return out;
    }
};

// ============================================================================
// Suite 1: Parallel Mode HID Descriptor Structure, Physical Units & Bounds
// ============================================================================
static void testSuite1DescriptorParsing() {
    uint8_t desc[1024]{};
    size_t descLen = 0U;

    // Invalid parameter rejection
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 10000U, 1740U, 2780U, 10U, nullptr, sizeof(desc), &descLen) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 10000U, 1740U, 2780U, 10U, desc, sizeof(desc), nullptr) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               0U, 10000U, 1740U, 2780U, 10U, desc, sizeof(desc), &descLen) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 0U, 1740U, 2780U, 10U, desc, sizeof(desc), &descLen) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 10000U, 0U, 2780U, 10U, desc, sizeof(desc), &descLen) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 10000U, 1740U, 2780U, 0U, desc, sizeof(desc), &descLen) != 0);
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               10000U, 10000U, 1740U, 2780U, 11U, desc, sizeof(desc), &descLen) != 0);

    // Build full 10-finger Parallel Mode descriptor
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX,
               TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM, TB376FC_TOUCH_FILTER_PHYS_LONG_01MM,
               TB376FC_TOUCH_FILTER_MAX_CONTACTS, desc, sizeof(desc), &descLen) == 0);
    assert(descLen > 100U && descLen <= sizeof(desc));

    // Exact overflow boundary (descLen - 1 must fail with -8)
    size_t badLen = 0U;
    assert(tb376fcTouchFilterBuildMultiTouchHidReportDescriptor(
               TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX,
               TB376FC_TOUCH_FILTER_PHYS_SHORT_01MM, TB376FC_TOUCH_FILTER_PHYS_LONG_01MM,
               TB376FC_TOUCH_FILTER_MAX_CONTACTS, desc, descLen - 1U, &badLen) == -8);

    const ParsedHidDescriptor p = parseHidDescriptor(desc, descLen);
    assert(p.appCollections == 1U);
    assert(p.fingerCollections == 10U);
    assert(p.featureCount == 0U);  // No Feature 0x55 (no getReport override needed)
    // 10 * 48 bits + 8-bit Contact Count = 488 bits = 61 payload bytes (+ 1 Report ID = 62 bytes)
    assert(p.totalInputBits == 488U);
    assert((1U + (p.totalInputBits / 8U)) == TB376FC_TOUCH_FILTER_HID_REPORT_BYTES);
    // 7 emitted items per finger (Tip, Range, Conf, Pad5, ContactID, X, Y) * 10 + 1 ContactCount = 71
    assert(p.fieldCount == 71U);

    for (uint32_t s = 0U; s < 10U; ++s) {
        const uint32_t base = s * 7U;
        assert(p.fields[base + 0U].reportId == 1U);
        assert(p.fields[base + 0U].collectionUsage == 0x22U);
        assert(p.fields[base + 0U].usagePage == 0x0DU && p.fields[base + 0U].usage == 0x42U);  // Tip
        assert(p.fields[base + 1U].usagePage == 0x0DU && p.fields[base + 1U].usage == 0x32U);  // In Range
        assert(p.fields[base + 2U].usagePage == 0x0DU && p.fields[base + 2U].usage == 0x47U);  // Confidence
        assert((p.fields[base + 3U].inputFlags & 0x01U) != 0U && p.fields[base + 3U].reportSize == 5U);
        assert(p.fields[base + 4U].usagePage == 0x0DU && p.fields[base + 4U].usage == 0x51U &&
               p.fields[base + 4U].logicalMin == 0 && p.fields[base + 4U].logicalMax == 127 &&
               p.fields[base + 4U].reportSize == 8U);
        assert(p.fields[base + 5U].usagePage == 0x01U && p.fields[base + 5U].usage == 0x30U &&
               p.fields[base + 5U].logicalMax == 10000 && p.fields[base + 5U].physicalMax == 1740 &&
               p.fields[base + 5U].unit == 0x11U && p.fields[base + 5U].unitExponent == 0x0EU);
        assert(p.fields[base + 6U].usagePage == 0x01U && p.fields[base + 6U].usage == 0x31U &&
               p.fields[base + 6U].logicalMax == 10000 && p.fields[base + 6U].physicalMax == 2780);
    }
    const ParsedHidField &cc = p.fields[70];
    assert(cc.reportId == 1U && cc.usagePage == 0x0DU && cc.usage == 0x54U);
    assert(cc.logicalMin == 0 && cc.logicalMax == 10 && cc.reportSize == 8U);

    // Single-finger compatibility wrapper
    size_t singleLen = 0U;
    assert(tb376fcTouchFilterBuildHidReportDescriptor(
               10000U, 10000U, 1740U, 2780U, desc, sizeof(desc), &singleLen) == 0);
    const ParsedHidDescriptor p1 = parseHidDescriptor(desc, singleLen);
    assert(p1.appCollections == 1U && p1.fingerCollections == 1U);
    assert(p1.totalInputBits == 56U);  // 48 + 8 = 56 bits = 7 payload + 1 ID = 8 bytes
    assert(p1.fields[7].usage == 0x54U && p1.fields[7].logicalMax == 1);

    std::printf("[PASS] Suite 1: 10-finger Parallel Mode HID descriptor parser & bounds (len=%zu)\n", descLen);
}

// ============================================================================
// Suite 2: 1/2/4/10-Finger Parallel Report Packing & Fixed Slot Binding
// ============================================================================
static void testSuite2ParallelReportPacking() {
    uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
    size_t rptLen = 0U;

    // Buffer bounds & null checks
    Tb376fcTouchFilterHidContact dummy{};
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(&dummy, 1U, rpt, 61U, &rptLen) == -8);
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(&dummy, 11U, rpt, sizeof(rpt), &rptLen) == -1);
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(nullptr, 1U, rpt, sizeof(rpt), &rptLen) == -1);
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(&dummy, 1U, nullptr, sizeof(rpt), &rptLen) == -1);

    // 0 contacts -> all 10 idle slots with fixed Contact ID 1..10 & Confidence=1 (0x04)
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(nullptr, 0U, rpt, sizeof(rpt), &rptLen) == 0);
    assert(rptLen == 62U && rpt[0] == 1U && rpt[61] == 0U);
    for (uint8_t s = 0U; s < 10U; ++s) {
        const size_t off = 1U + (s * 6U);
        assert(rpt[off + 0U] == 0x04U);
        assert(rpt[off + 1U] == static_cast<uint8_t>(s + 1U));
        assert(readLe16(rpt + off + 2U) == 0U && readLe16(rpt + off + 4U) == 0U);
    }

    // 10 simultaneous fingers in arbitrary order
    Tb376fcTouchFilterHidContact ten[10]{};
    const uint8_t order[10] = {10U, 3U, 7U, 1U, 9U, 2U, 8U, 4U, 6U, 5U};
    for (uint8_t i = 0U; i < 10U; ++i) {
        const uint8_t id = order[i];
        ten[i].trackingId = id;
        ten[i].tipDown = (id == 7U) ? 0U : 1U;
        ten[i].palmCancel = (id == 9U) ? 1U : 0U;
        ten[i].x = static_cast<uint16_t>(id * 900U);
        ten[i].y = static_cast<uint16_t>(id * 800U);
    }
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(ten, 10U, rpt, sizeof(rpt), &rptLen) == 0);
    assert(rptLen == 62U && rpt[0] == 1U && rpt[61] == 10U);
    for (uint8_t id = 1U; id <= 10U; ++id) {
        const size_t off = 1U + ((id - 1U) * 6U);
        const uint8_t expectedFlags = (id == 9U) ? 0x00U : ((id == 7U) ? 0x04U : 0x07U);
        assert(rpt[off + 0U] == expectedFlags);
        assert(rpt[off + 1U] == id);
        assert(readLe16(rpt + off + 2U) == static_cast<uint16_t>(id * 900U));
        assert(readLe16(rpt + off + 4U) == static_cast<uint16_t>(id * 800U));
    }

    // Duplicate & invalid trackingIds are safely filtered/deduplicated (first occurrence wins)
    Tb376fcTouchFilterHidContact messy[5]{};
    messy[0] = {0U, 1U, 0U, 0U, 111U, 222U};    // invalid ID 0
    messy[1] = {4U, 1U, 0U, 0U, 4000U, 5000U};  // valid ID 4
    messy[2] = {4U, 0U, 1U, 0U, 9999U, 9999U};  // duplicate ID 4 (ignored)
    messy[3] = {11U, 1U, 0U, 0U, 333U, 444U};   // invalid ID 11
    messy[4] = {2U, 0U, 0U, 0U, 2000U, 3000U};  // valid lift ID 2
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(messy, 5U, rpt, sizeof(rpt), &rptLen) == 0);
    assert(rpt[61] == 2U);
    assert(rpt[1U + 3U * 6U + 0U] == 0x07U && readLe16(rpt + 1U + 3U * 6U + 2U) == 4000U);
    assert(rpt[1U + 1U * 6U + 0U] == 0x04U && readLe16(rpt + 1U + 1U * 6U + 2U) == 2000U);

    std::printf("[PASS] Suite 2: 1/2/4/10-finger parallel report packing & fixed slot binding\n");
}

// ============================================================================
// Suite 3: 24A446 IOHIDEventDriver Simulator — Out-of-Order Lifts & Rapid Transitions
// ============================================================================
static void testSuite3OutOfOrderLiftsAndTransitions() {
    Sim24A446EventDriver drv{};
    uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
    size_t len = 0U;

    // Frame 1: 3 fingers land ({1, 2, 3})
    Tb376fcTouchFilterHidContact f1[3] = {
        {1U, 1U, 0U, 0U, 2000U, 3000U},
        {2U, 1U, 0U, 0U, 5000U, 5000U},
        {3U, 1U, 0U, 0U, 8000U, 7000U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f1, 3U, rpt, sizeof(rpt), &len) == 0);
    auto ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 3U);
    assert(ev.children[0].contactId == 1U && ev.children[0].touch == 1U && ev.children[0].transducerType == 2U);
    assert(ev.children[1].contactId == 2U && ev.children[1].touch == 1U && ev.children[1].transducerType == 2U);
    assert(ev.children[2].contactId == 3U && ev.children[2].touch == 1U && ev.children[2].transducerType == 2U);
    assert(drv.activeTouchCount() == 3U);

    // Frame 2: Finger 1 stationary, Finger 3 moves, Finger 2 lifts (out-of-order middle lift!)
    Tb376fcTouchFilterHidContact f2[3] = {
        {1U, 1U, 0U, 0U, 2000U, 3000U},  // stationary active contact MUST still be emitted!
        {2U, 0U, 0U, 0U, 5000U, 5000U},  // lifted
        {3U, 1U, 0U, 0U, 8200U, 7100U},  // moving
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f2, 3U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 3U);
    assert(ev.children[0].contactId == 1U && ev.children[0].touch == 1U);
    assert(ev.children[1].contactId == 2U && ev.children[1].touch == 0U && ev.children[1].range == 0U);
    assert(ev.children[2].contactId == 3U && ev.children[2].touch == 1U && ev.children[2].x == 8200U);
    assert(drv.activeTouchCount() == 2U);

    // Frame 3: Only {1, 3} active (slot 2 is now idle -> MUST NOT emit spurious child for id=2!)
    Tb376fcTouchFilterHidContact f3[2] = {
        {1U, 1U, 0U, 0U, 2100U, 3000U},
        {3U, 1U, 0U, 0U, 8400U, 7200U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f3, 2U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 2U);
    assert(ev.children[0].contactId == 1U && ev.children[1].contactId == 3U);

    // Frame 4: Rapid 2 -> 1 (lift id=1 while id=3 stays)
    Tb376fcTouchFilterHidContact f4[2] = {
        {1U, 0U, 0U, 0U, 2100U, 3000U},
        {3U, 1U, 0U, 0U, 8500U, 7300U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f4, 2U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 2U);
    assert(ev.children[0].contactId == 1U && ev.children[0].touch == 0U);
    assert(ev.children[1].contactId == 3U && ev.children[1].touch == 1U);
    assert(drv.activeTouchCount() == 1U);

    // Frame 5: Rapid 1 -> 0 (lift id=3)
    Tb376fcTouchFilterHidContact f5[1] = {{3U, 0U, 0U, 0U, 8500U, 7300U}};
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f5, 1U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 0U && ev.range == 0U && ev.childCount == 1U);
    assert(ev.children[0].contactId == 3U && ev.children[0].touch == 0U);
    assert(drv.activeTouchCount() == 0U);

    // Frame 6..7: Simultaneous 4 -> 0 transition
    Tb376fcTouchFilterHidContact f4Down[4] = {
        {1U, 1U, 0U, 0U, 1000U, 5000U},
        {4U, 1U, 0U, 0U, 3000U, 5000U},
        {7U, 1U, 0U, 0U, 6000U, 5000U},
        {10U, 1U, 0U, 0U, 9000U, 5000U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f4Down, 4U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 4U && drv.activeTouchCount() == 4U);

    Tb376fcTouchFilterHidContact f4Up[4]{};
    std::memcpy(f4Up, f4Down, sizeof(f4Up));
    for (int i = 0; i < 4; ++i) f4Up[i].tipDown = 0U;
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f4Up, 4U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 0U && ev.range == 0U && ev.childCount == 4U && drv.activeTouchCount() == 0U);

    // Full 10 -> 0 transition (verifies all 10 transducers work with ZERO state overloads or id=0 lookups!)
    Tb376fcTouchFilterHidContact f10[10]{};
    for (uint8_t i = 0U; i < 10U; ++i) {
        f10[i] = {static_cast<uint8_t>(i + 1U), 1U, 0U, 0U, static_cast<uint16_t>(500U + i * 900U), 4000U};
    }
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f10, 10U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 10U && drv.activeTouchCount() == 10U);
    for (uint8_t i = 0U; i < 10U; ++i) f10[i].tipDown = 0U;
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(f10, 10U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 0U && ev.childCount == 10U && drv.activeTouchCount() == 0U);

    assert(drv.stateOverloads == 0U);
    assert(drv.zeroIdLookups == 0U);
    std::printf("[PASS] Suite 3: 24A446 IOHIDEventDriver out-of-order lifts & 2->1->0 / 4->0 / 10->0 cleanup\n");
}

// ============================================================================
// Suite 4: Per-Contact Palm Cancel Without Disrupting Surviving Fingers
// ============================================================================
static void testSuite4PerContactPalmCancel() {
    Sim24A446EventDriver drv{};
    uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
    size_t len = 0U;

    // 2 fingers land: id=1 (genuine fingertip) + id=2 (resting palm edge)
    Tb376fcTouchFilterHidContact down[2] = {
        {1U, 1U, 0U, 0U, 2500U, 4000U},
        {2U, 1U, 0U, 0U, 7500U, 6000U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(down, 2U, rpt, sizeof(rpt), &len) == 0);
    auto ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.childCount == 2U && drv.activeTouchCount() == 2U);

    // Mixed atomic frame: id=1 stays active Finger while id=2 is palm-cancelled (Confidence=0)
    Tb376fcTouchFilterHidContact mixed[2] = {
        {1U, 1U, 0U, 0U, 2600U, 4100U},
        {2U, 0U, 1U, 0U, 7500U, 6000U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(mixed, 2U, rpt, sizeof(rpt), &len) == 0);
    assert(rpt[1U + 0U * 6U] == 0x07U);  // id=1 active + Conf=1
    assert(rpt[1U + 1U * 6U] == 0x00U);  // id=2 Tip=0, Range=0, Conf=0
    ev = drv.handleReport(rpt, len, (1U << 1U));
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 2U);
    // id=1 MUST remain Finger(2), Touch=1, NO Cancel bit!
    assert(ev.children[0].contactId == 1U && ev.children[0].transducerType == 2U &&
           ev.children[0].touch == 1U && (ev.children[0].eventMask & TB376FC_HID_DIG_EVT_CANCEL) == 0U);
    // id=2 MUST become Hand(3), Touch=0, WITH Cancel bit!
    assert(ev.children[1].contactId == 2U && ev.children[1].transducerType == 3U &&
           ev.children[1].touch == 0U && (ev.children[1].eventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    // Parent MUST have ChildEventMask |= Cancel, MUST NOT set parent EventMask |= Cancel while id=1 is active!
    assert((ev.childEventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    assert((ev.eventMask & TB376FC_HID_DIG_EVT_CANCEL) == 0U);
    assert(drv.activeTouchCount() == 1U);

    // Next frame: id=1 continues alone (slot 1 reverts to idle 0x04 -> MUST be dropped by 24A446!)
    Tb376fcTouchFilterHidContact cont[1] = {{1U, 1U, 0U, 0U, 2700U, 4200U}};
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(cont, 1U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 1U);
    assert(ev.children[0].contactId == 1U && ev.children[0].transducerType == 2U && ev.children[0].touch == 1U);

    // Stylus enters hover while 3 contacts (id=1, id=5, id=8) are down -> ALL 3 cancel atomically!
    Tb376fcTouchFilterHidContact three[3] = {
        {1U, 1U, 0U, 0U, 2700U, 4200U},
        {5U, 1U, 0U, 0U, 5000U, 5000U},
        {8U, 1U, 0U, 0U, 8000U, 6000U},
    };
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(three, 3U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, 0U);
    assert(ev.emitted && ev.childCount == 3U && drv.activeTouchCount() == 3U);

    for (int i = 0; i < 3; ++i) {
        three[i].tipDown = 0U;
        three[i].palmCancel = 1U;
    }
    const uint32_t mask3 = (1U << 0U) | (1U << 4U) | (1U << 7U);
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(three, 3U, rpt, sizeof(rpt), &len) == 0);
    ev = drv.handleReport(rpt, len, mask3);
    assert(ev.emitted && ev.touch == 0U && ev.range == 0U && ev.childCount == 3U);
    assert((ev.eventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    assert((ev.childEventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    for (uint8_t i = 0U; i < 3U; ++i) {
        assert(ev.children[i].transducerType == 3U && ev.children[i].touch == 0U &&
               (ev.children[i].eventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    }
    assert(drv.activeTouchCount() == 0U);
    assert(drv.stateOverloads == 0U && drv.zeroIdLookups == 0U);

    std::printf("[PASS] Suite 4: per-contact palm cancel preserves active sibling fingers & cancels multi-palm\n");
}

// ============================================================================
// Suite 5: Single-Finger Keepalive/Hold Isolation vs 2+ Finger Gestures
// ============================================================================
static void testSuite5SingleFingerHoldIsolation() {
    Tb376fcTouchFilterHoldFilter hf{};
    tb376fcTouchFilterFilterReset(&hf);

    // 1. Single-finger steady hold: enters holdLocked, suppresses intermediate ticks, dithers keepalive
    uint8_t dither = 0U;
    uint32_t suppressed = 0U;
    uint32_t ditherCount = 0U;
    for (int tick = 0; tick < 15; ++tick) {
        Tb376fcTouchFilterHidContact c[1] = {
            {1U, 1U, 0U, 0U, static_cast<uint16_t>(1750 + (tick % 3) - 1), 1095U}
        };
        const int emit = tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, c, 1U, &dither);
        if (emit == 0) {
            suppressed++;
        } else {
            if (dither != 0U) {
                ditherCount++;
            }
            if (hf.holdLocked != 0U) {
                assert(c[0].x == 1750U && c[0].y == 1095U);  // Wobble clamped onto anchor!
            }
        }
    }
    assert(hf.holdLocked == 1U);
    assert(suppressed >= 4U);
    assert(ditherCount >= 2U);

    // Single-finger lift emits rock-solid anchor (1750, 1095) despite thumb roll-off (+9px)
    {
        Tb376fcTouchFilterHidContact lift[1] = {{1U, 0U, 0U, 0U, 1759U, 1104U}};
        const int emit = tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, lift, 1U, &dither);
        assert(emit == 1 && dither == 0U);
        assert(lift[0].x == 1750U && lift[0].y == 1095U);
        assert(hf.active == 0U && hf.holdLocked == 0U);
    }

    // 2. 2-finger pinch/zoom (1 stationary anchor finger + 1 moving finger, then 2 stationary fingers):
    // MUST NEVER suppress frames, MUST NEVER apply keepaliveDither, MUST NOT alter coordinates!
    for (int tick = 0; tick < 20; ++tick) {
        const uint16_t x2 = (tick < 10) ? static_cast<uint16_t>(2200 + tick * 2) : 2220U;
        Tb376fcTouchFilterHidContact c2[2] = {
            {1U, 1U, 0U, 0U, 1200U, 1000U},
            {2U, 1U, 0U, 0U, x2, 1000U},
        };
        const int emit = tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, c2, 2U, &dither);
        assert(emit == 1 && dither == 0U);
        assert(hf.active == 0U && hf.holdLocked == 0U);
        assert(c2[0].x == 1200U && c2[0].y == 1000U);
        assert(c2[1].x == x2 && c2[1].y == 1000U);
    }

    // 3. Single-finger palm cancel while holdLocked == 1 MUST NOT be swallowed or anchored!
    for (int tick = 0; tick < 6; ++tick) {
        Tb376fcTouchFilterHidContact c1[1] = {{3U, 1U, 0U, 0U, 800U, 900U}};
        (void)tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, c1, 1U, &dither);
    }
    assert(hf.holdLocked == 1U);
    {
        Tb376fcTouchFilterHidContact pc[1] = {{3U, 0U, 1U, 0U, 815U, 912U}};
        const int emit = tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, pc, 1U, &dither);
        assert(emit == 1 && dither == 0U);
        assert(hf.active == 0U && hf.holdLocked == 0U);
        assert(pc[0].x == 815U && pc[0].y == 912U);
    }

    // 4. Transition 1-finger holdLocked -> 2nd finger lands -> 1st finger lifts -> 2nd finger alone:
    // Verify ZERO stale anchor from finger 1 bleeds onto finger 2!
    for (int tick = 0; tick < 5; ++tick) {
        Tb376fcTouchFilterHidContact c1[1] = {{1U, 1U, 0U, 0U, 400U, 400U}};
        (void)tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, c1, 1U, &dither);
    }
    assert(hf.holdLocked == 1U);
    {
        Tb376fcTouchFilterHidContact both[2] = {
            {1U, 0U, 0U, 0U, 400U, 400U},
            {2U, 1U, 0U, 0U, 3000U, 1800U},
        };
        assert(tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, both, 2U, &dither) == 1);
        assert(dither == 0U && hf.active == 0U);
    }
    {
        Tb376fcTouchFilterHidContact only2[1] = {{2U, 1U, 0U, 0U, 3000U, 1800U}};
        assert(tb376fcTouchFilterStepMultiTouchHold(&hf, 1U, 3504U, 2190U, only2, 1U, &dither) == 1);
        assert(only2[0].x == 3000U && only2[0].y == 1800U);
        assert(hf.active == 1U && hf.trackingId == 2U && hf.anchorX == 3000 && hf.anchorY == 1800);
    }

    std::printf("[PASS] Suite 5: single-finger hold/keepalive isolation & multi-touch zero-jitter bypass\n");
}

// ============================================================================
// Suite 6: Multi-Touch Rotation Coordinate Mapping (dispRot = 0/90/180/270)
// ============================================================================
static void testSuite6RotationMapping() {
    const uint32_t vpW = 3504U;
    const uint32_t vpH = 2190U;
    const uint32_t logMax = TB376FC_TOUCH_FILTER_HID_LOG_MAX;

    // 4 corners mapped simultaneously for each display rotation
    const Tb376fcTouchFilterHidContact corners[4] = {
        {1U, 1U, 0U, 0U, 0U, 0U},         // Top-Left
        {2U, 1U, 0U, 0U, 3503U, 0U},      // Top-Right
        {3U, 1U, 0U, 0U, 0U, 2189U},      // Bottom-Left
        {4U, 1U, 0U, 0U, 3503U, 2189U},   // Bottom-Right
    };

    // dispRot = 270 (TB376FC landscape default): hx = 10000 - y_norm, hy = x_norm
    {
        Tb376fcTouchFilterHidContact c[4];
        std::memcpy(c, corners, sizeof(c));
        // Even if caller passed keepaliveDither=1, multi-touch MUST NOT dither!
        tb376fcTouchFilterMapContactsToHid(c, 4U, vpW, vpH, 270U, logMax, logMax, 1U);
        assert(c[0].x == 10000U && c[0].y == 0U);
        assert(c[1].x == 10000U && c[1].y == 10000U);
        assert(c[2].x == 0U && c[2].y == 0U);
        assert(c[3].x == 0U && c[3].y == 10000U);
    }

    // dispRot = 90: hx = y_norm, hy = 10000 - x_norm
    {
        Tb376fcTouchFilterHidContact c[4];
        std::memcpy(c, corners, sizeof(c));
        tb376fcTouchFilterMapContactsToHid(c, 4U, vpW, vpH, 90U, logMax, logMax, 0U);
        assert(c[0].x == 0U && c[0].y == 10000U);
        assert(c[1].x == 0U && c[1].y == 0U);
        assert(c[2].x == 10000U && c[2].y == 10000U);
        assert(c[3].x == 10000U && c[3].y == 0U);
    }

    // dispRot = 180: hx = 10000 - x_norm, hy = 10000 - y_norm
    {
        Tb376fcTouchFilterHidContact c[4];
        std::memcpy(c, corners, sizeof(c));
        tb376fcTouchFilterMapContactsToHid(c, 4U, vpW, vpH, 180U, logMax, logMax, 0U);
        assert(c[0].x == 10000U && c[0].y == 10000U);
        assert(c[1].x == 0U && c[1].y == 10000U);
        assert(c[2].x == 10000U && c[2].y == 0U);
        assert(c[3].x == 0U && c[3].y == 0U);
    }

    // dispRot = 0: hx = x_norm, hy = y_norm
    {
        Tb376fcTouchFilterHidContact c[4];
        std::memcpy(c, corners, sizeof(c));
        tb376fcTouchFilterMapContactsToHid(c, 4U, vpW, vpH, 0U, logMax, logMax, 0U);
        assert(c[0].x == 0U && c[0].y == 0U);
        assert(c[1].x == 10000U && c[1].y == 0U);
        assert(c[2].x == 0U && c[2].y == 10000U);
        assert(c[3].x == 10000U && c[3].y == 10000U);
    }

    // Single active non-palm contact WITH keepaliveDither=1 shifts hx by -1 (or +1 at 0)
    {
        Tb376fcTouchFilterHidContact s1[1] = {{1U, 1U, 0U, 0U, 1752U, 1095U}};
        tb376fcTouchFilterMapContactsToHid(s1, 1U, vpW, vpH, 270U, logMax, logMax, 0U);
        const uint16_t baseHx = s1[0].x;
        const uint16_t baseHy = s1[0].y;

        Tb376fcTouchFilterHidContact s2[1] = {{1U, 1U, 0U, 0U, 1752U, 1095U}};
        tb376fcTouchFilterMapContactsToHid(s2, 1U, vpW, vpH, 270U, logMax, logMax, 1U);
        assert(s2[0].x == static_cast<uint16_t>(baseHx - 1U) && s2[0].y == baseHy);

        // Single palmCancel contact MUST NOT be dithered
        Tb376fcTouchFilterHidContact s3[1] = {{1U, 0U, 1U, 0U, 1752U, 1095U}};
        tb376fcTouchFilterMapContactsToHid(s3, 1U, vpW, vpH, 270U, logMax, logMax, 1U);
        assert(s3[0].x == baseHx && s3[0].y == baseHy);
    }

    std::printf("[PASS] Suite 6: multi-touch dispRot=(0,90,180,270) mapping & single-finger dither guard\n");
}

// ============================================================================
// Suite 7: Stylus Palm-Rejection Multi-Touch Concurrency & Edge Cases
// ============================================================================
static void testSuite7StylusPalmConcurrency() {
    Tb376fcStylusConfig cfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusPalmState palm{};
    tb376fcStylusPalmReset(&palm);

    Tb376fcStylusPalmContact in[6]{};
    Tb376fcStylusPalmContact out[10]{};
    uint8_t outCount = 0U;
    uint32_t supDelta = 0U;

    // 1. Duplicate trackingId in one frame MUST be deduplicated without corrupting masks/counts
    in[0] = {1U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {1U, 1U, 1U, 0U, 40U, 0U, {0U, 0U}};  // duplicate id=1 (ignored)
    in[2] = {2U, 1U, 2U, 0U, 12U, 0U, {0U, 0U}};
    in[3] = {3U, 1U, 3U, 0U, 11U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1000ULL, in, 4U, out, &outCount, &supDelta);
    assert(outCount == 3U && supDelta == 0U);
    assert(palm.deliveredDownMask == 0x07U);

    // 2. Contact 2 expands into BigPalm (area=32 >= 28) while contacts 1 & 3 stay genuine fingertips:
    // ONLY contact 2 cancels; contacts 1 & 3 continue undisturbed in the same frame!
    in[0] = {1U, 1U, 0U, 0U, 10U, 0U, {0U, 0U}};
    in[1] = {2U, 1U, 1U, 0U, 32U, 0U, {0U, 0U}};
    in[2] = {3U, 1U, 2U, 0U, 11U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 1008ULL, in, 3U, out, &outCount, &supDelta);
    assert(outCount == 3U && supDelta == 1U);
    assert(out[0].trackingId == 1U && out[0].tipDown == 1U && out[0].cancelled == 0U);
    assert(out[1].trackingId == 2U && out[1].tipDown == 0U && out[1].cancelled == 1U &&
           out[1].reason == TB376FC_STYLUS_PALM_RSN_BIG_AREA);
    assert(out[2].trackingId == 3U && out[2].tipDown == 1U && out[2].cancelled == 0U);
    assert(palm.deliveredDownMask == ((1U << 0U) | (1U << 2U)));
    assert(palm.suppressedMask == (1U << 1U));

    // 3. Sleep cancellation snapshot invariant: snapshotting deliveredDownMask BEFORE reset
    // preserves contacts 1 & 3 (and skips already-cancelled contact 2) so zero contacts stay stuck!
    const uint32_t deliveredSnap = palm.deliveredDownMask;
    tb376fcStylusPalmReset(&palm);
    assert(palm.deliveredDownMask == 0U);
    assert((deliveredSnap & (1U << 0U)) != 0U);
    assert((deliveredSnap & (1U << 1U)) == 0U);
    assert((deliveredSnap & (1U << 2U)) != 0U);

    // 4. 2-finger pinch inside active 10s stylus session (post-200ms hover grace):
    // Both small fingers defer for 36ms, then emerge together cleanly!
    tb376fcStylusPalmSyncStylus(&palm, 1U, 1U, 2000ULL);
    tb376fcStylusPalmSyncStylus(&palm, 0U, 0U, 2050ULL);  // Hover exit at 2050ms; grace ends at 2250ms
    in[0] = {4U, 1U, 0U, 0U, 9U, 0U, {0U, 0U}};
    in[1] = {5U, 1U, 1U, 0U, 9U, 0U, {0U, 0U}};
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 2300ULL, in, 2U, out, &outCount, &supDelta);
    assert(outCount == 0U && palm.pendingMask == ((1U << 3U) | (1U << 4U)));
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 2324ULL, in, 2U, out, &outCount, &supDelta);
    assert(outCount == 0U);  // 24ms < 36ms
    tb376fcStylusPalmFilterStep(&palm, &cfg, 0U, 0U, 2336ULL, in, 2U, out, &outCount, &supDelta);
    assert(outCount == 2U && out[0].trackingId == 4U && out[1].trackingId == 5U);
    assert(out[0].tipDown == 1U && out[1].tipDown == 1U && out[0].cancelled == 0U && out[1].cancelled == 0U);
    assert(palm.deliveredDownMask == ((1U << 3U) | (1U << 4U)));

    std::printf("[PASS] Suite 7: stylus palm FSM multi-touch dedup, partial BigPalm cancel & 2-finger pinch defer\n");
}

// ============================================================================
// Suite 8: End-to-End NT36536 109-Byte SPI Packet + Concurrent AP501U Stylus
// ============================================================================
struct SpiFingerSpec {
    uint8_t id;
    uint8_t status;  // 1=enter, 2=move
    uint16_t rawX;
    uint16_t rawY;
    uint8_t touchMajor;
};

static void buildNt36536SpiPacket(
    uint8_t pkt[TB376FC_NT36536_EVENT_BUF_BYTES],
    const SpiFingerSpec *fingers,
    uint8_t fingerCount,
    bool withStylus,
    uint16_t penRawX,
    uint16_t penRawY,
    uint16_t penPressure,
    uint16_t penDist) {
    std::memset(pkt, 0, TB376FC_NT36536_EVENT_BUF_BYTES);
    for (uint8_t i = 0U; i < fingerCount && i < TB376FC_NT36536_MAX_FINGERS; ++i) {
        const size_t off = 1U + (static_cast<size_t>(i) * 6U);
        pkt[off + 0U] = static_cast<uint8_t>((fingers[i].id << 3U) | (fingers[i].status & 0x07U));
        putBe16(pkt + off + 1U, fingers[i].rawX);
        putBe16(pkt + off + 3U, fingers[i].rawY);
        pkt[off + 5U] = fingers[i].touchMajor;
    }
    pkt[65] = tb376fcNt36536EventChecksum(pkt);

    if (withStylus) {
        pkt[66] = TB376FC_STYLUS_FMT_PEN;
        putBe16(pkt + 67U, penRawX);
        putBe16(pkt + 69U, penRawY);
        putBe16(pkt + 71U, penPressure);
        pkt[73] = static_cast<uint8_t>(static_cast<int8_t>(12));
        pkt[74] = static_cast<uint8_t>(static_cast<int8_t>(-8));
        putBe16(pkt + 75U, penDist);
        pkt[77] = 0x00U;
        pkt[78] = 92U;
    }
}

static void testSuite8EndToEndSpiToHidAndStylus() {
    Tb376fcNt36536ViewportConfig vpCfg = tb376fcNt36536DefaultViewportConfig();
    vpCfg.topOffset = 0U;
    vpCfg.viewportWidth = 3504U;
    vpCfg.viewportHeight = 2190U;

    Tb376fcStylusConfig penCfg = tb376fcStylusDefaultConfig();
    Tb376fcStylusState penState{};
    tb376fcStylusStateInit(&penState);
    Tb376fcStylusPalmState palm{};
    tb376fcStylusPalmReset(&palm);
    Tb376fcTouchFilterHoldFilter hf{};
    tb376fcTouchFilterFilterReset(&hf);
    Sim24A446EventDriver drv{};

    Tb376fcTouchFilterHidContact prevDown[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
    uint8_t prevDownCount = 0U;

    auto runSpiStep = [&](const uint8_t pkt[TB376FC_NT36536_EVENT_BUF_BYTES],
                          uint64_t nowMs,
                          Tb376fcStylusHidEvent *outPenEv) -> Sim24A446CollectionEvent {
        Tb376fcNt36536EventFrame evt{};
        assert(tb376fcNt36536ParseEventPacketWithConfig(pkt, TB376FC_NT36536_EVENT_BUF_BYTES, &vpCfg, &evt) ==
               TB376FC_NT36536_OK);
        assert(evt.packetType == TB376FC_NT36536_PKT_NORMAL);

        // 1. Stylus decode (runs before finger pipeline, matching pollActiveEventOnce)
        std::memset(outPenEv, 0, sizeof(*outPenEv));
        Tb376fcStylusParsedPacket penPkt{};
        const Tb376fcStylusPktKind pk = tb376fcStylusParsePacket(pkt, TB376FC_NT36536_EVENT_BUF_BYTES, &penPkt);
        if (pk == TB376FC_STYLUS_PKT_COORD || pk == TB376FC_STYLUS_PKT_EXIT) {
            tb376fcStylusStepPacket(&penState, &penCfg, &penPkt, 270U, true, 3504U, 2190U, 0U,
                                    nowMs, nowMs * 1000000ULL, outPenEv);
            tb376fcStylusPalmSyncStylus(&palm, penState.inRange, penState.tipDown, nowMs);
        }

        // 2. Build active + lifted contact list
        Tb376fcTouchFilterHidContact rawContacts[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
        uint8_t rawAreas[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
        uint8_t rawCount = 0U;
        uint32_t curMask = 0U;
        for (uint8_t i = 0U; i < evt.fingerCount; ++i) {
            const uint8_t id = evt.fingers[i].id;
            const uint32_t bit = (1U << (id - 1U));
            if ((curMask & bit) != 0U) continue;
            curMask |= bit;
            rawContacts[rawCount] = {id, 1U, 0U, 0U, evt.fingers[i].dispX, evt.fingers[i].dispY};
            rawAreas[rawCount] = evt.fingers[i].touchMajor;
            rawCount++;
        }
        for (uint8_t p = 0U; p < prevDownCount; ++p) {
            const uint32_t bit = (1U << (prevDown[p].trackingId - 1U));
            if ((curMask & bit) == 0U && rawCount < TB376FC_TOUCH_FILTER_MAX_CONTACTS) {
                rawContacts[rawCount] = prevDown[p];
                rawContacts[rawCount].tipDown = 0U;
                rawAreas[rawCount] = 0U;
                rawCount++;
            }
        }

        // 3. Palm filter -> unified atomic multi-touch contact list
        Tb376fcStylusPalmContact pIn[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
        Tb376fcStylusPalmContact pOut[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
        uint8_t pOutCount = 0U;
        for (uint8_t i = 0U; i < rawCount; ++i) {
            pIn[i] = {rawContacts[i].trackingId, rawContacts[i].tipDown, i, 0U, rawAreas[i], 0U, {0U, 0U}};
        }
        tb376fcStylusPalmFilterStep(&palm, &penCfg, penState.inRange, penState.tipDown, nowMs,
                                    pIn, rawCount, pOut, &pOutCount, nullptr);

        Tb376fcTouchFilterHidContact hidContacts[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
        uint32_t cancelMask = 0U;
        for (uint8_t i = 0U; i < pOutCount; ++i) {
            hidContacts[i] = rawContacts[pOut[i].origIdx];
            if (pOut[i].cancelled != 0U) {
                hidContacts[i].tipDown = 0U;
                hidContacts[i].palmCancel = 1U;
                cancelMask |= (1U << (hidContacts[i].trackingId - 1U));
            }
        }

        // Update prevDown from physically down contacts
        prevDownCount = 0U;
        for (uint8_t i = 0U; i < rawCount; ++i) {
            if (rawContacts[i].tipDown != 0U) {
                prevDown[prevDownCount++] = rawContacts[i];
            }
        }

        Sim24A446CollectionEvent res{};
        if (pOutCount > 0U) {
            uint8_t dither = 0U;
            const int shouldEmit = tb376fcTouchFilterStepMultiTouchHold(
                &hf, 1U, 3504U, 2190U, hidContacts, pOutCount, &dither);
            if (shouldEmit != 0) {
                tb376fcTouchFilterMapContactsToHid(hidContacts, pOutCount, 3504U, 2190U, 270U,
                                                   TB376FC_TOUCH_FILTER_HID_LOG_MAX,
                                                   TB376FC_TOUCH_FILTER_HID_LOG_MAX, dither);
                uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
                size_t rptLen = 0U;
                assert(tb376fcTouchFilterBuildMultiTouchInputReport(hidContacts, pOutCount, rpt, sizeof(rpt), &rptLen) == 0);
                res = drv.handleReport(rpt, rptLen, cancelMask);
            }
        }
        return res;
    };

    uint8_t pkt[TB376FC_NT36536_EVENT_BUF_BYTES]{};
    Tb376fcStylusHidEvent penEv{};

    // Step 1: 4 fingers touch down via real NT36536 SPI packet
    const SpiFingerSpec f4[4] = {
        {1U, 1U, 5000U, 8000U, 10U},
        {2U, 1U, 9000U, 12000U, 10U},
        {3U, 1U, 13000U, 20000U, 10U},
        {4U, 1U, 17000U, 28000U, 10U},
    };
    buildNt36536SpiPacket(pkt, f4, 4U, false, 0U, 0U, 0U, 0U);
    auto ev = runSpiStep(pkt, 1000ULL, &penEv);
    assert(penEv.emit == 0U);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 4U && drv.activeTouchCount() == 4U);

    // Step 2: Fingers 2 and 4 lift in SPI packet while fingers 1 and 3 move
    const SpiFingerSpec f2[2] = {
        {1U, 2U, 5200U, 8200U, 10U},
        {3U, 2U, 13200U, 20400U, 10U},
    };
    buildNt36536SpiPacket(pkt, f2, 2U, false, 0U, 0U, 0U, 0U);
    ev = runSpiStep(pkt, 1008ULL, &penEv);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 4U && drv.activeTouchCount() == 2U);

    // Step 3: AP501U Stylus enters hover & tip-down in the SAME SPI packet while fingers 1 & 3 are still resting!
    buildNt36536SpiPacket(pkt, f2, 2U, true, 10950U, 17520U, 420U, 0U);
    ev = runSpiStep(pkt, 1016ULL, &penEv);
    // Stylus MUST emit clean tip-down event!
    assert(penEv.emit == 1U && penEv.range == 1U && penEv.touch == 1U);
    // Both resting fingers MUST cancel atomically in ONE touch report with Hand(3) + Cancel(0x80)!
    assert(ev.emitted && ev.touch == 0U && ev.childCount == 2U);
    assert((ev.eventMask & TB376FC_HID_DIG_EVT_CANCEL) != 0U);
    assert(ev.children[0].transducerType == 3U && ev.children[1].transducerType == 3U);
    assert(drv.activeTouchCount() == 0U);

    // Step 4: Resting fingers remain while stylus draws -> suppressed silently (zero touch reports!)
    buildNt36536SpiPacket(pkt, f2, 2U, true, 11100U, 17800U, 510U, 0U);
    ev = runSpiStep(pkt, 1024ULL, &penEv);
    assert(penEv.emit == 1U && penEv.touch == 1U);
    assert(!ev.emitted && drv.activeTouchCount() == 0U);

    // Step 5: Resting fingers lift + stylus exits hover (pkt[66]=0x00, no stylus coord -> use EXIT 0x05)
    buildNt36536SpiPacket(pkt, nullptr, 0U, false, 0U, 0U, 0U, 0U);
    pkt[66] = TB376FC_STYLUS_FMT_EXIT;
    ev = runSpiStep(pkt, 1040ULL, &penEv);
    assert(penEv.emit == 1U && penEv.range == 0U && penEv.touch == 0U);
    assert(!ev.emitted && drv.activeTouchCount() == 0U);

    // Step 6: After 200ms hover grace (t=1300ms), 2-finger pinch survives 36ms session defer and emits!
    buildNt36536SpiPacket(pkt, f2, 2U, false, 0U, 0U, 0U, 0U);
    ev = runSpiStep(pkt, 1300ULL, &penEv);
    assert(!ev.emitted);  // Deferred inside 10s stylus session
    ev = runSpiStep(pkt, 1340ULL, &penEv);
    assert(ev.emitted && ev.touch == 1U && ev.childCount == 2U && drv.activeTouchCount() == 2U);

    // Clean lift of both pinch fingers
    buildNt36536SpiPacket(pkt, nullptr, 0U, false, 0U, 0U, 0U, 0U);
    ev = runSpiStep(pkt, 1350ULL, &penEv);
    assert(ev.emitted && ev.touch == 0U && ev.childCount == 2U && drv.activeTouchCount() == 0U);

    // Step 7: Mid-frame display sleep right after tb376fcStylusPalmFilterStep() processes a lift:
    // restoring preStepDeliveredMask before sleep-cancel ensures the un-emitted lift's finger is
    // cancelled cleanly instead of remaining stuck down in IOHIDEventDriver!
    {
        const uint64_t tDown = 12000ULL;  // Outside 10s stylus session -> immediate delivery
        buildNt36536SpiPacket(pkt, f2, 2U, false, 0U, 0U, 0U, 0U);
        ev = runSpiStep(pkt, tDown, &penEv);
        assert(ev.emitted && ev.touch == 1U && ev.childCount == 2U && drv.activeTouchCount() == 2U);
        const uint32_t preStepDeliveredMask = palm.deliveredDownMask;
        assert(preStepDeliveredMask == ((1U << 0U) | (1U << 2U)));  // ids 1 & 3 delivered down

        // Next frame lifts id=1 while id=3 stays down -> palm step clears bit 0 from deliveredDownMask.
        Tb376fcStylusPalmContact pIn[2]{};
        pIn[0].trackingId = 1U; pIn[0].tipDown = 0U; pIn[0].origIdx = 0U; pIn[0].area = 10U;
        pIn[1].trackingId = 3U; pIn[1].tipDown = 1U; pIn[1].origIdx = 1U; pIn[1].area = 10U;
        Tb376fcStylusPalmContact pOut[2]{};
        uint8_t pOutCount = 0U;
        uint32_t supDelta = 0U;
        tb376fcStylusPalmFilterStep(&palm, &penCfg, 0U, 0U, tDown + 8ULL,
                                    pIn, 2U, pOut, &pOutCount, &supDelta);
        assert((palm.deliveredDownMask & (1U << 0U)) == 0U);  // Post-step mask already dropped id=1

        // Display sleeps before hidOut is emitted: restore preStepDeliveredMask and emit sleep cancel.
        palm.deliveredDownMask = preStepDeliveredMask;
        Tb376fcTouchFilterHidContact sleepCancel[2]{};
        uint8_t scCount = 0U;
        uint32_t scMask = 0U;
        const uint8_t prevIds[2] = {1U, 3U};
        for (uint8_t i = 0U; i < 2U; ++i) {
            const uint32_t bit = (1U << (prevIds[i] - 1U));
            if ((palm.deliveredDownMask & bit) == 0U) continue;
            sleepCancel[scCount++] = {prevIds[i], 0U, 1U, 0U, 1000U, 1000U};
            scMask |= bit;
        }
        assert(scCount == 2U && scMask == preStepDeliveredMask);
        uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
        size_t rptLen = 0U;
        assert(tb376fcTouchFilterBuildMultiTouchInputReport(sleepCancel, scCount, rpt, sizeof(rpt), &rptLen) == 0);
        ev = drv.handleReport(rpt, rptLen, scMask);
        assert(ev.emitted && ev.touch == 0U && ev.childCount == 2U && drv.activeTouchCount() == 0U);
        tb376fcStylusPalmReset(&palm);
    }

    assert(drv.stateOverloads == 0U && drv.zeroIdLookups == 0U);

    std::printf("[PASS] Suite 8: end-to-end NT36536 109B SPI -> multi-touch HID + concurrent AP501U stylus\n");
}

// ============================================================================
// Suite 9: Deterministic Touch Benchmark Profiles (5, 6, 10..15) & Trace Markers
// ============================================================================
struct BenchMarkerEvent {
    uint32_t scenarioId;
    uint32_t action;
    uint64_t aux;
    uint32_t atSimMs;
    uint32_t activeFingersAtMarker;
};

struct BenchTestHarness {
    Sim24A446EventDriver drv;
    uint32_t vpW;
    uint32_t vpH;
    uint32_t simMs;
    uint32_t stopAfterFrames;
    uint32_t framesSeen;
    uint32_t touchMarkerEmits;
    uint32_t invalidCoordCount;
    uint32_t invalidEdgeCount;
    uint32_t minPinchDistSq;
    uint32_t maxPinchDistSq;
    uint32_t markerCount;
    uint32_t phaseMarkerCount;
    uint32_t phaseCounts[8];
    BenchMarkerEvent markers[32];
};

static void benchTestEmitFrame(
    void *rawCtx,
    const Tb376fcBenchContact *contacts,
    uint8_t count,
    uint8_t edgeSwipe) {
    auto *h = static_cast<BenchTestHarness *>(rawCtx);
    assert(h != nullptr && contacts != nullptr && count >= 1U && count <= 2U);
    h->framesSeen++;

    Tb376fcTouchFilterHidContact hidContacts[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
    uint8_t activeCount = 0U;
    for (uint8_t i = 0U; i < count; ++i) {
        if (contacts[i].x >= h->vpW || contacts[i].y >= h->vpH) {
            h->invalidCoordCount++;
        }
        hidContacts[i].trackingId = contacts[i].trackingId;
        hidContacts[i].tipDown = contacts[i].tipDown ? 1U : 0U;
        hidContacts[i].palmCancel = 0U;
        hidContacts[i].reserved = 0U;
        hidContacts[i].x = contacts[i].x;
        hidContacts[i].y = contacts[i].y;
        if (contacts[i].tipDown != 0U) {
            activeCount++;
        }
    }
    if (count >= 2U && edgeSwipe != 0U) {
        h->invalidEdgeCount++;
    }
    if (count == 1U && edgeSwipe != 0U && contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
        if (tb376fcTouchFilterIsEdgeStart(contacts[0].y, h->vpH) == 0) {
            h->invalidEdgeCount++;
        }
    }
    if (count == 2U && activeCount == 2U) {
        const int32_t dx = static_cast<int32_t>(contacts[1].x) - static_cast<int32_t>(contacts[0].x);
        const int32_t dy = static_cast<int32_t>(contacts[1].y) - static_cast<int32_t>(contacts[0].y);
        const uint32_t distSq = static_cast<uint32_t>(dx * dx + dy * dy);
        if (distSq < h->minPinchDistSq) h->minPinchDistSq = distSq;
        if (distSq > h->maxPinchDistSq) h->maxPinchDistSq = distSq;
    }

    // Verify TOUCH_REPORT arg0/arg1 packing round-trip
    const uint32_t a0 = tb376fcBenchPackTouchArg0(contacts[0].x, contacts[0].y);
    const uint32_t a1 = tb376fcBenchPackTouchArg1(count, activeCount, contacts[0].status, edgeSwipe);
    assert(((a0 >> 16U) & 0xFFFFU) == contacts[0].x);
    assert((a0 & 0xFFFFU) == contacts[0].y);
    assert(((a1 >> 24U) & 0xFFU) == count);
    assert(((a1 >> 16U) & 0xFFU) == activeCount);
    assert(((a1 >> 8U) & 0xFFU) == contacts[0].status);
    assert((a1 & 0xFFU) == (edgeSwipe ? 1U : 0U));
    h->touchMarkerEmits++;

    tb376fcTouchFilterMapContactsToHid(
        hidContacts, count, h->vpW, h->vpH, 270U,
        TB376FC_TOUCH_FILTER_HID_LOG_MAX, TB376FC_TOUCH_FILTER_HID_LOG_MAX, 0U);
    uint8_t rpt[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
    size_t rptLen = 0U;
    assert(tb376fcTouchFilterBuildMultiTouchInputReport(
               hidContacts, count, rpt, sizeof(rpt), &rptLen) == 0);
    const Sim24A446CollectionEvent ev = h->drv.handleReport(rpt, rptLen, 0U);
    assert(ev.emitted);
    assert(ev.childCount == count);
}

static void benchTestSleepMs(void *rawCtx, uint32_t ms) {
    auto *h = static_cast<BenchTestHarness *>(rawCtx);
    h->simMs += ms;
}

static int benchTestShouldStop(void *rawCtx) {
    auto *h = static_cast<BenchTestHarness *>(rawCtx);
    return (h->stopAfterFrames != 0U && h->framesSeen >= h->stopAfterFrames) ? 1 : 0;
}

static void benchTestEmitMarker(void *rawCtx, uint32_t scenarioId, uint32_t action, uint64_t aux) {
    auto *h = static_cast<BenchTestHarness *>(rawCtx);
    if (action == TB376FC_BENCH_MARKER_PHASE) {
        h->phaseMarkerCount++;
        const uint8_t ph = tb376fcBenchPhaseFromAux(aux);
        assert(ph >= TB376FC_BENCH_PHASE_DOWN && ph <= TB376FC_BENCH_PHASE_IDLE);
        h->phaseCounts[ph]++;
        return;
    }
    assert(h->markerCount < 32U);
    h->markers[h->markerCount++] = {
        scenarioId, action, aux, h->simMs, h->drv.activeTouchCount()
    };
}

static void testSuite9BenchGestureProfiles() {
    // 1. Metadata & profile validation checks
    assert(tb376fcBenchIsSupportedProfile(TB376FC_BENCH_PROFILE_FULL_SUITE) == 1);
    assert(tb376fcBenchIsSupportedProfile(TB376FC_BENCH_PROFILE_PURE_SUITE) == 1);
    for (uint32_t p = 10U; p <= 15U; ++p) {
        assert(tb376fcBenchIsSupportedProfile(p) == 1);
        const uint32_t sid = tb376fcBenchProfileToScenario(p);
        assert(sid == (p - 9U));
        assert(std::strcmp(tb376fcBenchScenarioName(sid), "UNKNOWN") != 0);
        assert(tb376fcBenchScenarioNominalMs(sid) >= 9500U);
    }
    const uint32_t kInvalidProfiles[] = { 0U, 1U, 4U, 7U, 8U, 9U, 16U, 255U };
    for (uint32_t p : kInvalidProfiles) {
        assert(tb376fcBenchIsSupportedProfile(p) == 0);
        BenchTestHarness h{};
        h.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        h.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        Tb376fcBenchOps ops{ &h, h.vpW, h.vpH, benchTestEmitFrame, benchTestSleepMs,
                             benchTestShouldStop, benchTestEmitMarker,
                             nullptr, nullptr, nullptr, 0U, 0U };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, p, &st) == -1);
        assert(st.framesEmitted == 0U && st.markersEmitted == 0U && st.scenariosRun == 0U);
    }

    // 2. Full Suite (profile=5) and Pure Suite (profile=6): 5 scenarios in exact order 1..5
    const uint32_t kSuiteProfiles[2] = {
        TB376FC_BENCH_PROFILE_FULL_SUITE, TB376FC_BENCH_PROFILE_PURE_SUITE
    };
    for (uint32_t suiteProf : kSuiteProfiles) {
        BenchTestHarness h{};
        h.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        h.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        h.minPinchDistSq = 0xFFFFFFFFU;
        Tb376fcBenchOps ops{ &h, h.vpW, h.vpH, benchTestEmitFrame, benchTestSleepMs,
                             benchTestShouldStop, benchTestEmitMarker,
                             nullptr, nullptr, nullptr, 0U, 0U };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, suiteProf, &st) == 0);
        assert(st.aborted == 0U);
        assert(st.scenariosRun == 5U);
        assert(st.markersEmitted == 10U && h.markerCount == 10U);
        assert(st.phaseMarkersEmitted == h.phaseMarkerCount && h.phaseMarkerCount > 50U);
        assert(h.invalidCoordCount == 0U);
        assert(h.invalidEdgeCount == 0U);
        assert(h.drv.activeTouchCount() == 0U);
        assert(h.drv.stateOverloads == 0U && h.drv.zeroIdLookups == 0U);
        assert(h.touchMarkerEmits == st.framesEmitted && st.framesEmitted > 3000U);

        uint32_t totalActiveScenarioMs = 0U;
        for (uint32_t i = 0U; i < 5U; ++i) {
            const BenchMarkerEvent &mStart = h.markers[i * 2U];
            const BenchMarkerEvent &mEnd = h.markers[i * 2U + 1U];
            assert(mStart.scenarioId == (i + 1U) && mStart.action == TB376FC_BENCH_MARKER_START);
            assert(mEnd.scenarioId == (i + 1U) && mEnd.action == TB376FC_BENCH_MARKER_END);
            assert(mStart.activeFingersAtMarker == 0U);
            assert(mEnd.activeFingersAtMarker == 0U);
            assert(((mStart.aux >> 32U) & 0xFFFFFFFFULL) == suiteProf);
            assert(((mEnd.aux >> 56U) & 0xFFULL) == 0ULL);
            const uint32_t scenMs = mEnd.atSimMs - mStart.atSimMs;
            assert(scenMs == tb376fcBenchScenarioNominalMs(i + 1U));
            totalActiveScenarioMs += scenMs;
        }
        assert(totalActiveScenarioMs >= 58000U && totalActiveScenarioMs <= 62000U);
    }

    // 3. Individual scenario triggers (profile=10..15)
    for (uint32_t p = TB376FC_BENCH_PROFILE_HOME_SWIPE; p <= TB376FC_BENCH_PROFILE_PINCH_PAN; ++p) {
        BenchTestHarness h{};
        h.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        h.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        h.minPinchDistSq = 0xFFFFFFFFU;
        Tb376fcBenchOps ops{ &h, h.vpW, h.vpH, benchTestEmitFrame, benchTestSleepMs,
                             benchTestShouldStop, benchTestEmitMarker,
                             nullptr, nullptr, nullptr, 0U, 0U };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, p, &st) == 0);
        const uint32_t expectedSid = tb376fcBenchProfileToScenario(p);
        assert(st.scenariosRun == 1U && st.markersEmitted == 2U && h.markerCount == 2U);
        assert(st.phaseMarkersEmitted == h.phaseMarkerCount && h.phaseMarkerCount > 10U);
        assert(h.markers[0].scenarioId == expectedSid && h.markers[0].action == TB376FC_BENCH_MARKER_START);
        assert(h.markers[1].scenarioId == expectedSid && h.markers[1].action == TB376FC_BENCH_MARKER_END);
        assert(st.simulatedMs == tb376fcBenchScenarioNominalMs(expectedSid));
        assert(h.invalidCoordCount == 0U && h.invalidEdgeCount == 0U);
        assert(h.drv.activeTouchCount() == 0U);
        assert(h.drv.stateOverloads == 0U && h.drv.zeroIdLookups == 0U);

        if (p == TB376FC_BENCH_PROFILE_CONTROL_CENTER || p == TB376FC_BENCH_PROFILE_MULTITASK_SWITCH) {
            assert(st.edgeSwipeFrames > 200U);
        } else {
            assert(st.edgeSwipeFrames == 0U);
        }
        if (p == TB376FC_BENCH_PROFILE_PINCH_PAN) {
            assert(st.multiTouchFrames > 600U);
            assert(h.minPinchDistSq > 0U && h.maxPinchDistSq > (h.minPinchDistSq * 8U));
        } else {
            assert(st.multiTouchFrames == 0U);
        }
    }

    // 4. Mid-run stop cancellation during single-finger drag AND 2-finger pinch releases cleanly
    const uint32_t kAbortProfiles[2] = {
        TB376FC_BENCH_PROFILE_HOME_SWIPE, TB376FC_BENCH_PROFILE_PINCH_PAN
    };
    for (uint32_t p : kAbortProfiles) {
        BenchTestHarness h{};
        h.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        h.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        h.minPinchDistSq = 0xFFFFFFFFU;
        h.stopAfterFrames = 25U;
        Tb376fcBenchOps ops{ &h, h.vpW, h.vpH, benchTestEmitFrame, benchTestSleepMs,
                             benchTestShouldStop, benchTestEmitMarker,
                             nullptr, nullptr, nullptr, 0U, 0U };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, p, &st) == 0);
        assert(st.aborted == 1U);
        assert(h.drv.activeTouchCount() == 0U);  // Zero stuck contacts on abort!
        assert(h.markerCount == 2U);
        assert(h.markers[0].action == TB376FC_BENCH_MARKER_START);
        assert(h.markers[1].action == TB376FC_BENCH_MARKER_END);
        assert(((h.markers[1].aux >> 56U) & 0xFFULL) == 1ULL);
    }

    // 5. Pre-swipe physical contact cancellation + synchronized holdFilter_ reset during swipe/sleep interleaving
    {
        Sim24A446EventDriver drv{};
        Tb376fcTouchFilterHoldFilter hold{};
        tb376fcTouchFilterFilterReset(&hold);
        uint8_t reportBuf[TB376FC_TOUCH_FILTER_HID_REPORT_BYTES]{};
        size_t reportLen = 0U;

        // Pre-existing physical contact #4 down before CMD_SWIPE arrives -> cancelled cleanly on swipe entry
        Tb376fcTouchFilterHidContact physDown[1] = { { 4U, 1U, 0U, 0U, 1200U, 900U } };
        uint8_t dither = 0U;
        assert(tb376fcTouchFilterStepMultiTouchHold(&hold, true, 3504U, 2190U, physDown, 1U, &dither) == 1);
        assert(tb376fcTouchFilterBuildMultiTouchInputReport(physDown, 1U, reportBuf, sizeof(reportBuf), &reportLen) == 0);
        const Sim24A446CollectionEvent evDown = drv.handleReport(reportBuf, reportLen, 0U);
        assert(evDown.emitted && drv.activeTouchCount() == 1U);

        // cancelContactsForSleepLocked(true) lifts & cancels physical contact #4 and resets holdFilter_
        Tb376fcTouchFilterHidContact physCancel[1] = { { 4U, 0U, 1U, 0U, 1200U, 900U } };
        assert(tb376fcTouchFilterStepMultiTouchHold(&hold, true, 3504U, 2190U, physCancel, 1U, &dither) == 1);
        assert(tb376fcTouchFilterBuildMultiTouchInputReport(physCancel, 1U, reportBuf, sizeof(reportBuf), &reportLen) == 0);
        const Sim24A446CollectionEvent evCancel = drv.handleReport(reportBuf, reportLen, (1U << 3U));
        assert(evCancel.emitted);
        tb376fcTouchFilterFilterReset(&hold);
        assert(drv.activeTouchCount() == 0U);

        // Subsequent benchmark profile runs cleanly through holdFilter_ + HID report packing with interleaved resets
        BenchTestHarness h{};
        h.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        h.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        h.minPinchDistSq = 0xFFFFFFFFU;
        h.stopAfterFrames = 40U;
        struct SyncCtx {
            BenchTestHarness *h;
            Tb376fcTouchFilterHoldFilter *hold;
            uint32_t resets;
        } sctx{ &h, &hold, 0U };
        Tb376fcBenchOps ops{};
        ops.ctx = &sctx;
        ops.vpW = h.vpW;
        ops.vpH = h.vpH;
        ops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t edgeSwipe) {
            auto *sc = static_cast<SyncCtx *>(rawCtx);
            Tb376fcTouchFilterHidContact hc[TB376FC_TOUCH_FILTER_MAX_CONTACTS]{};
            for (uint8_t i = 0U; i < count; ++i) {
                hc[i] = { contacts[i].trackingId, contacts[i].tipDown, 0U, 0U, contacts[i].x, contacts[i].y };
            }
            uint8_t kd = 0U;
            (void)tb376fcTouchFilterStepMultiTouchHold(sc->hold, true, sc->h->vpW, sc->h->vpH, hc, count, &kd);
            benchTestEmitFrame(sc->h, contacts, count, edgeSwipe);
            if ((sc->h->framesSeen % 10U) == 0U) {
                // Simulates serialized sleep/reset boundary between locked emitHidReportEx calls
                tb376fcTouchFilterFilterReset(sc->hold);
                sc->resets++;
            }
        };
        ops.sleepMs = [](void *rawCtx, uint32_t ms) {
            benchTestSleepMs(static_cast<SyncCtx *>(rawCtx)->h, ms);
        };
        ops.shouldStop = [](void *rawCtx) -> int {
            return benchTestShouldStop(static_cast<SyncCtx *>(rawCtx)->h);
        };
        ops.emitMarker = [](void *rawCtx, uint32_t id, uint32_t act, uint64_t aux) {
            benchTestEmitMarker(static_cast<SyncCtx *>(rawCtx)->h, id, act, aux);
        };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, TB376FC_BENCH_PROFILE_HOME_SWIPE, &st) == 0);
        assert(sctx.resets >= 3U);
        assert(h.drv.activeTouchCount() == 0U);
    }

    // 6. Deterministic VERTICAL_SCROLL left-sidebar trajectory & FULL_SUITE pre-Settings Home-return
    {
        struct VScrollRec {
            uint32_t vpW;
            uint32_t vpH;
            uint32_t simMs;
            uint32_t strokeCount;
            int32_t curStartY;
            int32_t curPrevY;
            uint8_t inStroke;
            int64_t partANetDy;
            int64_t partBNetDy;
            int64_t upTravel;
            int64_t downTravel;
            int32_t strokeFirstMoveDir[32];
            uint32_t strokeHasDir[32];
        } vrec{};
        vrec.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        vrec.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        const uint16_t kExpectedSidebarX =
            static_cast<uint16_t>((vrec.vpW * TB376FC_BENCH_SETTINGS_SIDEBAR_X_PCT) / 100U);
        const uint16_t kTopY = static_cast<uint16_t>((vrec.vpH * 20U) / 100U);
        const uint16_t kBotY = static_cast<uint16_t>((vrec.vpH * 82U) / 100U);

        Tb376fcBenchOps vops{};
        vops.ctx = &vrec;
        vops.vpW = vrec.vpW;
        vops.vpH = vrec.vpH;
        vops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t edgeSwipe) {
            auto *r = static_cast<VScrollRec *>(rawCtx);
            assert(count == 1U);
            assert(edgeSwipe == 0U);
            const uint16_t expX =
                static_cast<uint16_t>((r->vpW * TB376FC_BENCH_SETTINGS_SIDEBAR_X_PCT) / 100U);
            const uint16_t topY = static_cast<uint16_t>((r->vpH * 20U) / 100U);
            const uint16_t botY = static_cast<uint16_t>((r->vpH * 82U) / 100U);
            assert(contacts[0].x == expX);
            assert(contacts[0].y >= topY && contacts[0].y <= botY);
            const int32_t y = static_cast<int32_t>(contacts[0].y);
            if (contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
                assert(!r->inStroke);
                r->inStroke = 1U;
                r->curStartY = y;
                r->curPrevY = y;
            } else {
                assert(r->inStroke);
                const int32_t dy = y - r->curPrevY;
                if (dy < 0) r->upTravel += static_cast<int64_t>(-dy);
                if (dy > 0) r->downTravel += static_cast<int64_t>(dy);
                if (r->strokeCount < 32U && !r->strokeHasDir[r->strokeCount] && dy != 0) {
                    r->strokeFirstMoveDir[r->strokeCount] = (dy < 0) ? -1 : 1;
                    r->strokeHasDir[r->strokeCount] = 1U;
                }
                r->curPrevY = y;
                if (contacts[0].status == TB376FC_BENCH_TOUCH_RELEASE) {
                    const int64_t net = static_cast<int64_t>(y - r->curStartY);
                    if (r->strokeCount < 2U) {
                        r->partANetDy += net;
                    } else {
                        r->partBNetDy += net;
                    }
                    r->strokeCount++;
                    r->inStroke = 0U;
                }
            }
        };
        vops.sleepMs = [](void *rawCtx, uint32_t ms) {
            static_cast<VScrollRec *>(rawCtx)->simMs += ms;
        };
        Tb376fcBenchRunStats vst{};
        assert(tb376fcBenchRunProfile(&vops, TB376FC_BENCH_PROFILE_VERTICAL_SCROLL, &vst) == 0);
        assert(!vrec.inStroke);
        assert(kExpectedSidebarX >= (vrec.vpW * 12U) / 100U && kExpectedSidebarX <= (vrec.vpW * 16U) / 100U);
        assert(kTopY < kBotY);
        assert(vrec.strokeCount == 18U);  // 2 balanced oscillation passes + 8*2 alternating flicks
        assert(vrec.strokeFirstMoveDir[0] == -1 && vrec.strokeFirstMoveDir[1] == 1);
        assert(vrec.partANetDy == 0);
        assert(vrec.partBNetDy == 0);
        assert(vrec.upTravel > 0 && vrec.upTravel == vrec.downTravel);

        // Verify FULL_SUITE emits Home-return swipe + settle BEFORE Dock[0] Settings tap
        struct PreSettingsRec {
            uint32_t vpW;
            uint32_t vpH;
            uint32_t simMs;
            uint8_t inGap;
            uint8_t inVScroll;
            uint32_t homeSwipeStarts;
            uint32_t homeSwipeEnds;
            uint32_t homeSwipeEndMs;
            uint32_t dockTapStarts;
            uint32_t dockTapStartMs;
            uint32_t dockTapEnds;
            uint32_t dockTapEndMs;
            uint32_t vscrollStartMs;
            uint32_t vscrollFrames;
        } prec{};
        prec.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        prec.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        Tb376fcBenchOps fops{};
        fops.ctx = &prec;
        fops.vpW = prec.vpW;
        fops.vpH = prec.vpH;
        fops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t edgeSwipe) {
            auto *p = static_cast<PreSettingsRec *>(rawCtx);
            assert(count == 1U);
            if (p->inGap) {
                const uint16_t cx = static_cast<uint16_t>(p->vpW / 2U);
                const uint16_t botY = static_cast<uint16_t>(p->vpH - 24U);
                const uint16_t topY = static_cast<uint16_t>(p->vpH / 4U);
                if (edgeSwipe == 1U && contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
                    assert(p->dockTapStarts == 0U);  // Home-return MUST precede Dock[0] tap!
                    assert(contacts[0].x == cx && contacts[0].y == botY);
                    p->homeSwipeStarts++;
                } else if (edgeSwipe == 1U && contacts[0].status == TB376FC_BENCH_TOUCH_RELEASE) {
                    assert(contacts[0].x == cx && contacts[0].y == topY);
                    p->homeSwipeEnds++;
                    p->homeSwipeEndMs = p->simMs;
                } else if (edgeSwipe == 0U && contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
                    assert(p->homeSwipeEnds == 1U);  // Home-return MUST finish before Dock[0] tap!
                    assert(contacts[0].x == TB376FC_BENCH_DOCK_SETTINGS_X);
                    assert(contacts[0].y == TB376FC_BENCH_DOCK_SETTINGS_Y);
                    p->dockTapStarts++;
                    p->dockTapStartMs = p->simMs;
                } else if (edgeSwipe == 0U && contacts[0].status == TB376FC_BENCH_TOUCH_RELEASE) {
                    p->dockTapEnds++;
                    p->dockTapEndMs = p->simMs;
                }
            } else if (p->inVScroll) {
                const uint16_t expX =
                    static_cast<uint16_t>((p->vpW * TB376FC_BENCH_SETTINGS_SIDEBAR_X_PCT) / 100U);
                assert(contacts[0].x == expX);
                p->vscrollFrames++;
            }
        };
        fops.sleepMs = [](void *rawCtx, uint32_t ms) {
            static_cast<PreSettingsRec *>(rawCtx)->simMs += ms;
        };
        fops.emitMarker = [](void *rawCtx, uint32_t sid, uint32_t action, uint64_t /*aux*/) {
            auto *p = static_cast<PreSettingsRec *>(rawCtx);
            if (sid == TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH && action == TB376FC_BENCH_MARKER_END) {
                p->inGap = 1U;
            } else if (sid == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL && action == TB376FC_BENCH_MARKER_START) {
                p->inGap = 0U;
                p->inVScroll = 1U;
                p->vscrollStartMs = p->simMs;
            } else if (sid == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL && action == TB376FC_BENCH_MARKER_END) {
                p->inVScroll = 0U;
            }
        };
        Tb376fcBenchRunStats fst{};
        assert(tb376fcBenchRunProfile(&fops, TB376FC_BENCH_PROFILE_FULL_SUITE, &fst) == 0);
        assert(prec.homeSwipeStarts == 1U && prec.homeSwipeEnds == 1U);
        assert(prec.dockTapStarts == 1U && prec.dockTapEnds == 1U);
        assert((prec.dockTapStartMs - prec.homeSwipeEndMs) >= TB376FC_BENCH_HOME_RETURN_SETTLE_MS);
        assert((prec.vscrollStartMs - prec.dockTapEndMs) >= TB376FC_BENCH_SETTINGS_OPEN_SETTLE_MS);
        assert(prec.vscrollFrames > 1000U);
    }

    std::printf("[PASS] Suite 9: deterministic benchmark gesture profiles (5, 6, 10..15), 2-finger pinch/pan & abort safety\n");
}

// ============================================================================
// Suite 10: 120.00 Hz (8333 us) Deadline-Tracked Pacing & Stall Resync Proof
// ============================================================================
struct PacedBenchHarness {
    uint64_t clockTicks;      // Simulated 24 MHz ARM Generic Timer (24 ticks/us)
    uint32_t emitWorkTicks;   // Simulated emitHidReportEx + handleReport cost
    uint32_t wakeSlopTicks;   // Simulated XNU timer coalescing wakeup overshoot
    uint32_t stepCalls;
    uint32_t activeMovePairs;
    uint64_t activeMoveSumTicks;
    uint64_t lastActiveFrameTicks;
    uint8_t prevTipDown;
};

static uint64_t pacedNowTicks(void *rawCtx) {
    return static_cast<PacedBenchHarness *>(rawCtx)->clockTicks;
}

static uint64_t pacedUsToTicks(void * /*rawCtx*/, uint32_t us) {
    return static_cast<uint64_t>(us) * 24ULL;  // Exact 24 MHz SM8735 cntvct_el0
}

static void pacedDelayUntil(void *rawCtx, uint64_t deadlineTicks) {
    auto *h = static_cast<PacedBenchHarness *>(rawCtx);
    h->stepCalls++;
    if (deadlineTicks > h->clockTicks) {
        // Simulate realistic varying XNU timer coalescing (+750..1150 us)
        const uint64_t jitterTicks = static_cast<uint64_t>((h->stepCalls * 37U) % 401U) * 24ULL;
        h->clockTicks = deadlineTicks + h->wakeSlopTicks + jitterTicks;
    }
}

static void pacedSleepMs(void *rawCtx, uint32_t ms) {
    auto *h = static_cast<PacedBenchHarness *>(rawCtx);
    h->clockTicks += static_cast<uint64_t>(ms) * 24000ULL;
    h->prevTipDown = 0U;
}

static void pacedEmitFrame(
    void *rawCtx,
    const Tb376fcBenchContact *contacts,
    uint8_t count,
    uint8_t /*edgeSwipe*/) {
    auto *h = static_cast<PacedBenchHarness *>(rawCtx);
    assert(count >= 1U);
    const uint64_t ts = h->clockTicks;
    const uint8_t down = contacts[0].tipDown;
    if (down != 0U && h->prevTipDown != 0U) {
        h->activeMovePairs++;
        h->activeMoveSumTicks += (ts - h->lastActiveFrameTicks);
    }
    h->lastActiveFrameTicks = ts;
    h->prevTipDown = down;
    h->clockTicks += h->emitWorkTicks;
}

static void testSuite10DeadlinePacing120Hz() {
    // 1. Step ms -> us mapping
    assert(tb376fcBenchStepMsToUs(8U) == 8333U);
    assert(tb376fcBenchStepMsToUs(7U) == 7000U);
    assert(tb376fcBenchStepMsToUs(16U) == 16000U);
    assert(tb376fcBenchStepMsToUs(25U) == 25000U);
    assert(tb376fcBenchStepMsToUs(0U) == 0U);

    // 2. Zero cumulative drift over 200 steps under simulated 1 ms XNU timer coalescing
    {
        const uint64_t kStepTicks = 8333ULL * 24ULL;  // 199,992 ticks @ 24 MHz
        uint64_t now = 24000000ULL;
        const uint64_t t0 = now;
        Tb376fcBenchPacer p{};
        tb376fcBenchPacerStart(&p, now, kStepTicks, 8U, 8333U);
        assert(p.active == 1U);

        for (uint32_t i = 0U; i < 200U; ++i) {
            now += 150ULL * 24ULL;  // 150 us handleReport execution time
            uint64_t dl = 0ULL;
            const int needSleep = tb376fcBenchPacerNextDeadline(&p, now, &dl);
            assert(needSleep == 1);
            assert(dl == t0 + (static_cast<uint64_t>(i + 1U) * kStepTicks));
            // Simulate 800..1150 us XNU timer coalescing overshoot on every wakeup
            const uint64_t slopUs = 800ULL + ((i * 53ULL) % 351ULL);
            now = dl + (slopUs * 24ULL);
        }
        assert(p.resyncCount == 0U);
        assert(p.lateStepCount == 0U);
        // Total elapsed time for 200 steps MUST equal 200 * 8.333 ms + last wakeup slop (zero drift!)
        const uint64_t totalTicks = now - t0;
        const uint64_t idealTicks = 200ULL * kStepTicks;
        assert(totalTicks >= idealTicks && (totalTicks - idealTicks) <= (1200ULL * 24ULL));
    }

    // 3. Mild 1..2 step overrun recovers phase without resync; >2 steps late resyncs cleanly
    {
        const uint64_t kStepTicks = 8333ULL * 24ULL;
        uint64_t now = 1000000ULL;
        Tb376fcBenchPacer p{};
        tb376fcBenchPacerStart(&p, now, kStepTicks, 8U, 8333U);
        uint64_t dl = 0ULL;
        assert(tb376fcBenchPacerNextDeadline(&p, now, &dl) == 1);
        assert(dl == 1000000ULL + kStepTicks);

        // Mild +1.4-step overrun (<= 2 steps late): no resync, skips sleep once, re-locks phase
        const uint64_t mildLateNow = dl + (kStepTicks * 14ULL) / 10ULL;
        assert(tb376fcBenchPacerNextDeadline(&p, mildLateNow, &dl) == 0);
        assert(p.resyncCount == 0U && p.lateStepCount == 1U);
        assert(dl == 1000000ULL + 2ULL * kStepTicks);
        // Next step resumes sleeping cleanly to 3 * kStepTicks
        assert(tb376fcBenchPacerNextDeadline(&p, mildLateNow + 1000ULL, &dl) == 1);
        assert(dl == 1000000ULL + 3ULL * kStepTicks);

        // Severe +3.5-step stall (> 2 steps late): resyncs nextDeadlineTicks = now before +stepTicks
        const uint64_t stalledNow = dl + (kStepTicks * 35ULL) / 10ULL;
        assert(tb376fcBenchPacerNextDeadline(&p, stalledNow, &dl) == 1);
        assert(p.resyncCount == 1U);
        assert(dl == stalledNow + kStepTicks);

        // Early wakeup (now < nextDeadlineTicks) causes zero underflow or resync
        assert(tb376fcBenchPacerNextDeadline(&p, dl - 5000ULL, &dl) == 1);
        assert(p.resyncCount == 1U);

        // Near-UINT64_MAX overflow guard (UBSan clean)
        Tb376fcBenchPacer ov{};
        tb376fcBenchPacerStart(&ov, UINT64_MAX - 100ULL, kStepTicks, 8U, 8333U);
        assert(tb376fcBenchPacerNextDeadline(&ov, UINT64_MAX - 50ULL, &dl) == 1);
        assert(dl == UINT64_MAX);
    }

    // 4. End-to-end paced HOME_SWIPE (10), FULL_SUITE (5), and PINCH_PAN (15) prove 120.00 Hz cadence
    const uint32_t kPacedProfiles[3] = {
        TB376FC_BENCH_PROFILE_HOME_SWIPE,
        TB376FC_BENCH_PROFILE_FULL_SUITE,
        TB376FC_BENCH_PROFILE_PINCH_PAN
    };
    for (uint32_t prof : kPacedProfiles) {
        PacedBenchHarness ph{};
        ph.clockTicks = 24000000ULL;
        ph.emitWorkTicks = 150U * 24U;   // 150 us HID dispatch work
        ph.wakeSlopTicks = 750U * 24U;   // +750..1150 us XNU coalescing slop
        Tb376fcBenchOps ops{};
        ops.ctx = &ph;
        ops.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        ops.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        ops.emitFrame = pacedEmitFrame;
        ops.sleepMs = pacedSleepMs;
        ops.nowTicks = pacedNowTicks;
        ops.usToTicks = pacedUsToTicks;
        ops.delayUntil = pacedDelayUntil;

        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, prof, &st) == 0);
        assert(st.aborted == 0U);
        assert(st.pacedSteps > 1000U);
        assert(st.pacerResyncs == 0U);
        assert(st.pacerLateSteps == 0U);
        assert(ph.activeMovePairs > 900U);

        // Average active touch interval across entire profile must sit squarely at 8333 us (~120.00 Hz),
        // never drifting toward 9140 us (110.7 Hz)! (Allow tiny margin for 7 ms fast-dismiss flicks in profile=5.)
        const uint64_t avgIntervalUs = (ph.activeMoveSumTicks / ph.activeMovePairs) / 24ULL;
        if (prof == TB376FC_BENCH_PROFILE_FULL_SUITE) {
            assert(avgIntervalUs >= 8200ULL && avgIntervalUs <= 8380ULL);
        } else {
            assert(avgIntervalUs >= 8320ULL && avgIntervalUs <= 8350ULL);
        }
    }

    std::printf("[PASS] Suite 10: 120.00 Hz (8333 us) deadline pacing, coalescing drift cancellation & >2-step stall resync\n");
}

// ============================================================================
// Suite 11: Fixed Point-Space Dock[0] Targeting (3504/2880/2560),
//           Phase Sub-Markers (incl. Multitask CONSTANT_HOLD & Today View),
//           and Coordinate Digest Determinism
// ============================================================================
static void testSuite11DockTargetingPhaseMarkersAndDigest() {
    // 1. Logical display resolution boot-arg helper (mirrors NativeLegacyDisplay)
    {
        uint32_t w = 0U, h = 0U;
        tb376fcBenchResolveLogicalDisplayDims(0U, 2U, 1U, 3504U, 2190U, &w, &h);
        assert(w == 3504U && h == 2190U);
        tb376fcBenchResolveLogicalDisplayDims(2U, 2U, 1U, 3504U, 2190U, &w, &h);
        assert(w == 2880U && h == 1800U);
        tb376fcBenchResolveLogicalDisplayDims(1U, 2U, 1U, 3504U, 2190U, &w, &h);
        assert(w == 2560U && h == 1600U);
        // Fail-closed when scanout != 2, relocReady == 0, or unsupported scale mode
        tb376fcBenchResolveLogicalDisplayDims(2U, 1U, 1U, 3504U, 2190U, &w, &h);
        assert(w == 3504U && h == 2190U);
        tb376fcBenchResolveLogicalDisplayDims(2U, 2U, 0U, 3504U, 2190U, &w, &h);
        assert(w == 3504U && h == 2190U);
        tb376fcBenchResolveLogicalDisplayDims(99U, 2U, 1U, 3504U, 2190U, &w, &h);
        assert(w == 3504U && h == 2190U);
    }

    // 2. Exact Dock[0] (Settings) logical & touch-panel targeting at 3504x2190, 2880x1800, 2560x1600
    {
        struct DockCase {
            uint32_t dispW;
            uint32_t dispH;
            int32_t wantLogX;
            int32_t wantLogY;
            int32_t boxX0;
            int32_t boxX1;
            int32_t boxY0;
            int32_t boxY1;
            int32_t safariX0;
            int32_t wantPanelX;
            int32_t wantPanelY;
        };
        // Measured from 02_tag01_home_static_2880x1800.png and frame02_tag1_home_static.png (3504x2190):
        // Settings box = [dispW/2 - 700 .. dispW/2 - 565] x [dispH - 191 .. dispH - 56]; Safari starts at dispW/2 - 525.
        const DockCase kCases[3] = {
            { 3504U, 2190U, 1120, 2066, 1052, 1187, 1999, 2134, 1227, 1120, 2066 },
            { 2880U, 1800U,  808, 1676,  740,  875, 1609, 1744,  915,  983, 2039 },
            { 2560U, 1600U,  648, 1476,  580,  715, 1409, 1544,  755,  887, 2020 },
        };
        uint64_t nativeScenarioDigest = 0ULL;
        uint64_t nativeAllDigest = 0ULL;

        for (const DockCase &tc : kCases) {
            int32_t lx = 0, ly = 0;
            tb376fcBenchComputeDockSettingsLogical(tc.dispW, tc.dispH, &lx, &ly);
            assert(lx == tc.wantLogX && ly == tc.wantLogY);
            assert(lx >= tc.boxX0 && lx <= tc.boxX1 && lx < tc.safariX0);
            assert(ly >= tc.boxY0 && ly <= tc.boxY1);

            // Direct logical viewport (dispW==0 -> defaults to vpW)
            int32_t directX = 0, directY = 0;
            tb376fcBenchComputeDockSettingsTouch(0U, 0U, tc.dispW, tc.dispH, &directX, &directY);
            assert(directX == tc.wantLogX && directY == tc.wantLogY);

            // Scaled DPU display mapped onto 3504x2190 physical touch panel
            int32_t px = 0, py = 0;
            tb376fcBenchComputeDockSettingsTouch(
                tc.dispW, tc.dispH, TB376FC_BENCH_DEFAULT_VP_W, TB376FC_BENCH_DEFAULT_VP_H, &px, &py);
            assert(px == tc.wantPanelX && py == tc.wantPanelY);
            // Verify HID normalized round-trip lands within <=1 px of exact Settings center
            const int32_t rtLogX = static_cast<int32_t>(
                ((static_cast<int64_t>(px) * static_cast<int64_t>(tc.dispW)) +
                 static_cast<int64_t>(TB376FC_BENCH_DEFAULT_VP_W / 2U)) /
                static_cast<int64_t>(TB376FC_BENCH_DEFAULT_VP_W));
            const int32_t rtLogY = static_cast<int32_t>(
                ((static_cast<int64_t>(py) * static_cast<int64_t>(tc.dispH)) +
                 static_cast<int64_t>(TB376FC_BENCH_DEFAULT_VP_H / 2U)) /
                static_cast<int64_t>(TB376FC_BENCH_DEFAULT_VP_H));
            assert(rtLogX >= tc.wantLogX - 1 && rtLogX <= tc.wantLogX + 1);
            assert(rtLogY >= tc.wantLogY - 1 && rtLogY <= tc.wantLogY + 1);
            assert(rtLogX >= tc.boxX0 && rtLogX <= tc.boxX1 && rtLogX < tc.safariX0);
            assert(rtLogY >= tc.boxY0 && rtLogY <= tc.boxY1);

            // End-to-end FULL_SUITE (profile=5) emits the exact Dock[0] tap while leaving Scenarios 1..5 unchanged
            struct DockCapture {
                uint8_t inGap;
                uint8_t capturedTap;
                uint16_t tapX;
                uint16_t tapY;
                uint32_t idlePhaseCount;
            } cap{};
            Tb376fcBenchOps ops{};
            ops.ctx = &cap;
            ops.vpW = TB376FC_BENCH_DEFAULT_VP_W;
            ops.vpH = TB376FC_BENCH_DEFAULT_VP_H;
            ops.dispW = tc.dispW;
            ops.dispH = tc.dispH;
            ops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t edgeSwipe) {
                auto *c = static_cast<DockCapture *>(rawCtx);
                assert(count == 1U);
                if (c->inGap && edgeSwipe == 0U && contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
                    c->capturedTap = 1U;
                    c->tapX = contacts[0].x;
                    c->tapY = contacts[0].y;
                }
            };
            ops.emitMarker = [](void *rawCtx, uint32_t sid, uint32_t action, uint64_t aux) {
                auto *c = static_cast<DockCapture *>(rawCtx);
                if (sid == TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH && action == TB376FC_BENCH_MARKER_END) {
                    c->inGap = 1U;
                } else if (sid == TB376FC_BENCH_SCENARIO_VERTICAL_SCROLL && action == TB376FC_BENCH_MARKER_START) {
                    c->inGap = 0U;
                } else if (action == TB376FC_BENCH_MARKER_PHASE &&
                           tb376fcBenchPhaseFromAux(aux) == TB376FC_BENCH_PHASE_IDLE) {
                    c->idlePhaseCount++;
                }
            };
            Tb376fcBenchRunStats st{};
            assert(tb376fcBenchRunProfile(&ops, TB376FC_BENCH_PROFILE_FULL_SUITE, &st) == 0);
            assert(cap.capturedTap == 1U);
            assert(static_cast<int32_t>(cap.tapX) == tc.wantPanelX);
            assert(static_cast<int32_t>(cap.tapY) == tc.wantPanelY);
            assert(st.dockSettingsX == tc.wantPanelX && st.dockSettingsY == tc.wantPanelY);
            assert(cap.idlePhaseCount == 4U);  // Inter-scenario settles after Scenarios 1..4
            if (tc.dispW == 3504U) {
                nativeScenarioDigest = st.scenarioCoordDigest;
                nativeAllDigest = st.coordDigest;
                assert(nativeScenarioDigest != TB376FC_BENCH_DIGEST_INIT);
            } else {
                // Scenarios 1..5 coordinates are 100% identical; only pre-Scenario-5 Dock[0] tap changed!
                assert(st.scenarioCoordDigest == nativeScenarioDigest);
                assert(st.coordDigest != nativeAllDigest);
            }
        }
    }

    // 3. Multitask (profile=13) phase sub-markers: verify exact 52-step stationary CONSTANT_HOLD x 3 reps
    {
        struct MtPhaseCtx {
            uint8_t curPhase;
            uint8_t curSubstep;
            uint16_t curRep;
            uint32_t holdMarkers;
            uint32_t holdMoveFrames;
            uint32_t holdNonZeroDelta;
            uint32_t ascentMoveFrames;
            uint32_t easeMoveFrames;
            uint32_t phaseCounts[8];
            uint8_t hasPrev;
            uint16_t prevX;
            uint16_t prevY;
            uint64_t manualDigest;
        } mctx{};
        mctx.manualDigest = TB376FC_BENCH_DIGEST_INIT;

        Tb376fcBenchOps ops{};
        ops.ctx = &mctx;
        ops.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        ops.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        ops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t edgeSwipe) {
            auto *c = static_cast<MtPhaseCtx *>(rawCtx);
            assert(count == 1U);
            const uint8_t act = contacts[0].tipDown ? 1U : 0U;
            c->manualDigest = tb376fcBenchDigestUpdateU32(
                c->manualDigest, tb376fcBenchPackTouchArg0(contacts[0].x, contacts[0].y));
            c->manualDigest = tb376fcBenchDigestUpdateU32(
                c->manualDigest, tb376fcBenchPackTouchArg1(count, act, contacts[0].status, edgeSwipe));
            if (contacts[0].status == TB376FC_BENCH_TOUCH_MOVE) {
                if (c->curPhase == TB376FC_BENCH_PHASE_CONSTANT_HOLD &&
                    c->curSubstep == TB376FC_BENCH_SUBSTEP_MT_HOLD) {
                    c->holdMoveFrames++;
                    if (c->hasPrev && (contacts[0].x != c->prevX || contacts[0].y != c->prevY)) {
                        c->holdNonZeroDelta++;
                    }
                } else if (c->curPhase == TB376FC_BENCH_PHASE_DRAG &&
                           c->curSubstep == TB376FC_BENCH_SUBSTEP_MT_ASCENT) {
                    c->ascentMoveFrames++;
                } else if (c->curPhase == TB376FC_BENCH_PHASE_DRAG &&
                           c->curSubstep == TB376FC_BENCH_SUBSTEP_MT_EASE_OUT) {
                    c->easeMoveFrames++;
                }
            }
            c->prevX = contacts[0].x;
            c->prevY = contacts[0].y;
            c->hasPrev = (contacts[0].status != TB376FC_BENCH_TOUCH_RELEASE) ? 1U : 0U;
        };
        ops.emitMarker = [](void *rawCtx, uint32_t sid, uint32_t action, uint64_t aux) {
            auto *c = static_cast<MtPhaseCtx *>(rawCtx);
            assert(sid == TB376FC_BENCH_SCENARIO_MULTITASK_SWITCH);
            if (action == TB376FC_BENCH_MARKER_PHASE) {
                const uint8_t ph = tb376fcBenchPhaseFromAux(aux);
                const uint8_t sub = tb376fcBenchSubstepFromAux(aux);
                const uint16_t rep = tb376fcBenchRepFromAux(aux);
                const uint16_t prof = tb376fcBenchProfileFromAux(aux);
                assert(ph >= TB376FC_BENCH_PHASE_DOWN && ph <= TB376FC_BENCH_PHASE_IDLE);
                assert(prof == TB376FC_BENCH_PROFILE_MULTITASK_SWITCH);
                assert(std::strcmp(tb376fcBenchPhaseName(ph), "NONE") != 0);
                c->curPhase = ph;
                c->curSubstep = sub;
                c->curRep = rep;
                c->phaseCounts[ph]++;
                if (ph == TB376FC_BENCH_PHASE_CONSTANT_HOLD && sub == TB376FC_BENCH_SUBSTEP_MT_HOLD) {
                    assert(rep == c->holdMarkers);
                    c->holdMarkers++;
                }
            }
        };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, TB376FC_BENCH_PROFILE_MULTITASK_SWITCH, &st) == 0);
        assert(mctx.holdMarkers == 3U);
        assert(mctx.holdMoveFrames == 3U * 52U);
        assert(mctx.holdNonZeroDelta == 0U);
        assert(mctx.ascentMoveFrames == 3U * 32U);
        assert(mctx.easeMoveFrames == 3U * 14U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_DOWN] > 0U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_DRAG] > 0U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_CONSTANT_HOLD] >= 3U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_RELEASE] > 0U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_INERTIA] == 3U);
        assert(mctx.phaseCounts[TB376FC_BENCH_PHASE_TRANSITION] == 9U);
        assert(st.coordDigest == mctx.manualDigest);
        assert(st.scenarioCoordDigest == mctx.manualDigest);
    }

    // 4. Today View (profile=12) substep labeling: OPEN / SCRUB / FLICK_UP / FLICK_DOWN / RETURN_LEFT
    {
        struct TodayCtx {
            uint8_t curPhase;
            uint8_t curSubstep;
            uint16_t curFlags;
            uint32_t substepDragMoves[8];
            uint32_t dragSubstepSeq[32];
            uint32_t dragSubstepSeqLen;
            int32_t returnStartX;
            int32_t returnEndX;
            uint32_t returnLeftCount;
        } tctx{};

        Tb376fcBenchOps ops{};
        ops.ctx = &tctx;
        ops.vpW = TB376FC_BENCH_DEFAULT_VP_W;
        ops.vpH = TB376FC_BENCH_DEFAULT_VP_H;
        ops.emitFrame = [](void *rawCtx, const Tb376fcBenchContact *contacts, uint8_t count, uint8_t /*edgeSwipe*/) {
            auto *c = static_cast<TodayCtx *>(rawCtx);
            assert(count == 1U);
            if (c->curPhase == TB376FC_BENCH_PHASE_DRAG && c->curSubstep < 8U &&
                contacts[0].status == TB376FC_BENCH_TOUCH_MOVE) {
                c->substepDragMoves[c->curSubstep]++;
            }
            if (c->curSubstep == TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT) {
                if (contacts[0].status == TB376FC_BENCH_TOUCH_ENTER) {
                    c->returnStartX = static_cast<int32_t>(contacts[0].x);
                } else if (contacts[0].status == TB376FC_BENCH_TOUCH_RELEASE) {
                    c->returnEndX = static_cast<int32_t>(contacts[0].x);
                    assert(c->returnEndX < c->returnStartX);
                    c->returnLeftCount++;
                }
            }
        };
        ops.emitMarker = [](void *rawCtx, uint32_t sid, uint32_t action, uint64_t aux) {
            auto *c = static_cast<TodayCtx *>(rawCtx);
            assert(sid == TB376FC_BENCH_SCENARIO_TODAY_VIEW);
            if (action == TB376FC_BENCH_MARKER_PHASE) {
                const uint8_t ph = tb376fcBenchPhaseFromAux(aux);
                const uint8_t sub = tb376fcBenchSubstepFromAux(aux);
                const uint16_t flg = tb376fcBenchFlagsFromAux(aux);
                c->curPhase = ph;
                c->curSubstep = sub;
                c->curFlags = flg;
                if (ph == TB376FC_BENCH_PHASE_DRAG) {
                    assert(c->dragSubstepSeqLen < 32U);
                    c->dragSubstepSeq[c->dragSubstepSeqLen++] = sub;
                    if (sub == TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT) {
                        assert((flg & TB376FC_BENCH_PHASE_FLAG_DIR_NEG) != 0U);
                    }
                }
            }
        };
        Tb376fcBenchRunStats st{};
        assert(tb376fcBenchRunProfile(&ops, TB376FC_BENCH_PROFILE_TODAY_VIEW, &st) == 0);
        assert(tctx.dragSubstepSeqLen == 10U);
        const uint32_t kWantOrder[5] = {
            TB376FC_BENCH_SUBSTEP_TODAY_OPEN,
            TB376FC_BENCH_SUBSTEP_TODAY_SCRUB,
            TB376FC_BENCH_SUBSTEP_TODAY_FLICK_UP,
            TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN,
            TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT
        };
        for (uint32_t rep = 0U; rep < 2U; ++rep) {
            for (uint32_t k = 0U; k < 5U; ++k) {
                assert(tctx.dragSubstepSeq[rep * 5U + k] == kWantOrder[k]);
            }
        }
        assert(tctx.substepDragMoves[TB376FC_BENCH_SUBSTEP_TODAY_OPEN] == 2U * 34U);
        assert(tctx.substepDragMoves[TB376FC_BENCH_SUBSTEP_TODAY_RETURN_LEFT] == 2U * 34U);
        assert(tctx.substepDragMoves[TB376FC_BENCH_SUBSTEP_TODAY_FLICK_UP] == 2U * 24U);
        assert(tctx.substepDragMoves[TB376FC_BENCH_SUBSTEP_TODAY_FLICK_DOWN] == 2U * 24U);
        assert(tctx.substepDragMoves[TB376FC_BENCH_SUBSTEP_TODAY_SCRUB] == 2U * (30U + 3U * 2U * 34U));
        assert(tctx.returnLeftCount == 2U);
    }

    // 5. Coordinate digest determinism across repeated runs and uniqueness across profiles
    {
        const uint32_t kProfs[7] = {
            TB376FC_BENCH_PROFILE_FULL_SUITE,
            TB376FC_BENCH_PROFILE_HOME_SWIPE,
            TB376FC_BENCH_PROFILE_CONTROL_CENTER,
            TB376FC_BENCH_PROFILE_TODAY_VIEW,
            TB376FC_BENCH_PROFILE_MULTITASK_SWITCH,
            TB376FC_BENCH_PROFILE_VERTICAL_SCROLL,
            TB376FC_BENCH_PROFILE_PINCH_PAN
        };
        uint64_t digests[7]{};
        for (size_t idx = 0U; idx < 7U; ++idx) {
            Tb376fcBenchOps ops{};
            ops.vpW = TB376FC_BENCH_DEFAULT_VP_W;
            ops.vpH = TB376FC_BENCH_DEFAULT_VP_H;
            ops.emitFrame = [](void *, const Tb376fcBenchContact *, uint8_t, uint8_t) {};
            Tb376fcBenchRunStats st1{}, st2{};
            assert(tb376fcBenchRunProfile(&ops, kProfs[idx], &st1) == 0);
            assert(tb376fcBenchRunProfile(&ops, kProfs[idx], &st2) == 0);
            assert(st1.coordDigest != TB376FC_BENCH_DIGEST_INIT);
            assert(st1.coordDigest == st2.coordDigest);
            assert(st1.scenarioCoordDigest == st2.scenarioCoordDigest);
            digests[idx] = st1.coordDigest;
            for (size_t prev = 0U; prev < idx; ++prev) {
                assert(digests[idx] != digests[prev]);
            }
        }
    }

    std::printf("[PASS] Suite 11: Dock[0] @2x point-space targeting (3504/2880/2560), phase sub-markers & digest determinism\n");
}

}  // namespace

int main() {
    testSuite1DescriptorParsing();
    testSuite2ParallelReportPacking();
    testSuite3OutOfOrderLiftsAndTransitions();
    testSuite4PerContactPalmCancel();
    testSuite5SingleFingerHoldIsolation();
    testSuite6RotationMapping();
    testSuite7StylusPalmConcurrency();
    testSuite8EndToEndSpiToHidAndStylus();
    testSuite9BenchGestureProfiles();
    testSuite10DeadlinePacing120Hz();
    testSuite11DockTargetingPhaseMarkersAndDigest();
    std::printf("ALL 11 MULTI-TOUCH & BENCHMARK GESTURE SUITES PASSED!\n");
    return 0;
}
