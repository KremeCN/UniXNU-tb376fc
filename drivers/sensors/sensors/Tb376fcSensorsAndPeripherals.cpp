// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Xiaoxin Pad Pro 13 (Lenovo TB376FC, Qualcomm SM8735 / TUNAP)
// Sensors & HID Peripherals (Hall SmartCover, NT36536 Stylus, QSH Accel/Gyro/ALS, Pogo Kbd)
// Target: iPadOS 27.0.1 (24A446, xnu-12377.121.6, arm64e), -mgeneral-regs-only (0 FP/SIMD).

#ifndef TB376FC_HID2_HOST_TEST
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
#include "OriginalHidDeviceABI.h"
#include "OriginalHidEventDriverABI.h"
#endif
#else
#include <cstring>
#endif

#include "Tb376fcSensorsAndPeripherals.h"
#include "Tb376fcAlsColor.h"

extern "C" {

// 1. Hall SmartCover HID Report Descriptor (31 bytes, NO 0x0C/0x40)
// Exact 24A446 backboardd BKSmartCoverHIDEventProcessor match:
//   Service: DeviceUsagePage=0xFF00, DeviceUsage=0x29, Built-In=true
//   Single HES flap sensor: UsagePage=0xFF09, Usage=0x01 (supportedHES=0x1 -> triggerMask=0x1, maybeMask=0)
const uint8_t tb376fc_hid2_hall_report_descriptor[TB376FC_HID2_HALL_DESC_BYTES] = {
    0x06U, 0x00U, 0xFFU, // Usage Page (Apple Vendor = 0xFF00)
    0x09U, 0x29U,        // Usage (Smart Cover = 0x0029)
    0xA1U, 0x01U,        // Collection (Application)
    0x85U, 0x01U,        //   Report ID (1)
    0x06U, 0x09U, 0xFFU, //   Usage Page (AppleVendorSmartCover = 0xFF09)
    0x15U, 0x00U,        //   Logical Minimum (0)
    0x25U, 0x01U,        //   Logical Maximum (1)
    0x75U, 0x01U,        //   Report Size (1)
    0x95U, 0x01U,        //   Report Count (1)
    0x09U, 0x01U,        //   Usage (HES Flap 1 = 0x01)
    0x81U, 0x02U,        //   Input (Data, Var, Abs) [1 bit]
    0x75U, 0x07U,        //   Report Size (7)
    0x95U, 0x01U,        //   Report Count (1)
    0x81U, 0x03U,        //   Input (Const, Var, Abs) [7 bits pad]
    0xC0U                // End Collection
};

// 2. Novatek NT36536 Active Stylus Digitizer Pen (0x0D/0x02) HID Report Descriptors (110 bytes)
// Default SAFE_GOP viewport (3504 x 1590 -> X max 3503 = 0x0DAF, Y max 1589 = 0x0635):
const uint8_t tb376fc_hid2_stylus_report_descriptor[TB376FC_HID2_STYLUS_DESC_BYTES] = {
    0x05U, 0x0DU,             // Usage Page (Digitizer = 0x0D)
    0x09U, 0x02U,             // Usage (Pen = 0x02)
    0xA1U, 0x01U,             // Collection (Application)
    0x85U, 0x02U,             //   Report ID (2)
    0x09U, 0x20U,             //   Usage (Stylus = 0x20)
    0xA1U, 0x00U,             //   Collection (Physical)
    0x15U, 0x00U,             //     Logical Minimum (0)
    0x25U, 0x01U,             //     Logical Maximum (1)
    0x75U, 0x01U,             //     Report Size (1)
    0x95U, 0x06U,             //     Report Count (6)
    0x09U, 0x42U,             //     Usage (Tip Switch = 0x42)
    0x09U, 0x44U,             //     Usage (Barrel Switch = 0x44)
    0x09U, 0x3CU,             //     Usage (Invert = 0x3C)
    0x09U, 0x45U,             //     Usage (Eraser = 0x45)
    0x09U, 0x32U,             //     Usage (In Range = 0x32)
    0x09U, 0x5AU,             //     Usage (Secondary Barrel Switch = 0x5A)
    0x81U, 0x02U,             //     Input (Data, Var, Abs) [6 bits]
    0x75U, 0x02U,             //     Report Size (2)
    0x95U, 0x01U,             //     Report Count (1)
    0x81U, 0x03U,             //     Input (Const, Var, Abs) [2 bits pad]
    0x05U, 0x01U,             //     Usage Page (Generic Desktop = 0x01)
    0x26U, 0xAFU, 0x0DU,      //     Logical Maximum (3503)
    0x75U, 0x10U,             //     Report Size (16)
    0x95U, 0x01U,             //     Report Count (1)
    0x09U, 0x30U,             //     Usage (X = 0x30)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x26U, 0x35U, 0x06U,      //     Logical Maximum (1589 = SAFE_GOP Y max)
    0x09U, 0x31U,             //     Usage (Y = 0x31)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x0DU,             //     Usage Page (Digitizer = 0x0D)
    0x26U, 0xFFU, 0x0FU,      //     Logical Maximum (4095)
    0x09U, 0x30U,             //     Usage (Tip Pressure = 0x30)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x15U, 0xA6U,             //     Logical Minimum (-90)
    0x25U, 0x5AU,             //     Logical Maximum (+90)
    0x75U, 0x08U,             //     Report Size (8)
    0x95U, 0x02U,             //     Report Count (2)
    0x09U, 0x3DU,             //     Usage (X Tilt = 0x3D)
    0x09U, 0x3EU,             //     Usage (Y Tilt = 0x3E)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x01U,             //     Usage Page (Generic Desktop = 0x01)
    0x15U, 0x00U,             //     Logical Minimum (0)
    0x26U, 0xFFU, 0x03U,      //     Logical Maximum (1023)
    0x75U, 0x10U,             //     Report Size (16)
    0x95U, 0x01U,             //     Report Count (1)
    0x09U, 0x32U,             //     Usage (Z = 0x32)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x06U,             //     Usage Page (Generic Device Controls = 0x06)
    0x25U, 0x64U,             //     Logical Maximum (100)
    0x75U, 0x08U,             //     Report Size (8)
    0x09U, 0x20U,             //     Usage (Battery Strength = 0x20)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0xC0U,                    //   End Collection (Physical)
    0xC0U                     // End Collection (Application)
};

// Full-panel viewport (3504 x 2190 -> X max 3503 = 0x0DAF, Y max 2189 = 0x088D):
const uint8_t tb376fc_hid2_stylus_full_panel_report_descriptor[TB376FC_HID2_STYLUS_DESC_BYTES] = {
    0x05U, 0x0DU,             // Usage Page (Digitizer = 0x0D)
    0x09U, 0x02U,             // Usage (Pen = 0x02)
    0xA1U, 0x01U,             // Collection (Application)
    0x85U, 0x02U,             //   Report ID (2)
    0x09U, 0x20U,             //   Usage (Stylus = 0x20)
    0xA1U, 0x00U,             //   Collection (Physical)
    0x15U, 0x00U,             //     Logical Minimum (0)
    0x25U, 0x01U,             //     Logical Maximum (1)
    0x75U, 0x01U,             //     Report Size (1)
    0x95U, 0x06U,             //     Report Count (6)
    0x09U, 0x42U,             //     Usage (Tip Switch = 0x42)
    0x09U, 0x44U,             //     Usage (Barrel Switch = 0x44)
    0x09U, 0x3CU,             //     Usage (Invert = 0x3C)
    0x09U, 0x45U,             //     Usage (Eraser = 0x45)
    0x09U, 0x32U,             //     Usage (In Range = 0x32)
    0x09U, 0x5AU,             //     Usage (Secondary Barrel Switch = 0x5A)
    0x81U, 0x02U,             //     Input (Data, Var, Abs) [6 bits]
    0x75U, 0x02U,             //     Report Size (2)
    0x95U, 0x01U,             //     Report Count (1)
    0x81U, 0x03U,             //     Input (Const, Var, Abs) [2 bits pad]
    0x05U, 0x01U,             //     Usage Page (Generic Desktop = 0x01)
    0x26U, 0xAFU, 0x0DU,      //     Logical Maximum (3503)
    0x75U, 0x10U,             //     Report Size (16)
    0x95U, 0x01U,             //     Report Count (1)
    0x09U, 0x30U,             //     Usage (X = 0x30)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x26U, 0x8DU, 0x08U,      //     Logical Maximum (2189 = FULL_PANEL Y max)
    0x09U, 0x31U,             //     Usage (Y = 0x31)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x0DU,             //     Usage Page (Digitizer = 0x0D)
    0x26U, 0xFFU, 0x0FU,      //     Logical Maximum (4095)
    0x09U, 0x30U,             //     Usage (Tip Pressure = 0x30)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x15U, 0xA6U,             //     Logical Minimum (-90)
    0x25U, 0x5AU,             //     Logical Maximum (+90)
    0x75U, 0x08U,             //     Report Size (8)
    0x95U, 0x02U,             //     Report Count (2)
    0x09U, 0x3DU,             //     Usage (X Tilt = 0x3D)
    0x09U, 0x3EU,             //     Usage (Y Tilt = 0x3E)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x01U,             //     Usage Page (Generic Desktop = 0x01)
    0x15U, 0x00U,             //     Logical Minimum (0)
    0x26U, 0xFFU, 0x03U,      //     Logical Maximum (1023)
    0x75U, 0x10U,             //     Report Size (16)
    0x95U, 0x01U,             //     Report Count (1)
    0x09U, 0x32U,             //     Usage (Z = 0x32)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0x05U, 0x06U,             //     Usage Page (Generic Device Controls = 0x06)
    0x25U, 0x64U,             //     Logical Maximum (100)
    0x75U, 0x08U,             //     Report Size (8)
    0x09U, 0x20U,             //     Usage (Battery Strength = 0x20)
    0x81U, 0x02U,             //     Input (Data, Var, Abs)
    0xC0U,                    //   End Collection (Physical)
    0xC0U                     // End Collection (Application)
};

// 3. QSH / GLINK Sensor Hub (Accel 3D + Orientation + Gyro 3D + ALS) HID Descriptor (145 bytes)
const uint8_t tb376fc_hid2_qsh_report_descriptor[TB376FC_HID2_QSH_DESC_BYTES] = {
    0x05U, 0x20U,                         // Usage Page (Sensor = 0x20)
    0x09U, 0x01U,                         // Usage (Sensor = 0x01)
    0xA1U, 0x01U,                         // Collection (Application)
    // Report ID 1: Accelerometer 3D (mg, UnitExp -3) + AppleVendorMotion (0xFF0C) Orientation
    0x85U, 0x01U,                         //   Report ID (1)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x73U,                         //   Usage (Motion: Accelerometer 3D = 0x73)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x0DU,                         //     Unit Exponent (-3)
    0x16U, 0x80U, 0xC1U,                  //     Logical Minimum (-16000)
    0x26U, 0x80U, 0x3EU,                  //     Logical Maximum (+16000)
    0x75U, 0x10U,                         //     Report Size (16)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0x53U, 0x04U,                  //     Usage (Acceleration Axis X = 0x0453)
    0x0AU, 0x54U, 0x04U,                  //     Usage (Acceleration Axis Y = 0x0454)
    0x0AU, 0x55U, 0x04U,                  //     Usage (Acceleration Axis Z = 0x0455)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs)
    0x55U, 0x00U,                         //     Unit Exponent (0)
    0x06U, 0x0CU, 0xFFU,                  //     Usage Page (AppleVendorMotion = 0xFF0C)
    0x15U, 0x00U,                         //     Logical Minimum (0)
    0x25U, 0x01U,                         //     Logical Maximum (1)
    0x75U, 0x01U,                         //     Report Size (1)
    0x95U, 0x07U,                         //     Report Count (7)
    0x19U, 0x64U,                         //     Usage Minimum (DeviceOrientationTypeAmbiguous = 0x64)
    0x29U, 0x6AU,                         //     Usage Maximum (DeviceOrientationTypeFaceDown = 0x6A)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs)
    0x75U, 0x01U,                         //     Report Size (1)
    0x95U, 0x01U,                         //     Report Count (1)
    0x81U, 0x03U,                         //     Input (Const, Var, Abs)
    0xC0U,                                //   End Collection (Physical)
    // Report ID 2: Gyrometer 3D (mdps, UnitExp -3)
    0x85U, 0x02U,                         //   Report ID (2)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x76U,                         //   Usage (Motion: Gyrometer 3D = 0x76)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x0DU,                         //     Unit Exponent (-3)
    0x17U, 0x00U, 0xF8U, 0xC2U, 0xFFU,    //     Logical Minimum (-4000000)
    0x27U, 0x00U, 0x08U, 0x3DU, 0x00U,    //     Logical Maximum (+4000000)
    0x75U, 0x20U,                         //     Report Size (32)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0x57U, 0x04U,                  //     Usage (Angular Velocity X = 0x0457)
    0x0AU, 0x58U, 0x04U,                  //     Usage (Angular Velocity Y = 0x0458)
    0x0AU, 0x59U, 0x04U,                  //     Usage (Angular Velocity Z = 0x0459)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs)
    0xC0U,                                //   End Collection (Physical)
    // Report ID 3: Ambient Light Sensor (lux + CCT + CIE xy)
    0x85U, 0x03U,                         //   Report ID (3)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x41U,                         //   Usage (Light: Ambient Light = 0x41)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x00U,                         //     Unit Exponent (0)
    0x15U, 0x00U,                         //     Logical Minimum (0)
    0x27U, 0x40U, 0x0DU, 0x03U, 0x00U,    //     Logical Maximum (200000)
    0x75U, 0x20U,                         //     Report Size (32)
    0x95U, 0x01U,                         //     Report Count (1)
    0x0AU, 0xD1U, 0x04U,                  //     Usage (Illuminance = 0x04D1)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs)
    0x26U, 0x30U, 0x75U,                  //     Logical Maximum (30000)
    0x75U, 0x10U,                         //     Report Size (16)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0xD2U, 0x04U,                  //     Usage (Color Temperature = 0x04D2)
    0x0AU, 0xD4U, 0x04U,                  //     Usage (Chromaticity X = 0x04D4)
    0x0AU, 0xD5U, 0x04U,                  //     Usage (Chromaticity Y = 0x04D5)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs)
    0xC0U,                                //   End Collection (Physical)
    0xC0U                                 // End Collection (Application)
};

// 3b. baseline AppleVendor Accelerometer (0xFF00/0x03) + 3D Accel (0x20/0x73) + AppleVendorMotion Orientation (0xFF0C: 0x64..0x6A)
// Matches CoreMotion CLAccelerometer, backboardd BKAccelerometerManager (0xFF00/0x03), and IOHIDEventDriver (65 bytes, NO 0x0C/0x40).
const uint8_t tb376fc_hid2_orient_accel_report_descriptor[TB376FC_HID2_ORIENT_ACCEL_DESC_BYTES] = {
    0x06U, 0x00U, 0xFFU,                  // Usage Page (Apple Vendor = 0xFF00)
    0x09U, 0x03U,                         // Usage (Accelerometer = 0x03)
    0xA1U, 0x01U,                         // Collection (Application)
    0x85U, 0x01U,                         //   Report ID (1)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x73U,                         //   Usage (Motion: Accelerometer 3D = 0x73)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x0DU,                         //     Unit Exponent (-3 -> milli-g)
    0x16U, 0x80U, 0xC1U,                  //     Logical Minimum (-16000)
    0x26U, 0x80U, 0x3EU,                  //     Logical Maximum (+16000)
    0x75U, 0x10U,                         //     Report Size (16)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0x53U, 0x04U,                  //     Usage (Acceleration Axis X = 0x0453)
    0x0AU, 0x54U, 0x04U,                  //     Usage (Acceleration Axis Y = 0x0454)
    0x0AU, 0x55U, 0x04U,                  //     Usage (Acceleration Axis Z = 0x0455)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [48 bits]
    0x55U, 0x00U,                         //     Unit Exponent (0)
    0x06U, 0x0CU, 0xFFU,                  //     Usage Page (AppleVendorMotion = 0xFF0C)
    0x15U, 0x00U,                         //     Logical Minimum (0)
    0x25U, 0x01U,                         //     Logical Maximum (1)
    0x75U, 0x01U,                         //     Report Size (1)
    0x95U, 0x07U,                         //     Report Count (7)
    0x19U, 0x64U,                         //     Usage Minimum (DeviceOrientationTypeAmbiguous = 0x64)
    0x29U, 0x6AU,                         //     Usage Maximum (DeviceOrientationTypeFaceDown = 0x6A)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [7 bits]
    0x75U, 0x01U,                         //     Report Size (1)
    0x95U, 0x01U,                         //     Report Count (1)
    0x81U, 0x03U,                         //     Input (Const, Var, Abs) [1 bit pad]
    0xC0U,                                //   End Collection (Physical)
    // Feature Report ID 1: Sensor Properties (ReportInterval 0x030E, ReportLatency 0x031A, MaxFIFOEvents 0x031B) [30 bytes]
    0x55U, 0x00U,                         //   Unit Exponent (0)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x15U, 0x00U,                         //   Logical Minimum (0)
    0x27U, 0xFFU, 0xFFU, 0xFFU, 0x7FU,    //   Logical Maximum (0x7FFFFFFF)
    0x75U, 0x20U,                         //   Report Size (32)
    0x95U, 0x01U,                         //   Report Count (1)
    0x0AU, 0x0EU, 0x03U,                  //   Usage (Property: Report Interval = 0x030E)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1AU, 0x03U,                  //   Usage (Property: Report Latency = 0x031A)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1BU, 0x03U,                  //   Usage (Property: Max FIFO Events = 0x031B)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0xC0U                                 // End Collection (Application)
};

// 3c. Dedicated Sensor DeviceOrientation HID Descriptor (0x0020/0x008A -> 0xFF0C 0x64..0x6A + 0xFF15/0x0002 8B Timestamp + 0x20/0x030E Feature, 88 bytes)
// Matches CoreMotion CLOrientationNotifier CLIoHidInterface({0x0020, 0x008A}) + sensorTimeFromHidChildEvent(0xFF15/0x0002, 8B) in 24A446!
// AppleVendor Message (0xFF00/0x0023) Physical Collection triggers IOHIDEventDriver::parseVendorMessageElement -> ChildVendorMessage (+0x178),
// which dispatchEvent() appends as children[0] of kIOHIDEventTypeOrientation so CoreMotion deliverOrientation(sensorTs > lastTs) accepts it!
const uint8_t tb376fc_hid2_device_orient_report_descriptor[TB376FC_HID2_DEVICE_ORIENT_DESC_BYTES] = {
    0x05U, 0x20U,                         // Usage Page (Sensor = 0x20)
    0x09U, 0x8AU,                         // Usage (Orientation: Device Orientation = 0x8A)
    0xA1U, 0x01U,                         // Collection (Application)
    0x85U, 0x01U,                         //   Report ID (1)
    0x06U, 0x0CU, 0xFFU,                  //   Usage Page (AppleVendorMotion = 0xFF0C)
    0x15U, 0x00U,                         //   Logical Minimum (0)
    0x25U, 0x01U,                         //   Logical Maximum (1)
    0x75U, 0x01U,                         //   Report Size (1)
    0x95U, 0x07U,                         //   Report Count (7)
    0x19U, 0x64U,                         //   Usage Minimum (DeviceOrientationTypeAmbiguous = 0x64)
    0x29U, 0x6AU,                         //   Usage Maximum (DeviceOrientationTypeFaceDown = 0x6A)
    0x81U, 0x02U,                         //   Input (Data, Var, Abs) [7 bits]
    0x75U, 0x01U,                         //   Report Size (1)
    0x95U, 0x01U,                         //   Report Count (1)
    0x81U, 0x03U,                         //   Input (Const, Var, Abs) [1 bit pad]
    0x06U, 0x00U, 0xFFU,                  //   Usage Page (AppleVendor = 0xFF00)
    0x09U, 0x23U,                         //   Usage (Message = 0x0023)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x06U, 0x15U, 0xFFU,                  //     Usage Page (AppleVendorSensor = 0xFF15)
    0x09U, 0x02U,                         //     Usage (Timestamp = 0x0002)
    0x15U, 0x00U,                         //     Logical Minimum (0)
    0x26U, 0xFFU, 0x00U,                  //     Logical Maximum (255)
    0x75U, 0x40U,                         //     Report Size (64 bits = 8-byte uint64_t LE)
    0x95U, 0x01U,                         //     Report Count (1)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [8-byte OSData ChildVendorMessage]
    0xC0U,                                //   End Collection (Physical)
    // Feature Report ID 1: Sensor Properties (ReportInterval 0x030E, ReportLatency 0x031A, MaxFIFOEvents 0x031B) [30 bytes]
    0x55U, 0x00U,                         //   Unit Exponent (0)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x15U, 0x00U,                         //   Logical Minimum (0)
    0x27U, 0xFFU, 0xFFU, 0xFFU, 0x7FU,    //   Logical Maximum (0x7FFFFFFF)
    0x75U, 0x20U,                         //   Report Size (32)
    0x95U, 0x01U,                         //   Report Count (1)
    0x0AU, 0x0EU, 0x03U,                  //   Usage (Property: Report Interval = 0x030E)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1AU, 0x03U,                  //   Usage (Property: Report Latency = 0x031A)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1BU, 0x03U,                  //   Usage (Property: Max FIFO Events = 0x031B)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0xC0U                                 // End Collection (Application)
};

// 3d. CoreMotion CLGyro AppleVendor Gyro HID Descriptor (0xFF00/0x09 -> 0x20/0x76 Gyrometer 3D 0x0457..0x0459 + 0x20/0x030E Feature, 72 bytes)
const uint8_t tb376fc_hid2_orient_gyro_report_descriptor[TB376FC_HID2_ORIENT_GYRO_DESC_BYTES] = {
    0x06U, 0x00U, 0xFFU,                  // Usage Page (Apple Vendor = 0xFF00)
    0x09U, 0x09U,                         // Usage (Gyro = 0x09)
    0xA1U, 0x01U,                         // Collection (Application)
    0x85U, 0x01U,                         //   Report ID (1)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x76U,                         //   Usage (Motion: Gyrometer 3D = 0x76)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x0EU,                         //     Unit Exponent (-2 -> 0.01 deg/s = 10 mdps, range +-327.67 dps)
    0x16U, 0x01U, 0x80U,                  //     Logical Minimum (-32767)
    0x26U, 0xFFU, 0x7FU,                  //     Logical Maximum (+32767)
    0x75U, 0x10U,                         //     Report Size (16)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0x57U, 0x04U,                  //     Usage (Angular Velocity X = 0x0457)
    0x0AU, 0x58U, 0x04U,                  //     Usage (Angular Velocity Y = 0x0458)
    0x0AU, 0x59U, 0x04U,                  //     Usage (Angular Velocity Z = 0x0459)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [48 bits]
    0xC0U,                                //   End Collection (Physical)
    // Feature Report ID 1: Sensor Properties (ReportInterval 0x030E, ReportLatency 0x031A, MaxFIFOEvents 0x031B) [30 bytes]
    0x55U, 0x00U,                         //   Unit Exponent (0)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x15U, 0x00U,                         //   Logical Minimum (0)
    0x27U, 0xFFU, 0xFFU, 0xFFU, 0x7FU,    //   Logical Maximum (0x7FFFFFFF)
    0x75U, 0x20U,                         //   Report Size (32)
    0x95U, 0x01U,                         //   Report Count (1)
    0x0AU, 0x0EU, 0x03U,                  //   Usage (Property: Report Interval = 0x030E)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1AU, 0x03U,                  //   Usage (Property: Report Latency = 0x031A)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1BU, 0x03U,                  //   Usage (Property: Max FIFO Events = 0x031B)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0xC0U                                 // End Collection (Application)
};

// 3e. Dedicated AppleVendor Ambient Light Sensor HID Descriptor (0xFF00/0x04 -> 0x20/0x41 ALS + 0x20/0x030E Feature, 83 bytes)
const uint8_t tb376fc_hid2_als_report_descriptor[TB376FC_HID2_ALS_DESC_BYTES] = {
    0x06U, 0x00U, 0xFFU,                  // Usage Page (Apple Vendor = 0xFF00)
    0x09U, 0x04U,                         // Usage (Ambient Light Sensor = 0x04)
    0xA1U, 0x01U,                         // Collection (Application)
    0x85U, 0x01U,                         //   Report ID (1)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x09U, 0x41U,                         //   Usage (Light: Ambient Light = 0x41)
    0xA1U, 0x00U,                         //   Collection (Physical)
    0x55U, 0x00U,                         //     Unit Exponent (0)
    0x15U, 0x00U,                         //     Logical Minimum (0)
    0x27U, 0x40U, 0x0DU, 0x03U, 0x00U,    //     Logical Maximum (200000 lux)
    0x75U, 0x20U,                         //     Report Size (32)
    0x95U, 0x01U,                         //     Report Count (1)
    0x0AU, 0xD1U, 0x04U,                  //     Usage (Illuminance = 0x04D1)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [32 bits]
    0x26U, 0x30U, 0x75U,                  //     Logical Maximum (30000)
    0x75U, 0x10U,                         //     Report Size (16)
    0x95U, 0x03U,                         //     Report Count (3)
    0x0AU, 0xD2U, 0x04U,                  //     Usage (Color Temperature = 0x04D2)
    0x0AU, 0xD4U, 0x04U,                  //     Usage (Chromaticity X = 0x04D4)
    0x0AU, 0xD5U, 0x04U,                  //     Usage (Chromaticity Y = 0x04D5)
    0x81U, 0x02U,                         //     Input (Data, Var, Abs) [48 bits]
    0xC0U,                                //   End Collection (Physical)
    // Feature Report ID 1: Sensor Properties (ReportInterval 0x030E, ReportLatency 0x031A, MaxFIFOEvents 0x031B) [30 bytes]
    0x55U, 0x00U,                         //   Unit Exponent (0)
    0x05U, 0x20U,                         //   Usage Page (Sensor = 0x20)
    0x15U, 0x00U,                         //   Logical Minimum (0)
    0x27U, 0xFFU, 0xFFU, 0xFFU, 0x7FU,    //   Logical Maximum (0x7FFFFFFF)
    0x75U, 0x20U,                         //   Report Size (32)
    0x95U, 0x01U,                         //   Report Count (1)
    0x0AU, 0x0EU, 0x03U,                  //   Usage (Property: Report Interval = 0x030E)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1AU, 0x03U,                  //   Usage (Property: Report Latency = 0x031A)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0x0AU, 0x1BU, 0x03U,                  //   Usage (Property: Max FIFO Events = 0x031B)
    0xB1U, 0x02U,                         //   Feature (Data, Var, Abs)
    0xC0U                                 // End Collection (Application)
};

// 4. Pogo Magnetic Keyboard + Media (NO 0x0C/0x40!) + Trackpad HID Descriptor (153 bytes)
const uint8_t tb376fc_hid2_pogo_report_descriptor[TB376FC_HID2_POGO_DESC_BYTES] = {
    // ID 1: Standard 6KRO Keyboard (0x01 / 0x06)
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
    // ID 2: Consumer Hotkeys (0x0C / 0x01 — Consumer Menu 0x40 strictly ABSENT)
    0x05U, 0x0CU,       // Usage Page (Consumer = 0x0C)
    0x09U, 0x01U,       // Usage (Consumer Control = 0x01)
    0xA1U, 0x01U,       // Collection (Application)
    0x85U, 0x02U,       //   Report ID (2)
    0x15U, 0x00U,       //   Logical Minimum (0)
    0x25U, 0x01U,       //   Logical Maximum (1)
    0x75U, 0x01U,       //   Report Size (1)
    0x95U, 0x07U,       //   Report Count (7)
    0x09U, 0x6FU,       //   Usage (Brightness Increment = 0x6F)
    0x09U, 0x70U,       //   Usage (Brightness Decrement = 0x70)
    0x09U, 0xCDU,       //   Usage (Play/Pause = 0xCD)
    0x09U, 0xE2U,       //   Usage (Mute = 0xE2)
    0x09U, 0xE9U,       //   Usage (Volume Increment = 0xE9)
    0x09U, 0xEAU,       //   Usage (Volume Decrement = 0xEA)
    0x0AU, 0x21U, 0x02U,//   Usage (AC Search = 0x0221)
    0x81U, 0x02U,       //   Input (Data, Var, Abs)
    0x75U, 0x01U,       //   Report Size (1)
    0x95U, 0x01U,       //   Report Count (1)
    0x81U, 0x03U,       //   Input (Const, Var, Abs)
    0xC0U,              // End Collection
    // ID 3: Trackpad Relative Pointer + Scroll (0x01 / 0x02)
    0x05U, 0x01U,       // Usage Page (Generic Desktop = 0x01)
    0x09U, 0x02U,       // Usage (Mouse = 0x02)
    0xA1U, 0x01U,       // Collection (Application)
    0x85U, 0x03U,       //   Report ID (3)
    0x09U, 0x01U,       //   Usage (Pointer = 0x01)
    0xA1U, 0x00U,       //   Collection (Physical)
    0x05U, 0x09U,       //     Usage Page (Button = 0x09)
    0x19U, 0x01U,       //     Usage Minimum (Button 1)
    0x29U, 0x03U,       //     Usage Maximum (Button 3)
    0x15U, 0x00U,       //     Logical Minimum (0)
    0x25U, 0x01U,       //     Logical Maximum (1)
    0x75U, 0x01U,       //     Report Size (1)
    0x95U, 0x03U,       //     Report Count (3)
    0x81U, 0x02U,       //     Input (Data, Var, Abs)
    0x75U, 0x05U,       //     Report Size (5)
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
    0xC0U,              //   End Collection (Physical)
    0xC0U               // End Collection (Application)
};

volatile uint32_t tb376fc_hid2_boot_mode           = TB376FC_HID2_MODE_OFF;
volatile int      tb376fc_hid2_last_probe_rc       = TB376FC_HID2_ERR_DISABLED;
volatile uint32_t tb376fc_hid2_hall_mask           = 0U;
volatile uint32_t tb376fc_hid2_hall_reports_sent   = 0U;
volatile uint32_t tb376fc_hid2_stylus_reports_sent = 0U;
volatile uint32_t tb376fc_hid2_qsh_live_present    = 0U;
volatile uint32_t tb376fc_hid2_qsh_reports_sent    = 0U;
volatile uint32_t tb376fc_hid2_qsh_last_lux        = 0U;
volatile uint32_t tb376fc_als_live_samples         = 0U;
volatile uint32_t tb376fc_hid2_qsh_last_orient     = 0U;
volatile uint32_t tb376fc_hid2_pogo_docked         = 0U;
volatile uint32_t tb376fc_hid2_pogo_reports_sent   = 0U;
volatile uint32_t tb376fc_hid2_disp_rot         = 270U;
volatile uint32_t tb376fc_hid2_orient_pulses    = 0U;

} // extern "C"

namespace {

inline uint16_t readBe16(const uint8_t *p) {
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8U) | static_cast<uint16_t>(p[1]));
}

inline int32_t readLeI32(const uint8_t *p) {
    const uint32_t u = static_cast<uint32_t>(p[0]) |
                       (static_cast<uint32_t>(p[1]) << 8U) |
                       (static_cast<uint32_t>(p[2]) << 16U) |
                       (static_cast<uint32_t>(p[3]) << 24U);
    return static_cast<int32_t>(u);
}

inline uint32_t readLeU32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

inline uint16_t readLeU16(const uint8_t *p) {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 (static_cast<uint16_t>(p[1]) << 8U));
}

inline void writeLeU16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void writeLeU32(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    p[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

/* WC-safe byte zero/copy helpers (0 libc _memset/_memcpy/_bzero/_memmove undefs) */
static inline void hid2ZeroBytes(void *dst, size_t len) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0U; i < len; ++i) {
        p[i] = 0U;
    }
}

static inline void hid2CopyBytes(void *dst, const void *src, size_t len) {
    volatile uint8_t *d = static_cast<volatile uint8_t *>(dst);
    const uint8_t *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0U; i < len; ++i) {
        d[i] = s[i];
    }
}

inline bool rangesOverlap(uint64_t aStart, uint64_t aEnd, uint64_t bStart, uint64_t bEnd) {
    return (aStart < bEnd) && (aEnd > bStart);
}

int readTlmmLevelRo(const Tb376fcHid2RoMmioOps *ops, uint32_t gpioNum, uint8_t *outLevel) {
    if (!ops || !ops->read32 || !outLevel) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    uint64_t pa = 0ULL;
    const int prc = tb376fc_hid2_tlmm_gpio_phys(gpioNum, TB376FC_HID2_TLMM_IN_OUT_OFF, &pa);
    if (prc != TB376FC_HID2_OK) {
        return prc;
    }
    if (tb376fc_hid2_is_forbidden_phys_range(pa, 4ULL) != 0) {
        return TB376FC_HID2_ERR_FORBIDDEN_PA;
    }
    uint32_t raw = 0U;
    if (ops->read32(ops->ctx, pa, &raw) != 0) {
        return TB376FC_HID2_ERR_IO;
    }
    *outLevel = static_cast<uint8_t>((raw & TB376FC_HID2_TLMM_GPIO_IN_BIT) ? 1U : 0U);
    return TB376FC_HID2_OK;
}

} // namespace

extern "C" {

int tb376fc_hid2_resolve_boot_mode(int hasActiveArg, uint32_t activeVal,
                                   int hasProbeArg, uint32_t probeVal) {
    if (hasProbeArg != 0 && probeVal != 0U) {
        return TB376FC_HID2_MODE_PROBE_RO;
    }
    if (hasActiveArg != 0 && activeVal != 0U) {
        return TB376FC_HID2_MODE_ACTIVE;
    }
    return TB376FC_HID2_MODE_OFF;
}

int tb376fc_hid2_resolve_boot_mode_ext(int hasActiveArg, uint32_t activeVal,
                                      int hasProbeArg, uint32_t probeVal) {
    if (hasProbeArg != 0 && probeVal != 0U) {
        return TB376FC_HID2_MODE_PROBE_RO;
    }
    if (hasActiveArg != 0) {
        return (activeVal != 0U) ? TB376FC_HID2_MODE_ACTIVE : TB376FC_HID2_MODE_OFF;
    }
    /* baseline default: ACTIVE with 0 extra boot-arg bytes (explicit tb376fc-peripherals=0 disables). */
    return TB376FC_HID2_MODE_ACTIVE;
}

uint32_t tb376fc_hid2_orientation_to_apple_usage(uint8_t orient) {
    if (orient >= TB376FC_HID2_ORIENT_AMBIGUOUS && orient <= TB376FC_HID2_ORIENT_FACE_DOWN) {
        return TB376FC_HID2_ORIENT_USAGE_BASE + static_cast<uint32_t>(orient - 1U);
    }
    return TB376FC_HID2_ORIENT_USAGE_BASE;
}

void tb376fc_hid2_orientation_to_gravity_mg(uint8_t orient,
                                            int16_t *outAxMg,
                                            int16_t *outAyMg,
                                            int16_t *outAzMg) {
    int16_t ax = -1000;
    int16_t ay = 0;
    int16_t az = 0;
    switch (orient) {
        case TB376FC_HID2_ORIENT_PORTRAIT:
            ax = 0; ay = -1000; az = 0;
            break;
        case TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN:
            ax = 0; ay = 1000; az = 0;
            break;
        case TB376FC_HID2_ORIENT_LANDSCAPE_LEFT:
            ax = -1000; ay = 0; az = 0;
            break;
        case TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT:
            ax = 1000; ay = 0; az = 0;
            break;
        case TB376FC_HID2_ORIENT_FACE_UP:
            ax = 0; ay = 0; az = 1000;
            break;
        case TB376FC_HID2_ORIENT_FACE_DOWN:
            ax = 0; ay = 0; az = -1000;
            break;
        default:
            ax = -1000; ay = 0; az = 0;
            break;
    }
    if (outAxMg) *outAxMg = ax;
    if (outAyMg) *outAyMg = ay;
    if (outAzMg) *outAzMg = az;
}

uint8_t tb376fc_hid2_default_orient_for_disp_rot(uint32_t dispRotDeg) {
    if (dispRotDeg == 90U) {
        /* display-rotation=90 -> nativeRotation=3 (+90 CW in CA) cancels UIInterfaceOrientationLandscapeLeft (4, -90 CCW) == UIDeviceOrientationLandscapeRight (0x68) */
        return TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT;
    }
    if (dispRotDeg == 0U) {
        /* Fallback unrotated display-rotation=0 -> Portrait UI (0x65) avoids 90-deg sideways rotation */
        return TB376FC_HID2_ORIENT_PORTRAIT;
    }
    /* Default baseline display-rotation=270 -> nativeRotation=1 (-90 CCW in CA) cancels
     * UIInterfaceOrientationLandscapeRight (3, +90 CW in UIWindow, locked by SBLandscapeOverrideEnabled=true
     * and DisplayBootRotation=90) == UIDeviceOrientationLandscapeLeft (0x67) -> 0 deg upright 4x6! */
    return TB376FC_HID2_ORIENT_LANDSCAPE_LEFT;
}

int tb376fc_hid2_build_orient_accel_report(int16_t axMg, int16_t ayMg, int16_t azMg,
                                           uint8_t orient,
                                           uint8_t outReport[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES]) {
    if (!outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    outReport[0] = TB376FC_HID2_ORIENT_ACCEL_REPORT_ID;
    writeLeU16(&outReport[1], static_cast<uint16_t>(axMg));
    writeLeU16(&outReport[3], static_cast<uint16_t>(ayMg));
    writeLeU16(&outReport[5], static_cast<uint16_t>(azMg));
    uint8_t orientBits = 0U;
    if (orient >= TB376FC_HID2_ORIENT_AMBIGUOUS && orient <= TB376FC_HID2_ORIENT_FACE_DOWN) {
        orientBits = static_cast<uint8_t>(1U << (orient - 1U));
    }
    outReport[7] = orientBits;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_build_device_orient_report_ts(uint8_t orient,
                                               uint64_t sensorTs,
                                               uint8_t outReport[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES]) {
    if (!outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    outReport[0] = TB376FC_HID2_DEVICE_ORIENT_REPORT_ID;
    uint8_t orientBits = 0U;
    if (orient >= TB376FC_HID2_ORIENT_AMBIGUOUS && orient <= TB376FC_HID2_ORIENT_FACE_DOWN) {
        orientBits = static_cast<uint8_t>(1U << (orient - 1U));
    }
    outReport[1] = orientBits;
    for (unsigned i = 0U; i < 8U; ++i) {
        outReport[2U + i] = static_cast<uint8_t>((sensorTs >> (8U * i)) & 0xFFULL);
    }
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_build_device_orient_report(uint8_t orient,
                                            uint8_t outReport[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES]) {
    static uint64_t sFallbackTs = 1ULL;
    const uint64_t ts = __atomic_fetch_add(&sFallbackTs, 1ULL, __ATOMIC_RELAXED);
    return tb376fc_hid2_build_device_orient_report_ts(orient, ts, outReport);
}

int tb376fc_hid2_build_orient_gyro_report(int16_t gxMdps, int16_t gyMdps, int16_t gzMdps,
                                          uint8_t outReport[TB376FC_HID2_ORIENT_GYRO_REPORT_BYTES]) {
    if (!outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    outReport[0] = TB376FC_HID2_ORIENT_GYRO_REPORT_ID;
    const uint16_t ux = static_cast<uint16_t>(gxMdps);
    const uint16_t uy = static_cast<uint16_t>(gyMdps);
    const uint16_t uz = static_cast<uint16_t>(gzMdps);
    outReport[1] = static_cast<uint8_t>(ux & 0xFFU);
    outReport[2] = static_cast<uint8_t>((ux >> 8) & 0xFFU);
    outReport[3] = static_cast<uint8_t>(uy & 0xFFU);
    outReport[4] = static_cast<uint8_t>((uy >> 8) & 0xFFU);
    outReport[5] = static_cast<uint8_t>(uz & 0xFFU);
    outReport[6] = static_cast<uint8_t>((uz >> 8) & 0xFFU);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_is_forbidden_phys_range(uint64_t physAddr, uint64_t byteLen) {
    const uint64_t effLen = (byteLen == 0ULL) ? 1ULL : byteLen;
    if (physAddr + effLen < physAddr) {
        return 1;
    }
    const uint64_t endAddr = physAddr + effLen;
    if (rangesOverlap(physAddr, endAddr,
                      TB376FC_HID2_TLMM_UNBACKED_BASE,
                      TB376FC_HID2_TLMM_UNBACKED_BASE + TB376FC_HID2_TLMM_UNBACKED_SIZE)) {
        return 1;
    }
    if (rangesOverlap(physAddr, endAddr,
                      TB376FC_HID2_DISP_RDUMP_BASE,
                      TB376FC_HID2_DISP_RDUMP_BASE + TB376FC_HID2_DISP_RDUMP_SIZE)) {
        return 1;
    }
    if (rangesOverlap(physAddr, endAddr,
                      TB376FC_HID2_HIGH_CRASH_BASE,
                      TB376FC_HID2_HIGH_CRASH_END)) {
        return 1;
    }
    return 0;
}

int tb376fc_hid2_tlmm_gpio_phys(uint32_t gpioNum, uint32_t regOff, uint64_t *outPhys) {
    if (!outPhys || gpioNum >= TB376FC_HID2_TLMM_GPIO_COUNT ||
        regOff > (TB376FC_HID2_TLMM_GPIO_STRIDE - 4ULL) || (regOff & 3U) != 0U) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const uint64_t pa = TB376FC_HID2_TLMM_PHYS_BASE +
                        (static_cast<uint64_t>(gpioNum) * TB376FC_HID2_TLMM_GPIO_STRIDE) +
                        static_cast<uint64_t>(regOff);
    if (tb376fc_hid2_is_forbidden_phys_range(pa, 4ULL) != 0) {
        return TB376FC_HID2_ERR_FORBIDDEN_PA;
    }
    *outPhys = pa;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_validate_report_descriptor(const uint8_t *desc, size_t len,
                                            Tb376fcHid2DescInfo *outInfo) {
    if (!desc || len == 0U) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    Tb376fcHid2DescInfo info{};
    uint32_t usagePage = 0U;
    uint32_t reportSize = 0U;
    uint32_t reportCount = 0U;
    uint8_t  reportId = 0U;
    bool     hasUsageMin = false;
    uint32_t usageMin = 0U;
    uint32_t depth = 0U;
#if defined(__clang__)
    uint32_t bitsById[256] __attribute__((uninitialized));
    uint8_t  idSeen[256] __attribute__((uninitialized));
#else
    uint32_t bitsById[256];
    uint8_t  idSeen[256];
#endif
    hid2ZeroBytes(bitsById, sizeof(bitsById));
    hid2ZeroBytes(idSeen, sizeof(idSeen));

    size_t idx = 0U;
    while (idx < len) {
        const uint8_t prefix = desc[idx++];
        if (prefix == 0xFEU) {
            if (idx + 2U > len) {
                return TB376FC_HID2_ERR_BAD_DESC;
            }
            const uint8_t dataLen = desc[idx];
            idx += 2U;
            if (idx + dataLen > len) {
                return TB376FC_HID2_ERR_BAD_DESC;
            }
            idx += dataLen;
            continue;
        }
        const uint8_t sizeCode = static_cast<uint8_t>(prefix & 0x03U);
        const size_t  dataLen  = (sizeCode == 3U) ? 4U : static_cast<size_t>(sizeCode);
        const uint8_t tagType  = static_cast<uint8_t>(prefix & 0xFCU);
        if (idx + dataLen > len) {
            return TB376FC_HID2_ERR_BAD_DESC;
        }
        uint32_t uval = 0U;
        for (size_t b = 0U; b < dataLen; ++b) {
            uval |= (static_cast<uint32_t>(desc[idx + b]) << (8U * b));
        }
        idx += dataLen;

        switch (tagType) {
            case 0x04U: // Usage Page (Global)
                usagePage = uval;
                hasUsageMin = false;
                break;
            case 0x08U: // Usage (Local)
                if (usagePage == TB376FC_HID2_PAGE_CONSUMER &&
                    uval == TB376FC_HID2_FORBIDDEN_CONSUMER_MENU) {
                    info.consumerMenuDetected = 1U;
                    if (outInfo) *outInfo = info;
                    return TB376FC_HID2_ERR_FORBIDDEN_USAGE;
                }
                break;
            case 0x18U: // Usage Minimum (Local)
                hasUsageMin = true;
                usageMin = uval;
                break;
            case 0x28U: // Usage Maximum (Local)
                if (hasUsageMin && usagePage == TB376FC_HID2_PAGE_CONSUMER &&
                    usageMin <= TB376FC_HID2_FORBIDDEN_CONSUMER_MENU &&
                    uval >= TB376FC_HID2_FORBIDDEN_CONSUMER_MENU) {
                    info.consumerMenuDetected = 1U;
                    if (outInfo) *outInfo = info;
                    return TB376FC_HID2_ERR_FORBIDDEN_USAGE;
                }
                hasUsageMin = false;
                break;
            case 0x74U: // Report Size (Global)
                reportSize = uval;
                break;
            case 0x94U: // Report Count (Global)
                reportCount = uval;
                break;
            case 0x84U: // Report ID (Global)
                if (uval == 0U || uval > 255U) {
                    return TB376FC_HID2_ERR_BAD_DESC;
                }
                reportId = static_cast<uint8_t>(uval);
                if (!idSeen[reportId]) {
                    idSeen[reportId] = 1U;
                    info.reportIdCount++;
                }
                break;
            case 0xA0U: // Collection (Main)
                depth++;
                if (depth > info.collectionDepthMax) {
                    info.collectionDepthMax = depth;
                }
                if (depth == 1U && uval == 0x01U) {
                    info.applicationCollections++;
                }
                hasUsageMin = false;
                break;
            case 0xC0U: // End Collection (Main)
                if (depth == 0U) {
                    return TB376FC_HID2_ERR_BAD_DESC;
                }
                depth--;
                hasUsageMin = false;
                break;
            case 0x80U: { // Input (Main)
                if (reportSize == 0U || reportCount == 0U || reportSize > 64U || reportCount > 256U) {
                    return TB376FC_HID2_ERR_BAD_DESC;
                }
                const uint32_t addBits = reportSize * reportCount;
                if (info.totalInputBits > (65536U - addBits)) {
                    return TB376FC_HID2_ERR_BAD_DESC;
                }
                bitsById[reportId] += addBits;
                info.totalInputBits += addBits;
                hasUsageMin = false;
                break;
            }
            default:
                break;
        }
    }

    if (depth != 0U || info.applicationCollections == 0U || info.totalInputBits == 0U) {
        return TB376FC_HID2_ERR_BAD_DESC;
    }
    for (uint32_t id = 0U; id < 256U; ++id) {
        if (bitsById[id] != 0U && (bitsById[id] & 7U) != 0U) {
            return TB376FC_HID2_ERR_BAD_DESC;
        }
    }
    if (outInfo) {
        *outInfo = info;
    }
    return TB376FC_HID2_OK;
}

// --- 1. Read-Only Hall / Smart-Cover & Pen-Dock Implementation ---

Tb376fcHid2HallConfig tb376fc_hid2_hall_default_config(void) {
    Tb376fcHid2HallConfig cfg{};
    cfg.folioGpio = TB376FC_HID2_GPIO_FOLIO_HALL;
    cfg.folioActiveLow = 1U; // Verified stock nvt_touch.ko & ROHM BU52053NVX: GPIO135=1 open, 0=closed (once sensor_vddio is up)
    cfg.enablePenHallCluster = 1U;
    cfg.debounceMs = TB376FC_HID2_HALL_DEBOUNCE_OPEN_MS;
    cfg.closeDebounceMs = TB376FC_HID2_HALL_DEBOUNCE_CLOSE_MS;
    return cfg;
}

int tb376fc_hid2_hall_sample_ro(const Tb376fcHid2RoMmioOps *ops,
                                const Tb376fcHid2HallConfig *cfg,
                                Tb376fcHid2HallSample *outSample) {
    if (!ops || !ops->read32 || !outSample) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const Tb376fcHid2HallConfig effCfg = cfg ? *cfg : tb376fc_hid2_hall_default_config();
    Tb376fcHid2HallSample s{};

    uint64_t cfgPa = 0ULL;
    int rc = tb376fc_hid2_tlmm_gpio_phys(effCfg.folioGpio, TB376FC_HID2_TLMM_CFG_OFF, &cfgPa);
    if (rc != TB376FC_HID2_OK) {
        return rc;
    }
    if (ops->read32(ops->ctx, cfgPa, &s.folioCfgReg) != 0) {
        return TB376FC_HID2_ERR_IO;
    }
    rc = readTlmmLevelRo(ops, effCfg.folioGpio, &s.folioRawLevel);
    if (rc != TB376FC_HID2_OK) {
        return rc;
    }

    const bool coverClosed = effCfg.folioActiveLow ? (s.folioRawLevel == 0U) : (s.folioRawLevel != 0U);
    if (coverClosed) {
        s.rawMask |= static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                          TB376FC_HID2_HALL_BIT_FLAP1_CLOSED |
                                          TB376FC_HID2_HALL_BIT_FOLIO_ATTACH);
    }

    if (effCfg.enablePenHallCluster != 0U) {
        if (readTlmmLevelRo(ops, TB376FC_HID2_GPIO_PEN1_HALL, &s.pen1RawLevel) != TB376FC_HID2_OK ||
            readTlmmLevelRo(ops, TB376FC_HID2_GPIO_PEN2_HALL, &s.pen2RawLevel) != TB376FC_HID2_OK ||
            readTlmmLevelRo(ops, TB376FC_HID2_GPIO_PEN3_HALL, &s.pen3RawLevel) != TB376FC_HID2_OK ||
            readTlmmLevelRo(ops, TB376FC_HID2_GPIO_POGO_PLUG, &s.pogoRawLevel) != TB376FC_HID2_OK) {
            return TB376FC_HID2_ERR_IO;
        }
        // Tinno Hall cluster GPIOs (157/78/129/167) are idle-HIGH (1) on open bench, active-LOW (0)
        if (s.pen1RawLevel == 0U) s.rawMask |= TB376FC_HID2_HALL_BIT_PEN1_DOCKED;
        if (s.pen2RawLevel == 0U) s.rawMask |= TB376FC_HID2_HALL_BIT_PEN2_DOCKED;
        if (s.pen3RawLevel == 0U) s.rawMask |= TB376FC_HID2_HALL_BIT_PEN3_DOCKED;
        if (s.pogoRawLevel == 0U) s.rawMask |= TB376FC_HID2_HALL_BIT_FOLIO_ATTACH;
    }

    *outSample = s;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_hall_init(Tb376fcHid2HallState *st,
                           const Tb376fcHid2HallConfig *cfg,
                           uint8_t initialMask,
                           uint64_t nowMs) {
    if (!st) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    hid2ZeroBytes(st, sizeof(*st));
    st->cfg = cfg ? *cfg : tb376fc_hid2_hall_default_config();
    if (st->cfg.debounceMs < 5U) st->cfg.debounceMs = 5U;
    if (st->cfg.debounceMs > 250U) st->cfg.debounceMs = 250U;
    if (st->cfg.closeDebounceMs == 0U) {
        st->cfg.closeDebounceMs = st->cfg.debounceMs;
    }
    if (st->cfg.closeDebounceMs < 5U) st->cfg.closeDebounceMs = 5U;
    if (st->cfg.closeDebounceMs > 250U) st->cfg.closeDebounceMs = 250U;
    st->initialized = 1U;
    st->stableMask = static_cast<uint8_t>(initialMask & 0x3FU);
    st->candidateMask = st->stableMask;
    st->candidateSinceMs = nowMs;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_hall_step(Tb376fcHid2HallState *st,
                           uint8_t sampledMask,
                           uint64_t nowMs,
                           int *outChanged,
                           uint8_t *outStableMask) {
    if (!st || !st->initialized) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const uint8_t cleanMask = static_cast<uint8_t>(sampledMask & 0x3FU);
    int changed = 0;
    st->sampleCount++;

    if (cleanMask == st->stableMask) {
        if (st->pendingCandidate) {
            st->glitchRejectedCount++;
            st->pendingCandidate = 0U;
            st->candidateMask = st->stableMask;
        }
    } else if (!st->pendingCandidate || cleanMask != st->candidateMask) {
        if (st->pendingCandidate) {
            st->glitchRejectedCount++;
        }
        st->pendingCandidate = 1U;
        st->candidateMask = cleanMask;
        st->candidateSinceMs = nowMs;
    } else {
        const uint32_t reqDebounceMs = tb376fc_hid2_hall_required_debounce_ms(
            &st->cfg, st->stableMask, st->candidateMask);
        if (nowMs >= st->candidateSinceMs &&
            (nowMs - st->candidateSinceMs) >= static_cast<uint64_t>(reqDebounceMs)) {
            st->stableMask = cleanMask;
            st->pendingCandidate = 0U;
            st->transitionCount++;
            changed = 1;
        }
    }

    if (outChanged) *outChanged = changed;
    if (outStableMask) *outStableMask = st->stableMask;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_hall_build_report(uint8_t stableMask,
                                   uint8_t outReport[TB376FC_HID2_HALL_REPORT_BYTES]) {
    if (!outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    outReport[0] = TB376FC_HID2_HALL_REPORT_ID;
    /* Single-HES 0xFF09/0x01 bit 0: 1=engaged (cover closed), 0=disengaged (cover open) */
    outReport[1] = (stableMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_hall_build_resync_open_reports(
    uint8_t stableMask,
    uint8_t outClosedReport[TB376FC_HID2_HALL_REPORT_BYTES],
    uint8_t outOpenReport[TB376FC_HID2_HALL_REPORT_BYTES]) {
    if (!outClosedReport || !outOpenReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const uint8_t closedMask = static_cast<uint8_t>(stableMask | TB376FC_HID2_HALL_BIT_COVER_CLOSED);
    const uint8_t openMask = static_cast<uint8_t>(stableMask & ~static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED));
    const int rcClosed = tb376fc_hid2_hall_build_report(closedMask, outClosedReport);
    const int rcOpen = tb376fc_hid2_hall_build_report(openMask, outOpenReport);
    return (rcClosed == TB376FC_HID2_OK && rcOpen == TB376FC_HID2_OK)
        ? TB376FC_HID2_OK
        : TB376FC_HID2_ERR_BAD_ARG;
}

// --- 2. Novatek NT36536 Active Stylus (0x0D/0x02 Pen) Implementation ---

const uint8_t *tb376fc_hid2_stylus_descriptor_for_viewport(int viewportMode, size_t *outLen) {
    if (viewportMode != TB376FC_HID2_VIEWPORT_SAFE_GOP &&
        viewportMode != TB376FC_HID2_VIEWPORT_FULL_PANEL) {
        if (outLen) *outLen = 0U;
        return nullptr;
    }
    if (outLen) {
        *outLen = TB376FC_HID2_STYLUS_DESC_BYTES;
    }
    return (viewportMode == TB376FC_HID2_VIEWPORT_FULL_PANEL)
               ? tb376fc_hid2_stylus_full_panel_report_descriptor
               : tb376fc_hid2_stylus_report_descriptor;
}

uint8_t tb376fc_hid2_stylus_compute_checksum(const uint8_t *bytes, size_t lenWithoutCsum) {
    if (!bytes || lenWithoutCsum == 0U) {
        return 0U;
    }
    uint32_t sum = 0U;
    for (size_t i = 0U; i < lenWithoutCsum; ++i) {
        sum += bytes[i];
    }
    return static_cast<uint8_t>((~sum + 1U) & 0xFFU);
}

int tb376fc_hid2_stylus_verify_checksum(const uint8_t *bytes, size_t totalLen) {
    if (!bytes || totalLen < 2U) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    uint32_t sum = 0U;
    for (size_t i = 0U; i < totalLen; ++i) {
        sum += bytes[i];
    }
    return ((sum & 0xFFU) == 0U) ? TB376FC_HID2_OK : TB376FC_HID2_ERR_BAD_CHECKSUM;
}

int tb376fc_hid2_stylus_decode_subpacket(const uint8_t *subpkt, size_t len,
                                         int viewportMode,
                                         Tb376fcHid2StylusFrame *outFrame) {
    if (!subpkt || !outFrame) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (len < TB376FC_HID2_NT36536_PEN_BYTES) {
        return TB376FC_HID2_ERR_TRUNCATED;
    }
    if (viewportMode != TB376FC_HID2_VIEWPORT_SAFE_GOP &&
        viewportMode != TB376FC_HID2_VIEWPORT_FULL_PANEL) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }

    Tb376fcHid2StylusFrame f{};
    const uint8_t fmt = subpkt[0];
    if (fmt == 0x00U || fmt == 0xFFU) {
        // Inactive / pen out-of-range idle subpacket
        *outFrame = f;
        return TB376FC_HID2_OK;
    }
    if (fmt > 0x02U) {
        return TB376FC_HID2_ERR_OUT_OF_RANGE;
    }

    f.penFormatId = fmt;
    f.inRange = 1U;
    f.rawX = readBe16(&subpkt[1]);
    f.rawY = readBe16(&subpkt[3]);
    uint16_t rawPressure = readBe16(&subpkt[5]);
    const int8_t rawTiltX = static_cast<int8_t>(subpkt[7]);
    const int8_t rawTiltY = static_cast<int8_t>(subpkt[8]);
    const uint16_t rawDist = readBe16(&subpkt[9]);
    const uint8_t btnInfo = subpkt[11];
    const uint8_t rawBatt = subpkt[12];

    const uint32_t clampedX = (f.rawX <= TB376FC_HID2_NT36536_RAW_X_MAX)
                                  ? f.rawX
                                  : TB376FC_HID2_NT36536_RAW_X_MAX;
    const uint32_t clampedY = (f.rawY <= TB376FC_HID2_NT36536_RAW_Y_MAX)
                                  ? f.rawY
                                  : TB376FC_HID2_NT36536_RAW_Y_MAX;

    // Pure integer swap + Y-inversion matching Lenovo TB376FC landscape GOP orientation
    const uint32_t dispX = static_cast<uint32_t>(
        (static_cast<uint64_t>(clampedY) * (TB376FC_HID2_PANEL_WIDTH - 1ULL) +
         (TB376FC_HID2_NT36536_RAW_Y_MAX / 2ULL)) /
        TB376FC_HID2_NT36536_RAW_Y_MAX);
    const uint32_t fullDispY = static_cast<uint32_t>(
        (TB376FC_HID2_PANEL_FULL_HEIGHT - 1ULL) -
        ((static_cast<uint64_t>(clampedX) * (TB376FC_HID2_PANEL_FULL_HEIGHT - 1ULL) +
          (TB376FC_HID2_NT36536_RAW_X_MAX / 2ULL)) /
         TB376FC_HID2_NT36536_RAW_X_MAX));

    f.x = static_cast<uint16_t>(dispX);
    if (viewportMode == TB376FC_HID2_VIEWPORT_SAFE_GOP) {
        if (fullDispY < TB376FC_HID2_PANEL_SAFE_TOP_OFFSET) {
            f.y = 0U;
            f.clampedToSafeViewport = 1U;
        } else {
            uint32_t safeY = fullDispY - TB376FC_HID2_PANEL_SAFE_TOP_OFFSET;
            if (safeY >= TB376FC_HID2_PANEL_SAFE_HEIGHT) {
                safeY = TB376FC_HID2_PANEL_SAFE_HEIGHT - 1U;
            }
            f.y = static_cast<uint16_t>(safeY);
        }
    } else {
        f.y = static_cast<uint16_t>(fullDispY);
    }

    f.pressure = (rawPressure <= TB376FC_HID2_STYLUS_PRESSURE_MAX)
                     ? rawPressure
                     : static_cast<uint16_t>(TB376FC_HID2_STYLUS_PRESSURE_MAX);
    f.tiltX = (rawTiltX < TB376FC_HID2_STYLUS_TILT_MIN)
                  ? static_cast<int8_t>(TB376FC_HID2_STYLUS_TILT_MIN)
                  : ((rawTiltX > TB376FC_HID2_STYLUS_TILT_MAX)
                         ? static_cast<int8_t>(TB376FC_HID2_STYLUS_TILT_MAX)
                         : rawTiltX);
    f.tiltY = (rawTiltY < TB376FC_HID2_STYLUS_TILT_MIN)
                  ? static_cast<int8_t>(TB376FC_HID2_STYLUS_TILT_MIN)
                  : ((rawTiltY > TB376FC_HID2_STYLUS_TILT_MAX)
                         ? static_cast<int8_t>(TB376FC_HID2_STYLUS_TILT_MAX)
                         : rawTiltY);
    f.hoverDistance = (rawDist <= TB376FC_HID2_STYLUS_HOVER_Z_MAX)
                          ? rawDist
                          : static_cast<uint16_t>(TB376FC_HID2_STYLUS_HOVER_Z_MAX);
    f.batteryPct = (rawBatt <= 100U) ? rawBatt : 100U;

    const uint8_t contactBit = static_cast<uint8_t>((btnInfo >> 2U) & 0x01U);
    f.tipSwitch = (f.pressure > 0U || contactBit != 0U) ? 1U : 0U;
    f.barrelSwitch = static_cast<uint8_t>(btnInfo & 0x01U);
    f.barrelSwitch2 = static_cast<uint8_t>((btnInfo >> 1U) & 0x01U);
    f.invert = (fmt == 0x02U) ? 1U : 0U;
    f.eraser = (f.invert != 0U && f.tipSwitch != 0U) ? 1U : 0U;

    if (f.tipSwitch)     f.switchMask |= TB376FC_HID2_STYLUS_SW_TIP;
    if (f.barrelSwitch)  f.switchMask |= TB376FC_HID2_STYLUS_SW_BARREL;
    if (f.invert)        f.switchMask |= TB376FC_HID2_STYLUS_SW_INVERT;
    if (f.eraser)        f.switchMask |= TB376FC_HID2_STYLUS_SW_ERASER;
    if (f.inRange)       f.switchMask |= TB376FC_HID2_STYLUS_SW_IN_RANGE;
    if (f.barrelSwitch2) f.switchMask |= TB376FC_HID2_STYLUS_SW_BARREL2;

    *outFrame = f;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_stylus_decode_nt36536_packet(const uint8_t *cascadePkt, size_t len,
                                              int viewportMode, int verifyTouchCsum,
                                              Tb376fcHid2StylusFrame *outFrame) {
    if (!cascadePkt || !outFrame) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (len < TB376FC_HID2_NT36536_CASCADE_BYTES) {
        return TB376FC_HID2_ERR_TRUNCATED;
    }
    if (verifyTouchCsum != 0) {
        // Optional pen tail checksum at cascadePkt[79] over pen bytes [66..79]
        if (tb376fc_hid2_stylus_verify_checksum(
                &cascadePkt[TB376FC_HID2_NT36536_PEN_OFFSET],
                TB376FC_HID2_NT36536_PEN_BYTES + 1U) != TB376FC_HID2_OK) {
            return TB376FC_HID2_ERR_BAD_CHECKSUM;
        }
    }
    return tb376fc_hid2_stylus_decode_subpacket(
        &cascadePkt[TB376FC_HID2_NT36536_PEN_OFFSET],
        TB376FC_HID2_NT36536_PEN_BYTES,
        viewportMode,
        outFrame);
}

int tb376fc_hid2_stylus_build_report(const Tb376fcHid2StylusFrame *frame,
                                     uint8_t outReport[TB376FC_HID2_STYLUS_REPORT_BYTES]) {
    if (!frame || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    outReport[0] = TB376FC_HID2_STYLUS_REPORT_ID;
    outReport[1] = static_cast<uint8_t>(frame->switchMask & 0x3FU);
    writeLeU16(&outReport[2], frame->x);
    writeLeU16(&outReport[4], frame->y);
    writeLeU16(&outReport[6], frame->pressure);
    outReport[8] = static_cast<uint8_t>(frame->tiltX);
    outReport[9] = static_cast<uint8_t>(frame->tiltY);
    writeLeU16(&outReport[10], frame->hoverDistance);
    outReport[12] = frame->batteryPct;
    return TB376FC_HID2_OK;
}

} // extern "C"

// --- 3. Pluggable QSH / GLINK Accel + Gyro + Orientation + ALS Implementation ---

namespace {

inline bool isSentinelI32(int32_t v) {
    return (v == static_cast<int32_t>(0x7fffffff)) ||
           (v == static_cast<int32_t>(-2147483647 - 1));
}

inline int64_t clampI64(int64_t v, int64_t lo, int64_t hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline int32_t absI32(int32_t v) {
    return (v < 0) ? -v : v;
}

uint16_t crc16Update(uint16_t crc, const uint8_t *buf, size_t len) {
    for (size_t i = 0U; i < len; ++i) {
        crc ^= static_cast<uint16_t>(static_cast<uint16_t>(buf[i]) << 8U);
        for (unsigned b = 0U; b < 8U; ++b) {
            if ((crc & 0x8000U) != 0U) {
                crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1U);
            }
        }
    }
    return crc;
}

} // namespace

extern "C" {

uint16_t tb376fc_hid2_crc16_ccitt(const uint8_t *data, size_t len) {
    if (!data && len != 0U) {
        return 0U;
    }
    return crc16Update(0xFFFFU, data, len);
}

uint8_t tb376fc_hid2_compute_orientation(int16_t accelMgX, int16_t accelMgY,
                                         int16_t accelMgZ, uint8_t prevOrient) {
    const int32_t ax = absI32(static_cast<int32_t>(accelMgX));
    const int32_t ay = absI32(static_cast<int32_t>(accelMgY));
    const int32_t az = absI32(static_cast<int32_t>(accelMgZ));
    const uint8_t fallback = (prevOrient >= TB376FC_HID2_ORIENT_AMBIGUOUS &&
                              prevOrient <= TB376FC_HID2_ORIENT_FACE_DOWN)
                                 ? prevOrient
                                 : static_cast<uint8_t>(TB376FC_HID2_ORIENT_AMBIGUOUS);

    if ((ax + ay + az) < 350) {
        return fallback;
    }
    if (az >= 780 && az > (ax + 200) && az > (ay + 200)) {
        return (accelMgZ >= 0) ? TB376FC_HID2_ORIENT_FACE_UP
                               : TB376FC_HID2_ORIENT_FACE_DOWN;
    }

    const int32_t hyst = (prevOrient >= TB376FC_HID2_ORIENT_PORTRAIT &&
                          prevOrient <= TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT)
                             ? 150
                             : 0;
    if (ay > (ax + hyst) && ay >= 350) {
        return (accelMgY <= 0) ? TB376FC_HID2_ORIENT_PORTRAIT
                               : TB376FC_HID2_ORIENT_PORTRAIT_UPSIDE_DOWN;
    }
    if (ax > (ay + hyst) && ax >= 350) {
        return (accelMgX <= 0) ? TB376FC_HID2_ORIENT_LANDSCAPE_LEFT
                               : TB376FC_HID2_ORIENT_LANDSCAPE_RIGHT;
    }
    return fallback;
}

void tb376fc_hid2_qsh_init(Tb376fcHid2QshState *st) {
    if (!st) {
        return;
    }
    hid2ZeroBytes(st, sizeof(*st));
    st->initialized = 1U;
    st->livePresent = 0U; // Strictly HW_ABSENT until live ADSP QSH packet arrives
    st->orientation = TB376FC_HID2_ORIENT_AMBIGUOUS;
}

int tb376fc_hid2_qsh_encode_packet(uint8_t msgType, uint8_t sensorFlags, uint32_t seq,
                                   const void *payload, uint16_t payloadBytes,
                                   uint8_t *outBuf, size_t outCap, size_t *outLen) {
    if (!outBuf || (payloadBytes > 0U && !payload)) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const size_t total = 16U + static_cast<size_t>(payloadBytes);
    if (outCap < total) {
        return TB376FC_HID2_ERR_TRUNCATED;
    }
    writeLeU32(&outBuf[0], TB376FC_HID2_QSH_MAGIC);
    outBuf[4] = TB376FC_HID2_QSH_VERSION;
    outBuf[5] = msgType;
    outBuf[6] = sensorFlags;
    outBuf[7] = 0U;
    writeLeU16(&outBuf[8], payloadBytes);
    writeLeU16(&outBuf[10], 0U);
    writeLeU32(&outBuf[12], seq);
    if (payloadBytes > 0U) {
        hid2CopyBytes(&outBuf[16], payload, payloadBytes);
    }
    const uint16_t crc = tb376fc_hid2_crc16_ccitt(outBuf, total);
    writeLeU16(&outBuf[10], crc);
    if (outLen) {
        *outLen = total;
    }
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_qsh_feed_frame(Tb376fcHid2QshState *st,
                                const uint8_t *pkt, size_t pktLen) {
    if (!st || !st->initialized || !pkt) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (pktLen < 16U) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_TRUNCATED;
    }
    const uint32_t magic = readLeU32(&pkt[0]);
    if (magic != TB376FC_HID2_QSH_MAGIC) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_BAD_MAGIC;
    }
    const uint8_t ver = pkt[4];
    if (ver != TB376FC_HID2_QSH_VERSION) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_BAD_VERSION;
    }
    const uint8_t  msgType = pkt[5];
    const uint8_t  flags   = pkt[6];
    const uint16_t payLen  = readLeU16(&pkt[8]);
    const uint16_t rxCrc   = readLeU16(&pkt[10]);
    const uint32_t seq     = readLeU32(&pkt[12]);

    if (flags == 0U || (flags & ~0x07U) != 0U) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    uint16_t expectedPay = 0xFFFFU;
    if (msgType == TB376FC_HID2_QSH_MSG_DISCOVERY)     expectedPay = 0U;
    else if (msgType == TB376FC_HID2_QSH_MSG_IMU)      expectedPay = 24U;
    else if (msgType == TB376FC_HID2_QSH_MSG_ALS)      expectedPay = 12U;
    else if (msgType == TB376FC_HID2_QSH_MSG_COMBINED) expectedPay = 36U;
    else {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_BAD_ARG;
    }

    if (payLen != expectedPay || pktLen != (16U + static_cast<size_t>(payLen))) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_TRUNCATED;
    }

    uint8_t hdrZeroCrc[16];
    hid2CopyBytes(hdrZeroCrc, pkt, 16U);
    hdrZeroCrc[10] = 0U;
    hdrZeroCrc[11] = 0U;
    uint16_t calcCrc = crc16Update(0xFFFFU, hdrZeroCrc, 16U);
    if (payLen > 0U) {
        calcCrc = crc16Update(calcCrc, &pkt[16], payLen);
    }
    if (calcCrc != rxCrc) {
        st->rejectedPackets++;
        return TB376FC_HID2_ERR_BAD_CHECKSUM;
    }

    /* Validate ALL payload fields (IMU + ALS sentinels) before mutating state so
     * rejected MSG_COMBINED frames never leave partial accel/gyro updates behind. */
    size_t off = 16U;
    int32_t imuVals[6] = {0, 0, 0, 0, 0, 0};
    const bool hasImuBlock =
        (msgType == TB376FC_HID2_QSH_MSG_IMU || msgType == TB376FC_HID2_QSH_MSG_COMBINED);
    const bool hasAlsBlock =
        (msgType == TB376FC_HID2_QSH_MSG_ALS || msgType == TB376FC_HID2_QSH_MSG_COMBINED);
    if (hasImuBlock) {
        for (unsigned i = 0U; i < 6U; ++i) {
            imuVals[i] = readLeI32(&pkt[off + i * 4U]);
            if (isSentinelI32(imuVals[i])) {
                st->rejectedPackets++;
                return TB376FC_HID2_ERR_OUT_OF_RANGE;
            }
        }
        off += 24U;
    }
    uint32_t rawMlux = 0U;
    uint16_t rawCct  = 0U;
    uint16_t rawCx   = 0U;
    uint16_t rawCy   = 0U;
    if (hasAlsBlock) {
        rawMlux = readLeU32(&pkt[off]);
        if (rawMlux == 0xFFFFFFFFU) {
            st->rejectedPackets++;
            return TB376FC_HID2_ERR_OUT_OF_RANGE;
        }
        rawCct = readLeU16(&pkt[off + 4U]);
        rawCx  = readLeU16(&pkt[off + 6U]);
        rawCy  = readLeU16(&pkt[off + 8U]);
    }

    if (hasImuBlock) {
        if ((flags & TB376FC_HID2_QSH_FLAG_ACCEL) != 0U) {
            const int64_t cx = clampI64(imuVals[0], -TB376FC_HID2_QSH_ACCEL_MAX_UG, TB376FC_HID2_QSH_ACCEL_MAX_UG);
            const int64_t cy = clampI64(imuVals[1], -TB376FC_HID2_QSH_ACCEL_MAX_UG, TB376FC_HID2_QSH_ACCEL_MAX_UG);
            const int64_t cz = clampI64(imuVals[2], -TB376FC_HID2_QSH_ACCEL_MAX_UG, TB376FC_HID2_QSH_ACCEL_MAX_UG);
            st->accelMgX = static_cast<int16_t>((cx >= 0) ? ((cx + 500LL) / 1000LL) : ((cx - 500LL) / 1000LL));
            st->accelMgY = static_cast<int16_t>((cy >= 0) ? ((cy + 500LL) / 1000LL) : ((cy - 500LL) / 1000LL));
            st->accelMgZ = static_cast<int16_t>((cz >= 0) ? ((cz + 500LL) / 1000LL) : ((cz - 500LL) / 1000LL));
            st->orientation = tb376fc_hid2_compute_orientation(
                st->accelMgX, st->accelMgY, st->accelMgZ, st->orientation);
            st->hasAccel = 1U;
        }
        if ((flags & TB376FC_HID2_QSH_FLAG_GYRO) != 0U) {
            st->gyroMdpsX = static_cast<int32_t>(clampI64(imuVals[3], -TB376FC_HID2_QSH_GYRO_MAX_MDPS, TB376FC_HID2_QSH_GYRO_MAX_MDPS));
            st->gyroMdpsY = static_cast<int32_t>(clampI64(imuVals[4], -TB376FC_HID2_QSH_GYRO_MAX_MDPS, TB376FC_HID2_QSH_GYRO_MAX_MDPS));
            st->gyroMdpsZ = static_cast<int32_t>(clampI64(imuVals[5], -TB376FC_HID2_QSH_GYRO_MAX_MDPS, TB376FC_HID2_QSH_GYRO_MAX_MDPS));
            st->hasGyro = 1U;
        }
    }

    if (hasAlsBlock && (flags & TB376FC_HID2_QSH_FLAG_ALS) != 0U) {
        const uint64_t clampedMlux = (rawMlux <= TB376FC_HID2_QSH_ALS_MAX_MLUX)
                                         ? static_cast<uint64_t>(rawMlux)
                                         : static_cast<uint64_t>(TB376FC_HID2_QSH_ALS_MAX_MLUX);
        st->illuminanceMlux = static_cast<uint32_t>(clampedMlux);
        st->illuminanceLux = static_cast<uint32_t>((clampedMlux + 500ULL) / 1000ULL);
        st->colorTempK        = (rawCct <= 30000U) ? rawCct : 30000U;
        st->chromaticityX1e4  = (rawCx <= 10000U) ? rawCx : 10000U;
        st->chromaticityY1e4  = (rawCy <= 10000U) ? rawCy : 10000U;
        st->hasAls = 1U;
    }

    st->discoveredMask |= flags;
    st->livePresent = 1U;
    st->lastSeq = seq;
    st->validPackets++;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_qsh_build_accel_report(const Tb376fcHid2QshState *st,
                                        uint8_t outReport[TB376FC_HID2_QSH_ACCEL_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->livePresent || !st->hasAccel) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_QSH_REPORT_ID_ACCEL;
    writeLeU16(&outReport[1], static_cast<uint16_t>(st->accelMgX));
    writeLeU16(&outReport[3], static_cast<uint16_t>(st->accelMgY));
    writeLeU16(&outReport[5], static_cast<uint16_t>(st->accelMgZ));
    uint8_t orientBits = 0U;
    if (st->orientation >= TB376FC_HID2_ORIENT_AMBIGUOUS &&
        st->orientation <= TB376FC_HID2_ORIENT_FACE_DOWN) {
        orientBits = static_cast<uint8_t>(1U << (st->orientation - 1U));
    }
    outReport[7] = orientBits;
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_qsh_build_gyro_report(const Tb376fcHid2QshState *st,
                                       uint8_t outReport[TB376FC_HID2_QSH_GYRO_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->livePresent || !st->hasGyro) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_QSH_REPORT_ID_GYRO;
    writeLeU32(&outReport[1], static_cast<uint32_t>(st->gyroMdpsX));
    writeLeU32(&outReport[5], static_cast<uint32_t>(st->gyroMdpsY));
    writeLeU32(&outReport[9], static_cast<uint32_t>(st->gyroMdpsZ));
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_qsh_build_als_report(const Tb376fcHid2QshState *st,
                                      uint8_t outReport[TB376FC_HID2_QSH_ALS_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->livePresent || !st->hasAls) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_QSH_REPORT_ID_ALS;
    writeLeU32(&outReport[1], st->illuminanceLux);
    writeLeU16(&outReport[5], st->colorTempK);
    writeLeU16(&outReport[7], st->chromaticityX1e4);
    writeLeU16(&outReport[9], st->chromaticityY1e4);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_build_als_device_report(uint32_t lux, uint16_t colorTempK,
                                         uint16_t cx1e4, uint16_t cy1e4,
                                         uint8_t outReport[TB376FC_HID2_ALS_REPORT_BYTES]) {
    if (!outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const uint32_t clampedLux = (lux <= 200000U) ? lux : 200000U;
    const uint16_t clampedCct = (colorTempK <= 30000U) ? colorTempK : 30000U;
    const uint16_t clampedCx  = (cx1e4 <= 10000U) ? cx1e4 : 10000U;
    const uint16_t clampedCy  = (cy1e4 <= 10000U) ? cy1e4 : 10000U;
    outReport[0] = TB376FC_HID2_ALS_REPORT_ID;
    writeLeU32(&outReport[1], clampedLux);
    writeLeU16(&outReport[5], clampedCct);
    writeLeU16(&outReport[7], clampedCx);
    writeLeU16(&outReport[9], clampedCy);
    return TB376FC_HID2_OK;
}

} // extern "C"

// --- 4. Pogo-Pin Magnetic Keyboard + Trackpad RO Probe & Translator ---

extern "C" {

uint8_t tb376fc_hid2_crc8(const uint8_t *data, size_t len) {
    if (!data && len != 0U) {
        return 0U;
    }
    uint8_t crc = 0x00U;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (unsigned b = 0U; b < 8U; ++b) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((crc << 1U) ^ 0x07U);
            } else {
                crc = static_cast<uint8_t>(crc << 1U);
            }
        }
    }
    return crc;
}

int tb376fc_hid2_pogo_probe_ro(const Tb376fcHid2RoMmioOps *tlmmOps,
                               const Tb376fcHid2RoMmioOps *uartOps,
                               Tb376fcHid2PogoProbeReport *outReport) {
    if (!tlmmOps || !tlmmOps->read32 || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    Tb376fcHid2PogoProbeReport rep{};
    if (readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_PLUG, &rep.plugRawLevel) != TB376FC_HID2_OK ||
        readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_WAKE, &rep.wakeRawLevel) != TB376FC_HID2_OK ||
        readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_PWR_EN, &rep.powerEnRawLevel) != TB376FC_HID2_OK ||
        readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_PUPD, &rep.pupdRawLevel) != TB376FC_HID2_OK ||
        readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_UART_TX, &rep.uartTxRawLevel) != TB376FC_HID2_OK ||
        readTlmmLevelRo(tlmmOps, TB376FC_HID2_GPIO_POGO_UART_RX, &rep.uartRxRawLevel) != TB376FC_HID2_OK) {
        rep.status = TB376FC_HID2_ERR_IO;
        *outReport = rep;
        return TB376FC_HID2_ERR_IO;
    }

    if (uartOps && uartOps->read32) {
        const uint64_t fwPa  = TB376FC_HID2_POGO_UART_SE_PHYS + TB376FC_HID2_GENI_FW_REV_RO_OFF;
        const uint64_t stsPa = TB376FC_HID2_POGO_UART_SE_PHYS + TB376FC_HID2_GENI_STATUS_OFF;
        if (tb376fc_hid2_is_forbidden_phys_range(fwPa, 4ULL) == 0 &&
            tb376fc_hid2_is_forbidden_phys_range(stsPa, 4ULL) == 0 &&
            uartOps->read32(uartOps->ctx, fwPa, &rep.uartFwRevRo) == 0 &&
            uartOps->read32(uartOps->ctx, stsPa, &rep.uartGeniStatus) == 0) {
            rep.uartInspected = 1U;
        }
    }

    // Verified plug-gpios = GPIO 167 (active-LOW: 1 = undocked on open bench, 0 = docked)
    rep.physicallyDocked = (rep.plugRawLevel == 0U) ? 1U : 0U;
    rep.status = rep.physicallyDocked ? TB376FC_HID2_OK : TB376FC_HID2_ERR_HW_ABSENT;
    *outReport = rep;
    return rep.status;
}

void tb376fc_hid2_pogo_init(Tb376fcHid2PogoState *st) {
    if (!st) {
        return;
    }
    hid2ZeroBytes(st, sizeof(*st));
    st->initialized = 1U;
}

void tb376fc_hid2_pogo_set_plug_state(Tb376fcHid2PogoState *st, int physicallyDocked) {
    if (!st || !st->initialized) {
        return;
    }
    if (physicallyDocked == 0) {
        st->physicallyDocked = 0U;
        st->handshakeComplete = 0U;
        st->hasTrackpad = 0U;
        st->rxStage = 0U;
        st->rxCollectedLen = 0U;
        st->kbdDirty = 0U;
        st->mediaDirty = 0U;
        st->tpadDirty = 0U;
        st->modifiers = 0U;
        hid2ZeroBytes(st->keycodes, sizeof(st->keycodes));
        st->mediaMask = 0U;
        st->tpadButtons = 0U;
        st->tpadDx = 0;
        st->tpadDy = 0;
        st->tpadWheel = 0;
    } else {
        st->physicallyDocked = 1U;
    }
}

int tb376fc_hid2_pogo_encode_frame(uint8_t pktType,
                                   const uint8_t *payload, uint8_t payloadLen,
                                   uint8_t *outBuf, size_t outCap, size_t *outLen) {
    if (!outBuf || payloadLen > TB376FC_HID2_POGO_MAX_PAYLOAD ||
        (payloadLen > 0U && !payload)) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    const size_t total = 5U + static_cast<size_t>(payloadLen);
    if (outCap < total) {
        return TB376FC_HID2_ERR_TRUNCATED;
    }
    outBuf[0] = TB376FC_HID2_POGO_SYNC0;
    outBuf[1] = TB376FC_HID2_POGO_SYNC1;
    outBuf[2] = pktType;
    outBuf[3] = payloadLen;
    if (payloadLen > 0U) {
        hid2CopyBytes(&outBuf[4], payload, payloadLen);
    }
    outBuf[4U + payloadLen] = tb376fc_hid2_crc8(&outBuf[2], 2U + static_cast<size_t>(payloadLen));
    if (outLen) {
        *outLen = total;
    }
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_pogo_feed_bytes(Tb376fcHid2PogoState *st,
                                 const uint8_t *bytes, size_t len) {
    if (!st || !st->initialized || (!bytes && len != 0U)) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->physicallyDocked) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }

    int lastErr = TB376FC_HID2_OK;
    for (size_t i = 0U; i < len; ++i) {
        const uint8_t b = bytes[i];
        switch (st->rxStage) {
            case 0U:
                if (b == TB376FC_HID2_POGO_SYNC0) {
                    st->rxStage = 1U;
                }
                break;
            case 1U:
                if (b == TB376FC_HID2_POGO_SYNC1) {
                    st->rxStage = 2U;
                } else if (b == TB376FC_HID2_POGO_SYNC0) {
                    st->rxStage = 1U;
                } else {
                    st->rxStage = 0U;
                }
                break;
            case 2U:
                st->rxPktType = b;
                st->rxStage = 3U;
                break;
            case 3U:
                if (b > TB376FC_HID2_POGO_MAX_PAYLOAD) {
                    st->rxStage = 0U;
                    lastErr = TB376FC_HID2_ERR_OUT_OF_RANGE;
                } else {
                    st->rxExpectedLen = b;
                    st->rxCollectedLen = 0U;
                    st->rxStage = (b == 0U) ? 5U : 4U;
                }
                break;
            case 4U:
                st->rxPayload[st->rxCollectedLen++] = b;
                if (st->rxCollectedLen >= st->rxExpectedLen) {
                    st->rxStage = 5U;
                }
                break;
            case 5U: {
                uint8_t crcBuf[2U + TB376FC_HID2_POGO_MAX_PAYLOAD];
                crcBuf[0] = st->rxPktType;
                crcBuf[1] = st->rxExpectedLen;
                if (st->rxExpectedLen > 0U) {
                    hid2CopyBytes(&crcBuf[2], st->rxPayload, st->rxExpectedLen);
                }
                const uint8_t expCrc = tb376fc_hid2_crc8(crcBuf, 2U + st->rxExpectedLen);
                st->rxStage = 0U;
                if (expCrc != b) {
                    st->framesBadCrc++;
                    lastErr = TB376FC_HID2_ERR_BAD_CHECKSUM;
                    break;
                }
                if (st->rxPktType == TB376FC_HID2_POGO_PKT_DOCK_HELLO && st->rxExpectedLen == 5U) {
                    st->accessoryHwId = readLeU16(&st->rxPayload[0]);
                    st->accessoryFwVer = readLeU16(&st->rxPayload[2]);
                    st->hasTrackpad = static_cast<uint8_t>(st->rxPayload[4] & 0x01U);
                    st->handshakeComplete = 1U;
                    st->framesOk++;
                } else if (!st->handshakeComplete) {
                    lastErr = TB376FC_HID2_ERR_HW_ABSENT;
                } else if (st->rxPktType == TB376FC_HID2_POGO_PKT_KEY_STATE && st->rxExpectedLen == 9U) {
                    st->modifiers = st->rxPayload[0];
                    for (unsigned k = 0U; k < TB376FC_HID2_POGO_KRO_COUNT; ++k) {
                        const uint8_t kc = st->rxPayload[1U + k];
                        st->keycodes[k] = (kc <= 0xE7U) ? kc : 0U;
                    }
                    const uint8_t newMedia = static_cast<uint8_t>(st->rxPayload[7] & 0x7FU);
                    const uint8_t rawConsumer = st->rxPayload[8];
                    if (rawConsumer == TB376FC_HID2_FORBIDDEN_CONSUMER_MENU) {
                        // Never propagate Consumer Menu 0x0C/0x40 to 24A446 backboardd
                        st->forbiddenMenuFiltered++;
                    }
                    if (newMedia != st->mediaMask) {
                        st->mediaMask = newMedia;
                        st->mediaDirty = 1U;
                    }
                    st->kbdDirty = 1U;
                    st->framesOk++;
                } else if (st->rxPktType == TB376FC_HID2_POGO_PKT_TRACKPAD && st->rxExpectedLen == 6U) {
                    if (!st->hasTrackpad) {
                        lastErr = TB376FC_HID2_ERR_HW_ABSENT;
                        break;
                    }
                    st->tpadButtons = static_cast<uint8_t>(st->rxPayload[0] & 0x07U);
                    const int16_t rxDx = static_cast<int16_t>(readLeU16(&st->rxPayload[1]));
                    const int16_t rxDy = static_cast<int16_t>(readLeU16(&st->rxPayload[3]));
                    const int8_t  rxWh = static_cast<int8_t>(st->rxPayload[5]);
                    st->tpadDx = static_cast<int16_t>(clampI64(rxDx, -2047LL, 2047LL));
                    st->tpadDy = static_cast<int16_t>(clampI64(rxDy, -2047LL, 2047LL));
                    st->tpadWheel = static_cast<int8_t>(clampI64(rxWh, -127LL, 127LL));
                    st->tpadDirty = 1U;
                    st->framesOk++;
                } else {
                    lastErr = TB376FC_HID2_ERR_BAD_ARG;
                }
                break;
            }
            default:
                st->rxStage = 0U;
                break;
        }
    }
    return lastErr;
}

int tb376fc_hid2_pogo_build_kbd_report(const Tb376fcHid2PogoState *st,
                                       uint8_t outReport[TB376FC_HID2_POGO_KBD_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->physicallyDocked || !st->handshakeComplete) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_POGO_REPORT_ID_KBD;
    outReport[1] = st->modifiers;
    outReport[2] = 0U;
    hid2CopyBytes(&outReport[3], st->keycodes, TB376FC_HID2_POGO_KRO_COUNT);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_pogo_build_media_report(const Tb376fcHid2PogoState *st,
                                         uint8_t outReport[TB376FC_HID2_POGO_MEDIA_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->physicallyDocked || !st->handshakeComplete) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_POGO_REPORT_ID_MEDIA;
    outReport[1] = static_cast<uint8_t>(st->mediaMask & 0x7FU);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_pogo_build_trackpad_report(const Tb376fcHid2PogoState *st,
                                            uint8_t outReport[TB376FC_HID2_POGO_TPAD_REPORT_BYTES]) {
    if (!st || !outReport) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    if (!st->physicallyDocked || !st->handshakeComplete || !st->hasTrackpad) {
        return TB376FC_HID2_ERR_HW_ABSENT;
    }
    outReport[0] = TB376FC_HID2_POGO_REPORT_ID_TPAD;
    outReport[1] = static_cast<uint8_t>(st->tpadButtons & 0x07U);
    writeLeU16(&outReport[2], static_cast<uint16_t>(st->tpadDx));
    writeLeU16(&outReport[4], static_cast<uint16_t>(st->tpadDy));
    outReport[6] = static_cast<uint8_t>(st->tpadWheel);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_run_probe_ro(const Tb376fcHid2RoMmioOps *tlmmOps,
                              const Tb376fcHid2RoMmioOps *uartOps,
                              const Tb376fcHid2QshState *qshOpt,
                              Tb376fcHid2ProbeSummary *outSummary) {
    if (!tlmmOps || !outSummary) {
        return TB376FC_HID2_ERR_BAD_ARG;
    }
    Tb376fcHid2ProbeSummary sum;
    hid2ZeroBytes(&sum, sizeof(sum));
    sum.mode = TB376FC_HID2_MODE_PROBE_RO;
    sum.hallStatus = tb376fc_hid2_hall_sample_ro(tlmmOps, nullptr, &sum.hallSample);
    sum.pogoStatus = tb376fc_hid2_pogo_probe_ro(tlmmOps, uartOps, &sum.pogoReport);
    sum.qshStatus  = (qshOpt && qshOpt->livePresent) ? TB376FC_HID2_OK : TB376FC_HID2_ERR_HW_ABSENT;

    __atomic_store_n(&tb376fc_hid2_hall_mask, sum.hallSample.rawMask, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_pogo_docked, sum.pogoReport.physicallyDocked, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_qsh_live_present,
                     (sum.qshStatus == TB376FC_HID2_OK) ? 1U : 0U,
                     __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_last_probe_rc, sum.hallStatus, __ATOMIC_RELEASE);

    *outSummary = sum;
    return sum.hallStatus;
}

} // extern "C"

#ifdef TB376FC_HID2_HOST_TEST

namespace {
Tb376fcHid2StylusFrame gHostLastStylus{};
Tb376fcHid2QshState    gHostQsh{};
Tb376fcHid2PogoState   gHostPogo{};
bool                   gHostStarted = false;
bool                   gHostStylusWasInRange = false;
} // namespace

extern "C" {

int tb376fc_hid2_ensure_registered(void) {
    return 1;
}

int tb376fc_netstack_uc_attach(void) {
    return 1;
}

int tb376fc_hid2_probe(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_hid2_boot_mode, __ATOMIC_ACQUIRE);
    if (mode == TB376FC_HID2_MODE_OFF) {
        __atomic_store_n(&tb376fc_hid2_last_probe_rc, TB376FC_HID2_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_HID2_ERR_DISABLED;
    }
    __atomic_store_n(&tb376fc_hid2_last_probe_rc, TB376FC_HID2_OK, __ATOMIC_RELEASE);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_apply_display_rotation_dt(void) {
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_start(void) {
    const uint32_t mode = __atomic_load_n(&tb376fc_hid2_boot_mode, __ATOMIC_ACQUIRE);
    if (mode != TB376FC_HID2_MODE_ACTIVE) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    tb376fc_hid2_qsh_init(&gHostQsh);
    tb376fc_hid2_pogo_init(&gHostPogo);
    gHostStylusWasInRange = false;
    gHostStarted = true;
    return TB376FC_HID2_OK;
}

void tb376fc_hid2_stop(void) {
    gHostStarted = false;
    gHostStylusWasInRange = false;
    __atomic_store_n(&tb376fc_hid2_qsh_live_present, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_pogo_docked, 0U, __ATOMIC_RELEASE);
}

void tb376fc_hid2_notify_wake(void) {
}

int tb376fc_hid2_poll_standby_hall_gpio(void) {
    return TB376FC_HID2_STANDBY_HALL_IDLE;
}

int tb376fc_hid2_read_live_hall_gpio_closed(uint8_t *outClosed) {
    if (!outClosed) return TB376FC_HID2_ERR_BAD_ARG;
    return TB376FC_HID2_ERR_DISABLED;
}

uint32_t tb376fc_hid2_consume_hall_wake_hint(void) {
    return 0U;
}

uint32_t tb376fc_hid2_smart_cover_open_holdoff_active(void) {
    return 0U;
}

int tb376fc_hid2_feed_stylus_nt36536(const uint8_t *cascadePkt, size_t len) {
    if (!gHostStarted) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    Tb376fcHid2StylusFrame frame{};
    const int rc = tb376fc_hid2_stylus_decode_nt36536_packet(
        cascadePkt, len, TB376FC_HID2_VIEWPORT_SAFE_GOP, 0, &frame);
    if (rc != TB376FC_HID2_OK) {
        return rc;
    }
    // Suppress duplicate 0 -> 0 idle reports during normal finger touch; emit 1 -> 0 pen-exit once
    bool shouldEmit = false;
    if (frame.inRange != 0U) {
        gHostStylusWasInRange = true;
        shouldEmit = true;
    } else if (gHostStylusWasInRange) {
        gHostStylusWasInRange = false;
        shouldEmit = true;
    }
    if (!shouldEmit) {
        return TB376FC_HID2_OK;
    }
    uint8_t rep[TB376FC_HID2_STYLUS_REPORT_BYTES];
    const int brc = tb376fc_hid2_stylus_build_report(&frame, rep);
    if (brc == TB376FC_HID2_OK) {
        gHostLastStylus = frame;
        __atomic_fetch_add(&tb376fc_hid2_stylus_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    return brc;
}

int tb376fc_hid2_feed_qsh_glink_rx(const uint8_t *pkt, size_t len) {
    if (!gHostStarted) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    const int rc = tb376fc_hid2_qsh_feed_frame(&gHostQsh, pkt, len);
    if (rc != TB376FC_HID2_OK) {
        return rc;
    }
    __atomic_store_n(&tb376fc_hid2_qsh_live_present, gHostQsh.livePresent, __ATOMIC_RELEASE);
    if (gHostQsh.hasAccel) {
        __atomic_store_n(&tb376fc_hid2_qsh_last_orient, gHostQsh.orientation, __ATOMIC_RELEASE);
        __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    if (gHostQsh.hasGyro) {
        __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    if (gHostQsh.hasAls) {
        __atomic_store_n(&tb376fc_hid2_qsh_last_lux, gHostQsh.illuminanceLux, __ATOMIC_RELEASE);
        __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_feed_pogo_uart_rx(const uint8_t *bytes, size_t len) {
    if (!gHostStarted) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    return tb376fc_hid2_pogo_feed_bytes(&gHostPogo, bytes, len);
}

int tb376fc_hid2_feed_hall_state(int closed, uint32_t source) {
    (void)source;
    if (!gHostStarted) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    const uint32_t cur = __atomic_load_n(&tb376fc_hid2_hall_mask, __ATOMIC_ACQUIRE);
    const uint32_t next = closed
        ? (cur | TB376FC_HID2_HALL_BIT_COVER_CLOSED)
        : (cur & ~static_cast<uint32_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED));
    __atomic_store_n(&tb376fc_hid2_hall_mask, next, __ATOMIC_RELEASE);
    if (next != cur) {
        __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
    }
    return TB376FC_HID2_OK;
}

} // extern "C"

#else // !TB376FC_HID2_HOST_TEST — XNU 24A446 arm64e kernel implementation

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
#define TB376FC_HID2_BASE_CLASS IOHIDDevice
#else
#define TB376FC_HID2_BASE_CLASS IOService
#endif

extern "C" {
extern volatile uint32_t tb376fc_display_panel_powered __attribute__((weak_import));
extern volatile uint32_t tb376fc_display_dcs_asleep __attribute__((weak_import));
extern volatile uint32_t tb376fc_s2idle_current_state __attribute__((weak_import));
uint32_t tb376fc_display_wake_in_progress(void) __attribute__((weak_import));
int tb376fc_spmi_keys_inject_power(uint32_t holdMs) __attribute__((weak_import));
}

namespace {

static volatile uint64_t gLastCoverOpenMs = 0ULL;

inline void noteCoverOpenTransition(bool closed, uint64_t nowMs) {
    if (closed) {
        __atomic_store_n(&gLastCoverOpenMs, 0ULL, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&gLastCoverOpenMs, (nowMs != 0ULL) ? nowMs : 1ULL, __ATOMIC_RELEASE);
    }
}

inline uint32_t readPanelOnFlag() {
    return (&tb376fc_display_panel_powered != nullptr)
        ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
        : 1U;
}

inline uint32_t readS2IdleState() {
    return (&tb376fc_s2idle_current_state != nullptr)
        ? __atomic_load_n(&tb376fc_s2idle_current_state, __ATOMIC_ACQUIRE)
        : 0U;
}

inline uint32_t readDcsAsleepFlag() {
    return (&tb376fc_display_dcs_asleep != nullptr)
        ? ((__atomic_load_n(&tb376fc_display_dcs_asleep, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
        : 0U;
}

inline uint32_t readDispSleepInProgress(uint32_t panelOn) {
    return tb376fc_hid2_is_disp_sleep_in_progress(panelOn, readDcsAsleepFlag(), readS2IdleState());
}

inline uint32_t readDispWakeInProgress() {
    return (&tb376fc_display_wake_in_progress != nullptr)
        ? (tb376fc_display_wake_in_progress() ? 1U : 0U)
        : 0U;
}

enum Hid2DeviceRole : uint32_t {
    kHid2RoleHallCover       = 1U,
    kHid2RoleStylusPen       = 2U,
    kHid2RoleQshSensors      = 3U,
    kHid2RolePogoKeyboard    = 4U,
    kHid2RoleOrientAccel     = 5U,
    kHid2RoleDeviceOrient    = 6U,
    kHid2RoleOrientGyro      = 7U,
    kHid2RoleAmbientLight    = 8U
};

struct RoMmioWindow {
    uint64_t        physBase;
    uint64_t        bytes;
    IODeviceMemory *mem;
    IOMemoryMap    *map;
    uintptr_t       virt;
};

bool mapRoWindow(uint64_t physBase, uint64_t bytes, RoMmioWindow *out) {
    if (!out || bytes == 0ULL || tb376fc_hid2_is_forbidden_phys_range(physBase, bytes) != 0) {
        return false;
    }
    hid2ZeroBytes(out, sizeof(*out));
    out->physBase = physBase;
    out->bytes = bytes;
    out->mem = IODeviceMemory::withRange(
        static_cast<IOPhysicalAddress>(physBase),
        static_cast<IOPhysicalLength>(bytes));
    if (!out->mem) {
        return false;
    }
    out->map = out->mem->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
    if (!out->map) {
        OSSafeReleaseNULL(out->mem);
        return false;
    }
    out->virt = static_cast<uintptr_t>(out->map->getVirtualAddress());
    if (!out->virt || out->map->getLength() < bytes) {
        OSSafeReleaseNULL(out->map);
        OSSafeReleaseNULL(out->mem);
        out->virt = 0U;
        return false;
    }
    return true;
}

void unmapRoWindow(RoMmioWindow *w) {
    if (!w) {
        return;
    }
    w->virt = 0U;
    OSSafeReleaseNULL(w->map);
    OSSafeReleaseNULL(w->mem);
}

int xnuRoWindowRead32(void *rawCtx, uint64_t physAddr, uint32_t *outVal) {
    const RoMmioWindow *w = static_cast<const RoMmioWindow *>(rawCtx);
    if (!w || !outVal || !w->virt || w->bytes < 4ULL || (physAddr & 3ULL) != 0ULL) {
        return -1;
    }
    if (tb376fc_hid2_is_forbidden_phys_range(physAddr, 4ULL) != 0) {
        return -1;
    }
    if (physAddr < w->physBase || (physAddr - w->physBase) > (w->bytes - 4ULL)) {
        return -1;
    }
    const uintptr_t off = static_cast<uintptr_t>(physAddr - w->physBase);
    *outVal = *reinterpret_cast<const volatile uint32_t *>(w->virt + off);
    return 0;
}

uint64_t monotonicNowMs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns / 1000000ULL;
}

int queryBootModeFromPe() {
    uint32_t activeVal = 0U;
    uint32_t probeVal  = 0U;
    const int hasActive = PE_parse_boot_argn("tb376fc-peripherals", &activeVal, sizeof(activeVal)) ? 1 : 0;
    const int hasProbe  = PE_parse_boot_argn("tb376fc-peripherals-probe", &probeVal, sizeof(probeVal)) ? 1 : 0;
    const int mode = tb376fc_hid2_resolve_boot_mode_ext(hasActive, activeVal, hasProbe, probeVal);
    __atomic_store_n(&tb376fc_hid2_boot_mode, static_cast<uint32_t>(mode), __ATOMIC_RELEASE);
    return mode;
}

uint32_t queryDisplayRotationFromPe() {
    /* baseline default: display-rotation=270 (CA nativeRotation=1, -90 CCW) cancels
     * SpringBoard LandscapeRight (3, +90 CW via SBLandscapeOverrideEnabled + display-boot-rotation=90)
     * to 0 deg upright physical scanout (0 GPU transpose, 0 FENCE TIMEOUTs, 4x6 Landscape grid, 0 deg touch). */
    uint32_t rot = 270U;
    if (PE_parse_boot_argn("tb376fc-disp-rot", &rot, sizeof(rot))) {
        if (rot != 0U && rot != 90U && rot != 270U) {
            rot = 270U;
        }
    }
    return rot;
}

void addSingleUsagePersonality(OSArray *drivers,
                               const char *transportStr,
                               uint32_t usagePage,
                               uint32_t usage,
                               bool addSmartCoverBlessed) {
    OSDictionary *pair      = OSDictionary::withCapacity(2U);
    OSNumber     *up        = OSNumber::withNumber(static_cast<uint64_t>(usagePage), 32U);
    OSNumber     *u         = OSNumber::withNumber(static_cast<uint64_t>(usage), 32U);
    OSArray      *pairs     = OSArray::withCapacity(1U);
    OSDictionary *pers      = OSDictionary::withCapacity(8U);
    OSString     *bundle    = OSString::withCString("com.apple.iokit.IOHIDFamily");
    OSString     *cls       = OSString::withCString("IOHIDEventDriver");
    OSString     *prov      = OSString::withCString("IOHIDInterface");
    OSString     *transport = OSString::withCString(transportStr);
    OSNumber     *score     = OSNumber::withNumber(65000ULL, 32U);

    if (pair && up && u && pairs && pers && bundle && cls && prov && transport && score) {
        pair->setObject("DeviceUsagePage", up);
        pair->setObject("DeviceUsage", u);
        pairs->setObject(pair);
        pers->setObject("CFBundleIdentifier", bundle);
        pers->setObject("IOClass", cls);
        pers->setObject("IOProviderClass", prov);
        pers->setObject("Transport", transport);
        pers->setObject("IOProbeScore", score);
        pers->setObject("DeviceUsagePairs", pairs);

        if (addSmartCoverBlessed) {
            /* Single-HES 0xFF09/0x01 blessed keyboard/button usage matching 24A446 BKSmartCoverHIDEventProcessor */
            static const uint32_t kBlessedUsages[1] = {0x01U};
            OSArray *blessed = OSArray::withCapacity(1U);
            if (blessed) {
                for (unsigned i = 0U; i < 1U; ++i) {
                    OSDictionary *bp  = OSDictionary::withCapacity(2U);
                    OSNumber     *bup = OSNumber::withNumber(
                        static_cast<uint64_t>(TB376FC_HID2_PAGE_APPLE_SMART_COVER), 32U);
                    OSNumber     *bu  = OSNumber::withNumber(
                        static_cast<uint64_t>(kBlessedUsages[i]), 32U);
                    if (bp && bup && bu) {
                        bp->setObject("BlessedUsagePage", bup);
                        bp->setObject("BlessedUsage", bu);
                        blessed->setObject(bp);
                    }
                    OSSafeReleaseNULL(bu);
                    OSSafeReleaseNULL(bup);
                    OSSafeReleaseNULL(bp);
                }
                pers->setObject("BlessedUsagePairs", blessed);
                blessed->release();
            }
        }
        drivers->setObject(pers);
    }

    OSSafeReleaseNULL(score);
    OSSafeReleaseNULL(transport);
    OSSafeReleaseNULL(prov);
    OSSafeReleaseNULL(cls);
    OSSafeReleaseNULL(bundle);
    OSSafeReleaseNULL(pers);
    OSSafeReleaseNULL(pairs);
    OSSafeReleaseNULL(u);
    OSSafeReleaseNULL(up);
    OSSafeReleaseNULL(pair);
}

void registerHid2EventDriverPersonalitiesOnce() {
    static uint32_t sCatState = 0U;
    if (__atomic_load_n(&sCatState, __ATOMIC_ACQUIRE) == 2U || !gIOCatalogue) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(&sCatState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        while (__atomic_load_n(&sCatState, __ATOMIC_ACQUIRE) == 1U) {
            IOSleep(1U);
        }
        return;
    }

    OSArray *drivers = OSArray::withCapacity(12U);
    bool ok = false;
    if (drivers) {
        addSingleUsagePersonality(drivers, "TLMM-Hall", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0029U, true);
        addSingleUsagePersonality(drivers, "SPI-Stylus", TB376FC_HID2_PAGE_DIGITIZER, 0x0002U, false);
        addSingleUsagePersonality(drivers, "GLINK-QSH", TB376FC_HID2_PAGE_SENSOR, 0x0001U, false);
        addSingleUsagePersonality(drivers, "GLINK-QSH", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0003U, false);
        addSingleUsagePersonality(drivers, "GLINK-QSH", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0004U, false);
        addSingleUsagePersonality(drivers, "GLINK-QSH", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0009U, false);
        addSingleUsagePersonality(drivers, "GLINK-QSH", TB376FC_HID2_PAGE_SENSOR, TB376FC_HID2_USAGE_SNSR_DEVICE_ORIENT, false);
        addSingleUsagePersonality(drivers, "Pogo-UART", TB376FC_HID2_PAGE_GENERIC_DESKTOP, 0x0006U, false);
        addSingleUsagePersonality(drivers, "Pogo-UART", TB376FC_HID2_PAGE_CONSUMER, 0x0001U, false);
        addSingleUsagePersonality(drivers, "Pogo-UART", TB376FC_HID2_PAGE_GENERIC_DESKTOP, 0x0002U, false);
        ok = gIOCatalogue->addDrivers(drivers, false);
        drivers->release();
    }
    __atomic_store_n(&sCatState, ok ? 2U : 0U, __ATOMIC_RELEASE);
}

uint32_t gOrientEnableRearmTicks = 0U;
uint32_t gOrientSbSyncArmSeq     = 0U;
uint64_t gOrientSbSyncArmMs      = 0ULL;
uint32_t gOrientSbSyncOverride   = 0U;

} // namespace

class Tb376fcHid2Device : public TB376FC_HID2_BASE_CLASS {
    OSDeclareDefaultStructors(Tb376fcHid2Device)

    uint32_t role_{0U};
    uint32_t viewportMode_{TB376FC_HID2_VIEWPORT_SAFE_GOP};
    IOLock  *ioLock_{nullptr};
    uint64_t lastPubSeq_{0ULL};
    uint32_t reportIntervalUs_{8000U};
    uint32_t reportLatencyUs_{0U};
    uint32_t maxFifoEvents_{0U};
    uint32_t setReportCount_{0U};

    const uint8_t *descriptorBytes(size_t *outLen) const;
    const char    *roleTransport() const;
    const char    *roleProduct() const;
    const char    *roleRegistryName() const;
    uint32_t       roleProductId() const;
    uint32_t       rolePrimaryUsagePage() const;
    uint32_t       rolePrimaryUsage() const;
    uint32_t       roleMaxInputBytes() const;
    void           publishInitialRoleProperties();

public:
    bool configureRole(uint32_t role, uint32_t viewportMode = TB376FC_HID2_VIEWPORT_SAFE_GOP);
    bool init(OSDictionary *properties = nullptr) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    OSString *newTransportString() const override;
    OSString *newProductString() const override;
    IOReturn  newReportDescriptor(IOMemoryDescriptor **descriptor) const override;
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
    IOReturn  getReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override;
    IOReturn  setReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override;
#pragma clang diagnostic pop
#else
    OSString *newTransportString() const;
    OSString *newProductString() const;
    IOReturn  newReportDescriptor(IOMemoryDescriptor **descriptor) const;
#endif

    uint32_t setReportCount() const { return __atomic_load_n(&setReportCount_, __ATOMIC_ACQUIRE); }
    uint32_t currentReportIntervalUs() const { return __atomic_load_n(&reportIntervalUs_, __ATOMIC_ACQUIRE); }

    IOReturn emitInputReportGated(const uint8_t *bytes, size_t len);
    void     publishQshTelemetryGated(uint64_t seq, bool hasAls, uint32_t lux,
                                      uint32_t cctK, bool hasAccel, uint8_t orient);
    void     publishHallStateGated(uint64_t seq, uint8_t mask);
};

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
OSDefineMetaClassAndStructors(Tb376fcHid2Device, IOHIDDevice)
#else
OSDefineMetaClassAndStructors(Tb376fcHid2Device, IOService)
#endif

bool Tb376fcHid2Device::init(OSDictionary *properties) {
    if (!TB376FC_HID2_BASE_CLASS::init(properties)) {
        return false;
    }
    role_ = 0U;
    viewportMode_ = TB376FC_HID2_VIEWPORT_SAFE_GOP;
    lastPubSeq_ = 0ULL;
    reportIntervalUs_ = 8000U;
    reportLatencyUs_ = 0U;
    maxFifoEvents_ = 0U;
    setReportCount_ = 0U;
    ioLock_ = IOLockAlloc();
    return (ioLock_ != nullptr);
}

bool Tb376fcHid2Device::configureRole(uint32_t role, uint32_t viewportMode) {
    if (role < kHid2RoleHallCover || role > kHid2RoleAmbientLight) {
        return false;
    }
    if (viewportMode != TB376FC_HID2_VIEWPORT_SAFE_GOP &&
        viewportMode != TB376FC_HID2_VIEWPORT_FULL_PANEL) {
        return false;
    }
    role_ = role;
    viewportMode_ = viewportMode;
    setName(roleRegistryName());
    return true;
}

const uint8_t *Tb376fcHid2Device::descriptorBytes(size_t *outLen) const {
    if (!outLen) return nullptr;
    switch (role_) {
        case kHid2RoleHallCover:
            *outLen = sizeof(tb376fc_hid2_hall_report_descriptor);
            return tb376fc_hid2_hall_report_descriptor;
        case kHid2RoleStylusPen:
            return tb376fc_hid2_stylus_descriptor_for_viewport(static_cast<int>(viewportMode_), outLen);
        case kHid2RoleQshSensors:
            *outLen = sizeof(tb376fc_hid2_qsh_report_descriptor);
            return tb376fc_hid2_qsh_report_descriptor;
        case kHid2RolePogoKeyboard:
            *outLen = sizeof(tb376fc_hid2_pogo_report_descriptor);
            return tb376fc_hid2_pogo_report_descriptor;
        case kHid2RoleOrientAccel:
            *outLen = sizeof(tb376fc_hid2_orient_accel_report_descriptor);
            return tb376fc_hid2_orient_accel_report_descriptor;
        case kHid2RoleDeviceOrient:
            *outLen = sizeof(tb376fc_hid2_device_orient_report_descriptor);
            return tb376fc_hid2_device_orient_report_descriptor;
        case kHid2RoleOrientGyro:
            *outLen = sizeof(tb376fc_hid2_orient_gyro_report_descriptor);
            return tb376fc_hid2_orient_gyro_report_descriptor;
        case kHid2RoleAmbientLight:
            *outLen = sizeof(tb376fc_hid2_als_report_descriptor);
            return tb376fc_hid2_als_report_descriptor;
        default:
            *outLen = 0U;
            return nullptr;
    }
}

const char *Tb376fcHid2Device::roleTransport() const {
    switch (role_) {
        case kHid2RoleHallCover:    return "TLMM-Hall";
        case kHid2RoleStylusPen:    return "SPI-Stylus";
        case kHid2RoleQshSensors:   return "GLINK-QSH";
        case kHid2RolePogoKeyboard: return "Pogo-UART";
        case kHid2RoleOrientAccel:  return "GLINK-QSH";
        case kHid2RoleDeviceOrient: return "GLINK-QSH";
        case kHid2RoleOrientGyro:   return "GLINK-QSH";
        case kHid2RoleAmbientLight: return "GLINK-QSH";
        default:                    return "Internal";
    }
}

const char *Tb376fcHid2Device::roleProduct() const {
    switch (role_) {
        case kHid2RoleHallCover:    return "Lenovo TB376FC Smart Cover Hall Sensor";
        case kHid2RoleStylusPen:    return "Lenovo TB376FC NT36536 Active Stylus";
        case kHid2RoleQshSensors:   return "Lenovo TB376FC QSH Accel/Gyro/ALS Hub";
        case kHid2RolePogoKeyboard: return "Lenovo TB376FC Magnetic Pogo Keyboard";
        case kHid2RoleOrientAccel:  return "Lenovo TB376FC AppleVendor Orientation Accel";
        case kHid2RoleDeviceOrient: return "Lenovo TB376FC Device Orientation Sensor";
        case kHid2RoleOrientGyro:   return "Lenovo TB376FC AppleVendor Orientation Gyro";
        case kHid2RoleAmbientLight: return "Lenovo TB376FC Ambient Light Sensor";
        default:                    return "Lenovo TB376FC HID Peripheral";
    }
}

const char *Tb376fcHid2Device::roleRegistryName() const {
    switch (role_) {
        case kHid2RoleHallCover:    return "AppleSmartCoverHIDDevice";
        case kHid2RoleStylusPen:    return "TB376FCActiveStylusDigitizer";
        case kHid2RoleQshSensors:   return "TB376FCQshSensorHub";
        case kHid2RolePogoKeyboard: return "TB376FCPogoKeyboard";
        case kHid2RoleOrientAccel:  return "TB376FCAppleOrientationAccel";
        case kHid2RoleDeviceOrient: return "TB376FCAppleDeviceOrientation";
        case kHid2RoleOrientGyro:   return "TB376FCAppleOrientationGyro";
        case kHid2RoleAmbientLight: return "TB376FCAmbientLightSensor";
        default:                    return "TB376FCHid2Device";
    }
}

uint32_t Tb376fcHid2Device::roleProductId() const {
    return 0x3760U + role_;
}

uint32_t Tb376fcHid2Device::rolePrimaryUsagePage() const {
    switch (role_) {
        case kHid2RoleHallCover:    return TB376FC_HID2_PAGE_APPLE_VENDOR;
        case kHid2RoleStylusPen:    return TB376FC_HID2_PAGE_DIGITIZER;
        case kHid2RoleQshSensors:   return TB376FC_HID2_PAGE_SENSOR;
        case kHid2RolePogoKeyboard: return TB376FC_HID2_PAGE_GENERIC_DESKTOP;
        case kHid2RoleOrientAccel:  return TB376FC_HID2_PAGE_APPLE_VENDOR;
        case kHid2RoleDeviceOrient: return TB376FC_HID2_PAGE_SENSOR;
        case kHid2RoleOrientGyro:   return TB376FC_HID2_PAGE_APPLE_VENDOR;
        case kHid2RoleAmbientLight: return TB376FC_HID2_PAGE_APPLE_VENDOR;
        default:                    return 0U;
    }
}

uint32_t Tb376fcHid2Device::rolePrimaryUsage() const {
    switch (role_) {
        case kHid2RoleHallCover:    return 0x0029U;
        case kHid2RoleStylusPen:    return 0x0002U;
        case kHid2RoleQshSensors:   return 0x0001U;
        case kHid2RolePogoKeyboard: return 0x0006U;
        case kHid2RoleOrientAccel:  return 0x0003U;
        case kHid2RoleDeviceOrient: return TB376FC_HID2_USAGE_SNSR_DEVICE_ORIENT;
        case kHid2RoleOrientGyro:   return 0x0009U;
        case kHid2RoleAmbientLight: return 0x0004U;
        default:                    return 0U;
    }
}

uint32_t Tb376fcHid2Device::roleMaxInputBytes() const {
    switch (role_) {
        case kHid2RoleHallCover:    return TB376FC_HID2_HALL_REPORT_BYTES;
        case kHid2RoleStylusPen:    return TB376FC_HID2_STYLUS_REPORT_BYTES;
        case kHid2RoleQshSensors:   return TB376FC_HID2_QSH_GYRO_REPORT_BYTES;
        case kHid2RolePogoKeyboard: return TB376FC_HID2_POGO_KBD_REPORT_BYTES;
        case kHid2RoleOrientAccel:  return TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES;
        case kHid2RoleDeviceOrient: return TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES;
        case kHid2RoleOrientGyro:   return TB376FC_HID2_ORIENT_GYRO_REPORT_BYTES;
        case kHid2RoleAmbientLight: return TB376FC_HID2_ALS_REPORT_BYTES;
        default:                    return 0U;
    }
}

OSString *Tb376fcHid2Device::newTransportString() const {
    return OSString::withCString(roleTransport());
}

OSString *Tb376fcHid2Device::newProductString() const {
    return OSString::withCString(roleProduct());
}

IOReturn Tb376fcHid2Device::newReportDescriptor(IOMemoryDescriptor **descriptor) const {
    if (!descriptor) {
        return kIOReturnBadArgument;
    }
    size_t len = 0U;
    const uint8_t *bytes = descriptorBytes(&len);
    if (!bytes || len == 0U ||
        tb376fc_hid2_validate_report_descriptor(bytes, len, nullptr) != TB376FC_HID2_OK) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(
        bytes, static_cast<vm_size_t>(len), kIODirectionOut);
    if (!buf) {
        return kIOReturnNoMemory;
    }
    *descriptor = buf;
    return kIOReturnSuccess;
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
IOReturn Tb376fcHid2Device::getReport(IOMemoryDescriptor *report,
                                      IOHIDReportType reportType,
                                      IOOptionBits options) {
    if (!report) {
        return kIOReturnBadArgument;
    }
    const uint32_t reportId = static_cast<uint32_t>(options & 0xFFU);
    if (reportType == kIOHIDReportTypeFeature &&
        reportId == TB376FC_HID2_SENSOR_PROP_FEATURE_ID) {
        uint8_t buf[13];
        buf[0] = static_cast<uint8_t>(TB376FC_HID2_SENSOR_PROP_FEATURE_ID);
        uint32_t ri = 8000U;
        uint32_t rl = 0U;
        uint32_t fifo = 0U;
        if (ioLock_) {
            IOLockLock(ioLock_);
            ri = reportIntervalUs_;
            rl = reportLatencyUs_;
            fifo = maxFifoEvents_;
            IOLockUnlock(ioLock_);
        }
        buf[1]  = static_cast<uint8_t>(ri & 0xFFU);
        buf[2]  = static_cast<uint8_t>((ri >> 8U) & 0xFFU);
        buf[3]  = static_cast<uint8_t>((ri >> 16U) & 0xFFU);
        buf[4]  = static_cast<uint8_t>((ri >> 24U) & 0xFFU);
        buf[5]  = static_cast<uint8_t>(rl & 0xFFU);
        buf[6]  = static_cast<uint8_t>((rl >> 8U) & 0xFFU);
        buf[7]  = static_cast<uint8_t>((rl >> 16U) & 0xFFU);
        buf[8]  = static_cast<uint8_t>((rl >> 24U) & 0xFFU);
        buf[9]  = static_cast<uint8_t>(fifo & 0xFFU);
        buf[10] = static_cast<uint8_t>((fifo >> 8U) & 0xFFU);
        buf[11] = static_cast<uint8_t>((fifo >> 16U) & 0xFFU);
        buf[12] = static_cast<uint8_t>((fifo >> 24U) & 0xFFU);
        const IOByteCount len = report->getLength();
        if (len >= 13U) {
            report->writeBytes(0, buf, 13U);
        } else if (len == 12U) {
            report->writeBytes(0, buf + 1, 12U);
        } else {
            return kIOReturnBadArgument;
        }
        return kIOReturnSuccess;
    }
    return kIOReturnUnsupported;
}

IOReturn Tb376fcHid2Device::setReport(IOMemoryDescriptor *report,
                                      IOHIDReportType reportType,
                                      IOOptionBits options) {
    if (!report) {
        return kIOReturnBadArgument;
    }
    const uint32_t reportId = static_cast<uint32_t>(options & 0xFFU);
    uint8_t buf[16];
    for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = 0U;
    const IOByteCount len = report->getLength();
    const IOByteCount copyLen = (len < sizeof(buf)) ? len : sizeof(buf);
    if (copyLen > 0U) {
        report->readBytes(0, buf, copyLen);
    }
    uint32_t ri = 0U;
    uint32_t rl = 0U;
    uint32_t fifo = 0U;
    uint32_t cnt = 0U;
    if (reportType == kIOHIDReportTypeFeature &&
        reportId == TB376FC_HID2_SENSOR_PROP_FEATURE_ID) {
        const size_t off = (copyLen >= 13U && buf[0] == TB376FC_HID2_SENSOR_PROP_FEATURE_ID) ? 1U : 0U;
        if (copyLen < off + 12U) {
            return kIOReturnBadArgument;
        }
        ri = static_cast<uint32_t>(buf[off + 0U]) |
             (static_cast<uint32_t>(buf[off + 1U]) << 8U) |
             (static_cast<uint32_t>(buf[off + 2U]) << 16U) |
             (static_cast<uint32_t>(buf[off + 3U]) << 24U);
        rl = static_cast<uint32_t>(buf[off + 4U]) |
             (static_cast<uint32_t>(buf[off + 5U]) << 8U) |
             (static_cast<uint32_t>(buf[off + 6U]) << 16U) |
             (static_cast<uint32_t>(buf[off + 7U]) << 24U);
        fifo = static_cast<uint32_t>(buf[off + 8U]) |
               (static_cast<uint32_t>(buf[off + 9U]) << 8U) |
               (static_cast<uint32_t>(buf[off + 10U]) << 16U) |
               (static_cast<uint32_t>(buf[off + 11U]) << 24U);
        if (ioLock_) {
            IOLockLock(ioLock_);
            __atomic_store_n(&reportIntervalUs_, ri, __ATOMIC_RELEASE);
            reportLatencyUs_ = rl;
            maxFifoEvents_ = fifo;
            cnt = __atomic_add_fetch(&setReportCount_, 1U, __ATOMIC_RELEASE);
            IOLockUnlock(ioLock_);
        }
        setProperty("ReportInterval", static_cast<uint64_t>(ri), 32U);
        if (role_ == kHid2RoleDeviceOrient && ri != 0U) {
            __atomic_store_n(&gOrientEnableRearmTicks, 5U, __ATOMIC_RELEASE);
            __atomic_store_n(&gOrientSbSyncArmMs, monotonicNowMs(), __ATOMIC_RELEASE);
            __atomic_fetch_add(&gOrientSbSyncArmSeq, 1U, __ATOMIC_ACQ_REL);
        }
    } else if (ioLock_) {
        IOLockLock(ioLock_);
        cnt = __atomic_add_fetch(&setReportCount_, 1U, __ATOMIC_RELEASE);
        IOLockUnlock(ioLock_);
    }
    if (role_ == kHid2RoleDeviceOrient && cnt <= 12U) {
        IOLog("[tb376fc-hid2] setReport r=%u id=%u ri=%u fifo=%u cnt=%u\n",
              role_, reportId, ri, fifo, cnt);
    }
    return kIOReturnSuccess;
}
#endif

void Tb376fcHid2Device::publishInitialRoleProperties() {
    setProperty("Transport", roleTransport());
    setProperty("Manufacturer", "Lenovo");
    setProperty("Product", roleProduct());
    setProperty("VendorID", static_cast<uint64_t>(0x17EFU), 32U);
    setProperty("ProductID", static_cast<uint64_t>(roleProductId()), 32U);
    setProperty("LocationID", static_cast<uint64_t>(0x376FC200ULL | role_), 32U);
    setProperty("Built-In", (role_ == kHid2RolePogoKeyboard) ? kOSBooleanFalse : kOSBooleanTrue);
    setProperty("PrimaryUsagePage", static_cast<uint64_t>(rolePrimaryUsagePage()), 32U);
    setProperty("PrimaryUsage", static_cast<uint64_t>(rolePrimaryUsage()), 32U);
    setProperty("MaxInputReportSize", static_cast<uint64_t>(roleMaxInputBytes()), 32U);
    setProperty("ReportInterval",
                static_cast<uint64_t>((role_ == kHid2RoleAmbientLight) ? 250000ULL : 8000ULL), 32U);
    if (role_ == kHid2RoleStylusPen) {
        setProperty("DisplayIntegrated", kOSBooleanTrue);
    } else if (role_ == kHid2RoleAmbientLight) {
        unsigned ttArg = 1U;
        (void)PE_parse_boot_argn("tb376fc-truetone", &ttArg, sizeof(ttArg));
        setProperty("Placement", static_cast<uint64_t>(1ULL), 32U);
        setProperty("Orientation", static_cast<uint64_t>(1ULL), 32U);
        setProperty("SensorLocation", static_cast<uint64_t>(0ULL), 32U);
        setProperty("ALSSensorType", static_cast<uint64_t>(ttArg != 0U ? 8ULL : 1ULL), 32U);
        setProperty("SupportedHIDEventMask", static_cast<uint64_t>(1ULL << 12U), 64U);
    }

    size_t descLen = 0U;
    const uint8_t *descPtr = descriptorBytes(&descLen);
    if (descPtr && descLen > 0U &&
        tb376fc_hid2_validate_report_descriptor(descPtr, descLen, nullptr) == TB376FC_HID2_OK) {
        OSData *d = OSData::withBytes(descPtr, static_cast<unsigned int>(descLen));
        if (d) {
            setProperty("ReportDescriptor", d);
            d->release();
        }
    }
}

bool Tb376fcHid2Device::start(IOService *provider) {
    if (!provider || !ioLock_ || role_ == 0U) {
        return false;
    }
    registerHid2EventDriverPersonalitiesOnce();
    publishInitialRoleProperties();
    if (!TB376FC_HID2_BASE_CLASS::start(provider)) {
        return false;
    }
    registerService();
    return true;
}

void Tb376fcHid2Device::stop(IOService *provider) {
    TB376FC_HID2_BASE_CLASS::stop(provider);
}

void Tb376fcHid2Device::free() {
    if (ioLock_) {
        IOLockFree(ioLock_);
        ioLock_ = nullptr;
    }
    TB376FC_HID2_BASE_CLASS::free();
}

IOReturn Tb376fcHid2Device::emitInputReportGated(const uint8_t *bytes, size_t len) {
    if (!bytes || len == 0U || !ioLock_) {
        return kIOReturnBadArgument;
    }
    IOBufferMemoryDescriptor *mem = IOBufferMemoryDescriptor::withBytes(
        bytes, static_cast<vm_size_t>(len), kIODirectionIn);
    if (!mem) {
        return kIOReturnNoMemory;
    }
    IOReturn rc = kIOReturnSuccess;
    IOLockLock(ioLock_);
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    rc = handleReport(mem, kIOHIDReportTypeInput, 0U);
#endif
    IOLockUnlock(ioLock_);
    mem->release();
    return rc;
}

void Tb376fcHid2Device::publishQshTelemetryGated(uint64_t seq, bool hasAls, uint32_t lux,
                                                 uint32_t cctK, bool hasAccel, uint8_t orient) {
    if (!ioLock_) return;
    IOLockLock(ioLock_);
    if (seq > lastPubSeq_) {
        lastPubSeq_ = seq;
        if (hasAls) {
            setProperty("IlluminanceLux", static_cast<uint64_t>(lux), 32U);
            setProperty("ColorTemperatureK", static_cast<uint64_t>(cctK), 32U);
        }
        if (hasAccel) {
            setProperty("DeviceOrientationUsage", static_cast<uint64_t>(orient), 32U);
        }
    }
    IOLockUnlock(ioLock_);
}

void Tb376fcHid2Device::publishHallStateGated(uint64_t seq, uint8_t mask) {
    if (!ioLock_) return;
    IOLockLock(ioLock_);
    if (seq > lastPubSeq_) {
        lastPubSeq_ = seq;
        setProperty("SmartCoverClosed",
                    (mask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? kOSBooleanTrue : kOSBooleanFalse);
        setProperty("HallBitMask", static_cast<uint64_t>(mask), 32U);
    }
    IOLockUnlock(ioLock_);
}

namespace {

struct Hid2RuntimeContext {
    RoMmioWindow            tlmmWin{};
    RoMmioWindow            uartWin{};
    Tb376fcHid2RoMmioOps    tlmmOps{};
    Tb376fcHid2RoMmioOps    uartOps{};
    IOLock                 *attachLock{nullptr};
    IOLock                 *stateLock{nullptr};
    Tb376fcHid2HallState    hallState{};
    Tb376fcHid2QshState     qshState{};
    Tb376fcHid2PogoState    pogoState{};
    uint64_t                pubSeq{0ULL};
    uint32_t                viewportMode{TB376FC_HID2_VIEWPORT_SAFE_GOP};
    uint8_t                 stylusWasInRange{0U};
    uint32_t                pollPeriodMs{20U};
    IOService              *providerRoot{nullptr};
    Tb376fcHid2Device      *hallDev{nullptr};
    Tb376fcHid2Device      *stylusDev{nullptr};
    Tb376fcHid2Device      *qshDev{nullptr};
    Tb376fcHid2Device      *orientAccelDev{nullptr};
    Tb376fcHid2Device      *deviceOrientDev{nullptr};
    Tb376fcHid2Device      *orientGyroDev{nullptr};
    Tb376fcHid2Device      *alsDev{nullptr};
    Tb376fcHid2Device      *pogoDev{nullptr};
    Tb376fcHid2HallRailState hallRail{};
    uint8_t                 qshHallLive{0U};
    uint8_t                 hallPowerEnabled{1U};
    uint8_t                 lastFolioRawLevel{0xFFU};
    uint8_t                 hallLogCount{0U};
    uint8_t                 hallWakeHintPending{0U};
    uint64_t                lastHallPowerMs{0ULL};
    uint64_t                hallWakeHintMs{0ULL};
    Tb376fcHid2StandbyHallState standbyHall{};
    Tb376fcHid2StandbyHallState awakeReconcile{};
    Tb376fcHid2OpenWakeState    openWake{};
    Tb376fcHid2CloseLockState   closeLock{};
    uint64_t                startMs{0ULL};
    uint32_t                defaultDispRot{270U};
    uint8_t                 defaultOrient{TB376FC_HID2_ORIENT_LANDSCAPE_LEFT};
    uint8_t                 lastLiveOrient{0U};
    uint8_t                 qshOrientPublished{0U};
    uint8_t                 seenRealNonFlatOrient{0U};
    Tb376fcHid2SbOrientSyncState sbOrientSync{};
    uint32_t                lastSbSyncArmSeq{0U};
    uint8_t                 orientPulseIdx{0U};
    uint8_t                 orientPulsePendingSet{0U};
    uint8_t                 livePostBootRearmed{0U};
    uint8_t                 drvPropsSynced{0U};
    int16_t                 defaultAxMg{-1000};
    int16_t                 defaultAyMg{0};
    int16_t                 defaultAzMg{0};
    uint32_t                accelTickDiv{0U};
    uint64_t                lastQshImuFeedMs{0ULL};
    uint64_t                lastAlsPollCheckMs{0ULL};
    uint32_t                alsPrevUc{0U};
    uint8_t                 alsLateXrayDone{0U};
    uint8_t                 inStandbySleep{0U};
    thread_t                pollThread{nullptr};
    volatile uint32_t       stopping{0U};
    volatile uint32_t       wakePending{0U};
    volatile uint32_t       pollThreadExited{1U};
    volatile uint32_t       activeCallers{0U};
};

IOLock             *gLifecycleLock = nullptr;
uint32_t            gLifecycleLockInitState = 0U;
IOLock             *gMgrLock = nullptr;
uint32_t            gMgrLockInitState = 0U;
Hid2RuntimeContext *gRuntime = nullptr;

IOLock *ensureLifecycleLock() {
    if (__atomic_load_n(&gLifecycleLockInitState, __ATOMIC_ACQUIRE) == 2U) {
        return gLifecycleLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(&gLifecycleLockInitState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gLifecycleLock = IOLockAlloc();
        __atomic_store_n(&gLifecycleLockInitState, (gLifecycleLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gLifecycleLock;
    }
    while (__atomic_load_n(&gLifecycleLockInitState, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gLifecycleLock;
}

IOLock *ensureMgrLock() {
    if (__atomic_load_n(&gMgrLockInitState, __ATOMIC_ACQUIRE) == 2U) {
        return gMgrLock;
    }
    uint32_t expected = 0U;
    if (__atomic_compare_exchange_n(&gMgrLockInitState, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        gMgrLock = IOLockAlloc();
        __atomic_store_n(&gMgrLockInitState, (gMgrLock != nullptr) ? 2U : 0U, __ATOMIC_RELEASE);
        return gMgrLock;
    }
    while (__atomic_load_n(&gMgrLockInitState, __ATOMIC_ACQUIRE) == 1U) {
        IOSleep(1U);
    }
    return gMgrLock;
}

Hid2RuntimeContext *acquireRuntime() {
    IOLock *lk = ensureMgrLock();
    if (!lk) return nullptr;
    IOLockLock(lk);
    Hid2RuntimeContext *rt = __atomic_load_n(&gRuntime, __ATOMIC_ACQUIRE);
    if (rt && __atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        __atomic_fetch_add(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    } else {
        rt = nullptr;
    }
    IOLockUnlock(lk);
    return rt;
}

void releaseRuntime(Hid2RuntimeContext *rt) {
    if (!rt) return;
    IOLock *lk = ensureMgrLock();
    if (lk) IOLockLock(lk);
    __atomic_fetch_sub(&rt->activeCallers, 1U, __ATOMIC_ACQ_REL);
    if (lk) IOLockUnlock(lk);
}

Tb376fcHid2Device *createAndStartDevice(IOService *root, uint32_t role,
                                        uint32_t viewportMode = TB376FC_HID2_VIEWPORT_SAFE_GOP) {
    if (!root) return nullptr;
    Tb376fcHid2Device *dev = OSTypeAlloc(Tb376fcHid2Device);
    if (!dev) return nullptr;
    if (!dev->init(nullptr) || !dev->configureRole(role, viewportMode)) {
        dev->release();
        return nullptr;
    }
    if (!dev->attach(root)) {
        dev->release();
        return nullptr;
    }
    if (!dev->start(root)) {
        dev->detach(root);
        dev->release();
        return nullptr;
    }
    return dev;
}

void stopAndDestroyDevice(IOService *root, Tb376fcHid2Device **devSlot) {
    if (!devSlot || !*devSlot) return;
    Tb376fcHid2Device *dev = *devSlot;
    *devSlot = nullptr;
    dev->terminate(kIOServiceRequired | kIOServiceSynchronous);
    if (root && dev->getProvider() == root) {
        dev->stop(root);
        dev->detach(root);
    }
    dev->release();
}

uint64_t nextSensorTimestampTicks() {
    static uint64_t sLastSensorTs = 0ULL;
    uint64_t now = mach_continuous_time();
    if (now == 0ULL) now = 1ULL;
    uint64_t prev = __atomic_load_n(&sLastSensorTs, __ATOMIC_RELAXED);
    for (;;) {
        const uint64_t next = (now > prev) ? now : (prev + 1ULL);
        if (__atomic_compare_exchange_n(&sLastSensorTs, &prev, next, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            return next;
        }
    }
}

static bool tb376fcAlsTrueToneEnabled() {
    static uint32_t sInit = 0U;
    static uint32_t sEn = 1U;
    if (sInit == 0U) {
        unsigned v = 1U;
        (void)PE_parse_boot_argn("tb376fc-truetone", &v, sizeof(v));
        sEn = (v != 0U) ? 1U : 0U;
        sInit = 1U;
    }
    return sEn != 0U;
}

static bool tb376fcAlsStandbyEnabled() {
    static uint32_t sInit = 0U;
    static uint32_t sEn = 1U;
    if (sInit == 0U) {
        unsigned v = 1U;
        (void)PE_parse_boot_argn("tb376fc-standby", &v, sizeof(v));
        sEn = (v != 0U) ? 1U : 0U;
        sInit = 1U;
    }
    return sEn != 0U;
}

static IORegistryEntry *ensureAlsColorDtChild(IORegistryEntry *parent, const char *name) {
    if (!parent || !name) return nullptr;
    if (IORegistryEntry *ex = parent->childFromPath(name, gIODTPlane)) {
        return ex;
    }
    OSDictionary *props = OSDictionary::withCapacity(4U);
    if (!props) return nullptr;
    IORegistryEntry *node = OSTypeAlloc(IORegistryEntry);
    if (!node || !node->init(props)) {
        OSSafeReleaseNULL(node);
        props->release();
        return nullptr;
    }
    props->release();
    node->setName(name);
    if (!node->attachToParent(parent, gIODTPlane)) {
        node->release();
        return nullptr;
    }
    return node;
}

// Publishes IODeviceTree:/arm-io/aop/iop-aop-nub/als with als-supports-color=1 so CoreBrightness
// CBU_IsHarmonySupported() enables native True Tone (Harmony) without modifying the sealed ADT!
static void publishTrueToneDtHarmonyNode() {
    if (!tb376fcAlsTrueToneEnabled()) {
        IOLog("[tb376fc-truetone] disabled via boot-arg tb376fc-truetone=0\n");
        return;
    }
    IORegistryEntry *armIo = IORegistryEntry::fromPath("/arm-io", gIODTPlane);
    if (!armIo) {
        IOLog("[tb376fc-truetone] WARN IODeviceTree:/arm-io missing\n");
        return;
    }
    IORegistryEntry *aop = ensureAlsColorDtChild(armIo, "aop");
    IORegistryEntry *nub = aop ? ensureAlsColorDtChild(aop, "iop-aop-nub") : nullptr;
    IORegistryEntry *als = nub ? ensureAlsColorDtChild(nub, "als") : nullptr;
    if (als) {
        const uint8_t one = 1U;
        if (OSData *d = OSData::withBytes(&one, 1U)) {
            als->setProperty("als-supports-color", d);
            d->release();
        }
        als->setProperty("als-color-channel-count", static_cast<uint64_t>(4ULL), 32U);
    }
    OSSafeReleaseNULL(als);
    OSSafeReleaseNULL(nub);
    OSSafeReleaseNULL(aop);
    OSSafeReleaseNULL(armIo);

    IORegistryEntry *chk = IORegistryEntry::fromPath("/arm-io/aop/iop-aop-nub/als", gIODTPlane);
    IOLog("[tb376fc-truetone] dt-published=%u /arm-io/aop/iop-aop-nub/als als-supports-color=1\n",
          chk ? 1U : 0U);
    OSSafeReleaseNULL(chk);
}

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
// Zero-vtable-mutation PAC bridge for TB376FCAmbientLightSensor's IOHIDEventDriver.
// IOHIDEventDriver::parseElements has no ALS parser on 24A446, so we resolve Apple's own
// IOHIDEventService::dispatchAmbientLightSensorEvent (origDispatch + 0x11714, verified
// BTI+PACIBSP + BL target == origDispatch + 0x14d0) from the matched IOHIDEventDriver's
// PAC-authenticated slot 198 (0x1134) WITHOUT mutating drv's ROM vtable!
static constexpr uint64_t kAlsDispatchFromDispatchOff = 0x11714ULL;
static constexpr uint64_t kAlsCtorFromDispatchOff     = 0x14d0ULL;
static constexpr uint32_t kArm64InsnBtiC              = 0xd503245fU;
static constexpr uint32_t kArm64InsnPacibsp           = 0xd503237fU;

void      *gAlsDispatchFn       = nullptr;
void      *gAlsCtorFn           = nullptr;
void      *gAlsOrigDispatchFn   = nullptr;
IOService *gAlsWrappedDrvObj    = nullptr;
uint32_t   gAlsBridgeInstalling = 0U;
uint32_t   gAlsLastLux          = 300U;
uint32_t   gAlsLastMlux         = 300000U;
uint32_t   gAlsLastCh0          = 5500U;
uint32_t   gAlsLastCx           = 0U;
uint32_t   gAlsLastCy           = 0U;
uint32_t   gAlsHidDispatchCount = 0U;
uint64_t   gAlsLastDispatchNs   = 0ULL;

static inline uint64_t alsBlendPacDisc(const void *addr, uint16_t disc) {
    return (reinterpret_cast<uint64_t>(addr) & 0x0000ffffffffffffULL) |
           (static_cast<uint64_t>(disc) << 48);
}

static inline void **alsAuthObjVtable(void *obj) {
    uint64_t raw = *reinterpret_cast<uint64_t *>(obj);
    const uint64_t mod = alsBlendPacDisc(obj, 0xcda1U);
    uint64_t stripped = 0ULL;
    __asm__ volatile(
        "autda %0, %2\n\t"
        "mov %1, %0\n\t"
        "xpacd %1\n\t"
        : "+r"(raw), "=&r"(stripped)
        : "r"(mod));
    return (raw == stripped && raw != 0ULL) ? reinterpret_cast<void **>(raw) : nullptr;
}

static inline uint64_t alsAuthCodePtr(void *signedPtr, const void *slotAddr, uint16_t disc, bool *ok) {
    uint64_t val = reinterpret_cast<uint64_t>(signedPtr);
    const uint64_t mod = alsBlendPacDisc(slotAddr, disc);
    uint64_t stripped = 0ULL;
    __asm__ volatile(
        "autia %0, %2\n\t"
        "mov %1, %0\n\t"
        "xpaci %1\n\t"
        : "+r"(val), "=&r"(stripped)
        : "r"(mod));
    if (ok) {
        *ok = (val == stripped && val != 0ULL);
    }
    return val;
}

static uint32_t countAlsUserClients(IOService *drv) {
    if (!drv) return 0U;
    uint32_t cnt = 0U;
    if (OSIterator *ucIt = drv->getChildIterator(gIOServicePlane)) {
        while (OSObject *uObj = ucIt->getNextObject()) {
            const OSMetaClass *mc = uObj->getMetaClass();
            const char *cn = mc ? mc->getClassName() : nullptr;
            if (cn && strcmp(cn, "IOHIDEventServiceUserClient") == 0) {
                cnt++;
            }
        }
        ucIt->release();
    }
    return cnt;
}

static void installAlsEventDriverBridge(IOService *drv) {
    if (!drv || __atomic_load_n(&gAlsWrappedDrvObj, __ATOMIC_ACQUIRE) != nullptr) {
        return;
    }
    uint32_t expected = 0U;
    if (!__atomic_compare_exchange_n(
            &gAlsBridgeInstalling, &expected, 1U, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (__atomic_load_n(&gAlsWrappedDrvObj, __ATOMIC_ACQUIRE) != nullptr) {
        __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    const OSMetaClass *mc = drv->getMetaClass();
    const char *clsName = mc ? mc->getClassName() : nullptr;
    if (!clsName || strcmp(clsName, "IOHIDEventDriver") != 0) {
        __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    void **origVt = alsAuthObjVtable(drv);
    if (!origVt) {
        __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    bool dispOk = false;
    const uint64_t origDispatch = alsAuthCodePtr(
        origVt[kTb376fcEventDriverDispatchSlot],
        &origVt[kTb376fcEventDriverDispatchSlot],
        kTb376fcEventDriverDispatchDiv,
        &dispOk);
    if (!dispOk) {
        __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    const uint64_t dispatchAls = origDispatch + kAlsDispatchFromDispatchOff;
    const uint64_t alsCtor = origDispatch + kAlsCtorFromDispatchOff;
    const volatile uint32_t *insns = reinterpret_cast<const volatile uint32_t *>(dispatchAls);
    const volatile uint32_t *ctorInsns = reinterpret_cast<const volatile uint32_t *>(alsCtor);
    if (insns[0] != kArm64InsnBtiC || insns[1] != kArm64InsnPacibsp ||
        ctorInsns[0] != kArm64InsnBtiC || ctorInsns[1] != kArm64InsnPacibsp) {
        IOLog("[tb376fc-als-hid] sig mismatch 0x%x/0x%x\n",
              static_cast<unsigned>(insns[0]), static_cast<unsigned>(ctorInsns[0]));
        __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
        return;
    }
    drv->retain();
    __atomic_store_n(&gAlsCtorFn, reinterpret_cast<void *>(alsCtor), __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsOrigDispatchFn, reinterpret_cast<void *>(origDispatch), __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsDispatchFn, reinterpret_cast<void *>(dispatchAls), __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsWrappedDrvObj, drv, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsBridgeInstalling, 0U, __ATOMIC_RELEASE);
    IOLog("[tb376fc-als-hid] bridge ok (ro-vt) drv=%p fn=0x%llx ctor=0x%llx tt=%u\n",
          static_cast<const void *>(drv),
          static_cast<unsigned long long>(dispatchAls),
          static_cast<unsigned long long>(alsCtor),
          tb376fcAlsTrueToneEnabled() ? 1U : 0U);
}

static uint64_t alsNowNs() {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static void dispatchAlsHidEvent(uint32_t lux, uint32_t mlux, uint32_t ch0, uint32_t cx10000, uint32_t cy10000, bool isLiveQsh) {
    const uint32_t effMlux = (mlux == 0U && lux > 0U) ? (lux * 1000U) : mlux;
    __atomic_store_n(&gAlsLastLux, lux, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastMlux, effMlux, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastCh0, ch0, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastCx, cx10000, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsLastCy, cy10000, __ATOMIC_RELEASE);
    uint32_t liveCnt = __atomic_load_n(&tb376fc_als_live_samples, __ATOMIC_ACQUIRE);
    if (isLiveQsh) {
        liveCnt = __atomic_fetch_add(&tb376fc_als_live_samples, 1U, __ATOMIC_RELEASE) + 1U;
    }
    IOService *drv = __atomic_load_n(&gAlsWrappedDrvObj, __ATOMIC_ACQUIRE);
    void *dispFn = __atomic_load_n(&gAlsDispatchFn, __ATOMIC_ACQUIRE);
    void *ctorFn = __atomic_load_n(&gAlsCtorFn, __ATOMIC_ACQUIRE);
    void *origDispFn = __atomic_load_n(&gAlsOrigDispatchFn, __ATOMIC_ACQUIRE);
    if (!drv || !dispFn) {
        return;
    }
    const uint64_t ts = mach_absolute_time();
    bool sentXyz = false;
    if (tb376fcAlsTrueToneEnabled() && ctorFn && origDispFn) {
        // Pure-integer True Tone XYZ path (0 FP/SIMD):
        // 1) Allocate clean 80-byte IOHIDEvent via verified integer ambientLightSensorEvent #1 (+0x14d0)
        register uint64_t c0 __asm__("x0") = ts;
        register uint64_t c1 __asm__("x1") = lux;
        register uint64_t c2 __asm__("x2") = ch0;
        register uint64_t c3 __asm__("x3") = 0ULL;
        register uint64_t c4 __asm__("x4") = 0ULL;
        register uint64_t c5 __asm__("x5") = 0ULL;
        register uint64_t c6 __asm__("x6") = 0ULL;
        register uint64_t cfn __asm__("x9") = reinterpret_cast<uint64_t>(ctorFn);
        __asm__ volatile(
            "blr %7"
            : "+r"(c0), "+r"(c1), "+r"(c2), "+r"(c3), "+r"(c4), "+r"(c5), "+r"(c6), "+r"(cfn)
            :
            : "x7", "x8", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
        OSObject *evObj = reinterpret_cast<OSObject *>(c0);
        if (evObj) {
            // 2) Patch kIOHIDEventColorSpaceXYZ (1) + IEEE-754 double (X, Y, Z) at verified _data offsets (+37, +40/+48/+56)
            // preserve 0.1-lux dark-room precision via tb376fc_als_mlux_to_xyz_f64_bits!
            uint8_t *evData = *reinterpret_cast<uint8_t *const *>(reinterpret_cast<const uint8_t *>(evObj) + 16U);
            if (evData) {
                uint64_t xBits = 0ULL, yBits = 0ULL, zBits = 0ULL;
                tb376fc_als_mlux_to_xyz_f64_bits(effMlux, ch0, cx10000, cy10000, &xBits, &yBits, &zBits);
                evData[37] = 1U; // kIOHIDEventColorSpaceXYZ
                hid2CopyBytes(evData + 40, &xBits, 8U);
                hid2CopyBytes(evData + 48, &yBits, 8U);
                hid2CopyBytes(evData + 56, &zBits, 8U);
            }
            // 3) Dispatch via verified IOHIDEventDriver::dispatchEvent(drv, ev, 0)
            register void    *d0 __asm__("x0") = drv;
            register void    *d1 __asm__("x1") = evObj;
            register uint64_t d2 __asm__("x2") = 0ULL;
            register uint64_t dfn __asm__("x9") = reinterpret_cast<uint64_t>(origDispFn);
            __asm__ volatile(
                "blr %3"
                : "+r"(d0), "+r"(d1), "+r"(d2), "+r"(dfn)
                :
                : "x3", "x4", "x5", "x6", "x7", "x8", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
            // 4) Release IOHIDEvent cleanly
            evObj->release();
            sentXyz = true;
        }
    }
    if (!sentXyz) {
        const uint64_t fn = reinterpret_cast<uint64_t>(dispFn);
        register void    *r0 __asm__("x0") = drv;
        register uint64_t r1 __asm__("x1") = ts;
        register uint64_t r2 __asm__("x2") = lux;
        register uint64_t r3 __asm__("x3") = ch0;
        register uint64_t r4 __asm__("x4") = 0ULL;
        register uint64_t r5 __asm__("x5") = 0ULL;
        register uint64_t r6 __asm__("x6") = 0ULL;
        register uint64_t r7 __asm__("x7") = 0ULL;
        register uint64_t r9 __asm__("x9") = fn;
        __asm__ volatile(
            "blr %8"
            : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7), "+r"(r9)
            :
            : "x8", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "x30", "memory", "cc");
    }
    const uint32_t n = __atomic_fetch_add(&gAlsHidDispatchCount, 1U, __ATOMIC_RELAXED) + 1U;
    __atomic_store_n(&gAlsLastDispatchNs, alsNowNs(), __ATOMIC_RELEASE);
    if (n <= 12U || (n & 31U) == 0U) {
        const uint32_t uc = countAlsUserClients(drv);
        IOLog("[tb376fc-als-hid] push lux=%u cct=%u xy=(%u,%u) xyz=%u uc=%u live=%u n=%u\n",
              static_cast<unsigned>(lux), static_cast<unsigned>(ch0),
              static_cast<unsigned>(cx10000), static_cast<unsigned>(cy10000),
              sentXyz ? 1U : 0U,
              static_cast<unsigned>(uc), static_cast<unsigned>(liveCnt),
              static_cast<unsigned>(n));
    }
}

static void teardownAlsEventDriverBridge() {
    IOService *drv = __atomic_exchange_n(&gAlsWrappedDrvObj, nullptr, __ATOMIC_ACQ_REL);
    __atomic_store_n(&gAlsDispatchFn, nullptr, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsCtorFn, nullptr, __ATOMIC_RELEASE);
    __atomic_store_n(&gAlsOrigDispatchFn, nullptr, __ATOMIC_RELEASE);
    if (drv) {
        drv->release();
    }
}
#endif

void syncAndXrayHidDriver(Tb376fcHid2Device *dev, const char *tag,
                          uint32_t wantPup, uint32_t wantPu, bool doLog) {
    if (!dev) return;
    OSIterator *it1 = dev->getChildIterator(gIOServicePlane);
    if (!it1) return;
    IORegistryEntry *iface = nullptr;
    while ((iface = OSDynamicCast(IORegistryEntry, it1->getNextObject())) != nullptr) {
        OSBoolean *ifOpen = OSDynamicCast(OSBoolean, iface->getProperty("DeviceOpenedByEventSystem"));
        OSIterator *it2 = iface->getChildIterator(gIOServicePlane);
        if (!it2) continue;
        IORegistryEntry *drv = nullptr;
        while ((drv = OSDynamicCast(IORegistryEntry, it2->getNextObject())) != nullptr) {
            OSNumber  *pupNum  = OSDynamicCast(OSNumber, drv->getProperty("PrimaryUsagePage"));
            OSNumber  *puNum   = OSDynamicCast(OSNumber, drv->getProperty("PrimaryUsage"));
            OSBoolean *biBool  = OSDynamicCast(OSBoolean, drv->getProperty("Built-In"));
            OSNumber  *maskNum = OSDynamicCast(OSNumber, drv->getProperty("SupportedHIDEventMask"));
            OSObject  *devOri  = drv->getProperty("DeviceOrientation");
            OSObject  *childVm = drv->getProperty("ChildVendorMessage");
            const uint32_t prePup  = pupNum  ? pupNum->unsigned32BitValue()  : 0U;
            const uint32_t prePu   = puNum   ? puNum->unsigned32BitValue()   : 0U;
            const int      preBi   = (biBool && biBool->isTrue()) ? 1 : 0;
            uint32_t       outMask = maskNum ? maskNum->unsigned32BitValue() : 0U;
            const bool     hasDevOri  = (devOri != nullptr);
            const bool     hasChildVm = (childVm != nullptr);
            const bool     isIfOpen   = (ifOpen && ifOpen->isTrue());

            if (wantPup != 0U && prePup != wantPup) {
                drv->setProperty("PrimaryUsagePage", static_cast<uint64_t>(wantPup), 32U);
            }
            if (wantPu != 0U && prePu != wantPu) {
                drv->setProperty("PrimaryUsage", static_cast<uint64_t>(wantPu), 32U);
            }
            if (!preBi) {
                drv->setProperty("Built-In", kOSBooleanTrue);
            }
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
            if (wantPup == TB376FC_HID2_PAGE_APPLE_VENDOR && wantPu == 0x0004U) {
                if ((outMask & (1U << 12U)) == 0U) {
                    drv->setProperty("Placement", static_cast<uint64_t>(1ULL), 32U);
                    drv->setProperty("Orientation", static_cast<uint64_t>(1ULL), 32U);
                    drv->setProperty("SensorLocation", static_cast<uint64_t>(0ULL), 32U);
                    drv->setProperty("ALSSensorType", static_cast<uint64_t>(tb376fcAlsTrueToneEnabled() ? 8ULL : 1ULL), 32U);
                    drv->setProperty("SupportedHIDEventMask", static_cast<uint64_t>(1ULL << 12U), 64U);
                    drv->setProperty("ReportInterval", static_cast<uint64_t>(250000ULL), 32U);
                    outMask |= (1U << 12U);
                }
                if (IOService *svcDrv = OSDynamicCast(IOService, drv)) {
                    installAlsEventDriverBridge(svcDrv);
                }
            }
#endif

            uint32_t ucCnt = 0U;
            uint64_t uEnq = 0ULL;
            uint32_t uType = 0U;
            if (OSIterator *ucIt = drv->getChildIterator(gIOServicePlane)) {
                while (OSObject *uObj = ucIt->getNextObject()) {
                    ucCnt++;
                    const OSMetaClass *mc = uObj->getMetaClass();
                    const char *cn = mc ? mc->getClassName() : nullptr;
                    if (cn && strcmp(cn, "IOHIDEventServiceUserClient") == 0) {
                        const uint8_t *ub = reinterpret_cast<const uint8_t *>(uObj);
                        uEnq += *reinterpret_cast<const volatile uint64_t *>(ub + 280U);
                        const uint32_t ut = *reinterpret_cast<const volatile uint32_t *>(ub + 264U);
                        if (ut != 0U) uType = ut;
                    }
                }
                ucIt->release();
            }
            if (doLog) {
                OSNumber *riNum = OSDynamicCast(OSNumber, drv->getProperty("ReportInterval"));
                OSNumber *spNum = OSDynamicCast(OSNumber, drv->getProperty("SensorPropertySupported"));
                const int riVal = riNum ? static_cast<int>(riNum->unsigned32BitValue()) : -1;
                const unsigned spVal = spNum ? static_cast<unsigned>(spNum->unsigned32BitValue()) : 0U;
                const unsigned flg = static_cast<unsigned>(preBi) |
                                     (hasDevOri ? 2U : 0U) |
                                     (hasChildVm ? 4U : 0U) |
                                     (isIfOpen ? 8U : 0U);
                IOLog("[hid2] x(%s) p=%x/%x m=%x f=%x s=%x u=%u e=%u t=%u r=%d/%u\n",
                      tag, prePup, prePu,
                      static_cast<unsigned>(outMask),
                      flg, spVal, ucCnt, static_cast<unsigned>(uEnq & 0xffffffffULL), uType,
                      riVal, dev->setReportCount());
            }
        }
        it2->release();
    }
    it1->release();
}

void emitOrientGyroSample(Tb376fcHid2Device *ogDev, int16_t gxCentiDps, int16_t gyCentiDps, int16_t gzCentiDps) {
    if (!ogDev) return;
    uint8_t rep[TB376FC_HID2_ORIENT_GYRO_REPORT_BYTES];
    if (tb376fc_hid2_build_orient_gyro_report(gxCentiDps, gyCentiDps, gzCentiDps, rep) == TB376FC_HID2_OK) {
        (void)ogDev->emitInputReportGated(rep, sizeof(rep));
    }
}

inline int16_t mdpsToCentiDps16(int32_t mdps) {
    const int32_t cdps = (mdps >= 0) ? ((mdps + 5) / 10) : ((mdps - 5) / 10);
    if (cdps > 32767) return 32767;
    if (cdps < -32767) return -32767;
    return static_cast<int16_t>(cdps);
}

void triggerSmartCoverPowerAction(Hid2RuntimeContext *rt, bool closed, uint64_t nowMs) {
    if (!rt || !rt->hallPowerEnabled) {
        return;
    }
    if (closed) {
        /* Cover close is native-first: 0xFF09/0x01=1 was already emitted to backboardd /
         * SpringBoard. Disarm any pending open wake and arm a guarded 600 ms lock fallback
         * that injects Power only if the panel stays powered and the cover stays closed. */
        const uint32_t panelOn = readPanelOnFlag();
        const uint32_t dispSleep = readDispSleepInProgress(panelOn);
        uint8_t closeFbArmed = 0U;
        IOLockLock(rt->stateLock);
        tb376fc_hid2_open_wake_on_close(&rt->openWake);
        rt->hallWakeHintPending = 0U;
        if (nowMs >= rt->startMs + 4000ULL) {
            tb376fc_hid2_close_lock_on_close(&rt->closeLock, panelOn, dispSleep, nowMs);
            closeFbArmed = rt->closeLock.fallbackArmed;
        } else {
            tb376fc_hid2_close_lock_disarm(&rt->closeLock);
        }
        if (closeFbArmed != 0U) {
            __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
            IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
        }
        IOLockUnlock(rt->stateLock);
        IOLog("[tb376fc-hall] close-lock arm panel=%u slp=%u fb=%u\n",
              static_cast<unsigned>(panelOn),
              static_cast<unsigned>(dispSleep),
              static_cast<unsigned>(closeFbArmed));
        return;
    }

    /* Cover open is native-first: 0xFF09/0x01=0 was already emitted to backboardd /
     * SpringBoard. Disarm any pending close fallback and arm the 850 ms guarded open
     * fallback (with in-flight display wake interlock) or bounded 1500 ms resync window. */
    if (nowMs < rt->startMs + 4000ULL) {
        IOLockLock(rt->stateLock);
        tb376fc_hid2_close_lock_disarm(&rt->closeLock);
        IOLockUnlock(rt->stateLock);
        return;
    }
    const uint32_t panelOn = readPanelOnFlag();
    const uint32_t dispSleep = readDispSleepInProgress(panelOn);
    uint8_t fbArmed = 0U;
    uint8_t rtyRem = 0U;
    IOLockLock(rt->stateLock);
    tb376fc_hid2_close_lock_disarm(&rt->closeLock);
    tb376fc_hid2_open_wake_on_open(&rt->openWake, panelOn, dispSleep, nowMs);
    if (panelOn == 0U && dispSleep == 0U) {
        rt->hallWakeHintPending = 1U;
        rt->hallWakeHintMs = nowMs;
    }
    fbArmed = rt->openWake.fallbackArmed;
    rtyRem = rt->openWake.retryRemaining;
    if (fbArmed != 0U || rtyRem != 0U) {
        /* Wake hid2PollThreadMain AFTER arming openWake so it switches from 15s standby
         * sleep to 100ms fast-poll without racing an earlier wakeup before openWake was set. */
        __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
    }
    IOLockUnlock(rt->stateLock);
    IOLog("[tb376fc-hall] open-wake arm panel=%u slp=%u fb=%u rty=%u\n",
          static_cast<unsigned>(panelOn),
          static_cast<unsigned>(dispSleep),
          static_cast<unsigned>(fbArmed),
          static_cast<unsigned>(rtyRem));
}

void processCloseLockPending(
    Hid2RuntimeContext *rt,
    uint64_t nowMs,
    uint32_t liveGpioOpenPause,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!rt || !rt->stateLock) {
        return;
    }
    const uint32_t panelOn = readPanelOnFlag();
    const uint32_t dispSleep = readDispSleepInProgress(panelOn);
    uint32_t needFast = 0U;
    uint32_t fireFallback = 0U;
    bool doInject = false;

    IOLockLock(rt->stateLock);
    const uint32_t curClosed =
        (rt->hallState.stableMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    fireFallback = tb376fc_hid2_close_lock_poll(
        &rt->closeLock,
        curClosed,
        liveGpioOpenPause,
        panelOn,
        dispSleep,
        rt->lastHallPowerMs,
        nowMs,
        &needFast);
    if (fireFallback != 0U) {
        doInject = (rt->hallPowerEnabled != 0U &&
                    rt->hallRail.folioArmed != 0U &&
                    rt->hallRail.hallPowerArmed != 0U &&
                    &tb376fc_spmi_keys_inject_power != nullptr);
    }
    IOLockUnlock(rt->stateLock);

    if (outNeedFastPoll) {
        *outNeedFastPoll = needFast;
    }
    if (fireFallback != 0U && doInject) {
        const uint32_t livePanelOn = readPanelOnFlag();
        const uint32_t liveDispSleep = readDispSleepInProgress(livePanelOn);
        if (livePanelOn != 0U && liveDispSleep == 0U) {
            const int prc = tb376fc_spmi_keys_inject_power(TB376FC_HID2_HALL_POWER_HOLD_MS);
            if (prc == 0) {
                IOLockLock(rt->stateLock);
                rt->lastHallPowerMs = nowMs;
                rt->hallWakeHintPending = 0U;
                IOLockUnlock(rt->stateLock);
            }
            IOLog("[tb376fc-hall] close-lock fb inject_power hold=%ums rc=%d\n",
                  static_cast<unsigned>(TB376FC_HID2_HALL_POWER_HOLD_MS), prc);
        }
    }
}

uint32_t processOpenWakePending(
    Hid2RuntimeContext *rt,
    uint64_t nowMs,
    uint32_t liveGpioClosedPause,
    uint32_t *outNeedFastPoll) {
    if (outNeedFastPoll) {
        *outNeedFastPoll = 0U;
    }
    if (!rt || !rt->stateLock) {
        return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    }
    const uint32_t panelOn = readPanelOnFlag();
    const uint32_t dispSleep = readDispSleepInProgress(panelOn);
    const uint32_t dispWake = readDispWakeInProgress();
    uint32_t act = TB376FC_HID2_OPEN_WAKE_ACT_NONE;
    uint32_t needFast = 0U;
    Tb376fcHid2Device *hallRef = nullptr;
    uint8_t reemitMask = 0U;
    uint64_t seq = 0ULL;
    bool doInject = false;

    IOLockLock(rt->stateLock);
    const uint32_t curClosed =
        (rt->hallState.stableMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) ? 1U : 0U;
    act = tb376fc_hid2_open_wake_poll(
        &rt->openWake,
        curClosed,
        liveGpioClosedPause,
        panelOn,
        dispSleep,
        dispWake,
        rt->lastHallPowerMs,
        nowMs,
        &needFast);
    if (act == TB376FC_HID2_OPEN_WAKE_ACT_RESYNC_OPEN_HID) {
        reemitMask = rt->hallState.stableMask;
        seq = ++rt->pubSeq;
        rt->hallWakeHintPending = 1U;
        rt->hallWakeHintMs = nowMs;
        if (rt->hallDev) {
            hallRef = rt->hallDev;
            hallRef->retain();
        }
    } else if (act == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER) {
        doInject = (rt->hallPowerEnabled != 0U &&
                    rt->hallRail.folioArmed != 0U &&
                    rt->hallRail.hallPowerArmed != 0U &&
                    &tb376fc_spmi_keys_inject_power != nullptr);
    }
    IOLockUnlock(rt->stateLock);

    if (outNeedFastPoll) {
        *outNeedFastPoll = needFast;
    }
    if (act == TB376FC_HID2_OPEN_WAKE_ACT_RESYNC_OPEN_HID) {
        noteCoverOpenTransition(false, nowMs);
        if (hallRef) {
            uint8_t closedRep[TB376FC_HID2_HALL_REPORT_BYTES];
            uint8_t openRep[TB376FC_HID2_HALL_REPORT_BYTES];
            if (tb376fc_hid2_hall_build_resync_open_reports(
                    reemitMask, closedRep, openRep) == TB376FC_HID2_OK) {
                /* Emit a real 1 -> 0 edge so backboardd BKSmartCoverHIDEventProcessor
                 * transitions Closed -> Open instead of dropping a duplicate 0 -> 0 report. */
                const IOReturn rcClosed = hallRef->emitInputReportGated(closedRep, sizeof(closedRep));
                IOSleep(10U);
                const IOReturn rcOpen = hallRef->emitInputReportGated(openRep, sizeof(openRep));
                if (rcClosed == kIOReturnSuccess) {
                    __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
                }
                if (rcOpen == kIOReturnSuccess) {
                    __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
                }
                hallRef->publishHallStateGated(
                    seq,
                    static_cast<uint8_t>(reemitMask & ~static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED)));
                IOLog("[tb376fc-hall] open-wake resync 1->0 mask=0x%02x rc=(0x%x,0x%x)\n",
                      static_cast<unsigned>(reemitMask),
                      static_cast<unsigned>(rcClosed),
                      static_cast<unsigned>(rcOpen));
            }
            hallRef->release();
        }
    } else if (act == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER) {
        if (!doInject) {
            uint32_t commitFast = 0U;
            IOLockLock(rt->stateLock);
            tb376fc_hid2_open_wake_commit_inject(&rt->openWake, -1, nowMs, &commitFast);
            IOLockUnlock(rt->stateLock);
            if (outNeedFastPoll) {
                *outNeedFastPoll = commitFast;
            }
            return TB376FC_HID2_OPEN_WAKE_ACT_NONE;
        }
        const uint32_t livePanelOn = readPanelOnFlag();
        const uint32_t liveDispSleep = readDispSleepInProgress(livePanelOn);
        const uint32_t liveDispWake = readDispWakeInProgress();
        if (livePanelOn == 0U && liveDispSleep == 0U && liveDispWake == 0U) {
            const int prc = tb376fc_spmi_keys_inject_power(TB376FC_HID2_HALL_POWER_HOLD_MS);
            uint32_t commitFast = 0U;
            uint8_t retriesLeft = 0U;
            IOLockLock(rt->stateLock);
            tb376fc_hid2_open_wake_commit_inject(&rt->openWake, prc, nowMs, &commitFast);
            retriesLeft = rt->openWake.cooldownRetriesLeft;
            if (prc == 0) {
                rt->lastHallPowerMs = nowMs;
                rt->hallWakeHintPending = 1U;
                rt->hallWakeHintMs = nowMs;
            }
            IOLockUnlock(rt->stateLock);
            if (outNeedFastPoll) {
                *outNeedFastPoll = commitFast;
            }
            IOLog("[tb376fc-hall] open-wake fb inject_power hold=%ums rc=%d retries_left=%u\n",
                  static_cast<unsigned>(TB376FC_HID2_HALL_POWER_HOLD_MS),
                  prc,
                  static_cast<unsigned>(retriesLeft));
            if (prc != 0) {
                act = TB376FC_HID2_OPEN_WAKE_ACT_NONE;
            }
        } else {
            uint32_t deferFast = 0U;
            IOLockLock(rt->stateLock);
            tb376fc_hid2_open_wake_defer_inject(&rt->openWake, liveDispWake, nowMs, &deferFast);
            IOLockUnlock(rt->stateLock);
            if (outNeedFastPoll) {
                *outNeedFastPoll = deferFast;
            }
            act = TB376FC_HID2_OPEN_WAKE_ACT_NONE;
        }
    }
    return act;
}

static void syncSbOrientArmLocked(Hid2RuntimeContext *rt) {
    const uint32_t seq = __atomic_load_n(&gOrientSbSyncArmSeq, __ATOMIC_ACQUIRE);
    if (seq != rt->lastSbSyncArmSeq) {
        const uint64_t armMs = __atomic_load_n(&gOrientSbSyncArmMs, __ATOMIC_ACQUIRE);
        rt->lastSbSyncArmSeq = seq;
        tb376fc_hid2_sb_sync_arm(&rt->sbOrientSync, armMs);
    }
}

void emitOrientAccelPulse(Tb376fcHid2Device *oaDev, Tb376fcHid2Device *qshDev,
                          Tb376fcHid2Device *doDev,
                          int16_t axMg, int16_t ayMg, int16_t azMg, uint8_t orient) {
    uint8_t rep[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES];
    if (tb376fc_hid2_build_orient_accel_report(axMg, ayMg, azMg, orient, rep) == TB376FC_HID2_OK) {
        if (oaDev && oaDev->emitInputReportGated(rep, sizeof(rep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (qshDev && qshDev->emitInputReportGated(rep, sizeof(rep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
    }
    if (doDev) {
        uint8_t doRep[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES];
        const uint64_t sts = nextSensorTimestampTicks();
        if (tb376fc_hid2_build_device_orient_report_ts(orient, sts, doRep) == TB376FC_HID2_OK &&
            doDev->emitInputReportGated(doRep, sizeof(doRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
    }
}

void hid2PollThreadMain(void *arg, wait_result_t) {
    Hid2RuntimeContext *rt = static_cast<Hid2RuntimeContext *>(arg);
    if (!rt) return;

    static const uint32_t kRearmMilestonesMs[6] = {2000U, 5000U, 9000U, 14000U, 20000U, 28000U};

    while (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) {
        const uint64_t nowMs = monotonicNowMs();
        Tb376fcHid2HallSample sample{};
        if (rt->tlmmWin.virt != 0U &&
            tb376fc_hid2_hall_sample_ro(&rt->tlmmOps, &rt->hallState.cfg, &sample) == TB376FC_HID2_OK) {
            int changed = 0;
            uint8_t stable = 0U;
            uint64_t seq = 0ULL;
            Tb376fcHid2Device *hallRef = nullptr;
            bool pogoPlugged = (sample.pogoRawLevel == 0U);
            bool needDetachPogo = false;

            bool logRawEdge = false;
            uint8_t prevRaw = 0xFFU;
            uint8_t becameArmedU8 = 0U;
            bool coverBitChanged = false;
            bool fromAwakeReconcile = false;
            uint8_t armedSnap = 0U;
            uint8_t powerArmedSnap = 0U;
            uint8_t qshLiveSnap = 0U;

            const uint32_t panelOnHall = readPanelOnFlag();
            const uint32_t s2StateHall = readS2IdleState();
            const bool allowAwakeGpioHall = (panelOnHall != 0U || s2StateHall < 2U);
            uint32_t liveGpioClosed = 0U;

            IOLockLock(rt->stateLock);
            prevRaw = rt->lastFolioRawLevel;
            if (sample.folioRawLevel != rt->lastFolioRawLevel) {
                rt->lastFolioRawLevel = sample.folioRawLevel;
                if (rt->hallLogCount < 24U) {
                    rt->hallLogCount++;
                    logRawEdge = true;
                }
            }
            /* Safety rail guard: BU52053NVX on GPIO135 is active-low (1=open, 0=closed) powered by sensor_vddio.
             * Never emit SmartCoverClosed while sensor_vddio is unpowered (GPIO135==0 at early boot).
             * Arm GPIO135 polling once open level has been observed or live QSH verifies the rail. */
            const uint8_t openRawLevel = rt->hallState.cfg.folioActiveLow ? 1U : 0U;
            liveGpioClosed = (sample.folioRawLevel != openRawLevel) ? 1U : 0U;
            tb376fc_hid2_hall_rail_on_gpio_level(
                &rt->hallRail, sample.folioRawLevel, rt->hallState.cfg.folioActiveLow, &becameArmedU8);
            const uint8_t effMask = rt->hallRail.folioArmed
                ? sample.rawMask
                : static_cast<uint8_t>(sample.rawMask & ~static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                                                              TB376FC_HID2_HALL_BIT_FLAP1_CLOSED));
            const uint8_t prevStableMask = rt->hallState.stableMask;
            if (!rt->qshHallLive && allowAwakeGpioHall) {
                (void)tb376fc_hid2_hall_step(&rt->hallState, effMask, nowMs, &changed, &stable);
                if (changed != 0) {
                    coverBitChanged = (tb376fc_hid2_hall_cover_bit_changed(prevStableMask, stable) != 0);
                }
            } else if (rt->qshHallLive && panelOnHall != 0U &&
                       tb376fc_hid2_hall_can_trust_gpio135(&rt->hallRail) != 0) {
                /* Continuous awake GPIO135 reconciliation while QSH Hall is active:
                 * if live RO GPIO135 disagrees with bit 0 for >= 250 ms, reconcile cleanly. */
                uint8_t recNextMask = prevStableMask;
                uint8_t recNewClosed = 0U;
                const int recRc = tb376fc_hid2_awake_hall_reconcile_step(
                    &rt->awakeReconcile,
                    prevStableMask,
                    static_cast<uint8_t>(liveGpioClosed),
                    nowMs,
                    &recNextMask,
                    &recNewClosed);
                if (recRc == TB376FC_HID2_STANDBY_HALL_CHANGED) {
                    rt->hallState.stableMask = recNextMask;
                    rt->hallState.candidateMask = recNextMask;
                    rt->hallState.pendingCandidate = 0U;
                    rt->hallState.transitionCount++;
                    rt->standbyHall.pending = 0U;
                    rt->standbyHall.candidate = recNewClosed;
                    rt->standbyHall.sinceMs = 0ULL;
                    changed = 1;
                    stable = recNextMask;
                    coverBitChanged = true;
                    fromAwakeReconcile = true;
                }
            } else if (panelOnHall == 0U) {
                rt->awakeReconcile.pending = 0U;
            }
            if (panelOnHall == 0U) {
                /* Once panel power is off, any native-first close-lock fallback is satisfied. */
                tb376fc_hid2_close_lock_disarm(&rt->closeLock);
            }
            const bool prevDocked = (rt->pogoState.physicallyDocked != 0U);
            if (prevDocked != pogoPlugged) {
                tb376fc_hid2_pogo_set_plug_state(&rt->pogoState, pogoPlugged ? 1 : 0);
                __atomic_store_n(&tb376fc_hid2_pogo_docked, pogoPlugged ? 1U : 0U, __ATOMIC_RELEASE);
                if (!pogoPlugged && rt->pogoDev != nullptr) {
                    needDetachPogo = true;
                }
            }
            if (changed != 0 && rt->hallDev) {
                seq = ++rt->pubSeq;
                hallRef = rt->hallDev;
                hallRef->retain();
            }
            armedSnap = rt->hallRail.folioArmed;
            powerArmedSnap = rt->hallRail.hallPowerArmed;
            qshLiveSnap = rt->qshHallLive;
            IOLockUnlock(rt->stateLock);

            if (logRawEdge || becameArmedU8 != 0U) {
                IOLog("[tb376fc-hall] gpio135 %u->%u armed=%u qsh=%u\n",
                      static_cast<unsigned>(prevRaw),
                      static_cast<unsigned>(sample.folioRawLevel),
                      static_cast<unsigned>(armedSnap),
                      static_cast<unsigned>(qshLiveSnap));
            }

            /* Single standby Hall poll owner: when S2Idle >= 2, SpmiKeys::pollLoop()
             * exclusively polls standby Hall GPIO; skip duplicate polling from hid2PollThreadMain(). */
            if (tb376fc_hid2_should_hid2_poll_standby_hall(
                    panelOnHall, qshLiveSnap, armedSnap, s2StateHall)) {
                (void)tb376fc_hid2_poll_standby_hall_gpio();
            }

            if (hallRef) {
                const bool isClosed = (stable & TB376FC_HID2_HALL_BIT_COVER_CLOSED) != 0U;
                if (coverBitChanged) {
                    /* Publish post-cover-open touch holdoff timestamp strictly before clearing
                     * cover-closed bit 0 so Touch never observes an unguarded open transition. */
                    noteCoverOpenTransition(isClosed, nowMs);
                }
                __atomic_store_n(&tb376fc_hid2_hall_mask, stable, __ATOMIC_RELEASE);
                if (coverBitChanged) {
                    uint8_t rep[TB376FC_HID2_HALL_REPORT_BYTES];
                    if (tb376fc_hid2_hall_build_report(stable, rep) == TB376FC_HID2_OK) {
                        const IOReturn hrc = hallRef->emitInputReportGated(rep, sizeof(rep));
                        if (hrc == kIOReturnSuccess) {
                            __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
                        }
                        hallRef->publishHallStateGated(seq, stable);
                        IOLog("[tb376fc-hall] src=%s gpio135=%u closed=%u mask=0x%02x rc=0x%x\n",
                              fromAwakeReconcile ? "gpio135-reconcile" : "gpio135",
                              static_cast<unsigned>(sample.folioRawLevel),
                              isClosed ? 1U : 0U,
                              static_cast<unsigned>(stable),
                              static_cast<unsigned>(hrc));
                        if (armedSnap != 0U && powerArmedSnap != 0U) {
                            triggerSmartCoverPowerAction(rt, isClosed, nowMs);
                        }
                    }
                } else {
                    /* Non-cover Hall bits (pen-dock / pogo-attach) update registry state only;
                     * never emit duplicate smart-cover reports or trigger cover power actions. */
                    hallRef->publishHallStateGated(seq, stable);
                    if (allowAwakeGpioHall) {
                        (void)processOpenWakePending(rt, nowMs, liveGpioClosed, nullptr);
                        processCloseLockPending(rt, nowMs, liveGpioClosed ? 0U : 1U, nullptr);
                    }
                }
                hallRef->release();
            } else if (allowAwakeGpioHall) {
                (void)processOpenWakePending(rt, nowMs, liveGpioClosed, nullptr);
                processCloseLockPending(rt, nowMs, liveGpioClosed ? 0U : 1U, nullptr);
            }

            if (needDetachPogo) {
                IOLockLock(rt->attachLock);
                Tb376fcHid2Device *victim = nullptr;
                IOLockLock(rt->stateLock);
                if (!rt->pogoState.physicallyDocked && rt->pogoDev) {
                    victim = rt->pogoDev;
                    rt->pogoDev = nullptr;
                }
                IOLockUnlock(rt->stateLock);
                if (victim) {
                    stopAndDestroyDevice(rt->providerRoot, &victim);
                }
                IOLockUnlock(rt->attachLock);
            }
        }

        // baseline Orientation/Gravity cadence when live ADSP QSH sensor hub (qsh.mbn) is absent:
        // - Emits clean 0 -> 1 orientation edge pulses across boot+2..28s so backboardd/CoreMotion/SpringBoard
        //   always latch Landscape (0x67 / 4 rows x 6 cols) regardless of when backboardd connects.
        // - Keeps ~16.7 Hz (60ms) steady gravity (-1g on landscape axis) with latched orientation bit for CLAccelerometer.
        {
            Tb376fcHid2Device *oaRef = nullptr;
            Tb376fcHid2Device *qshRef = nullptr;
            Tb376fcHid2Device *doRef = nullptr;
            Tb376fcHid2Device *ogRef = nullptr;
            Tb376fcHid2Device *hallSyncRef = nullptr;
            Tb376fcHid2Device *alsSyncRef = nullptr;
            uint8_t emitOrient = 0U;
            bool doEmit = false;
            bool doLiveRearm = false;
            bool doSbOrientSync = false;
            uint32_t sbSyncShotIdx = 0U;
            uint32_t sbSyncDtMs = 0U;
            bool doLiveAccelStream = false;
            bool countedPulse = false;
            int16_t ax = 0, ay = 0, az = 0;
            int16_t gx = 0, gy = 0, gz = 0;

            const uint32_t panelOnPoll = (&tb376fc_display_panel_powered != nullptr)
                ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
                : 1U;

            IOLockLock(rt->stateLock);
            const uint64_t elapsedMs = (nowMs >= rt->startMs) ? (nowMs - rt->startMs) : 0ULL;
            bool doEarlyDrvSync = false;
            if (rt->drvPropsSynced == 0U && elapsedMs >= 2000U) {
                rt->drvPropsSynced = 1U;
                doEarlyDrvSync = true;
            }
            if (!rt->qshState.livePresent && (rt->orientAccelDev || rt->qshDev || rt->deviceOrientDev)) {
                ax = rt->defaultAxMg;
                ay = rt->defaultAyMg;
                az = rt->defaultAzMg;
                if (rt->orientPulsePendingSet != 0U) {
                    rt->orientPulsePendingSet = 0U;
                    emitOrient = rt->defaultOrient;
                    doEmit = true;
                    countedPulse = true;
                } else if (rt->orientPulseIdx < 6U && elapsedMs >= kRearmMilestonesMs[rt->orientPulseIdx]) {
                    rt->orientPulseIdx++;
                    rt->orientPulsePendingSet = 1U;
                    emitOrient = 0U; // Clear bit on this tick so next tick triggers 0 -> 1 in IOHIDEventDriver
                    doEmit = true;
                } else if ((++rt->accelTickDiv % 3U) == 0U) {
                    emitOrient = rt->defaultOrient; // Latched (1 -> 1: steady gravity for CLAccelerometer, no duplicate orient edge)
                    az = static_cast<int16_t>(az + ((rt->accelTickDiv & 1U) ? 1 : -1));
                    gz = static_cast<int16_t>((rt->accelTickDiv & 1U) ? 1 : -1);
                    doEmit = true;
                }
            } else if (rt->qshState.livePresent) {
                syncSbOrientArmLocked(rt);
                uint32_t remTicks = __atomic_load_n(&gOrientEnableRearmTicks, __ATOMIC_ACQUIRE);
                if (remTicks > 0U) {
                    if (__atomic_compare_exchange_n(&gOrientEnableRearmTicks,
                                                    &remTicks,
                                                    remTicks - 1U, false,
                                                    __ATOMIC_ACQ_REL, __ATOMIC_RELAXED) &&
                        remTicks == 1U) {
                        ax = rt->qshState.accelMgX;
                        ay = rt->qshState.accelMgY;
                        az = rt->qshState.accelMgZ;
                        emitOrient = tb376fc_hid2_resolve_boot_orient(
                            rt->qshState.orientation, rt->defaultOrient, &rt->seenRealNonFlatOrient);
                        doLiveRearm = true;
                    }
                }
                if (!doLiveRearm &&
                    tb376fc_hid2_sb_sync_poll_due(
                        &rt->sbOrientSync, nowMs, panelOnPoll, 1U,
                        &sbSyncShotIdx, &sbSyncDtMs) != 0) {
                    const uint8_t targetOrient = tb376fc_hid2_resolve_boot_orient(
                        rt->qshState.orientation, rt->defaultOrient, &rt->seenRealNonFlatOrient);
                    if (tb376fc_hid2_is_nonflat_orient(targetOrient) != 0) {
                        ax = rt->qshState.accelMgX;
                        ay = rt->qshState.accelMgY;
                        az = rt->qshState.accelMgZ;
                        emitOrient = targetOrient;
                        doSbOrientSync = true;
                    }
                }
                // Redundant-IMU suppression: skip 16.7 Hz dithered accel+gyro emission whenever live 20 Hz QSH
                // is actively delivering real samples (<= 250 ms fresh). Automatically falls back to
                // keepalive emission if QSH ever goes silent > 250 ms while awake.
                if (!doLiveRearm && !doSbOrientSync &&
                    tb376fc_hid2_should_emit_synth_live_imu(1U, rt->lastQshImuFeedMs, nowMs) != 0 &&
                    (++rt->accelTickDiv % 3U) == 0U) {
                    const int16_t d = (rt->accelTickDiv & 1U) ? 1 : -1;
                    ax = rt->qshState.accelMgX;
                    ay = rt->qshState.accelMgY;
                    az = static_cast<int16_t>(rt->qshState.accelMgZ + d);
                    gx = rt->qshState.hasGyro ? mdpsToCentiDps16(rt->qshState.gyroMdpsX) : 0;
                    gy = rt->qshState.hasGyro ? mdpsToCentiDps16(rt->qshState.gyroMdpsY) : 0;
                    const int32_t gzBase = rt->qshState.hasGyro ? mdpsToCentiDps16(rt->qshState.gyroMdpsZ) : 0;
                    gz = static_cast<int16_t>(clampI64(gzBase + d, -32767, 32767));
                    emitOrient = tb376fc_hid2_resolve_boot_orient(
                        rt->qshState.orientation, rt->defaultOrient, &rt->seenRealNonFlatOrient);
                    doLiveAccelStream = true;
                }
            }
            if (doEmit || doLiveRearm || doSbOrientSync || doLiveAccelStream || doEarlyDrvSync) {
                if (rt->orientAccelDev) {
                    oaRef = rt->orientAccelDev;
                    oaRef->retain();
                }
                if (rt->qshDev) {
                    qshRef = rt->qshDev;
                    qshRef->retain();
                }
                if (rt->deviceOrientDev) {
                    doRef = rt->deviceOrientDev;
                    doRef->retain();
                }
                if (rt->orientGyroDev) {
                    ogRef = rt->orientGyroDev;
                    ogRef->retain();
                }
                if (doEarlyDrvSync && rt->hallDev) {
                    hallSyncRef = rt->hallDev;
                    hallSyncRef->retain();
                }
                if (doEarlyDrvSync && rt->alsDev) {
                    alsSyncRef = rt->alsDev;
                    alsSyncRef->retain();
                }
            }
            IOLockUnlock(rt->stateLock);

            if (doEarlyDrvSync) {
                syncAndXrayHidDriver(doRef, "0x8a", TB376FC_HID2_PAGE_SENSOR, TB376FC_HID2_USAGE_SNSR_DEVICE_ORIENT, false);
                syncAndXrayHidDriver(oaRef, "0x03", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0003U, false);
                syncAndXrayHidDriver(ogRef, "0x09", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0009U, false);
                syncAndXrayHidDriver(qshRef, "0x01", TB376FC_HID2_PAGE_SENSOR, 0x0001U, false);
                syncAndXrayHidDriver(hallSyncRef, "0x29", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0029U, true);
                syncAndXrayHidDriver(alsSyncRef, "0x04", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0004U, true);
            }
            if (alsSyncRef) alsSyncRef->release();
            if (hallSyncRef) hallSyncRef->release();

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
            // ALS bridge maintenance: time-based (>= 320 ms cadence, independent of awake poll period)
            // so CoreBrightness client-attach & 2s awake refreshes work identically at 20/50/100 ms cadence.
            {
                const bool dueAlsCheck = (rt->lastAlsPollCheckMs == 0ULL) ||
                                         (nowMs >= rt->lastAlsPollCheckMs + 320ULL);
                if (dueAlsCheck) {
                    rt->lastAlsPollCheckMs = nowMs;
                    IOService *alsDrv = __atomic_load_n(&gAlsWrappedDrvObj, __ATOMIC_ACQUIRE);
                    if (!alsDrv) {
                        Tb376fcHid2Device *aRef = nullptr;
                        IOLockLock(rt->stateLock);
                        if (rt->alsDev) { aRef = rt->alsDev; aRef->retain(); }
                        IOLockUnlock(rt->stateLock);
                        if (aRef) {
                            syncAndXrayHidDriver(aRef, "0x04-br", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0004U, false);
                            aRef->release();
                        }
                        alsDrv = __atomic_load_n(&gAlsWrappedDrvObj, __ATOMIC_ACQUIRE);
                    }
                    if (alsDrv) {
                        const uint32_t curUc   = countAlsUserClients(alsDrv);
                        const uint32_t curLux  = __atomic_load_n(&gAlsLastLux, __ATOMIC_ACQUIRE);
                        const uint32_t curMlux = __atomic_load_n(&gAlsLastMlux, __ATOMIC_ACQUIRE);
                        const uint32_t curCh0  = __atomic_load_n(&gAlsLastCh0, __ATOMIC_ACQUIRE);
                        const uint32_t curCx   = __atomic_load_n(&gAlsLastCx, __ATOMIC_ACQUIRE);
                        const uint32_t curCy   = __atomic_load_n(&gAlsLastCy, __ATOMIC_ACQUIRE);
                        if (curUc > 0U && rt->alsPrevUc == 0U) {
                            IOLog("[tb376fc-als-hid] client-attached uc=%u lux=%u cct=%u\n",
                                  static_cast<unsigned>(curUc),
                                  static_cast<unsigned>(curLux),
                                  static_cast<unsigned>(curCh0));
                            dispatchAlsHidEvent(curLux, curMlux, curCh0, curCx, curCy, false);
                        } else if (curUc > 0U) {
                            const bool panelOn = (&tb376fc_display_panel_powered != nullptr)
                                ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
                                : true;
                            const uint64_t now = alsNowNs();
                            const uint64_t last = __atomic_load_n(&gAlsLastDispatchNs, __ATOMIC_ACQUIRE);
                            if (panelOn && now >= last + UINT64_C(2000000000)) {
                                dispatchAlsHidEvent(curLux, curMlux, curCh0, curCx, curCy, false);
                            }
                        }
                        rt->alsPrevUc = curUc;
                    }
                    if (rt->alsLateXrayDone == 0U && nowMs >= rt->startMs + 18000ULL) {
                        rt->alsLateXrayDone = 1U;
                        Tb376fcHid2Device *aRef = nullptr;
                        IOLockLock(rt->stateLock);
                        if (rt->alsDev) { aRef = rt->alsDev; aRef->retain(); }
                        IOLockUnlock(rt->stateLock);
                        if (aRef) {
                            syncAndXrayHidDriver(aRef, "0x04-late", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0004U, true);
                            aRef->release();
                        }
                    }
                }
            }
#endif

            if (doLiveRearm) {
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, 0U);
                IOSleep(20U);
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, emitOrient);
                emitOrientGyroSample(ogRef, 0, 0, 0);
                __atomic_fetch_add(&tb376fc_hid2_orient_pulses, 1U, __ATOMIC_RELAXED);
                __atomic_store_n(&tb376fc_hid2_qsh_last_orient,
                                 tb376fc_hid2_orientation_to_apple_usage(emitOrient),
                                 __ATOMIC_RELEASE);
                IOLog("[tb376fc-hid2] orient-rearm=0x%02x (ori=%u ts=0x%llx)\n",
                      static_cast<unsigned>(tb376fc_hid2_orientation_to_apple_usage(emitOrient)),
                      static_cast<unsigned>(emitOrient),
                      static_cast<unsigned long long>(mach_continuous_time()));
            } else if (doSbOrientSync) {
                __atomic_store_n(&gOrientSbSyncOverride,
                                 static_cast<uint32_t>(TB376FC_HID2_ORIENT_FACE_UP),
                                 __ATOMIC_RELEASE);
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, 0U);
                IOSleep(10U);
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az,
                                     static_cast<uint8_t>(TB376FC_HID2_ORIENT_FACE_UP));
                IOSleep(50U);
                __atomic_store_n(&gOrientSbSyncOverride, 0U, __ATOMIC_RELEASE);
                // Re-sample latest resolved non-flat orientation in case user rotated during the 50 ms half-pulse.
                IOLockLock(rt->stateLock);
                const uint8_t freshTarget = tb376fc_hid2_resolve_boot_orient(
                    rt->qshState.orientation, rt->defaultOrient, &rt->seenRealNonFlatOrient);
                if (tb376fc_hid2_is_nonflat_orient(freshTarget) != 0) {
                    emitOrient = freshTarget;
                    ax = rt->qshState.accelMgX;
                    ay = rt->qshState.accelMgY;
                    az = rt->qshState.accelMgZ;
                }
                IOLockUnlock(rt->stateLock);
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, 0U);
                IOSleep(10U);
                emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, emitOrient);
                __atomic_fetch_add(&tb376fc_hid2_orient_pulses, 1U, __ATOMIC_RELAXED);
                __atomic_store_n(&tb376fc_hid2_qsh_last_orient,
                                 tb376fc_hid2_orientation_to_apple_usage(emitOrient),
                                 __ATOMIC_RELEASE);
                IOLog("[tb376fc-hid2] orient-sb-sync#%u 0x69->0x%02x (ori=%u dt=%ums)\n",
                      static_cast<unsigned>(sbSyncShotIdx),
                      static_cast<unsigned>(tb376fc_hid2_orientation_to_apple_usage(emitOrient)),
                      static_cast<unsigned>(emitOrient),
                      static_cast<unsigned>(sbSyncDtMs));
            } else if (doLiveAccelStream) {
                const bool panelOnNow = (&tb376fc_display_panel_powered != nullptr)
                    ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
                    : true;
                if (panelOnNow || !tb376fcAlsStandbyEnabled()) {
                    uint8_t aRep[TB376FC_HID2_ORIENT_ACCEL_REPORT_BYTES];
                    if (oaRef && tb376fc_hid2_build_orient_accel_report(ax, ay, az, emitOrient, aRep) == TB376FC_HID2_OK) {
                        (void)oaRef->emitInputReportGated(aRep, sizeof(aRep));
                    }
                    emitOrientGyroSample(ogRef, gx, gy, gz);
                }
            } else if (doEmit) {
                const bool panelOnEmit = (&tb376fc_display_panel_powered != nullptr)
                    ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
                    : true;
                if (panelOnEmit || countedPulse || !tb376fcAlsStandbyEnabled()) {
                    emitOrientAccelPulse(oaRef, qshRef, doRef, ax, ay, az, emitOrient);
                    emitOrientGyroSample(ogRef, gx, gy, gz);
                    if (countedPulse) {
                        __atomic_fetch_add(&tb376fc_hid2_orient_pulses, 1U, __ATOMIC_RELAXED);
                        __atomic_store_n(&tb376fc_hid2_qsh_last_orient,
                                         tb376fc_hid2_orientation_to_apple_usage(emitOrient),
                                         __ATOMIC_RELEASE);
                    }
                }
            }
            if (ogRef) ogRef->release();
            if (doRef) doRef->release();
            if (qshRef) qshRef->release();
            if (oaRef) oaRef->release();
        }

        // Standby power & awake cadence policy:
        // True 0 Hz indefinite IOLockSleep during S2Idle (woken immediately by
        // NativeLegacyDisplay -> tb376fc_hid2_notify_wake() on every display wake path,
        // Hall edge, or tb376fc_hid2_stop()), and single interruptible IOLockSleepDeadline
        // while awake (20 ms pre-QSH / 50 ms GPIO-Hall / 100 ms QSH-live).
        const bool panelOnSleep = (&tb376fc_display_panel_powered != nullptr)
            ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
            : true;
        const bool standbyEn = tb376fcAlsStandbyEnabled();
        const uint32_t rearmNow = (__atomic_load_n(&gOrientEnableRearmTicks, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U;
        IOLockLock(rt->stateLock);
        if (!panelOnSleep) {
            /* Never allow a stale close-lock fallback to keep hid2PollThreadMain awake at 10 Hz
             * once native lock has powered off the panel and entered S2Idle. */
            tb376fc_hid2_close_lock_disarm(&rt->closeLock);
        }
        const uint32_t openWakeActive =
            (tb376fc_hid2_open_wake_is_active(&rt->openWake) != 0U ||
             (panelOnSleep && tb376fc_hid2_close_lock_is_active(&rt->closeLock) != 0U)) ? 1U : 0U;
        const uint32_t sleepMs = tb376fc_hid2_poll_sleep_ms_open_wake(
            panelOnSleep ? 1U : 0U,
            standbyEn ? 1U : 0U,
            rt->pollPeriodMs,
            rt->qshState.livePresent ? 1U : 0U,
            rt->qshHallLive ? 1U : 0U,
            rt->drvPropsSynced ? 1U : 0U,
            rearmNow,
            openWakeActive);
        const uint32_t hasPanelSym = (&tb376fc_display_panel_powered != nullptr) ? 1U : 0U;
        const uint32_t panelOnLocked = hasPanelSym
            ? ((__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) ? 1U : 0U)
            : 1U;
        const bool isStandbySleep = (!panelOnSleep && standbyEn && openWakeActive == 0U);
        const bool isStandbyIndef = (tb376fc_hid2_should_sleep_indefinitely(
            hasPanelSym, panelOnLocked, standbyEn ? 1U : 0U, openWakeActive) != 0);
        const bool canSleep = (__atomic_load_n(&rt->stopping, __ATOMIC_ACQUIRE) == 0U) &&
                              (__atomic_exchange_n(&rt->wakePending, 0U, __ATOMIC_ACQ_REL) == 0U) &&
                              (!isStandbySleep || (hasPanelSym != 0U && panelOnLocked == 0U));
        if (canSleep) {
            if (isStandbyIndef) {
                rt->inStandbySleep = 1U;
                (void)IOLockSleep(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), THREAD_UNINT);
                rt->inStandbySleep = 0U;
            } else {
                uint64_t deadline = 0ULL;
                clock_interval_to_deadline(sleepMs, kMillisecondScale, &deadline);
                rt->inStandbySleep = isStandbySleep ? 1U : 0U;
                (void)IOLockSleepDeadline(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), deadline, THREAD_UNINT);
                rt->inStandbySleep = 0U;
            }
        }
        __atomic_store_n(&rt->wakePending, 0U, __ATOMIC_RELEASE);
        IOLockUnlock(rt->stateLock);
    }

    __atomic_store_n(&rt->pollThreadExited, 1U, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

} // namespace

extern "C" {

int tb376fc_hid2_probe(void) {
    const int mode = queryBootModeFromPe();
    if (mode == TB376FC_HID2_MODE_OFF) {
        __atomic_store_n(&tb376fc_hid2_last_probe_rc, TB376FC_HID2_ERR_DISABLED, __ATOMIC_RELEASE);
        return TB376FC_HID2_ERR_DISABLED;
    }

    RoMmioWindow tlmmWin{};
    RoMmioWindow uartWin{};
    if (!mapRoWindow(TB376FC_HID2_TLMM_PHYS_BASE, TB376FC_HID2_TLMM_PHYS_SIZE, &tlmmWin)) {
        __atomic_store_n(&tb376fc_hid2_last_probe_rc, TB376FC_HID2_ERR_IO, __ATOMIC_RELEASE);
        return TB376FC_HID2_ERR_IO;
    }
    const bool uartOk = mapRoWindow(TB376FC_HID2_POGO_UART_SE_PHYS, TB376FC_HID2_POGO_UART_SE_SIZE, &uartWin);

    Tb376fcHid2RoMmioOps tlmmOps{&tlmmWin, xnuRoWindowRead32};
    Tb376fcHid2RoMmioOps uartOps{&uartWin, xnuRoWindowRead32};
    Tb376fcHid2ProbeSummary summary;
    hid2ZeroBytes(&summary, sizeof(summary));
    const int rc = tb376fc_hid2_run_probe_ro(&tlmmOps, uartOk ? &uartOps : nullptr, nullptr, &summary);

    if (uartOk) unmapRoWindow(&uartWin);
    unmapRoWindow(&tlmmWin);

    IOLog("[tb376fc-hid2] RO probe mode=%d rc=%d hall_mask=0x%02x folio_in=%u pogo_docked=%u qsh=%d\n",
          mode, rc,
          static_cast<unsigned>(summary.hallSample.rawMask),
          static_cast<unsigned>(summary.hallSample.folioRawLevel),
          static_cast<unsigned>(summary.pogoReport.physicallyDocked),
          summary.qshStatus);
    return rc;
}

int tb376fc_hid2_apply_display_rotation_dt(void) {
    const int mode = queryBootModeFromPe();
    if (mode != TB376FC_HID2_MODE_ACTIVE) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    const uint32_t targetRot = queryDisplayRotationFromPe();
    __atomic_store_n(&tb376fc_hid2_disp_rot, targetRot, __ATOMIC_RELEASE);

    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (!chosen) {
        IOLog("[tb376fc-hid2] display-rotation: /chosen missing (want=%u)\n", targetRot);
        return TB376FC_HID2_ERR_IO;
    }
    uint32_t oldRot = 0U;
    OSData *oldData = OSDynamicCast(OSData, chosen->getProperty("display-rotation"));
    if (oldData && oldData->getLength() == 4U && oldData->getBytesNoCopy()) {
        hid2CopyBytes(&oldRot, oldData->getBytesNoCopy(), 4U);
    }
    OSData *newData = OSData::withBytes(&targetRot, 4U);
    if (!newData) {
        chosen->release();
        return TB376FC_HID2_ERR_IO;
    }
    const bool setOk = chosen->setProperty("display-rotation", newData);
    newData->release();

    /* Also publish DisplayBootRotation (`/chosen/display-boot-rotation` & `/product/display-boot-rotation`):
     * SpringBoard `-[SBTraitsEmbeddedDisplayPipelineManager _bootOrientation]` maps:
     *   90  -> UIInterfaceOrientationLandscapeRight (3, +90 CW)  [cancels display-rotation=270 (-90 CCW) to 0 deg!]
     *   270 -> UIInterfaceOrientationLandscapeLeft  (4, -90 CCW) [cancels display-rotation=90  (+90 CW)  to 0 deg!]
     *   0   -> UIInterfaceOrientationPortrait       (1, 0 deg)   [matches display-rotation=0] */
    const uint32_t bootRot = (targetRot == 270U) ? 90U : ((targetRot == 90U) ? 270U : 0U);
    bool bootOk = false;
    OSData *bootData = OSData::withBytes(&bootRot, 4U);
    if (bootData) {
        bootOk = chosen->setProperty("display-boot-rotation", bootData);
        IORegistryEntry *product = IORegistryEntry::fromPath("/product", gIODTPlane);
        if (product) {
            (void)product->setProperty("display-boot-rotation", bootData);
            product->release();
        }
        bootData->release();
    }
    chosen->release();

    const uint8_t defOrient = tb376fc_hid2_default_orient_for_disp_rot(targetRot);
    int16_t ax = 0, ay = 0, az = 0;
    tb376fc_hid2_orientation_to_gravity_mg(defOrient, &ax, &ay, &az);
    IOLog("[tb376fc-hid2] rot %u->%u boot=%u ok=%d/%d ori=0x%02x a=(%d,%d,%d)mg\n",
          oldRot, targetRot, bootRot, setOk ? 1 : 0, bootOk ? 1 : 0,
          static_cast<unsigned>(tb376fc_hid2_orientation_to_apple_usage(defOrient)),
          static_cast<int>(ax), static_cast<int>(ay), static_cast<int>(az));
    return setOk ? TB376FC_HID2_OK : TB376FC_HID2_ERR_IO;
}

extern "C" int tb376fc_netstack_uc_attach(void);

int tb376fc_hid2_start(void) {
    (void)tb376fc_netstack_uc_attach();
    const int mode = queryBootModeFromPe();
    if (mode == TB376FC_HID2_MODE_OFF) {
        return TB376FC_HID2_ERR_DISABLED;
    }
    if (mode == TB376FC_HID2_MODE_PROBE_RO) {
        return tb376fc_hid2_probe();
    }
    if (!tb376fc_hid2_ensure_registered()) {
        return TB376FC_HID2_ERR_IO;
    }

    IOLock *lifeLk = ensureLifecycleLock();
    IOLock *mgrLk  = ensureMgrLock();
    if (!lifeLk || !mgrLk) return TB376FC_HID2_ERR_IO;

    IOLockLock(lifeLk);
    IOLockLock(mgrLk);
    if (gRuntime != nullptr) {
        IOLockUnlock(mgrLk);
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_OK;
    }
    IOLockUnlock(mgrLk);

    IOService *root = IOService::getPlatform();
    if (!root) root = IOService::getResourceService();
    if (!root) {
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_ERR_IO;
    }

    Hid2RuntimeContext *rt = IONew(Hid2RuntimeContext, 1);
    if (!rt) {
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_ERR_IO;
    }
    hid2ZeroBytes(rt, sizeof(*rt));
    rt->viewportMode = TB376FC_HID2_VIEWPORT_FULL_PANEL;
    rt->pollPeriodMs = 20U;
    rt->pollThreadExited = 1U;
    rt->startMs = monotonicNowMs();
    rt->defaultDispRot = queryDisplayRotationFromPe();
    rt->defaultOrient = tb376fc_hid2_default_orient_for_disp_rot(rt->defaultDispRot);
    tb376fc_hid2_orientation_to_gravity_mg(rt->defaultOrient, &rt->defaultAxMg, &rt->defaultAyMg, &rt->defaultAzMg);
    __atomic_store_n(&tb376fc_hid2_disp_rot, rt->defaultDispRot, __ATOMIC_RELEASE);
    rt->providerRoot = root;
    root->retain();

    uint32_t fullVp = 1U;
    if (PE_parse_boot_argn("tb376fc-stylus-full-panel", &fullVp, sizeof(fullVp)) && fullVp == 0U) {
        rt->viewportMode = TB376FC_HID2_VIEWPORT_SAFE_GOP;
    }

    // SmartCover Hall (`AppleSmartCoverHIDDevice`, 0xFF00/0x29 + 0xFF09/0x01) &
    // Dedicated ALS (`TB376FCAmbientLightSensor`, 0xFF00/0x04 -> 0x20/0x41) enabled by default!
    // Explicit `tb376fc-hall=0` disables Hall; Stylus stays opt-in (`tb376fc-stylus=1` or `tb376fc-peripherals=1`).
    uint32_t hallArg = 1U;
    const bool hasHallArg = PE_parse_boot_argn("tb376fc-hall", &hallArg, sizeof(hallArg)) != 0;
    const bool enableHall = hasHallArg ? (hallArg != 0U) : true;
    uint32_t hallPwrArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-hall-power", &hallPwrArg, sizeof(hallPwrArg));
    rt->hallPowerEnabled = (enableHall && hallPwrArg != 0U) ? 1U : 0U;
    rt->hallRail.hallPowerArmed = 0U;
    uint32_t sbSyncArg = 1U;
    (void)PE_parse_boot_argn("tb376fc-hid-sb-sync", &sbSyncArg, sizeof(sbSyncArg));
    __atomic_store_n(&gOrientSbSyncArmSeq, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&gOrientSbSyncArmMs, 0ULL, __ATOMIC_RELEASE);
    __atomic_store_n(&gOrientSbSyncOverride, 0U, __ATOMIC_RELEASE);
    tb376fc_hid2_sb_sync_init(&rt->sbOrientSync, (sbSyncArg != 0U) ? 1U : 0U);
    rt->lastSbSyncArmSeq = 0U;
    uint32_t explicitPeripherals = 0U;
    uint32_t explicitStylus = 0U;
    const bool enableStylus =
        (PE_parse_boot_argn("tb376fc-peripherals", &explicitPeripherals, sizeof(explicitPeripherals)) &&
         explicitPeripherals != 0U) ||
        (PE_parse_boot_argn("tb376fc-stylus", &explicitStylus, sizeof(explicitStylus)) && explicitStylus != 0U);

    rt->attachLock = IOLockAlloc();
    rt->stateLock  = IOLockAlloc();
    const bool tlmmOk = mapRoWindow(TB376FC_HID2_TLMM_PHYS_BASE, TB376FC_HID2_TLMM_PHYS_SIZE, &rt->tlmmWin);
    if (!rt->attachLock || !rt->stateLock || (enableStylus && !tlmmOk)) {
        if (tlmmOk) unmapRoWindow(&rt->tlmmWin);
        if (rt->stateLock) IOLockFree(rt->stateLock);
        if (rt->attachLock) IOLockFree(rt->attachLock);
        root->release();
        IODelete(rt, Hid2RuntimeContext, 1);
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_ERR_IO;
    }
    (void)mapRoWindow(TB376FC_HID2_POGO_UART_SE_PHYS, TB376FC_HID2_POGO_UART_SE_SIZE, &rt->uartWin);
    rt->tlmmOps = Tb376fcHid2RoMmioOps{&rt->tlmmWin, xnuRoWindowRead32};
    rt->uartOps = Tb376fcHid2RoMmioOps{&rt->uartWin, xnuRoWindowRead32};

    Tb376fcHid2HallConfig hallCfg = tb376fc_hid2_hall_default_config();
    uint32_t hallActLow = 1U;
    if (PE_parse_boot_argn("tb376fc-hall-active-low", &hallActLow, sizeof(hallActLow))) {
        hallCfg.folioActiveLow = hallActLow ? 1U : 0U;
    }
    Tb376fcHid2HallSample initSample{};
    if (!tlmmOk || tb376fc_hid2_hall_sample_ro(&rt->tlmmOps, &hallCfg, &initSample) != TB376FC_HID2_OK) {
        hid2ZeroBytes(&initSample, sizeof(initSample));
    }
    /* Safe boot initialization: start SmartCover in OPEN state (0) until QSH hall or verified GPIO135 confirms state.
     * When booting with GPIO135 at openRawLevel, arm folioArmed + hallRailVerified + gpio135SeenOpen + hallPowerArmed. */
    tb376fc_hid2_hall_rail_init_from_boot(
        &rt->hallRail,
        tlmmOk ? 1 : 0,
        initSample.folioRawLevel,
        hallCfg.folioActiveLow);
    __atomic_store_n(&gLastCoverOpenMs, 0ULL, __ATOMIC_RELEASE);
    rt->lastFolioRawLevel = tlmmOk ? initSample.folioRawLevel : 0xFFU;
    const uint8_t initSafeMask = static_cast<uint8_t>(
        initSample.rawMask & ~static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                                   TB376FC_HID2_HALL_BIT_FLAP1_CLOSED));

    (void)tb376fc_hid2_hall_init(&rt->hallState, &hallCfg, initSafeMask, rt->startMs);
    tb376fc_hid2_qsh_init(&rt->qshState);
    tb376fc_hid2_pogo_init(&rt->pogoState);
    tb376fc_hid2_pogo_set_plug_state(&rt->pogoState, (tlmmOk && initSample.pogoRawLevel == 0U) ? 1 : 0);

    // Attach SmartCover Hall (0xFF00/0x29 -> 0xFF09/0x01), Dedicated ALS (0xFF00/0x04 -> 0x20/0x41),
    // QSH Sensor Hub (0x20/0x01), AppleVendor Accel (0xFF00/0x03), DeviceOrientation (0x0020/0x008A), Gyro (0xFF00/0x09).
    if (enableHall) {
        rt->hallDev = createAndStartDevice(root, kHid2RoleHallCover);
    }
    if (enableStylus) {
        rt->stylusDev = createAndStartDevice(root, kHid2RoleStylusPen, rt->viewportMode);
    }
    rt->qshDev          = createAndStartDevice(root, kHid2RoleQshSensors);
    rt->orientAccelDev  = createAndStartDevice(root, kHid2RoleOrientAccel);
    rt->deviceOrientDev = createAndStartDevice(root, kHid2RoleDeviceOrient);
    rt->orientGyroDev   = createAndStartDevice(root, kHid2RoleOrientGyro);
    rt->alsDev          = createAndStartDevice(root, kHid2RoleAmbientLight);
    if ((enableHall && !rt->hallDev) || (enableStylus && !rt->stylusDev) ||
        !rt->qshDev || !rt->orientAccelDev || !rt->deviceOrientDev || !rt->orientGyroDev || !rt->alsDev) {
        stopAndDestroyDevice(root, &rt->alsDev);
        stopAndDestroyDevice(root, &rt->orientGyroDev);
        stopAndDestroyDevice(root, &rt->deviceOrientDev);
        stopAndDestroyDevice(root, &rt->orientAccelDev);
        stopAndDestroyDevice(root, &rt->qshDev);
        stopAndDestroyDevice(root, &rt->stylusDev);
        stopAndDestroyDevice(root, &rt->hallDev);
        unmapRoWindow(&rt->uartWin);
        unmapRoWindow(&rt->tlmmWin);
        IOLockFree(rt->stateLock);
        IOLockFree(rt->attachLock);
        root->release();
        IODelete(rt, Hid2RuntimeContext, 1);
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_ERR_IO;
    }

    // Publish initial SmartCover OPEN state (0xFF09/0x01 = 0) and initial ALS (300 lux) + Landscape orientation before launchd starts
    if (rt->hallDev) {
        uint8_t initHallRep[TB376FC_HID2_HALL_REPORT_BYTES];
        if (tb376fc_hid2_hall_build_report(initSafeMask, initHallRep) == TB376FC_HID2_OK) {
            (void)rt->hallDev->emitInputReportGated(initHallRep, sizeof(initHallRep));
            rt->hallDev->publishHallStateGated(++rt->pubSeq, initSafeMask);
        }
    }
    if (rt->alsDev) {
        uint8_t initAlsRep[TB376FC_HID2_ALS_REPORT_BYTES];
        if (tb376fc_hid2_build_als_device_report(300U, 5500U, 3127U, 3290U, initAlsRep) == TB376FC_HID2_OK) {
            (void)rt->alsDev->emitInputReportGated(initAlsRep, sizeof(initAlsRep));
            rt->alsDev->publishQshTelemetryGated(++rt->pubSeq, true, 300U, 5500U, false, 0U);
        }
    }
    emitOrientAccelPulse(rt->orientAccelDev, rt->qshDev, rt->deviceOrientDev, rt->defaultAxMg, rt->defaultAyMg, rt->defaultAzMg, 0U);
    emitOrientAccelPulse(rt->orientAccelDev, rt->qshDev, rt->deviceOrientDev, rt->defaultAxMg, rt->defaultAyMg, rt->defaultAzMg, rt->defaultOrient);
    emitOrientGyroSample(rt->orientGyroDev, 0, 0, 0);
    IOSleep(20U);
    syncAndXrayHidDriver(rt->deviceOrientDev, "0x8a-init", TB376FC_HID2_PAGE_SENSOR, TB376FC_HID2_USAGE_SNSR_DEVICE_ORIENT, false);
    syncAndXrayHidDriver(rt->orientAccelDev, "0x03-init", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0003U, false);
    syncAndXrayHidDriver(rt->orientGyroDev, "0x09-init", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0009U, false);
    syncAndXrayHidDriver(rt->qshDev, "0x01-init", TB376FC_HID2_PAGE_SENSOR, 0x0001U, false);
    syncAndXrayHidDriver(rt->hallDev, "0x29-init", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0029U, false);
    syncAndXrayHidDriver(rt->alsDev, "0x04-init", TB376FC_HID2_PAGE_APPLE_VENDOR, 0x0004U, false);
    publishTrueToneDtHarmonyNode();
    const uint32_t initAppleUsage = tb376fc_hid2_orientation_to_apple_usage(rt->defaultOrient);
    rt->qshDev->publishQshTelemetryGated(++rt->pubSeq, false, 0U, 0U, true, static_cast<uint8_t>(initAppleUsage));
    rt->orientAccelDev->publishQshTelemetryGated(++rt->pubSeq, false, 0U, 0U, true, static_cast<uint8_t>(initAppleUsage));
    rt->deviceOrientDev->publishQshTelemetryGated(++rt->pubSeq, false, 0U, 0U, true, static_cast<uint8_t>(initAppleUsage));

    const uint8_t initFolioArmed = rt->hallRail.folioArmed;
    __atomic_store_n(&tb376fc_hid2_hall_mask, initSafeMask, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_pogo_docked, rt->pogoState.physicallyDocked, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_qsh_live_present, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_qsh_last_orient, initAppleUsage, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_orient_pulses, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_last_probe_rc, TB376FC_HID2_OK, __ATOMIC_RELEASE);

    rt->pollThreadExited = 0U;
    if (kernel_thread_start(hid2PollThreadMain, rt, &rt->pollThread) != KERN_SUCCESS) {
        rt->pollThreadExited = 1U;
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
        teardownAlsEventDriverBridge();
#endif
        stopAndDestroyDevice(root, &rt->alsDev);
        stopAndDestroyDevice(root, &rt->orientGyroDev);
        stopAndDestroyDevice(root, &rt->deviceOrientDev);
        stopAndDestroyDevice(root, &rt->orientAccelDev);
        stopAndDestroyDevice(root, &rt->qshDev);
        stopAndDestroyDevice(root, &rt->stylusDev);
        stopAndDestroyDevice(root, &rt->hallDev);
        unmapRoWindow(&rt->uartWin);
        unmapRoWindow(&rt->tlmmWin);
        IOLockFree(rt->stateLock);
        IOLockFree(rt->attachLock);
        root->release();
        IODelete(rt, Hid2RuntimeContext, 1);
        IOLockUnlock(lifeLk);
        return TB376FC_HID2_ERR_IO;
    }

    IOLog("[tb376fc-hid2] started hall_dev=%d als_dev=%d gpio135=%u armed=%u orient=0x%02x rot=%u\n",
          rt->hallDev ? 1 : 0,
          rt->alsDev ? 1 : 0,
          static_cast<unsigned>(initSample.folioRawLevel),
          static_cast<unsigned>(initFolioArmed),
          static_cast<unsigned>(initAppleUsage),
          rt->defaultDispRot);

    IOLockLock(mgrLk);
    __atomic_store_n(&gRuntime, rt, __ATOMIC_RELEASE);
    IOLockUnlock(mgrLk);
    IOLockUnlock(lifeLk);
    return TB376FC_HID2_OK;
}

void tb376fc_hid2_stop(void) {
    IOLock *lifeLk = ensureLifecycleLock();
    IOLock *mgrLk  = ensureMgrLock();
    if (!lifeLk || !mgrLk) return;

    IOLockLock(lifeLk);
    IOLockLock(mgrLk);
    Hid2RuntimeContext *rt = __atomic_load_n(&gRuntime, __ATOMIC_ACQUIRE);
    if (!rt) {
        IOLockUnlock(mgrLk);
        IOLockUnlock(lifeLk);
        return;
    }
    __atomic_store_n(&rt->stopping, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&gRuntime, nullptr, __ATOMIC_RELEASE);
    IOLockUnlock(mgrLk);

    if (rt->stateLock) {
        IOLockLock(rt->stateLock);
        __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
        IOLockUnlock(rt->stateLock);
    }

    while (__atomic_load_n(&rt->pollThreadExited, __ATOMIC_ACQUIRE) == 0U ||
           __atomic_load_n(&rt->activeCallers, __ATOMIC_ACQUIRE) != 0U) {
        IOSleep(5U);
    }
    if (rt->pollThread) {
        thread_deallocate(rt->pollThread);
        rt->pollThread = nullptr;
    }

#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
    teardownAlsEventDriverBridge();
#endif
    stopAndDestroyDevice(rt->providerRoot, &rt->pogoDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->alsDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->orientGyroDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->deviceOrientDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->orientAccelDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->qshDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->stylusDev);
    stopAndDestroyDevice(rt->providerRoot, &rt->hallDev);

    unmapRoWindow(&rt->uartWin);
    unmapRoWindow(&rt->tlmmWin);
    if (rt->stateLock) IOLockFree(rt->stateLock);
    if (rt->attachLock) IOLockFree(rt->attachLock);
    if (rt->providerRoot) rt->providerRoot->release();
    IODelete(rt, Hid2RuntimeContext, 1);

    __atomic_store_n(&gLastCoverOpenMs, 0ULL, __ATOMIC_RELEASE);
    __atomic_store_n(&gOrientSbSyncOverride, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_qsh_live_present, 0U, __ATOMIC_RELEASE);
    __atomic_store_n(&tb376fc_hid2_pogo_docked, 0U, __ATOMIC_RELEASE);
    IOLockUnlock(lifeLk);
}

void tb376fc_hid2_notify_wake(void) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return;
    if (rt->stateLock) {
        IOLockLock(rt->stateLock);
        __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
        IOLockUnlock(rt->stateLock);
    }
    releaseRuntime(rt);
}

int tb376fc_hid2_read_live_hall_gpio_closed(uint8_t *outClosed) {
    if (!outClosed) return TB376FC_HID2_ERR_BAD_ARG;
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_ERR_DISABLED;
    int rc = TB376FC_HID2_ERR_DISABLED;
    Tb376fcHid2HallRailState railSnap{};
    Tb376fcHid2HallConfig cfg{};
    if (rt->stateLock) {
        IOLockLock(rt->stateLock);
        railSnap = rt->hallRail;
        cfg = rt->hallState.cfg;
        IOLockUnlock(rt->stateLock);
    }
    if (tb376fc_hid2_hall_can_trust_gpio135(&railSnap) != 0 && rt->tlmmWin.virt != 0U) {
        uint8_t rawLevel = 0U;
        if (readTlmmLevelRo(&rt->tlmmOps, cfg.folioGpio, &rawLevel) == TB376FC_HID2_OK) {
            const bool isClosed = cfg.folioActiveLow ? (rawLevel == 0U) : (rawLevel != 0U);
            *outClosed = isClosed ? 1U : 0U;
            rc = TB376FC_HID2_OK;
        }
    }
    releaseRuntime(rt);
    return rc;
}

uint32_t tb376fc_hid2_consume_hall_wake_hint(void) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return 0U;
    uint32_t hit = 0U;
    if (rt->stateLock) {
        const uint64_t nowMs = monotonicNowMs();
        IOLockLock(rt->stateLock);
        hit = tb376fc_hid2_hall_wake_hint_consume_state(
            &rt->hallWakeHintPending, rt->hallWakeHintMs, nowMs);
        IOLockUnlock(rt->stateLock);
    }
    releaseRuntime(rt);
    return hit;
}

uint32_t tb376fc_hid2_smart_cover_open_holdoff_active(void) {
    const uint64_t openedMs = __atomic_load_n(&gLastCoverOpenMs, __ATOMIC_ACQUIRE);
    return tb376fc_hid2_is_cover_open_holdoff_active(openedMs, monotonicNowMs());
}

int tb376fc_hid2_poll_standby_hall_gpio(void) {
    const bool panelOn = (&tb376fc_display_panel_powered != nullptr)
        ? (__atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U)
        : true;
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_STANDBY_HALL_IDLE;
    if (!rt->stateLock || rt->tlmmWin.virt == 0U) {
        releaseRuntime(rt);
        return TB376FC_HID2_STANDBY_HALL_IDLE;
    }
    if (panelOn) {
        IOLockLock(rt->stateLock);
        rt->standbyHall.pending = 0U;
        IOLockUnlock(rt->stateLock);
        (void)processOpenWakePending(rt, monotonicNowMs(), 0U, nullptr);
        releaseRuntime(rt);
        return TB376FC_HID2_STANDBY_HALL_IDLE;
    }

    Tb376fcHid2HallConfig cfg{};
    IOLockLock(rt->stateLock);
    cfg = rt->hallState.cfg;
    IOLockUnlock(rt->stateLock);

    uint8_t rawLevel = 0U;
    if (readTlmmLevelRo(&rt->tlmmOps, cfg.folioGpio, &rawLevel) != TB376FC_HID2_OK) {
        releaseRuntime(rt);
        return TB376FC_HID2_STANDBY_HALL_IDLE;
    }

    const uint64_t nowMs = monotonicNowMs();
    const uint8_t gpioClosed = (cfg.folioActiveLow ? (rawLevel == 0U) : (rawLevel != 0U)) ? 1U : 0U;
    const uint32_t standbyDebounceMs = gpioClosed ? cfg.closeDebounceMs : cfg.debounceMs;

    int stepRc = TB376FC_HID2_STANDBY_HALL_IDLE;
    uint8_t nextMask = 0U;
    uint8_t newClosed = 0U;
    uint64_t seq = 0ULL;
    Tb376fcHid2Device *hallRef = nullptr;
    bool powerArmed = false;
    bool logEdge = false;
    uint8_t prevRaw = 0xFFU;
    uint8_t armedNow = 0U;
    uint8_t qshLive = 0U;

    IOLockLock(rt->stateLock);
    /* Panel is off (standby): any pending close-lock fallback has already succeeded. */
    tb376fc_hid2_close_lock_disarm(&rt->closeLock);
    prevRaw = rt->lastFolioRawLevel;
    if (rawLevel != rt->lastFolioRawLevel) {
        rt->lastFolioRawLevel = rawLevel;
        if (rt->hallLogCount < 48U) {
            rt->hallLogCount++;
            logEdge = true;
        }
    }
    tb376fc_hid2_hall_rail_on_gpio_level(&rt->hallRail, rawLevel, cfg.folioActiveLow, nullptr);
    armedNow = rt->hallRail.folioArmed;
    qshLive = rt->qshHallLive;
    if (tb376fc_hid2_hall_can_trust_gpio135(&rt->hallRail) != 0) {
        stepRc = tb376fc_hid2_standby_hall_step(
            &rt->standbyHall,
            rt->hallState.stableMask,
            gpioClosed,
            nowMs,
            standbyDebounceMs,
            &nextMask,
            &newClosed);
        if (stepRc == TB376FC_HID2_STANDBY_HALL_CHANGED) {
            rt->hallState.stableMask = nextMask;
            rt->hallState.candidateMask = nextMask;
            rt->hallState.pendingCandidate = 0U;
            rt->hallState.transitionCount++;
            rt->awakeReconcile.pending = 0U;
            rt->awakeReconcile.candidate = newClosed;
            rt->awakeReconcile.sinceMs = 0ULL;
            seq = ++rt->pubSeq;
            powerArmed = (rt->hallRail.hallPowerArmed != 0U);
            if (rt->hallDev) {
                hallRef = rt->hallDev;
                hallRef->retain();
            }
        }
    }
    IOLockUnlock(rt->stateLock);

    if (logEdge) {
        IOLog("[tb376fc-hall] gpio135 %u->%u armed=%u qsh=%u (s2)\n",
              static_cast<unsigned>(prevRaw),
              static_cast<unsigned>(rawLevel),
              static_cast<unsigned>(armedNow),
              static_cast<unsigned>(qshLive));
    }

    if (stepRc == TB376FC_HID2_STANDBY_HALL_CHANGED) {
        noteCoverOpenTransition(newClosed != 0U, nowMs);
        __atomic_store_n(&tb376fc_hid2_hall_mask, nextMask, __ATOMIC_RELEASE);
        if (hallRef) {
            uint8_t rep[TB376FC_HID2_HALL_REPORT_BYTES];
            if (tb376fc_hid2_hall_build_report(nextMask, rep) == TB376FC_HID2_OK) {
                const IOReturn hrc = hallRef->emitInputReportGated(rep, sizeof(rep));
                if (hrc == kIOReturnSuccess) {
                    __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
                }
                hallRef->publishHallStateGated(seq, nextMask);
                IOLog("[tb376fc-hall] src=gpio135-s2 gpio135=%u closed=%u mask=0x%02x rc=0x%x\n",
                      static_cast<unsigned>(rawLevel),
                      static_cast<unsigned>(newClosed),
                      static_cast<unsigned>(nextMask),
                      static_cast<unsigned>(hrc));
            }
            hallRef->release();
        } else {
            IOLog("[tb376fc-hall] src=gpio135-s2 gpio135=%u closed=%u (no hallDev)\n",
                  static_cast<unsigned>(rawLevel),
                  static_cast<unsigned>(newClosed));
        }
        if (powerArmed) {
            triggerSmartCoverPowerAction(rt, newClosed != 0U, nowMs);
        }
    } else {
        uint32_t needFast = 0U;
        const uint32_t owAct = processOpenWakePending(rt, nowMs, gpioClosed, &needFast);
        if (owAct == TB376FC_HID2_OPEN_WAKE_ACT_INJECT_POWER) {
            stepRc = TB376FC_HID2_STANDBY_HALL_CHANGED;
        } else if (stepRc == TB376FC_HID2_STANDBY_HALL_IDLE &&
                   (owAct == TB376FC_HID2_OPEN_WAKE_ACT_RESYNC_OPEN_HID || needFast != 0U)) {
            stepRc = TB376FC_HID2_STANDBY_HALL_PENDING;
        }
    }

    releaseRuntime(rt);
    return stepRc;
}

int tb376fc_hid2_feed_stylus_nt36536(const uint8_t *cascadePkt, size_t len) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_ERR_DISABLED;

    Tb376fcHid2StylusFrame frame{};
    const int rc = tb376fc_hid2_stylus_decode_nt36536_packet(
        cascadePkt, len, static_cast<int>(rt->viewportMode), 0, &frame);
    if (rc == TB376FC_HID2_OK) {
        Tb376fcHid2Device *dev = nullptr;
        bool shouldEmit = false;
        IOLockLock(rt->stateLock);
        if (frame.inRange != 0U) {
            rt->stylusWasInRange = 1U;
            shouldEmit = true;
        } else if (rt->stylusWasInRange != 0U) {
            // Emit single 1 -> 0 pen-exit transition report, then suppress duplicate 0 -> 0 idle frames
            rt->stylusWasInRange = 0U;
            shouldEmit = true;
        }
        if (shouldEmit && rt->stylusDev) {
            dev = rt->stylusDev;
            dev->retain();
        }
        IOLockUnlock(rt->stateLock);

        if (dev) {
            uint8_t rep[TB376FC_HID2_STYLUS_REPORT_BYTES];
            if (tb376fc_hid2_stylus_build_report(&frame, rep) == TB376FC_HID2_OK) {
                if (dev->emitInputReportGated(rep, sizeof(rep)) == kIOReturnSuccess) {
                    __atomic_fetch_add(&tb376fc_hid2_stylus_reports_sent, 1U, __ATOMIC_RELAXED);
                }
            }
            dev->release();
        }
    }
    releaseRuntime(rt);
    return rc;
}

int tb376fc_hid2_feed_qsh_glink_rx(const uint8_t *pkt, size_t len) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_ERR_DISABLED;

    IOLockLock(rt->attachLock);
    uint8_t accelRep[TB376FC_HID2_QSH_ACCEL_REPORT_BYTES];
    uint8_t gyroRep[TB376FC_HID2_QSH_GYRO_REPORT_BYTES];
    uint8_t alsRep[TB376FC_HID2_QSH_ALS_REPORT_BYTES];
    bool sendAccel = false, sendGyro = false, sendAls = false;
    uint64_t seq = 0ULL;
    uint32_t lux = 0U, mlux = 0U, cct = 0U;
    uint8_t orient = 0U;

    IOLockLock(rt->stateLock);
    const int rc = tb376fc_hid2_qsh_feed_frame(&rt->qshState, pkt, len);
    const bool needAttach = (rc == TB376FC_HID2_OK && rt->qshState.livePresent && rt->qshDev == nullptr);
    IOLockUnlock(rt->stateLock);

    if (needAttach) {
        Tb376fcHid2Device *created = createAndStartDevice(rt->providerRoot, kHid2RoleQshSensors);
        if (created) {
            IOLockLock(rt->stateLock);
            rt->qshDev = created;
            IOLockUnlock(rt->stateLock);
        }
    }

    Tb376fcHid2Device *dev = nullptr;
    Tb376fcHid2Device *oaDev = nullptr;
    Tb376fcHid2Device *doDev = nullptr;
    Tb376fcHid2Device *ogDev = nullptr;
    Tb376fcHid2Device *alsDev = nullptr;
    bool orientChanged = false;
    bool pubOrientTelemetry = false;
    bool pubDevTelemetry = false;
    uint8_t sbOvr = 0U;
    int16_t liveAx = 0, liveAy = 0, liveAz = 0;
    int32_t liveGxMdps = 0, liveGyMdps = 0, liveGzMdps = 0;
    uint16_t liveCx = 3127U, liveCy = 3290U;
    if (rc == TB376FC_HID2_OK) {
        const uint8_t pktFlags = (pkt && len >= 16U) ? pkt[6] : 0U;
        IOLockLock(rt->stateLock);
        sendAccel = ((pktFlags & TB376FC_HID2_QSH_FLAG_ACCEL) != 0U) &&
                    (tb376fc_hid2_qsh_build_accel_report(&rt->qshState, accelRep) == TB376FC_HID2_OK);
        sendGyro  = ((pktFlags & TB376FC_HID2_QSH_FLAG_GYRO) != 0U) &&
                    (tb376fc_hid2_qsh_build_gyro_report(&rt->qshState, gyroRep) == TB376FC_HID2_OK);
        sendAls   = ((pktFlags & TB376FC_HID2_QSH_FLAG_ALS) != 0U) &&
                    (tb376fc_hid2_qsh_build_als_report(&rt->qshState, alsRep) == TB376FC_HID2_OK);
        lux    = rt->qshState.illuminanceLux;
        mlux   = rt->qshState.illuminanceMlux;
        (void)mlux;
        cct    = rt->qshState.colorTempK;
        liveCx = rt->qshState.chromaticityX1e4;
        liveCy = rt->qshState.chromaticityY1e4;
        liveAx = rt->qshState.accelMgX;
        liveAy = rt->qshState.accelMgY;
        liveAz = rt->qshState.accelMgZ;
        liveGxMdps = rt->qshState.gyroMdpsX;
        liveGyMdps = rt->qshState.gyroMdpsY;
        liveGzMdps = rt->qshState.gyroMdpsZ;
        if (sendAccel) {
            const uint64_t feedNowMs = monotonicNowMs();
            const uint8_t resolvedOrient = tb376fc_hid2_resolve_boot_orient(
                rt->qshState.orientation, rt->defaultOrient, &rt->seenRealNonFlatOrient);
            syncSbOrientArmLocked(rt);
            if (resolvedOrient != rt->lastLiveOrient) {
                tb376fc_hid2_sb_sync_on_real_orient_change(
                    &rt->sbOrientSync, rt->lastLiveOrient, resolvedOrient, feedNowMs);
                rt->lastLiveOrient = resolvedOrient;
                orientChanged = true;
            }
            sbOvr = static_cast<uint8_t>(
                __atomic_load_n(&gOrientSbSyncOverride, __ATOMIC_ACQUIRE));
            orient = (sbOvr != 0U) ? sbOvr : resolvedOrient;
            uint8_t effBits = 0U;
            if (orient >= TB376FC_HID2_ORIENT_AMBIGUOUS &&
                orient <= TB376FC_HID2_ORIENT_FACE_DOWN) {
                effBits = static_cast<uint8_t>(1U << (orient - 1U));
            }
            accelRep[7] = effBits;
        } else {
            uint8_t seenTmp = rt->seenRealNonFlatOrient;
            orient = tb376fc_hid2_resolve_boot_orient(
                rt->qshState.orientation, rt->defaultOrient, &seenTmp);
        }
        const uint8_t prevOrientPub = (sbOvr == 0U) ? rt->qshOrientPublished : 1U;
        pubOrientTelemetry = (tb376fc_hid2_should_publish_qsh_telemetry(
                                  0, sendAccel ? 1 : 0, orientChanged ? 1 : 0, prevOrientPub) != 0);
        pubDevTelemetry = (tb376fc_hid2_should_publish_qsh_telemetry(
                               sendAls ? 1 : 0, sendAccel ? 1 : 0, orientChanged ? 1 : 0, prevOrientPub) != 0);
        if (sendAccel && sbOvr == 0U && pubOrientTelemetry) {
            rt->qshOrientPublished = 1U;
        }
        if (pubOrientTelemetry || pubDevTelemetry || sendAls || (sendAccel && orientChanged && sbOvr == 0U)) {
            seq = ++rt->pubSeq;
        }
        if (rt->qshDev) {
            dev = rt->qshDev;
            dev->retain();
        }
        if (rt->orientAccelDev) {
            oaDev = rt->orientAccelDev;
            oaDev->retain();
        }
        if (rt->deviceOrientDev) {
            doDev = rt->deviceOrientDev;
            doDev->retain();
        }
        if (rt->orientGyroDev) {
            ogDev = rt->orientGyroDev;
            ogDev->retain();
        }
        if (rt->alsDev) {
            alsDev = rt->alsDev;
            alsDev->retain();
        }
        if (sendAccel || sendGyro) {
            rt->lastQshImuFeedMs = monotonicNowMs();
        }
        if (rt->inStandbySleep != 0U &&
            &tb376fc_display_panel_powered != nullptr &&
            __atomic_load_n(&tb376fc_display_panel_powered, __ATOMIC_ACQUIRE) != 0U) {
            IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
        }
        IOLockUnlock(rt->stateLock);
        __atomic_store_n(&tb376fc_hid2_qsh_live_present, 1U, __ATOMIC_RELEASE);
        if (sendAls) {
            __atomic_store_n(&tb376fc_hid2_qsh_last_lux, lux, __ATOMIC_RELEASE);
        }
        if (sendAccel) {
            __atomic_store_n(&tb376fc_hid2_qsh_last_orient,
                             tb376fc_hid2_orientation_to_apple_usage(orient),
                             __ATOMIC_RELEASE);
        }
    }
    IOLockUnlock(rt->attachLock);

    if (sendAccel && orientChanged && sbOvr == 0U) {
        // Clear orientation bit first so IOHIDEventDriver's (value && !preValue) fires on every 4-way change
        emitOrientAccelPulse(oaDev, dev, doDev, liveAx, liveAy, liveAz, 0U);
        if (doDev) {
            uint8_t doRep[TB376FC_HID2_DEVICE_ORIENT_REPORT_BYTES];
            const uint64_t sts = nextSensorTimestampTicks();
            if (tb376fc_hid2_build_device_orient_report_ts(orient, sts, doRep) == TB376FC_HID2_OK &&
                doDev->emitInputReportGated(doRep, sizeof(doRep)) == kIOReturnSuccess) {
                __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
            }
            doDev->publishQshTelemetryGated(seq, false, 0U, 0U, true,
                                            static_cast<uint8_t>(tb376fc_hid2_orientation_to_apple_usage(orient)));
        }
        IOLog("[tb376fc-hid2] orient->0x%02x (ori=%u dev0x8a=%d a=(%d,%d,%d)mg)\n",
              static_cast<unsigned>(tb376fc_hid2_orientation_to_apple_usage(orient)),
              static_cast<unsigned>(orient),
              doDev ? 1 : 0,
              static_cast<int>(liveAx), static_cast<int>(liveAy), static_cast<int>(liveAz));
    }
    if (doDev) {
        doDev->release();
    }
    if (oaDev) {
        if (sendAccel && oaDev->emitInputReportGated(accelRep, sizeof(accelRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (pubOrientTelemetry) {
            oaDev->publishQshTelemetryGated(seq, false, 0U, 0U, true,
                                            static_cast<uint8_t>(tb376fc_hid2_orientation_to_apple_usage(orient)));
        }
        oaDev->release();
    }
    if (ogDev) {
        if (sendGyro) {
            emitOrientGyroSample(ogDev,
                                 mdpsToCentiDps16(liveGxMdps),
                                 mdpsToCentiDps16(liveGyMdps),
                                 mdpsToCentiDps16(liveGzMdps));
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        ogDev->release();
    }
    if (alsDev) {
        if (sendAls) {
            uint8_t alsDevRep[TB376FC_HID2_ALS_REPORT_BYTES];
            if (tb376fc_hid2_build_als_device_report(lux, static_cast<uint16_t>(cct), liveCx, liveCy, alsDevRep) == TB376FC_HID2_OK &&
                alsDev->emitInputReportGated(alsDevRep, sizeof(alsDevRep)) == kIOReturnSuccess) {
                __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
            }
#ifdef TB376FC_WITH_ORIGINAL_HID_ABI
            dispatchAlsHidEvent(lux, mlux, cct, liveCx, liveCy, true);
#endif
            alsDev->publishQshTelemetryGated(seq, true, lux, cct, false, 0U);
        }
        alsDev->release();
    }
    if (dev) {
        if (sendAccel && dev->emitInputReportGated(accelRep, sizeof(accelRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (sendGyro && dev->emitInputReportGated(gyroRep, sizeof(gyroRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (sendAls && dev->emitInputReportGated(alsRep, sizeof(alsRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_qsh_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (pubDevTelemetry) {
            dev->publishQshTelemetryGated(seq, sendAls, lux, cct, pubOrientTelemetry,
                                          static_cast<uint8_t>(tb376fc_hid2_orientation_to_apple_usage(orient)));
        }
        dev->release();
    }

    releaseRuntime(rt);
    return rc;
}

int tb376fc_hid2_feed_hall_state(int closed, uint32_t source) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_ERR_DISABLED;

    Tb376fcHid2Device *hallRef = nullptr;
    uint8_t nextMask = 0U;
    uint64_t seq = 0ULL;
    bool changed = false;
    bool wasArmed = false;
    const uint64_t nowMs = monotonicNowMs();

    IOLockLock(rt->stateLock);
    wasArmed = (rt->hallRail.hallPowerArmed != 0U);
    if (source != 0U) {
        rt->qshHallLive = 1U;
        tb376fc_hid2_hall_rail_on_qsh_event(&rt->hallRail);
    }
    const uint8_t prevMask = rt->hallState.stableMask;
    const bool prevClosed = (prevMask & TB376FC_HID2_HALL_BIT_COVER_CLOSED) != 0U;
    const bool newClosed = (closed != 0);
    nextMask = newClosed
        ? static_cast<uint8_t>(prevMask | TB376FC_HID2_HALL_BIT_COVER_CLOSED)
        : static_cast<uint8_t>(prevMask & ~static_cast<uint8_t>(TB376FC_HID2_HALL_BIT_COVER_CLOSED |
                                                                TB376FC_HID2_HALL_BIT_FLAP1_CLOSED));
    if (nextMask != prevMask) {
        rt->hallState.stableMask = nextMask;
        rt->hallState.candidateMask = nextMask;
        rt->hallState.pendingCandidate = 0U;
        rt->hallState.transitionCount++;
        changed = true;
        seq = ++rt->pubSeq;
        if (rt->hallDev) {
            hallRef = rt->hallDev;
            hallRef->retain();
        }
        __atomic_store_n(&rt->wakePending, 1U, __ATOMIC_RELEASE);
        IOLockWakeup(rt->stateLock, const_cast<uint32_t *>(&rt->stopping), false);
    }
    rt->standbyHall.pending = 0U;
    rt->standbyHall.candidate = newClosed ? 1U : 0U;
    rt->standbyHall.sinceMs = 0ULL;
    rt->awakeReconcile.pending = 0U;
    rt->awakeReconcile.candidate = newClosed ? 1U : 0U;
    rt->awakeReconcile.sinceMs = 0ULL;
    IOLockUnlock(rt->stateLock);

    if (prevClosed != newClosed) {
        noteCoverOpenTransition(newClosed, nowMs);
    }
    __atomic_store_n(&tb376fc_hid2_hall_mask, nextMask, __ATOMIC_RELEASE);
    if (hallRef) {
        uint8_t rep[TB376FC_HID2_HALL_REPORT_BYTES];
        if (tb376fc_hid2_hall_build_report(nextMask, rep) == TB376FC_HID2_OK) {
            const IOReturn hrc = hallRef->emitInputReportGated(rep, sizeof(rep));
            if (hrc == kIOReturnSuccess) {
                __atomic_fetch_add(&tb376fc_hid2_hall_reports_sent, 1U, __ATOMIC_RELAXED);
            }
            hallRef->publishHallStateGated(seq, nextMask);
            IOLog("[tb376fc-hall] src=%u closed=%d mask=0x%02x rc=0x%x\n",
                  static_cast<unsigned>(source), newClosed ? 1 : 0,
                  static_cast<unsigned>(nextMask), static_cast<unsigned>(hrc));
        }
        hallRef->release();
    } else if (changed) {
        IOLog("[tb376fc-hall] src=%u closed=%d (no hallDev)\n",
              static_cast<unsigned>(source), newClosed ? 1 : 0);
    }

    if (wasArmed && prevClosed != newClosed) {
        triggerSmartCoverPowerAction(rt, newClosed, nowMs);
    }

    releaseRuntime(rt);
    return TB376FC_HID2_OK;
}

int tb376fc_hid2_feed_pogo_uart_rx(const uint8_t *bytes, size_t len) {
    Hid2RuntimeContext *rt = acquireRuntime();
    if (!rt) return TB376FC_HID2_ERR_DISABLED;

    IOLockLock(rt->attachLock);
    uint8_t kbdRep[TB376FC_HID2_POGO_KBD_REPORT_BYTES];
    uint8_t medRep[TB376FC_HID2_POGO_MEDIA_REPORT_BYTES];
    uint8_t tpRep[TB376FC_HID2_POGO_TPAD_REPORT_BYTES];
    bool sendKbd = false, sendMed = false, sendTp = false;

    IOLockLock(rt->stateLock);
    const int rc = tb376fc_hid2_pogo_feed_bytes(&rt->pogoState, bytes, len);
    const bool ready = (rt->pogoState.physicallyDocked != 0U && rt->pogoState.handshakeComplete != 0U);
    const bool needAttach = (ready && rt->pogoDev == nullptr);
    IOLockUnlock(rt->stateLock);

    if (needAttach) {
        Tb376fcHid2Device *created = createAndStartDevice(rt->providerRoot, kHid2RolePogoKeyboard);
        if (created) {
            bool adopted = false;
            IOLockLock(rt->stateLock);
            if (tb376fc_hid2_pogo_should_adopt_device(
                    rt->pogoState.physicallyDocked,
                    rt->pogoState.handshakeComplete,
                    (rt->pogoDev != nullptr) ? 1U : 0U) != 0) {
                rt->pogoDev = created;
                adopted = true;
            }
            IOLockUnlock(rt->stateLock);
            if (!adopted) {
                stopAndDestroyDevice(rt->providerRoot, &created);
            }
        }
    }

    Tb376fcHid2Device *dev = nullptr;
    if (ready) {
        IOLockLock(rt->stateLock);
        if (rt->pogoState.physicallyDocked != 0U &&
            rt->pogoState.handshakeComplete != 0U &&
            rt->pogoDev != nullptr) {
            if (rt->pogoState.kbdDirty) {
                sendKbd = (tb376fc_hid2_pogo_build_kbd_report(&rt->pogoState, kbdRep) == TB376FC_HID2_OK);
                rt->pogoState.kbdDirty = 0U;
            }
            if (rt->pogoState.mediaDirty) {
                sendMed = (tb376fc_hid2_pogo_build_media_report(&rt->pogoState, medRep) == TB376FC_HID2_OK);
                rt->pogoState.mediaDirty = 0U;
            }
            if (rt->pogoState.tpadDirty) {
                sendTp = (tb376fc_hid2_pogo_build_trackpad_report(&rt->pogoState, tpRep) == TB376FC_HID2_OK);
                rt->pogoState.tpadDirty = 0U;
            }
            dev = rt->pogoDev;
            dev->retain();
        }
        IOLockUnlock(rt->stateLock);
    }
    IOLockUnlock(rt->attachLock);

    if (dev) {
        if (sendKbd && dev->emitInputReportGated(kbdRep, sizeof(kbdRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_pogo_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (sendMed && dev->emitInputReportGated(medRep, sizeof(medRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_pogo_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        if (sendTp && dev->emitInputReportGated(tpRep, sizeof(tpRep)) == kIOReturnSuccess) {
            __atomic_fetch_add(&tb376fc_hid2_pogo_reports_sent, 1U, __ATOMIC_RELAXED);
        }
        dev->release();
    }

    releaseRuntime(rt);
    return rc;
}

} // extern "C"

#endif // !TB376FC_HID2_HOST_TEST
