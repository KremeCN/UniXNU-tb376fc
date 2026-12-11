// SPDX-License-Identifier: BSD-2-Clause-Patent
// Local CoreMediaIO CMIOExtension Objective-C ABI header for iPadOS 27.0.1 (24A446).
// Every class, selector, property symbol, and C entry point is verified directly against:
//   - sdks/iphoneos-26.2/iPhoneOS.sdk/System/Library/Frameworks/CoreMediaIO.framework/CoreMediaIO.tbd
//   - 24A446 dyld_shared_cache_arm64e (/System/Library/Frameworks/CoreMediaIO.framework/CoreMediaIO)
//   - 24A446 /System/Library/PrivateFrameworks/UVCExtension.framework/UVCExtension
#ifndef TB376FC_CMIO_EXTENSION_SHIM_H
#define TB376FC_CMIO_EXTENSION_SHIM_H

#import <Foundation/Foundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreVideo/CoreVideo.h>

NS_ASSUME_NONNULL_BEGIN

typedef NSString *CMIOExtensionProperty NS_TYPED_EXTENSIBLE_ENUM;

// Exported CoreMediaIO.framework property symbol constants (verified in CoreMediaIO.tbd)
extern CMIOExtensionProperty const CMIOExtensionPropertyProviderName;
extern CMIOExtensionProperty const CMIOExtensionPropertyProviderManufacturer;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceModel;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceIsSuspended;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceTransportType;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceLinkedCoreAudioDeviceUID;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceCanBeDefaultInputDevice;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceCanBeDefaultOutputDevice;
extern CMIOExtensionProperty const CMIOExtensionPropertyDeviceLatency;
extern CMIOExtensionProperty const CMIOExtensionPropertyStreamActiveFormatIndex;
extern CMIOExtensionProperty const CMIOExtensionPropertyStreamFrameDuration;
extern CMIOExtensionProperty const CMIOExtensionPropertyStreamMaxFrameDuration;
extern CMIOExtensionProperty const CMIOExtensionPropertyStreamLatency;

// Private / string-keyed 24A446 CoreMediaIO & CMCapture properties
static CMIOExtensionProperty const kTb376fcCMIOPropertyPosition = @"Position";

// IOKit / CoreAudio transport types used for CMIOExtensionPropertyDeviceTransportType
static const uint32_t kTb376fcTransportTypeBuiltIn  = 0x626c746eu; // 'bltn'
static const uint32_t kTb376fcTransportTypeVirtual  = 0x76697274u; // 'virt'
static const uint32_t kTb376fcTransportTypeUSB      = 0x75736220u; // 'usb '

// AVCaptureDevicePosition values expected by CMCapture "Position"
static const NSInteger kTb376fcDevicePositionUnspecified = 0;
static const NSInteger kTb376fcDevicePositionBack        = 1;
static const NSInteger kTb376fcDevicePositionFront       = 2;

typedef NS_ENUM(NSInteger, CMIOExtensionStreamDirection) {
    CMIOExtensionStreamDirectionSource = 0,
    CMIOExtensionStreamDirectionSink   = 1,
};

typedef NS_ENUM(NSInteger, CMIOExtensionStreamClockType) {
    CMIOExtensionStreamClockTypeHostTime                = 0,
    CMIOExtensionStreamClockTypeLinkedCoreAudioDeviceUID = 1,
    CMIOExtensionStreamClockTypeCustom                  = 2,
};

typedef NS_OPTIONS(uint32_t, CMIOExtensionStreamDiscontinuityFlags) {
    CMIOExtensionStreamDiscontinuityFlagNone          = 0u,
    CMIOExtensionStreamDiscontinuityFlagUnknown       = (1u << 0),
    CMIOExtensionStreamDiscontinuityFlagTime          = (1u << 1),
    CMIOExtensionStreamDiscontinuityFlagSampleDropped = (1u << 6),
};

#ifdef __cplusplus
extern "C" {
#endif
OSStatus CMIOSampleBufferCreateForImageBuffer(
    CFAllocatorRef _Nullable allocator,
    CVImageBufferRef imageBuffer,
    CMVideoFormatDescriptionRef formatDescription,
    const CMSampleTimingInfo *sampleTiming,
    uint64_t sequenceNumber,
    uint32_t discontinuityFlags,
    CMSampleBufferRef _Nullable * _Nonnull sBufOut);
#ifdef __cplusplus
}
#endif

@class CMIOExtensionClient;
@class CMIOExtensionPropertyAttributes;
@class CMIOExtensionPropertyState;
@class CMIOExtensionStreamFormat;
@class CMIOExtensionProviderProperties;
@class CMIOExtensionDeviceProperties;
@class CMIOExtensionStreamProperties;
@class CMIOExtensionStream;
@class CMIOExtensionDevice;
@class CMIOExtensionProvider;

@interface CMIOExtensionClient : NSObject <NSCopying>
@property (readonly, strong) NSUUID *clientID;
@property (readonly, copy, nullable) NSString *signingID;
@property (readonly, assign) pid_t pid;
@end

@interface CMIOExtensionPropertyAttributes<ObjectType> : NSObject <NSCopying, NSSecureCoding>
+ (instancetype)propertyAttributesWithMinValue:(nullable ObjectType)minValue
                                      maxValue:(nullable ObjectType)maxValue
                                   validValues:(nullable NSArray<ObjectType> *)validValues
                                      readOnly:(BOOL)readOnly;
@property (class, readonly) CMIOExtensionPropertyAttributes *readOnlyPropertyAttribute;
@property (readonly, copy, nullable) ObjectType minValue;
@property (readonly, copy, nullable) ObjectType maxValue;
@property (readonly, copy, nullable) NSArray<ObjectType> *validValues;
@property (readonly, assign, getter=isReadOnly) BOOL readOnly;
@end

@interface CMIOExtensionPropertyState<ObjectType> : NSObject <NSCopying, NSSecureCoding>
+ (instancetype)propertyStateWithValue:(nullable ObjectType)value;
+ (instancetype)propertyStateWithValue:(nullable ObjectType)value
                            attributes:(nullable CMIOExtensionPropertyAttributes<ObjectType> *)attributes;
- (instancetype)initWithValue:(nullable ObjectType)value
                   attributes:(nullable CMIOExtensionPropertyAttributes<ObjectType> *)attributes;
@property (readonly, copy, nullable) ObjectType value;
@property (readonly, strong, nullable) CMIOExtensionPropertyAttributes<ObjectType> *attributes;
@end

@interface CMIOExtensionStreamFormat : NSObject <NSCopying, NSSecureCoding>
+ (instancetype)streamFormatWithFormatDescription:(CMFormatDescriptionRef)formatDescription
                                 maxFrameDuration:(CMTime)maxFrameDuration
                                 minFrameDuration:(CMTime)minFrameDuration
                              validFrameDurations:(nullable NSArray<NSValue *> *)validFrameDurations;
- (instancetype)initWithFormatDescription:(CMFormatDescriptionRef)formatDescription
                         maxFrameDuration:(CMTime)maxFrameDuration
                         minFrameDuration:(CMTime)minFrameDuration
                      validFrameDurations:(nullable NSArray<NSValue *> *)validFrameDurations;
@property (readonly, assign) CMFormatDescriptionRef formatDescription;
@property (readonly, assign) CMTime minFrameDuration;
@property (readonly, assign) CMTime maxFrameDuration;
@property (readonly, strong, nullable) NSArray<NSValue *> *validFrameDurations;
@end

@interface CMIOExtensionProviderProperties : NSObject
+ (instancetype)providerPropertiesWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
- (instancetype)initWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
@property (atomic, strong, nullable) NSString *name;
@property (atomic, strong, nullable) NSString *manufacturer;
- (void)setPropertyState:(nullable CMIOExtensionPropertyState *)propertyState forProperty:(CMIOExtensionProperty)property;
@property (atomic, copy) NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *propertiesDictionary;
@end

@interface CMIOExtensionDeviceProperties : NSObject
+ (instancetype)devicePropertiesWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
- (instancetype)initWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
@property (atomic, strong, nullable) NSString *model;
@property (atomic, strong, nullable) NSNumber *suspended;
@property (atomic, strong, nullable) NSNumber *transportType;
@property (atomic, strong, nullable) NSString *linkedCoreAudioDeviceUID;
- (void)setPropertyState:(nullable CMIOExtensionPropertyState *)propertyState forProperty:(CMIOExtensionProperty)property;
@property (atomic, copy) NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *propertiesDictionary;
@end

@interface CMIOExtensionStreamProperties : NSObject
+ (instancetype)streamPropertiesWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
- (instancetype)initWithDictionary:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertiesDictionary;
@property (atomic, strong, nullable) NSNumber *activeFormatIndex;
@property (atomic, strong, nullable) NSDictionary *frameDuration;
@property (atomic, strong, nullable) NSDictionary *maxFrameDuration;
- (void)setPropertyState:(nullable CMIOExtensionPropertyState *)propertyState forProperty:(CMIOExtensionProperty)property;
@property (atomic, copy) NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *propertiesDictionary;
@end

@protocol CMIOExtensionProviderSource <NSObject>
@required
- (BOOL)connectClient:(CMIOExtensionClient *)client error:(NSError * _Nullable * _Nullable)outError;
- (void)disconnectClient:(CMIOExtensionClient *)client;
@property (readonly, copy) NSSet<CMIOExtensionProperty> *availableProperties;
- (nullable CMIOExtensionProviderProperties *)providerPropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                        error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)setProviderProperties:(CMIOExtensionProviderProperties *)providerProperties
                        error:(NSError * _Nullable * _Nullable)outError;
@end

@protocol CMIOExtensionDeviceSource <NSObject>
@required
@property (readonly, copy) NSSet<CMIOExtensionProperty> *availableProperties;
- (nullable CMIOExtensionDeviceProperties *)devicePropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                    error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)setDeviceProperties:(CMIOExtensionDeviceProperties *)deviceProperties
                      error:(NSError * _Nullable * _Nullable)outError;
@end

@protocol CMIOExtensionStreamSource <NSObject>
@required
@property (readonly, strong) NSArray<CMIOExtensionStreamFormat *> *formats;
@property (readonly, copy) NSSet<CMIOExtensionProperty> *availableProperties;
- (nullable CMIOExtensionStreamProperties *)streamPropertiesForProperties:(NSSet<CMIOExtensionProperty> *)properties
                                                                    error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)setStreamProperties:(CMIOExtensionStreamProperties *)streamProperties
                      error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)authorizedToStartStreamForClient:(CMIOExtensionClient *)client;
- (BOOL)startStreamAndReturnError:(NSError * _Nullable * _Nullable)outError;
- (BOOL)stopStreamAndReturnError:(NSError * _Nullable * _Nullable)outError;
@end

@interface CMIOExtensionStream : NSObject
+ (instancetype)streamWithLocalizedName:(NSString *)localizedName
                               streamID:(NSUUID *)streamID
                              direction:(CMIOExtensionStreamDirection)direction
                              clockType:(CMIOExtensionStreamClockType)clockType
                                 source:(id<CMIOExtensionStreamSource>)source;
- (instancetype)initWithLocalizedName:(NSString *)localizedName
                             streamID:(NSUUID *)streamID
                            direction:(CMIOExtensionStreamDirection)direction
                            clockType:(CMIOExtensionStreamClockType)clockType
                               source:(id<CMIOExtensionStreamSource>)source;
@property (readonly, copy) NSString *localizedName;
@property (readonly, copy) NSUUID *streamID;
@property (readonly, assign) CMIOExtensionStreamDirection direction;
@property (readonly, assign) CMIOExtensionStreamClockType clockType;
@property (readonly, weak, nullable) id<CMIOExtensionStreamSource> source;
- (void)notifyPropertiesChanged:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertyStates;
- (void)sendSampleBuffer:(CMSampleBufferRef)sampleBuffer
           discontinuity:(CMIOExtensionStreamDiscontinuityFlags)discontinuity
   hostTimeInNanoseconds:(uint64_t)hostTimeInNanoseconds;
@end

@interface CMIOExtensionDevice : NSObject
+ (instancetype)deviceWithLocalizedName:(NSString *)localizedName
                               deviceID:(NSUUID *)deviceID
                         legacyDeviceID:(nullable NSString *)legacyDeviceID
                                 source:(id<CMIOExtensionDeviceSource>)source;
- (instancetype)initWithLocalizedName:(NSString *)localizedName
                             deviceID:(NSUUID *)deviceID
                       legacyDeviceID:(nullable NSString *)legacyDeviceID
                               source:(id<CMIOExtensionDeviceSource>)source;
@property (readonly, copy) NSString *localizedName;
@property (readonly, copy) NSUUID *deviceID;
@property (readonly, copy, nullable) NSString *legacyDeviceID;
@property (readonly, weak, nullable) id<CMIOExtensionDeviceSource> source;
@property (readonly, copy) NSArray<CMIOExtensionStream *> *streams;
- (BOOL)addStream:(CMIOExtensionStream *)stream error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)removeStream:(CMIOExtensionStream *)stream error:(NSError * _Nullable * _Nullable)outError;
- (void)notifyPropertiesChanged:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertyStates;
@end

@interface CMIOExtensionProvider : NSObject
+ (void)startServiceWithProvider:(CMIOExtensionProvider *)provider;
+ (void)stopServiceWithProvider:(CMIOExtensionProvider *)provider;
+ (void)ignoreSIGTERM;
+ (instancetype)providerWithSource:(id<CMIOExtensionProviderSource>)source
                       clientQueue:(nullable dispatch_queue_t)clientQueue;
- (instancetype)initWithSource:(id<CMIOExtensionProviderSource>)source
                   clientQueue:(nullable dispatch_queue_t)clientQueue;
@property (readonly, weak, nullable) id<CMIOExtensionProviderSource> source;
@property (readonly, strong) dispatch_queue_t clientQueue;
@property (readonly, copy) NSArray<CMIOExtensionDevice *> *devices;
@property (readonly, copy) NSArray<CMIOExtensionClient *> *connectedClients;
- (BOOL)addDevice:(CMIOExtensionDevice *)device error:(NSError * _Nullable * _Nullable)outError;
- (BOOL)removeDevice:(CMIOExtensionDevice *)device error:(NSError * _Nullable * _Nullable)outError;
- (void)notifyPropertiesChanged:(NSDictionary<CMIOExtensionProperty, CMIOExtensionPropertyState *> *)propertyStates;
@end

NS_ASSUME_NONNULL_END

#endif // TB376FC_CMIO_EXTENSION_SHIM_H
