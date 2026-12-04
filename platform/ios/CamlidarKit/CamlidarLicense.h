#import <Foundation/Foundation.h>

// Deliberately no camlidar C++ headers here: this header is exposed to
// Swift through the framework umbrella, and pure ObjC types keep the
// module build free of C++ standard library includes. All core types
// (LicenseTypes, Entitlement) are confined to CamlidarLicense.mm.

NS_ASSUME_NONNULL_BEGIN

/// ObjC++ shim between the SwiftUI app and camlidar_core's license module.
/// Direct C++ interop from Swift lands after on-device verification on a
/// real Mac (see docs/architecture.md); this shim keeps the Swift API
/// stable meanwhile.
@interface CamlidarLicense : NSObject

/// The 16-byte device identity, persisted in the Keychain; generated on
/// first access and stable across app restarts (survives reinstall only
/// when Keychain items do, which is the standard iOS behaviour).
+ (NSArray<NSNumber *> *)deviceIdBytes;

/// "xxxxxxxx-xxxxxxxx-xxxxxxxx-xxxxxxxx" display form for the buyer email.
+ (NSString *)displayCode;

/// Parses a buyer-typed code (dashes/colons/spaces ignored) into raw bytes.
/// Returns nil on malformed input.
+ (nullable NSArray<NSNumber *> *)parseUserCode:(NSString *)input;

/// Verifies and installs the .license wire bytes against this device.
/// Returns CoreError code: 0 ok, 1 malformed, 7 rejected.
+ (int)installWireBytes:(NSData *)data;

/// Re-installs the last accepted license at startup.
+ (void)restoreAtStartup;

+ (BOOL)hasLicense;

/// 0 when export is currently allowed.
+ (int)checkExport;

/// [installed, product (-1 none / 0 onetime / 1 subscription), issued, expiry].
+ (NSArray<NSNumber *> *)info;

+ (void)clear;

@end

NS_ASSUME_NONNULL_END
