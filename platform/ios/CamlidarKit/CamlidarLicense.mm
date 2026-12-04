#import "CamlidarLicense.h"

#import <Security/Security.h>

#import "camlidar/license/Entitlement.h"

@implementation CamlidarLicense

+ (NSArray<NSNumber *> *)deviceIdBytes {
    NSData *existing = [CamlidarLicense keychainDataForKey:@"device_id"];
    if (existing != nil && existing.length == 16) {
        return [CamlidarLicense numbersFromData:existing];
    }
    uint8_t fresh[16];
    if (![CamlidarLicense secureRandomBytes:fresh length:16]) {
        return @[];
    }
    NSData *data = [NSData dataWithBytes:fresh length:16];
    [CamlidarLicense setKeychainData:data forKey:@"device_id"];
    return [CamlidarLicense numbersFromData:data];
}

+ (NSString *)displayCode {
    NSArray<NSNumber *> *bytes = [CamlidarLicense deviceIdBytes];
    if (bytes.count != 16) {
        return @"unavailable";
    }
    NSMutableString *hex = [NSMutableString stringWithCapacity:32];
    for (NSNumber *b in bytes) {
        [hex appendFormat:@"%02x", b.unsignedIntValue];
    }
    NSMutableString *out = [NSMutableString string];
    for (NSUInteger i = 0; i + 8 <= 32; i += 8) {
        if (out.length > 0) {
            [out appendString:@"-"];
        }
        [out appendString:[hex substringWithRange:NSMakeRange(i, 8)]];
    }
    return out;
}

+ (nullable NSArray<NSNumber *> *)parseUserCode:(NSString *)input {
    NSMutableString *hex = [NSMutableString stringWithCapacity:32];
    NSCharacterSet *separators =
        [NSCharacterSet characterSetWithCharactersInString:@"-: "];
    for (NSUInteger i = 0; i < input.length; ++i) {
        unichar c = [input characterAtIndex:i];
        if ([separators characterIsMember:c]) {
            continue;
        }
        char ascii = static_cast<char>(c);
        const bool isDigit = ascii >= '0' && ascii <= '9';
        const bool isLowerHex = ascii >= 'a' && ascii <= 'f';
        const bool isUpperHex = ascii >= 'A' && ascii <= 'F';
        if (!isDigit && !isLowerHex && !isUpperHex) {
            return nil;
        }
        [hex appendFormat:@"%C", c];
    }
    if (hex.length != 32) {
        return nil;
    }
    uint8_t raw[16];
    for (NSUInteger i = 0; i < 16; ++i) {
        unsigned value = 0;
        [[NSScanner scannerWithString:[hex substringWithRange:NSMakeRange(i * 2, 2)]]
            scanHexInt:&value];
        raw[i] = static_cast<uint8_t>(value);
    }
    return [CamlidarLicense numbersFromData:[NSData dataWithBytes:raw length:16]];
}

+ (int)installWireBytes:(NSData *)data {
    if (data.length != 106) {
        return static_cast<int>(camlidar::CoreError::InvalidArgument);
    }
    std::array<std::uint8_t, camlidar::license::kDeviceIdBytes> device{};
    NSArray<NSNumber *> *deviceBytes = [CamlidarLicense deviceIdBytes];
    if (deviceBytes.count != camlidar::license::kDeviceIdBytes) {
        return static_cast<int>(camlidar::CoreError::InvalidArgument);
    }
    for (NSUInteger i = 0; i < deviceBytes.count; ++i) {
        device[i] = static_cast<std::uint8_t>(deviceBytes[i].unsignedIntValue);
    }

    camlidar::license::License license;
    const std::uint8_t *raw = static_cast<const std::uint8_t *>(data.bytes);
    auto parsed = camlidar::license::parse_license(raw, data.length);
    if (!parsed.is_ok()) {
        return static_cast<int>(parsed.error().code);
    }
    const std::uint64_t now =
        static_cast<std::uint64_t>([[NSDate date] timeIntervalSince1970]);
    auto installed = camlidar::license::Entitlement::instance().install(
        parsed.value(), now, device.data());
    return installed.is_ok() ? static_cast<int>(camlidar::CoreError::None)
                             : static_cast<int>(installed.error().code);
}

+ (void)restoreAtStartup {
    NSData *wire = [CamlidarLicense keychainDataForKey:@"license_wire"];
    if (wire == nil) {
        return;
    }
    const int rc = [CamlidarLicense installWireBytes:wire];
    if (rc != static_cast<int>(camlidar::CoreError::None)) {
        [CamlidarLicense removeKeychainDataForKey:@"license_wire"];
    }
}

+ (BOOL)hasLicense {
    return camlidar::license::Entitlement::instance().has_license() ? YES : NO;
}

+ (int)checkExport {
    auto gate = camlidar::license::Entitlement::instance().check_export();
    return gate.is_ok() ? static_cast<int>(camlidar::CoreError::None)
                        : static_cast<int>(gate.error().code);
}

+ (NSArray<NSNumber *> *)info {
    const camlidar::license::LicensePayload *payload =
        camlidar::license::Entitlement::instance().current();
    if (payload == nullptr) {
        return @[ @0, @-1, @0, @0 ];
    }
    return @[
        @1,
        @(static_cast<int>(payload->product)),
        @(static_cast<long long>(payload->issued_unix)),
        @(static_cast<long long>(payload->expiry_unix)),
    ];
}

+ (void)clear {
    camlidar::license::Entitlement::instance().clear();
    [CamlidarLicense removeKeychainDataForKey:@"license_wire"];
}

#pragma mark - Keychain plumbing

+ (NSData *)keychainDataForKey:(NSString *)key {
    NSDictionary *query = @{
        (__bridge id)kSecClass : (__bridge id)kSecClassGenericPassword,
        (__bridge id)kSecAttrService : @"ru.camlidar.app",
        (__bridge id)kSecAttrAccount : key,
        (__bridge id)kSecReturnData : @YES,
    };
    CFTypeRef result = NULL;
    OSStatus status =
        SecItemCopyMatching((__bridge CFDictionaryRef)query, &result);
    if (status != errSecSuccess) {
        return nil;
    }
    return CFBridgingRelease(result);
}

+ (BOOL)setKeychainData:(NSData *)data forKey:(NSString *)key {
    NSDictionary *query = @{
        (__bridge id)kSecClass : (__bridge id)kSecClassGenericPassword,
        (__bridge id)kSecAttrService : @"ru.camlidar.app",
        (__bridge id)kSecAttrAccount : key,
    };
    SecItemDelete((__bridge CFDictionaryRef)query);
    NSDictionary *add = @{
        (__bridge id)kSecClass : (__bridge id)kSecClassGenericPassword,
        (__bridge id)kSecAttrService : @"ru.camlidar.app",
        (__bridge id)kSecAttrAccount : key,
        (__bridge id)kSecValueData : data,
    };
    return SecItemAdd((__bridge CFDictionaryRef)add, NULL) == errSecSuccess;
}

+ (void)removeKeychainDataForKey:(NSString *)key {
    NSDictionary *query = @{
        (__bridge id)kSecClass : (__bridge id)kSecClassGenericPassword,
        (__bridge id)kSecAttrService : @"ru.camlidar.app",
        (__bridge id)kSecAttrAccount : key,
    };
    SecItemDelete((__bridge CFDictionaryRef)query);
}

#pragma mark - Helpers

+ (NSArray<NSNumber *> *)numbersFromData:(NSData *)data {
    NSMutableArray<NSNumber *> *out = [NSMutableArray arrayWithCapacity:data.length];
    const uint8_t *bytes = static_cast<const uint8_t *>(data.bytes);
    for (NSUInteger i = 0; i < data.length; ++i) {
        [out addObject:@(bytes[i])];
    }
    return [out copy];
}

+ (BOOL)secureRandomBytes:(uint8_t *)buffer length:(NSUInteger)length {
    return SecRandomCopyBytes(kSecRandomDefault, length, buffer) == errSecSuccess;
}

@end
