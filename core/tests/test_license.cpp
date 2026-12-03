// License module tests + the PlyWriter export gate (docs/monetization.md).
//
// Signing material: tests build their own deterministic keypair from a fixed
// seed, so no production or randomness dependency exists. The production
// verify path is exercised only for its failure contract (a signature that
// was not produced by the production private key must yield
// CoreError::LicenseRequired both for the placeholder key and for the real
// key after rotation).

#include "doctest.h"

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/export/PlyWriter.h"
#include "camlidar/geometry/Mesh.h"
#include "camlidar/license/Entitlement.h"
#include "camlidar/license/LicensePublicKey.h"
#include "camlidar/license/LicenseTypes.h"
#include "camlidar/license/LicenseVerifier.h"
#include "ed25519.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::Error;
using camlidar::Result;
using camlidar::export_::ExportOptions;
using camlidar::export_::PlyWriter;
using camlidar::geometry::Mesh;
using camlidar::geometry::MeshVertex;
using camlidar::license::Entitlement;
using camlidar::license::kDeviceIdBytes;
using camlidar::license::kLicensePayloadBytes;
using camlidar::license::kLicenseWireBytes;
using camlidar::license::License;
using camlidar::license::LicensePayload;
using camlidar::license::PayloadBytes;
using camlidar::license::Product;
using camlidar::license::WireBytes;

struct TestKeyPair {
    std::array<std::uint8_t, 32> pub{};
    std::array<std::uint8_t, 64> priv{};  // orlp/ed25519 private keys are 64 bytes
};

// Deterministic test-only keypairs (fixed seeds; never production keys).
// tag selects a distinct keypair per call site.
TestKeyPair test_keypair(std::uint8_t tag) {
    TestKeyPair kp;
    std::array<std::uint8_t, 32> seed{};
    for (std::size_t i = 0; i < seed.size(); ++i) {
        seed[i] = static_cast<std::uint8_t>(0xA0 + i + tag);
    }
    ed25519_create_keypair(kp.pub.data(), kp.priv.data(), seed.data());
    return kp;
}

License make_licensed(const LicensePayload& payload, const TestKeyPair& kp) {
    License license;
    license.payload = payload;
    const PayloadBytes bytes = camlidar::license::encode_payload(payload);
    ed25519_sign(license.signature.data(), bytes.data(), bytes.size(), kp.pub.data(),
                 kp.priv.data());
    return license;
}

LicensePayload make_payload(Product product, std::uint64_t issued, std::uint64_t expiry) {
    LicensePayload payload;
    payload.product = product;
    payload.issued_unix = issued;
    payload.expiry_unix = expiry;
    return payload;
}

Mesh one_triangle_mesh() {
    Mesh mesh;
    mesh.reserve(3, 1);
    const MeshVertex verts[3] = {
        {{0.f, 0.f, 0.f}, {0.f, 0.f, 1.f}},
        {{1.f, 0.f, 0.f}, {0.f, 0.f, 1.f}},
        {{0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}},
    };
    for (const auto& v : verts) {
        mesh.add_vertex(v);
    }
    mesh.add_triangle(0, 1, 2);
    return mesh;
}

std::string gate_ply_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_gate_test.ply";
#else
    return std::string("/tmp/camlidar_gate_test.ply");
#endif
}

bool file_exists(const std::string& path) {
#if defined(_WIN32)
    const DWORD attrs = GetFileAttributesA(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES;
#else
    return access(path.c_str(), F_OK) == 0;
#endif
}

}  // namespace

TEST_CASE("payload encoding round-trips and is little-endian stable") {
    LicensePayload payload = make_payload(Product::Subscription, 1700000000, 1800000000);
    for (std::size_t i = 0; i < payload.device_id.size(); ++i) {
        payload.device_id[i] = static_cast<std::uint8_t>(i * 17);
    }

    const PayloadBytes bytes = camlidar::license::encode_payload(payload);
    CHECK(bytes.size() == kLicensePayloadBytes);
    CHECK(bytes[0] == 1);
    CHECK(bytes[1] == static_cast<std::uint8_t>(Product::Subscription));

    // Explicit LE layout: issued at [18..25] (1700000000 = 0x6553F100),
    // expiry at [26..33].
    CHECK(bytes[18] == 0x00);
    CHECK(bytes[19] == 0xF1);
    CHECK(bytes[20] == 0x53);
    CHECK(bytes[21] == 0x65);

    auto decoded = camlidar::license::decode_payload(bytes.data(), bytes.size());
    REQUIRE(decoded.is_ok());
    CHECK(decoded.value() == payload);
}

TEST_CASE("payload decode rejects structural and content failures") {
    std::array<std::uint8_t, kLicensePayloadBytes> bytes{};
    auto too_short = camlidar::license::decode_payload(bytes.data(), kLicensePayloadBytes - 1);
    REQUIRE_FALSE(too_short.is_ok());
    CHECK(too_short.error().code == CoreError::InvalidArgument);

    auto null_data = camlidar::license::decode_payload(nullptr, kLicensePayloadBytes);
    REQUIRE_FALSE(null_data.is_ok());
    CHECK(null_data.error().code == CoreError::InvalidArgument);

    bytes[0] = 2;  // unknown format version
    auto bad_version = camlidar::license::decode_payload(bytes.data(), bytes.size());
    REQUIRE_FALSE(bad_version.is_ok());
    CHECK(bad_version.error().code == CoreError::LicenseRequired);

    bytes[0] = 1;
    bytes[1] = 7;  // unknown product
    auto bad_product = camlidar::license::decode_payload(bytes.data(), bytes.size());
    REQUIRE_FALSE(bad_product.is_ok());
    CHECK(bad_product.error().code == CoreError::LicenseRequired);
}

TEST_CASE("license wire format round-trips") {
    const TestKeyPair kp = test_keypair(1);
    License license = make_licensed(make_payload(Product::OneTime, 100, 0), kp);
    for (std::size_t i = 0; i < kDeviceIdBytes; ++i) {
        license.payload.device_id[i] = static_cast<std::uint8_t>(0xF0 ^ i);
    }
    // Re-sign after binding the device id.
    license = make_licensed(license.payload, kp);

    const auto wire = camlidar::license::serialize_license(license);
    REQUIRE(wire.is_ok());
    CHECK(wire.value().size() == kLicenseWireBytes);
    CHECK(wire.value()[0] == 'C');
    CHECK(wire.value()[1] == 'L');
    CHECK(wire.value()[2] == 'L');
    CHECK(wire.value()[3] == '1');

    auto parsed = camlidar::license::parse_license(wire.value().data(), wire.value().size());
    REQUIRE(parsed.is_ok());
    CHECK(parsed.value().payload == license.payload);
    CHECK(parsed.value().signature == license.signature);
}

TEST_CASE("license parse rejects bad magic, length and payload size") {
    const TestKeyPair kp = test_keypair(2);
    const License license = make_licensed(make_payload(Product::OneTime, 1, 0), kp);
    const auto wire = camlidar::license::serialize_license(license);
    REQUIRE(wire.is_ok());

    WireBytes bad = wire.value();
    bad[0] = 'X';
    auto bad_magic = camlidar::license::parse_license(bad.data(), bad.size());
    REQUIRE_FALSE(bad_magic.is_ok());
    CHECK(bad_magic.error().code == CoreError::InvalidArgument);

    bad = wire.value();
    bad[4] = 0;  // payload length must be 34
    auto bad_len = camlidar::license::parse_license(bad.data(), bad.size());
    REQUIRE_FALSE(bad_len.is_ok());
    CHECK(bad_len.error().code == CoreError::InvalidArgument);

    auto short_input = camlidar::license::parse_license(wire.value().data(),
                                                        wire.value().size() - 1);
    REQUIRE_FALSE(short_input.is_ok());
    CHECK(short_input.error().code == CoreError::InvalidArgument);
}

TEST_CASE("verify_with_key accepts own signature and rejects tampering") {
    const TestKeyPair kp = test_keypair(3);
    LicensePayload payload = make_payload(Product::OneTime, 1000, 0);
    const PayloadBytes bytes = camlidar::license::encode_payload(payload);

    std::array<std::uint8_t, 64> signature{};
    ed25519_sign(signature.data(), bytes.data(), bytes.size(), kp.pub.data(), kp.priv.data());

    auto ok = camlidar::license::LicenseVerifier::verify_with_key(
        bytes.data(), bytes.size(), signature.data(), kp.pub.data());
    REQUIRE(ok.is_ok());
    CHECK(ok.value() == payload);

    PayloadBytes tampered = bytes;
    tampered[26] ^= 0x01;  // flip expiry byte
    auto tampered_result = camlidar::license::LicenseVerifier::verify_with_key(
        tampered.data(), tampered.size(), signature.data(), kp.pub.data());
    REQUIRE_FALSE(tampered_result.is_ok());
    CHECK(tampered_result.error().code == CoreError::LicenseRequired);

    const TestKeyPair other = test_keypair(4);
    auto wrong_key = camlidar::license::LicenseVerifier::verify_with_key(
        bytes.data(), bytes.size(), signature.data(), other.pub.data());
    REQUIRE_FALSE(wrong_key.is_ok());
    CHECK(wrong_key.error().code == CoreError::LicenseRequired);

    auto bad_size = camlidar::license::LicenseVerifier::verify_with_key(
        bytes.data(), bytes.size() - 1, signature.data(), kp.pub.data());
    REQUIRE_FALSE(bad_size.is_ok());
    CHECK(bad_size.error().code == CoreError::InvalidArgument);

    auto null_sig = camlidar::license::LicenseVerifier::verify_with_key(
        bytes.data(), bytes.size(), nullptr, kp.pub.data());
    REQUIRE_FALSE(null_sig.is_ok());
    CHECK(null_sig.error().code == CoreError::InvalidArgument);
}

TEST_CASE("production verify rejects signatures it did not issue") {
    // A signature produced by the test key must fail against the embedded
    // production key, placeholder or rotated, with the uniform error.
    const TestKeyPair kp = test_keypair(5);
    const PayloadBytes bytes =
        camlidar::license::encode_payload(make_payload(Product::OneTime, 1, 0));
    std::array<std::uint8_t, 64> signature{};
    ed25519_sign(signature.data(), bytes.data(), bytes.size(), kp.pub.data(), kp.priv.data());

    auto r = camlidar::license::LicenseVerifier::verify(bytes.data(), bytes.size(),
                                                        signature.data());
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::LicenseRequired);

    // All-zero (never-signed) signature also fails closed.
    std::array<std::uint8_t, 64> zero{};
    auto zero_r = camlidar::license::LicenseVerifier::verify(bytes.data(), bytes.size(),
                                                             zero.data());
    REQUIRE_FALSE(zero_r.is_ok());
    CHECK(zero_r.error().code == CoreError::LicenseRequired);
}

TEST_CASE("entitlement starts empty and gates export") {
    Entitlement::instance().clear();
    auto gate = Entitlement::instance().check_export();
    REQUIRE_FALSE(gate.is_ok());
    CHECK(gate.error().code == CoreError::LicenseRequired);
    CHECK_FALSE(Entitlement::instance().has_license());
    CHECK(Entitlement::instance().current() == nullptr);
}

TEST_CASE("entitlement installs unbound one-time license") {
    Entitlement::instance().clear();
    auto ok = Entitlement::instance().install_verified(make_payload(Product::OneTime, 100, 0),
                                                       200, nullptr);
    REQUIRE(ok.is_ok());
    CHECK(Entitlement::instance().has_license());
    REQUIRE(Entitlement::instance().current() != nullptr);
    CHECK(Entitlement::instance().current()->product == Product::OneTime);
    CHECK(Entitlement::instance().check_export().is_ok());
}

TEST_CASE("subscription without expiry is rejected") {
    Entitlement::instance().clear();
    auto r = Entitlement::instance().install_verified(make_payload(Product::Subscription, 100, 0),
                                                      200, nullptr);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::LicenseRequired);
    CHECK_FALSE(Entitlement::instance().has_license());
}

TEST_CASE("expired license is rejected with boundary at exactly expiry") {
    Entitlement::instance().clear();
    auto expired = Entitlement::instance().install_verified(
        make_payload(Product::OneTime, 100, 500), 500, nullptr);
    REQUIRE_FALSE(expired.is_ok());
    CHECK(expired.error().code == CoreError::LicenseRequired);

    auto valid = Entitlement::instance().install_verified(
        make_payload(Product::OneTime, 100, 501), 500, nullptr);
    REQUIRE(valid.is_ok());
}

TEST_CASE("device-bound license requires the matching device id") {
    Entitlement::instance().clear();
    LicensePayload payload = make_payload(Product::OneTime, 100, 0);
    payload.device_id[0] = 0xDE;
    payload.device_id[15] = 0xAD;

    std::array<std::uint8_t, kDeviceIdBytes> device{};
    device[0] = 0xDE;
    device[15] = 0xAD;

    auto no_device = Entitlement::instance().install_verified(payload, 200, nullptr);
    REQUIRE_FALSE(no_device.is_ok());
    CHECK(no_device.error().code == CoreError::LicenseRequired);

    std::array<std::uint8_t, kDeviceIdBytes> wrong = device;
    wrong[0] = 0x00;
    auto wrong_device = Entitlement::instance().install_verified(payload, 200, wrong.data());
    REQUIRE_FALSE(wrong_device.is_ok());
    CHECK(wrong_device.error().code == CoreError::LicenseRequired);

    auto matching = Entitlement::instance().install_verified(payload, 200, device.data());
    REQUIRE(matching.is_ok());
    CHECK(Entitlement::instance().check_export().is_ok());
}

TEST_CASE("failed install keeps the previous license untouched") {
    Entitlement::instance().clear();
    REQUIRE(Entitlement::instance()
                .install_verified(make_payload(Product::OneTime, 100, 0), 200, nullptr)
                .is_ok());

    const TestKeyPair kp = test_keypair(6);
    License forged = make_licensed(make_payload(Product::Subscription, 100, 900), kp);
    forged.signature[10] ^= 0xFF;  // break the signature

    auto r = Entitlement::instance().install(forged, 200, nullptr);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::LicenseRequired);

    REQUIRE(Entitlement::instance().current() != nullptr);
    CHECK(Entitlement::instance().current()->product == Product::OneTime);
    CHECK(Entitlement::instance().check_export().is_ok());
}

TEST_CASE("install via crypto path accepts own-key license only through production key") {
    // install() verifies against the embedded production key; a license made
    // with the test key must fail there even though verify_with_key accepts
    // it. This pins the wiring: install() must use the production key.
    Entitlement::instance().clear();
    const TestKeyPair kp = test_keypair(7);
    const License license = make_licensed(make_payload(Product::OneTime, 100, 0), kp);

    auto r = Entitlement::instance().install(license, 200, nullptr);
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::LicenseRequired);
    CHECK_FALSE(Entitlement::instance().has_license());
}

TEST_CASE("PlyWriter gates export behind the entitlement") {
    const std::string path = gate_ply_path();
    const Mesh mesh = one_triangle_mesh();
    PlyWriter writer;

    Entitlement::instance().clear();
    if (file_exists(path)) {
        std::remove(path.c_str());
    }

    auto blocked = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(blocked.is_ok());
    CHECK(blocked.error().code == CoreError::LicenseRequired);
    CHECK_FALSE(file_exists(path));

    auto install = Entitlement::instance().install_verified(
        make_payload(Product::OneTime, 100, 0), 200, nullptr);
    REQUIRE(install.is_ok());

    auto allowed = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE(allowed.is_ok());
    CHECK(file_exists(path));
    std::remove(path.c_str());

    Entitlement::instance().clear();
    auto blocked_again = writer.write(mesh, path.c_str(), ExportOptions{});
    REQUIRE_FALSE(blocked_again.is_ok());
    CHECK(blocked_again.error().code == CoreError::LicenseRequired);
}

TEST_CASE("null path argument is rejected before the entitlement gate") {
    Entitlement::instance().clear();
    const Mesh mesh = one_triangle_mesh();
    PlyWriter writer;
    auto r = writer.write(mesh, nullptr, ExportOptions{});
    REQUIRE_FALSE(r.is_ok());
    CHECK(r.error().code == CoreError::InvalidArgument);
}
