// Host-side license issuing utility (docs/monetization.md). Licenses are
// issued manually: the buyer sends a device code and payment, the owner
// signs a .license file with tools/make-license.bat and emails it back;
// the app imports the file and verifies it offline against the embedded
// public key.
//
// Usage:
//   license-tool gen-keypair <pub.hex> <priv.hex>
//   license-tool make-payload <onetime|subscription> <device> <issued> <expiry> <out.payload>
//   license-tool sign <payload-file> <pub.hex> <priv.hex> <out.license>
//   license-tool verify <license-file> <pub-hex-or-pub.hex>
//   license-tool issue <onetime|subscription> <device> <issued> <expiry>
//                      <pub.hex> <priv.hex> <out.license>
//
// <device> is 'none' or 32 hex chars; '-', ':' and spaces are ignored, so
// grouped codes like "A1B2-C3D4-..." are accepted as-is from the buyer.
// <issued>/<expiry> accept unix seconds, "YYYY-MM-DD" (UTC midnight),
// "now" (host clock) or "none" (zero; valid only for expiry of a one-time
// license).
//
// Hex files hold lowercase hex with optional whitespace: the public key is
// 32 bytes (64 hex chars), the private key is 64 bytes (128 hex chars) -
// orlp/ed25519 stores the private key as the 64-byte clamped SHA-512 digest
// of the seed. The private key file must never be committed or shipped; it
// lives outside the repository and in the LICENSE_SIGNING_KEY GitHub secret.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <wincrypt.h>
#endif

#include "camlidar/license/LicenseTypes.h"
#include "ed25519.h"

namespace {

int usage() {
    std::fprintf(stderr,
                 "usage:\n"
                 "  license-tool gen-keypair <pub.hex> <priv.hex>\n"
                 "  license-tool make-payload <onetime|subscription> <device> <issued> <expiry> "
                 "<out.payload>\n"
                 "  license-tool sign <payload-file> <pub.hex> <priv.hex> <out.license>\n"
                 "  license-tool verify <license-file> <pub-hex-or-pub.hex>\n"
                 "  license-tool issue <onetime|subscription> <device> <issued> <expiry>\n"
                 "                     <pub.hex> <priv.hex> <out.license>\n"
                 "  <device>: none | 32 hex chars (dashes/colons/spaces ignored)\n"
                 "  <issued>/<expiry>: unix seconds | YYYY-MM-DD (UTC) | now | none\n");
    return 2;
}

bool read_file_bytes(const char* path, std::vector<std::uint8_t>& out) {
    std::FILE* f = std::fopen(path, "rb");
    if (f == nullptr) {
        std::fprintf(stderr, "error: cannot open %s\n", path);
        return false;
    }
    if (std::fseek(f, 0, SEEK_END) != 0) {
        std::fclose(f);
        return false;
    }
    const long size = std::ftell(f);
    if (size < 0) {
        std::fclose(f);
        return false;
    }
    std::fseek(f, 0, SEEK_SET);
    out.resize(static_cast<std::size_t>(size));
    const std::size_t got = std::fread(out.data(), 1, out.size(), f);
    std::fclose(f);
    if (got != out.size()) {
        return false;
    }
    return true;
}

bool write_file_bytes(const char* path, const std::uint8_t* data, std::size_t size) {
    std::FILE* f = std::fopen(path, "wb");
    if (f == nullptr) {
        std::fprintf(stderr, "error: cannot write %s\n", path);
        return false;
    }
    const std::size_t put = std::fwrite(data, 1, size, f);
    const int rc = std::fclose(f);
    if (put != size || rc != 0) {
        std::fprintf(stderr, "error: short write on %s\n", path);
        return false;
    }
    return true;
}

int hex_nibble(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

// Reads a hex file, skips whitespace, requires exactly out_size bytes of hex.
bool read_hex_file(const char* path, std::uint8_t* out, std::size_t out_size) {
    std::vector<std::uint8_t> raw;
    if (!read_file_bytes(path, raw)) {
        return false;
    }
    std::size_t written = 0;
    bool high = true;
    for (const std::uint8_t byte : raw) {
        const char c = static_cast<char>(byte);
        const int v = hex_nibble(c);
        if (v >= 0) {
            if (written >= out_size) {
                std::fprintf(stderr, "error: %s: too many hex chars\n", path);
                return false;
            }
            if (high) {
                out[written] = static_cast<std::uint8_t>(v << 4);
                high = false;
            } else {
                out[written] = static_cast<std::uint8_t>(out[written] | v);
                ++written;
                high = true;
            }
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            continue;
        } else {
            std::fprintf(stderr, "error: %s: invalid character\n", path);
            return false;
        }
    }
    if (written != out_size || !high) {
        std::fprintf(stderr, "error: %s: expected %zu bytes of hex\n", path, out_size);
        return false;
    }
    return true;
}

std::string bytes_to_hex(const std::uint8_t* data, std::size_t size) {
    static const char kDigits[] = "0123456789abcdef";
    std::string out;
    out.reserve(size * 2);
    for (std::size_t i = 0; i < size; ++i) {
        out += kDigits[data[i] >> 4];
        out += kDigits[data[i] & 0x0Fu];
    }
    return out;
}

bool parse_hex_arg(const char* arg, std::uint8_t* out, std::size_t out_size) {
    if (std::strlen(arg) != out_size * 2) {
        return false;
    }
    for (std::size_t i = 0; i < out_size; ++i) {
        const int hi = hex_nibble(arg[2 * i]);
        const int lo = hex_nibble(arg[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = static_cast<std::uint8_t>((hi << 4) | lo);
    }
    return true;
}

// Device codes arrive from buyers in grouped form ("a1b2c3d4-e5f6...").
// Accept any mix of hex digits with '-', ':' and separators; require
// exactly out_size bytes once stripped. "none" yields all zeros (unbound).
bool parse_device_arg(const char* arg, std::uint8_t* out, std::size_t out_size) {
    if (std::strcmp(arg, "none") == 0) {
        std::memset(out, 0, out_size);
        return true;
    }
    std::size_t written = 0;
    bool high = true;
    for (const char* p = arg; *p != '\0'; ++p) {
        const int v = hex_nibble(*p);
        if (v >= 0) {
            if (written >= out_size) {
                return false;
            }
            if (high) {
                out[written] = static_cast<std::uint8_t>(v << 4);
                high = false;
            } else {
                out[written] = static_cast<std::uint8_t>(out[written] | v);
                ++written;
                high = true;
            }
        } else if (*p == '-' || *p == ':' || *p == ' ') {
            continue;
        } else {
            return false;
        }
    }
    return written == out_size && high;
}

// Howard Hinnant's days_from_civil: days since 1970-01-01 from a civil
// date. Deterministic, no locale, no mktime.
std::int64_t days_from_civil(std::int64_t y, unsigned m, unsigned d) {
    if (m <= 2) {
        --y;
    }
    const std::int64_t era = (y >= 0 ? y : y - 399) / 400;
    const std::int64_t yoe = y - era * 400;                       // [0, 399]
    const std::int64_t mp = (m + 9) % 12;                         // Mar=0
    const std::int64_t doy = (153 * mp + 2) / 5 + d - 1;          // [0, 365]
    const std::int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;  // [0, 146096]
    return era * 146097 + doe - 719468;
}

// Unix seconds from: decimal digits | YYYY-MM-DD (UTC midnight) | now | none.
bool parse_time_arg(const char* arg, std::uint64_t* out) {
    if (std::strcmp(arg, "none") == 0) {
        *out = 0;
        return true;
    }
    if (std::strcmp(arg, "now") == 0) {
        *out = static_cast<std::uint64_t>(std::time(nullptr));
        return true;
    }
    // YYYY-MM-DD
    {
        int y = 0;
        unsigned m = 0;
        unsigned d = 0;
        if (std::sscanf(arg, "%4d-%2u-%2u", &y, &m, &d) == 3 && std::strlen(arg) == 10 &&
            m >= 1 && m <= 12 && d >= 1 && d <= 31) {
            const std::int64_t seconds =
                days_from_civil(y, m, d) * 86400;
            if (seconds < 0) {
                return false;
            }
            *out = static_cast<std::uint64_t>(seconds);
            return true;
        }
    }
    // Plain decimal (unix seconds).
    if (arg[0] == '\0') {
        return false;
    }
    for (const char* p = arg; *p != '\0'; ++p) {
        if (*p < '0' || *p > '9') {
            return false;
        }
    }
    *out = std::strtoull(arg, nullptr, 10);
    return true;
}

int cmd_gen_keypair(const char* pub_path, const char* priv_path) {
    std::array<std::uint8_t, 32> seed{};
    bool seeded = false;
#if defined(_WIN32)
    HCRYPTPROV prov = 0;
    if (CryptAcquireContextW(&prov, nullptr, nullptr, PROV_RSA_FULL, CRYPT_VERIFYCONTEXT)) {
        seeded = CryptGenRandom(prov, static_cast<DWORD>(seed.size()), seed.data()) != 0;
        CryptReleaseContext(prov, 0);
    }
#else
    std::FILE* urandom = std::fopen("/dev/urandom", "rb");
    if (urandom != nullptr) {
        const std::size_t got = std::fread(seed.data(), 1, seed.size(), urandom);
        std::fclose(urandom);
        seeded = got == seed.size();
    }
#endif
    if (!seeded) {
        std::fprintf(stderr, "error: cannot obtain OS entropy\n");
        return 1;
    }
    std::array<std::uint8_t, 32> pub{};
    std::array<std::uint8_t, 64> priv{};  // orlp/ed25519 private keys are 64 bytes
    ed25519_create_keypair(pub.data(), priv.data(), seed.data());

    const std::string pub_hex = bytes_to_hex(pub.data(), pub.size());
    if (!write_file_bytes(pub_path, reinterpret_cast<const std::uint8_t*>(pub_hex.c_str()),
                          pub_hex.size())) {
        return 1;
    }
    const std::string priv_hex = bytes_to_hex(priv.data(), priv.size());
    if (!write_file_bytes(priv_path, reinterpret_cast<const std::uint8_t*>(priv_hex.c_str()),
                          priv_hex.size())) {
        return 1;
    }
    std::printf("public key (64 hex): %s\n", pub_hex.c_str());
    std::printf("private key written to %s - keep it out of the repository\n", priv_path);
    return 0;
}

int cmd_make_payload(char** argv) {
    // argv: product device issued expiry out
    const char* product_arg = argv[0];
    const char* device_arg = argv[1];
    const char* issued_arg = argv[2];
    const char* expiry_arg = argv[3];
    const char* out_path = argv[4];

    camlidar::license::LicensePayload payload;
    if (std::strcmp(product_arg, "onetime") == 0) {
        payload.product = camlidar::license::Product::OneTime;
    } else if (std::strcmp(product_arg, "subscription") == 0) {
        payload.product = camlidar::license::Product::Subscription;
    } else {
        std::fprintf(stderr, "error: product must be onetime or subscription\n");
        return 2;
    }
    if (!parse_device_arg(device_arg, payload.device_id.data(),
                          camlidar::license::kDeviceIdBytes)) {
        std::fprintf(stderr, "error: device must be 'none' or 32 hex chars\n");
        return 2;
    }
    if (!parse_time_arg(issued_arg, &payload.issued_unix)) {
        std::fprintf(stderr, "error: issued must be unix seconds, YYYY-MM-DD or 'now'\n");
        return 2;
    }
    if (!parse_time_arg(expiry_arg, &payload.expiry_unix)) {
        std::fprintf(stderr, "error: expiry must be unix seconds, YYYY-MM-DD, 'now' or 'none'\n");
        return 2;
    }

    const camlidar::license::PayloadBytes bytes = camlidar::license::encode_payload(payload);
    if (!write_file_bytes(out_path, bytes.data(), bytes.size())) {
        return 1;
    }
    std::printf("payload written to %s (%zu bytes)\n", out_path, bytes.size());
    return 0;
}

// One-call issue: build payload, sign, verify with the same key, print the
// buyer-facing summary. This is what tools/make-license.bat drives.
int cmd_issue(char** argv) {
    // argv: product device issued expiry pub.hex priv.hex out.license
    const char* out_path = argv[6];

    // Reuse make-payload validation by building the payload in memory.
    camlidar::license::LicensePayload payload;
    if (std::strcmp(argv[0], "onetime") == 0) {
        payload.product = camlidar::license::Product::OneTime;
    } else if (std::strcmp(argv[0], "subscription") == 0) {
        payload.product = camlidar::license::Product::Subscription;
    } else {
        std::fprintf(stderr, "error: product must be onetime or subscription\n");
        return 2;
    }
    if (!parse_device_arg(argv[1], payload.device_id.data(),
                          camlidar::license::kDeviceIdBytes)) {
        std::fprintf(stderr, "error: device must be 'none' or 32 hex chars\n");
        return 2;
    }
    if (!parse_time_arg(argv[2], &payload.issued_unix)) {
        std::fprintf(stderr, "error: issued must be unix seconds, YYYY-MM-DD or 'now'\n");
        return 2;
    }
    if (!parse_time_arg(argv[3], &payload.expiry_unix)) {
        std::fprintf(stderr, "error: expiry must be unix seconds, YYYY-MM-DD, 'now' or 'none'\n");
        return 2;
    }

    std::array<std::uint8_t, 32> pub{};
    std::array<std::uint8_t, 64> priv{};
    if (!read_hex_file(argv[4], pub.data(), pub.size())) {
        return 2;
    }
    if (!read_hex_file(argv[5], priv.data(), priv.size())) {
        return 2;
    }

    const camlidar::license::PayloadBytes bytes = camlidar::license::encode_payload(payload);
    std::array<std::uint8_t, 64> signature{};
    ed25519_sign(signature.data(), bytes.data(), bytes.size(), pub.data(), priv.data());

    camlidar::license::License license;
    license.payload = payload;
    license.signature = signature;
    const auto wire = camlidar::license::serialize_license(license);
    if (!wire.is_ok()) {
        std::fprintf(stderr, "error: serialization failed\n");
        return 1;
    }
    if (!write_file_bytes(out_path, wire.value().data(), wire.value().size())) {
        return 1;
    }

    // Self-check with the embedded-style path: verify through the same core
    // primitives the app uses (parse + ed25519_verify).
    auto reparsed = camlidar::license::parse_license(wire.value().data(), wire.value().size());
    int ok = 0;
    if (reparsed.is_ok()) {
        const std::uint8_t* payload_bytes = wire.value().data() + 8;
        ok = ed25519_verify(signature.data(), payload_bytes,
                            camlidar::license::kLicensePayloadBytes, pub.data());
    }
    if (ok != 1) {
        std::fprintf(stderr, "error: self-verify failed, license NOT written correctly\n");
        return 1;
    }

    std::printf("license written to %s (%zu bytes)\n", out_path, wire.value().size());
    std::printf("product: %s\n",
                payload.product == camlidar::license::Product::Subscription ? "subscription"
                                                                            : "onetime");
    const bool bound = payload.device_id[0] != 0 || payload.device_id[1] != 0 ||
                       payload.device_id[2] != 0 || payload.device_id[3] != 0 ||
                       payload.device_id[4] != 0 || payload.device_id[5] != 0 ||
                       payload.device_id[6] != 0 || payload.device_id[7] != 0 ||
                       payload.device_id[8] != 0 || payload.device_id[9] != 0 ||
                       payload.device_id[10] != 0 || payload.device_id[11] != 0 ||
                       payload.device_id[12] != 0 || payload.device_id[13] != 0 ||
                       payload.device_id[14] != 0 || payload.device_id[15] != 0;
    if (bound) {
        std::printf("device:  %s\n",
                    bytes_to_hex(payload.device_id.data(), camlidar::license::kDeviceIdBytes)
                        .c_str());
    } else {
        std::printf("device:  unbound\n");
    }
    std::printf("issued:  %llu\n", static_cast<unsigned long long>(payload.issued_unix));
    if (payload.expiry_unix == 0) {
        std::printf("expiry:  none\n");
    } else {
        std::printf("expiry:  %llu\n", static_cast<unsigned long long>(payload.expiry_unix));
    }
    std::printf("signature: valid\n");
    return 0;
}

int cmd_sign(char** argv) {
    // argv: payload-file pub.hex priv.hex out.license
    std::vector<std::uint8_t> payload_raw;
    if (!read_file_bytes(argv[0], payload_raw) ||
        payload_raw.size() != camlidar::license::kLicensePayloadBytes) {
        std::fprintf(stderr, "error: payload file must be exactly %zu bytes\n",
                     camlidar::license::kLicensePayloadBytes);
        return 2;
    }
    std::array<std::uint8_t, 32> pub{};
    std::array<std::uint8_t, 64> priv{};
    if (!read_hex_file(argv[1], pub.data(), pub.size())) {
        return 2;
    }
    if (!read_hex_file(argv[2], priv.data(), priv.size())) {
        return 2;
    }
    std::array<std::uint8_t, 64> signature{};
    ed25519_sign(signature.data(), payload_raw.data(), payload_raw.size(), pub.data(), priv.data());
    camlidar::license::License license;
    auto decoded = camlidar::license::decode_payload(payload_raw.data(), payload_raw.size());
    if (!decoded.is_ok()) {
        std::fprintf(stderr, "error: payload content is not a valid license payload\n");
        return 2;
    }
    license.payload = decoded.value();
    license.signature = signature;
    const auto wire = camlidar::license::serialize_license(license);
    if (!wire.is_ok()) {
        std::fprintf(stderr, "error: serialization failed\n");
        return 1;
    }
    if (!write_file_bytes(argv[3], wire.value().data(), wire.value().size())) {
        return 1;
    }
    std::printf("license written to %s (%zu bytes)\n", argv[3], wire.value().size());
    return 0;
}

int cmd_verify(char** argv) {
    // argv: license-file pub-hex-or-pub.hex
    std::vector<std::uint8_t> raw;
    if (!read_file_bytes(argv[0], raw)) {
        return 2;
    }
    auto license = camlidar::license::parse_license(raw.data(), raw.size());
    if (!license.is_ok()) {
        std::fprintf(stderr, "error: not a well-formed license file\n");
        return 2;
    }
    std::array<std::uint8_t, 32> pub{};
    if (!parse_hex_arg(argv[1], pub.data(), pub.size()) &&
        !read_hex_file(argv[1], pub.data(), pub.size())) {
        std::fprintf(stderr, "error: public key must be 64 hex chars or a hex file\n");
        return 2;
    }

    const auto wire = camlidar::license::serialize_license(license.value());
    if (!wire.is_ok()) {
        return 1;
    }
    const std::uint8_t* payload_bytes = wire.value().data() + 8;
    const int ok = ed25519_verify(payload_bytes + camlidar::license::kLicensePayloadBytes,
                                  payload_bytes, camlidar::license::kLicensePayloadBytes,
                                  pub.data());
    const camlidar::license::LicensePayload& p = license.value().payload;
    const char* product = p.product == camlidar::license::Product::Subscription ? "subscription"
                                                                               : "onetime";
    bool bound = false;
    for (std::size_t i = 0; i < camlidar::license::kDeviceIdBytes; ++i) {
        if (p.device_id[i] != 0) {
            bound = true;
            break;
        }
    }
    std::printf("product: %s\n", product);
    if (bound) {
        std::printf("device:  bound (%s)\n", bytes_to_hex(p.device_id.data(), 16).c_str());
    } else {
        std::printf("device:  unbound\n");
    }
    std::printf("issued:  %llu\n", static_cast<unsigned long long>(p.issued_unix));
    if (p.expiry_unix == 0) {
        std::printf("expiry:  none\n");
    } else {
        std::printf("expiry:  %llu\n", static_cast<unsigned long long>(p.expiry_unix));
    }
    if (ok == 1) {
        std::printf("signature: valid\n");
        return 0;
    }
    std::printf("signature: INVALID\n");
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        return usage();
    }
    const char* cmd = argv[1];
    if (std::strcmp(cmd, "gen-keypair") == 0 && argc == 4) {
        return cmd_gen_keypair(argv[2], argv[3]);
    }
    if (std::strcmp(cmd, "make-payload") == 0 && argc == 7) {
        return cmd_make_payload(argv + 2);
    }
    if (std::strcmp(cmd, "sign") == 0 && argc == 6) {
        return cmd_sign(argv + 2);
    }
    if (std::strcmp(cmd, "verify") == 0 && argc == 4) {
        return cmd_verify(argv + 2);
    }
    if (std::strcmp(cmd, "issue") == 0 && argc == 9) {
        return cmd_issue(argv + 2);
    }
    return usage();
}
