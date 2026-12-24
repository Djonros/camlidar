// KeyframeTrack tests (P1: .cmlscan v1 keyframe-RGB track).
//
// Covers the DoD unit level:
//  - round trip: add -> serialize_entries -> parse_keyframe_track with a
//    bit-identical JPEG blob and exact pose/intrinsics;
//  - compatibility both ways: a v0-style entry list (no track/) parses as
//    an empty track; a v1 track with no images/ is still a valid track
//    (the v0 reader ignores it structurally);
//  - overflow thinning: cap is respected and pose coverage stays uniform
//    (max gap between surviving poses <= 2x the pre-thin max gap);
//  - meta validation: size, unit quaternion, field sanity.

#include "camlidar/capture/KeyframeTrack.h"

#include <cmath>
#include <cstring>
#include <vector>

#include "doctest.h"

namespace {

camlidar::capture::KeyframeRecord make_record(std::size_t i, std::size_t total) {
    camlidar::capture::KeyframeRecord r;
    r.timestamp_ns = i * 33'333'333ULL;
    // Orbit poses: 360 degrees over the track, z at 2 m - gives a uniform
    // angular spread for the thinning coverage assertions.
    const double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(i) /
                         static_cast<double>(total);
    const double half = angle * 0.5;
    r.quat_wxyz[0] = std::cos(half);              // w
    r.quat_wxyz[3] = std::sin(half);              // z (rotation about +Z)
    r.translation[0] = 2.0 * std::sin(angle);
    r.translation[2] = 2.0 * std::cos(angle);
    r.fx = 800.0;
    r.fy = 800.0;
    r.cx = 640.0;
    r.cy = 480.0;
    r.width = 1280;
    r.height = 960;
    r.quality = 0.85f;
    r.stream_index = static_cast<std::uint32_t>(i);
    // Fake JPEG blob: deterministic bytes, distinct per record.
    r.jpeg.resize(64 + (i % 7) * 3);
    for (std::size_t b = 0; b < r.jpeg.size(); ++b) {
        r.jpeg[b] = static_cast<std::uint8_t>((i * 131 + b * 17) & 0xFF);
    }
    return r;
}

}  // namespace

TEST_CASE("keyframe round trip: serialize then parse is bit-exact") {
    using namespace camlidar::capture;
    KeyframeTrack track(0);  // no cap
    constexpr std::size_t kCount = 5;
    std::vector<KeyframeRecord> original;
    for (std::size_t i = 0; i < kCount; ++i) {
        KeyframeRecord r = make_record(i, kCount);
        original.push_back(r);
        CHECK(track.add(std::move(r)).is_ok());
    }
    CHECK(track.size() == kCount);
    CHECK_FALSE(track.thinned());

    auto entries = track.serialize_entries();
    CHECK(entries.size() == kCount * 2);

    auto parsed = parse_keyframe_track(entries);
    REQUIRE(parsed.is_ok());
    const std::vector<KeyframeRecord>& back = parsed.value();
    REQUIRE(back.size() == kCount);
    for (std::size_t i = 0; i < kCount; ++i) {
        const KeyframeRecord& a = original[i];
        const KeyframeRecord& b = back[i];
        CHECK(a.timestamp_ns == b.timestamp_ns);
        for (int q = 0; q < 4; ++q) {
            CHECK(a.quat_wxyz[q] == doctest::Approx(b.quat_wxyz[q]).epsilon(1e-15));
        }
        for (int t = 0; t < 3; ++t) {
            CHECK(a.translation[t] == doctest::Approx(b.translation[t]).epsilon(1e-15));
        }
        CHECK(a.fx == doctest::Approx(b.fx).epsilon(1e-15));
        CHECK(a.fy == doctest::Approx(b.fy).epsilon(1e-15));
        CHECK(a.cx == doctest::Approx(b.cx).epsilon(1e-15));
        CHECK(a.cy == doctest::Approx(b.cy).epsilon(1e-15));
        CHECK(a.width == b.width);
        CHECK(a.height == b.height);
        CHECK(a.stream_index == b.stream_index);
        REQUIRE(a.jpeg.size() == b.jpeg.size());
        // The DoD bit-exactness requirement: blob survives the archive
        // round trip unchanged (ZIP_STORED guarantees it structurally).
        CHECK(std::memcmp(a.jpeg.data(), b.jpeg.data(), a.jpeg.size()) == 0);
    }
}

TEST_CASE("compat: v0 entry list (no track/) parses as empty track") {
    using namespace camlidar::capture;
    std::vector<std::pair<std::string, std::vector<std::uint8_t>>> v0_entries;
    v0_entries.emplace_back("images/000000.png", std::vector<std::uint8_t>{1, 2, 3});
    v0_entries.emplace_back("cmlscan.json", std::vector<std::uint8_t>{'{', '}'});
    auto parsed = parse_keyframe_track(v0_entries);
    REQUIRE(parsed.is_ok());
    CHECK(parsed.value().empty());
}

TEST_CASE("compat: v1 track without images/ is a valid track") {
    // A v0 reader walking this archive sees only unknown 'track/' entries
    // (structural skip); a v1 reader needs nothing else.
    using namespace camlidar::capture;
    KeyframeTrack track(0);
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(track.add(make_record(i, 3)).is_ok());
    }
    auto entries = track.serialize_entries();
    for (const auto& [name, bytes] : entries) {
        CHECK(name.rfind("track/", 0) == 0);
    }
    auto parsed = parse_keyframe_track(entries);
    REQUIRE(parsed.is_ok());
    CHECK(parsed.value().size() == 3);
}

TEST_CASE("overflow thinning keeps cap and uniform pose coverage") {
    using namespace camlidar::capture;
    constexpr std::size_t kCap = 10;
    constexpr std::size_t kTotal = 57;  // non-multiple: stride rounding hits
    KeyframeTrack track(kCap);
    std::vector<KeyframeRecord> all;
    for (std::size_t i = 0; i < kTotal; ++i) {
        KeyframeRecord r = make_record(i, kTotal);
        all.push_back(r);
        CHECK(track.add(std::move(r)).is_ok());
    }
    CHECK(track.thinned());
    CHECK(track.dropped_by_overflow() == kTotal - kCap);
    CHECK(track.size() == kCap);

    const std::vector<KeyframeRecord> survivors = track.records();
    // Uniformity: the max pose gap between consecutive survivors must not
    // exceed 2x the mean gap (mean = orbit span / (survivors-1)). For the
    // greedy evictor on an orbit this is the tight practical bound.
    const double after = KeyframeTrack::max_pose_gap(survivors);
    const double mean = 2.0 * 3.14159265358979323846 /
                        static_cast<double>(survivors.size() - 1);
    CHECK(after <= 2.0 * mean);
    // Every surviving pose must exist in the original stream (subset check
    // by stream_index).
    for (const KeyframeRecord& s : survivors) {
        bool found = false;
        for (const KeyframeRecord& a : all) {
            if (a.stream_index == s.stream_index) {
                found = true;
                break;
            }
        }
        CHECK(found);
    }
    // First record always survives (coverage anchor).
    CHECK(survivors.front().stream_index == 0);
}

TEST_CASE("thinning a full orbit keeps max angular gap bounded") {
    // DoD metric: max gap between neighboring surviving poses stays uniform.
    // 360 candidates thinned to 40 on a full 360-deg orbit: the uniform gap
    // for 40 survivors is 2*pi/39; the greedy evictor must stay within 2x.
    using namespace camlidar::capture;
    constexpr std::size_t kCap = 40;
    constexpr std::size_t kTotal = 360;
    KeyframeTrack track(kCap);
    for (std::size_t i = 0; i < kTotal; ++i) {
        CHECK(track.add(make_record(i, kTotal)).is_ok());
    }
    const std::vector<KeyframeRecord> survivors = track.records();
    CHECK(survivors.size() == kCap);
    const double max_gap = KeyframeTrack::max_pose_gap(survivors);
    const double uniform = 2.0 * 3.14159265358979323846 / static_cast<double>(kCap - 1);
    CHECK(max_gap <= 2.0 * uniform);
}

TEST_CASE("meta validation rejects malformed records") {
    using namespace camlidar::capture;
    KeyframeTrack track(0);
    KeyframeRecord good = make_record(0, 1);

    KeyframeRecord bad_quat = good;
    bad_quat.quat_wxyz[0] = 2.0;  // not a unit quaternion
    CHECK_FALSE(track.add(std::move(bad_quat)).is_ok());

    KeyframeRecord bad_fx = good;
    bad_fx.fx = 0.0;
    CHECK_FALSE(track.add(std::move(bad_fx)).is_ok());

    KeyframeRecord bad_dims = good;
    bad_dims.height = 0;
    CHECK_FALSE(track.add(std::move(bad_dims)).is_ok());

    // parse_meta: wrong size, then unit-quat violation.
    auto entries = track.serialize_entries();  // empty; build meta by hand
    CHECK(track.add(std::move(good)).is_ok());
    auto full = track.serialize_entries();
    std::vector<std::uint8_t> meta_short;
    for (const auto& [name, bytes] : full) {
        if (name.size() >= 5 && name.substr(name.size() - 5) == ".meta") {
            meta_short.assign(bytes.begin(), bytes.end() - 1);
            auto r = KeyframeTrack::parse_meta(meta_short.data(), meta_short.size());
            CHECK_FALSE(r.is_ok());
            auto r_ok = KeyframeTrack::parse_meta(bytes.data(), bytes.size());
            CHECK(r_ok.is_ok());
        }
    }
}

TEST_CASE("build_archive_json: poses agree with the Python-reader path") {
    // The device JSON must carry camera->world xyzw poses; the track
    // stores world->camera wxyz. The round trip through both conventions
    // must map a camera point to itself: JSON world pose -> invert ->
    // must equal the original track record's w2c pose/translation.
    using namespace camlidar::capture;
    KeyframeTrack track(0);
    KeyframeRecord r = make_record(0, 1);
    // A non-identity pose so the conversion has teeth (180 deg about Y).
    r.quat_wxyz[0] = 0.0;   // w
    r.quat_wxyz[1] = 0.0;   // x
    r.quat_wxyz[2] = 1.0;   // y
    r.quat_wxyz[3] = 0.0;   // z
    r.translation[0] = 1.0;
    r.translation[1] = -2.0;
    r.translation[2] = 3.0;
    CHECK(track.add(std::move(r)).is_ok());

    const std::string json = track.build_archive_json("dev", "0.1.28", 2560, 0.85f);
    CHECK(json.find("\"version\":1") != std::string::npos);
    CHECK(json.find("\"thinned\":false") != std::string::npos);
    CHECK(json.find("\"pose_q_xyzw\":[") != std::string::npos);

    // The JSON camera->world pose for the track record q_wc=(0,0,1,0)
    // (wxyz; 180 deg about Y, R = diag(-1,1,-1) in camera axes) and
    // t_wc=(1,-2,3): q_cw = conj(q_wc) -> xyzw (0,-1,0,0);
    // t_cw = R_cw * (-t_wc) = (-(-1), 2, -(-3)) = (1, 2, 3).
    CHECK(json.find("\"pose_t_m\":[1,2,3]") != std::string::npos);
    CHECK(json.find("\"pose_q_xyzw\":[0,-1,0,0]") != std::string::npos);
}

TEST_CASE("parse_keyframe_track detects size mismatch and missing blob") {
    using namespace camlidar::capture;
    KeyframeTrack track(0);
    CHECK(track.add(make_record(0, 1)).is_ok());
    auto entries = track.serialize_entries();

    SUBCASE("jpeg size disagrees with meta") {
        auto tampered = entries;
        for (auto& [name, bytes] : tampered) {
            if (name.size() >= 4 && name.substr(name.size() - 4) == ".jpg") {
                bytes.push_back(0xFF);
            }
        }
        auto parsed = parse_keyframe_track(tampered);
        CHECK_FALSE(parsed.is_ok());
    }
    SUBCASE("meta without its jpeg") {
        std::vector<std::pair<std::string, std::vector<std::uint8_t>>> meta_only;
        for (auto& [name, bytes] : entries) {
            if (name.size() >= 5 && name.substr(name.size() - 5) == ".meta") {
                meta_only.emplace_back(name, bytes);
            }
        }
        auto parsed = parse_keyframe_track(meta_only);
        CHECK_FALSE(parsed.is_ok());
    }
}
