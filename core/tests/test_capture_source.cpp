// IFrameSource contract and SyntheticFrameSource tests: finite streams,
// frame geometry, deterministic pattern, codec round-trip.

#include "doctest.h"

#include <cstring>
#include <vector>

#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/SyntheticFrameSource.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace {

using camlidar::CoreError;
using camlidar::capture::DepthFrame;
using camlidar::capture::FrameRequest;
using camlidar::capture::IFrameSource;
using camlidar::capture::SyntheticFrameSource;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;

SyntheticFrameSource::Config small_config() {
    SyntheticFrameSource::Config config;
    config.width = 8;
    config.height = 6;
    config.frame_count = 3;
    config.tag = DepthSource::LidarSceneDepth;
    return config;
}

}  // namespace

TEST_CASE("synthetic source serves a finite frame stream") {
    SyntheticFrameSource source(small_config());

    CHECK(source.source_id() == 3);
    const Intrinsics intrinsics = source.intrinsics();
    CHECK(intrinsics.width == 8);
    CHECK(intrinsics.height == 6);
    CHECK(intrinsics.fx > 0.0);
    CHECK(intrinsics.cx == 4.0);

    for (int i = 0; i < 3; ++i) {
        auto frame = source.next_frame(FrameRequest::Next);
        REQUIRE(frame.is_ok());
        CHECK(frame.value().valid());
        CHECK(frame.value().header.width == 8);
        CHECK(frame.value().header.height == 6);
        CHECK(frame.value().header.source == DepthSource::LidarSceneDepth);
        CHECK(frame.value().size_pixels == 48);
    }

    auto exhausted = source.next_frame(FrameRequest::Next);
    REQUIRE_FALSE(exhausted.is_ok());

    // After exhaustion the source stays exhausted (finite by contract).
    auto again = source.next_frame(FrameRequest::Latest);
    REQUIRE_FALSE(again.is_ok());
}

TEST_CASE("synthetic pattern is deterministic and in range") {
    SyntheticFrameSource::Config config = small_config();
    config.min_depth = 0.5f;
    config.max_depth = 4.0f;
    SyntheticFrameSource a(config);
    SyntheticFrameSource b(config);

    auto fa = a.next_frame(FrameRequest::Next);
    auto fb = b.next_frame(FrameRequest::Next);
    REQUIRE(fa.is_ok());
    REQUIRE(fb.is_ok());

    const DepthFrame& va = fa.value();
    const DepthFrame& vb = fb.value();
    REQUIRE(va.size_pixels == vb.size_pixels);
    CHECK(std::memcmp(va.depth_meters, vb.depth_meters,
                      va.size_pixels * sizeof(float)) == 0);

    for (std::size_t i = 0; i < va.size_pixels; ++i) {
        const float d = va.depth_meters[i];
        CHECK(d >= config.min_depth);
        CHECK(d <= config.max_depth);
    }

    // Frames differ over time (the plane travels). The view borrows the
    // source's internal buffer, so frame 1 must be copied before frame 2
    // is fetched (borrow contract: valid until the next next_frame call).
    const std::vector<float> first(
        va.depth_meters, va.depth_meters + va.size_pixels);
    auto f2 = a.next_frame(FrameRequest::Next);
    REQUIRE(f2.is_ok());
    CHECK(std::memcmp(first.data(), f2.value().depth_meters,
                      va.size_pixels * sizeof(float)) != 0);
}

TEST_CASE("frame codec round-trips header and pixels") {
    SyntheticFrameSource source(small_config());
    auto frame = source.next_frame(FrameRequest::Next);
    REQUIRE(frame.is_ok());

    auto encoded = camlidar::capture::encode_frame_bytes(frame.value());
    REQUIRE(encoded.is_ok());
    CHECK(encoded.value().size() ==
          camlidar::capture::kFrameHeaderBytes + 48 * sizeof(float));
    CHECK(camlidar::capture::kFrameHeaderBytes == 128);
    CHECK(encoded.value()[0] == 'C');
    CHECK(encoded.value()[1] == 'D');
    CHECK(encoded.value()[2] == 'F');
    CHECK(encoded.value()[3] == '2');

    auto header = camlidar::capture::peek_frame_header(encoded.value().data(),
                                                       encoded.value().size());
    REQUIRE(header.is_ok());
    CHECK(header.value().width == 8);
    CHECK(header.value().height == 6);
    CHECK(header.value().source == DepthSource::LidarSceneDepth);
    // Intrinsics and pose travel with the frame (self-contained stream).
    CHECK(header.value().intrinsics.fx == source.intrinsics().fx);
    CHECK(header.value().intrinsics.cx == source.intrinsics().cx);
    CHECK(header.value().camera_pose.rotation.matrix().isIdentity(1e-12));
    CHECK(header.value().camera_pose.translation.isZero());

    // Pixels follow the header as float32 LE.
    const float* pixels = frame.value().depth_meters;
    for (std::size_t i = 0; i < 48; ++i) {
        float decoded = 0.0f;
        std::memcpy(&decoded, encoded.value().data() +
                                  camlidar::capture::kFrameHeaderBytes + i * 4,
                    sizeof(float));
        CHECK(decoded == pixels[i]);
    }
}

TEST_CASE("frame codec rejects malformed views and buffers") {
    DepthFrame broken;
    broken.header.width = 4;
    broken.header.height = 4;
    broken.size_pixels = 16;
    // depth_meters is null.
    auto r1 = camlidar::capture::encode_frame_bytes(broken);
    REQUIRE_FALSE(r1.is_ok());
    CHECK(r1.error().code == CoreError::InvalidArgument);

    SyntheticFrameSource source(small_config());
    auto frame = source.next_frame(FrameRequest::Next);
    REQUIRE(frame.is_ok());

    std::vector<std::uint8_t> tiny(8);
    auto r2 = camlidar::capture::encode_frame_bytes(
        frame.value(), tiny.data(), tiny.size());
    REQUIRE_FALSE(r2.is_ok());
    CHECK(r2.error().code == CoreError::InvalidArgument);

    auto r3 = camlidar::capture::peek_frame_header(tiny.data(), tiny.size());
    REQUIRE_FALSE(r3.is_ok());
    CHECK(r3.error().code == CoreError::InvalidArgument);
}

TEST_CASE("IFrameSource virtual dispatch reaches the synthetic implementation") {
    SyntheticFrameSource::Config config = small_config();
    config.frame_count = 1;
    SyntheticFrameSource impl(config);
    IFrameSource& source = impl;

    auto frame = source.next_frame(FrameRequest::Latest);
    REQUIRE(frame.is_ok());
    CHECK(frame.value().valid());
    CHECK(impl.frames_served() == 1);
}
