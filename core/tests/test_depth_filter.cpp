// DepthFilterStage increment tests (F2.8): CDF3 codec, each filter in
// isolation on synthetic frames, kernels against the CpuBackend contract,
// pause/resume bit-exactness and FusionStage composition.

#include "doctest.h"

#include <cstring>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "camlidar/capture/DepthFilterStage.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/compute/CpuBackend.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/pipeline/PipelineRunner.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::capture::Cdf3Header;
using camlidar::capture::DepthFilterConfig;
using camlidar::capture::DepthFilterStage;
using camlidar::capture::DepthFrame;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::capture::TrackingState;
using camlidar::compute::BufferDesc;
using camlidar::compute::CpuBackend;
using camlidar::compute::KernelLaunch;
using camlidar::compute::ScalarValue;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Pose;
using camlidar::pipeline::ChunkView;
using camlidar::pipeline::PipelineRunConfig;
using camlidar::pipeline::PipelineRunner;
using camlidar::pipeline::StageStatus;

constexpr std::uint64_t kFrameNs = 33333333;  // ~30 fps

std::string filter_checkpoint_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_depth_filter_test.ckpt";
#else
    return std::string("/tmp/camlidar_depth_filter_test.ckpt");
#endif
}

// Flat-scene frame factory: width*height depth values, identity rotation,
// optional camera translation, pinhole fx=fy=w, principal point centred.
DepthFrame make_frame(std::uint32_t width, std::uint32_t height,
                      const std::vector<float>& depth, std::uint64_t timestamp_ns,
                      Eigen::Vector3d translation = Eigen::Vector3d::Zero()) {
    DepthFrame frame;
    frame.header.width = width;
    frame.header.height = height;
    frame.header.depth_scale = 1.0f;
    frame.header.timestamp_ns = timestamp_ns;
    frame.header.source = DepthSource::LidarSceneDepth;
    frame.header.intrinsics = Intrinsics{static_cast<double>(width),
                                         static_cast<double>(width),
                                         static_cast<double>(width) * 0.5,
                                         static_cast<double>(height) * 0.5, width, height};
    frame.header.camera_pose = Pose{Eigen::Quaterniond::Identity(), translation};
    frame.depth_meters = depth.data();
    frame.size_pixels = depth.size();
    return frame;
}

std::vector<std::uint8_t> encode3(const DepthFrame& frame, const std::uint8_t* confidence,
                                  TrackingState tracking) {
    auto bytes = camlidar::capture::encode_cdf3_bytes(frame, confidence, tracking);
    REQUIRE(bytes.is_ok());
    return bytes.value();
}

void feed(DepthFilterStage& stage, const std::vector<std::uint8_t>& bytes) {
    auto status = stage.process_chunk(
        ChunkView{reinterpret_cast<const std::byte*>(bytes.data()), bytes.size(), 0, 1});
    REQUIRE(status.is_ok());
}

// Decodes the accumulated CDF2 output into per-frame depth planes.
std::vector<std::vector<float>> decode_output(const std::vector<std::uint8_t>& bytes,
                                              std::uint32_t width, std::uint32_t height) {
    const std::size_t frame_size =
        camlidar::capture::kFrameHeaderBytes + static_cast<std::size_t>(width) * height * sizeof(float);
    REQUIRE(bytes.size() % frame_size == 0);
    std::vector<std::vector<float>> planes;
    for (std::size_t off = 0; off < bytes.size(); off += frame_size) {
        REQUIRE(std::memcmp(bytes.data() + off, "CDF2", 4) == 0);
        std::vector<float> plane(static_cast<std::size_t>(width) * height);
        std::memcpy(plane.data(), bytes.data() + off + camlidar::capture::kFrameHeaderBytes,
                    plane.size() * sizeof(float));
        planes.push_back(std::move(plane));
    }
    return planes;
}

std::size_t count_nan(const std::vector<float>& plane) {
    std::size_t n = 0;
    for (const float v : plane) {
        if (!std::isfinite(v)) {
            ++n;
        }
    }
    return n;
}

ScalarValue f32_scalar(float v) {
    ScalarValue s{};
    s.type = ScalarValue::Type::F32;
    s.as.f32 = v;
    return s;
}

ScalarValue u32_scalar(std::uint32_t v) {
    ScalarValue s{};
    s.type = ScalarValue::Type::U32;
    s.as.u32 = v;
    return s;
}

}  // namespace

TEST_CASE("cdf3 codec: encode/peek roundtrip with and without confidence") {
    std::vector<float> depth(12, 1.0f);
    const auto frame = make_frame(4, 3, depth, 42);

    std::vector<std::uint8_t> conf(12, 200);
    auto with_conf = encode3(frame, conf.data(), TrackingState::Limited);
    CHECK(with_conf.size() == camlidar::capture::cdf3_bytes_size(4, 3, true));
    auto header = camlidar::capture::peek_cdf3_header(with_conf.data(), with_conf.size());
    REQUIRE(header.is_ok());
    CHECK(header.value().has_confidence);
    CHECK(header.value().tracking == TrackingState::Limited);
    CHECK(header.value().header.width == 4);
    CHECK(header.value().header.height == 3);
    CHECK(header.value().header.timestamp_ns == 42);
    CHECK(header.value().header.intrinsics.fx == doctest::Approx(4.0));

    auto no_conf = encode3(frame, nullptr, TrackingState::Normal);
    CHECK(no_conf.size() == camlidar::capture::cdf3_bytes_size(4, 3, false));
    auto header2 = camlidar::capture::peek_cdf3_header(no_conf.data(), no_conf.size());
    REQUIRE(header2.is_ok());
    CHECK_FALSE(header2.value().has_confidence);
    CHECK(header2.value().tracking == TrackingState::Normal);

    // CDF2 magic must be rejected by the CDF3 sniffer.
    auto cdf2 = camlidar::capture::encode_frame_bytes(frame);
    REQUIRE(cdf2.is_ok());
    auto bad = camlidar::capture::peek_cdf3_header(cdf2.value().data(), cdf2.value().size());
    REQUIRE_FALSE(bad.is_ok());
    CHECK(bad.error().code == CoreError::InvalidArgument);
}

TEST_CASE("range gate drops out-of-window pixels and keeps the object") {
    // Left half: background at 0.05 m (below min 0.2), right half: object at 1.0 m.
    std::vector<float> depth(12);
    for (std::uint32_t y = 0; y < 3; ++y) {
        for (std::uint32_t x = 0; x < 4; ++x) {
            depth[y * 4 + x] = x < 2 ? 0.05f : 1.0f;
        }
    }
    const auto frame = make_frame(4, 3, depth, kFrameNs);

    DepthFilterConfig config;
    config.flying_pixel_enabled = false;  // isolate the range gate
    DepthFilterStage stage(config);
    feed(stage, encode3(frame, nullptr, TrackingState::Normal));

    CHECK(stage.frames_in() == 1);
    CHECK(stage.frames_out() == 1);
    CHECK(stage.frames_gated() == 0);
    const auto planes = decode_output(stage.filtered_bytes(), 4, 3);
    REQUIRE(planes.size() == 1);
    for (std::uint32_t y = 0; y < 3; ++y) {
        for (std::uint32_t x = 0; x < 4; ++x) {
            const float v = planes[0][y * 4 + x];
            if (x < 2) {
                CHECK_MESSAGE(std::isnan(v), "background pixel ", x, ",", y, " must be NaN");
            } else {
                CHECK_MESSAGE(v == 1.0f, "object pixel ", x, ",", y, " must survive");
            }
        }
    }

    // Gate disabled: both bands pass through.
    DepthFilterConfig off = config;
    off.range_gate_enabled = false;
    DepthFilterStage permissive(off);
    feed(permissive, encode3(frame, nullptr, TrackingState::Normal));
    const auto planes2 = decode_output(permissive.filtered_bytes(), 4, 3);
    REQUIRE(planes2.size() == 1);
    CHECK(count_nan(planes2[0]) == 0);
}

TEST_CASE("confidence gate drops low-confidence pixels") {
    std::vector<float> depth(12, 1.0f);
    std::vector<std::uint8_t> conf(12);
    for (std::size_t i = 0; i < conf.size(); ++i) {
        conf[i] = (i % 2 == 0) ? 200 : 10;
    }
    const auto frame = make_frame(4, 3, depth, kFrameNs);

    DepthFilterStage stage(DepthFilterConfig{});
    feed(stage, encode3(frame, conf.data(), TrackingState::Normal));
    const auto planes = decode_output(stage.filtered_bytes(), 4, 3);
    REQUIRE(planes.size() == 1);
    for (std::size_t i = 0; i < planes[0].size(); ++i) {
        if (i % 2 == 0) {
            CHECK(planes[0][i] == 1.0f);
        } else {
            CHECK(std::isnan(planes[0][i]));
        }
    }

    // Frames without a confidence plane pass the gate untouched.
    DepthFilterStage no_plane(DepthFilterConfig{});
    feed(no_plane, encode3(frame, nullptr, TrackingState::Normal));
    const auto planes2 = decode_output(no_plane.filtered_bytes(), 4, 3);
    REQUIRE(planes2.size() == 1);
    CHECK(count_nan(planes2[0]) == 0);
}

TEST_CASE("flying pixel guard removes a single spike and its neighbours") {
    // 4x3 plane at 1.0 m with one spike (1.3 m) at (1,1). Spike and its four
    // 4-neighbours sit on the |0.3 m| step -> dropped; corners stay.
    std::vector<float> depth(12, 1.0f);
    depth[1 * 4 + 1] = 1.3f;
    const auto frame = make_frame(4, 3, depth, kFrameNs);

    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    DepthFilterStage stage(config);
    feed(stage, encode3(frame, nullptr, TrackingState::Normal));
    const auto planes = decode_output(stage.filtered_bytes(), 4, 3);
    REQUIRE(planes.size() == 1);
    CHECK(count_nan(planes[0]) == 5);
    CHECK(std::isnan(planes[0][1 * 4 + 1]));  // the spike
    CHECK(std::isnan(planes[0][0 * 4 + 1]));  // up
    CHECK(std::isnan(planes[0][2 * 4 + 1]));  // down
    CHECK(std::isnan(planes[0][1 * 4 + 0]));  // left
    CHECK(std::isnan(planes[0][1 * 4 + 2]));  // right
    CHECK(planes[0][0] == 1.0f);              // far corner survives
    CHECK(planes[0][11] == 1.0f);

    // Guard disabled: the flat plane keeps every pixel including the spike.
    DepthFilterConfig off = config;
    off.flying_pixel_enabled = false;
    DepthFilterStage permissive(off);
    feed(permissive, encode3(frame, nullptr, TrackingState::Normal));
    const auto planes2 = decode_output(permissive.filtered_bytes(), 4, 3);
    REQUIRE(planes2.size() == 1);
    CHECK(count_nan(planes2[0]) == 0);
    CHECK(planes2[0][1 * 4 + 1] == 1.3f);
}

TEST_CASE("temporal median removes a one-frame flicker") {
    // Flat plane; pixel (1,1) spikes to 1.3 m on frame 2 only (inside the
    // range gate, so only the flying-pixel guard reacts). Frame 3's median
    // over the three raw planes restores 1.0 m.
    const std::uint32_t w = 4, h = 3;
    const std::size_t spike = 1 * w + 1;

    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    config.temporal_median_enabled = true;
    DepthFilterStage stage(config);

    std::vector<float> d1(w * h, 1.0f);
    feed(stage, encode3(make_frame(w, h, d1, 0 * kFrameNs), nullptr, TrackingState::Normal));
    std::vector<float> d2(w * h, 1.0f);
    d2[spike] = 1.3f;
    feed(stage, encode3(make_frame(w, h, d2, 1 * kFrameNs), nullptr, TrackingState::Normal));
    std::vector<float> d3(w * h, 1.0f);
    feed(stage, encode3(make_frame(w, h, d3, 2 * kFrameNs), nullptr, TrackingState::Normal));

    CHECK(stage.frames_out() == 3);
    const auto planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 3);
    // Frame 1: full window not yet available.
    CHECK(count_nan(planes[0]) == 0);
    // Frame 2: unmedianed spike, removed by the flying-pixel guard (5 pixels).
    CHECK(count_nan(planes[1]) == 5);
    // Frame 3: median over raw history removes the flicker completely.
    CHECK(count_nan(planes[2]) == 0);
    CHECK(planes[2][spike] == 1.0f);
}

TEST_CASE("temporal median bypasses under fast camera motion") {
    // Same flicker scenario, but the camera moves 1.5 m/s (above
    // temporal_max_speed_mps): the median must not fire, so the frame-3
    // spike stays raw (and the flying-pixel guard NaNs it) instead of
    // being medianed to 1.0.
    const std::uint32_t w = 4, h = 3;
    const std::size_t spike = 1 * w + 1;

    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    config.temporal_median_enabled = true;
    config.temporal_max_speed_mps = 0.5f;
    config.frame_gate_enabled = false;  // isolate the median bypass
    DepthFilterStage stage(config);

    std::vector<float> d1(w * h, 1.0f);
    feed(stage, encode3(make_frame(w, h, d1, 0 * kFrameNs, Eigen::Vector3d(0, 0, 0)), nullptr,
                        TrackingState::Normal));
    std::vector<float> d2(w * h, 1.0f);
    feed(stage, encode3(make_frame(w, h, d2, 1 * kFrameNs, Eigen::Vector3d(0.05, 0, 0)), nullptr,
                        TrackingState::Normal));
    std::vector<float> d3(w * h, 1.0f);
    d3[spike] = 3.0f;
    feed(stage, encode3(make_frame(w, h, d3, 2 * kFrameNs, Eigen::Vector3d(0.10, 0, 0)), nullptr,
                        TrackingState::Normal));

    const auto planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 3);
    CHECK(std::isnan(planes[2][spike]));  // raw spike, not medianed to 1.0
}

TEST_CASE("temporal median never mixes depth from different viewpoints") {
    // Keyframe stream of a slow handheld scan: 1 cm (or 1 deg) per frame at
    // 0.1 m/s, well below temporal_max_speed_mps. The depth ramps with the
    // motion, so a per-pixel median would return the PREVIOUS frame's depth
    // under the current pose.
    const std::uint32_t w = 4, h = 3;
    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    config.temporal_median_enabled = true;
    for (const bool rotate : {false, true}) {
        DepthFilterStage stage(config);
        for (int i = 0; i < 4; ++i) {
            const std::vector<float> depth(w * h, 1.0f - 0.01f * static_cast<float>(i));
            DepthFrame frame = make_frame(w, h, depth, i * 3 * kFrameNs,
                                          Eigen::Vector3d(0, 0, rotate ? 0.0 : 0.01 * i));
            if (rotate) {
                frame.header.camera_pose.rotation = Eigen::Quaterniond(
                    Eigen::AngleAxisd(0.0175 * i, Eigen::Vector3d::UnitY()));
            }
            feed(stage, encode3(frame, nullptr, TrackingState::Normal));
        }
        const auto planes = decode_output(stage.filtered_bytes(), w, h);
        REQUIRE(planes.size() == 4);
        for (int i = 0; i < 4; ++i) {
            CHECK(planes[i][5] == 1.0f - 0.01f * static_cast<float>(i));
        }
    }
}

TEST_CASE("frame gate drops non-normal tracking and fast-motion frames") {
    const std::uint32_t w = 4, h = 3;
    std::vector<float> depth(w * h, 1.0f);

    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    DepthFilterStage stage(config);

    // Frame 1: normal, slow -> out.
    feed(stage, encode3(make_frame(w, h, depth, 0 * kFrameNs, Eigen::Vector3d(0, 0, 0)), nullptr,
                        TrackingState::Normal));
    // Frame 2: tracking paused -> gated.
    feed(stage, encode3(make_frame(w, h, depth, 1 * kFrameNs, Eigen::Vector3d(0, 0, 0)), nullptr,
                        TrackingState::Paused));
    // Frame 3: 10 m jump in one frame (~300 m/s) -> gated.
    feed(stage, encode3(make_frame(w, h, depth, 2 * kFrameNs, Eigen::Vector3d(10, 0, 0)), nullptr,
                        TrackingState::Normal));
    // Frame 4: motion settled (~1.5 m/s) -> out.
    feed(stage, encode3(make_frame(w, h, depth, 3 * kFrameNs, Eigen::Vector3d(10.05, 0, 0)),
                        nullptr, TrackingState::Normal));

    CHECK(stage.frames_in() == 4);
    CHECK(stage.frames_gated() == 2);
    CHECK(stage.frames_out() == 2);
    const auto planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 2);
}

TEST_CASE("set_max_dist applies from the next frame; invalid values rejected") {
    const std::uint32_t w = 4, h = 3;
    std::vector<float> depth(w * h, 1.2f);
    const auto frame = make_frame(w, h, depth, kFrameNs);

    DepthFilterConfig config;
    config.confidence_gate_enabled = false;
    config.flying_pixel_enabled = false;
    DepthFilterStage stage(config);

    feed(stage, encode3(frame, nullptr, TrackingState::Normal));
    auto planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 1);
    CHECK(count_nan(planes[0]) == 0);  // 1.2 m inside [0.2, 1.5]

    REQUIRE(stage.set_max_dist(1.0).is_ok());
    feed(stage, encode3(make_frame(w, h, depth, 2 * kFrameNs), nullptr, TrackingState::Normal));
    planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 2);
    CHECK(count_nan(planes[1]) == 12);  // 1.2 m above the new max

    CHECK_FALSE(stage.set_max_dist(-1.0).is_ok());
    CHECK_FALSE(stage.set_max_dist(std::numeric_limits<double>::quiet_NaN()).is_ok());
    CHECK_FALSE(stage.set_max_dist(std::numeric_limits<double>::infinity()).is_ok());
    CHECK_FALSE(stage.set_max_dist(0.1).is_ok());  // <= min_dist (0.2)
    // A rejected setter leaves the previous value in force.
    feed(stage, encode3(make_frame(w, h, depth, 3 * kFrameNs), nullptr, TrackingState::Normal));
    planes = decode_output(stage.filtered_bytes(), w, h);
    REQUIRE(planes.size() == 3);
    CHECK(count_nan(planes[2]) == 12);
}

TEST_CASE("pause/resume reproduces the uninterrupted filtered stream") {
    const std::uint32_t w = 4, h = 3;
    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < 3; ++i) {
        std::vector<float> depth(w * h, 1.0f);
        depth[i + 1] = 1.2f;  // a mild bump per frame
        auto bytes = encode3(make_frame(w, h, depth, i * kFrameNs), nullptr, TrackingState::Normal);
        stream.insert(stream.end(), bytes.begin(), bytes.end());
    }

    DepthFilterStage reference(DepthFilterConfig{});
    feed(reference, stream);
    REQUIRE(reference.frames_out() == 3);

    DepthFilterStage split(DepthFilterConfig{});
    PipelineRunner split_runner(split);
    PipelineRunConfig pause_config;
    pause_config.chunk_size_bytes = camlidar::capture::cdf3_bytes_size(w, h, false);
    pause_config.pause_after_chunks = 1;
    auto paused = split_runner.run(stream.data(), stream.size(), pause_config,
                                   filter_checkpoint_path().c_str());
    REQUIRE(paused.is_ok());
    CHECK(paused.value().final_status == StageStatus::Paused);
    CHECK(split.frames_out() == 1);

    DepthFilterStage resumed_stage(DepthFilterConfig{});
    PipelineRunner resumed_runner(resumed_stage);
    auto resumed = resumed_runner.resume(stream.data(), stream.size(),
                                         PipelineRunConfig{pause_config.chunk_size_bytes, 0},
                                         filter_checkpoint_path().c_str());
    REQUIRE_MESSAGE(resumed.is_ok(), "resume error code: ", static_cast<int>(resumed.error().code),
                    " native: ", resumed.error().native);
    CHECK(resumed.value().final_status == StageStatus::Completed);
    CHECK(resumed_stage.frames_in() == reference.frames_in());
    CHECK(resumed_stage.frames_out() == reference.frames_out());
    CHECK(resumed_stage.frames_gated() == reference.frames_gated());
    REQUIRE(resumed_stage.filtered_bytes().size() == reference.filtered_bytes().size());
    CHECK(std::memcmp(resumed_stage.filtered_bytes().data(), reference.filtered_bytes().data(),
                      reference.filtered_bytes().size()) == 0);
}

TEST_CASE("frame-straddling chunks equal the aligned run") {
    const std::uint32_t w = 4, h = 3;
    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < 2; ++i) {
        std::vector<float> depth(w * h, 1.0f);
        auto bytes = encode3(make_frame(w, h, depth, i * kFrameNs), nullptr, TrackingState::Normal);
        stream.insert(stream.end(), bytes.begin(), bytes.end());
    }

    DepthFilterStage aligned(DepthFilterConfig{});
    feed(aligned, stream);

    DepthFilterStage split(DepthFilterConfig{});
    PipelineRunner runner(split);
    PipelineRunConfig config;
    config.chunk_size_bytes = 37;  // deliberately odd
    auto run = runner.run(stream.data(), stream.size(), config, filter_checkpoint_path().c_str());
    REQUIRE(run.is_ok());
    CHECK(run.value().final_status == StageStatus::Completed);

    CHECK(split.frames_out() == aligned.frames_out());
    REQUIRE(split.filtered_bytes().size() == aligned.filtered_bytes().size());
    CHECK(std::memcmp(split.filtered_bytes().data(), aligned.filtered_bytes().data(),
                      aligned.filtered_bytes().size()) == 0);
}

TEST_CASE("non-CDF3 input is rejected") {
    std::vector<std::uint8_t> garbage(256, std::uint8_t{0xAB});
    DepthFilterStage stage(DepthFilterConfig{});
    auto status = stage.process_chunk(
        ChunkView{reinterpret_cast<const std::byte*>(garbage.data()), garbage.size(), 0, 1});
    REQUIRE_FALSE(status.is_ok());
    CHECK(status.error().code == CoreError::InvalidArgument);
}

TEST_CASE("filtered output composes with FusionStage") {
    // The stage emits canonical CDF2; the fusion stage must consume it and
    // unproject exactly the kept pixels.
    std::vector<float> depth(12);
    for (std::uint32_t y = 0; y < 3; ++y) {
        for (std::uint32_t x = 0; x < 4; ++x) {
            depth[y * 4 + x] = x < 2 ? 3.0f : 1.0f;  // bg out of range, object in
        }
    }
    DepthFilterConfig config;
    config.flying_pixel_enabled = false;
    DepthFilterStage filter(config);
    feed(filter, encode3(make_frame(4, 3, depth, kFrameNs), nullptr, TrackingState::Normal));
    REQUIRE(filter.frames_out() == 1);
    CHECK(count_nan(decode_output(filter.filtered_bytes(), 4, 3)[0]) == 6);

    FusionStage fusion(FusionOptions{});
    auto status = fusion.process_chunk(ChunkView{
        reinterpret_cast<const std::byte*>(filter.filtered_bytes().data()),
        filter.filtered_bytes().size(), 0, 1});
    REQUIRE(status.is_ok());
    CHECK(fusion.frames_fused() == 1);
    // TSDF: the 6 kept pixels integrate into a surface; the exact extracted
    // vertex count depends on voxelization, so assert a healthy surface.
    const auto mesh = fusion.build_mesh();
    REQUIRE(mesh.is_ok());
    CHECK(mesh.value().vertex_count() > 0);
}

TEST_CASE("reference kernels: range/confidence gate via CpuBackend") {
    CpuBackend backend;
    REQUIRE(DepthFilterStage::register_reference_kernels(backend).is_ok());

    constexpr std::uint32_t n = 6;
    std::vector<float> depth = {0.05f, 1.0f, 3.0f, 1.0f, 1.0f, std::nanf("")};
    std::vector<std::uint8_t> conf = {200, 200, 200, 10, 200, 200};
    std::vector<std::uint8_t> mask(n, 1);

    BufferDesc ddepth, dconf, dmask;
    ddepth.size_bytes = n * sizeof(float);
    dconf.size_bytes = n;
    dmask.size_bytes = n;
    auto b0 = backend.create_buffer(ddepth);
    auto b1 = backend.create_buffer(dconf);
    auto b2 = backend.create_buffer(dmask);
    REQUIRE(b0.is_ok());
    REQUIRE(b1.is_ok());
    REQUIRE(b2.is_ok());
    REQUIRE(backend.upload(b0.value(), depth.data(), depth.size() * sizeof(float)).is_ok());
    REQUIRE(backend.upload(b1.value(), conf.data(), conf.size()).is_ok());
    REQUIRE(backend.upload(b2.value(), mask.data(), mask.size()).is_ok());

    KernelLaunch launch;
    launch.buffers[0] = b0.value();
    launch.buffers[1] = b1.value();
    launch.buffers[2] = b2.value();
    launch.buffer_count = 3;
    launch.scalars[0] = f32_scalar(0.2f);
    launch.scalars[1] = f32_scalar(1.5f);
    launch.scalars[2] = u32_scalar(64);
    launch.scalars[3] = u32_scalar(1);  // range gate on
    launch.scalars[4] = u32_scalar(1);  // confidence gate on
    launch.scalar_count = 5;
    launch.work_items = n;
    REQUIRE(backend.dispatch("camlidar.depth_range_conf", launch).is_ok());

    std::vector<float> out(n, 0.0f);
    REQUIRE(backend.read_back(b0.value(), out.data(), out.size() * sizeof(float)).is_ok());
    CHECK(std::isnan(out[0]));          // below min_dist
    CHECK(out[1] == 1.0f);              // in range, confident
    CHECK(std::isnan(out[2]));          // above max_dist
    CHECK(std::isnan(out[3]));          // low confidence
    CHECK(out[4] == 1.0f);
    CHECK(std::isnan(out[5]));          // non-finite input stays invalid

    std::vector<std::uint8_t> mask_out(n, 0);
    REQUIRE(backend.read_back(b2.value(), mask_out.data(), mask_out.size()).is_ok());
    CHECK(mask_out[1] == 1);
    CHECK(mask_out[4] == 1);
    CHECK(mask_out[0] == 0);
    CHECK(mask_out[3] == 0);
}

TEST_CASE("reference kernels: flying pixel via CpuBackend") {
    CpuBackend backend;
    REQUIRE(DepthFilterStage::register_reference_kernels(backend).is_ok());

    // 4x3 plane with a 1.3 m spike at (1,1): spike + 4 neighbours dropped.
    std::vector<float> depth(12, 1.0f);
    depth[1 * 4 + 1] = 1.3f;
    std::vector<std::uint8_t> mask(12, 1);

    BufferDesc ddepth, dmask;
    ddepth.size_bytes = 12 * sizeof(float);
    dmask.size_bytes = 12;
    auto b0 = backend.create_buffer(ddepth);
    auto b1 = backend.create_buffer(dmask);
    REQUIRE(b0.is_ok());
    REQUIRE(b1.is_ok());
    REQUIRE(backend.upload(b0.value(), depth.data(), depth.size() * sizeof(float)).is_ok());
    REQUIRE(backend.upload(b1.value(), mask.data(), mask.size()).is_ok());

    KernelLaunch launch;
    launch.buffers[0] = b0.value();
    launch.buffers[1] = b1.value();
    launch.buffer_count = 2;
    launch.scalars[0] = f32_scalar(0.05f);
    launch.scalars[1] = f32_scalar(0.02f);
    launch.scalars[2] = u32_scalar(4);
    launch.scalars[3] = u32_scalar(3);
    launch.scalar_count = 4;
    launch.work_items = 12;
    REQUIRE(backend.dispatch("camlidar.depth_flypx", launch).is_ok());

    std::vector<float> out(12, 0.0f);
    REQUIRE(backend.read_back(b0.value(), out.data(), out.size() * sizeof(float)).is_ok());
    CHECK(count_nan(out) == 5);
    CHECK(std::isnan(out[1 * 4 + 1]));
    CHECK(out[0] == 1.0f);
    CHECK(out[11] == 1.0f);
}

TEST_CASE("reference kernels: duplicate registration rejected") {
    CpuBackend backend;
    REQUIRE(DepthFilterStage::register_reference_kernels(backend).is_ok());
    auto dup = DepthFilterStage::register_reference_kernels(backend);
    REQUIRE_FALSE(dup.is_ok());
    CHECK(dup.error().code == CoreError::InvalidArgument);
}
