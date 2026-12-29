// Depth-source noise and TSDF-averaging measurement bench (v0.1.27
// diagnostics). Fusion code is NOT modified: this file only measures.
// Part 1: per-pixel noise of a static synthetic capture (mean/sigma/drift
//         per pixel; median+p90 sigma per distance bin; lag-1
//         autocorrelation; depth-filter survival; core throughput).
// Part 2: directed probes of the TSDF update rule (blend formula, weight
//         type/saturation, out-of-band clipping) + surface-voxel weight
//         histograms from the fused static runs.
// Part 3: fused surface roughness vs sigma/sqrt(N_eff) with an N-sweep
//         exposing the weight-saturation horizon.
// Numbers print to stdout (filter with -tc="bench:*"); assertions are
// structural sanity only.

#include "doctest.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include "camlidar/capture/DepthFilterStage.h"
#include "camlidar/capture/FrameCodec.h"
#include "camlidar/capture/FusionStage.h"
#include "camlidar/capture/SurfaceExtractor.h"
#include "camlidar/capture/TsdfVolume.h"
#include "camlidar/geometry/GeometryTypes.h"
#include "camlidar/geometry/Mesh.h"

namespace {

using camlidar::capture::DepthFrame;
using camlidar::capture::DepthFilterConfig;
using camlidar::capture::DepthFilterStage;
using camlidar::capture::encode_cdf3_bytes;
using camlidar::capture::encode_frame_bytes;
using camlidar::capture::FusionOptions;
using camlidar::capture::FusionStage;
using camlidar::capture::SurfaceExtractor;
using camlidar::capture::TrackingState;
using camlidar::capture::TsdfConfig;
using camlidar::capture::TsdfVolume;
using camlidar::geometry::DepthFrameHeader;
using camlidar::geometry::DepthSource;
using camlidar::geometry::Intrinsics;
using camlidar::geometry::Mesh;
using camlidar::geometry::Pose;
using camlidar::pipeline::ChunkView;

// Banded scene: four horizontal stripes, one per distance bin, constant
// depth inside each stripe (identity pose, camera looks +Z, world z = depth).
constexpr std::uint32_t kW = 64;
constexpr std::uint32_t kH = 96;
constexpr std::uint32_t kRowsPerBand = kH / 4;
constexpr double kFx = 192.0;
constexpr double kFy = 192.0;
constexpr double kBandDepth[4] = {1.5, 1.0, 0.6, 0.3};  // top row -> 1.5
constexpr double kBandTolerance = 0.045;                // 2.8 voxels

double gt_depth_px(std::uint32_t y) {
    return kBandDepth[y / kRowsPerBand];
}

std::vector<double> gt_plane() {
    const std::size_t pixels = static_cast<std::size_t>(kW) * kH;
    std::vector<double> gt(pixels);
    for (std::uint32_t y = 0; y < kH; ++y) {
        for (std::uint32_t x = 0; x < kW; ++x) {
            gt[static_cast<std::size_t>(y) * kW + x] = gt_depth_px(y);
        }
    }
    return gt;
}

Intrinsics bench_intrinsics() {
    return Intrinsics{kFx, kFy, kW * 0.5, kH * 0.5, kW, kH};
}

DepthFrameHeader bench_header(std::uint64_t ts_ns) {
    DepthFrameHeader header;
    header.width = kW;
    header.height = kH;
    header.depth_scale = 1.0f;
    header.timestamp_ns = ts_ns;
    header.source = DepthSource::LidarSceneDepth;
    header.intrinsics = bench_intrinsics();
    header.camera_pose = Pose{};
    return header;
}

double median_of(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const std::size_t n = values.size();
    if (n % 2 == 1) {
        return values[n / 2];
    }
    return 0.5 * (values[n / 2 - 1] + values[n / 2]);
}

double percentile_of(std::vector<double> values, double p) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const double clamped = std::min(std::max(p, 0.0), 1.0);
    const auto idx = static_cast<std::size_t>(clamped * static_cast<double>(values.size() - 1) + 0.5);
    return values[std::min(idx, values.size() - 1)];
}

struct PixelAgg {
    double mean = 0.0;
    double sd = 0.0;       // per-pixel sigma over frames, meters
    double r1 = 0.0;       // lag-1 autocorrelation of (d - mean)
    double slope100 = 0.0; // least-squares drift, mm per 100 frames
};

// Static capture: the same banded scene sampled with per-pixel-per-frame
// iid Gaussian noise of sigma_m (the synthetic stand-in for the device
// sensor; the measurement formulas are what a device log goes through).
std::vector<PixelAgg> measure_source(double sigma_m, std::uint32_t frames, std::uint32_t seed) {
    const std::size_t pixels = static_cast<std::size_t>(kW) * kH;
    const std::vector<double> gt = gt_plane();
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, static_cast<float>(sigma_m));

    std::vector<std::vector<float>> planes;
    planes.reserve(frames);
    for (std::uint32_t f = 0; f < frames; ++f) {
        std::vector<float> plane(pixels);
        for (std::size_t i = 0; i < pixels; ++i) {
            plane[i] = static_cast<float>(gt[i]);
            if (sigma_m > 0.0) {
                plane[i] += noise(rng);
            }
        }
        planes.push_back(std::move(plane));
    }

    std::vector<PixelAgg> out(pixels);
    const double dn = static_cast<double>(frames);
    const double t_mean = (dn - 1.0) / 2.0;
    double t_var = 0.0;
    for (std::uint32_t f = 0; f < frames; ++f) {
        const double dt = static_cast<double>(f) - t_mean;
        t_var += dt * dt;
    }
    for (std::size_t i = 0; i < pixels; ++i) {
        double sum = 0.0;
        for (std::uint32_t f = 0; f < frames; ++f) {
            sum += planes[f][i];
        }
        const double mean = sum / dn;
        double ss = 0.0;
        double num = 0.0;
        double lag_num = 0.0;
        double lag_den = 0.0;
        for (std::uint32_t f = 0; f < frames; ++f) {
            const double e = static_cast<double>(planes[f][i]) - mean;
            ss += e * e;
            num += (static_cast<double>(f) - t_mean) * e;
            if (f + 1 < frames) {
                const double e2 = static_cast<double>(planes[f + 1][i]) - mean;
                lag_num += e * e2;
                lag_den += e * e;
            }
        }
        PixelAgg agg;
        agg.mean = mean;
        agg.sd = std::sqrt(ss / (dn - 1.0));
        agg.r1 = lag_den > 0.0 ? lag_num / lag_den : 0.0;
        agg.slope100 = (num / t_var) * 100.0 * 1000.0;
        out[i] = agg;
    }
    return out;
}

struct VoxelRead {
    bool allocated = false;
    float sdf = 0.0f;
    std::uint32_t weight = 0;
};

VoxelRead read_voxel(const TsdfVolume& vol, double x, double y, double z) {
    const double vs = vol.voxel_size();
    const std::int32_t gx = static_cast<std::int32_t>(std::floor(x / vs));
    const std::int32_t gy = static_cast<std::int32_t>(std::floor(y / vs));
    const std::int32_t gz = static_cast<std::int32_t>(std::floor(z / vs));
    const std::uint64_t key = TsdfVolume::pack_block_key(gx >> 4, gy >> 4, gz >> 4);
    VoxelRead out;
    const float* sdf = vol.block_sdf(key);
    const std::uint16_t* w = vol.block_weight(key);
    if (sdf == nullptr || w == nullptr) {
        return out;
    }
    const std::size_t idx = (static_cast<std::size_t>(gz & 15) << 8) |
                            (static_cast<std::size_t>(gy & 15) << 4) |
                            static_cast<std::size_t>(gx & 15);
    out.allocated = true;
    out.sdf = sdf[idx];
    out.weight = w[idx];
    return out;
}

struct BandStats {
    std::size_t count = 0;
    double med_bias_mm = 0.0; // median(z - band): interior surface accuracy
    double bias_mm = 0.0;     // mean(z - band): includes step-edge columns
    double sd_mm = 0.0;       // sd of (z - median surface)
    double robust_mm = 0.0;   // 1.4826 * MAD
    double p95_abs_mm = 0.0;
};

BandStats band_stats(const Mesh& mesh, double band_depth) {
    std::vector<double> z;
    for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
        const double zz = static_cast<double>(mesh.vertices()[i].position.z());
        if (std::fabs(zz - band_depth) <= kBandTolerance) {
            z.push_back(zz);
        }
    }
    BandStats st;
    st.count = z.size();
    if (z.empty()) {
        return st;
    }
    const double med = median_of(z);
    std::vector<double> dev;
    dev.reserve(z.size());
    double bias_sum = 0.0;
    for (const double v : z) {
        dev.push_back((v - med) * 1000.0);
        bias_sum += (v - band_depth) * 1000.0;
    }
    std::vector<double> raw_dev;
    raw_dev.reserve(z.size());
    for (const double v : z) {
        raw_dev.push_back((v - band_depth) * 1000.0);
    }
    st.med_bias_mm = median_of(raw_dev);
    st.bias_mm = bias_sum / static_cast<double>(z.size());
    double ss = 0.0;
    for (const double d : dev) {
        ss += d * d;
    }
    st.sd_mm = std::sqrt(ss / static_cast<double>(dev.size() - 1));
    const double med_dev = median_of(dev);
    std::vector<double> ads;
    ads.reserve(dev.size());
    for (const double d : dev) {
        ads.push_back(std::fabs(d - med_dev));
    }
    st.robust_mm = 1.4826 * median_of(ads);
    st.p95_abs_mm = percentile_of(ads, 0.95);
    return st;
}

struct WeightInfo {
    std::size_t observed = 0;
    std::size_t ge25 = 0;
    std::size_t saturated = 0;
    std::size_t buckets[6] = {0, 0, 0, 0, 0, 0};
    std::size_t surface_count = 0;
    std::size_t surface_ge25 = 0;
    std::size_t surface_saturated = 0;
    double surface_median = 0.0;
    double surface_p10 = 0.0;
    double surface_p90 = 0.0;
    // RC2: per-voxel observation counts (true integrating-ray number) for
    // the same surface set; the weight median cannot answer "how many
    // frames saw this voxel" once the weight saturates.
    double surface_obs_median = 0.0;
    double surface_obs_p10 = 0.0;
    double surface_obs_p90 = 0.0;
};

WeightInfo collect_weights(const TsdfVolume& vol) {
    WeightInfo info;
    const double vs = vol.voxel_size();
    std::vector<double> surface;
    std::vector<double> surface_obs;
    for (const std::uint64_t key : vol.sorted_block_keys()) {
        const float* sdf = vol.block_sdf(key);
        const std::uint16_t* w = vol.block_weight(key);
        const std::uint16_t* obs = vol.block_obs(key);
        REQUIRE(sdf != nullptr);
        REQUIRE(w != nullptr);
        REQUIRE(obs != nullptr);
        for (std::size_t v = 0; v < TsdfVolume::kBlockVoxels; ++v) {
            const std::uint32_t weight = w[v];
            if (weight == 0) {
                continue;
            }
            ++info.observed;
            int b = 0;
            if (weight >= TsdfVolume::kMaxWeight) {
                b = 5;
            } else if (weight >= 1024) {
                b = 4;
            } else if (weight >= 256) {
                b = 3;
            } else if (weight >= 64) {
                b = 2;
            } else if (weight >= 16) {
                b = 1;
            }
            ++info.buckets[b];
            if (weight >= 25) {
                ++info.ge25;
            }
            if (weight == TsdfVolume::kMaxWeight) {
                ++info.saturated;
            }
            if (std::fabs(static_cast<double>(sdf[v])) <= vs * 0.5) {
                ++info.surface_count;
                surface.push_back(static_cast<double>(weight));
                surface_obs.push_back(static_cast<double>(obs[v]));
                if (weight >= 25) {
                    ++info.surface_ge25;
                }
                if (weight == TsdfVolume::kMaxWeight) {
                    ++info.surface_saturated;
                }
            }
        }
    }
    if (!surface.empty()) {
        info.surface_median = median_of(surface);
        info.surface_p10 = percentile_of(surface, 0.10);
        info.surface_p90 = percentile_of(surface, 0.90);
        info.surface_obs_median = median_of(surface_obs);
        info.surface_obs_p10 = percentile_of(surface_obs, 0.10);
        info.surface_obs_p90 = percentile_of(surface_obs, 0.90);
    }
    return info;
}

struct RunOut {
    std::uint32_t frames = 0;
    double sigma_mm = 0.0;
    std::size_t vertices = 0;
    std::size_t dropped_vertices = 0;
    BandStats band[4];
    WeightInfo weights;
    double n_eff = 0.0;
    double fps = 0.0;
};

// Fuses the static sequence straight into a TsdfVolume and extracts the
// isosurface - the same integrate/extract code path FusionStage::build_mesh
// runs with the default (all-off) cleanup; cross_check_fusion_stage proves
// the equivalence bit-for-bit on one run.
RunOut run_fusion(double sigma_mm, std::uint32_t frames, std::uint32_t seed,
                  bool cross_check_fusion_stage) {
    RunOut out;
    out.frames = frames;
    out.sigma_mm = sigma_mm;

    TsdfVolume vol(TsdfConfig{0.008f, 0.032f});
    const std::size_t pixels = static_cast<std::size_t>(kW) * kH;
    const std::vector<double> gt = gt_plane();
    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, static_cast<float>(sigma_mm * 0.001));

    std::vector<std::uint8_t> stream;
    const auto t0 = std::chrono::steady_clock::now();
    for (std::uint32_t f = 0; f < frames; ++f) {
        std::vector<float> plane(pixels);
        for (std::size_t i = 0; i < pixels; ++i) {
            plane[i] = static_cast<float>(gt[i]);
            if (sigma_mm > 0.0) {
                plane[i] += noise(rng);
            }
        }
        DepthFrameHeader header = bench_header(static_cast<std::uint64_t>(f) + 1);
        REQUIRE(vol.integrate(plane.data(), pixels, header,
                              camlidar::capture::VolumeClip{})
                    .is_ok());
        if (cross_check_fusion_stage) {
            DepthFrame frame;
            frame.header = header;
            frame.depth_meters = plane.data();
            frame.size_pixels = pixels;
            auto bytes = encode_frame_bytes(frame);
            REQUIRE(bytes.is_ok());
            stream.insert(stream.end(), bytes.value().begin(), bytes.value().end());
        }
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double sec = std::chrono::duration<double>(t1 - t0).count();
    out.fps = sec > 0.0 ? static_cast<double>(frames) / sec : 0.0;

    auto mesh_res = SurfaceExtractor::extract(vol);
    REQUIRE(mesh_res.is_ok());
    const Mesh& mesh = mesh_res.value();
    out.vertices = mesh.vertex_count();

    if (cross_check_fusion_stage) {
        FusionOptions opt;
        opt.max_depth_step = 10.0f;
        FusionStage stage(opt);
        REQUIRE(stage
                    .process_chunk(ChunkView{reinterpret_cast<const std::byte*>(stream.data()),
                                             stream.size(), 0, 1})
                    .is_ok());
        REQUIRE(stage.frames_fused() == frames);
        auto fm_res = stage.build_mesh();
        REQUIRE(fm_res.is_ok());
        const Mesh& fm = fm_res.value();
        REQUIRE(fm.vertex_count() == mesh.vertex_count());
        CHECK(std::memcmp(fm.vertices(), mesh.vertices(),
                          mesh.vertex_count() * sizeof(camlidar::geometry::MeshVertex)) == 0);
    }

    std::size_t in_band = 0;
    for (int b = 0; b < 4; ++b) {
        out.band[b] = band_stats(mesh, kBandDepth[b]);
        in_band += out.band[b].count;
    }
    out.dropped_vertices = out.vertices - in_band;
    out.weights = collect_weights(vol);
    // RC3: N_eff is the true observation count of the surface voxels
    // (RC2 n_obs): the number of integrating rays that averaged into the
    // surface median voxel. The old W/255 proxy pinched at kMaxWeight=4095
    // and capped N_eff at ~16 regardless of N.
    out.n_eff = out.weights.surface_obs_median;
    return out;
}

}  // namespace

TEST_CASE("bench: static-capture source noise statistics") {
    const std::uint32_t frames = 120;
    std::printf(
        "\n===== Part 1: depth-source noise, static capture (%u frames, %u x %u px) =====\n",
        frames, kW, kH);
    std::printf(
        "note: RAW_DEPTH_ONLY/AUTOMATIC mode selection and the device-side depth\n"
        "update rate live in ScanRenderer.kt (:255-258 mode pick, scanStats frames/\n"
        "seconds counters); this desktop bench measures the core math and reports\n"
        "core throughput as a proxy. Device numbers must come from scanStats.\n");

    for (const double sigma_mm : {0.0, 5.0, 15.0}) {
        const auto agg = measure_source(sigma_mm * 0.001, frames,
                                        42u + static_cast<std::uint32_t>(sigma_mm));
        std::vector<double> all_r1;
        all_r1.reserve(agg.size());
        for (const PixelAgg& a : agg) {
            all_r1.push_back(a.r1);
        }
        const double med_r1 = median_of(all_r1);
        std::printf("\n-- sigma set = %.1f mm | lag-1 autocorrelation median over pixels = %+.4f\n",
                    sigma_mm, med_r1);
        std::printf("   bin  | median sd | p90 sd | median r1 | median slope mm/100f | p90 |slope|\n");
        double bin_med_sd[4] = {0.0, 0.0, 0.0, 0.0};
        for (int b = 0; b < 4; ++b) {
            std::vector<double> sds;
            std::vector<double> r1s;
            std::vector<double> slopes;
            sds.reserve(static_cast<std::size_t>(kRowsPerBand) * kW);
            r1s.reserve(sds.capacity());
            slopes.reserve(sds.capacity());
            for (std::uint32_t y = b * kRowsPerBand; y < (b + 1) * kRowsPerBand; ++y) {
                for (std::uint32_t x = 0; x < kW; ++x) {
                    const PixelAgg& a = agg[static_cast<std::size_t>(y) * kW + x];
                    sds.push_back(a.sd * 1000.0);
                    r1s.push_back(a.r1);
                    slopes.push_back(a.slope100);
                }
            }
            std::vector<double> abs_slopes;
            abs_slopes.reserve(slopes.size());
            for (const double s : slopes) {
                abs_slopes.push_back(std::fabs(s));
            }
            bin_med_sd[b] = median_of(sds);
            std::printf("   %4.1f | %9.3f | %7.3f | %9.4f | %20.3f | %7.3f\n",
                        kBandDepth[b], bin_med_sd[b], percentile_of(sds, 0.90),
                        median_of(r1s), median_of(slopes),
                        percentile_of(abs_slopes, 0.90));
        }
        for (int b = 0; b < 4; ++b) {
            if (sigma_mm == 0.0) {
                CHECK(bin_med_sd[b] < 0.001);
            } else {
                CHECK(std::fabs(bin_med_sd[b] - sigma_mm) < 0.1 * sigma_mm);
            }
        }
        CHECK(std::fabs(med_r1) < 0.05);
        if (sigma_mm > 0.0) {
            std::vector<double> abs_all;
            abs_all.reserve(agg.size());
            for (const PixelAgg& a : agg) {
                abs_all.push_back(std::fabs(a.slope100));
            }
            CHECK(percentile_of(abs_all, 0.90) < 10.0);
        }
    }

    // Depth-filter survival with production defaults (range 0.2-1.5 m,
    // confidence >= 64, flying pixel 50 mm / 2 %, frame gate on).
    const double sigma_mm = 15.0;
    const std::uint32_t filt_frames = 30;
    DepthFilterStage filter(DepthFilterConfig{});
    const std::size_t pixels = static_cast<std::size_t>(kW) * kH;
    const std::vector<double> gt = gt_plane();
    std::mt19937 rng(77u);
    std::normal_distribution<float> noise(0.0f, static_cast<float>(sigma_mm * 0.001));
    const std::vector<std::uint8_t> conf(pixels, std::uint8_t{200});
    std::size_t valid_in = 0;
    for (std::uint32_t f = 0; f < filt_frames; ++f) {
        std::vector<float> plane(pixels);
        for (std::size_t i = 0; i < pixels; ++i) {
            plane[i] = static_cast<float>(gt[i]) + noise(rng);
        }
        valid_in += pixels;
        DepthFrame frame;
        frame.header = bench_header(static_cast<std::uint64_t>(f) + 1);
        frame.depth_meters = plane.data();
        frame.size_pixels = pixels;
        auto bytes = encode_cdf3_bytes(frame, conf.data(), TrackingState::Normal);
        REQUIRE(bytes.is_ok());
        REQUIRE(filter
                    .process_chunk(camlidar::pipeline::ChunkView{
                        reinterpret_cast<const std::byte*>(bytes.value().data()),
                        bytes.value().size(), 0, 1})
                    .is_ok());
    }
    const std::vector<std::uint8_t>& out_bytes = filter.filtered_bytes();
    std::size_t off = 0;
    std::size_t valid_out = 0;
    std::size_t band_out[4] = {0, 0, 0, 0};
    std::uint32_t frames_out = 0;
    while (off < out_bytes.size()) {
        auto h = camlidar::capture::peek_frame_header(out_bytes.data() + off,
                                                      out_bytes.size() - off);
        REQUIRE(h.is_ok());
        const std::size_t fb =
            camlidar::capture::kFrameHeaderBytes +
            static_cast<std::size_t>(h.value().width) * h.value().height * sizeof(float);
        const float* d = reinterpret_cast<const float*>(out_bytes.data() + off +
                                                        camlidar::capture::kFrameHeaderBytes);
        for (std::size_t i = 0; i < pixels; ++i) {
            if (std::isfinite(d[i]) && d[i] > 0.0f) {
                ++valid_out;
                ++band_out[(i / kW) / kRowsPerBand];
            }
        }
        ++frames_out;
        off += fb;
    }
    REQUIRE(frames_out == filt_frames);
    CHECK(filter.frames_gated() == 0);
    const double survival = valid_in > 0 ? 100.0 * static_cast<double>(valid_out) /
                                               static_cast<double>(valid_in)
                                         : 0.0;
    std::printf("\n-- DepthFilterStage survival (production defaults, sigma = %.1f mm, "
                "%u frames): %.2f%% pixels kept, frames gated = %u\n",
                sigma_mm, filt_frames, survival, filter.frames_gated());
    for (int b = 0; b < 4; ++b) {
        const std::size_t band_in = static_cast<std::size_t>(kRowsPerBand) * kW * filt_frames;
        std::printf("   band %4.1f m: %6.2f%% kept%s\n", kBandDepth[b],
                    100.0 * static_cast<double>(band_out[b]) / static_cast<double>(band_in),
                    b == 0 ? "  (range gate max_dist = 1.5 m clips the noise tail at 1.5 m)"
                           : "");
    }
}

TEST_CASE("bench: TSDF update-rule audit (direct probes)") {
    std::printf("\n===== Part 2: TSDF update-rule probes (TsdfVolume.cpp:376-389) =====\n");
    const double mu = 0.032;

    // Mirror of the DOCUMENTED rule (header contract + linear band weight):
    // w_lin = clamp(1 - |sdf|/mu, 0.02, 1); w_new = trunc(w_lin*255 + 0.5).
    auto w_new_of = [mu](double sdf) {
        double w = 1.0 - std::fabs(sdf) / mu;
        if (w < 0.02) {
            w = 0.02;
        }
        return static_cast<std::uint32_t>(w * 255.0 + 0.5);
    };

    TsdfVolume vol(TsdfConfig{0.008f, 0.032f});
    auto integrate_const = [&](TsdfVolume& v, double d) {
        std::vector<float> depth(64, static_cast<float>(d));
        DepthFrameHeader header;
        header.width = 8;
        header.height = 8;
        header.depth_scale = 1.0f;
        header.timestamp_ns = 1;
        header.source = DepthSource::LidarSceneDepth;
        header.intrinsics = Intrinsics{8.0, 8.0, 4.0, 4.0, 8, 8};
        header.camera_pose = Pose{};
        REQUIRE(v.integrate(depth.data(), depth.size(), header,
                            camlidar::capture::VolumeClip{})
                    .is_ok());
    };

    const double px = 0.004, py = 0.004, pz = 0.604;  // voxel center, sdf = cz - d

    // Probe A: blend formula, no last-value rewrite.
    integrate_const(vol, 0.600);
    const VoxelRead a = read_voxel(vol, px, py, pz);
    const std::uint32_t w1 = w_new_of(0.004);
    REQUIRE(a.allocated);
    CHECK(a.weight == w1);
    CHECK(std::fabs(static_cast<double>(a.sdf) - 0.004) < 1e-6);
    integrate_const(vol, 0.592);
    const VoxelRead b = read_voxel(vol, px, py, pz);
    const std::uint32_t w2 = w_new_of(0.012);
    const double exp_v2 =
        (0.004 * static_cast<double>(w1) + 0.012 * static_cast<double>(w2)) /
        static_cast<double>(w1 + w2);
    CHECK(b.weight == w1 + w2);
    CHECK(std::fabs(static_cast<double>(b.sdf) - exp_v2) < 1e-6);
    std::printf("probe A blend: w1=%u (sdf 0.004), w2=%u (sdf 0.012) -> V=%.6f "
                "(expected %.6f), W=%u; last-value rewrite would give 0.012000\n",
                w1, w2, static_cast<double>(b.sdf), exp_v2, b.weight);

    // Probe B: out-of-band observation changes neither V nor W.
    const std::uint32_t w_before = b.weight;
    const float sdf_before = b.sdf;
    const std::size_t observed_before = vol.observed_voxels();
    integrate_const(vol, 0.700);  // |0.604 - 0.700| = 96 mm > mu = 32 mm
    const VoxelRead c = read_voxel(vol, px, py, pz);
    CHECK(c.weight == w_before);
    CHECK(c.sdf == sdf_before);
    CHECK(vol.observed_voxels() > observed_before);
    std::printf("probe B clipping: after d=0.700 (|sdf|=96mm > mu=32mm): "
                "V/W unchanged (V=%.6f, W=%u); observed voxels %zu -> %zu "
                "(voxels inside the shifted band did integrate)\n",
                static_cast<double>(c.sdf), c.weight, observed_before,
                vol.observed_voxels());

    // Probe C: weight saturation and the post-saturation memory horizon.
    TsdfVolume vol2(TsdfConfig{0.008f, 0.032f});
    for (int i = 0; i < 100; ++i) {
        integrate_const(vol2, 0.600);
    }
    const VoxelRead s = read_voxel(vol2, px, py, pz);
    CHECK(s.weight == TsdfVolume::kMaxWeight);
    CHECK(std::fabs(static_cast<double>(s.sdf) - 0.004) < 1e-6);
    const std::uint32_t saturate_frames =
        TsdfVolume::kMaxWeight / w_new_of(0.004) + 1;
    const double w_n = static_cast<double>(w_new_of(-0.016));
    const double ratio =
        static_cast<double>(TsdfVolume::kMaxWeight) /
        (static_cast<double>(TsdfVolume::kMaxWeight) + w_n);
    double v_at[3] = {0.0, 0.0, 0.0};
    const int at[3] = {10, 32, 100};
    int done = 0;
    for (int i = 1; i <= 100; ++i) {
        integrate_const(vol2, 0.620);
        if (done < 3 && i == at[done]) {
            v_at[done] = static_cast<double>(read_voxel(vol2, px, py, pz).sdf);
            ++done;
        }
    }
    const VoxelRead e = read_voxel(vol2, px, py, pz);
    const double exp_final = -0.016 + 0.020 * std::pow(ratio, 100.0);
    CHECK(e.weight == TsdfVolume::kMaxWeight);
    CHECK(std::fabs(static_cast<double>(e.sdf) - exp_final) < 2e-5);
    std::printf("probe C saturation: W caps at %u after %u full-weight frames "
                "(kMaxWeight=16320, w_new=%u/frame); then d=0.620 (target sdf "
                "-16mm, w_new=%.0f): V after 10/32/100 frames = %.4f/%.4f/%.4f mm "
                "(exponential window W/(W+w_new) ~ %.0f frames; predicted final "
                "%.4f mm)\n",
                TsdfVolume::kMaxWeight, saturate_frames, w_new_of(0.004), w_n,
                v_at[0] * 1000.0, v_at[1] * 1000.0, v_at[2] * 1000.0,
                static_cast<double>(TsdfVolume::kMaxWeight) / w_n, exp_final * 1000.0);
}

TEST_CASE("bench: fused surface roughness vs sigma/sqrt(N_eff)") {
    std::printf("\n===== Part 3: fusion of the static sequence (surface roughness) =====\n");
    {
        TsdfVolume vol(TsdfConfig{0.008f, 0.032f});
        std::printf(
            "code values: voxel = %.1f mm, band mu = %.1f mm = 4*voxel "
            "(FusionStage.cpp:46-47); surface gate n_obs >= 1 via default "
            "SurfaceExtractorConfig (RC2; bench volumes see every band voxel "
            "N times, so the gate is inert here); N_eff = surface median "
            "n_obs (RC3)\n",
            vol.voxel_size() * 1000.0, vol.truncation_distance() * 1000.0);
    }
    const RunOut runs[] = {
        run_fusion(0.0, 120, 42, false),
        run_fusion(5.0, 16, 52, true),
        run_fusion(5.0, 48, 53, false),
        run_fusion(5.0, 120, 54, false),
        run_fusion(15.0, 120, 55, false),
    };
    for (const RunOut& r : runs) {
        std::printf(
            "\n-- sigma = %.1f mm, N = %u frames, integrate+extract = %.0f fps "
            "(desktop proxy)\n",
            r.sigma_mm, r.frames, r.fps);
        std::printf("   band  | verts | med bias mm | bias mm | sd mm | robust sigma mm | p95 |dev| mm\n");
        for (int b = 0; b < 4; ++b) {
            const BandStats& s = r.band[b];
            std::printf("   %4.1f | %6zu | %+11.3f | %+8.3f | %7.3f | %15.3f | %7.3f\n",
                        kBandDepth[b], s.count, s.med_bias_mm, s.bias_mm, s.sd_mm,
                        s.robust_mm, s.p95_abs_mm);
        }
        std::printf("   vertices off-band: %zu of %zu\n", r.dropped_vertices, r.vertices);
        const WeightInfo& wi = r.weights;
        const double ge25 = wi.observed > 0
                                ? 100.0 * static_cast<double>(wi.ge25) /
                                      static_cast<double>(wi.observed)
                                : 0.0;
        const double sat = wi.observed > 0
                               ? 100.0 * static_cast<double>(wi.saturated) /
                                     static_cast<double>(wi.observed)
                               : 0.0;
        const double s_ge25 = wi.surface_count > 0
                                  ? 100.0 * static_cast<double>(wi.surface_ge25) /
                                        static_cast<double>(wi.surface_count)
                                  : 0.0;
        const double s_sat = wi.surface_count > 0
                                 ? 100.0 * static_cast<double>(wi.surface_saturated) /
                                       static_cast<double>(wi.surface_count)
                                 : 0.0;
        std::printf(
            "   weights: observed=%zu (w>=25: %.1f%%, W=max: %.1f%%) | surface "
            "(|sdf|<=4mm) n=%zu median=%.0f p10=%.0f p90=%.0f (w>=25: %.1f%%, "
            "W=max: %.1f%%) | n_obs med=%.0f p10=%.0f p90=%.0f\n",
            wi.observed, ge25, sat, wi.surface_count, wi.surface_median,
            wi.surface_p10, wi.surface_p90, s_ge25, s_sat,
            wi.surface_obs_median, wi.surface_obs_p10, wi.surface_obs_p90);
        std::printf("   buckets 1-15: %zu | 16-63: %zu | 64-255: %zu | 256-1023: %zu "
                    "| 1024-max: %zu | max: %zu\n",
                    wi.buckets[0], wi.buckets[1], wi.buckets[2], wi.buckets[3],
                    wi.buckets[4], wi.buckets[5]);
        const double n_eff = r.n_eff > 0.0 ? r.n_eff : 1.0;
        const double expected = r.sigma_mm / std::sqrt(n_eff);
        const double median_robust =
            median_of(std::vector<double>{r.band[0].robust_mm, r.band[1].robust_mm,
                                          r.band[2].robust_mm, r.band[3].robust_mm});
        std::printf("   averaging: N_eff = %.1f (surface median n_obs, RC3) -> expected "
                    "sigma/sqrt(N_eff) = %.3f mm; median-over-bands robust sigma = "
                    "%.3f mm (ratio %.2f)\n",
                    r.n_eff, expected, median_robust,
                    expected > 0.0 ? median_robust / expected : 0.0);
    }

    const RunOut& control = runs[0];
    // Zero-noise control: the interior surface is exactly flat (robust
    // sigma 0) and sits exactly at the measured depth: integration samples
    // voxel CENTERS ((g+0.5)*v, TsdfVolume.cpp:299-301) and the extractor
    // anchors cell corners at the same centers (SurfaceExtractor.cpp
    // edge_vertex/to_free), so interpolation recovers the measured plane
    // with no lattice offset.
    for (int b = 0; b < 4; ++b) {
        REQUIRE(control.band[b].count > 50);
        CHECK(std::fabs(control.band[b].med_bias_mm) < 0.05);
        CHECK(control.band[b].robust_mm < 0.05);
    }
    // Lattice check: every vertex coordinate lies on the (g+0.5)*v voxel
    // center lattice integration samples, and the interpolated crossing
    // sits exactly at the measured depth 0.600.
    {
        TsdfVolume one(TsdfConfig{0.008f, 0.032f});
        std::vector<float> depth(64, 0.6f);
        DepthFrameHeader header;
        header.width = 8;
        header.height = 8;
        header.depth_scale = 1.0f;
        header.timestamp_ns = 1;
        header.source = DepthSource::LidarSceneDepth;
        header.intrinsics = Intrinsics{8.0, 8.0, 4.0, 4.0, 8, 8};
        header.camera_pose = Pose{};
        REQUIRE(one.integrate(depth.data(), depth.size(), header,
                              camlidar::capture::VolumeClip{})
                    .is_ok());
        auto m_res = SurfaceExtractor::extract(one);
        REQUIRE(m_res.is_ok());
        const Mesh& mesh = m_res.value();
        // z is the interpolated axis on this plane: every vertex must sit
        // exactly at the measured surface 0.600 - integration samples sdf
        // at voxel centers (g+0.5)*v (TsdfVolume.cpp:299-301) and the
        // extractor anchors the crossing between corner indices g and g+1
        // at the same centers (SurfaceExtractor.cpp edge_vertex).
        double z_min = 1.0;
        double z_max = -1.0;
        for (std::size_t i = 0; i < mesh.vertex_count(); ++i) {
            const double z = static_cast<double>(mesh.vertices()[i].position.z());
            z_min = std::min(z_min, z);
            z_max = std::max(z_max, z);
        }
        std::printf("\n-- lattice check (single plane at 0.600 m): vertex z range "
                    "[%.6f, %.6f] m; expected surface 0.600, actual offset %+.3f mm\n",
                    z_min, z_max, (0.5 * (z_min + z_max) - 0.600) * 1000.0);
        CHECK(mesh.vertex_count() > 0);
        CHECK(std::fabs(z_min - 0.600) < 1e-4);
        CHECK(std::fabs(z_max - 0.600) < 1e-4);
    }
    for (int b = 0; b < 4; ++b) {
        REQUIRE(runs[1].band[b].count > 50);
        CHECK(runs[1].band[b].sd_mm < 6.0);
        CHECK(runs[4].band[b].sd_mm < 18.0);
    }
    CHECK(runs[1].weights.saturated == 0);
    // 48 frames must still average every sample (64 full-weight horizon).
    CHECK(runs[2].weights.surface_saturated == 0);
    CHECK(runs[3].weights.surface_saturated > 0);
}
