// Photo reconstruction on a rendered scene: a textured box on a textured
// floor, seen from an arc. The input gets the errors measured on a phone
// (camera centers ~1 cm off, 1-2 deg rotation, focal length 15 % short), the
// mesh must still land on the true surfaces.

#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>

#include "camlidar/capture/PhotoReconstruct.h"

namespace {

using camlidar::capture::PhotoFrame;
using camlidar::capture::PhotoReconstructConfig;
using camlidar::capture::PhotoReconstructControl;
using camlidar::capture::PhotoReconstructStats;
using Eigen::Vector3d;

constexpr int kW = 480;
constexpr int kH = 360;
constexpr double kFocal = 480.0;
const Vector3d kBoxHalf(0.10, 0.07, 0.08);  // floor y = 0, box on top of it

double hash(int x, int y, int z) {
    std::uint32_t h = static_cast<std::uint32_t>(x) * 374761393u +
                      static_cast<std::uint32_t>(y) * 668265263u +
                      static_cast<std::uint32_t>(z) * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return static_cast<double>((h ^ (h >> 16)) & 0xFFFFu) / 65535.0;
}

// Smooth value noise over 3D space, two octaves.
double texture(const Vector3d& p) {
    double sum = 0.0;
    for (const double cell : {0.012, 0.005}) {
        const Vector3d q = p / cell;
        const int x = static_cast<int>(std::floor(q.x()));
        const int y = static_cast<int>(std::floor(q.y()));
        const int z = static_cast<int>(std::floor(q.z()));
        const Vector3d f = q - Vector3d(x, y, z);
        for (int c = 0; c < 8; ++c) {
            const double wx = (c & 1) != 0 ? f.x() : 1.0 - f.x();
            const double wy = (c & 2) != 0 ? f.y() : 1.0 - f.y();
            const double wz = (c & 4) != 0 ? f.z() : 1.0 - f.z();
            sum += wx * wy * wz * hash(x + (c & 1), y + ((c >> 1) & 1), z + ((c >> 2) & 1));
        }
    }
    return sum * 0.5;
}

double trace(const Vector3d& o, const Vector3d& d) {
    double best = d.y() < 0.0 ? -o.y() / d.y() : 1e9;
    double near = -1e9;
    double far = 1e9;
    const Vector3d center(0.0, kBoxHalf.y(), 0.0);
    for (int a = 0; a < 3; ++a) {
        const double t0 = (center[a] - kBoxHalf[a] - o[a]) / d[a];
        const double t1 = (center[a] + kBoxHalf[a] - o[a]) / d[a];
        near = std::max(near, std::min(t0, t1));
        far = std::min(far, std::max(t0, t1));
    }
    if (near < far && near > 0.0) {
        best = std::min(best, near);
    }
    return best;
}

double surface_distance(const Vector3d& p) {
    const Vector3d q = (p - Vector3d(0.0, kBoxHalf.y(), 0.0)).cwiseAbs() - kBoxHalf;
    const double box = q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
    return std::min(std::fabs(box), std::fabs(p.y()));
}

std::vector<PhotoFrame> render(int count, bool textured) {
    std::vector<PhotoFrame> frames;
    for (int i = 0; i < count; ++i) {
        const double a = -0.9 + 1.8 * i / (count - 1);
        const Vector3d eye(0.55 * std::sin(a), 0.38 + 0.03 * std::sin(5.0 * a),
                           0.55 * std::cos(a));
        const Vector3d z = (Vector3d(0.0, 0.05, 0.0) - eye).normalized();
        const Vector3d x = z.cross(Vector3d::UnitY()).normalized();
        const Vector3d y = z.cross(x);
        Eigen::Matrix3d r;  // world -> camera
        r << x.transpose(), y.transpose(), z.transpose();
        PhotoFrame f;
        f.width = kW;
        f.height = kH;
        f.gray.resize(static_cast<std::size_t>(kW) * kH);
        for (int v = 0; v < kH; ++v) {
            for (int u = 0; u < kW; ++u) {
                const Vector3d d = r.transpose() * Vector3d((u + 0.5 - kW / 2) / kFocal,
                                                            (v + 0.5 - kH / 2) / kFocal, 1.0);
                const double t = trace(eye, d);
                const double g =
                    textured && t < 5.0 ? 20.0 + 215.0 * texture(eye + d * t) : 90.0;
                f.gray[static_cast<std::size_t>(v) * kW + static_cast<std::size_t>(u)] =
                    static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0));
            }
        }
        // Slowly drifting pose error, as tracking produces.
        const Vector3d shift(0.010 * std::sin(2.0 * a), 0.008 * std::cos(3.0 * a),
                             0.010 * std::sin(a + 1.0));
        const Eigen::Matrix3d r_bad =
            Eigen::AngleAxisd(0.025 * std::sin(2.5 * a), Vector3d(1.0, 1.0, 0.0).normalized())
                .toRotationMatrix() *
            r;
        const Eigen::Quaterniond q(r_bad);
        const Vector3d t = -(r_bad * (eye + shift));
        f.quat_wxyz[0] = q.w();
        f.quat_wxyz[1] = q.x();
        f.quat_wxyz[2] = q.y();
        f.quat_wxyz[3] = q.z();
        for (int k = 0; k < 3; ++k) {
            f.translation[k] = t[k];
        }
        f.fx = kFocal * 0.85;
        f.fy = kFocal * 0.85;
        f.cx = kW / 2;
        f.cy = kH / 2;
        frames.push_back(std::move(f));
    }
    return frames;
}

PhotoReconstructConfig small_config() {
    PhotoReconstructConfig config;
    config.depth_width = 320;
    config.max_depth_views = 10;
    return config;
}

}  // namespace

TEST_CASE("photo reconstruct: recovers focal, poses and shape from bad priors") {
    const auto frames = render(20, true);
    PhotoReconstructStats stats;
    PhotoReconstructControl control;
    const auto mesh =
        camlidar::capture::reconstruct_photos(frames, small_config(), &stats, &control);
    REQUIRE(mesh.is_ok());
    CHECK(control.permille.load() == 1000);
    CHECK(stats.frames_used == 20);
    CHECK(stats.reprojection_px < 1.0);
    CHECK(std::fabs(stats.focal_refined - kFocal) < 0.03 * kFocal);

    // The world frame follows the biased priors, so allow a rigid offset:
    // align on the known scene with a few point-to-surface steps.
    std::vector<Vector3d> points;
    const auto& m = mesh.value();
    for (std::size_t i = 0; i < m.vertex_count(); i += 5) {
        points.push_back(m.vertices()[i].position.cast<double>());
    }
    REQUIRE(points.size() > 500);
    for (int it = 0; it < 60; ++it) {
        Eigen::Matrix<double, 6, 6> h = Eigen::Matrix<double, 6, 6>::Identity() * 1e-6;
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        for (const Vector3d& p : points) {
            const double d = surface_distance(p);
            Vector3d n;
            for (int a = 0; a < 3; ++a) {
                n[a] = (surface_distance(p + Vector3d::Unit(a) * 1e-5) - d) / 1e-5;
            }
            const double w = 1.0 / (1.0 + d * d / 2.5e-5);
            Eigen::Matrix<double, 6, 1> j;
            j << p.cross(n), n;
            h += w * j * j.transpose();
            g += w * d * j;
        }
        const Eigen::Matrix<double, 6, 1> dx = -h.ldlt().solve(g);
        const Vector3d w = dx.head<3>();
        for (Vector3d& p : points) {
            p += w.cross(p) + dx.tail<3>();
        }
    }
    std::vector<double> errors;
    std::size_t on_box = 0;
    for (const Vector3d& p : points) {
        errors.push_back(surface_distance(p));
        on_box += p.y() > 0.1 ? 1u : 0u;
    }
    std::sort(errors.begin(), errors.end());
    MESSAGE("median error, mm: ", errors[errors.size() / 2] * 1000.0,
            ", p90: ", errors[errors.size() * 9 / 10] * 1000.0);
    CHECK(errors[errors.size() / 2] < 0.002);
    CHECK(errors[errors.size() * 9 / 10] < 0.008);
    CHECK(on_box > 100);
}

TEST_CASE("photo reconstruct: rejects unusable input") {
    using camlidar::CoreError;
    const auto blank = render(14, false);
    const auto failed = camlidar::capture::reconstruct_photos(blank, small_config());
    REQUIRE_FALSE(failed.is_ok());
    CHECK(failed.error().code == CoreError::Unsupported);

    const std::vector<PhotoFrame> few(blank.begin(), blank.begin() + 5);
    const auto short_input = camlidar::capture::reconstruct_photos(few, small_config());
    REQUIRE_FALSE(short_input.is_ok());
    CHECK(short_input.error().code == CoreError::InvalidArgument);

    PhotoReconstructControl control;
    control.cancel.store(true);
    const auto stopped =
        camlidar::capture::reconstruct_photos(blank, small_config(), nullptr, &control);
    REQUIRE_FALSE(stopped.is_ok());
    CHECK(stopped.error().code == CoreError::Cancelled);
}
