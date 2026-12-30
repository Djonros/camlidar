// Photo reconstruction on a rendered scene: a textured box on a textured
// floor, seen from an arc. The input gets the errors measured on a phone
// (camera centers ~1 cm off, 1-2 deg rotation, focal length 15 % short), the
// mesh must still land on the true surfaces.

#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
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

// Similarity that brings the points onto the known surfaces. The scale is
// free: it comes from the priors, whose camera path is off by a few percent.
Eigen::Affine3d fit_to_scene(std::vector<Vector3d> points) {
    Eigen::Affine3d total = Eigen::Affine3d::Identity();
    for (int it = 0; it < 60; ++it) {
        Eigen::Matrix<double, 7, 7> h = Eigen::Matrix<double, 7, 7>::Identity() * 1e-6;
        Eigen::Matrix<double, 7, 1> g = Eigen::Matrix<double, 7, 1>::Zero();
        for (const Vector3d& p : points) {
            const double d = surface_distance(p);
            Vector3d n;
            for (int a = 0; a < 3; ++a) {
                n[a] = (surface_distance(p + Vector3d::Unit(a) * 1e-5) - d) / 1e-5;
            }
            const double w = 1.0 / (1.0 + d * d / 2.5e-5);
            Eigen::Matrix<double, 7, 1> j;
            j << p.cross(n), n, n.dot(p);
            h += w * j * j.transpose();
            g += w * d * j;
        }
        const Eigen::Matrix<double, 7, 1> dx = -h.ldlt().solve(g);
        const Vector3d w = dx.head<3>();
        Eigen::Affine3d step = Eigen::Affine3d::Identity();
        if (w.norm() > 1e-12) {
            step.linear() = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
        }
        step.linear() *= 1.0 + dx[6];
        step.translation() = dx.segment<3>(3);
        for (Vector3d& p : points) {
            p = step * p;
        }
        total = step * total;
    }
    return total;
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
        std::vector<std::uint32_t> argb(static_cast<std::size_t>(kW) * kH);
        for (int v = 0; v < kH; ++v) {
            for (int u = 0; u < kW; ++u) {
                const Vector3d d = r.transpose() * Vector3d((u + 0.5 - kW / 2) / kFocal,
                                                            (v + 0.5 - kH / 2) / kFocal, 1.0);
                const double t = trace(eye, d);
                const double g =
                    textured && t < 5.0 ? 20.0 + 215.0 * texture(eye + d * t) : 90.0;
                // The box is orange, the floor grey.
                const bool box = t < 5.0 && (eye + d * t).y() > 1e-6;
                const auto level = static_cast<std::uint32_t>(std::clamp(g, 0.0, 255.0));
                argb[static_cast<std::size_t>(v) * kW + static_cast<std::size_t>(u)] =
                    0xFF000000u | (level << 16) | ((box ? level / 2 : level) << 8) |
                    (box ? level / 8 : level);
            }
        }
        f.set_argb(argb.data(), kW, kH);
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
    config.object_views = 12;
    config.object_pixels = 60000;
    return config;
}

}  // namespace

TEST_CASE("photo reconstruct: recovers focal, poses and shape from bad priors") {
    const auto frames = render(20, true);
    PhotoReconstructStats stats;
    PhotoReconstructControl control;
    camlidar::geometry::Mesh scene;
    const auto mesh =
        camlidar::capture::reconstruct_photos(frames, small_config(), &stats, &control, &scene);
    REQUIRE(mesh.is_ok());
    CHECK(control.permille.load() == 1000);
    CHECK(stats.frames_used == 20);
    CHECK(stats.reprojection_px < 1.0);
    CHECK(std::fabs(stats.focal_refined - kFocal) < 0.03 * kFocal);

    CHECK(stats.object_isolated);

    // The world frame follows the biased priors: align the scene to the known
    // surfaces first, then apply the same motion to the object.
    std::vector<Vector3d> points;
    for (std::size_t i = 0; i < scene.vertex_count(); i += 5) {
        points.push_back(scene.vertices()[i].position.cast<double>());
    }
    REQUIRE(points.size() > 500);
    const Eigen::Affine3d align = fit_to_scene(points);
    const double scale = std::cbrt(align.linear().determinant());
    MESSAGE("scale correction: ", scale);
    CHECK(std::fabs(scale - 1.0) < 0.04);
    std::vector<double> errors;
    for (const Vector3d& p : points) {
        errors.push_back(surface_distance(align * p));
    }
    std::sort(errors.begin(), errors.end());
    MESSAGE("scene median error, mm: ", errors[errors.size() / 2] * 1000.0,
            ", p90: ", errors[errors.size() * 9 / 10] * 1000.0);
    CHECK(errors[errors.size() / 2] < 0.002);
    CHECK(errors[errors.size() * 9 / 10] < 0.008);

    // The returned mesh is the box alone: no floor around it, full height,
    // finer than the scene.
    const auto& m = mesh.value();
    errors.clear();
    Vector3d lo = Vector3d::Constant(1e9);
    Vector3d hi = Vector3d::Constant(-1e9);
    double top = 0.0;
    for (std::size_t i = 0; i < m.vertex_count(); ++i) {
        const Vector3d p = align * m.vertices()[i].position.cast<double>();
        if (p.z() > 0.0 && p.y() > 0.02) {  // the side the cameras saw
            errors.push_back(surface_distance(p));
            top = std::max(top, p.y());
        }
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
    std::sort(errors.begin(), errors.end());
    MESSAGE("object median error, mm: ", errors[errors.size() / 2] * 1000.0,
            ", p90: ", errors[errors.size() * 9 / 10] * 1000.0, ", voxel, mm: ",
            stats.voxel_m * 1000.0);
    CHECK(errors[errors.size() / 2] < 0.0015);
    CHECK(errors[errors.size() * 9 / 10] < 0.005);
    CHECK(lo.x() > -kBoxHalf.x() - 0.025);
    CHECK(hi.x() < kBoxHalf.x() + 0.025);
    CHECK(hi.z() < kBoxHalf.z() + 0.025);
    CHECK(lo.y() < 0.015);
    CHECK(std::fabs(top - 2.0 * kBoxHalf.y()) < 0.01);

    // Closed: every edge joins exactly two triangles, in opposite directions.
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;
    for (std::size_t k = 0; k < 3 * m.triangle_count(); ++k) {
        edges.emplace_back(m.indices()[k], m.indices()[k % 3 == 2 ? k - 2 : k + 1]);
    }
    std::sort(edges.begin(), edges.end());
    CHECK(std::adjacent_find(edges.begin(), edges.end()) == edges.end());
    std::size_t open_edges = 0;
    for (const auto& [a, b] : edges) {
        open_edges +=
            std::binary_search(edges.begin(), edges.end(), std::make_pair(b, a)) ? 0u : 1u;
    }
    CHECK(open_edges == 0);
    CHECK(stats.completed_share > 0.05);  // the back was never photographed
    CHECK(stats.completed_share < 0.7);

    // Colours: where the cameras saw the box, it is orange.
    REQUIRE(m.has_colors());
    std::size_t seen = 0;
    std::size_t orange = 0;
    for (std::size_t i = 0; i < m.vertex_count(); ++i) {
        const Vector3d p = align * m.vertices()[i].position.cast<double>();
        if (p.z() > 0.0 && p.y() > 0.02) {
            ++seen;
            orange += m.colors()[3 * i] > m.colors()[3 * i + 2] + 25 ? 1u : 0u;
        }
    }
    MESSAGE("orange share: ", static_cast<double>(orange) / static_cast<double>(seen),
            ", completed: ", stats.completed_share);
    CHECK(orange * 100 > seen * 95);

    // Switched off, the whole scene comes back.
    PhotoReconstructConfig whole = small_config();
    whole.isolate_object = false;
    const auto all = camlidar::capture::reconstruct_photos(frames, whole, &stats);
    REQUIRE(all.is_ok());
    CHECK_FALSE(stats.object_isolated);
    CHECK(all.value().vertex_count() == scene.vertex_count());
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
