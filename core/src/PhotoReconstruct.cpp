#include "camlidar/capture/PhotoReconstruct.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <numeric>
#include <random>
#include <thread>
#include <utility>

#include <Eigen/Dense>

#include "camlidar/capture/MeshCleanup.h"
#include "camlidar/capture/SurfaceExtractor.h"
#include "camlidar/capture/TsdfVolume.h"

namespace camlidar {
namespace capture {

namespace {

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Plane = std::vector<float>;
using Mat63 = Eigen::Matrix<double, 6, 3>;
using Mat93 = Eigen::Matrix<double, 9, 3>;

std::size_t sz(int v) noexcept { return static_cast<std::size_t>(v); }

// Runs fn(i) for i in [0, count) on a small pool; items must be independent.
template <typename Fn>
void parallel_for(std::size_t count, std::uint32_t threads, const Fn& fn) {
    std::atomic<std::size_t> next{0};
    const auto worker = [&] {
        for (std::size_t i = next++; i < count; i = next++) {
            fn(i);
        }
    };
    std::vector<std::thread> pool;
    for (std::uint32_t t = 1; t < threads; ++t) {
        pool.emplace_back(worker);
    }
    worker();
    for (std::thread& t : pool) {
        t.join();
    }
}

struct Keypoint {
    float x = 0.0f;
    float y = 0.0f;
    std::array<std::uint64_t, 4> bits{};
};

struct View {
    const PhotoFrame* photo = nullptr;
    Matrix3d r = Matrix3d::Identity();  // world -> camera
    Vector3d t = Vector3d::Zero();
    Matrix3d r_prior = Matrix3d::Identity();
    Vector3d center_prior = Vector3d::Zero();
    std::vector<Keypoint> keypoints;

    [[nodiscard]] Vector3d center() const { return -(r.transpose() * t); }
};

// Shared camera: x_d = x * (1 + k1 r^2) in normalized coordinates.
struct Camera {
    int width = 0;
    int height = 0;
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double k1 = 0.0;

    [[nodiscard]] Vector2d project(const Vector3d& p) const {
        const double a = p.x() / p.z();
        const double b = p.y() / p.z();
        const double d = 1.0 + k1 * (a * a + b * b);
        return {fx * a * d + cx, fy * b * d + cy};
    }
};

struct Observation {
    int view = 0;
    double x = 0.0;
    double y = 0.0;
};

Matrix3d skew(const Vector3d& v) {
    Matrix3d m;
    m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return m;
}

Matrix3d rotation_exp(const Vector3d& w) {
    const double angle = w.norm();
    if (angle < 1e-12) {
        return Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, w / angle).toRotationMatrix();
}

// ---- 1. features ------------------------------------------------------------

// 1-4-6-4-1 blur (unnormalized factor 1/256 applied when `normalize`).
void blur5(Plane& img, int w, int h, bool normalize) {
    Plane tmp(img.size(), 0.0f);
    for (int y = 0; y < h; ++y) {
        const float* s = &img[sz(y * w)];
        for (int x = 0; x < w; ++x) {
            const auto at = [&](int i) { return s[std::clamp(i, 0, w - 1)]; };
            tmp[sz(y * w + x)] = at(x - 2) + 4.0f * at(x - 1) + 6.0f * at(x) +
                                 4.0f * at(x + 1) + at(x + 2);
        }
    }
    const float scale = normalize ? 1.0f / 256.0f : 1.0f;
    for (int y = 0; y < h; ++y) {
        const auto row = [&](int i) { return &tmp[sz(std::clamp(i, 0, h - 1) * w)]; };
        const float* a = row(y - 2);
        const float* b = row(y - 1);
        const float* c = row(y);
        const float* d = row(y + 1);
        const float* e = row(y + 2);
        for (int x = 0; x < w; ++x) {
            img[sz(y * w + x)] =
                scale * (a[x] + 4.0f * b[x] + 6.0f * c[x] + 4.0f * d[x] + e[x]);
        }
    }
}

constexpr int kFeatureCell = 48;
constexpr int kFeatureBorder = 22;  // descriptor reach (14 * sqrt 2) + 2
constexpr int kFeaturesPerCell = 9;

// Fixed descriptor sampling pattern. Own generator: std distributions are
// not identical across standard libraries.
std::vector<std::array<float, 4>> make_pattern() {
    std::uint32_t state = 0x2545F491u;
    const auto uniform = [&state] {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state >> 8) / 16777216.0f;
    };
    const auto bell = [&] {  // roughly normal, sigma 6.5, bounded
        float s = 0.0f;
        for (int i = 0; i < 6; ++i) {
            s += uniform();
        }
        return std::clamp((s - 3.0f) * 9.2f, -14.0f, 14.0f);
    };
    std::vector<std::array<float, 4>> pattern(256);
    for (auto& p : pattern) {
        for (float& v : p) {
            v = bell();
        }
    }
    return pattern;
}

void detect_features(View& view, const Camera& cam,
                     const std::vector<std::array<float, 4>>& pattern) {
    const int w = cam.width;
    const int h = cam.height;
    Plane img(view.photo->gray.begin(), view.photo->gray.end());
    blur5(img, w, h, true);
    Plane xx(img.size(), 0.0f);
    Plane yy(img.size(), 0.0f);
    Plane xy(img.size(), 0.0f);
    for (int y = 1; y < h - 1; ++y) {
        for (int x = 1; x < w - 1; ++x) {
            const std::size_t i = sz(y * w + x);
            const float gx = (img[i + 1] - img[i - 1]) * 0.5f;
            const float gy = (img[i + sz(w)] - img[i - sz(w)]) * 0.5f;
            xx[i] = gx * gx;
            yy[i] = gy * gy;
            xy[i] = gx * gy;
        }
    }
    blur5(xx, w, h, false);
    blur5(yy, w, h, false);
    blur5(xy, w, h, false);
    Plane score(img.size());
    for (std::size_t i = 0; i < score.size(); ++i) {
        const float d = xx[i] - yy[i];
        score[i] = 0.5f * (xx[i] + yy[i] - std::sqrt(d * d + 4.0f * xy[i] * xy[i]));
    }

    const Vector3d down = view.r * Vector3d(0.0, -1.0, 0.0);
    constexpr float kMinScore = 200.0f;
    for (int cy = kFeatureBorder; cy < h - kFeatureBorder; cy += kFeatureCell) {
        for (int cx = kFeatureBorder; cx < w - kFeatureBorder; cx += kFeatureCell) {
            std::vector<std::pair<float, int>> found;
            for (int y = cy; y < std::min(cy + kFeatureCell, h - kFeatureBorder); ++y) {
                for (int x = cx; x < std::min(cx + kFeatureCell, w - kFeatureBorder); ++x) {
                    const float s = score[sz(y * w + x)];
                    if (s < kMinScore) {
                        continue;
                    }
                    bool peak = true;
                    for (int oy = -3; oy <= 3 && peak; ++oy) {
                        for (int ox = -3; ox <= 3; ++ox) {
                            if ((ox != 0 || oy != 0) &&
                                score[sz((y + oy) * w + x + ox)] >= s) {
                                peak = false;
                                break;
                            }
                        }
                    }
                    if (peak) {
                        found.emplace_back(-s, y * w + x);
                    }
                }
            }
            std::sort(found.begin(), found.end());
            found.resize(std::min(found.size(), sz(kFeaturesPerCell)));
            for (const auto& [neg, i] : found) {
                const auto offset = [](float a, float b, float c) {
                    const float d = a - 2.0f * b + c;
                    return d < 0.0f ? std::clamp(0.5f * (a - c) / d, -0.5f, 0.5f) : 0.0f;
                };
                Keypoint kp;
                kp.x = static_cast<float>(i % w) +
                       offset(score[sz(i - 1)], score[sz(i)], score[sz(i + 1)]);
                kp.y = static_cast<float>(i / w) +
                       offset(score[sz(i - w)], score[sz(i)], score[sz(i + w)]);
                // Image direction of gravity at this pixel.
                double gx = down.x() - (static_cast<double>(kp.x) - cam.cx) / cam.fx * down.z();
                double gy = down.y() - (static_cast<double>(kp.y) - cam.cy) / cam.fy * down.z();
                const double n = std::hypot(gx, gy);
                if (n < 1e-6) {
                    gx = 1.0;
                    gy = 0.0;
                } else {
                    gx /= n;
                    gy /= n;
                }
                const float c = static_cast<float>(gx);
                const float s = static_cast<float>(gy);
                const auto sample = [&](float u, float v) {
                    const int px = static_cast<int>(std::lround(kp.x + u * c - v * s));
                    const int py = static_cast<int>(std::lround(kp.y + u * s + v * c));
                    return img[sz(py * w + px)];
                };
                for (std::size_t b = 0; b < pattern.size(); ++b) {
                    const auto& p = pattern[b];
                    if (sample(p[0], p[1]) < sample(p[2], p[3])) {
                        kp.bits[b >> 6] |= std::uint64_t{1} << (b & 63u);
                    }
                }
                view.keypoints.push_back(kp);
            }
        }
    }
}

// ---- 2. matching ------------------------------------------------------------

using MatchList = std::vector<std::pair<int, int>>;

std::vector<int> best_matches(const std::vector<Keypoint>& from,
                              const std::vector<Keypoint>& to, const Matrix3d& f,
                              double gate_px) {
    std::vector<int> out(from.size(), -1);
    for (std::size_t i = 0; i < from.size(); ++i) {
        Vector3d line = f * Vector3d(static_cast<double>(from[i].x),
                                     static_cast<double>(from[i].y), 1.0);
        const double n = std::hypot(line.x(), line.y());
        if (n < 1e-12) {
            continue;
        }
        line /= n;
        int first = 999;
        int second = 999;
        int index = -1;
        for (std::size_t j = 0; j < to.size(); ++j) {
            if (std::fabs(line.x() * static_cast<double>(to[j].x) +
                          line.y() * static_cast<double>(to[j].y) + line.z()) > gate_px) {
                continue;
            }
            int d = 0;
            for (std::size_t k = 0; k < 4; ++k) {
                d += std::popcount(from[i].bits[k] ^ to[j].bits[k]);
            }
            if (d < first) {
                second = first;
                first = d;
                index = static_cast<int>(j);
            } else if (d < second) {
                second = d;
            }
        }
        if (first < 60 && first * 5 < second * 4) {
            out[i] = index;
        }
    }
    return out;
}

MatchList match_pair(const View& a, const View& b, const Camera& cam, std::uint32_t seed) {
    const Matrix3d r = b.r * a.r.transpose();
    const Vector3d t = b.t - r * a.t;
    Matrix3d k_inv;
    k_inv << 1.0 / cam.fx, 0.0, -cam.cx / cam.fx, 0.0, 1.0 / cam.fy, -cam.cy / cam.fy, 0.0,
        0.0, 1.0;
    const Matrix3d f = k_inv.transpose() * skew(t) * r * k_inv;
    const double gate = 0.047 * cam.width;
    const std::vector<int> ab = best_matches(a.keypoints, b.keypoints, f, gate);
    const std::vector<int> ba = best_matches(b.keypoints, a.keypoints, f.transpose(), gate);
    MatchList matches;
    for (std::size_t i = 0; i < ab.size(); ++i) {
        if (ab[i] >= 0 && ba[sz(ab[i])] == static_cast<int>(i)) {
            matches.emplace_back(static_cast<int>(i), ab[i]);
        }
    }
    if (matches.size() < 20) {
        return {};
    }
    const auto ray = [&](const Keypoint& kp) {
        return Vector3d((static_cast<double>(kp.x) - cam.cx) / cam.fx,
                        (static_cast<double>(kp.y) - cam.cy) / cam.fy, 1.0);
    };
    std::mt19937 rng(seed);
    const double threshold = 1.5 / cam.fx;
    std::vector<char> best_inliers;
    std::size_t best_count = 0;
    std::vector<char> inliers(matches.size());
    for (int it = 0; it < 300; ++it) {
        Eigen::Matrix<double, 9, 9> normal = Eigen::Matrix<double, 9, 9>::Zero();
        for (int s = 0; s < 8; ++s) {
            const auto& m = matches[rng() % matches.size()];
            const Vector3d p = ray(a.keypoints[sz(m.first)]);
            const Vector3d q = ray(b.keypoints[sz(m.second)]);
            Eigen::Matrix<double, 9, 1> row;
            row << q.x() * p, q.y() * p, q.z() * p;
            normal += row * row.transpose();
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 9, 9>> eig(normal);
        const Eigen::Matrix<double, 9, 1> e = eig.eigenvectors().col(0);
        Matrix3d em;
        em << e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8];
        const Eigen::JacobiSVD<Matrix3d> svd(em, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const Vector3d sv(svd.singularValues()[0], svd.singularValues()[1], 0.0);
        em = svd.matrixU() * sv.asDiagonal() * svd.matrixV().transpose();
        std::size_t count = 0;
        for (std::size_t i = 0; i < matches.size(); ++i) {
            const Vector3d p = ray(a.keypoints[sz(matches[i].first)]);
            const Vector3d q = ray(b.keypoints[sz(matches[i].second)]);
            const Vector3d lq = em * p;
            const Vector3d lp = em.transpose() * q;
            const double d = q.dot(lq);
            const double den = lq.head<2>().squaredNorm() + lp.head<2>().squaredNorm();
            inliers[i] = d * d < threshold * threshold * den ? 1 : 0;
            count += inliers[i] != 0 ? 1u : 0u;
        }
        if (count > best_count) {
            best_count = count;
            best_inliers = inliers;
        }
    }
    if (best_count < 25) {
        return {};
    }
    MatchList kept;
    for (std::size_t i = 0; i < matches.size(); ++i) {
        if (best_inliers[i] != 0) {
            kept.push_back(matches[i]);
        }
    }
    return kept;
}

// ---- 3. bundle adjustment ---------------------------------------------------

struct Bundle {
    std::vector<View>& views;
    Camera& cam;
    std::vector<std::vector<Observation>> tracks;
    std::vector<Vector3d> points;
    std::vector<char> alive;

    void triangulate() {
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            Matrix3d a = Matrix3d::Identity() * 1e-9;
            Vector3d b = Vector3d::Zero();
            for (const Observation& o : tracks[i]) {
                const View& v = views[sz(o.view)];
                const Vector3d d = v.r.transpose() *
                                   Vector3d((o.x - cam.cx) / cam.fx, (o.y - cam.cy) / cam.fy, 1.0)
                                       .normalized();
                const Matrix3d m = Matrix3d::Identity() - d * d.transpose();
                a += m;
                b += m * v.center();
            }
            points[i] = a.ldlt().solve(b);
            alive[i] = points[i].allFinite() ? 1 : 0;
        }
    }

    [[nodiscard]] double error(const Observation& o, const Vector3d& x) const {
        const View& v = views[sz(o.view)];
        const Vector3d p = v.r * x + v.t;
        if (p.z() < 0.05) {
            return 1e6;
        }
        return (cam.project(p) - Vector2d(o.x, o.y)).norm();
    }

    void prune(double limit_px) {
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            for (const Observation& o : tracks[i]) {
                if (alive[i] != 0 && !(error(o, points[i]) <= limit_px)) {
                    alive[i] = 0;
                }
            }
        }
    }

    [[nodiscard]] double cost(double loss_px, double sigma_t, double sigma_r) const {
        double sum = 0.0;
        for (std::size_t i = 0; i < tracks.size(); ++i) {
            if (alive[i] == 0) {
                continue;
            }
            for (const Observation& o : tracks[i]) {
                const double e = std::min(error(o, points[i]), 1e4) / loss_px;
                sum += loss_px * loss_px * std::log1p(e * e);
            }
        }
        for (const View& v : views) {
            sum += (v.center() - v.center_prior).squaredNorm() / (sigma_t * sigma_t);
            const double a = Eigen::AngleAxisd(v.r * v.r_prior.transpose()).angle();
            sum += a * a / (sigma_r * sigma_r);
        }
        return sum;
    }

    // Levenberg-Marquardt with a Schur complement over the points. Unknowns:
    // 6 per view (rotation, translation) plus fx, fy, k1.
    void solve(int iterations, double loss_px, double sigma_t, double sigma_r,
               const std::atomic<bool>* cancel) {
        const Eigen::Index cam_at = static_cast<Eigen::Index>(6 * views.size());
        const Eigen::Index size = cam_at + 3;
        double lambda = 1e-4;
        double last = cost(loss_px, sigma_t, sigma_r);
        std::vector<Matrix3d> v_inv(tracks.size());
        std::vector<Vector3d> g_point(tracks.size());
        std::vector<std::vector<Mat93>> cross(tracks.size());
        for (int it = 0; it < iterations; ++it) {
            if (cancel != nullptr && cancel->load()) {
                return;
            }
            Eigen::MatrixXd s = Eigen::MatrixXd::Zero(size, size);
            Eigen::VectorXd g = Eigen::VectorXd::Zero(size);
            for (std::size_t i = 0; i < tracks.size(); ++i) {
                if (alive[i] != 0) {
                    accumulate(i, loss_px, lambda, cam_at, s, g, v_inv[i], g_point[i], cross[i]);
                }
            }
            for (std::size_t i = 0; i < views.size(); ++i) {
                const View& v = views[i];
                const Eigen::Index at = static_cast<Eigen::Index>(6 * i);
                Eigen::Matrix<double, 3, 6> j;
                j.block<3, 3>(0, 0) = -v.r.transpose() * skew(v.t);
                j.block<3, 3>(0, 3) = -v.r.transpose();
                const double wt = 1.0 / (sigma_t * sigma_t);
                const double wr = 1.0 / (sigma_r * sigma_r);
                s.block<6, 6>(at, at) += wt * j.transpose() * j;
                g.segment<6>(at) += wt * j.transpose() * (v.center() - v.center_prior);
                s.block<3, 3>(at, at).diagonal().array() += wr;
                const Eigen::AngleAxisd a(v.r * v.r_prior.transpose());
                g.segment<3>(at) += wr * a.angle() * a.axis();
            }
            s.diagonal() *= 1.0 + lambda;
            const Eigen::VectorXd dx = -s.ldlt().solve(g);
            if (!dx.allFinite()) {
                return;
            }

            std::vector<std::pair<Matrix3d, Vector3d>> old_poses;
            old_poses.reserve(views.size());
            for (const View& v : views) {
                old_poses.emplace_back(v.r, v.t);
            }
            const std::vector<Vector3d> old_points = points;
            const Camera old_cam = cam;
            for (std::size_t i = 0; i < views.size(); ++i) {
                const Eigen::Index at = static_cast<Eigen::Index>(6 * i);
                views[i].r = rotation_exp(dx.segment<3>(at)) * views[i].r;
                views[i].t += dx.segment<3>(at + 3);
            }
            cam.fx += dx[cam_at];
            cam.fy += dx[cam_at + 1];
            cam.k1 += dx[cam_at + 2];
            for (std::size_t i = 0; i < tracks.size(); ++i) {
                if (alive[i] == 0) {
                    continue;
                }
                Vector3d y = g_point[i];
                for (std::size_t k = 0; k < tracks[i].size(); ++k) {
                    Eigen::Matrix<double, 9, 1> e;
                    e << dx.segment<6>(6 * tracks[i][k].view), dx.tail<3>();
                    y += cross[i][k].transpose() * e;
                }
                points[i] -= v_inv[i] * y;
            }
            const double now = cost(loss_px, sigma_t, sigma_r);
            if (now < last) {
                const bool converged = last - now < 1e-5 * last;
                last = now;
                lambda = std::max(lambda * 0.3, 1e-9);
                if (converged) {
                    return;
                }
            } else {
                for (std::size_t i = 0; i < views.size(); ++i) {
                    views[i].r = old_poses[i].first;
                    views[i].t = old_poses[i].second;
                }
                points = old_points;
                cam = old_cam;
                lambda *= 8.0;
                if (lambda > 1e4) {
                    return;
                }
            }
        }
    }

private:
    void accumulate(std::size_t i, double loss_px, double lambda, Eigen::Index cam_at,
                    Eigen::MatrixXd& s, Eigen::VectorXd& g, Matrix3d& v_inv, Vector3d& g_point,
                    std::vector<Mat93>& cross) const {
        const auto& track = tracks[i];
        Matrix3d v = Matrix3d::Identity() * 1e-6;
        Vector3d b = Vector3d::Zero();
        cross.assign(track.size(), Mat93::Zero());
        Matrix3d cross_cam = Matrix3d::Zero();
        for (std::size_t k = 0; k < track.size(); ++k) {
            const Observation& o = track[k];
            const View& view = views[sz(o.view)];
            const Vector3d rx = view.r * points[i];
            const Vector3d p = rx + view.t;
            if (p.z() < 0.05) {
                continue;
            }
            const double z = 1.0 / p.z();
            const double x = p.x() * z;
            const double y = p.y() * z;
            const double r2 = x * x + y * y;
            const double d = 1.0 + cam.k1 * r2;
            const Vector2d res(cam.fx * x * d + cam.cx - o.x, cam.fy * y * d + cam.cy - o.y);
            Eigen::Matrix2d dist;
            dist << cam.fx * (d + 2.0 * cam.k1 * x * x), cam.fx * 2.0 * cam.k1 * x * y,
                cam.fy * 2.0 * cam.k1 * x * y, cam.fy * (d + 2.0 * cam.k1 * y * y);
            Eigen::Matrix<double, 2, 3> persp;
            persp << z, 0.0, -x * z, 0.0, z, -y * z;
            const Eigen::Matrix<double, 2, 3> jx = dist * persp;
            Eigen::Matrix<double, 2, 9> j;
            j.block<2, 3>(0, 0) = -jx * skew(rx);
            j.block<2, 3>(0, 3) = jx;
            j.block<2, 3>(0, 6) << x * d, 0.0, cam.fx * x * r2, 0.0, y * d, cam.fy * y * r2;
            const Eigen::Matrix<double, 2, 3> jp = jx * view.r;
            const double w = 1.0 / (1.0 + res.squaredNorm() / (loss_px * loss_px));
            const Eigen::Matrix<double, 9, 9> u = w * j.transpose() * j;
            const Eigen::Matrix<double, 9, 1> gu = w * j.transpose() * res;
            const Eigen::Index at = 6 * o.view;
            s.block<6, 6>(at, at) += u.block<6, 6>(0, 0);
            s.block<6, 3>(at, cam_at) += u.block<6, 3>(0, 6);
            s.block<3, 6>(cam_at, at) += u.block<3, 6>(6, 0);
            s.block<3, 3>(cam_at, cam_at) += u.block<3, 3>(6, 6);
            g.segment<6>(at) += gu.head<6>();
            g.segment<3>(cam_at) += gu.tail<3>();
            cross[k] = w * j.transpose() * jp;
            cross_cam += cross[k].block<3, 3>(6, 0);
            v += w * jp.transpose() * jp;
            b += w * jp.transpose() * res;
        }
        v.diagonal() *= 1.0 + lambda;
        v_inv = v.inverse();
        g_point = b;
        const Vector3d vb = v_inv * b;
        for (std::size_t k = 0; k < track.size(); ++k) {
            const Eigen::Index at = 6 * track[k].view;
            const Mat63 pose = cross[k].topRows<6>();
            const Mat63 y = pose * v_inv;
            g.segment<6>(at) -= pose * vb;
            for (std::size_t l = 0; l < track.size(); ++l) {
                s.block<6, 6>(at, 6 * track[l].view) -=
                    y * cross[l].topRows<6>().transpose();
            }
            const Mat63 yc = y * cross_cam.transpose();
            s.block<6, 3>(at, cam_at) -= yc;
            s.block<3, 6>(cam_at, at) -= yc.transpose();
        }
        s.block<3, 3>(cam_at, cam_at) -= cross_cam * v_inv * cross_cam.transpose();
        g.segment<3>(cam_at) -= cross_cam * vb;
    }
};

// Point closest to all optical axes: what the user walked around.
Vector3d look_at_point(const std::vector<View>& views) {
    Matrix3d a = Matrix3d::Identity() * 1e-9;
    Vector3d b = Vector3d::Zero();
    for (const View& v : views) {
        const Vector3d axis = v.r.row(2).transpose();
        const Matrix3d m = Matrix3d::Identity() - axis * axis.transpose();
        a += m;
        b += m * v.center();
    }
    return a.ldlt().solve(b);
}

// ---- 4. plane sweep ---------------------------------------------------------

constexpr int kPlanes = 112;
constexpr int kPatch = 3;  // NCC window radius

struct DepthView {
    const View* view = nullptr;
    double cx = 0.0;  // principal point; differs per view for crops
    double cy = 0.0;
    double near_m = 0.0;
    double far_m = 0.0;
    Plane gray;
    Plane depth;     // 0 = no estimate
    Plane filtered;  // NaN = rejected
};

struct Sweep {
    int w = 0;
    int h = 0;
    double fx = 0.0;
    double fy = 0.0;
    double tolerance = 0.012;  // cross-check, share of the depth
    Plane window;  // pixels inside the NCC window (smaller at borders)

    [[nodiscard]] static double depth_at(const DepthView& v, double plane) {
        const double a = 1.0 / v.far_m;
        return 1.0 / (a + (1.0 / v.near_m - a) * plane / (kPlanes - 1));
    }

    void box_sum(const Plane& src, Plane& out) const {
        Plane tmp(src.size());
        for (int y = 0; y < h; ++y) {
            float sum = 0.0f;
            for (int x = -kPatch; x < w; ++x) {
                if (x + kPatch < w) {
                    sum += src[sz(y * w + x + kPatch)];
                }
                if (x - kPatch - 1 >= 0) {
                    sum -= src[sz(y * w + x - kPatch - 1)];
                }
                if (x >= 0) {
                    tmp[sz(y * w + x)] = sum;
                }
            }
        }
        Plane column(sz(w), 0.0f);
        out.resize(src.size());
        for (int y = -kPatch; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                float& c = column[sz(x)];
                if (y + kPatch < h) {
                    c += tmp[sz((y + kPatch) * w + x)];
                }
                if (y - kPatch - 1 >= 0) {
                    c -= tmp[sz((y - kPatch - 1) * w + x)];
                }
                if (y >= 0) {
                    out[sz(y * w + x)] = c;
                }
            }
        }
    }

    void run(DepthView& ref, const std::vector<const DepthView*>& sources) const;
    void aggregate(const Plane& gray, const std::vector<std::uint8_t>& cost,
                   std::vector<std::uint16_t>& total) const;
    void cross_check(DepthView& ref, const std::vector<const DepthView*>& others) const;
};

void Sweep::run(DepthView& ref, const std::vector<const DepthView*>& sources) const {
    const std::size_t n = sz(w * h);
    ref.depth.assign(n, 0.0f);
    if (sources.empty()) {
        return;
    }
    Plane tmp(n);
    Plane mean_a;
    Plane sq_a;
    box_sum(ref.gray, mean_a);
    for (std::size_t i = 0; i < n; ++i) {
        tmp[i] = ref.gray[i] * ref.gray[i];
    }
    box_sum(tmp, sq_a);

    std::vector<std::uint8_t> cost(n * sz(kPlanes));
    Plane warped(n);
    std::vector<char> valid(n);
    Plane mean_b;
    Plane sq_b;
    Plane prod;
    Plane best(n);
    Plane second(n);
    Matrix3d k_inv;
    k_inv << 1.0 / fx, 0.0, -ref.cx / fx, 0.0, 1.0 / fy, -ref.cy / fy, 0.0, 0.0, 1.0;
    for (int plane = 0; plane < kPlanes; ++plane) {
        std::fill(best.begin(), best.end(), 1.0f);
        std::fill(second.begin(), second.end(), 1.0f);
        const double depth = depth_at(ref, plane);
        for (const DepthView* src : sources) {
            const Matrix3d r = src->view->r * ref.view->r.transpose();
            const Vector3d t = src->view->t - r * ref.view->t;
            Matrix3d k;
            k << fx, 0.0, src->cx, 0.0, fy, src->cy, 0.0, 0.0, 1.0;
            const Eigen::Matrix3f m = (k * r * k_inv * depth).cast<float>();
            const Eigen::Vector3f o = (k * t).cast<float>() + m.col(2);
            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x) {
                    const std::size_t i = sz(y * w + x);
                    const Eigen::Vector3f p =
                        m.col(0) * static_cast<float>(x) + m.col(1) * static_cast<float>(y) + o;
                    const float u = p.x() / p.z();
                    const float v = p.y() / p.z();
                    if (!(p.z() > 0.0f) || !(u >= 0.0f) || !(v >= 0.0f) ||
                        !(u < static_cast<float>(w - 1)) || !(v < static_cast<float>(h - 1))) {
                        warped[i] = 0.0f;
                        valid[i] = 0;
                        continue;
                    }
                    const int iu = static_cast<int>(u);
                    const int iv = static_cast<int>(v);
                    const float fu = u - static_cast<float>(iu);
                    const float fv = v - static_cast<float>(iv);
                    const float* g = &src->gray[sz(iv * w + iu)];
                    warped[i] = (g[0] * (1.0f - fu) + g[1] * fu) * (1.0f - fv) +
                                (g[w] * (1.0f - fu) + g[w + 1] * fu) * fv;
                    valid[i] = 1;
                }
            }
            box_sum(warped, mean_b);
            for (std::size_t i = 0; i < n; ++i) {
                tmp[i] = warped[i] * warped[i];
            }
            box_sum(tmp, sq_b);
            for (std::size_t i = 0; i < n; ++i) {
                tmp[i] = warped[i] * ref.gray[i];
            }
            box_sum(tmp, prod);
            for (std::size_t i = 0; i < n; ++i) {
                if (valid[i] == 0) {
                    continue;
                }
                const float c = window[i];
                const float va = sq_a[i] - mean_a[i] * mean_a[i] / c;
                const float vb = sq_b[i] - mean_b[i] * mean_b[i] / c;
                const float cov = prod[i] - mean_a[i] * mean_b[i] / c;
                // The noise floor keeps flat patches undecided instead of
                // letting sensor noise pick a plane.
                const float floor = 1.7f * c;
                const float e =
                    0.5f * (1.0f - cov / std::sqrt((va + floor) * (vb + floor)));
                if (e < best[i]) {
                    second[i] = best[i];
                    best[i] = e;
                } else if (e < second[i]) {
                    second[i] = e;
                }
            }
        }
        // The two best sources: one occluded neighbour must not veto.
        for (std::size_t i = 0; i < n; ++i) {
            cost[i * sz(kPlanes) + sz(plane)] = static_cast<std::uint8_t>(
                std::clamp((best[i] + second[i]) * 127.5f, 0.0f, 255.0f));
        }
    }

    std::vector<std::uint16_t> total(cost.size(), 0);
    aggregate(ref.gray, cost, total);
    for (std::size_t i = 0; i < n; ++i) {
        const std::uint16_t* s = &total[i * sz(kPlanes)];
        const int b = static_cast<int>(std::min_element(s, s + kPlanes) - s);
        if (b < 1 || b > kPlanes - 2 || cost[i * sz(kPlanes) + sz(b)] > 90) {
            continue;
        }
        const double l = s[b - 1];
        const double m = s[b];
        const double r = s[b + 1];
        const double curve = l + r - 2.0 * m;
        const double shift = curve > 0.0 ? 0.5 * (l - r) / curve : 0.0;
        ref.depth[i] = static_cast<float>(depth_at(ref, b + shift));
    }
}

// Semi-global smoothing over 8 directions.
void Sweep::aggregate(const Plane& gray, const std::vector<std::uint8_t>& cost,
                      std::vector<std::uint16_t>& total) const {
    constexpr int kDirs[8][2] = {{1, 0},  {-1, 0},  {0, 1},  {0, -1},
                                 {1, 1},  {-1, -1}, {1, -1}, {-1, 1}};
    constexpr int kSmall = 8;
    const std::size_t row = sz(w) * sz(kPlanes);
    std::vector<int> cur(row);
    std::vector<int> prev(row);
    std::vector<int> cur_min(sz(w));
    std::vector<int> prev_min(sz(w));
    for (const auto& dir : kDirs) {
        const int dx = dir[0];
        const int dy = dir[1];
        for (int yy = 0; yy < h; ++yy) {
            const int y = dy >= 0 ? yy : h - 1 - yy;
            for (int xx = 0; xx < w; ++xx) {
                const int x = dx >= 0 ? xx : w - 1 - xx;
                const std::size_t i = sz(y * w + x);
                const std::uint8_t* c = &cost[i * sz(kPlanes)];
                int* out = &cur[sz(x) * sz(kPlanes)];
                int low = std::numeric_limits<int>::max();
                const int px = x - dx;
                const int py = y - dy;
                if (px < 0 || px >= w || py < 0 || py >= h) {
                    for (int p = 0; p < kPlanes; ++p) {
                        out[p] = c[p];
                        low = std::min(low, out[p]);
                    }
                } else {
                    const int* from =
                        dy != 0 ? &prev[sz(px) * sz(kPlanes)] : &cur[sz(px) * sz(kPlanes)];
                    const int base = dy != 0 ? prev_min[sz(px)] : cur_min[sz(px)];
                    const int step =
                        static_cast<int>(std::fabs(gray[i] - gray[sz(py * w + px)]));
                    const int large = base + std::max(14, 720 / (8 + step));
                    for (int p = 0; p < kPlanes; ++p) {
                        int b = std::min(from[p], large);
                        if (p > 0) {
                            b = std::min(b, from[p - 1] + kSmall);
                        }
                        if (p + 1 < kPlanes) {
                            b = std::min(b, from[p + 1] + kSmall);
                        }
                        out[p] = c[p] + b - base;
                        low = std::min(low, out[p]);
                    }
                }
                cur_min[sz(x)] = low;
                std::uint16_t* sum = &total[i * sz(kPlanes)];
                for (int p = 0; p < kPlanes; ++p) {
                    sum[p] = static_cast<std::uint16_t>(sum[p] + out[p]);
                }
            }
            if (dy != 0) {
                std::swap(cur, prev);
                std::swap(cur_min, prev_min);
            }
        }
    }
}

// Keeps a depth only when at least two other views measured the same surface.
void Sweep::cross_check(DepthView& ref, const std::vector<const DepthView*>& others) const {
    ref.filtered.assign(ref.depth.size(), std::numeric_limits<float>::quiet_NaN());
    const Matrix3d r_inv = ref.view->r.transpose();
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            const std::size_t i = sz(y * w + x);
            const double d = static_cast<double>(ref.depth[i]);
            if (d <= 0.0) {
                continue;
            }
            const Vector3d world =
                r_inv * (Vector3d((x - ref.cx) / fx * d, (y - ref.cy) / fy * d, d) - ref.view->t);
            int agree = 0;
            double sum = d;
            for (const DepthView* o : others) {
                const Vector3d p = o->view->r * world + o->view->t;
                if (p.z() <= 0.0) {
                    continue;
                }
                const double u = p.x() / p.z() * fx + o->cx;
                const double v = p.y() / p.z() * fy + o->cy;
                if (!(u > -0.5) || !(v > -0.5) || !(u < w - 0.5) || !(v < h - 0.5)) {
                    continue;
                }
                const double e = static_cast<double>(
                    o->depth[sz(static_cast<int>(std::lround(v)) * w +
                                static_cast<int>(std::lround(u)))]);
                if (e > 0.0 && std::fabs(e - p.z()) < tolerance * p.z()) {
                    ++agree;
                    sum += d + (e - p.z());
                }
            }
            if (agree >= 2) {
                ref.filtered[i] = static_cast<float>(sum / (agree + 1));
            }
        }
    }
}

// Pinhole view of the photo at depth-map resolution, radial term removed.
Plane undistorted_gray(const PhotoFrame& photo, const Camera& cam, const Sweep& sweep,
                       const DepthView& view) {
    Plane src(photo.gray.begin(), photo.gray.end());
    if (cam.fx > sweep.fx * 1.25) {
        blur5(src, cam.width, cam.height, true);
    }
    Plane out(sz(sweep.w * sweep.h), 0.0f);
    for (int y = 0; y < sweep.h; ++y) {
        for (int x = 0; x < sweep.w; ++x) {
            const Vector2d p = cam.project(
                Vector3d((x - view.cx) / sweep.fx, (y - view.cy) / sweep.fy, 1.0));
            const double u = std::clamp(p.x(), 0.0, cam.width - 1.001);
            const double v = std::clamp(p.y(), 0.0, cam.height - 1.001);
            const int iu = static_cast<int>(u);
            const int iv = static_cast<int>(v);
            const float fu = static_cast<float>(u - iu);
            const float fv = static_cast<float>(v - iv);
            const float* g = &src[sz(iv * cam.width + iu)];
            out[sz(y * sweep.w + x)] =
                (g[0] * (1.0f - fu) + g[1] * fu) * (1.0f - fv) +
                (g[cam.width] * (1.0f - fu) + g[cam.width + 1] * fu) * fv;
        }
    }
    return out;
}

double sight_angle(const Vector3d& target, const View& a, const View& b) {
    const Vector3d u = (a.center() - target).normalized();
    const Vector3d v = (b.center() - target).normalized();
    return std::acos(std::clamp(u.dot(v), -1.0, 1.0));
}

// ---- 5. fusion --------------------------------------------------------------

// Depth of the coarse scene mesh from one view; 0 where nothing or only the
// back of a surface is visible.
Plane render_depth(const geometry::Mesh& mesh, const Sweep& sweep, const DepthView& view) {
    constexpr float kFar = 1e9f;
    Plane depth(sz(sweep.w * sweep.h), kFar);
    std::vector<char> back(depth.size(), 0);
    std::vector<Vector3d> px(mesh.vertex_count());  // u, v, 1 / z
    for (std::size_t i = 0; i < px.size(); ++i) {
        const Vector3d p =
            view.view->r * mesh.vertices()[i].position.cast<double>() + view.view->t;
        px[i] = p.z() > 0.05 ? Vector3d(p.x() / p.z() * sweep.fx + view.cx,
                                        p.y() / p.z() * sweep.fy + view.cy, 1.0 / p.z())
                             : Vector3d(0.0, 0.0, -1.0);
    }
    const std::uint32_t* idx = mesh.indices();
    for (std::size_t t = 0; t < mesh.triangle_count(); ++t) {
        const Vector3d& a = px[idx[3 * t]];
        const Vector3d& b = px[idx[3 * t + 1]];
        const Vector3d& c = px[idx[3 * t + 2]];
        if (a.z() <= 0.0 || b.z() <= 0.0 || c.z() <= 0.0) {
            continue;
        }
        const double area =
            (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
        const double x0 = std::max(std::ceil(std::min({a.x(), b.x(), c.x()})), 0.0);
        const double x1 = std::min(std::floor(std::max({a.x(), b.x(), c.x()})), sweep.w - 1.0);
        const double y0 = std::max(std::ceil(std::min({a.y(), b.y(), c.y()})), 0.0);
        const double y1 = std::min(std::floor(std::max({a.y(), b.y(), c.y()})), sweep.h - 1.0);
        if (std::fabs(area) < 1e-9 || x1 < x0 || y1 < y0) {
            continue;
        }
        for (int y = static_cast<int>(y0); y <= static_cast<int>(y1); ++y) {
            for (int x = static_cast<int>(x0); x <= static_cast<int>(x1); ++x) {
                const double wb =
                    ((x - a.x()) * (c.y() - a.y()) - (y - a.y()) * (c.x() - a.x())) / area;
                const double wc =
                    ((b.x() - a.x()) * (y - a.y()) - (b.y() - a.y()) * (x - a.x())) / area;
                if (wb < 0.0 || wc < 0.0 || wb + wc > 1.0) {
                    continue;
                }
                const float z = static_cast<float>(
                    1.0 / (a.z() + wb * (b.z() - a.z()) + wc * (c.z() - a.z())));
                const std::size_t i = sz(y * sweep.w + x);
                if (z < depth[i]) {
                    depth[i] = z;
                    // Outward winding is counter-clockwise; image Y is down.
                    back[i] = area > 0.0 ? 1 : 0;
                }
            }
        }
    }
    for (std::size_t i = 0; i < depth.size(); ++i) {
        if (back[i] != 0 || depth[i] >= kFar) {
            depth[i] = 0.0f;
        }
    }
    return depth;
}

// Smooth patches carry too little texture at full resolution, yet the coarse
// pass saw them. Take its surface where the fine depth is missing, but not
// near depth steps: coarse outlines are fatter than the object.
void fill_from_scene(const geometry::Mesh& mesh, const Sweep& sweep, DepthView& view) {
    const Plane coarse = render_depth(mesh, sweep, view);
    constexpr int kMargin = 5;
    for (int y = kMargin; y < sweep.h - kMargin; ++y) {
        for (int x = kMargin; x < sweep.w - kMargin; ++x) {
            const std::size_t i = sz(y * sweep.w + x);
            const float d = coarse[i];
            if (std::isfinite(view.filtered[i]) || d <= 0.0f) {
                continue;
            }
            bool flat = true;
            for (int oy = -kMargin; oy <= kMargin && flat; ++oy) {
                for (int ox = -kMargin; ox <= kMargin; ++ox) {
                    if (std::fabs(coarse[sz((y + oy) * sweep.w + x + ox)] - d) > 0.03f * d) {
                        flat = false;
                        break;
                    }
                }
            }
            if (flat) {
                view.filtered[i] = d;
            }
        }
    }
}

struct FusionJob {
    Vector3d target = Vector3d::Zero();
    double radius = 0.0;  // clip sphere around the target
    float voxel = 0.0f;
    float truncation = 0.0f;
    std::uint32_t views = 0;  // reference views
    int progress_from = 0;
    int progress_to = 0;
    const geometry::Mesh* fallback = nullptr;  // see fill_from_scene
};

// Depth maps for evenly spread reference views, cross-checked and fused.
// `maps` carry the poses, principal points and depth ranges.
Result<geometry::Mesh, Error> sweep_and_fuse(const Camera& cam, const Sweep& sweep,
                                             std::vector<DepthView>& maps, const FusionJob& job,
                                             std::uint32_t threads,
                                             PhotoReconstructControl* control) {
    const auto cancelled = [&] { return control != nullptr && control->cancel.load(); };
    const auto progress = [&](double share) {
        if (control != nullptr) {
            control->permille.store(job.progress_from +
                                    static_cast<int>((job.progress_to - job.progress_from) *
                                                     share));
        }
    };
    parallel_for(maps.size(), threads, [&](std::size_t i) {
        maps[i].gray = undistorted_gray(*maps[i].view->photo, cam, sweep, maps[i]);
    });
    std::vector<std::size_t> refs;
    const std::size_t ref_count = std::min<std::size_t>(maps.size(), std::max(job.views, 4u));
    for (std::size_t i = 0; i < ref_count; ++i) {
        refs.push_back(i * (maps.size() - 1) / (ref_count - 1));
    }
    std::atomic<int> swept{0};
    parallel_for(refs.size(), threads, [&](std::size_t q) {
        if (cancelled()) {
            return;
        }
        DepthView& ref = maps[refs[q]];
        // Four sources near 9 degrees of parallax, not next to each other.
        std::vector<std::pair<double, std::size_t>> order;
        for (std::size_t i = 0; i < maps.size(); ++i) {
            const double a = sight_angle(job.target, *ref.view, *maps[i].view);
            if (i != refs[q] && a > 0.05 && a < 0.6) {
                order.emplace_back(std::fabs(a - 0.157), i);
            }
        }
        std::sort(order.begin(), order.end());
        std::vector<const DepthView*> sources;
        for (const auto& [score, i] : order) {
            bool apart = true;
            for (const DepthView* s : sources) {
                apart = apart && sight_angle(job.target, *s->view, *maps[i].view) > 0.05;
            }
            if (apart) {
                sources.push_back(&maps[i]);
            }
            if (sources.size() == 4) {
                break;
            }
        }
        sweep.run(ref, sources);
        progress(0.9 * ++swept / static_cast<double>(refs.size()));
    });
    if (cancelled()) {
        return make_unexpected(Error{CoreError::Cancelled, 0});
    }
    parallel_for(refs.size(), threads, [&](std::size_t q) {
        std::vector<std::pair<double, std::size_t>> order;
        for (const std::size_t i : refs) {
            if (i != refs[q]) {
                order.emplace_back(sight_angle(job.target, *maps[refs[q]].view, *maps[i].view),
                                   i);
            }
        }
        std::sort(order.begin(), order.end());
        std::vector<const DepthView*> others;
        for (std::size_t i = 0; i < std::min<std::size_t>(order.size(), 8); ++i) {
            others.push_back(&maps[order[i].second]);
        }
        sweep.cross_check(maps[refs[q]], others);
        if (job.fallback != nullptr) {
            fill_from_scene(*job.fallback, sweep, maps[refs[q]]);
        }
    });

    TsdfVolume volume(TsdfConfig{job.voxel, job.truncation});
    VolumeClip clip;
    clip.enabled = true;
    clip.radius = job.radius;
    for (int i = 0; i < 3; ++i) {
        clip.center[i] = job.target[i];
    }
    for (std::size_t q = 0; q < refs.size(); ++q) {
        if (cancelled()) {
            return make_unexpected(Error{CoreError::Cancelled, 0});
        }
        const DepthView& map = maps[refs[q]];
        geometry::DepthFrameHeader header;
        header.width = static_cast<std::uint32_t>(sweep.w);
        header.height = static_cast<std::uint32_t>(sweep.h);
        header.intrinsics = geometry::Intrinsics{sweep.fx,     sweep.fy,     map.cx + 0.5,
                                                 map.cy + 0.5, header.width, header.height};
        header.camera_pose.rotation = Eigen::Quaterniond(Matrix3d(map.view->r.transpose()));
        header.camera_pose.translation = map.view->center();
        auto done = volume.integrate(map.filtered.data(), map.filtered.size(), header, clip);
        if (!done) {
            return make_unexpected(done.error());
        }
        progress(0.9 + 0.1 * static_cast<double>(q + 1) / static_cast<double>(refs.size()));
    }
    if (volume.block_count() == 0) {
        return make_unexpected(Error{CoreError::Unsupported, -2});
    }
    return SurfaceExtractor::extract(volume, SurfaceExtractorConfig{2});
}

// ---- 6. floor and object ----------------------------------------------------

struct FloorPlane {
    Vector3d normal = Vector3d::UnitY();  // up
    double offset = 0.0;                  // height(p) = normal . p - offset
    double rms = 0.0;

    [[nodiscard]] double height(const Vector3d& p) const { return normal.dot(p) - offset; }
};

Vector3d vertex_at(const geometry::Mesh& mesh, std::size_t i) {
    return mesh.vertices()[i].position.cast<double>();
}

// Largest nearly horizontal plane; world Y is up (ARCore). False when no
// plane carries a fair share of the scene.
bool find_floor(const geometry::Mesh& mesh, double voxel, FloorPlane& floor) {
    const std::size_t count = mesh.vertex_count();
    if (count < 500) {
        return false;
    }
    std::vector<Vector3d> points;
    const std::size_t step = std::max<std::size_t>(count / 6000, 1);
    for (std::size_t i = 0; i < count; i += step) {
        points.push_back(vertex_at(mesh, i));
    }
    std::mt19937 rng(11);
    std::size_t best = 0;
    const double band = 0.8 * voxel;
    for (int it = 0; it < 600; ++it) {
        const Vector3d& a = points[rng() % points.size()];
        const Vector3d& b = points[rng() % points.size()];
        const Vector3d& c = points[rng() % points.size()];
        Vector3d n = (b - a).cross(c - a);
        const double len = n.norm();
        if (len < 1e-4) {
            continue;
        }
        n *= (n.y() < 0.0 ? -1.0 : 1.0) / len;
        if (n.y() < 0.95) {
            continue;
        }
        const double d = n.dot(a);
        std::size_t hits = 0;
        for (const Vector3d& p : points) {
            hits += std::fabs(n.dot(p) - d) < band ? 1u : 0u;
        }
        if (hits > best) {
            best = hits;
            floor.normal = n;
            floor.offset = d;
        }
    }
    if (best * 5 < points.size()) {
        return false;
    }
    for (int it = 0; it < 4; ++it) {
        Vector3d mean = Vector3d::Zero();
        std::vector<const Vector3d*> in;
        for (const Vector3d& p : points) {
            if (std::fabs(floor.height(p)) < band) {
                in.push_back(&p);
                mean += p;
            }
        }
        if (in.size() < 100) {
            return false;
        }
        mean /= static_cast<double>(in.size());
        Matrix3d cov = Matrix3d::Zero();
        for (const Vector3d* p : in) {
            cov += (*p - mean) * (*p - mean).transpose();
        }
        const Eigen::SelfAdjointEigenSolver<Matrix3d> eig(cov);
        floor.normal = eig.eigenvectors().col(0);
        if (floor.normal.y() < 0.0) {
            floor.normal = -floor.normal;
        }
        floor.offset = floor.normal.dot(mean);
        floor.rms = std::sqrt(std::max(eig.eigenvalues()[0], 0.0) /
                              static_cast<double>(in.size()));
    }
    return floor.normal.y() > 0.9;
}

struct ObjectBox {
    Vector3d lo = Vector3d::Constant(std::numeric_limits<double>::infinity());
    Vector3d hi = Vector3d::Constant(-std::numeric_limits<double>::infinity());

    void add(const Vector3d& p) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
    }
};

// Per-triangle component labels over shared vertices, plus component areas.
std::vector<int> label_triangles(const geometry::Mesh& mesh, const std::vector<char>& keep,
                                 std::vector<double>& areas) {
    std::vector<std::uint32_t> parent(mesh.vertex_count());
    std::iota(parent.begin(), parent.end(), 0u);
    const auto find = [&](std::uint32_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    const std::size_t count = mesh.triangle_count();
    const std::uint32_t* idx = mesh.indices();
    for (std::size_t t = 0; t < count; ++t) {
        if (keep[t] == 0) {
            continue;
        }
        for (std::size_t k = 1; k < 3; ++k) {
            const std::uint32_t a = find(idx[3 * t]);
            const std::uint32_t b = find(idx[3 * t + k]);
            parent[std::max(a, b)] = std::min(a, b);
        }
    }
    std::vector<int> ids(mesh.vertex_count(), -1);
    std::vector<int> labels(count, -1);
    areas.clear();
    for (std::size_t t = 0; t < count; ++t) {
        if (keep[t] == 0) {
            continue;
        }
        int& id = ids[find(idx[3 * t])];
        if (id < 0) {
            id = static_cast<int>(areas.size());
            areas.push_back(0.0);
        }
        labels[t] = id;
        const Vector3d a = vertex_at(mesh, idx[3 * t]);
        areas[sz(id)] += 0.5 * (vertex_at(mesh, idx[3 * t + 1]) - a)
                                   .cross(vertex_at(mesh, idx[3 * t + 2]) - a)
                                   .norm();
    }
    return labels;
}

// The thing the user walked around: the raised component with the most area
// near the look-at point, plus raised pieces right next to it.
bool find_object(const geometry::Mesh& mesh, const FloorPlane& floor, const Vector3d& target,
                 double distance, double voxel, ObjectBox& box) {
    const double raised = std::max(1.5 * voxel, 4.0 * floor.rms);
    const std::size_t count = mesh.triangle_count();
    const std::uint32_t* idx = mesh.indices();
    std::vector<char> keep(count, 0);
    for (std::size_t t = 0; t < count; ++t) {
        keep[t] = 1;
        for (std::size_t k = 0; k < 3; ++k) {
            if (floor.height(vertex_at(mesh, idx[3 * t + k])) < raised) {
                keep[t] = 0;
            }
        }
    }
    std::vector<double> areas;
    const std::vector<int> labels = label_triangles(mesh, keep, areas);
    if (areas.empty()) {
        return false;
    }
    std::vector<ObjectBox> boxes(areas.size());
    std::vector<double> score(areas.size(), 0.0);
    const double falloff = 0.25 * distance;
    for (std::size_t t = 0; t < count; ++t) {
        if (labels[t] < 0) {
            continue;
        }
        const std::size_t id = sz(labels[t]);
        const Vector3d a = vertex_at(mesh, idx[3 * t]);
        const Vector3d b = vertex_at(mesh, idx[3 * t + 1]);
        const Vector3d c = vertex_at(mesh, idx[3 * t + 2]);
        boxes[id].add(a);
        boxes[id].add(b);
        boxes[id].add(c);
        Vector3d off = (a + b + c) / 3.0 - target;
        off -= floor.normal * floor.normal.dot(off);
        score[id] += 0.5 * (b - a).cross(c - a).norm() *
                     std::exp(-off.squaredNorm() / (falloff * falloff));
    }
    const std::size_t main = static_cast<std::size_t>(
        std::max_element(score.begin(), score.end()) - score.begin());
    // Smaller than a matchbox: noise on an empty floor.
    if (areas[main] < 0.002) {
        return false;
    }
    box = boxes[main];
    const Vector3d gap = Vector3d::Constant(3.0 * voxel);
    for (bool grown = true; grown;) {
        grown = false;
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            const bool inside = (boxes[i].lo.array() >= box.lo.array()).all() &&
                                (boxes[i].hi.array() <= box.hi.array()).all();
            const bool touches =
                (boxes[i].lo.array() <= (box.hi + gap).array()).all() &&
                (boxes[i].hi.array() >= (box.lo - gap).array()).all();
            if (!inside && touches && areas[i] > 0.01 * areas[main] &&
                areas[i] < areas[main]) {
                box.add(boxes[i].lo);
                box.add(boxes[i].hi);
                grown = true;
            }
        }
    }
    // Reaches the edge of the scanned area: furniture or a wall, not an
    // object standing on the floor.
    return (box.hi - box.lo).norm() < 1.1 * distance;
}

// Drops the floor and stray pieces. Vertices of triangles crossing the cut
// height move up onto it, which leaves a flat rim.
geometry::Mesh cut_object(const geometry::Mesh& mesh, const FloorPlane& floor,
                          const ObjectBox& box, double cut) {
    const std::size_t count = mesh.triangle_count();
    const std::uint32_t* idx = mesh.indices();
    std::vector<char> keep(count, 0);
    for (std::size_t t = 0; t < count; ++t) {
        bool above = false;
        bool inside = true;
        for (std::size_t k = 0; k < 3; ++k) {
            const Vector3d p = vertex_at(mesh, idx[3 * t + k]);
            const double h = floor.height(p);
            above = above || h > cut;
            inside = inside && h > -cut && (p.array() >= box.lo.array()).all() &&
                     (p.array() <= box.hi.array()).all();
        }
        keep[t] = above && inside ? 1 : 0;
    }
    std::vector<double> areas;
    const std::vector<int> labels = label_triangles(mesh, keep, areas);
    const double main = areas.empty() ? 0.0 : *std::max_element(areas.begin(), areas.end());
    geometry::Mesh out;
    std::vector<std::int64_t> remap(mesh.vertex_count(), -1);
    for (std::size_t t = 0; t < count; ++t) {
        if (labels[t] < 0 || areas[sz(labels[t])] < 0.01 * main) {
            continue;
        }
        std::uint32_t v[3];
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t i = idx[3 * t + k];
            if (remap[i] < 0) {
                remap[i] = static_cast<std::int64_t>(out.vertex_count());
                geometry::MeshVertex vertex = mesh.vertices()[i];
                const Vector3d p = vertex.position.cast<double>();
                const double h = floor.height(p);
                if (h < cut) {
                    vertex.position = (p + floor.normal * (cut - h)).cast<float>();
                }
                out.add_vertex(vertex);
            }
            v[k] = static_cast<std::uint32_t>(remap[i]);
        }
        out.add_triangle(v[0], v[1], v[2]);
    }
    return out;
}

Result<geometry::Mesh, Error> polish(geometry::Mesh mesh, bool single_component,
                                     const Vector3d& target) {
    MeshCleanupConfig cleanup;
    cleanup.components_enabled = single_component;
    for (int i = 0; i < 3; ++i) {
        cleanup.center[i] = target[i];
    }
    cleanup.holes_enabled = true;
    cleanup.max_hole_boundary_edges = 128;
    cleanup.smoothing_enabled = true;
    cleanup.smoothing_iterations = 2;
    auto cleaned = MeshCleanup::apply(cleanup, mesh);
    if (!cleaned) {
        return make_unexpected(cleaned.error());
    }
    if (mesh.triangle_count() == 0) {
        return make_unexpected(Error{CoreError::Unsupported, -3});
    }
    return mesh;
}

bool usable(const PhotoFrame& f) {
    const double n = std::hypot(std::hypot(f.quat_wxyz[0], f.quat_wxyz[1]),
                                std::hypot(f.quat_wxyz[2], f.quat_wxyz[3]));
    return f.width >= 160 && f.height >= 120 && f.width <= 4096 && f.height <= 4096 &&
           f.gray.size() == static_cast<std::size_t>(f.width) * f.height && f.fx > 0.0 &&
           f.fy > 0.0 && std::isfinite(f.fx + f.fy + f.cx + f.cy) && std::fabs(n - 1.0) < 1e-3 &&
           std::isfinite(f.translation[0] + f.translation[1] + f.translation[2]);
}

// Object pass: every view gets its own crop around the object at (almost)
// full photo resolution and a depth range that just spans it.
Result<geometry::Mesh, Error> reconstruct_object(const Camera& cam,
                                                 const std::vector<View>& views,
                                                 const PhotoReconstructConfig& config,
                                                 const geometry::Mesh& scene,
                                                 const FloorPlane& floor, ObjectBox box,
                                                 double scene_voxel, std::uint32_t threads,
                                                 PhotoReconstructControl* control,
                                                 double& voxel_out) {
    // Down to the floor, and a margin for what the coarse pass missed.
    const double drop = std::max(floor.height(box.lo), 0.0) + 2.0 * scene_voxel;
    box.lo -= Vector3d(2.0 * scene_voxel, drop, 2.0 * scene_voxel);
    box.hi += Vector3d::Constant(2.0 * scene_voxel);
    const Vector3d center = 0.5 * (box.lo + box.hi);
    const double radius = 0.5 * (box.hi - box.lo).norm();

    struct Crop {
        double x0, y0, x1, y1, near_m, far_m;
    };
    std::vector<Crop> crops;
    std::vector<const View*> used;
    double width = 0.0;
    double height = 0.0;
    double pixel = 0.0;  // object-space size of a photo pixel, mean
    for (const View& v : views) {
        Crop c{1e9, 1e9, -1e9, -1e9, 1e9, -1e9};
        for (int k = 0; k < 8; ++k) {
            const Vector3d corner((k & 1) != 0 ? box.hi.x() : box.lo.x(),
                                  (k & 2) != 0 ? box.hi.y() : box.lo.y(),
                                  (k & 4) != 0 ? box.hi.z() : box.lo.z());
            const Vector3d p = v.r * corner + v.t;
            const double z = std::max(p.z(), 0.05);
            c.x0 = std::min(c.x0, p.x() / z * cam.fx + cam.cx);
            c.x1 = std::max(c.x1, p.x() / z * cam.fx + cam.cx);
            c.y0 = std::min(c.y0, p.y() / z * cam.fy + cam.cy);
            c.y1 = std::max(c.y1, p.y() / z * cam.fy + cam.cy);
            c.near_m = std::min(c.near_m, z);
            c.far_m = std::max(c.far_m, z);
        }
        c.x0 = std::max(c.x0, 0.0);
        c.y0 = std::max(c.y0, 0.0);
        c.x1 = std::min(c.x1, cam.width - 1.0);
        c.y1 = std::min(c.y1, cam.height - 1.0);
        if (c.x1 - c.x0 < 32.0 || c.y1 - c.y0 < 32.0) {
            continue;  // the object is out of this photo
        }
        width = std::max(width, c.x1 - c.x0);
        height = std::max(height, c.y1 - c.y0);
        pixel += (v.r * center + v.t).z() / cam.fx;
        crops.push_back(c);
        used.push_back(&v);
    }
    if (used.size() < kPhotoMinFrames) {
        return make_unexpected(Error{CoreError::Unsupported, -4});
    }
    pixel /= static_cast<double>(used.size());

    const double scale = std::min(
        1.0, std::sqrt(static_cast<double>(std::max(config.object_pixels, 20000u)) /
                       (width * height)));
    Sweep sweep;
    sweep.w = static_cast<int>(std::ceil(width * scale));
    sweep.h = static_cast<int>(std::ceil(height * scale));
    sweep.fx = cam.fx * scale;
    sweep.fy = cam.fy * scale;
    sweep.tolerance = 0.007;
    sweep.box_sum(Plane(sz(sweep.w * sweep.h), 1.0f), sweep.window);
    std::vector<DepthView> maps(used.size());
    for (std::size_t i = 0; i < maps.size(); ++i) {
        const double x0 = 0.5 * (crops[i].x0 + crops[i].x1) - 0.5 * width;
        const double y0 = 0.5 * (crops[i].y0 + crops[i].y1) - 0.5 * height;
        maps[i].view = used[i];
        maps[i].cx = (cam.cx + 0.5 - x0) * scale - 0.5;
        maps[i].cy = (cam.cy + 0.5 - y0) * scale - 0.5;
        maps[i].near_m = std::max(crops[i].near_m * 0.98, 0.05);
        maps[i].far_m = crops[i].far_m * 1.02;
    }
    FusionJob job;
    job.target = center;
    job.radius = radius;
    // Two depth pixels per voxel, bounded so that huge objects still fit.
    job.voxel = static_cast<float>(
        std::clamp(std::max(2.0 * pixel / scale, radius / 160.0), 0.002, scene_voxel));
    job.truncation = std::max(5.0f * job.voxel, 0.010f);
    job.views = config.object_views;
    job.fallback = &scene;
    job.progress_from = 520;
    job.progress_to = 980;
    auto fused = sweep_and_fuse(cam, sweep, maps, job, threads, control);
    if (!fused) {
        return fused;
    }
    voxel_out = static_cast<double>(job.voxel);
    const double cut = std::max(3.0 * floor.rms, 1.5 * voxel_out);
    return polish(cut_object(fused.value(), floor, box, cut), false, center);
}

}  // namespace

Result<geometry::Mesh, Error> reconstruct_photos(const std::vector<PhotoFrame>& photos,
                                                 const PhotoReconstructConfig& config,
                                                 PhotoReconstructStats* stats,
                                                 PhotoReconstructControl* control,
                                                 geometry::Mesh* scene) {
    const std::uint32_t threads = std::clamp<std::uint32_t>(config.threads, 1, 16);
    const auto cancelled = [&] { return control != nullptr && control->cancel.load(); };
    const auto progress = [&](int permille) {
        if (control != nullptr) {
            control->permille.store(permille);
        }
    };
    const auto cancel_error = [] { return make_unexpected(Error{CoreError::Cancelled, 0}); };

    std::vector<const PhotoFrame*> input;
    for (const PhotoFrame& f : photos) {
        if (usable(f) && (input.empty() || (f.width == input.front()->width &&
                                            f.height == input.front()->height))) {
            input.push_back(&f);
        }
    }
    if (input.size() < kPhotoMinFrames) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    const std::size_t count = std::min<std::size_t>(
        input.size(), std::max(config.max_frames, kPhotoMinFrames));

    std::vector<View> views(count);
    Camera cam;
    cam.width = static_cast<int>(input.front()->width);
    cam.height = static_cast<int>(input.front()->height);
    for (std::size_t i = 0; i < count; ++i) {
        const PhotoFrame& f = *input[count == 1 ? 0 : i * (input.size() - 1) / (count - 1)];
        View& v = views[i];
        v.photo = &f;
        v.r = Eigen::Quaterniond(f.quat_wxyz[0], f.quat_wxyz[1], f.quat_wxyz[2], f.quat_wxyz[3])
                  .normalized()
                  .toRotationMatrix();
        v.t = Vector3d(f.translation[0], f.translation[1], f.translation[2]);
        v.r_prior = v.r;
        v.center_prior = v.center();
        const double share = 1.0 / static_cast<double>(count);
        cam.fx += f.fx * share;
        cam.fy += f.fy * share;
        cam.cx += (f.cx - 0.5) * share;  // integer = pixel center from here on
        cam.cy += (f.cy - 0.5) * share;
    }
    const double focal_prior = cam.fx;

    // 1. features.
    const auto pattern = make_pattern();
    parallel_for(count, threads, [&](std::size_t i) {
        if (!cancelled()) {
            detect_features(views[i], cam, pattern);
        }
    });
    progress(20);
    if (cancelled()) {
        return cancel_error();
    }

    // 2. matching: every view against its nearest neighbours by the angle
    // between the lines of sight, loop closures included.
    const Vector3d target_prior = look_at_point(views);
    std::vector<std::pair<int, int>> pairs;
    for (std::size_t i = 0; i < count; ++i) {
        std::vector<std::pair<double, int>> near;
        for (std::size_t j = 0; j < count; ++j) {
            const double a = sight_angle(target_prior, views[i], views[j]);
            if (j != i && a < 0.6) {
                near.emplace_back(a, static_cast<int>(j));
            }
        }
        std::sort(near.begin(), near.end());
        // Half of the budget goes to the closest views, half is spread over
        // the wider ones that carry the triangulation angle.
        constexpr std::size_t kNeighbours = 24;
        const std::size_t take = std::min(near.size(), kNeighbours);
        for (std::size_t k = 0; k < take; ++k) {
            const std::size_t at =
                near.size() <= kNeighbours || k < kNeighbours / 2
                    ? k
                    : kNeighbours / 2 + (k - kNeighbours / 2) *
                                            (near.size() - kNeighbours / 2) / (kNeighbours / 2);
            const int a = static_cast<int>(i);
            const int b = near[at].second;
            pairs.emplace_back(std::min(a, b), std::max(a, b));
        }
    }
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
    std::vector<MatchList> matches(pairs.size());
    std::atomic<int> matched{0};
    parallel_for(pairs.size(), threads, [&](std::size_t q) {
        if (cancelled()) {
            return;
        }
        matches[q] = match_pair(views[sz(pairs[q].first)], views[sz(pairs[q].second)], cam,
                                static_cast<std::uint32_t>(q + 1));
        progress(20 + 130 * ++matched / static_cast<int>(pairs.size()));
    });
    if (cancelled()) {
        return cancel_error();
    }

    // Tracks: union-find over matched keypoints.
    std::vector<int> offset(count + 1, 0);
    for (std::size_t i = 0; i < count; ++i) {
        offset[i + 1] = offset[i] + static_cast<int>(views[i].keypoints.size());
    }
    std::vector<int> parent(sz(offset[count]));
    std::iota(parent.begin(), parent.end(), 0);
    const auto find = [&](int x) {
        while (parent[sz(x)] != x) {
            parent[sz(x)] = parent[sz(parent[sz(x)])];
            x = parent[sz(x)];
        }
        return x;
    };
    for (std::size_t q = 0; q < pairs.size(); ++q) {
        for (const auto& [a, b] : matches[q]) {
            const int ra = find(offset[sz(pairs[q].first)] + a);
            const int rb = find(offset[sz(pairs[q].second)] + b);
            parent[sz(std::max(ra, rb))] = std::min(ra, rb);
        }
    }
    std::vector<std::vector<Observation>> groups(parent.size());
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t k = 0; k < views[i].keypoints.size(); ++k) {
            const Keypoint& kp = views[i].keypoints[k];
            groups[sz(find(offset[i] + static_cast<int>(k)))].push_back(
                {static_cast<int>(i), static_cast<double>(kp.x), static_cast<double>(kp.y)});
        }
    }
    Bundle bundle{views, cam, {}, {}, {}};
    for (auto& g : groups) {
        bool consistent = g.size() >= 3;
        for (std::size_t i = 1; i < g.size() && consistent; ++i) {
            consistent = g[i].view != g[i - 1].view;
        }
        if (consistent) {
            bundle.tracks.push_back(std::move(g));
        }
    }
    bundle.points.resize(bundle.tracks.size());
    bundle.alive.assign(bundle.tracks.size(), 0);

    // 3. bundle adjustment, tightening the outlier limit. The priors allow
    // the ARCore errors seen on devices (3 cm, 3 deg) and pin the frame.
    const double px = cam.width / 960.0;
    constexpr double kLimits[4] = {40.0, 12.0, 4.0, 2.0};
    for (int round = 0; round < 4; ++round) {
        bundle.triangulate();
        bundle.prune(kLimits[round] * 2.0 * px);
        bundle.solve(20, (round == 0 ? 4.0 : 1.5) * px, 0.05, 0.09,
                     control != nullptr ? &control->cancel : nullptr);
        bundle.prune(kLimits[round] * px);
        progress(150 + 40 * (round + 1));
        if (cancelled()) {
            return cancel_error();
        }
    }
    PhotoReconstructStats local;
    std::vector<int> support(count, 0);
    std::size_t observations = 0;
    for (std::size_t i = 0; i < bundle.tracks.size(); ++i) {
        if (bundle.alive[i] == 0) {
            continue;
        }
        ++local.tracks;
        for (const Observation& o : bundle.tracks[i]) {
            ++support[sz(o.view)];
            ++observations;
            local.reprojection_px += bundle.error(o, bundle.points[i]);
        }
    }
    std::vector<const View*> solid;
    for (std::size_t i = 0; i < count; ++i) {
        if (support[i] >= 30) {
            solid.push_back(&views[i]);
            local.mean_center_shift_m += (views[i].center() - views[i].center_prior).norm();
        }
    }
    local.frames_used = static_cast<std::uint32_t>(solid.size());
    local.reprojection_px /= static_cast<double>(std::max<std::size_t>(observations, 1));
    local.mean_center_shift_m /= static_cast<double>(std::max<std::size_t>(solid.size(), 1));
    local.focal_prior = focal_prior;
    local.focal_refined = cam.fx;
    if (stats != nullptr) {
        *stats = local;
    }
    const double focal_ratio = cam.fx / focal_prior;
    if (solid.size() < kPhotoMinFrames || solid.size() * 2 < count || local.tracks < 200 ||
        !(focal_ratio > 0.5) || !(focal_ratio < 2.0)) {
        return make_unexpected(Error{CoreError::Unsupported, static_cast<int>(solid.size())});
    }

    // 4. depth maps for evenly spread reference views.
    std::vector<View> solid_views;
    solid_views.reserve(solid.size());
    for (const View* v : solid) {
        View copy;
        copy.photo = v->photo;
        copy.r = v->r;
        copy.t = v->t;
        solid_views.push_back(std::move(copy));
    }
    const Vector3d target = look_at_point(solid_views);
    std::vector<double> distances;
    for (const View& v : solid_views) {
        distances.push_back((v.center() - target).norm());
    }
    std::nth_element(distances.begin(),
                     distances.begin() + static_cast<std::ptrdiff_t>(distances.size() / 2),
                     distances.end());
    const double distance = distances[distances.size() / 2];
    if (!(distance > 0.1) || !(distance < 20.0)) {
        return make_unexpected(Error{CoreError::Unsupported, -1});
    }

    // Scene pass: whole photos, coarse.
    Sweep sweep;
    const double scale =
        std::min(1.0, static_cast<double>(std::max(config.depth_width, 160u)) /
                          std::max(cam.width, cam.height));
    sweep.w = static_cast<int>(std::lround(cam.width * scale));
    sweep.h = static_cast<int>(std::lround(cam.height * scale));
    sweep.fx = cam.fx * scale;
    sweep.fy = cam.fy * scale;
    sweep.box_sum(Plane(sz(sweep.w * sweep.h), 1.0f), sweep.window);
    std::vector<DepthView> maps(solid_views.size());
    for (std::size_t i = 0; i < maps.size(); ++i) {
        maps[i].view = &solid_views[i];
        maps[i].cx = (cam.cx + 0.5) * scale - 0.5;
        maps[i].cy = (cam.cy + 0.5) * scale - 0.5;
        maps[i].near_m = distance * 0.55;
        maps[i].far_m = distance * 1.95;
    }
    FusionJob job;
    job.target = target;
    job.radius = distance * 0.6;
    job.voxel = config.voxel_size > 0.0f
                    ? config.voxel_size
                    : std::clamp(static_cast<float>(distance * 0.0065), 0.002f, 0.016f);
    job.truncation = 5.0f * job.voxel;
    job.views = config.max_depth_views;
    job.progress_from = 310;
    job.progress_to = config.isolate_object ? 510 : 980;
    auto coarse = sweep_and_fuse(cam, sweep, maps, job, threads, control);
    if (!coarse) {
        return coarse;
    }
    auto whole = polish(std::move(coarse.value()), true, target);
    if (!whole) {
        return whole;
    }
    if (scene != nullptr) {
        *scene = whole.value();
    }
    local.voxel_m = static_cast<double>(job.voxel);
    if (config.isolate_object) {
        FloorPlane floor;
        ObjectBox box;
        const double voxel = static_cast<double>(job.voxel);
        if (find_floor(whole.value(), voxel, floor) &&
            find_object(whole.value(), floor, target, distance, voxel, box)) {
            local.floor_rms_m = floor.rms;
            auto object = reconstruct_object(cam, solid_views, config, whole.value(), floor, box,
                                             voxel, threads, control, local.voxel_m);
            if (object) {
                local.object_isolated = true;
                whole = std::move(object);
            } else if (object.error().code == CoreError::Cancelled) {
                return object;
            }
        }
    }
    if (stats != nullptr) {
        *stats = local;
    }
    progress(1000);
    return whole;
}

}  // namespace capture
}  // namespace camlidar
