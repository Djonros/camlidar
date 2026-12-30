#include "camlidar/capture/KeyframeTrack.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace camlidar {
namespace capture {

namespace {

// Meta layout (docs/cmlscan-format.md §4a), 120 bytes little-endian:
// [0..7] ts u64 | [8..39] quat wxyz 4xf64 (world->cam) | [40..63] t 3xf64 |
// [64..95] fx fy cx cy 4xf64 | [96..99] w u32 | [100..103] h u32 |
// [104..107] jpeg size u32 | [108..111] quality f32 | [112..115] stream idx u32 |
// [116..119] reserved
constexpr std::size_t kOffTs = 0;
constexpr std::size_t kOffQuat = 8;
constexpr std::size_t kOffTrans = 40;
constexpr std::size_t kOffIntr = 64;
constexpr std::size_t kOffWidth = 96;
constexpr std::size_t kOffHeight = 100;
constexpr std::size_t kOffJpegSize = 104;
constexpr std::size_t kOffQuality = 108;
constexpr std::size_t kOffStreamIndex = 112;

void put_u64(std::uint8_t* p, std::uint64_t v) { std::memcpy(p, &v, 8); }
void put_f64(std::uint8_t* p, double v) { std::memcpy(p, &v, 8); }
void put_u32(std::uint8_t* p, std::uint32_t v) { std::memcpy(p, &v, 4); }
void put_f32(std::uint8_t* p, float v) { std::memcpy(p, &v, 4); }

std::uint64_t get_u64(const std::uint8_t* p) {
    std::uint64_t v;
    std::memcpy(&v, p, 8);
    return v;
}
double get_f64(const std::uint8_t* p) {
    double v;
    std::memcpy(&v, p, 8);
    return v;
}
std::uint32_t get_u32(const std::uint8_t* p) {
    std::uint32_t v;
    std::memcpy(&v, p, 4);
    return v;
}
float get_f32(const std::uint8_t* p) {
    float v;
    std::memcpy(&v, p, 4);
    return v;
}

double quat_angle(const double* a, const double* b) {
    // 2*acos(|dot|) - the angle between two orientations (shortest arc).
    const double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    return 2.0 * std::acos(std::min(1.0, std::abs(dot)));
}

// Rotates a vector by a quaternion in xyzw order (the JSON convention).
// v' = v + 2*w*(q_vec x v) + 2*(q_vec x (q_vec x v)).
void quat_rotate_xyzw_into(const double q_xyzw[4], const double v[3],
                           double out[3]) {
    const double x = q_xyzw[0], y = q_xyzw[1], z = q_xyzw[2], w = q_xyzw[3];
    const double tx = 2.0 * (y * v[2] - z * v[1]);
    const double ty = 2.0 * (z * v[0] - x * v[2]);
    const double tz = 2.0 * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

std::uint32_t get_meta_jpeg_size(const std::uint8_t* meta) {
    return get_u32(meta + kOffJpegSize);
}

// Max pose gap between consecutive records when `exclude` is removed.
double max_gap_excluding(const std::vector<KeyframeRecord>& records,
                         std::size_t exclude) {
    double max_gap = 0.0;
    std::size_t prev = 0;
    for (std::size_t i = 1; i < records.size(); ++i) {
        if (i == exclude) {
            continue;
        }
        max_gap = std::max(max_gap,
                           quat_angle(records[prev].quat_wxyz,
                                      records[i].quat_wxyz));
        prev = i;
    }
    if (exclude + 1 == records.size()) {
        // The tail was excluded: prev already points at the last survivor.
        return max_gap;
    }
    return max_gap;
}

bool valid_record(const KeyframeRecord& r) {
    if (!(r.fx > 0.0) || !(r.fy > 0.0) || r.width == 0 || r.height == 0) {
        return false;
    }
    const double n = std::sqrt(r.quat_wxyz[0] * r.quat_wxyz[0] +
                               r.quat_wxyz[1] * r.quat_wxyz[1] +
                               r.quat_wxyz[2] * r.quat_wxyz[2] +
                               r.quat_wxyz[3] * r.quat_wxyz[3]);
    return std::abs(n - 1.0) < 1e-6 && r.jpeg.size() <
        static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
}

}  // namespace

KeyframeTrack::KeyframeTrack(std::uint32_t cap) : cap_(cap) {}

Result<void, Error> KeyframeTrack::add(KeyframeRecord record) {
    if (!valid_record(record)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    std::lock_guard<std::mutex> lock(mutex_);
    // Overflow: online uniform thinning. Insert the candidate, then evict
    // the sample whose removal minimizes the max pose gap between
    // consecutive survivors (index 0 is the coverage anchor and never
    // moves). Coverage stays even by construction: the eviction always
    // merges the two smallest adjacent gaps.
    if (cap_ != 0 && records_.size() >= cap_) {
        ++dropped_;
        records_.push_back(std::move(record));
        std::size_t evict = 1;
        double best = std::numeric_limits<double>::max();
        for (std::size_t cand = 1; cand < records_.size(); ++cand) {
            const double m = max_gap_excluding(records_, cand);
            if (m < best) {
                best = m;
                evict = cand;
            }
        }
        records_.erase(records_.begin() + static_cast<std::ptrdiff_t>(evict));
        thinned_ = true;
        return Result<void, Error>{};
    }
    records_.push_back(std::move(record));
    return Result<void, Error>{};
}

std::vector<KeyframeRecord> KeyframeTrack::records() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return records_;
}

KeyframeRecord KeyframeTrack::record_at(std::size_t index) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return index < records_.size() ? records_[index] : KeyframeRecord{};
}

std::size_t KeyframeTrack::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return records_.size();
}

std::size_t KeyframeTrack::dropped_by_overflow() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
}

bool KeyframeTrack::thinned() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return thinned_;
}

std::uint32_t KeyframeTrack::cap() const { return cap_; }

std::vector<std::pair<std::string, std::vector<std::uint8_t>>>
KeyframeTrack::serialize_entries() const {
    std::vector<KeyframeRecord> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = records_;
    }
    std::vector<std::pair<std::string, std::vector<std::uint8_t>>> out;
    out.reserve(snapshot.size() * 2);
    for (std::size_t i = 0; i < snapshot.size(); ++i) {
        const KeyframeRecord& r = snapshot[i];
        std::uint8_t meta[kKeyframeMetaBytes];
        std::memset(meta, 0, sizeof(meta));
        put_u64(meta + kOffTs, r.timestamp_ns);
        for (int q = 0; q < 4; ++q) {
            put_f64(meta + kOffQuat + 8 * q, r.quat_wxyz[q]);
        }
        for (int t = 0; t < 3; ++t) {
            put_f64(meta + kOffTrans + 8 * t, r.translation[t]);
        }
        put_f64(meta + kOffIntr + 0, r.fx);
        put_f64(meta + kOffIntr + 8, r.fy);
        put_f64(meta + kOffIntr + 16, r.cx);
        put_f64(meta + kOffIntr + 24, r.cy);
        put_u32(meta + kOffWidth, r.width);
        put_u32(meta + kOffHeight, r.height);
        put_u32(meta + kOffJpegSize, static_cast<std::uint32_t>(r.jpeg.size()));
        put_f32(meta + kOffQuality, r.quality);
        put_u32(meta + kOffStreamIndex, r.stream_index);

        std::string index = std::to_string(i);
        if (index.size() < 6) {
            index.insert(0, 6 - index.size(), '0');
        }
        const std::string base = "track/" + index;
        out.emplace_back(base + ".jpg", r.jpeg);
        out.emplace_back(
            base + ".meta",
            std::vector<std::uint8_t>(meta, meta + kKeyframeMetaBytes));
    }
    return out;
}

std::string KeyframeTrack::build_archive_json(const std::string& device_model,
                                              const std::string& app_version,
                                              std::uint32_t max_long_side,
                                              float quality) const {
    std::vector<KeyframeRecord> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = records_;
    }
    // Hand-rolled JSON (no dependencies in core; the shape is fixed).
    // Poses convert world->camera (wxyz, track layout) back to the JSON
    // camera->world xyzw convention (docs §3/§4): the same inversion the
    // Python reader does, verified by the round-trip test.
    auto f64 = [](double v) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.10g", v);
        return std::string(buf);
    };
    // -0 prints as "-0" and breaks deterministic comparisons; normalize.
    auto f64n = [&f64](double v) {
        return f64(v == 0.0 ? 0.0 : v);
    };
    std::string out = "{\"format\":\"cmlscan\",\"version\":1";
    out += ",\"device_model\":\"" + device_model + "\"";
    out += ",\"app_version\":\"" + app_version + "\"";
    out += ",\"color_frame\":\"jpeg\"";  // the device archive's images/ are
                                         // synthesized from JPEG blobs
    out += ",\"pose_convention\":\"camera_to_world\"";
    out += ",\"pose_rotation_order\":\"xyzw\"";
    out += ",\"keyframe_track\":{\"codec\":\"jpeg\"";
    out += ",\"max_long_side_px\":" + std::to_string(max_long_side);
    out += ",\"quality\":" + f64(static_cast<double>(quality));
    out += ",\"cap\":" + std::to_string(cap_);
    out += std::string(",\"thinned\":") + (thinned_ ? "true" : "false");
    out += ",\"count\":" + std::to_string(snapshot.size());
    out += "},\"frames\":[";
    for (std::size_t i = 0; i < snapshot.size(); ++i) {
        const KeyframeRecord& r = snapshot[i];
        if (i != 0) {
            out += ",";
        }
        // wxyz world->camera -> xyzw camera->world: q_cw = conj(q_wc),
        // t_cw = -R_wc^T t_wc = R_cw * (-t_wc).
        const double qw = r.quat_wxyz[0], qx = r.quat_wxyz[1];
        const double qy = r.quat_wxyz[2], qz = r.quat_wxyz[3];
        const double cw_xyzw[4] = {-qx, -qy, -qz, qw};  // q_cw as xyzw
        const double neg_t[3] = {-r.translation[0], -r.translation[1],
                                 -r.translation[2]};
        double t_cw[3];
        quat_rotate_xyzw_into(cw_xyzw, neg_t, t_cw);
        std::string index = std::to_string(i);
        if (index.size() < 6) {
            index.insert(0, 6 - index.size(), '0');
        }
        out += "{\"image\":\"images/" + index + ".jpeg\"";
        out += ",\"timestamp_ns\":" + std::to_string(r.timestamp_ns);
        out += ",\"keyframe\":true";
        out += ",\"pose_q_xyzw\":[" + f64n(cw_xyzw[0]) + "," + f64n(cw_xyzw[1]) +
               "," + f64n(cw_xyzw[2]) + "," + f64n(cw_xyzw[3]) + "]";
        out += ",\"pose_t_m\":[" + f64n(t_cw[0]) + "," + f64n(t_cw[1]) + "," +
               f64n(t_cw[2]) + "]";
        out += ",\"color_intrinsics\":{\"fx\":" + f64(r.fx) +
               ",\"fy\":" + f64(r.fy) + ",\"cx\":" + f64(r.cx) +
               ",\"cy\":" + f64(r.cy) + ",\"width\":" +
               std::to_string(r.width) + ",\"height\":" +
               std::to_string(r.height) + "}}";
    }
    out += "]}";
    return out;
}

Result<KeyframeRecord, Error> KeyframeTrack::parse_meta(
    const std::uint8_t* data, std::size_t size) {
    if (data == nullptr || size != kKeyframeMetaBytes) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }
    KeyframeRecord r;
    r.timestamp_ns = get_u64(data + kOffTs);
    for (int q = 0; q < 4; ++q) {
        r.quat_wxyz[q] = get_f64(data + kOffQuat + 8 * q);
    }
    for (int t = 0; t < 3; ++t) {
        r.translation[t] = get_f64(data + kOffTrans + 8 * t);
    }
    r.fx = get_f64(data + kOffIntr + 0);
    r.fy = get_f64(data + kOffIntr + 8);
    r.cx = get_f64(data + kOffIntr + 16);
    r.cy = get_f64(data + kOffIntr + 24);
    r.width = get_u32(data + kOffWidth);
    r.height = get_u32(data + kOffHeight);
    const std::uint32_t jpeg_size = get_u32(data + kOffJpegSize);
    r.quality = get_f32(data + kOffQuality);
    r.stream_index = get_u32(data + kOffStreamIndex);

    if (!(r.fx > 0.0) || !(r.fy > 0.0) || r.width == 0 || r.height == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 1});
    }
    if (r.quality < 0.0f || r.quality > 1.0f) {
        return make_unexpected(Error{CoreError::InvalidArgument, 2});
    }
    const double n = std::sqrt(r.quat_wxyz[0] * r.quat_wxyz[0] +
                               r.quat_wxyz[1] * r.quat_wxyz[1] +
                               r.quat_wxyz[2] * r.quat_wxyz[2] +
                               r.quat_wxyz[3] * r.quat_wxyz[3]);
    if (!(std::abs(n - 1.0) < 1e-6)) {
        return make_unexpected(Error{CoreError::InvalidArgument, 3});
    }
    // jpeg_size is validated by the caller (parse_keyframe_track) against
    // the paired .jpg entry.
    static_cast<void>(jpeg_size);
    return r;
}

std::vector<std::size_t> KeyframeTrack::thin_indices(std::size_t count,
                                                     std::size_t cap) {
    if (cap == 0 || count <= cap) {
        std::vector<std::size_t> all(count);
        for (std::size_t i = 0; i < count; ++i) {
            all[i] = i;
        }
        return all;
    }
    const std::size_t stride = (count + cap - 1) / cap;
    std::vector<std::size_t> kept;
    kept.reserve(cap);
    for (std::size_t i = 0; i < count; i += stride) {
        kept.push_back(i);
    }
    return kept;
}

double KeyframeTrack::max_pose_gap(const std::vector<KeyframeRecord>& records) {
    if (records.size() < 2) {
        return 0.0;
    }
    double max_gap = 0.0;
    for (std::size_t i = 1; i < records.size(); ++i) {
        max_gap = std::max(
            max_gap,
            quat_angle(records[i - 1].quat_wxyz, records[i].quat_wxyz));
    }
    return max_gap;
}

Result<std::vector<KeyframeRecord>, Error> parse_keyframe_track(
    const std::vector<std::pair<std::string, std::vector<std::uint8_t>>>&
        entries) {
    std::vector<KeyframeRecord> out;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        const auto& [name, bytes] = entries[i];
        if (name.size() < 5 || name.substr(name.size() - 5) != ".meta") {
            continue;
        }
        auto record = KeyframeTrack::parse_meta(bytes.data(), bytes.size());
        if (!record) {
            return make_unexpected(record.error());
        }
        const std::string jpg = name.substr(0, name.size() - 5) + ".jpg";
        const auto jpg_it = std::find_if(
            entries.begin(), entries.end(),
            [&jpg](const auto& e) { return e.first == jpg; });
        if (jpg_it == entries.end()) {
            return make_unexpected(Error{CoreError::InvalidArgument, 4});
        }
        // jpeg_size field (offset 80) must match the paired blob.
        const std::uint32_t expected = get_meta_jpeg_size(bytes.data());
        if (jpg_it->second.size() != expected) {
            return make_unexpected(Error{CoreError::InvalidArgument, 5});
        }
        record.value().jpeg = jpg_it->second;
        out.push_back(std::move(record.value()));
    }
    return out;
}

}  // namespace capture
}  // namespace camlidar
