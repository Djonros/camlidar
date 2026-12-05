#pragma once

// Depth frame source contract (docs/architecture.md, capture increment).
//
// The platform layer (ARKit sceneDepth on iOS, ARCore Depth API on Android)
// implements this interface and pushes frames into the core; the core never
// links platform SDKs. Pixel data crosses as non-owning views: the source
// owns the buffers, the core borrows them for the duration of one call
// (zero-copy handoff, CVMetalTextureCache / AHardwareBuffer import comes
// later through IComputeBackend::create_buffer options).
//
// Threading: next_frame()/latest_frame() are called from the capture thread
// only (the same thread that owns the session), mirroring how ARKit/ARCore
// delegate callbacks arrive. No locking inside the core.

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/geometry/GeometryTypes.h"

namespace camlidar {
namespace capture {

// Non-owning view of one depth frame: float32 meters, row-major,
// width*height values, no stride padding. Validity range and scale live in
// the header (min_depth/max_depth are already in meters).
struct DepthFrame {
    geometry::DepthFrameHeader header{};
    const float* depth_meters = nullptr;  // width*height floats, may be null
    std::size_t size_pixels = 0;          // must equal width*height when non-null

    [[nodiscard]] bool valid() const noexcept {
        return depth_meters != nullptr && size_pixels ==
            static_cast<std::size_t>(header.width) * header.height &&
            header.width > 0 && header.height > 0;
    }
};

enum class FrameRequest : int {
    // Returns the next frame in the stream, blocking up to the source's
    // internal timeout. After the last frame, returns Unexpected(None-code)
    // forever - sources are finite by contract; live capture keeps the
    // stream open by convention (never exhausts).
    Next = 0,
    // Returns the most recent frame without blocking (video-conferencing
    // style); skipped frames are dropped by the source. Useful when the
    // pipeline is slower than the camera.
    Latest = 1,
};

class IFrameSource {
public:
    virtual ~IFrameSource() = default;

    // Stable id for logs/checkpoints: 1 = ARKit sceneDepth, 2 = ARCore
    // Depth API, 3 = synthetic (tests). Mirrors geometry::DepthSource.
    [[nodiscard]] virtual std::uint32_t source_id() const noexcept = 0;

    // Frame geometry known before the first frame arrives (session setup).
    [[nodiscard]] virtual geometry::Intrinsics intrinsics() const noexcept = 0;

    // Fetches one frame per the request policy. The borrowed buffer stays
    // valid until the next call on this source from the same thread.
    [[nodiscard]] virtual Result<DepthFrame, Error> next_frame(FrameRequest request) = 0;

    // Releases the borrowed buffer early (optional flow control; sources
    // with internal ring buffers reuse slots here).
    virtual void release_frame() noexcept {}

    // Camera pose at frame time when the platform provides it; the frame
    // header already carries a per-frame pose, this is the session-level
    // tracker (ARKit ARCamera / ARCore camera). Default: none.
    [[nodiscard]] virtual bool has_tracking() const noexcept { return false; }
};

}  // namespace capture
}  // namespace camlidar
