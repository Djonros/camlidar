#pragma once

// Adapter between the capture side (DepthFrame views) and the chunked
// pipeline side (ChunkView bytes). The pipeline contract speaks raw bytes;
// this projects one frame into its canonical byte form so future fusion
// stages can consume frames without a second serialization path.
//
// Canonical frame bytes (little-endian, fixed layout, versioned). The frame
// is self-contained: camera intrinsics and pose travel with the pixels, so
// a consumer needs nothing but the byte stream.
//   [0..3]    magic "CDF2" (Camlidar Depth Frame v2)
//   [4..7]    width, uint32 LE
//   [8..11]   height, uint32 LE
//   [12..15]  depth_scale as float32 LE (meters per unit; 1.0 for float input)
//   [16..23]  timestamp_ns, uint64 LE
//   [24..27]  source tag, int32 LE (geometry::DepthSource)
//   [28..31]  reserved, 0
//   [32..39]  fx, float64 LE
//   [40..47]  fy, float64 LE
//   [48..55]  cx, float64 LE
//   [56..63]  cy, float64 LE
//   [64..67]  intrinsics width, uint32 LE
//   [68..71]  intrinsics height, uint32 LE
//   [72..103] pose rotation quaternion, 4 x float64 LE (x, y, z, w)
//   [104..127] pose translation, 3 x float64 LE
//   [128..]   width*height float32 LE depth values in meters, row-major
//
// The adapter copies into the caller-provided buffer: frame views are
// borrowed and may be invalidated by the next next_frame() call, while
// chunks handed to pipeline stages must stay stable for the whole chunk
// stream (PipelineRunner contract).

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/capture/IFrameSource.h"

namespace camlidar {
namespace capture {

inline constexpr std::size_t kFrameHeaderBytes = 128;
inline constexpr std::size_t kFrameMagicBytes = 4;
// "CDF2"
inline constexpr std::array<std::uint8_t, 4> kFrameMagic = {'C', 'D', 'F', '2'};

[[nodiscard]] inline std::size_t frame_bytes_size(const DepthFrame& frame) noexcept {
    return kFrameHeaderBytes +
           static_cast<std::size_t>(frame.header.width) * frame.header.height * sizeof(float);
}

// Encodes the canonical byte form. out must be at least frame_bytes_size().
// Fails InvalidArgument when the view is malformed (null pixels, size
// mismatch, zero dimensions); finite-value filtering is the consumer's job
// (exporters already reject non-finite geometry).
[[nodiscard]] Result<void, Error> encode_frame_bytes(const DepthFrame& frame,
                                                     std::uint8_t* out,
                                                     std::size_t out_size) noexcept;

// Handy variant for tests/tools: returns the buffer directly.
[[nodiscard]] Result<std::vector<std::uint8_t>, Error> encode_frame_bytes(
    const DepthFrame& frame);

// Decodes the header prefix only; useful for stream sniffing. Returns
// InvalidArgument on bad magic/size.
[[nodiscard]] Result<geometry::DepthFrameHeader, Error> peek_frame_header(
    const std::uint8_t* data, std::size_t size) noexcept;

}  // namespace capture
}  // namespace camlidar

#include "camlidar/capture/FrameCodec.hpp"
