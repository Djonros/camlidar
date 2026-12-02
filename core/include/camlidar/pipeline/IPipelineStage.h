#pragma once

// Chunked pipeline stage contract.
//
// Heavy work (fusion, meshing, texturing) runs in bounded chunks with
// checkpoints so the app can pause on thermal pressure and resume later
// without losing progress. Chunk data is passed as non-owning views: stages
// never own or copy frame storage through this interface.

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/pipeline/CheckpointStore.h"

namespace camlidar {
namespace pipeline {

enum class StageStatus : int {
    Completed = 0,  // stage finished all work for this chunk stream
    Paused = 1,     // stage yields voluntarily (thermal/chunk budget)
};

// Non-owning view of one chunk of the input stream.
struct ChunkView {
    const std::byte* data = nullptr;
    std::size_t size_bytes = 0;
    std::uint32_t chunk_index = 0;   // 0-based
    std::uint32_t chunk_count = 1;   // total chunks in this run
};

class IPipelineStage {
public:
    virtual ~IPipelineStage() = default;

    // Stable id written into checkpoints; must be unique per stage class.
    [[nodiscard]] virtual std::uint32_t stage_type_id() const noexcept = 0;

    // Processes one chunk. last_chunk is derived from chunk_index/chunk_count.
    [[nodiscard]] virtual Result<StageStatus, Error> process_chunk(ChunkView chunk) = 0;

    // Serializes stage state before a pause. Writer is positioned after the
    // runner block; write whole state, do not seek.
    [[nodiscard]] virtual Result<void, Error> on_pause(CheckpointWriter& writer) = 0;

    // Restores stage state after a pause, reading exactly the bytes written
    // by on_pause. Mismatched layout must return CheckpointMismatch.
    [[nodiscard]] virtual Result<void, Error> on_resume(CheckpointReader& reader) = 0;
};

}  // namespace pipeline
}  // namespace camlidar
