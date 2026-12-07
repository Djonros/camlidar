#pragma once

// Drives an IPipelineStage over a byte stream in chunks with checkpointed
// pause/resume. One class, one responsibility: chunking, pause policy,
// checkpoint bookkeeping. Stage logic stays in the stage.

#include <cstddef>
#include <cstdint>

#include "camlidar/Error.h"
#include "camlidar/Result.h"
#include "camlidar/pipeline/IPipelineStage.h"

namespace camlidar {
namespace pipeline {

struct PipelineRunConfig {
    std::size_t chunk_size_bytes = 1u << 20;   // 1 MiB default chunk
    std::uint32_t pause_after_chunks = 0;      // 0 = never pause by policy
    // Checkpoint payload capacity in bytes; 0 = the runner default (4 KiB,
    // enough for the older stages). Stages with large state (e.g. the
    // turntable keyframe samples) must size this explicitly.
    std::size_t checkpoint_capacity_bytes = 0;
};

struct PipelineRunOutcome {
    StageStatus final_status = StageStatus::Completed;
    std::uint32_t chunks_completed = 0;
    std::uint32_t total_chunks = 0;
};

// Runner state persisted in the checkpoint before stage state.
struct RunnerState {
    std::uint32_t runner_id = 0x52554E52;  // "RNUR" marker
    std::uint32_t chunk_size_lo32 = 0;
    std::uint32_t chunk_size_hi32 = 0;
    std::uint32_t next_chunk_index = 0;
    std::uint32_t total_chunks = 0;
    std::uint64_t input_size = 0;
};
static_assert(std::is_trivially_copyable_v<RunnerState>, "runner state is memcpy'd");

class PipelineRunner {
public:
    explicit PipelineRunner(IPipelineStage& stage) noexcept : stage_(stage) {}

    // Processes data chunk by chunk. When the pause policy or the stage
    // yields before completion, writes checkpoint_path and returns Paused.
    // data must stay alive for the duration of the call (non-owning).
    [[nodiscard]] Result<PipelineRunOutcome, Error> run(const void* data, std::size_t size,
                                                        const PipelineRunConfig& config,
                                                        const char* checkpoint_path);

    // Continues a paused run from checkpoint_path over the same input.
    // Input size must match the paused run exactly (CheckpointMismatch otherwise).
    // Applies the same pause policy with the remaining chunk budget.
    [[nodiscard]] Result<PipelineRunOutcome, Error> resume(const void* data, std::size_t size,
                                                           const PipelineRunConfig& config,
                                                           const char* checkpoint_path);

private:
    [[nodiscard]] Result<PipelineRunOutcome, Error> process_from(std::uint32_t first_chunk,
                                                                 const void* data, std::size_t size,
                                                                 const PipelineRunConfig& config,
                                                                 const char* checkpoint_path);

    IPipelineStage& stage_;
};

}  // namespace pipeline
}  // namespace camlidar
