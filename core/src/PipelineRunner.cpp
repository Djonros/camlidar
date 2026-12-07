#include "camlidar/pipeline/PipelineRunner.h"

#include <cstring>

namespace camlidar {
namespace pipeline {

namespace {
constexpr std::uint32_t kRunnerMarker = 0x52554E52u;  // "RNUR"
}

Result<PipelineRunOutcome, Error> PipelineRunner::run(const void* data, std::size_t size,
                                                      const PipelineRunConfig& config,
                                                      const char* checkpoint_path) {
    if ((data == nullptr && size != 0) || config.chunk_size_bytes == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    return process_from(0, data, size, config, checkpoint_path);
}

Result<PipelineRunOutcome, Error> PipelineRunner::resume(const void* data, std::size_t size,
                                                         const PipelineRunConfig& config,
                                                         const char* checkpoint_path) {
    if ((data == nullptr && size != 0) || config.chunk_size_bytes == 0) {
        return make_unexpected(Error{CoreError::InvalidArgument, 0});
    }

    CheckpointReader reader;
    auto opened = reader.open(checkpoint_path, stage_.stage_type_id());
    if (!opened) {
        return make_unexpected(opened.error());
    }

    RunnerState runner_state{};
    auto state_read = reader.read_pod(runner_state);
    if (!state_read) {
        return make_unexpected(state_read.error());
    }
    if (runner_state.runner_id != kRunnerMarker) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 10});
    }
    const std::uint64_t saved_chunk =
        static_cast<std::uint64_t>(runner_state.chunk_size_lo32) |
        (static_cast<std::uint64_t>(runner_state.chunk_size_hi32) << 32u);
    if (saved_chunk != static_cast<std::uint64_t>(config.chunk_size_bytes) ||
        runner_state.input_size != static_cast<std::uint64_t>(size)) {
        return make_unexpected(Error{CoreError::CheckpointMismatch, 11});
    }

    auto stage_resumed = stage_.on_resume(reader);
    if (!stage_resumed) {
        return make_unexpected(stage_resumed.error());
    }

    return process_from(runner_state.next_chunk_index, data, size, config, checkpoint_path);
}

Result<PipelineRunOutcome, Error> PipelineRunner::process_from(std::uint32_t first_chunk,
                                                               const void* data, std::size_t size,
                                                               const PipelineRunConfig& config,
                                                               const char* checkpoint_path) {
    const std::uint32_t total_chunks =
        static_cast<std::uint32_t>((size + config.chunk_size_bytes - 1) / config.chunk_size_bytes);

    std::uint32_t chunk_index = first_chunk;
    bool paused = false;

    while (chunk_index < total_chunks) {
        // Voluntary pause policy: stop once chunk_index reaches the budget.
        if (config.pause_after_chunks != 0 && chunk_index >= config.pause_after_chunks) {
            paused = true;
            break;
        }

        const std::size_t offset = static_cast<std::size_t>(chunk_index) * config.chunk_size_bytes;
        const std::size_t remaining = size - offset;
        const std::size_t chunk_len = remaining < config.chunk_size_bytes
                                          ? remaining
                                          : config.chunk_size_bytes;

        ChunkView view{};
        view.data = static_cast<const std::byte*>(data) + offset;
        view.size_bytes = chunk_len;
        view.chunk_index = chunk_index;
        view.chunk_count = total_chunks;

        auto processed = stage_.process_chunk(view);
        if (!processed) {
            return make_unexpected(processed.error());
        }
        if (processed.value() == StageStatus::Paused) {
            paused = true;
            break;
        }
        ++chunk_index;
    }

    PipelineRunOutcome outcome{};
    outcome.total_chunks = total_chunks;
    outcome.chunks_completed = chunk_index;

    if (!paused) {
        outcome.final_status = StageStatus::Completed;
        return outcome;
    }

    // Persist checkpoint: runner block first, then stage state.
    const std::size_t payload_capacity =
        config.checkpoint_capacity_bytes != 0
            ? config.checkpoint_capacity_bytes
            : sizeof(RunnerState) + 4096;
    auto writer_result = CheckpointWriter::create(checkpoint_path, stage_.stage_type_id(),
                                                  payload_capacity);
    Result<void, Error> write_status = make_unexpected(Error{CoreError::IoFailure, 0});
    if (auto* writer = writer_result.value_ptr()) {
        RunnerState runner_state{};
        runner_state.runner_id = kRunnerMarker;
        runner_state.chunk_size_lo32 =
            static_cast<std::uint32_t>(config.chunk_size_bytes & 0xFFFFFFFFu);
        runner_state.chunk_size_hi32 = static_cast<std::uint32_t>(config.chunk_size_bytes >> 32u);
        runner_state.next_chunk_index = chunk_index;
        runner_state.total_chunks = total_chunks;
        runner_state.input_size = static_cast<std::uint64_t>(size);

        write_status = writer->write_pod(runner_state);
        if (write_status) {
            write_status = stage_.on_pause(*writer);
        }
        if (write_status) {
            write_status = writer->finalize();
        }
    } else {
        write_status = make_unexpected(writer_result.error());
    }

    if (!write_status) {
        return make_unexpected(write_status.error());
    }

    outcome.final_status = StageStatus::Paused;
    return outcome;
}

}  // namespace pipeline
}  // namespace camlidar
