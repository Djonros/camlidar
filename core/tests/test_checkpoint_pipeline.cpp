#include "doctest.h"

#include "camlidar/pipeline/CheckpointStore.h"
#include "camlidar/pipeline/IPipelineStage.h"
#include "camlidar/pipeline/PipelineRunner.h"

#include <cstring>
#include <string>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {

using camlidar::CoreError;
using camlidar::Error;
using camlidar::pipeline::CheckpointReader;
using camlidar::pipeline::CheckpointWriter;
using camlidar::pipeline::ChunkView;
using camlidar::pipeline::IPipelineStage;
using camlidar::pipeline::PipelineRunConfig;
using camlidar::pipeline::PipelineRunner;
using camlidar::pipeline::StageStatus;

constexpr std::uint32_t kStageId = 777;

// Synthetic stage: folds every chunk byte into a rolling checksum.
// State is POD, so pause/resume must restore it exactly; any resume bug
// shows up as a checksum mismatch against the uninterrupted run.
class FoldingStage final : public IPipelineStage {
public:
    std::uint32_t stage_type_id() const noexcept override { return kStageId; }

    camlidar::Result<camlidar::pipeline::StageStatus, Error> process_chunk(ChunkView chunk) override {
        const auto* bytes = reinterpret_cast<const unsigned char*>(chunk.data);
        for (std::size_t i = 0; i < chunk.size_bytes; ++i) {
            checksum_ = (checksum_ * 31u + bytes[i]) & 0xFFFFFFFFu;
            ++byte_count_;
        }
        ++chunks_seen_;
        return StageStatus::Completed;
    }

    camlidar::Result<void, Error> on_pause(camlidar::pipeline::CheckpointWriter& writer) override {
        auto w1 = writer.write_pod(checksum_);
        auto w2 = writer.write_pod(byte_count_);
        auto w3 = writer.write_pod(chunks_seen_);
        if (!w1) return w1;
        if (!w2) return w2;
        return w3;
    }

    camlidar::Result<void, Error> on_resume(camlidar::pipeline::CheckpointReader& reader) override {
        auto r1 = reader.read_pod(checksum_);
        auto r2 = reader.read_pod(byte_count_);
        auto r3 = reader.read_pod(chunks_seen_);
        if (!r1) return r1;
        if (!r2) return r2;
        return r3;
    }

    std::uint32_t checksum_ = 2166136261u;
    std::uint64_t byte_count_ = 0;
    std::uint32_t chunks_seen_ = 0;
};

std::vector<std::byte> make_input(std::size_t bytes) {
    std::vector<std::byte> data(bytes);
    for (std::size_t i = 0; i < bytes; ++i) {
        data[i] = static_cast<std::byte>(static_cast<unsigned char>((i * 131u + 17u) & 0xFFu));
    }
    return data;
}

std::string checkpoint_path() {
#if defined(_WIN32)
    char dir[MAX_PATH];
    const DWORD n = GetTempPathA(MAX_PATH, dir);
    return std::string(dir, n) + "camlidar_pipe_test.ckpt";
#else
    return std::string("/tmp/camlidar_pipe_test.ckpt");
#endif
}

PipelineRunConfig make_config(std::size_t chunk_size, std::uint32_t pause_after) {
    PipelineRunConfig cfg;
    cfg.chunk_size_bytes = chunk_size;
    cfg.pause_after_chunks = pause_after;
    return cfg;
}

}  // namespace

TEST_CASE("checkpoint writer-reader round trip preserves pod state") {
    const std::string path = checkpoint_path();

    {
        auto writer = CheckpointWriter::create(path.c_str(), 42, 1024);
        REQUIRE(writer.is_ok());
        CHECK(writer.value().write_pod(std::uint32_t{123456789}).is_ok());
        const double pi = 3.141592653589793;
        CHECK(writer.value().write_pod(pi).is_ok());
        const char msg[8] = {'c', 'a', 'm', 'l', 'i', 'd', 'a', 'r'};
        CHECK(writer.value().write_bytes(msg, 8).is_ok());
        CHECK(writer.value().finalize().is_ok());
    }

    CheckpointReader reader;
    auto opened = reader.open(path.c_str(), 42);
    REQUIRE(opened.is_ok());
    CHECK(reader.stage_type_id() == 42);
    CHECK(reader.payload_size() == 4 + 8 + 8);

    std::uint32_t u = 0;
    double d = 0;
    char msg[8] = {};
    CHECK(reader.read_pod(u).is_ok());
    CHECK(reader.read_pod(d).is_ok());
    CHECK(reader.read_bytes(msg, 8).is_ok());
    CHECK(u == 123456789);
    CHECK(d == 3.141592653589793);
    CHECK(std::memcmp(msg, "camlidar", 8) == 0);
}

TEST_CASE("reader rejects wrong stage id") {
    const std::string path = checkpoint_path();
    {
        auto writer = CheckpointWriter::create(path.c_str(), 1, 64);
        REQUIRE(writer.is_ok());
        CHECK(writer.value().write_pod(std::uint64_t{1}).is_ok());
        CHECK(writer.value().finalize().is_ok());
    }
    CheckpointReader reader;
    auto opened = reader.open(path.c_str(), 2);
    REQUIRE_FALSE(opened.is_ok());
    CHECK(opened.error().code == CoreError::CheckpointMismatch);
}

TEST_CASE("reader rejects corrupted payload via hash") {
    const std::string path = checkpoint_path();
    {
        auto writer = CheckpointWriter::create(path.c_str(), 5, 64);
        REQUIRE(writer.is_ok());
        CHECK(writer.value().write_pod(std::uint32_t{0xDEADBEEF}).is_ok());
        CHECK(writer.value().finalize().is_ok());
    }
    // Flip one payload byte through the raw mapping (the hash covers it).
    {
        ::camlidar::io::MappedFile f;
        REQUIRE(f.open(path.c_str(), ::camlidar::io::MapMode::ReadWrite).is_ok());
        f.data()[sizeof(camlidar::pipeline::CheckpointHeader)] = static_cast<std::byte>(static_cast<unsigned char>(f.data()[sizeof(camlidar::pipeline::CheckpointHeader)]) ^ 0x01u);
        CHECK(f.flush().is_ok());
        f.close();
    }
    CheckpointReader reader;
    auto opened = reader.open(path.c_str(), 5);
    REQUIRE_FALSE(opened.is_ok());
    CHECK(opened.error().code == CoreError::CheckpointMismatch);
}

TEST_CASE("writer rejects writes after finalize and rejects overflow") {
    const std::string path = checkpoint_path();
    auto writer = CheckpointWriter::create(path.c_str(), 9, 16);
    REQUIRE(writer.is_ok());
    CHECK(writer.value().write_bytes("0123456789ABCDEF", 16).is_ok());
    auto over = writer.value().write_pod(std::uint32_t{1});
    REQUIRE_FALSE(over.is_ok());
    CHECK(over.error().code == CoreError::OutOfMemory);
    CHECK(writer.value().finalize().is_ok());
    auto after = writer.value().write_pod(std::uint32_t{2});
    REQUIRE_FALSE(after.is_ok());
    CHECK(after.error().code == CoreError::InvalidArgument);
}

TEST_CASE("paused run then resume reproduces the uninterrupted result bit-exactly") {
    const std::size_t input_size = 100'000;
    auto input = make_input(input_size);

    const std::size_t chunk_size = 9'973;  // deliberately non-dividing
    constexpr std::uint32_t kPauseAfter = 4;

    // Continuous reference run.
    FoldingStage reference_stage;
    PipelineRunner reference_runner(reference_stage);
    auto full = reference_runner.run(input.data(), input.size(),
                                     make_config(chunk_size, 0),
                                     checkpoint_path().c_str());
    REQUIRE(full.is_ok());
    CHECK(full.value().final_status == StageStatus::Completed);
    CHECK(full.value().chunks_completed == full.value().total_chunks);

    // Paused run: policy stops after kPauseAfter chunks.
    FoldingStage paused_stage;
    PipelineRunner paused_runner(paused_stage);
    auto first_leg = paused_runner.run(input.data(), input.size(),
                                       make_config(chunk_size, kPauseAfter),
                                       checkpoint_path().c_str());
    REQUIRE(first_leg.is_ok());
    CHECK(first_leg.value().final_status == StageStatus::Paused);
    CHECK(first_leg.value().chunks_completed == kPauseAfter);

    // Resume with pause policy disabled runs to completion.
    auto second_leg = paused_runner.resume(input.data(), input.size(),
                                           make_config(chunk_size, 0),
                                           checkpoint_path().c_str());
    REQUIRE(second_leg.is_ok());
    CHECK(second_leg.value().final_status == StageStatus::Completed);
    CHECK(second_leg.value().chunks_completed == second_leg.value().total_chunks);

    // Bit-exactness of the folded state: resumed run equals reference run.
    CHECK(paused_stage.checksum_ == reference_stage.checksum_);
    CHECK(paused_stage.byte_count_ == reference_stage.byte_count_);
    CHECK(paused_stage.chunks_seen_ == reference_stage.chunks_seen_);
}

TEST_CASE("resume with mismatched input size fails with CheckpointMismatch") {
    const std::string path = checkpoint_path();
    auto input_a = make_input(50'000);
    auto input_b = make_input(60'000);

    FoldingStage stage;
    PipelineRunner runner(stage);
    auto first_leg = runner.run(input_a.data(), input_a.size(),
                                make_config(10'000, 2), path.c_str());
    REQUIRE(first_leg.is_ok());
    CHECK(first_leg.value().final_status == StageStatus::Paused);

    auto bad = runner.resume(input_b.data(), input_b.size(),
                             make_config(10'000, 0), path.c_str());
    REQUIRE_FALSE(bad.is_ok());
    CHECK(bad.error().code == CoreError::CheckpointMismatch);
}

TEST_CASE("resume with mismatched chunk size fails with CheckpointMismatch") {
    const std::string path = checkpoint_path();
    auto input = make_input(50'000);

    FoldingStage stage;
    PipelineRunner runner(stage);
    auto first_leg = runner.run(input.data(), input.size(),
                                make_config(10'000, 2), path.c_str());
    REQUIRE(first_leg.is_ok());

    auto bad = runner.resume(input.data(), input.size(),
                             make_config(7'000, 0), path.c_str());
    REQUIRE_FALSE(bad.is_ok());
    CHECK(bad.error().code == CoreError::CheckpointMismatch);
}

TEST_CASE("paused checkpoint binds to its own stage type id") {
    const std::string path = checkpoint_path();
    auto input = make_input(30'000);

    class TinyStage final : public IPipelineStage {
    public:
        std::uint32_t stage_type_id() const noexcept override { return kStageId + 2; }
        camlidar::Result<camlidar::pipeline::StageStatus, Error> process_chunk(ChunkView chunk) override {
            ++count_;
            (void)chunk;
            return StageStatus::Completed;
        }
        camlidar::Result<void, Error> on_pause(camlidar::pipeline::CheckpointWriter& writer) override {
            return writer.write_pod(count_);
        }
        camlidar::Result<void, Error> on_resume(camlidar::pipeline::CheckpointReader& reader) override {
            return reader.read_pod(count_);
        }
        std::uint32_t count_ = 0;
    };

    TinyStage stage;
    PipelineRunner runner(stage);
    auto leg1 = runner.run(input.data(), input.size(), make_config(8'000, 1), path.c_str());
    REQUIRE(leg1.is_ok());
    CHECK(leg1.value().final_status == StageStatus::Paused);

    // Opening with the wrong expected id must fail (file holds kStageId+2).
    CheckpointReader wrong;
    auto wrong_open = wrong.open(path.c_str(), kStageId);
    CHECK_FALSE(wrong_open.is_ok());

    auto leg2 = runner.resume(input.data(), input.size(), make_config(8'000, 0), path.c_str());
    REQUIRE(leg2.is_ok());
    CHECK(leg2.value().final_status == StageStatus::Completed);
    CHECK(stage.count_ == 4);  // ceil(30000/8000) == 4 chunks total
}
