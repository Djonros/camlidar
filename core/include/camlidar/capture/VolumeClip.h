#pragma once

// Front-gate on integrated world samples (sphere). Moved out of FusionStage.h
// (v0.1.18) so the TSDF volume can consume it without a circular include.
// Disabled by default so checkpoints stay replay-equivalent: the clip is not
// serialized.
#include <cstdint>

namespace camlidar {
namespace capture {

struct VolumeClip {
    bool enabled = false;
    double center[3] = {0.0, 0.0, 0.0};
    double radius = 0.5;
};

}  // namespace capture
}  // namespace camlidar
