#pragma once

// PLY sub-format selector.

namespace camlidar {
namespace export_ {

enum class PlyFormat : int {
    Ascii = 0,        // portable, human-readable, used by tests
    BinaryLittle = 1, // planned: binary_little_endian 1.0
};

}  // namespace export_
}  // namespace camlidar
