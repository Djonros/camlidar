#pragma once

// STL sub-format selector.

namespace camlidar {
namespace export_ {

enum class StlFormat : int {
    Binary = 0, // 80-byte header + uint32 count + 50 bytes per triangle
    Ascii = 1,  // "solid ... facet normal ..." text form
};

}  // namespace export_
}  // namespace camlidar
