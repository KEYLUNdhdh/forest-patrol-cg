#pragma once

#include "geometry.hpp"
#include <vector>

namespace fl {

// closedPath contains samples on the ground plane in traversal order. It may
// repeat its first sample at the end. Depth is clamped to [1, 4].
struct TreeRange {std::size_t first, last; Vec3 min, max;};
Mesh buildForest(const std::vector<Vec3>& closedPath, int depth, unsigned seed = 2026,
                 std::vector<TreeRange>* treeRanges = nullptr);
Vec3 clearCamera(const Mesh&,const std::vector<TreeRange>&,Vec3 target,Vec3 desiredEye);

} // namespace fl
