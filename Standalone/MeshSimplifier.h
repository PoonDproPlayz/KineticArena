#pragma once

#include <vector>

// Creates a display-only, vertex-clustered copy of a binary STL. Returns true
// only when it produced a valid mesh with meaningfully fewer triangles.
bool SimplifyBinaryStl(const std::vector<unsigned char>& source,
                       double target_triangle_fraction,
                       std::vector<unsigned char>& simplified);
