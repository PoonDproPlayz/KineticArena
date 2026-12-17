#include "MeshSimplifier.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <unordered_map>

namespace {
struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 Cross(Vec3 a, Vec3 b) {
  return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
}
double LengthSquared(Vec3 v) { return v.x*v.x + v.y*v.y + v.z*v.z; }

struct Cell {
  int64_t x = 0;
  int64_t y = 0;
  int64_t z = 0;
  bool operator==(const Cell& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct CellHash {
  size_t operator()(const Cell& cell) const {
    size_t hash = std::hash<int64_t>{}(cell.x);
    hash ^= std::hash<int64_t>{}(cell.y) + size_t(0x9e3779b9) + (hash << 6) + (hash >> 2);
    hash ^= std::hash<int64_t>{}(cell.z) + size_t(0x9e3779b9) + (hash << 6) + (hash >> 2);
    return hash;
  }
};

struct CellAverage {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  uint32_t count = 0;
};

bool ReadTriangleVertex(const unsigned char* triangle, int vertex, Vec3& result) {
  float xyz[3]{};
  std::memcpy(xyz, triangle + 12 + vertex * 12, sizeof(xyz));
  if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2]))
    return false;
  result = {xyz[0], xyz[1], xyz[2]};
  return true;
}

bool MakeCell(Vec3 point, Vec3 low, double cell_size, Cell& cell) {
  const double x = std::floor((point.x - low.x) / cell_size);
  const double y = std::floor((point.y - low.y) / cell_size);
  const double z = std::floor((point.z - low.z) / cell_size);
  constexpr double limit = double(std::numeric_limits<int64_t>::max() / 2);
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      std::abs(x) > limit || std::abs(y) > limit || std::abs(z) > limit)
    return false;
  cell = {int64_t(x), int64_t(y), int64_t(z)};
  return true;
}

bool ClusterAtCellSize(const std::vector<unsigned char>& source,
                       uint32_t triangle_count, Vec3 low, double cell_size,
                       std::vector<unsigned char>& output) {
  // Merge nearby STL vertices into shared voxel cells, then drop triangles
  // collapsed by the merge. This keeps the exported material per body intact
  // while reducing only the visual surface; collision assets stay untouched.
  std::unordered_map<Cell, CellAverage, CellHash> cells;
  cells.reserve(std::min<size_t>(size_t(triangle_count) * 2, 500000));
  for (uint32_t triangle_index = 0; triangle_index < triangle_count; ++triangle_index) {
    const unsigned char* triangle = source.data() + 84 + size_t(triangle_index) * 50;
    for (int vertex_index = 0; vertex_index < 3; ++vertex_index) {
      Vec3 point;
      Cell cell;
      if (!ReadTriangleVertex(triangle, vertex_index, point) ||
          !MakeCell(point, low, cell_size, cell)) return false;
      auto& average = cells[cell];
      average.x += point.x;
      average.y += point.y;
      average.z += point.z;
      ++average.count;
    }
  }

  output.assign(source.begin(), source.begin() + 84);
  output.resize(84);
  output.reserve(84 + size_t(triangle_count) * 50);
  const double area_epsilon = std::max(1e-24, cell_size * cell_size * cell_size * cell_size * 1e-12);
  uint32_t output_count = 0;
  for (uint32_t triangle_index = 0; triangle_index < triangle_count; ++triangle_index) {
    const unsigned char* triangle = source.data() + 84 + size_t(triangle_index) * 50;
    Vec3 points[3];
    for (int vertex_index = 0; vertex_index < 3; ++vertex_index) {
      Vec3 point;
      Cell cell;
      if (!ReadTriangleVertex(triangle, vertex_index, point) ||
          !MakeCell(point, low, cell_size, cell)) return false;
      const auto found = cells.find(cell);
      if (found == cells.end() || found->second.count == 0) return false;
      const auto& average = found->second;
      const double divisor = double(average.count);
      points[vertex_index] = {average.x / divisor, average.y / divisor,
                              average.z / divisor};
    }
    const Vec3 normal = Cross(points[1] - points[0], points[2] - points[0]);
    const double normal_length_squared = LengthSquared(normal);
    if (!std::isfinite(normal_length_squared) || normal_length_squared <= area_epsilon)
      continue;

    unsigned char facet[50]{};
    const double inverse_length = 1.0 / std::sqrt(normal_length_squared);
    const float unit_normal[3] = {float(normal.x * inverse_length),
                                  float(normal.y * inverse_length),
                                  float(normal.z * inverse_length)};
    std::memcpy(facet, unit_normal, sizeof(unit_normal));
    for (int vertex_index = 0; vertex_index < 3; ++vertex_index) {
      const float xyz[3] = {float(points[vertex_index].x),
                            float(points[vertex_index].y),
                            float(points[vertex_index].z)};
      std::memcpy(facet + 12 + vertex_index * 12, xyz, sizeof(xyz));
    }
    std::memcpy(facet + 48, triangle + 48, 2);
    output.insert(output.end(), facet, facet + sizeof(facet));
    ++output_count;
  }
  if (output_count == 0) return false;
  std::memcpy(output.data() + 80, &output_count, sizeof(output_count));
  return true;
}
}  // namespace

bool SimplifyBinaryStl(const std::vector<unsigned char>& source,
                       double target_triangle_fraction,
                       std::vector<unsigned char>& simplified) {
  simplified.clear();
  if (source.size() < 84 || !std::isfinite(target_triangle_fraction) ||
      target_triangle_fraction <= 0.0 || target_triangle_fraction >= 0.95)
    return false;
  uint32_t triangle_count = 0;
  std::memcpy(&triangle_count, source.data() + 80, sizeof(triangle_count));
  if (triangle_count < 32 || triangle_count > 300000 ||
      source.size() != 84 + size_t(triangle_count) * 50)
    return false;

  Vec3 low{std::numeric_limits<double>::infinity(),
           std::numeric_limits<double>::infinity(),
           std::numeric_limits<double>::infinity()};
  Vec3 high{-low.x, -low.y, -low.z};
  double surface_area = 0.0;
  for (uint32_t triangle_index = 0; triangle_index < triangle_count; ++triangle_index) {
    const unsigned char* triangle = source.data() + 84 + size_t(triangle_index) * 50;
    Vec3 points[3];
    for (int vertex_index = 0; vertex_index < 3; ++vertex_index) {
      if (!ReadTriangleVertex(triangle, vertex_index, points[vertex_index])) return false;
      const Vec3 point = points[vertex_index];
      low.x = std::min(low.x, point.x); low.y = std::min(low.y, point.y);
      low.z = std::min(low.z, point.z); high.x = std::max(high.x, point.x);
      high.y = std::max(high.y, point.y); high.z = std::max(high.z, point.z);
    }
    surface_area += 0.5 * std::sqrt(LengthSquared(
      Cross(points[1] - points[0], points[2] - points[0])));
  }
  const double diagonal = std::sqrt(LengthSquared(high - low));
  if (!std::isfinite(surface_area) || surface_area <= 0.0 ||
      !std::isfinite(diagonal) || diagonal <= 1e-12)
    return false;

  const uint32_t desired_count = std::max<uint32_t>(12,
    uint32_t(std::ceil(double(triangle_count) * target_triangle_fraction)));
  double cell_size = std::sqrt(2.0 * surface_area / desired_count);
  cell_size = std::clamp(cell_size, diagonal * 1e-6, diagonal * 0.5);
  std::vector<unsigned char> candidate;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (!ClusterAtCellSize(source, triangle_count, low, cell_size, candidate))
      return false;
    uint32_t output_count = 0;
    std::memcpy(&output_count, candidate.data() + 80, sizeof(output_count));
    if (output_count <= desired_count * 1.3 || attempt == 2) break;
    cell_size = std::min(diagonal * 0.5,
      cell_size * std::sqrt(double(output_count) / desired_count) * 1.08);
  }

  uint32_t simplified_count = 0;
  std::memcpy(&simplified_count, candidate.data() + 80, sizeof(simplified_count));
  if (simplified_count >= uint32_t(std::ceil(triangle_count * 0.9))) return false;
  simplified = std::move(candidate);
  return true;
}
