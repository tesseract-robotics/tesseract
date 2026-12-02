/**
 * @file convex_sdf_benchmark.cpp
 * @brief Time of one convex hull vs signed distance field check in the Bullet discrete manager.
 *
 * A hull of 734 vertices (about 22 x 24 x 21 cm) is placed above a plate's signed distance field:
 * (a) far outside the field's band, (b) 20 mm away (just past the band), 10 mm away (in it), (c) touching. A 20 cm slab
 * with only its 8 corners as vertices is also placed with its large face parallel to the plate, 10 mm away: the case
 * where a whole face, not a vertex, is nearest. Last, the same slab over the edge of a 1 mm thick wall (1 mm voxels):
 * the edge meets the face's middle, 100 mm from any vertex.
 *
 * Fields: a sparse narrow band (NanoVDB, 15 mm band clamp, 2 mm voxels; the wall 1 mm voxels) as a fused
 * sensor field would be stored, and a function-backed field of the exact distance (no band) whose function
 * counts its calls: the reads each check makes.
 *
 * Each case is checked at margins of 3, 10 and 25 mm, for ALL, CLOSEST and FIRST requests; "reads" counts the
 * field reads of an ALL check, and "1streads" of a FIRST check, against the exact (function-backed) field.
 *
 * Usage: convex_sdf_benchmark [repeats] (default 200; each case stops after about 0.3 s)
 *
 * @copyright Copyright (c) 2026, Tesseract Robotics
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/convex_hull_utils.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

using namespace tesseract::collision;
using tesseract::geometry::SignedDistanceField;

namespace
{
constexpr double kBand = 0.015;

/** @brief Signed distance to a plate whose top face is z = 0 (20 mm thick, 40 cm square). */
double plate(const Eigen::Vector3d& p)
{
  const Eigen::Vector3d q = (p - Eigen::Vector3d(0, 0, -0.01)).cwiseAbs() - Eigen::Vector3d(0.2, 0.2, 0.01);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

const Eigen::AlignedBox3d kDomain(Eigen::Vector3d(-0.2, -0.2, -0.03), Eigen::Vector3d(0.2, 0.2, 0.4));

/** @brief Reads of the counting fields' functions since it was last reset. */
std::atomic<long>& reads()
{
  static std::atomic<long> count{ 0 };
  return count;
}

/** @brief The plate's exact distance, as a function-backed field that counts its reads. */
std::shared_ptr<const SignedDistanceField> countingField()
{
  tesseract::geometry::BatchedSignedDistanceFunction f = [](const std::vector<Eigen::Vector3d>& points) {
    reads() += static_cast<long>(points.size());
    std::vector<double> d;
    d.reserve(points.size());
    for (const auto& p : points)  // the exact distance: a dense field's view, with no band
      d.push_back(plate(p));
    return d;
  };
  return std::make_shared<SignedDistanceField>(kDomain, Eigen::Vector3i(201, 201, 216), f);
}

std::shared_ptr<const SignedDistanceField> sparseField()
{
  const tesseract::geometry::SignedDistanceFunction f = [](const Eigen::Vector3d& p) {
    return std::clamp(plate(p), -kBand, kBand);
  };
  const auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
      f, kDomain.min(), kDomain.max(), Eigen::Vector3i(201, 201, 216));
  return std::make_shared<SignedDistanceField>(tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), kBand);
}

/** @brief A 1 mm thick wall in the plane x = 0, its top edge along y at z = 0. */
double wall(const Eigen::Vector3d& p)
{
  const Eigen::Vector3d q = (p - Eigen::Vector3d(0, 0, -0.05)).cwiseAbs() - Eigen::Vector3d(0.0005, 0.2, 0.05);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

const Eigen::AlignedBox3d kWallDomain(Eigen::Vector3d(-0.03, -0.03, -0.03), Eigen::Vector3d(0.03, 0.03, 0.03));

/** @brief The wall's exact distance, as a function-backed field that counts its reads. */
std::shared_ptr<const SignedDistanceField> countingWall()
{
  tesseract::geometry::BatchedSignedDistanceFunction f = [](const std::vector<Eigen::Vector3d>& points) {
    reads() += static_cast<long>(points.size());
    std::vector<double> d;
    d.reserve(points.size());
    for (const auto& p : points)
      d.push_back(wall(p));
    return d;
  };
  return std::make_shared<SignedDistanceField>(kWallDomain, Eigen::Vector3i(61, 61, 61), f);
}

/** @brief The wall as a sparse narrow band at 1 mm voxels. */
std::shared_ptr<const SignedDistanceField> sparseWall()
{
  const tesseract::geometry::SignedDistanceFunction f = [](const Eigen::Vector3d& p) {
    return std::clamp(wall(p), -kBand, kBand);
  };
  const auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
      f, kWallDomain.min(), kWallDomain.max(), Eigen::Vector3i(61, 61, 61));
  return std::make_shared<SignedDistanceField>(tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), kBand);
}

/** @brief Hull of 734 points spread over an ellipsoid (Fibonacci lattice), centred at the origin. */
std::shared_ptr<const tesseract::geometry::ConvexMesh> ellipsoidHull()
{
  tesseract::common::VectorVector3d points;
  const int n = 734;
  const double golden = M_PI * (3.0 - std::sqrt(5.0));
  for (int i = 0; i < n; ++i)
  {
    const double z = 1.0 - (2.0 * (i + 0.5) / n);
    const double r = std::sqrt(1.0 - (z * z));
    points.emplace_back(0.112 * r * std::cos(golden * i), 0.1195 * r * std::sin(golden * i), 0.105 * z);
  }
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>();
  const int face_count = createConvexHull(*vertices, *faces, points);
  return std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces, face_count);
}

/** @brief 200 x 200 x 20 mm slab with only its 8 corners as vertices, centred at the origin. */
std::shared_ptr<const tesseract::geometry::ConvexMesh> slabHull()
{
  tesseract::common::VectorVector3d points;
  for (double x : { -0.1, 0.1 })
    for (double y : { -0.1, 0.1 })
      for (double z : { -0.01, 0.01 })
        points.emplace_back(x, y, z);
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>();
  const int face_count = createConvexHull(*vertices, *faces, points);
  return std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces, face_count);
}

struct Result
{
  double us{ 0 };
  double distance{ 0 };
  bool contact{ false };
  double reads{ 0 };  ///< Field reads of one check (counting fields only)
};

Result run(const std::shared_ptr<const SignedDistanceField>& field,
           const std::shared_ptr<const tesseract::geometry::ConvexMesh>& hull,
           double bottom_z,
           double half_height,
           double margin,
           ContactTestType type,
           int repeats)
{
  BulletDiscreteBVHManager checker;
  checker.addCollisionObject(
      "field", 0, CollisionShapesConst{ field }, tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() });
  checker.addCollisionObject(
      "hull", 0, CollisionShapesConst{ hull }, tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() });
  checker.setActiveCollisionObjects({ "field", "hull" });
  checker.setDefaultCollisionMargin(margin);
  tesseract::common::LinkIdTransformMap location;
  location["field"] = Eigen::Isometry3d::Identity();
  location["hull"] = Eigen::Isometry3d(Eigen::Translation3d(0.0, 0.0, bottom_z + half_height));
  checker.setCollisionObjectsTransform(location);

  Result out;
  std::vector<double> times;
  times.reserve(static_cast<std::size_t>(repeats));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  for (int i = 0; i < repeats && (i < 3 || std::chrono::steady_clock::now() < deadline); ++i)
  {
    ContactResultMap result;
    reads() = 0;
    const auto start = std::chrono::steady_clock::now();
    checker.contactTest(result, ContactRequest(type));
    times.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count());
    out.reads = static_cast<double>(reads().load());
    ContactResultVector v;
    result.flattenMoveResults(v);
    out.contact = !v.empty();
    out.distance = std::numeric_limits<double>::infinity();
    for (const auto& c : v)
      out.distance = std::min(out.distance, c.distance);
  }
  std::nth_element(times.begin(), times.begin() + static_cast<std::ptrdiff_t>(times.size() / 2), times.end());
  out.us = times[times.size() / 2];
  return out;
}
}  // namespace

int main(int argc, char** argv)
{
  const int repeats = (argc > 1) ? std::max(1, std::atoi(argv[1])) : 200;
  const auto sparse = sparseField();
  const auto counting = countingField();
  const auto ellipsoid = ellipsoidHull();
  const auto slab = slabHull();
  std::printf("ellipsoid hull: %d vertices, %d faces; band clamp %.0f mm; median time per check (us)\n",
              ellipsoid->getVertexCount(),
              ellipsoid->getFaceCount(),
              kBand * 1e3);

  struct Case
  {
    std::string name;
    std::shared_ptr<const tesseract::geometry::ConvexMesh> hull;
    double half_height;
    double gap;
    bool over_wall;
  };
  const std::vector<Case> cases{ { "ellipsoid, 100 mm away", ellipsoid, 0.105, 0.100, false },
                                 { "ellipsoid,  20 mm away", ellipsoid, 0.105, 0.020, false },
                                 { "ellipsoid,  10 mm away", ellipsoid, 0.105, 0.010, false },
                                 { "ellipsoid,   2 mm away", ellipsoid, 0.105, 0.002, false },
                                 { "ellipsoid, 0.5 mm into", ellipsoid, 0.105, -0.0005, false },
                                 { "slab face,  10 mm away", slab, 0.01, 0.010, false },
                                 { "slab face,   2 mm away", slab, 0.01, 0.002, false },
                                 { "slab face, 0.5 mm into", slab, 0.01, -0.0005, false },
                                 { "slab over wall,  3 mm", slab, 0.01, 0.003, true },
                                 { "slab over wall, 1 mm in", slab, 0.01, -0.001, true } };
  const auto sparse_wall = sparseWall();
  const auto counting_wall = countingWall();
  const auto mm = [](const Result& r) { return r.contact ? r.distance * 1e3 : std::nan(""); };

  for (const double margin : { 0.003, 0.010, 0.025 })
  {
    std::printf("\nmargin %.0f mm\n%-24s %9s %8s %9s %8s %9s %8s %8s %8s\n",
                margin * 1e3,
                "case",
                "ALL us",
                "mm",
                "CLOSE us",
                "mm",
                "FIRST us",
                "mm",
                "reads",
                "1streads");
    for (const auto& c : cases)
    {
      const auto& field = c.over_wall ? sparse_wall : sparse;
      const Result all = run(field, c.hull, c.gap, c.half_height, margin, ContactTestType::ALL, repeats);
      const Result closest = run(field, c.hull, c.gap, c.half_height, margin, ContactTestType::CLOSEST, repeats);
      const Result first = run(field, c.hull, c.gap, c.half_height, margin, ContactTestType::FIRST, repeats);
      const auto& exact = c.over_wall ? counting_wall : counting;
      const Result counted = run(exact, c.hull, c.gap, c.half_height, margin, ContactTestType::ALL, 1);
      const Result counted_first = run(exact, c.hull, c.gap, c.half_height, margin, ContactTestType::FIRST, 1);
      std::printf("%-24s %9.1f %8.2f %9.1f %8.2f %9.1f %8.2f %8.0f %8.0f\n",
                  c.name.c_str(),
                  all.us,
                  mm(all),
                  closest.us,
                  mm(closest),
                  first.us,
                  mm(first),
                  counted.reads,
                  counted_first.reads);
    }
  }
  return 0;
}
