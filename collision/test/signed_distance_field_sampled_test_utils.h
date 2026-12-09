/**
 * @file signed_distance_field_sampled_test_utils.h
 * @brief The triangles-versus-field query checked against a brute-force sampling of the field.
 *
 * Shared by the sampled-field test executables, one per field, so that each runs on its own: the
 * sampling oracle reads the field millions of times and dominates the run time of the signed
 * distance field tests.
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */
#ifndef TESSERACT_COLLISION_TEST_SIGNED_DISTANCE_FIELD_SAMPLED_TEST_UTILS_H
#define TESSERACT_COLLISION_TEST_SIGNED_DISTANCE_FIELD_SAMPLED_TEST_UTILS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

namespace tesseract::collision::test_sampled_sdf
{
/** @brief The field's distance at world point @p p, or +infinity where it has no answer. */
inline double fieldDistance(const tesseract::geometry::SignedDistanceField& field,
                            const Eigen::Isometry3d& pose,
                            const Eigen::Vector3d& p)
{
  const double s = field.getScale().x();
  const Eigen::Vector3d local = (pose.inverse() * p) / s;
  if (!field.getDomain().contains(local))
    return std::numeric_limits<double>::infinity();
  return field.getDistance(local) * s;
}

/** @brief The field's nearest distance over a mesh's triangles, sampled every @p spacing (brute force). */
inline double sampledNearest(const SDFTriangleTree& tree,
                             const Eigen::Isometry3d& mesh_pose,
                             const tesseract::geometry::SignedDistanceField& field,
                             const Eigen::Isometry3d& field_pose,
                             double spacing)
{
  double nearest = std::numeric_limits<double>::infinity();
  for (const auto& t : tree.triangles)
  {
    const Eigen::Vector3d a = mesh_pose * (*tree.vertices)[static_cast<std::size_t>(t[0])];
    const Eigen::Vector3d b = mesh_pose * (*tree.vertices)[static_cast<std::size_t>(t[1])];
    const Eigen::Vector3d c = mesh_pose * (*tree.vertices)[static_cast<std::size_t>(t[2])];
    const int n = static_cast<int>(std::ceil(std::max({ (b - a).norm(), (c - a).norm(), (c - b).norm() }) / spacing));
    for (int i = 0; i <= n; ++i)
      for (int j = 0; i + j <= n; ++j)
        nearest = std::min(nearest, fieldDistance(field, field_pose, a + ((b - a) * i / n) + ((c - a) * j / n)));
  }
  return nearest;
}

/**
 * @brief A sphere of radius 500 mm stored in millimetres (scale 1e-3) as a sparse band, sampled with
 * @p cells per axis.
 */
inline tesseract::geometry::SignedDistanceField::ConstPtr sparseSphereMM(int cells)
{
  const tesseract::geometry::SignedDistanceFunction sphere_mm = [](const Eigen::Vector3d& p) {
    return std::clamp(p.norm() - 500.0, -100.0, 100.0);
  };
  const auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
      sphere_mm, Eigen::Vector3d::Constant(-1000), Eigen::Vector3d::Constant(1000), Eigen::Vector3i::Constant(cells));
  return std::make_shared<const tesseract::geometry::SignedDistanceField>(
      tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 100.0, Eigen::Vector3d::Constant(1e-3));
}

/** @brief The sparse sphere at 64 cells per axis, alone. */
inline tesseract::geometry::SignedDistanceField::ConstPtr fineSphereMM() { return sparseSphereMM(64); }

/** @brief The sparse sphere at 64 cells per axis as the finer level over one at 32. */
inline tesseract::geometry::SignedDistanceField::ConstPtr layeredSphereMM()
{
  return std::make_shared<const tesseract::geometry::SignedDistanceField>(
      std::vector<tesseract::geometry::SignedDistanceField::ConstPtr>{ sparseSphereMM(64), sparseSphereMM(32) });
}

/**
 * @brief The triangles-versus-field query on an octahedron near @p field matches the brute-force
 * sampled nearest distance; the field and the mesh both rotated.
 */
inline void runTrianglesMatchSampledField(const tesseract::geometry::SignedDistanceField& field)
{
  // An octahedron of radius 40 mm.
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>(tesseract::common::VectorVector3d{
      { 0.04, 0, 0 }, { -0.04, 0, 0 }, { 0, 0.04, 0 }, { 0, -0.04, 0 }, { 0, 0, 0.04 }, { 0, 0, -0.04 } });
  const SDFTriangleTree tree = makeSDFTriangleTree(
      vertices,
      { { 0, 2, 4 }, { 2, 1, 4 }, { 1, 3, 4 }, { 3, 0, 4 }, { 2, 0, 5 }, { 1, 2, 5 }, { 3, 1, 5 }, { 0, 3, 5 } });

  Eigen::Isometry3d field_pose = Eigen::Isometry3d::Identity();
  field_pose.linear() = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  field_pose.translation() = Eigen::Vector3d(0.2, -0.1, 0.3);

  ImplicitSDFCollisionConfig config;
  config.contact_margin = 0.01;
  config.max_contacts = 1;
  int pose_index = 0;
  for (const double gap : { 0.006, 0.002, -0.002 })
    for (const double angle : { 0.3, 1.1, 2.0 })
    {
      SCOPED_TRACE(pose_index++);
      // The octahedron's centre is gap + 40 mm out from the sphere along a tilted direction, so a
      // face or edge, not a vertex, is nearest for most rotations.
      Eigen::Isometry3d mesh_pose = Eigen::Isometry3d::Identity();
      mesh_pose.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d(-1, 1, 2).normalized()).toRotationMatrix();
      const Eigen::Vector3d out = Eigen::Vector3d(1, 0.3, -0.2).normalized();
      mesh_pose.translation() = field_pose * (out * (0.5 + 0.04 + gap));

      const double expected = sampledNearest(tree, mesh_pose, field, field_pose, 0.0002);
      const std::vector<ImplicitSDFContact> contacts = collideTrianglesSDF(tree, mesh_pose, field, field_pose, config);
      if (expected > config.contact_margin)
      {
        EXPECT_TRUE(contacts.empty());
        continue;
      }
      ASSERT_EQ(contacts.size(), 1U) << expected;
      // Within the tolerance (0.5 mm) either way, plus the sampling's own slack.
      EXPECT_NEAR(contacts[0].distance, expected, 0.0006);
    }
}
}  // namespace tesseract::collision::test_sampled_sdf

#endif  // TESSERACT_COLLISION_TEST_SIGNED_DISTANCE_FIELD_SAMPLED_TEST_UTILS_H
