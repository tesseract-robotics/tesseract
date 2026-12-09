/**
 * @file collision_signed_distance_field_unit.cpp
 * @brief Discrete collision tests for the volumetric SignedDistanceField geometry against a sphere.
 *
 * A signed distance field for a sphere of radius R centered at the origin is discretized at runtime
 * and added to the Bullet and FCL backends, which both query it in place through the shared implicit
 * solver. A probe is then placed at known locations and the reported contact distance is validated.
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/bullet/bullet_collision_shape_cache.h>
#include <tesseract/collision/bullet/tesseract_sdf_collision_shape.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/collision/common.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

using namespace tesseract::collision;

namespace
{
CollisionShapePtr makeSphereSDF()
{
  // f(p) = ||p|| - 0.5 sampled over [-1, 1]^3 at 16 samples per axis.
  const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
  return tesseract::geometry::createDiscreteSignedDistanceField(
      sphere, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i(16, 16, 16));
}

/** @brief The sphere of makeSphereSDF sampled with @p cells per axis. */
CollisionShapePtr gridSphereSDF(int cells)
{
  const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
  return tesseract::geometry::createDiscreteSignedDistanceField(
      sphere, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i::Constant(cells));
}

/**
 * @brief The sphere of makeSphereSDF as a sparse field (one NanoVDB grid, read in place), sampled
 * with @p cells per axis. Like the grid above it is interpolated trilinearly, so its accuracy
 * follows its spacing.
 */
CollisionShapePtr sparseSphereSDF(int cells)
{
  const auto dense = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(gridSphereSDF(cells));
  return std::make_shared<tesseract::geometry::SignedDistanceField>(
      tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 0.0);
}

/** @brief sparseSphereSDF at makeSphereSDF's resolution (16 samples per axis). */
CollisionShapePtr makeSparseSphereSDF() { return sparseSphereSDF(16); }

using SDFFactory = std::function<CollisionShapePtr()>;

void addObjects(DiscreteContactManager& checker, const SDFFactory& make_sdf = makeSphereSDF)
{
  // SDF link (concave sphere distance field)
  CollisionShapesConst sdf_shapes{ make_sdf() };
  tesseract::common::VectorIsometry3d sdf_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, sdf_shapes, sdf_poses, true);

  // Probe sphere
  CollisionShapesConst sphere_shapes{ std::make_shared<tesseract::geometry::Sphere>(0.1) };
  tesseract::common::VectorIsometry3d sphere_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sphere_link", 0, sphere_shapes, sphere_poses, true);

  checker.setActiveCollisionObjects({ "sdf_link", "sphere_link" });
  checker.setDefaultCollisionMargin(0.0);
}

void runSDFTest(DiscreteContactManager& checker, const SDFFactory& make_sdf = makeSphereSDF)
{
  addObjects(checker, make_sdf);

  // Place the probe sphere center just inside the SDF surface: SDF(0.45,0,0) = 0.45 - 0.5 = -0.05.
  // Reported contact distance = SDF(center) - sphere_radius = -0.05 - 0.1 = -0.15.
  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
  sphere_tf.translation().x() = 0.45;
  location["sphere_link"] = sphere_tf;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));

  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  // The penetration distance should be negative and close to the analytic value.
  EXPECT_LT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, -0.15, 0.02);

  // The SDF gradient must be surfaced as the contact normal -- trajopt's collision Jacobian
  // (J^T * normal) depends on it. For a sphere field probed along +x the gradient is radial, so
  // the normal must be populated, unit length, and aligned with the x-axis.
  const Eigen::Vector3d& normal = result_vector[0].normal;
  EXPECT_NEAR(normal.norm(), 1.0, 1e-3);
  EXPECT_NEAR(std::abs(normal.x()), 1.0, 0.05);
  EXPECT_NEAR(normal.y(), 0.0, 0.05);
  EXPECT_NEAR(normal.z(), 0.0, 0.05);

  // Move the probe sphere well outside the SDF surface -> no contact at zero margin.
  sphere_tf.translation().x() = 0.9;  // SDF here = 0.4, far beyond the sphere radius
  checker.setCollisionObjectsTransform("sphere_link", sphere_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}

void runSDFPositiveDistanceTest(DiscreteContactManager& checker, const SDFFactory& make_sdf = makeSphereSDF)
{
  // POSITIVE-distance (separation) contacts are the load-bearing case for motion
  // planning: TrajOpt's collision costs, contact-check gates, and OMPL admission
  // margins all consume contacts reported at distance > 0 within the configured
  // margin band -- never just boolean penetration. A backend that only reports
  // penetrating contacts silently breaks every margin-based consumer.
  addObjects(checker, make_sdf);
  checker.setDefaultCollisionMargin(0.05);  // report contacts out to 5cm separation

  // Probe center at x = 0.63: SDF(center) = 0.63 - 0.5 = 0.13; separation to the
  // probe sphere surface = 0.13 - 0.1 = +0.03, INSIDE the 0.05 margin band.
  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
  sphere_tf.translation().x() = 0.63;
  location["sphere_link"] = sphere_tf;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_GT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, 0.03, 0.02);

  // Gradient normal must be surfaced for separated contacts too (trajopt pushes
  // AWAY along it before penetration ever happens).
  const Eigen::Vector3d& normal = result_vector[0].normal;
  EXPECT_NEAR(normal.norm(), 1.0, 1e-3);
  EXPECT_NEAR(std::abs(normal.x()), 1.0, 0.05);

  // Separation OUTSIDE the margin band: at x = 0.75 the SDF at the probe center
  // is 0.25, so separation = 0.25 - 0.1 = +0.15 > the 0.05 margin -> no contact.
  sphere_tf.translation().x() = 0.75;
  checker.setCollisionObjectsTransform("sphere_link", sphere_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}

/** @brief The sphere at 32 samples per axis: two interpolated grids add their errors, so the pair is sampled finer. */
CollisionShapePtr fineSphereSDF() { return gridSphereSDF(32); }

void runSDFPairTest(DiscreteContactManager& checker,
                    const SDFFactory& make_sdf0 = fineSphereSDF,
                    const SDFFactory& make_sdf1 = fineSphereSDF)
{
  CollisionShapesConst sdf0_shapes{ make_sdf0() };
  CollisionShapesConst sdf1_shapes{ make_sdf1() };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf0_link", 0, sdf0_shapes, poses, true);
  checker.addCollisionObject("sdf1_link", 0, sdf1_shapes, poses, true);
  checker.setActiveCollisionObjects({ "sdf0_link", "sdf1_link" });

  tesseract::common::LinkIdTransformMap location;
  location["sdf0_link"] = Eigen::Isometry3d::Identity();
  location["sdf1_link"] = Eigen::Translation3d(0.8, 0.0, 0.0) * Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  const ContactResult& penetrating_contact = result_vector.front();
  const double expected_normal_x = (penetrating_contact.link_ids[0] == "sdf0_link") ? 1.0 : -1.0;
  EXPECT_NEAR(penetrating_contact.distance, -0.2, 0.02);
  EXPECT_NEAR(penetrating_contact.normal.norm(), 1.0, 1e-3);
  EXPECT_NEAR(penetrating_contact.normal.x(), expected_normal_x, 0.05);
  const double penetrating_projected_distance =
      (penetrating_contact.nearest_points[1] - penetrating_contact.nearest_points[0]).dot(penetrating_contact.normal);
  EXPECT_NEAR(penetrating_projected_distance, penetrating_contact.distance, 1e-3);

  checker.setCollisionMarginPair("sdf0_link", "sdf1_link", 0.05);
  location["sdf1_link"] = Eigen::Translation3d(1.03, 0.0, 0.0) * Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);
  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  ASSERT_FALSE(result_vector.empty());
  const ContactResult& separated_contact = result_vector.front();
  EXPECT_NEAR(separated_contact.distance, 0.03, 0.02);
  const double separated_projected_distance =
      (separated_contact.nearest_points[1] - separated_contact.nearest_points[0]).dot(separated_contact.normal);
  EXPECT_NEAR(separated_projected_distance, separated_contact.distance, 1e-3);

  location["sdf1_link"] = Eigen::Translation3d(1.06, 0.0, 0.0) * Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);
  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}
/**
 * @brief A field stored at half size and scaled by 2: f(p) = ||p|| - 0.25 over [-0.5, 0.5]^3, so the
 * world surface is a sphere of radius 0.5. Contacts must come out in scaled (world) units.
 */
void runScaledSDFTest(DiscreteContactManager& checker, bool sparse)
{
  const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.25; };
  const Eigen::Vector3d scale = Eigen::Vector3d::Constant(2.0);
  auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
      sphere, Eigen::Vector3d::Constant(-0.5), Eigen::Vector3d::Constant(0.5), Eigen::Vector3i::Constant(16), scale);
  CollisionShapePtr field = dense;
  if (sparse)
  {
    field = std::make_shared<tesseract::geometry::SignedDistanceField>(
        tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 0.0, scale);
  }
  addObjects(checker, [&field] { return field; });
  checker.setDefaultCollisionMargin(0.05);

  // Probe (radius 0.1) centre at x = 0.45: world SDF -0.05, so distance -0.15.
  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
  sphere_tf.translation().x() = 0.45;
  location["sphere_link"] = sphere_tf;
  checker.setCollisionObjectsTransform(location);
  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  ASSERT_FALSE(result_vector.empty());
  EXPECT_NEAR(result_vector[0].distance, -0.15, 0.02);
  EXPECT_NEAR(std::abs(result_vector[0].normal.x()), 1.0, 0.05);

  // Centre at x = 0.63: world SDF 0.13, separation +0.03 inside the 0.05 margin.
  sphere_tf.translation().x() = 0.63;
  checker.setCollisionObjectsTransform("sphere_link", sphere_tf);
  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  ASSERT_FALSE(result_vector.empty());
  EXPECT_NEAR(result_vector[0].distance, 0.03, 0.02);
}
}  // namespace

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimple)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVH)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimplePositiveDistance)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFPositiveDistanceTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHPositiveDistance)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFPositiveDistanceTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVH)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHPositiveDistance)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFPositiveDistanceTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSDFPair)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFPairTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleSDFPair)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFPairTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSDFPair)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFPairTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLRejectsUnsupportedSDFPair)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  CollisionShapesConst sdf_shapes{ makeSphereSDF() };
  CollisionShapesConst plane_shapes{ std::make_shared<tesseract::geometry::Plane>(0.0, 0.0, 1.0, 0.0) };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, sdf_shapes, poses, true);
  checker.addCollisionObject("plane_link", 0, plane_shapes, poses, true);
  checker.setActiveCollisionObjects({ "sdf_link", "plane_link" });

  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  location["plane_link"] = Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  EXPECT_THROW(checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST)), std::runtime_error);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLRejectsNonuniformSDFScale)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  const Eigen::AlignedBox3d domain(Eigen::Vector3d::Constant(-1.0), Eigen::Vector3d::Constant(1.0));
  auto sdf = std::make_shared<tesseract::geometry::SignedDistanceField>(
      domain, Eigen::Vector3i(2, 2, 2), std::vector<double>(8, 0.0), Eigen::Vector3d(1.0, 2.0, 1.0));
  CollisionShapesConst sdf_shapes{ sdf };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  EXPECT_THROW(checker.addCollisionObject("sdf_link", 0, sdf_shapes, poses, true), std::invalid_argument);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletRejectsNonuniformSDFScale)  // NOLINT
{
  // Rejected when the field is added, since Bullet's narrowphase must not throw.
  BulletDiscreteBVHManager checker;
  const Eigen::AlignedBox3d domain(Eigen::Vector3d::Constant(-1.0), Eigen::Vector3d::Constant(1.0));
  auto sdf = std::make_shared<tesseract::geometry::SignedDistanceField>(
      domain, Eigen::Vector3i(2, 2, 2), std::vector<double>(8, 0.0), Eigen::Vector3d(1.0, 2.0, 1.0));
  CollisionShapesConst sdf_shapes{ sdf };
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  EXPECT_THROW(checker.addCollisionObject("sdf_link", 0, sdf_shapes, poses, true), std::invalid_argument);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletLazyFieldIsNotDiscretized)  // NOLINT
{
  // Bullet queries the field in place, so a function-backed field is collided exactly and never sampled onto a grid.
  const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
  auto sdf = tesseract::geometry::createSignedDistanceField(
      sphere, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i(16, 16, 16));

  BulletDiscreteBVHManager checker;
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, CollisionShapesConst{ sdf }, poses, true);
  checker.addCollisionObject(
      "sphere_link", 0, CollisionShapesConst{ std::make_shared<tesseract::geometry::Sphere>(0.1) }, poses, true);
  checker.setActiveCollisionObjects({ "sdf_link", "sphere_link" });
  checker.setDefaultCollisionMargin(0.0);

  Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
  sphere_tf.translation().x() = 0.45;
  checker.setCollisionObjectsTransform("sphere_link", sphere_tf);
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  ASSERT_EQ(result_vector.size(), 1);
  EXPECT_NEAR(result_vector[0].distance, -0.15, 1e-3);
  EXPECT_FALSE(sdf->isDiscretized());
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteFieldDoesNotCallItsFunction)  // NOLINT
{
  // A field sampled up front is collided from its grid: contact queries never call the function again.
  std::size_t calls = 0;
  const tesseract::geometry::SignedDistanceFunction sphere = [&calls](const Eigen::Vector3d& p) {
    ++calls;
    return p.norm() - 0.5;
  };
  auto sdf = tesseract::geometry::createDiscreteSignedDistanceField(
      sphere, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i(16, 16, 16));
  const std::size_t sampled = calls;

  BulletDiscreteBVHManager checker;
  tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, CollisionShapesConst{ sdf }, poses, true);
  checker.addCollisionObject(
      "sphere_link", 0, CollisionShapesConst{ std::make_shared<tesseract::geometry::Sphere>(0.1) }, poses, true);
  checker.setActiveCollisionObjects({ "sdf_link", "sphere_link" });
  checker.setDefaultCollisionMargin(0.0);

  Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
  sphere_tf.translation().x() = 0.45;
  checker.setCollisionObjectsTransform("sphere_link", sphere_tf);
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  ASSERT_EQ(result_vector.size(), 1);
  EXPECT_NEAR(result_vector[0].distance, -0.15, 2e-2);
  EXPECT_EQ(calls, sampled);
}

void addCapsuleObjects(DiscreteContactManager& checker)
{
  CollisionShapesConst sdf_shapes{ makeSphereSDF() };
  tesseract::common::VectorIsometry3d sdf_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, sdf_shapes, sdf_poses, true);

  // Probe capsule: radius 0.1, cylindrical length 0.2 (bullet axis = z)
  CollisionShapesConst capsule_shapes{ std::make_shared<tesseract::geometry::Capsule>(0.1, 0.2) };
  tesseract::common::VectorIsometry3d capsule_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("capsule_link", 0, capsule_shapes, capsule_poses, true);

  checker.setActiveCollisionObjects({ "sdf_link", "capsule_link" });
  checker.setDefaultCollisionMargin(0.0);
}

void runSDFCapsuleTest(DiscreteContactManager& checker)
{
  // Capsules are checked by sampling the field along the axis segment with a radius offset. The
  // capsule axis is z, so at x = 0.45 the deepest sample is the axis midpoint:
  // SDF(0.45,0,0) - radius = -0.05 - 0.1 = -0.15, same as the sphere probe.
  addCapsuleObjects(checker);

  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d capsule_tf = Eigen::Isometry3d::Identity();
  capsule_tf.translation().x() = 0.45;
  location["capsule_link"] = capsule_tf;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_LT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, -0.15, 0.02);

  const Eigen::Vector3d& normal = result_vector[0].normal;
  EXPECT_NEAR(normal.norm(), 1.0, 1e-3);
  EXPECT_NEAR(std::abs(normal.x()), 1.0, 0.05);

  // Positive-distance (separation) contact inside the margin band, mirroring the sphere case:
  // at x = 0.63 the axis midpoint separation is 0.13 - 0.1 = +0.03 < the 0.05 margin.
  checker.setDefaultCollisionMargin(0.05);
  capsule_tf.translation().x() = 0.63;
  checker.setCollisionObjectsTransform("capsule_link", capsule_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_GT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, 0.03, 0.02);

  // Separation outside the margin band -> no contact.
  capsule_tf.translation().x() = 0.75;
  checker.setCollisionObjectsTransform("capsule_link", capsule_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}

void runSDFBoxTest(DiscreteContactManager& checker)
{
  // Exercise the generic implicit solver's polyhedral primitive adapter.
  CollisionShapesConst sdf_shapes{ makeSphereSDF() };
  tesseract::common::VectorIsometry3d sdf_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, sdf_shapes, sdf_poses, true);

  // Probe box with side 0.2 (half extents 0.1).
  CollisionShapesConst box_shapes{ std::make_shared<tesseract::geometry::Box>(0.2, 0.2, 0.2) };
  tesseract::common::VectorIsometry3d box_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("box_link", 0, box_shapes, box_poses, true);

  checker.setActiveCollisionObjects({ "sdf_link", "box_link" });
  checker.setDefaultCollisionMargin(0.0);

  // Penetration: the box's inner face is at x = 0.4 and the sphere surface is at x = 0.5,
  // giving a surface-to-surface penetration depth of 0.1.
  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d box_tf = Eigen::Isometry3d::Identity();
  box_tf.translation().x() = 0.5;
  location["box_link"] = box_tf;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_LT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, -0.1, 0.02);

  // The nearest surfaces are the sphere and box faces along the x-axis.
  const Eigen::Vector3d& normal = result_vector[0].normal;
  EXPECT_NEAR(normal.norm(), 1.0, 1e-3);
  EXPECT_NEAR(std::abs(normal.x()), 1.0, 0.02);

  // Positive-distance contact inside the margin band: box center at x = 0.62 puts its inner face
  // at x = 0.52, giving 0.02 separation from the sphere.
  checker.setDefaultCollisionMargin(0.05);
  box_tf.translation().x() = 0.62;
  checker.setCollisionObjectsTransform("box_link", box_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_GT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].distance, 0.02, 0.02);

  // Separation outside the margin band: box center at x = 0.7 gives 0.1 face separation.
  box_tf.translation().x() = 0.7;
  checker.setCollisionObjectsTransform("box_link", box_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleCapsule)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFCapsuleTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHCapsule)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFCapsuleTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHCapsule)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFCapsuleTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleBox)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFBoxTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHBox)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFBoxTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHBox)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFBoxTest(checker);
}

void runSDFCurvedPrimitiveTest(DiscreteContactManager& checker,
                               const CollisionShapeConstPtr& primitive,
                               const std::string& primitive_link)
{
  CollisionShapesConst sdf_shapes{ makeSphereSDF() };
  tesseract::common::VectorIsometry3d sdf_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("sdf_link", 0, sdf_shapes, sdf_poses, true);

  CollisionShapesConst primitive_shapes{ primitive };
  tesseract::common::VectorIsometry3d primitive_poses{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject(primitive_link, 0, primitive_shapes, primitive_poses, true);

  checker.setActiveCollisionObjects({ "sdf_link", primitive_link });
  checker.setDefaultCollisionMargin(0.0);

  // Place the primitive across the SDF surface. Sampling the exact barrel/side and cap patches
  // must produce at least one penetrating contact.
  tesseract::common::LinkIdTransformMap location;
  location["sdf_link"] = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d primitive_tf = Eigen::Isometry3d::Identity();
  primitive_tf.translation().x() = 0.45;
  location[primitive_link] = primitive_tf;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  ContactResultVector result_vector;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_LT(result_vector[0].distance, 0.0);
  EXPECT_NEAR(result_vector[0].normal.norm(), 1.0, 1e-3);

  // At this pose both primitives are separated from the sphere but remain inside a 5 cm pair
  // margin. This verifies that sampled primitive contacts preserve Tesseract's margin contract.
  checker.setDefaultCollisionMargin(0.05);
  primitive_tf.translation().x() = 0.63;
  checker.setCollisionObjectsTransform(primitive_link, primitive_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);

  ASSERT_FALSE(result_vector.empty());
  EXPECT_GT(result_vector[0].distance, 0.0);
  EXPECT_LE(result_vector[0].distance, 0.05);

  // Move beyond the primitive extent and pair margin.
  primitive_tf.translation().x() = 0.8;
  checker.setCollisionObjectsTransform(primitive_link, primitive_tf);

  result.clear();
  result_vector.clear();
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  result.flattenMoveResults(result_vector);
  EXPECT_TRUE(result_vector.empty());
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleCylinder)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cylinder>(0.1, 0.2), "cylinder_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHCylinder)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cylinder>(0.1, 0.2), "cylinder_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHCylinder)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cylinder>(0.1, 0.2), "cylinder_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleCone)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cone>(0.1, 0.2), "cone_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHCone)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cone>(0.1, 0.2), "cone_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHCone)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFCurvedPrimitiveTest(checker, std::make_shared<tesseract::geometry::Cone>(0.1, 0.2), "cone_link");
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleSparse)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  runSDFTest(checker, makeSparseSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSparse)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFTest(checker, makeSparseSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSparse)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFTest(checker, makeSparseSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSparsePositiveDistance)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFPositiveDistanceTest(checker, makeSparseSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSparsePositiveDistance)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFPositiveDistanceTest(checker, makeSparseSphereSDF);
}

/**
 * @brief A narrow band says nothing past its band clamp. With the clamp a margin reaching past the
 * band still measures the true separation, to the surface; without it the saturated values read as
 * a flat distance with no direction.
 */
void runSDFBandClampTest(DiscreteContactManager& checker)
{
  // The sphere of makeSphereSDF with its values clamped to +-0.2, as a narrow band stores them.
  const tesseract::geometry::SignedDistanceFunction band = [](const Eigen::Vector3d& p) {
    return std::clamp(p.norm() - 0.5, -0.2, 0.2);
  };
  const auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
      band, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i::Constant(32));
  const std::vector<std::uint8_t> nvdb = tesseract::geometry::writeSignedDistanceFieldNVDB(*dense);

  const auto closest = [&checker](double x) {
    Eigen::Isometry3d sphere_tf = Eigen::Isometry3d::Identity();
    sphere_tf.translation().x() = x;
    checker.setCollisionObjectsTransform("sphere_link", sphere_tf);
    ContactResultMap result;
    checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    ContactResultVector result_vector;
    result.flattenMoveResults(result_vector);
    return result_vector;
  };

  for (const double clamp : { 0.2, 0.0 })
  {
    checker.removeCollisionObject("sdf_link");
    checker.removeCollisionObject("sphere_link");
    addObjects(checker,
               [&nvdb, clamp] { return std::make_shared<tesseract::geometry::SignedDistanceField>(nvdb, clamp); });
    checker.setDefaultCollisionMargin(0.5);

    // Probe (radius 0.1) at x = 0.65: the field reads 0.15, inside the band, so separation 0.05.
    ContactResultVector near = closest(0.65);
    ASSERT_FALSE(near.empty()) << clamp;
    EXPECT_NEAR(near[0].distance, 0.05, 0.02) << clamp;

    // At x = 0.9 the probe's nearest point is 0.3 out, past the band: the field reads its clamp.
    // With the clamp the field has no answer there, so the solver measures from what it does know,
    // the surface: the true separation, 0.3. Without it the field reads a flat 0.2 with no gradient,
    // and the solver finds nothing.
    ContactResultVector far = closest(0.9);
    if (clamp > 0.0)
    {
      ASSERT_FALSE(far.empty());
      EXPECT_NEAR(far[0].distance, 0.3, 0.02);
    }
    else
    {
      EXPECT_TRUE(far.empty());
    }
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSparseBandClamp)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFBandClampTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSparseBandClamp)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFBandClampTest(checker);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSparsePair)  // NOLINT
{
  // Two trilinear fields: at 16 samples per axis (0.13 spacing) the deepest-point estimate is off
  // by about 0.02, so the pair uses 32.
  BulletDiscreteBVHManager checker;
  const auto make_sdf = [] { return sparseSphereSDF(32); };
  runSDFPairTest(checker, make_sdf, make_sdf);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSparseSparsePair)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  const auto make_sdf = [] { return sparseSphereSDF(32); };
  runSDFPairTest(checker, make_sdf, make_sdf);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHSparseDensePair)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runSDFPairTest(checker, [] { return sparseSphereSDF(32); }, fineSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHSparsePair)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runSDFPairTest(checker, [] { return sparseSphereSDF(32); }, fineSphereSDF);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHScaled)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runScaledSDFTest(checker, false);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHScaledSparse)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  runScaledSDFTest(checker, true);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHScaled)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runScaledSDFTest(checker, false);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHScaledSparse)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  runScaledSDFTest(checker, true);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, ContactQueryReadsNormalOnlyWithinThreshold)  // NOLINT
{
  using tesseract::collision::bullet_internal::createShapePrimitive;
  using tesseract::collision::bullet_internal::querySdfShapeContact;
  using tesseract::collision::bullet_internal::querySdfShapePoint;
  auto field = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(makeSparseSphereSDF());
  auto dense = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(makeSphereSDF());
  for (const auto& geom : { field, dense })
  {
    auto shape = createShapePrimitive(geom);
    ASSERT_NE(shape, nullptr);
    const btCollisionShape& s = *shape->top_level;
    btScalar d_full{ 0 };
    btVector3 n_full;
    btScalar d{ 0 };
    btVector3 n;
    // Within the threshold: the same answer as the full query.
    ASSERT_TRUE(querySdfShapePoint(s, btVector3(0.55, 0.02, 0.0), d_full, n_full));
    ASSERT_TRUE(querySdfShapeContact(s, btVector3(0.55, 0.02, 0.0), 0.1, d, n));
    EXPECT_EQ(d, d_full);
    EXPECT_NEAR((n.normalized() - n_full.normalized()).length(), 0.0, 1e-9);
    // Beyond it: no contact.
    EXPECT_FALSE(querySdfShapeContact(s, btVector3(0.8, 0.0, 0.0), 0.1, d, n));
    // Outside the domain: no contact.
    EXPECT_FALSE(querySdfShapeContact(s, btVector3(1.5, 0.0, 0.0), 10.0, d, n));
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletSdfShapeInterface)  // NOLINT
{
  using tesseract::collision::bullet_internal::TesseractSdfCollisionShape;
  EXPECT_THROW(TesseractSdfCollisionShape(nullptr), std::invalid_argument);  // NOLINT

  auto geom = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(makeSphereSDF());
  auto shape = std::make_unique<TesseractSdfCollisionShape>(geom);
  EXPECT_EQ(shape->getShapeType(), SDF_SHAPE_PROXYTYPE);
  EXPECT_STREQ(shape->getName(), "TesseractSdfCollisionShape");
  EXPECT_EQ(&shape->getField(), geom.get());

  // The field carries its scale: only unit Bullet scaling is accepted.
  EXPECT_NO_THROW(shape->setLocalScaling(btVector3(1, 1, 1)));                      // NOLINT
  EXPECT_THROW(shape->setLocalScaling(btVector3(2, 2, 2)), std::invalid_argument);  // NOLINT
  EXPECT_EQ(shape->getLocalScaling(), btVector3(1, 1, 1));

  btVector3 inertia(1, 1, 1);
  shape->calculateLocalInertia(1, inertia);
  EXPECT_EQ(inertia, btVector3(0, 0, 0));
  shape->processAllTriangles(nullptr, btVector3(-1, -1, -1), btVector3(1, 1, 1));  // no triangles: a no-op

  // A field with no finite value at a point inside its domain gives no contact there.
  const tesseract::geometry::SignedDistanceFunction nan_field = [](const Eigen::Vector3d&) {
    return std::numeric_limits<double>::quiet_NaN();
  };
  const TesseractSdfCollisionShape nan_shape(tesseract::geometry::createSignedDistanceField(
      nan_field, Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1), Eigen::Vector3i(4, 4, 4)));
  btScalar distance{ 0 };
  btVector3 normal;
  EXPECT_FALSE(nan_shape.queryDistance(btVector3(0, 0, 0), distance));
  EXPECT_FALSE(nan_shape.queryPoint(btVector3(0, 0, 0), distance, normal));
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletConvexHullFaces)  // NOLINT
{
  // A convex mesh is collided by its faces: its nearest point is the middle of a face, not a vertex.
  for (const bool split : { false, true })
  {
    SCOPED_TRACE(split ? "split" : "trilinear");
    auto field = std::static_pointer_cast<tesseract::geometry::SignedDistanceField>(sparseSphereSDF(32));
    if (split)
      field->setGradientInterpolation(tesseract::geometry::SignedDistanceFieldInterpolation::TRICUBIC);

    auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
    for (double x : { -0.05, 0.05 })
      for (double y : { -0.05, 0.05 })
        for (double z : { -0.05, 0.05 })
          vertices->emplace_back(x, y, z);
    auto faces = std::make_shared<Eigen::VectorXi>();
    const std::vector<std::array<int, 4>> quads{ { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 },
                                                 { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
    faces->resize(static_cast<Eigen::Index>(quads.size() * 5));
    Eigen::Index k = 0;
    for (const auto& q : quads)
    {
      (*faces)[k++] = 4;
      for (int v : q)
        (*faces)[k++] = v;
    }
    auto hull = std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces);

    BulletDiscreteBVHManager checker;
    checker.addCollisionObject("sdf_link",
                               0,
                               CollisionShapesConst{ field },
                               tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() },
                               true);
    checker.addCollisionObject("hull_link",
                               0,
                               CollisionShapesConst{ hull },
                               tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() },
                               true);
    checker.setActiveCollisionObjects({ "sdf_link", "hull_link" });
    checker.setDefaultCollisionMargin(0.05);

    // Hull centre at x = 0.58: the middle of its face x = 0.53 is 0.03 from the sphere (its nearest
    // vertices, 0.0347). This coarse field (64 mm voxels) reads about 0.032 there; the check reports the
    // field's nearest distance on the face, within its tolerance.
    tesseract::common::LinkIdTransformMap location;
    location["sdf_link"] = Eigen::Isometry3d::Identity();
    location["hull_link"] = Eigen::Isometry3d(Eigen::Translation3d(0.58, 0.0, 0.0));
    checker.setCollisionObjectsTransform(location);
    ContactResultMap result;
    checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    ContactResultVector result_vector;
    result.flattenMoveResults(result_vector);
    ASSERT_FALSE(result_vector.empty());
    // The face nearly ties with this coarse field, so the search loosens its tolerance: never more than
    // the base tolerance (0.5 mm) too far, and a few mm cautious at most.
    const double at_centre = field->getDistance(Eigen::Vector3d(0.53, 0, 0));
    EXPECT_LE(result_vector[0].distance, at_centre + 0.0005);
    EXPECT_GE(result_vector[0].distance, at_centre - 0.004);
    EXPECT_LT(result_vector[0].distance, std::sqrt((0.53 * 0.53) + (2 * 0.05 * 0.05)) - 0.5);  // nearer than any vertex
    EXPECT_NEAR(std::abs(result_vector[0].normal.x()), 1.0, 0.05);

    // Moved beyond the margin: no contact.
    location["hull_link"] = Eigen::Isometry3d(Eigen::Translation3d(0.7, 0.0, 0.0));
    checker.setCollisionObjectsTransform(location);
    result.clear();
    result_vector.clear();
    checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    result.flattenMoveResults(result_vector);
    EXPECT_TRUE(result_vector.empty());
  }
}

namespace
{
/**
 * @brief A 200 x 200 x 20 mm slab centred at the origin with only its 8 corners as vertices: a
 * convex mesh of 6 quads, or a triangle mesh of 12 triangles.
 */
CollisionShapePtr makeSlab(bool convex)
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (double x : { -0.1, 0.1 })
    for (double y : { -0.1, 0.1 })
      for (double z : { -0.01, 0.01 })
        vertices->emplace_back(x, y, z);
  const std::vector<std::array<int, 4>> quads{ { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 },
                                               { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
  auto faces = std::make_shared<Eigen::VectorXi>(quads.size() * (convex ? 5 : 8));
  Eigen::Index k = 0;
  for (const auto& q : quads)
  {
    if (convex)
    {
      (*faces)[k++] = 4;
      for (int v : q)
        (*faces)[k++] = v;
    }
    else
    {
      for (const auto& t : { std::array<int, 3>{ q[0], q[1], q[2] }, std::array<int, 3>{ q[0], q[2], q[3] } })
      {
        (*faces)[k++] = 3;
        for (int v : t)
          (*faces)[k++] = v;
      }
    }
  }
  if (convex)
    return std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces);
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/** @brief A 1 mm thick wall in the plane x = 0 with its top edge along y at z = 0. */
double wall(const Eigen::Vector3d& p)
{
  const Eigen::Vector3d q = (p - Eigen::Vector3d(0, 0, -0.05)).cwiseAbs() - Eigen::Vector3d(0.0005, 0.1, 0.05);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

/** @brief The wall sampled at 1 mm over a 60 mm cube around the middle of its top edge. */
tesseract::geometry::SignedDistanceField::Ptr makeWallSDF(double band_clamp = 0.0)
{
  const tesseract::geometry::SignedDistanceFunction f = [band_clamp](const Eigen::Vector3d& p) {
    return (band_clamp > 0.0) ? std::clamp(wall(p), -band_clamp, band_clamp) : wall(p);
  };
  return tesseract::geometry::createDiscreteSignedDistanceField(
      f, Eigen::Vector3d::Constant(-0.03), Eigen::Vector3d::Constant(0.03), Eigen::Vector3i::Constant(61));
}

/** @brief Nearest contact with the slab's bottom face @p gap above the wall's edge (negative: into it). */
ContactResultVector slabOverWall(DiscreteContactManager& checker, double gap, double margin)
{
  checker.setDefaultCollisionMargin(margin);
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, gap + 0.01)));
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);
  return result_vector;
}

void addSlabAndWall(DiscreteContactManager& checker,
                    const CollisionShapePtr& slab,
                    const tesseract::geometry::SignedDistanceField::ConstPtr& field)
{
  const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("wall_link", 0, CollisionShapesConst{ field }, identity, true);
  checker.addCollisionObject("slab_link", 0, CollisionShapesConst{ slab }, identity, true);
  checker.setActiveCollisionObjects({ "wall_link", "slab_link" });
  checker.setCollisionObjectsTransform("wall_link", Eigen::Isometry3d::Identity());
}

/**
 * @brief A thin wall's edge pressed into the middle of a large flat face, far from its vertices
 * (100 mm and more, outside the field's domain). Checking only the vertices finds nothing.
 */
void runThinWallTest(const std::function<std::unique_ptr<DiscreteContactManager>()>& make_checker)
{
  for (const bool convex : { true, false })
  {
    SCOPED_TRACE(convex ? "convex mesh" : "mesh");
    const auto checker = make_checker();
    addSlabAndWall(*checker, makeSlab(convex), makeWallSDF());

    // The edge 1 mm into the face: the deepest point of the face is in the wall's middle, 0.5 mm in.
    // A reported distance may be up to 0.5 mm short (half a voxel), never long.
    ContactResultVector contacts = slabOverWall(*checker, -0.001, 0.0);
    ASSERT_FALSE(contacts.empty());
    EXPECT_LT(contacts[0].distance, 0.0);
    EXPECT_GT(contacts[0].distance, -0.0011);
    EXPECT_NEAR(contacts[0].normal.norm(), 1.0, 1e-3);

    // The edge 3 mm below the face: 3 mm, within the tolerance (0.5 mm).
    for (const double margin : { 0.005, 0.01 })
    {
      contacts = slabOverWall(*checker, 0.003, margin);
      ASSERT_FALSE(contacts.empty()) << margin;
      EXPECT_NEAR(contacts[0].distance, 0.003, 0.0005) << margin;
      // The normal points along the face's normal: the nearest surface is the edge, straight below.
      EXPECT_NEAR(std::abs(contacts[0].normal.z()), 1.0, 0.05) << margin;
    }

    // Far apart: 20 mm with a 10 mm margin, and wholly outside the field's domain.
    EXPECT_TRUE(slabOverWall(*checker, 0.02, 0.01).empty());
    EXPECT_TRUE(slabOverWall(*checker, 1.0, 0.01).empty());
  }
}

/**
 * @brief The same wall as a narrow band whose clamp (3 mm) is far smaller than the slab's triangles
 * (circumradius 141 mm): every read at a large triangle's centroid has no answer, which says only
 * that the wall is at least 3 mm away there, not that it is far.
 */
void runThinWallNarrowBandTest(const std::function<std::unique_ptr<DiscreteContactManager>()>& make_checker)
{
  const auto dense = makeWallSDF(0.003);
  const auto field = std::make_shared<tesseract::geometry::SignedDistanceField>(
      tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 0.003);
  for (const bool convex : { true, false })
  {
    SCOPED_TRACE(convex ? "convex mesh" : "mesh");
    const auto checker = make_checker();
    addSlabAndWall(*checker, makeSlab(convex), field);

    for (const double margin : { 0.0, 0.01 })
    {
      const ContactResultVector contacts = slabOverWall(*checker, -0.001, margin);
      ASSERT_FALSE(contacts.empty()) << margin;
      EXPECT_LT(contacts[0].distance, 0.0) << margin;
      EXPECT_GT(contacts[0].distance, -0.0011) << margin;
    }
    EXPECT_TRUE(slabOverWall(*checker, 0.02, 0.01).empty());
  }
}
}  // namespace

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<BulletDiscreteSimpleManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<BulletDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<FCLDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<BulletDiscreteSimpleManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<BulletDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<FCLDiscreteBVHManager>(); });
}

namespace
{
/** @brief The field's distance at world point @p p, or +infinity where it has no answer. */
double fieldDistance(const tesseract::geometry::SignedDistanceField& field,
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
double sampledNearest(const SDFTriangleTree& tree,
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
}  // namespace

TEST(TesseractCollisionSignedDistanceFieldUnit, TrianglesMatchSampledField)  // NOLINT
{
  // A sphere of radius 500 mm stored in millimetres (scale 1e-3), as a sparse band, alone and as the
  // finer level over a coarser one; the field and the mesh both rotated.
  const tesseract::geometry::SignedDistanceFunction sphere_mm = [](const Eigen::Vector3d& p) {
    return std::clamp(p.norm() - 500.0, -100.0, 100.0);
  };
  const auto sparse = [&sphere_mm](int cells) {
    const auto dense = tesseract::geometry::createDiscreteSignedDistanceField(
        sphere_mm, Eigen::Vector3d::Constant(-1000), Eigen::Vector3d::Constant(1000), Eigen::Vector3i::Constant(cells));
    return std::make_shared<const tesseract::geometry::SignedDistanceField>(
        tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 100.0, Eigen::Vector3d::Constant(1e-3));
  };
  const auto fine = sparse(64);
  const auto layered = std::make_shared<const tesseract::geometry::SignedDistanceField>(
      std::vector<tesseract::geometry::SignedDistanceField::ConstPtr>{ fine, sparse(32) });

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
  for (const auto& field : { fine, layered })
  {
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

        const double expected = sampledNearest(tree, mesh_pose, *field, field_pose, 0.0002);
        const std::vector<ImplicitSDFContact> contacts =
            collideTrianglesSDF(tree, mesh_pose, *field, field_pose, config);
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
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FlatFaceOverSmallBump)  // NOLINT
{
  // A plate with a 3 mm bump; a 200 mm slab face 10 mm above the plate, so 5 mm above the bump's top,
  // which sits away from the face's triangle centres. Most of the face ties at 10 mm, so the search
  // loosens its tolerance; the bump must still set the distance.
  const tesseract::geometry::SignedDistanceFunction plate = [](const Eigen::Vector3d& p) {
    const double bump = (p - Eigen::Vector3d(0.037, -0.023, 0.002)).norm() - 0.003;
    return std::min(p.z(), bump);
  };
  const auto field = tesseract::geometry::createDiscreteSignedDistanceField(
      plate, Eigen::Vector3d(-0.06, -0.06, -0.01), Eigen::Vector3d(0.06, 0.06, 0.02), Eigen::Vector3i(121, 121, 31));
  for (const bool fcl : { false, true })
  {
    SCOPED_TRACE(fcl ? "FCL" : "Bullet");
    std::unique_ptr<DiscreteContactManager> checker;
    if (fcl)
      checker = std::make_unique<FCLDiscreteBVHManager>();
    else
      checker = std::make_unique<BulletDiscreteBVHManager>();
    addSlabAndWall(*checker, makeSlab(true), field);
    const ContactResultVector contacts = slabOverWall(*checker, 0.01, 0.015);
    ASSERT_FALSE(contacts.empty());
    // Never more than the base tolerance too far; the loosened search may be a little cautious.
    EXPECT_LE(contacts[0].distance, 0.005 + 0.0005);
    EXPECT_GE(contacts[0].distance, 0.005 - 0.002);
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, SDFTriangleTree)  // NOLINT
{
  EXPECT_THROW(makeSDFTriangleTree(nullptr, {}), std::invalid_argument);  // NOLINT
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>(
      tesseract::common::VectorVector3d{ Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY() });
  EXPECT_THROW(makeSDFTriangleTree(vertices, { { 0, 1, 3 } }), std::invalid_argument);   // NOLINT
  EXPECT_THROW(makeSDFTriangleTree(vertices, { { -1, 1, 2 } }), std::invalid_argument);  // NOLINT
  EXPECT_TRUE(makeSDFTriangleTree(vertices, {}).nodes.empty());

  // A strip of 100 triangles: every triangle lands in exactly one leaf, and every node bounds what is below it.
  auto strip = std::make_shared<tesseract::common::VectorVector3d>();
  std::vector<std::array<int, 3>> triangles;
  for (int i = 0; i <= 50; ++i)
  {
    strip->emplace_back(0.01 * i, 0, 0);
    strip->emplace_back(0.01 * i, 0.01, 0.001 * i);
  }
  for (int i = 0; i < 50; ++i)
    for (const auto& t : { std::array<int, 3>{ 2 * i, (2 * i) + 1, (2 * i) + 2 },
                           std::array<int, 3>{ (2 * i) + 1, (2 * i) + 3, (2 * i) + 2 } })
      triangles.push_back(t);
  const SDFTriangleTree tree = makeSDFTriangleTree(strip, triangles);
  ASSERT_FALSE(tree.nodes.empty());
  EXPECT_EQ(tree.triangles.size(), triangles.size());
  std::vector<int> seen(tree.triangles.size(), 0);
  const std::function<void(int)> visit = [&](int index) {
    const SDFTriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(index)];
    if (node.count == 0)
    {
      for (const int child : { node.left, node.right })
      {
        ASSERT_GE(child, 0);
        EXPECT_TRUE(node.box.contains(tree.nodes[static_cast<std::size_t>(child)].box));
        visit(child);
      }
      return;
    }
    for (int i = node.first; i < node.first + node.count; ++i)
    {
      ++seen[static_cast<std::size_t>(i)];
      for (const int v : tree.triangles[static_cast<std::size_t>(i)])
        EXPECT_TRUE(node.box.contains((*strip)[static_cast<std::size_t>(v)]));
    }
  };
  visit(0);
  for (const int count : seen)
    EXPECT_EQ(count, 1);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CollideTrianglesSDF)  // NOLINT
{
  // The slab's large face 1 mm into the thin wall's edge, called directly.
  const auto slab = std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(makeSlab(true));
  const SDFTriangleTree tree = makeSDFTriangleTree(slab->getVertices(), triangulateFaces(*slab->getFaces()));
  const auto field = makeWallSDF();
  const Eigen::Isometry3d slab_pose(Eigen::Translation3d(0, 0, 0.009));
  const Eigen::Isometry3d field_pose = Eigen::Isometry3d::Identity();

  ImplicitSDFCollisionConfig config;
  config.contact_margin = 0.01;
  config.max_contacts = 4;
  const std::vector<ImplicitSDFContact> all = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_FALSE(all.empty());
  EXPECT_LE(all.size(), 4U);
  for (std::size_t i = 0; i < all.size(); ++i)
  {
    const ImplicitSDFContact& c = all[i];
    if (i > 0)
    {
      EXPECT_LE(all[i - 1].distance, c.distance);  // nearest first
    }
    EXPECT_LE(c.distance, config.contact_margin);
    EXPECT_NEAR(c.normal.norm(), 1.0, 1e-6);
    // The nearest points are the distance apart, along the normal (from the mesh toward the field).
    EXPECT_TRUE((c.nearest_points[1] - (c.nearest_points[0] + (c.normal * c.distance))).isZero(1e-9));
    EXPECT_NEAR(c.nearest_points[0].z(), -0.001, 1e-9);  // on the slab's face
    for (std::size_t j = 0; j < i; ++j)
      EXPECT_FALSE(all[j].nearest_points[0].isApprox(c.nearest_points[0], 1e-9));  // separate places
  }

  config.max_contacts = 1;
  const std::vector<ImplicitSDFContact> closest = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_EQ(closest.size(), 1U);
  // Both are within the tolerance (0.5 mm) of the field's nearest distance on the face, so of each other.
  EXPECT_NEAR(closest[0].distance, all[0].distance, 0.0005);

  config.stop_at_first_contact = true;
  const std::vector<ImplicitSDFContact> first = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_EQ(first.size(), 1U);
  EXPECT_LE(first[0].distance, config.contact_margin);

  // Clear of the margin, and nowhere near the field's domain: nothing.
  config.stop_at_first_contact = false;
  EXPECT_TRUE(collideTrianglesSDF(tree, Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.05)), *field, field_pose, config)
                  .empty());
  EXPECT_TRUE(
      collideTrianglesSDF(tree, Eigen::Isometry3d(Eigen::Translation3d(5, 0, 0)), *field, field_pose, config).empty());
  EXPECT_TRUE(collideTrianglesSDF(SDFTriangleTree{}, slab_pose, *field, field_pose, config).empty());

  // Invalid input.
  ImplicitSDFCollisionConfig bad = config;
  bad.max_contacts = 0;
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  bad = config;
  bad.contact_margin = -0.001;
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  bad.contact_margin = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  Eigen::Isometry3d nan_pose = slab_pose;
  nan_pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(collideTrianglesSDF(tree, nan_pose, *field, field_pose, config), std::invalid_argument);  // NOLINT
  const tesseract::geometry::SignedDistanceField stretched(
      field->getDomain(), field->getDimensions(), field->getDistances(), Eigen::Vector3d(1, 2, 1));
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, stretched, field_pose, config), std::invalid_argument);  // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletConvexMeshKeepsItsTriangles)  // NOLINT
{
  // Bullet's hull keeps only points; the shape Tesseract builds for a convex mesh also keeps its faces.
  const auto slab = makeSlab(true);
  const auto shape = bullet_internal::createShapePrimitive(slab);
  ASSERT_NE(shape, nullptr);
  const auto* hull = dynamic_cast<const bullet_internal::TesseractConvexHullShape*>(shape->top_level.get());
  ASSERT_NE(hull, nullptr);
  EXPECT_EQ(hull->triangles->get().triangles.size(), 12U);      // 6 quads
  EXPECT_EQ(&hull->triangles->get(), &hull->triangles->get());  // built once
  EXPECT_EQ(hull->getNumPoints(), 8);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, MeshesShareOneLazyTreeAcrossBackends)  // NOLINT
{
  // One tree per mesh, built on first use, shared by Bullet, FCL and their clones; other shapes have none.
  using tesseract::collision::fcl_internal::CollisionObjectWrapper;
  const auto slab = makeSlab(true);
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity() };
  const CollisionObjectWrapper cow(tesseract::common::LinkId("slab"),
                                   0,
                                   CollisionShapesConst{ slab, std::make_shared<tesseract::geometry::Sphere>(0.1) },
                                   poses);
  ASSERT_NE(cow.getSDFTriangles(0), nullptr);
  EXPECT_EQ(cow.getSDFTriangles(1), nullptr);
  EXPECT_EQ(cow.clone()->getSDFTriangles(0), cow.getSDFTriangles(0));

  const auto shape = bullet_internal::createShapePrimitive(slab);
  ASSERT_NE(shape, nullptr);
  const auto* hull = dynamic_cast<const bullet_internal::TesseractConvexHullShape*>(shape->top_level.get());
  ASSERT_NE(hull, nullptr);
  EXPECT_EQ(hull->triangles.get(), cow.getSDFTriangles(0));
  EXPECT_EQ(cow.getSDFTriangles(0)->get().triangles.size(), 12U);  // 6 quads

  // The cache is keyed on content, not identity: a copy, even one with a nil UUID, shares the tree, and so does the
  // same mesh built again from scratch; a mesh with other content gets its own.
  auto anonymous = std::make_shared<tesseract::geometry::ConvexMesh>(
      *std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(slab));
  anonymous->setUUID(boost::uuids::uuid{});
  EXPECT_EQ(SDFTriangleTreeCache::get(anonymous).get(), cow.getSDFTriangles(0));
  EXPECT_EQ(
      SDFTriangleTreeCache::get(std::static_pointer_cast<const tesseract::geometry::PolygonMesh>(makeSlab(true))).get(),
      cow.getSDFTriangles(0));
  EXPECT_NE(SDFTriangleTreeCache::get(std::static_pointer_cast<const tesseract::geometry::PolygonMesh>(makeSlab(false)))
                .get(),
            cow.getSDFTriangles(0));
  EXPECT_THROW(SDFTriangleTreeCache::get(nullptr), std::invalid_argument);  // NOLINT
  EXPECT_THROW(LazySDFTriangleTree(nullptr), std::invalid_argument);        // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletFacesFollowTheRequest)  // NOLINT
{
  // FIRST and CLOSEST get one contact per pair; ALL up to its contact limit, else up to four.
  BulletDiscreteBVHManager checker;
  addSlabAndWall(checker, makeSlab(true), makeWallSDF());
  checker.setDefaultCollisionMargin(0.01);
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.009)));
  const auto count = [&checker](const ContactRequest& request) {
    ContactResultMap result;
    checker.contactTest(result, request);
    ContactResultVector contacts;
    result.flattenMoveResults(contacts);
    return contacts.size();
  };
  EXPECT_EQ(count(ContactRequest(ContactTestType::FIRST)), 1U);
  EXPECT_EQ(count(ContactRequest(ContactTestType::CLOSEST)), 1U);
  const std::size_t all = count(ContactRequest(ContactTestType::ALL));
  EXPECT_GT(all, 1U);
  EXPECT_LE(all, 4U);
  ContactRequest limited(ContactTestType::ALL);
  limited.contact_limit = 2;
  EXPECT_LE(count(limited), 2U);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CoarsenedToleranceStaysBounded)  // NOLINT
{
  // A plate 2 mm under most of the slab's face, so most of the face ties and the search coarsens its
  // tolerance, and a 1 mm thick wall 0.3 mm into the face at the field's domain edge. The slab's side faces
  // lie on the domain's other edges, where the field has no answer. The work there must not coarsen the
  // answer, and the tolerance must stop at its ceiling (4 mm): the wall is reported, at no more than
  // 4 mm deeper than it is.
  const tesseract::geometry::SignedDistanceFunction scene = [](const Eigen::Vector3d& p) {
    const auto box = [&p](const Eigen::Vector3d& centre, const Eigen::Vector3d& half) {
      const Eigen::Vector3d q = (p - centre).cwiseAbs() - half;
      return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
    };
    const double plate = box(Eigen::Vector3d(-0.025, 0, -0.0053), Eigen::Vector3d(0.075, 0.11, 0.003));  // top -2.3 mm
    const double wall = box(Eigen::Vector3d(0.08, 0, -0.0053), Eigen::Vector3d(0.0005, 0.11, 0.0053));   // top 0
    return std::min(plate, wall);
  };
  const auto field = tesseract::geometry::createDiscreteSignedDistanceField(
      scene, Eigen::Vector3d(-0.1, -0.1, -0.01), Eigen::Vector3d(0.081, 0.1, 0.01), Eigen::Vector3i(182, 201, 21));
  for (int m = 0; m < 3; ++m)
  {
    std::unique_ptr<DiscreteContactManager> checker;
    if (m == 0)
      checker = std::make_unique<BulletDiscreteSimpleManager>();
    else if (m == 1)
      checker = std::make_unique<BulletDiscreteBVHManager>();
    else
      checker = std::make_unique<FCLDiscreteBVHManager>();
    SCOPED_TRACE(m);
    addSlabAndWall(*checker, makeSlab(true), field);
    const ContactResultVector contacts = slabOverWall(*checker, -0.0003, 0.005);
    ASSERT_FALSE(contacts.empty());
    EXPECT_LT(contacts.front().distance, 0.0);                     // the wall, not the plate 2 mm away
    EXPECT_GT(contacts.front().distance, -0.0003 - 0.004 - 1e-6);  // within the ceiling
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, TriangulateFaces)  // NOLINT
{
  Eigen::VectorXi faces(9);
  faces << 3, 0, 1, 2, 4, 3, 4, 5, 6;
  const std::vector<std::array<int, 3>> triangles = triangulateFaces(faces);
  ASSERT_EQ(triangles.size(), 3U);
  EXPECT_EQ(triangles[1], (std::array<int, 3>{ 3, 4, 5 }));
  EXPECT_EQ(triangles[2], (std::array<int, 3>{ 3, 5, 6 }));

  Eigen::VectorXi truncated(4);
  truncated << 4, 0, 1, 2;
  EXPECT_THROW(triangulateFaces(truncated), std::invalid_argument);  // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CastManagerRejects)  // NOLINT
{
  // The cast/continuous manager only supports convex shapes; an SDF (concave) must be rejected
  // with a clear error rather than silently misbehaving.
  BulletCastBVHManager checker;
  CollisionShapesConst sdf_shapes{ makeSphereSDF() };
  tesseract::common::VectorIsometry3d sdf_poses{ Eigen::Isometry3d::Identity() };
  EXPECT_ANY_THROW(checker.addCollisionObject("sdf_link", 0, sdf_shapes, sdf_poses, true));  // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CreateShapePrimitiveBranches)  // NOLINT
{
  using tesseract::collision::bullet_internal::createShapePrimitive;

  // Empty grid (default-constructed) -> defensive nullptr (no shape created).
  {
    auto geom = std::make_shared<tesseract::geometry::SignedDistanceField>();
    EXPECT_EQ(createShapePrimitive(geom), nullptr);
  }

  // Valid dense field -> queried in place, like every field.
  {
    const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
    auto geom = tesseract::geometry::createDiscreteSignedDistanceField(sphere,
                                                                       Eigen::Vector3d(-1, -1, -1),
                                                                       Eigen::Vector3d(1, 1, 1),
                                                                       Eigen::Vector3i(8, 8, 8),
                                                                       Eigen::Vector3d(1, 1, 1));
    auto shape = createShapePrimitive(geom);
    ASSERT_NE(shape, nullptr);
    ASSERT_NE(shape->top_level, nullptr);
    EXPECT_NE(dynamic_cast<tesseract::collision::bullet_internal::TesseractSdfCollisionShape*>(shape->top_level.get()),
              nullptr);
  }

  // Non-uniform scale is refused (the implicit solver and the shape assume one scale).
  {
    const tesseract::geometry::SignedDistanceFunction sphere = [](const Eigen::Vector3d& p) { return p.norm() - 0.5; };
    auto geom = tesseract::geometry::createDiscreteSignedDistanceField(sphere,
                                                                       Eigen::Vector3d(-1, -1, -1),
                                                                       Eigen::Vector3d(1, 1, 1),
                                                                       Eigen::Vector3i(8, 8, 8),
                                                                       Eigen::Vector3d(1, 2, 1));
    EXPECT_ANY_THROW(createShapePrimitive(geom));  // NOLINT
  }

  // Sparse field -> queried in place.
  {
    auto geom = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(makeSparseSphereSDF());
    auto shape = createShapePrimitive(geom);
    ASSERT_NE(shape, nullptr);
    auto* field_shape =
        dynamic_cast<tesseract::collision::bullet_internal::TesseractSdfCollisionShape*>(shape->top_level.get());
    ASSERT_NE(field_shape, nullptr);
    EXPECT_EQ(field_shape->getShapeType(), SDF_SHAPE_PROXYTYPE);
    btScalar distance{ 0 };
    btVector3 normal;
    ASSERT_TRUE(field_shape->queryPoint(btVector3(0.45, 0, 0), distance, normal));
    EXPECT_NEAR(distance, geom->getDistance(Eigen::Vector3d(0.45, 0, 0)), 1e-6);
    EXPECT_NEAR(normal.x(), 1.0, 0.05);
    EXPECT_FALSE(field_shape->queryPoint(btVector3(1.5, 0, 0), distance, normal));
    EXPECT_ANY_THROW(field_shape->setLocalScaling(btVector3(2, 2, 2)));  // NOLINT
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
