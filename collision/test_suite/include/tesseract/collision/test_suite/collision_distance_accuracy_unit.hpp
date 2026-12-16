/**
 * @brief The distance between two shapes is the true one, for every discrete contact manager.
 *
 * A shape above the inside of a wide table's top face has a closed form distance: the height of its lowest point.
 * FCL's was up to millimetres too large: its GJK stops at the first step that shortens the distance by less than its
 * distance tolerance, and one short step can come well before the end.
 */
#ifndef TESSERACT_COLLISION_COLLISION_DISTANCE_ACCURACY_UNIT_HPP
#define TESSERACT_COLLISION_COLLISION_DISTANCE_ACCURACY_UNIT_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include <memory>
#include <random>
#include <string>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/geometry/geometries.h>

namespace tesseract::collision::test_suite
{
namespace detail::distance_accuracy
{
using tesseract::common::LinkId;

/// [m] The table is TABLE_WIDTH square, with its top face at z = 0.
inline constexpr double TABLE_WIDTH = 2.0;
inline constexpr double TABLE_HEIGHT = 0.2;
inline constexpr double RADIUS = 0.1;
inline constexpr double LENGTH = 0.3;
/// [m] Wider than any gap below, so every pose is reported.
inline constexpr double MARGIN = 1.0;
/// [m] Bound on the error of a reported distance: the worst of 20000 random poses each of a box, sphere, cylinder,
/// cone and capsule above the table was 1.3e-8.
inline constexpr double TOLERANCE = 1e-7;
inline constexpr int NUM_OVERLAPPING_POSES = 1000;
inline constexpr unsigned SEED = 1;

/// Place @p shape at a grid of positions, tilts and gaps above the table, and compare each reported distance with
/// the gap. @p lowest gives the height of the shape's lowest point below its centre at a tilt about the x axis.
template <typename Lowest>
void checkAboveTable(const DiscreteContactManager& empty_checker,
                     const CollisionShapeConstPtr& shape,
                     const Lowest& lowest)
{
  const DiscreteContactManager::UPtr checker = empty_checker.clone();
  const tesseract::common::VectorIsometry3d origin{ Eigen::Isometry3d::Identity() };
  checker->addCollisionObject(LinkId("table"),
                              0,
                              { std::make_shared<tesseract::geometry::Box>(TABLE_WIDTH, TABLE_WIDTH, TABLE_HEIGHT) },
                              origin);
  checker->addCollisionObject(LinkId("shape"), 0, { shape }, origin);
  checker->setActiveCollisionObjects({ LinkId("shape") });
  checker->setDefaultCollisionMargin(MARGIN);
  checker->setCollisionObjectsTransform(LinkId("table"),
                                        Eigen::Isometry3d(Eigen::Translation3d(0.0, 0.0, -TABLE_HEIGHT / 2)));

  for (const double gap : { 0.05, 0.2, 0.4 })
  {
    for (const double tilt : { 0.0, 0.3, 0.8, 1.3 })
    {
      // Well inside the table's edges, and off its axes of symmetry.
      for (const double x : { -0.31, -0.17, 0.02, 0.11, 0.29 })
      {
        for (const double y : { -0.27, -0.08, 0.05, 0.23 })
        {
          SCOPED_TRACE("gap " + std::to_string(gap) + ", tilt " + std::to_string(tilt) + ", x " + std::to_string(x) +
                       ", y " + std::to_string(y));
          const Eigen::Isometry3d pose =
              Eigen::Translation3d(x, y, gap + lowest(tilt)) * Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitX());
          checker->setCollisionObjectsTransform(LinkId("shape"), pose);

          ContactResultMap result;
          checker->contactTest(result, ContactRequest(ContactTestType::CLOSEST));
          ContactResultVector contacts;
          result.flattenMoveResults(contacts);
          ASSERT_EQ(contacts.size(), 1U);
          EXPECT_NEAR(contacts[0].distance, gap, TOLERANCE);
        }
      }
    }
  }
}
}  // namespace detail::distance_accuracy

/// @p empty_checker holds no objects; the test clones it.
inline void runSphereAboveTableTest(const DiscreteContactManager& empty_checker)
{
  using namespace detail::distance_accuracy;
  checkAboveTable(
      empty_checker, std::make_shared<tesseract::geometry::Sphere>(RADIUS), [](double /*tilt*/) { return RADIUS; });
}

/// @p empty_checker holds no objects; the test clones it.
inline void runBoxCornerAboveTableTest(const DiscreteContactManager& empty_checker)
{
  using namespace detail::distance_accuracy;
  // Few poses of a shape with flat faces are affected. At this one, found by a random search, FCL's distance was 2.4 mm
  // too large with the two shapes in one order and right in the other, and the manager picks the order.
  const Eigen::Vector3d half_size(0.1, 0.05, 0.15);
  constexpr double gap = 0.076743864361076788;
  const Eigen::Quaterniond rotation =
      Eigen::Quaterniond(-0.27813137687718209, 0.46966469982966907, -0.18467296794504479, -0.81728446812641564)
          .normalized();
  // The height of the box's centre above its lowest corner.
  const double lowest = rotation.toRotationMatrix().row(2).cwiseAbs().dot(half_size);
  const Eigen::Isometry3d pose =
      Eigen::Translation3d(0.14434746424747028, 0.26121370468891136, gap + lowest) * rotation;
  const Eigen::Isometry3d table_pose(Eigen::Translation3d(0.0, 0.0, -TABLE_HEIGHT / 2));
  const tesseract::common::VectorIsometry3d origin{ Eigen::Isometry3d::Identity() };
  const Eigen::Vector3d size = 2 * half_size;

  for (const std::string active : { "table", "shape" })
  {
    SCOPED_TRACE(active + " active");
    const DiscreteContactManager::UPtr checker = empty_checker.clone();
    checker->addCollisionObject(LinkId("table"),
                                0,
                                { std::make_shared<tesseract::geometry::Box>(TABLE_WIDTH, TABLE_WIDTH, TABLE_HEIGHT) },
                                origin);
    checker->addCollisionObject(
        LinkId("shape"), 0, { std::make_shared<tesseract::geometry::Box>(size.x(), size.y(), size.z()) }, origin);
    checker->setActiveCollisionObjects({ LinkId(active) });
    checker->setDefaultCollisionMargin(MARGIN);
    checker->setCollisionObjectsTransform(LinkId("table"), table_pose);
    checker->setCollisionObjectsTransform(LinkId("shape"), pose);

    ContactResultMap result;
    checker->contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    ContactResultVector contacts;
    result.flattenMoveResults(contacts);
    ASSERT_EQ(contacts.size(), 1U);
    EXPECT_NEAR(contacts[0].distance, gap, TOLERANCE);
  }
}

/// @p empty_checker holds no objects; the test clones it.
inline void runTiltedCylinderAboveTableTest(const DiscreteContactManager& empty_checker)
{
  using namespace detail::distance_accuracy;
  checkAboveTable(empty_checker, std::make_shared<tesseract::geometry::Cylinder>(RADIUS, LENGTH), [](double tilt) {
    return RADIUS * std::sin(tilt) + LENGTH / 2 * std::cos(tilt);
  });
}

/// @p empty_checker holds no objects; the test clones it. @p depth_tolerance [m] bounds the error of the depth of two
/// spheres, which differs between the backends: each states its own.
inline void runOverlappingShapesTest(const DiscreteContactManager& empty_checker, double depth_tolerance)
{
  using namespace detail::distance_accuracy;
  // FCL takes the same tolerance for the penetration depth of overlapping shapes (EPA), and crashed on curved shapes
  // when it was as tight as the distance of separated shapes needs. Few poses are affected, so this tries many.
  const std::vector<CollisionShapeConstPtr> shapes{ std::make_shared<tesseract::geometry::Sphere>(RADIUS),
                                                    std::make_shared<tesseract::geometry::Cylinder>(RADIUS, LENGTH),
                                                    std::make_shared<tesseract::geometry::Capsule>(RADIUS, LENGTH) };
  const tesseract::common::VectorIsometry3d origin{ Eigen::Isometry3d::Identity() };
  std::mt19937 rng(SEED);
  // Not std::uniform_real_distribution, whose values differ between standard libraries.
  const auto uniform = [&rng](double half_range) {
    return half_range * (2.0 * static_cast<double>(rng()) / static_cast<double>(std::mt19937::max()) - 1.0);
  };
  for (std::size_t a = 0; a < shapes.size(); ++a)
  {
    for (std::size_t b = 0; b < shapes.size(); ++b)
    {
      const DiscreteContactManager::UPtr checker = empty_checker.clone();
      checker->addCollisionObject(LinkId("a"), 0, { shapes[a] }, origin);
      checker->addCollisionObject(LinkId("b"), 0, { shapes[b] }, origin);
      checker->setActiveCollisionObjects({ LinkId("a"), LinkId("b") });
      checker->setDefaultCollisionMargin(MARGIN);
      for (int i = 0; i < NUM_OVERLAPPING_POSES; ++i)
      {
        SCOPED_TRACE("shapes " + std::to_string(a) + " and " + std::to_string(b) + ", pose " + std::to_string(i));
        // Shorter than RADIUS, so each shape holds the other's centre.
        Eigen::Vector3d offset;
        for (Eigen::Index k = 0; k < offset.size(); ++k)
          offset[k] = uniform(RADIUS / 2);
        Eigen::Vector4d quaternion;
        for (Eigen::Index k = 0; k < quaternion.size(); ++k)
          quaternion[k] = uniform(1.0);
        checker->setCollisionObjectsTransform(
            LinkId("b"), Eigen::Translation3d(offset) * Eigen::Quaterniond(quaternion).normalized());

        ContactResultMap result;
        checker->contactTest(result, ContactRequest(ContactTestType::CLOSEST));
        ContactResultVector contacts;
        result.flattenMoveResults(contacts);
        ASSERT_EQ(contacts.size(), 1U);
        EXPECT_LT(contacts[0].distance, 0.0);
        if (a == 0 && b == 0)
        {
          EXPECT_NEAR(contacts[0].distance, offset.norm() - 2 * RADIUS, depth_tolerance);
        }
      }
    }
  }
}

}  // namespace tesseract::collision::test_suite

#endif  // TESSERACT_COLLISION_COLLISION_DISTANCE_ACCURACY_UNIT_HPP
