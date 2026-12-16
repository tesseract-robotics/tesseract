/**
 * @brief FCL's distance between separated shapes is the true one.
 *
 * FCL's GJK stops at the first step that shortens the distance by less than its distance tolerance. One short step
 * can come well before the end, so at FCL's default tolerance the distance was up to millimetres too large. A shape
 * above the inside of a wide table's top face has a closed form distance: the height of its lowest point.
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include <memory>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using tesseract::common::LinkId;

namespace
{
/// [m] The table is TABLE_WIDTH square, with its top face at z = 0.
constexpr double TABLE_WIDTH = 2.0;
constexpr double TABLE_HEIGHT = 0.2;
constexpr double RADIUS = 0.1;
constexpr double LENGTH = 0.3;
/// [m] Wider than any gap below, so every pose is reported.
constexpr double MARGIN = 1.0;
/// [m] Bound on the error of a reported distance: the worst of 20000 random poses each of a box, sphere, cylinder,
/// cone and capsule above the table was 1.3e-8.
constexpr double TOLERANCE = 1e-7;

/// Place @p shape at a grid of positions, tilts and gaps above the table, and compare each reported distance with
/// the gap. @p lowest gives the height of the shape's lowest point below its centre at a tilt about the x axis.
template <typename Lowest>
void checkAboveTable(const CollisionShapeConstPtr& shape, const Lowest& lowest)
{
  FCLDiscreteBVHManager checker;
  const tesseract::common::VectorIsometry3d origin{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject(LinkId("table"),
                             0,
                             { std::make_shared<tesseract::geometry::Box>(TABLE_WIDTH, TABLE_WIDTH, TABLE_HEIGHT) },
                             origin);
  checker.addCollisionObject(LinkId("shape"), 0, { shape }, origin);
  checker.setActiveCollisionObjects({ LinkId("shape") });
  checker.setDefaultCollisionMargin(MARGIN);
  checker.setCollisionObjectsTransform(LinkId("table"),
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
          checker.setCollisionObjectsTransform(LinkId("shape"), pose);

          ContactResultMap result;
          checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
          ContactResultVector contacts;
          result.flattenMoveResults(contacts);
          ASSERT_EQ(contacts.size(), 1U);
          EXPECT_NEAR(contacts[0].distance, gap, TOLERANCE);
        }
      }
    }
  }
}
}  // namespace

TEST(FCLDistanceAccuracyUnit, SphereAboveTable)  // NOLINT
{
  checkAboveTable(std::make_shared<tesseract::geometry::Sphere>(RADIUS), [](double /*tilt*/) { return RADIUS; });
}

TEST(FCLDistanceAccuracyUnit, BoxCornerAboveTable)  // NOLINT
{
  // Few poses of a shape with flat faces are affected. At this one, found by a random search, the distance was 2.4 mm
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
    FCLDiscreteBVHManager checker;
    checker.addCollisionObject(LinkId("table"),
                               0,
                               { std::make_shared<tesseract::geometry::Box>(TABLE_WIDTH, TABLE_WIDTH, TABLE_HEIGHT) },
                               origin);
    checker.addCollisionObject(
        LinkId("shape"), 0, { std::make_shared<tesseract::geometry::Box>(size.x(), size.y(), size.z()) }, origin);
    checker.setActiveCollisionObjects({ LinkId(active) });
    checker.setDefaultCollisionMargin(MARGIN);
    checker.setCollisionObjectsTransform(LinkId("table"), table_pose);
    checker.setCollisionObjectsTransform(LinkId("shape"), pose);

    ContactResultMap result;
    checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
    ContactResultVector contacts;
    result.flattenMoveResults(contacts);
    ASSERT_EQ(contacts.size(), 1U);
    EXPECT_NEAR(contacts[0].distance, gap, TOLERANCE);
  }
}

TEST(FCLDistanceAccuracyUnit, TiltedCylinderAboveTable)  // NOLINT
{
  checkAboveTable(std::make_shared<tesseract::geometry::Cylinder>(RADIUS, LENGTH),
                  [](double tilt) { return RADIUS * std::sin(tilt) + LENGTH / 2 * std::cos(tilt); });
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
