#ifndef TESSERACT_COLLISION_COLLISION_CAST_CONTACT_TIME_UNIT_H
#define TESSERACT_COLLISION_COLLISION_CAST_CONTACT_TIME_UNIT_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/geometry/geometries.h>

namespace tesseract::collision::test_suite
{
namespace detail
{
/**
 * A shape is swept in a straight line past the vertical edge of a static box, at a clearance inside the contact
 * margin. Its feature facing the edge (the side of a cylinder or a capsule, a box's vertical edge) is a vertical
 * line, so the swept feature is a flat strip and the contact time is plane geometry: the fraction of the sweep at
 * which the feature is opposite the edge in the xy plane, whether or not the sweep also rises. The static box is
 * lower than the moving shape and sits away from the height of the moving shape's support point, so the contact
 * point is never the support point itself.
 */

/** @brief The static box's vertical edge the shape passes, in the xy plane (m) */
inline const Eigen::Vector2d STATIC_EDGE{ 0.5, 0.5 };
/** @brief Unit direction from the static edge to the moving shape, in the xy plane */
inline const Eigen::Vector2d TO_MOVING = Eigen::Vector2d(1, 1).normalized();
/** @brief Unit direction of the sweep, in the xy plane: perpendicular to TO_MOVING */
inline const Eigen::Vector2d SWEEP_DIRECTION = Eigen::Vector2d(1, -1).normalized();
/** @brief Height of the static box (m): the contact point lies within +/- half of it */
inline constexpr double STATIC_BOX_HEIGHT = 0.1;
/** @brief Distance between the static edge and the swept feature (m), inside CONTACT_MARGIN */
inline constexpr double CLEARANCE = 0.02;
/** @brief Contact margin of the check (m) */
inline constexpr double CONTACT_MARGIN = 0.1;
/** @brief Length of the sweep in the xy plane (m) */
inline constexpr double SWEEP_LENGTH = 0.2;
/** @brief Height gained over a rising sweep (m): the sweep is then not perpendicular to the moving feature */
inline constexpr double SWEEP_RISE = 0.2;
/** @brief Fraction of the sweep at which the moving feature is opposite the static edge: the exact contact time */
inline constexpr double CONTACT_TIME = 0.3;
/**
 * @brief Fraction of the sweep at which the moving feature would be opposite the static edge, for a sweep that
 * ends 0.5 mm before it. The contact is at the final location, and the two supports differ by less than Bullet's
 * support function tolerance, so the contact time alone can type it.
 */
inline constexpr double CONTACT_TIME_PAST_END = 1.0025;
/** @brief The same for a sweep that starts 0.5 mm past the static edge: the contact is at the start location */
inline constexpr double CONTACT_TIME_BEFORE_START = -0.0025;
/** @brief Tolerance on the contact time, a fraction of the sweep: 2e-5 m of the 0.2 m sweep */
inline constexpr double CONTACT_TIME_TOLERANCE = 1e-4;
/** @brief Tolerance on the contact distance (m) */
inline constexpr double DISTANCE_TOLERANCE = 1e-4;

/**
 * @brief Add the static box and the moving shape, and set the sweep
 * @param checker The continuous contact manager
 * @param moving_shape The shape that is swept
 * @param feature_offset Distance from the moving shape's origin to its feature facing the static edge (m)
 * @param moving_height Height of the moving shape's origin at the start of the sweep (m)
 * @param sweep_rise Height the moving shape gains over the sweep (m)
 * @param opposite_time Fraction of the sweep at which the moving feature is opposite the static edge
 */
inline void addSweepPastEdge(ContinuousContactManager& checker,
                             const CollisionShapePtr& moving_shape,
                             double feature_offset,
                             double moving_height,
                             double sweep_rise,
                             double opposite_time)
{
  CollisionShapePtr static_box = std::make_shared<tesseract::geometry::Box>(1, 1, STATIC_BOX_HEIGHT);
  CollisionShapesConst static_shapes{ static_box };
  CollisionShapesConst moving_shapes{ moving_shape };
  tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };

  checker.addCollisionObject("static_box_link", 0, static_shapes, identity);
  checker.addCollisionObject("moving_link", 0, moving_shapes, identity);
  checker.setActiveCollisionObjects({ "moving_link" });
  checker.setDefaultCollisionMargin(CONTACT_MARGIN);
  checker.setCollisionObjectsTransform({ "static_box_link" }, identity);

  const Eigen::Vector2d opposite = STATIC_EDGE + (feature_offset + CLEARANCE) * TO_MOVING;
  const Eigen::Vector2d start = opposite - opposite_time * SWEEP_LENGTH * SWEEP_DIRECTION;
  const Eigen::Vector2d end = start + SWEEP_LENGTH * SWEEP_DIRECTION;

  Eigen::Isometry3d start_pose{ Eigen::Isometry3d::Identity() };
  start_pose.translation() = Eigen::Vector3d(start.x(), start.y(), moving_height);
  Eigen::Isometry3d end_pose{ Eigen::Isometry3d::Identity() };
  end_pose.translation() = Eigen::Vector3d(end.x(), end.y(), moving_height + sweep_rise);
  checker.setCollisionObjectsTransform({ "moving_link" }, { start_pose }, { end_pose });
}

/**
 * @brief The contact time of the moving shape must be the fraction of the sweep at which it passes the edge
 * @details A sweep that ends before the edge, or starts past it, has its contact at that end of the sweep
 * @param checker The continuous contact manager
 * @param opposite_time Fraction of the sweep at which the moving feature is opposite the static edge
 * @param feature_radius Radius of the moving feature about the vertical line it sweeps (m): 0 for an edge
 */
inline void checkContactTime(ContinuousContactManager& checker, double opposite_time, double feature_radius)
{
  const double contact_time = std::clamp(opposite_time, 0.0, 1.0);
  ContinuousCollisionType contact_type = ContinuousCollisionType::CCType_Between;
  if (opposite_time <= 0.0)
    contact_type = ContinuousCollisionType::CCType_Time0;
  else if (opposite_time >= 1.0)
    contact_type = ContinuousCollisionType::CCType_Time1;

  // At an end of the sweep the edge is also off to the side of the feature, along the sweep
  const double along = (opposite_time - contact_time) * SWEEP_LENGTH;
  const double distance = std::hypot(feature_radius + CLEARANCE, along) - feature_radius;

  for (const auto& test_type : { ContactTestType::ALL, ContactTestType::CLOSEST, ContactTestType::FIRST })
  {
    ContactResultMap result;
    checker.contactTest(result, ContactRequest(test_type));

    ContactResultVector result_vector;
    result.flattenMoveResults(result_vector);

    ASSERT_EQ(result_vector.size(), 1U);
    const ContactResult& contact = result_vector[0];
    EXPECT_NEAR(contact.distance, distance, DISTANCE_TOLERANCE);
    EXPECT_TRUE(contact.cc_type[0] == ContinuousCollisionType::CCType_None);
    EXPECT_TRUE(contact.cc_type[1] == contact_type);
    EXPECT_NEAR(contact.cc_time[1], contact_time, CONTACT_TIME_TOLERANCE);
  }
}
}  // namespace detail

/**
 * @brief A cylinder with a vertical axis swept past a box edge: its support point is on a rim
 * @param checker The continuous contact manager
 * @param sweep_rise Height the cylinder gains over the sweep (m)
 */
inline void runTestCylinder(ContinuousContactManager& checker, double sweep_rise)
{
  const double radius = 0.35;
  const double length = 0.5;
  detail::addSweepPastEdge(checker,
                           std::make_shared<tesseract::geometry::Cylinder>(radius, length),
                           radius,
                           0.0,
                           sweep_rise,
                           detail::CONTACT_TIME);
  detail::checkContactTime(checker, detail::CONTACT_TIME, radius);
}

/**
 * @brief A capsule with a vertical axis swept past a box edge: its support point is at an end of its side
 * @param checker The continuous contact manager
 * @param sweep_rise Height the capsule gains over the sweep (m)
 */
inline void runTestCapsule(ContinuousContactManager& checker, double sweep_rise)
{
  const double radius = 0.35;
  const double length = 0.5;
  detail::addSweepPastEdge(checker,
                           std::make_shared<tesseract::geometry::Capsule>(radius, length),
                           radius,
                           0.0,
                           sweep_rise,
                           detail::CONTACT_TIME);
  detail::checkContactTime(checker, detail::CONTACT_TIME, radius);
}

/**
 * @brief A box's vertical edge swept past a box edge: its support point is the middle of that edge
 * @param checker The continuous contact manager
 * @param sweep_rise Height the box gains over the sweep (m)
 * @param opposite_time Fraction of the sweep at which the box's edge is opposite the static edge
 */
inline void runTestBox(ContinuousContactManager& checker, double sweep_rise, double opposite_time)
{
  const double size = 0.5;
  // The moving box is raised, so the static box does not reach the middle of the moving box's edge
  const double moving_height = 0.2;
  detail::addSweepPastEdge(checker,
                           std::make_shared<tesseract::geometry::Box>(size, size, size),
                           size / std::sqrt(2.0),
                           moving_height,
                           sweep_rise,
                           opposite_time);
  detail::checkContactTime(checker, opposite_time, 0.0);
}
}  // namespace tesseract::collision::test_suite

#endif  // TESSERACT_COLLISION_COLLISION_CAST_CONTACT_TIME_UNIT_H
