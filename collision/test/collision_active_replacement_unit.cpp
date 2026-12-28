#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <limits>
#include <memory>
#include <unordered_set>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/impl/sphere.h>

using namespace tesseract::collision;
using tesseract::common::LinkId;

namespace
{
// Only the replacement a reaches c. Their centres are 0.75 m apart, both radii 0.5 m.
constexpr double RADIUS_M = 0.5;
constexpr double SEPARATION_M = 0.75;
// Allow 32 single-precision epsilons over a sphere diameter for Bullet's contact arithmetic.
constexpr double DISTANCE_TOL_M = 32 * std::numeric_limits<float>::epsilon() * (2 * RADIUS_M);
const std::unordered_set<LinkId> ACTIVE{ "a", "b" };
const std::unordered_set<LinkId> EXCLUDED_PAIR{ "b" };
const std::vector<LinkId> REPLACED_ORDER{ "b", "c", "a" };

CollisionObjectSpec sphere(const LinkId& id, double centre_x_m)
{
  CollisionObjectSpec spec;
  spec.id = id;
  spec.shapes = { std::make_shared<tesseract::geometry::Sphere>(RADIUS_M) };
  spec.shape_poses = { Eigen::Isometry3d::Identity() };
  spec.shape_poses.front().translation().x() = centre_x_m;
  return spec;
}

template <typename Manager>
void checkScene(Manager& manager, const std::unordered_set<LinkId>& active, bool expect_contact)
{
  EXPECT_EQ(manager.getActiveCollisionObjects(), active);
  EXPECT_EQ(manager.getCollisionObjects(), REPLACED_ORDER);
  ContactResultMap results;
  manager.contactTest(results, ContactRequest(ContactTestType::ALL));
  if (!expect_contact)
  {
    EXPECT_TRUE(results.empty());
    return;
  }
  ASSERT_EQ(results.count(), 1);
  const auto pair = results.find(tesseract::common::LinkIdPair("a", "c"));
  ASSERT_NE(pair, results.end());
  ASSERT_EQ(pair->second.size(), 1U);
  EXPECT_NEAR(pair->second.front().distance, SEPARATION_M - 2 * RADIUS_M, DISTANCE_TOL_M);
}

template <typename Manager>
void checkReplacement(const std::unordered_set<LinkId>& active, bool expect_contact)
{
  const auto old = sphere("a", -4);
  const auto b = sphere("b", 4);
  const auto c = sphere("c", SEPARATION_M);
  const auto replacement = sphere("a", 0);

  Manager scalar;
  scalar.setActiveCollisionObjects(active);
  for (const auto& spec : { old, b, c, replacement })
    ASSERT_TRUE(scalar.addCollisionObject(spec.id, spec.mask_id, spec.shapes, spec.shape_poses));
  checkScene(scalar, active, expect_contact);
  checkScene(*scalar.clone(), active, expect_contact);

  Manager repeated;
  repeated.setActiveCollisionObjects(active);
  ASSERT_TRUE(repeated.addCollisionObjects({ old, b, c, replacement }));
  checkScene(repeated, active, expect_contact);
  checkScene(*repeated.clone(), active, expect_contact);

  Manager resident;
  ASSERT_TRUE(resident.addCollisionObjects({ old, b, c }));
  resident.setActiveCollisionObjects(active);
  ASSERT_TRUE(resident.addCollisionObjects({ replacement }));
  checkScene(resident, active, expect_contact);
}

template <typename Manager>
void checkBorrowedArguments()
{
  Manager manager;
  manager.setActiveCollisionObjects(ACTIVE);
  ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 0), sphere("b", 4), sphere("c", SEPARATION_M) }));
  // Both the ID in the order vector and the shape data in its wrapper belong to the manager.
  const LinkId& first = manager.getCollisionObjects().front();
  ASSERT_TRUE(manager.addCollisionObject(
      first, 0, manager.getCollisionObjectGeometries(first), manager.getCollisionObjectGeometriesTransforms(first)));
  checkScene(manager, ACTIVE, true);
  ASSERT_TRUE(manager.removeCollisionObject(manager.getCollisionObjects().front()));
  EXPECT_EQ(manager.getActiveCollisionObjects(), std::unordered_set<LinkId>{ "a" });
  EXPECT_EQ(manager.getCollisionObjects(), std::vector<LinkId>({ "c", "a" }));
}

template <typename Manager>
void checkFailedReplacement()
{
  CollisionObjectSpec invalid;
  invalid.id = LinkId("a");
  const auto replacement = sphere("a", 0);
  Manager manager;
  manager.setActiveCollisionObjects(ACTIVE);
  ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", -4), sphere("b", 4), sphere("c", SEPARATION_M) }));
  EXPECT_FALSE(manager.addCollisionObjects({ invalid }));
  EXPECT_FALSE(manager.hasCollisionObject("a"));
  EXPECT_EQ(manager.getCollisionObjects(), std::vector<LinkId>({ "b", "c" }));
  EXPECT_EQ(manager.getActiveCollisionObjects(), ACTIVE);

  // A failed entry leaves no geometry. Later entries still apply, in order, under the configured list.
  EXPECT_FALSE(manager.addCollisionObjects({ sphere("a", -4), invalid, replacement }));
  checkScene(manager, ACTIVE, true);
}

template <typename Manager>
void checkExplicitRemoval()
{
  for (bool bulk : { false, true })
  {
    SCOPED_TRACE(bulk ? "removeCollisionObjects" : "removeCollisionObject");
    Manager manager;
    manager.setActiveCollisionObjects(ACTIVE);
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", -4), sphere("b", 4), sphere("c", SEPARATION_M) }));
    ASSERT_TRUE(bulk ? manager.removeCollisionObjects({ "a" }) : manager.removeCollisionObject("a"));
    EXPECT_EQ(manager.getActiveCollisionObjects(), EXCLUDED_PAIR);
    ASSERT_TRUE(manager.addCollisionObjects({ sphere("a", 0) }));
    checkScene(manager, EXCLUDED_PAIR, false);
  }
}

template <typename Manager>
void checkActiveMembership()
{
  checkReplacement<Manager>(ACTIVE, true);
  checkReplacement<Manager>(EXCLUDED_PAIR, false);
  checkReplacement<Manager>({}, true);
  checkFailedReplacement<Manager>();
  checkExplicitRemoval<Manager>();
  checkBorrowedArguments<Manager>();
}
}  // namespace

TEST(ActiveReplacementUnit, BulletDiscreteSimple)  // NOLINT
{
  checkActiveMembership<BulletDiscreteSimpleManager>();
}
TEST(ActiveReplacementUnit, BulletDiscreteBVH)  // NOLINT
{
  checkActiveMembership<BulletDiscreteBVHManager>();
}
TEST(ActiveReplacementUnit, BulletCastSimple)  // NOLINT
{
  checkActiveMembership<BulletCastSimpleManager>();
}
TEST(ActiveReplacementUnit, BulletCastBVH)  // NOLINT
{
  checkActiveMembership<BulletCastBVHManager>();
}
TEST(ActiveReplacementUnit, FCLDiscreteBVH)  // NOLINT
{
  checkActiveMembership<FCLDiscreteBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
