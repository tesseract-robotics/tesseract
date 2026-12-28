#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <set>
#include <string>
#include <utility>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/common.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;

namespace
{
// The active list holds whenever it is set (isLinkActive, common.h): an empty list makes every link active, otherwise
// only the listed ones, and a link added later is filtered through the stored list like the ones already held.
// Three overlapping boxes: with only "a" active the pairs a-b and a-c are checked, b-c (both static) is not.

const tesseract::common::LinkId LINK_A = "a";
const tesseract::common::LinkId LINK_B = "b";
const tesseract::common::LinkId LINK_C = "c";
const tesseract::common::LinkId ABSENT_LINK = "no_such_link";

// [m] Edge of each box; every box sits at the origin, so every pair overlaps.
constexpr double BOX_EDGE = 1.0;

enum class When
{
  BEFORE_ADDS,
  AFTER_ADDS
};

template <typename Manager>
void addBoxes(Manager& checker)
{
  for (const auto& id : { LINK_A, LINK_B, LINK_C })
  {
    CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Box>(BOX_EDGE, BOX_EDGE, BOX_EDGE) };
    EXPECT_TRUE(checker.addCollisionObject(id, 0, shapes, { Eigen::Isometry3d::Identity() }));
  }
}

// The link pairs a manager checks with `active` set before or after the boxes are added.
template <typename Manager>
std::set<std::pair<std::string, std::string>> checkedPairs(const std::unordered_set<tesseract::common::LinkId>& active,
                                                           When when)
{
  Manager checker;
  if (when == When::BEFORE_ADDS)
    checker.setActiveCollisionObjects(active);
  addBoxes(checker);
  if (when == When::AFTER_ADDS)
    checker.setActiveCollisionObjects(active);
  EXPECT_EQ(checker.getActiveCollisionObjects(), active);

  for (const auto& id : { LINK_A, LINK_B, LINK_C })
    checker.setCollisionObjectsTransform(id, Eigen::Isometry3d::Identity());

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));
  ContactResultVector contacts;
  result.flattenMoveResults(contacts);

  std::set<std::pair<std::string, std::string>> pairs;
  for (const auto& contact : contacts)
  {
    // A link that is not active is static: a cast manager does not sweep it (no cast hull, no continuous data).
    for (std::size_t k = 0; k < 2; ++k)
    {
      if (!isLinkActive(active, contact.link_ids[k]))
      {
        EXPECT_EQ(contact.cc_type[k], ContinuousCollisionType::CCType_None) << contact.link_ids[k].name();
      }
    }
    auto names = std::minmax(contact.link_ids[0].name(), contact.link_ids[1].name());
    pairs.emplace(names.first, names.second);
  }
  return pairs;
}

template <typename Manager>
void runTest()
{
  using Pairs = std::set<std::pair<std::string, std::string>>;
  const Pairs all{ { "a", "b" }, { "a", "c" }, { "b", "c" } };
  const Pairs only_a{ { "a", "b" }, { "a", "c" } };

  for (When when : { When::BEFORE_ADDS, When::AFTER_ADDS })
  {
    SCOPED_TRACE(when == When::BEFORE_ADDS ? "list set before the adds" : "list set after the adds");
    // An empty list: every link active.
    EXPECT_EQ(checkedPairs<Manager>({}, when), all);
    // "a" listed: b and c static, so b-c is not checked.
    EXPECT_EQ(checkedPairs<Manager>({ LINK_A }, when), only_a);
    // A listed link the manager does not hold changes nothing for the others.
    EXPECT_EQ(checkedPairs<Manager>({ LINK_A, ABSENT_LINK }, when), only_a);
    // Only an absent link listed: every held link static, nothing checked.
    EXPECT_EQ(checkedPairs<Manager>({ ABSENT_LINK }, when), Pairs{});
  }
}
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleActiveBeforeAddUnit)  // NOLINT
{
  runTest<BulletDiscreteSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHActiveBeforeAddUnit)  // NOLINT
{
  runTest<BulletDiscreteBVHManager>();
}

TEST(TesseractCollisionUnit, BulletCastSimpleActiveBeforeAddUnit)  // NOLINT
{
  runTest<BulletCastSimpleManager>();
}

TEST(TesseractCollisionUnit, BulletCastBVHActiveBeforeAddUnit)  // NOLINT
{
  runTest<BulletCastBVHManager>();
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHActiveBeforeAddUnit)  // NOLINT
{
  runTest<FCLDiscreteBVHManager>();
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
