#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_state_history_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

namespace
{
constexpr double DISTANCE_MARGIN = 0.5;   // [m] Most pairs are apart: GJK answers.
constexpr double COLLISION_MARGIN = 0.0;  // [m] Only pairs in collision: EPA answers.

// Bullet's managers hand a pair over in one order; FCL's broad phase does not, so its callbacks order the pair by link.
// Neither keeps solver state of a pair, so both give the same bits.
constexpr test_suite::StateHistoryExpectation BULLET{ test_suite::ReportedLinkOrder::FIXED, 0, 0, 0 };
constexpr test_suite::StateHistoryExpectation FCL{ test_suite::ReportedLinkOrder::FIXED, 0, 0, 0 };
}  // namespace

TEST(TesseractCollisionUnit, BulletDiscreteSimpleStateHistoryDistanceUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runStateHistoryTest(checker, DISTANCE_MARGIN, BULLET);
}

TEST(TesseractCollisionUnit, BulletDiscreteSimpleStateHistoryCollisionUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runStateHistoryTest(checker, COLLISION_MARGIN, BULLET);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHStateHistoryDistanceUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runStateHistoryTest(checker, DISTANCE_MARGIN, BULLET);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHStateHistoryCollisionUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runStateHistoryTest(checker, COLLISION_MARGIN, BULLET);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHStateHistoryDistanceUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runStateHistoryTest(checker, DISTANCE_MARGIN, FCL);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHStateHistoryCollisionUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runStateHistoryTest(checker, COLLISION_MARGIN, FCL);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
