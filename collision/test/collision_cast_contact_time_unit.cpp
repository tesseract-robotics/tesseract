#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/test_suite/collision_cast_contact_time_unit.hpp>

using namespace tesseract::collision;
using namespace tesseract::collision::test_suite::detail;

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCylinderUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCylinder(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCylinderRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCylinder(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCapsuleUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCapsule(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeCapsuleRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCapsule(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxRisingUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, SWEEP_RISE, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxPastEndUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_PAST_END);
}

TEST(TesseractCollisionUnit, BulletCastSimpleContactTimeBoxBeforeStartUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_BEFORE_START);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCylinderUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCylinder(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCylinderRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCylinder(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCapsuleUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCapsule(checker, 0.0);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeCapsuleRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCapsule(checker, SWEEP_RISE);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxRisingUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, SWEEP_RISE, CONTACT_TIME);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxPastEndUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_PAST_END);
}

TEST(TesseractCollisionUnit, BulletCastBVHContactTimeBoxBeforeStartUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestBox(checker, 0.0, CONTACT_TIME_BEFORE_START);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
