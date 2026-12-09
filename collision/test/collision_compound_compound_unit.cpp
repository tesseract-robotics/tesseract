#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/test_suite/collision_compound_compound_unit.hpp>
#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_cast_simple_manager.h>
#include <tesseract/collision/bullet/bullet_cast_bvh_manager.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>

using namespace tesseract::collision;

TEST(TesseractCollisionUnit, BulletDiscreteSimpleCollisionCompoundCompoundUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHCollisionCompoundCompoundUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, FCLDiscreteBVHCollisionCompoundCompoundUnit)  // NOLINT
{
  FCLDiscreteBVHManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCollisionCompoundCompoundUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTest(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCollisionCompoundCompoundUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTest(checker);
}

// Cast objects whose compound shape nests another compound (issue #1371), one case per nested form

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedMeshRotatedPoseContactUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedMeshRotatedPoseContact(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedMeshRotatedPoseContactUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedMeshRotatedPoseContact(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedMeshRotatedPoseNoContactUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedMeshRotatedPoseNoContact(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedMeshRotatedPoseNoContactUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedMeshRotatedPoseNoContact(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedMeshSecondShapeUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedMeshSecondShape(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedMeshSecondShapeUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedMeshSecondShape(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedOctreeOffsetPoseUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedOctreeOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedOctreeOffsetPoseUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedOctreeOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedOctreeSecondShapeUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedOctreeSecondShape(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedOctreeSecondShapeUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedOctreeSecondShape(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedCompoundConvexMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedCompoundConvexMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedCompoundConvexMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedCompoundConvexMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedCompoundMeshUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedCompoundMesh(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedCompoundMeshUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedCompoundMesh(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedCompoundMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedCompoundMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedCompoundMeshOffsetPoseUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedCompoundMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousSimpleCastNestedCompoundMeshSecondShapeOffsetPoseUnit)  // NOLINT
{
  BulletCastSimpleManager checker;
  test_suite::runTestCastNestedCompoundMeshSecondShapeOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletContinuousBVHCastNestedCompoundMeshSecondShapeOffsetPoseUnit)  // NOLINT
{
  BulletCastBVHManager checker;
  test_suite::runTestCastNestedCompoundMeshSecondShapeOffsetPose(checker);
}

// Discrete contact with a shape nested three compounds deep, reported in the link frame

TEST(TesseractCollisionUnit, BulletDiscreteSimpleNestedCompoundMeshOffsetPoseUnit)  // NOLINT
{
  BulletDiscreteSimpleManager checker;
  test_suite::runTestNestedCompoundMeshOffsetPose(checker);
}

TEST(TesseractCollisionUnit, BulletDiscreteBVHNestedCompoundMeshOffsetPoseUnit)  // NOLINT
{
  BulletDiscreteBVHManager checker;
  test_suite::runTestNestedCompoundMeshOffsetPose(checker);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
