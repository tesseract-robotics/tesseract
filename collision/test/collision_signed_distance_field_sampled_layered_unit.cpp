/**
 * @file collision_signed_distance_field_sampled_layered_unit.cpp
 * @brief The triangles-versus-field query checked against a brute-force sampling of the finer field (64 cells per axis)
 * as the level over a coarser one (32).
 *
 * One executable per field, so the sampled-field tests run beside each other rather than one after
 * the other.
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */
#include "signed_distance_field_sampled_test_utils.h"

TEST(TesseractCollisionSignedDistanceFieldUnit, TrianglesMatchSampledFieldLayered)  // NOLINT
{
  using namespace tesseract::collision::test_sampled_sdf;
  runTrianglesMatchSampledField(*layeredSphereMM());
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
