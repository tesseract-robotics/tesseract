/**
 * @file tesseract_collision_configuration.h
 * @brief Modified bullet collision configuration
 *
 * @author Levi Armstrong
 * @date April 1, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (BSD-2-Clause)
 * @par
 * All rights reserved.
 * @par
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * @par
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above
 *    copyright notice, this list of conditions and the following
 *    disclaimer in the documentation and/or other materials provided
 *    with the distribution.
 * @par
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef TESSERACT_COLLISION_TESSERACT_COLLISION_CONFIGURATION_H
#define TESSERACT_COLLISION_TESSERACT_COLLISION_CONFIGURATION_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <BulletCollision/CollisionDispatch/btDefaultCollisionConfiguration.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/tesseract_convex_plane_algorithm.h>
#include <tesseract/collision/bullet/tesseract_convex_sdf_algorithm.h>
#include <tesseract/collision/bullet/tesseract_sdf_sdf_algorithm.h>

namespace tesseract::collision
{
struct TesseractCollisionConfigurationInfo : public btDefaultCollisionConstructionInfo
{
  /**
   * @brief TesseractCollisionConfigurationInfo
   * @param create_pool_allocators Defer creation of pool allocators
   * @param share_pool_allocators Indicate if pool allocators should be shared amongst clones
   */
  TesseractCollisionConfigurationInfo(bool create_pool_allocators = true, bool share_pool_allocators = false);

  /** @brief Create pool allocators */
  void createPoolAllocators();

  /** @brief Clone the collision configuration information */
  TesseractCollisionConfigurationInfo clone() const;

protected:
  bool share_pool_allocators_{ false };
  std::shared_ptr<btPoolAllocator> persistent_manifold_pool_;
  std::shared_ptr<btPoolAllocator> collision_algorithm_pool_;
};

/**
 * @brief This is a modified configuration that included the modified Bullet algorithms.
 *
 * This swaps out the following Bullet algorithms for modifed one:
 *     - Compound to Collision
 *     - Compound to Compound
 *     - Convex to Convex
 *     - Convex to Signed Distance Field
 *     - Signed Distance Field to Signed Distance Field
 *     - Convex to Plane
 */
class TesseractCollisionConfiguration : public btDefaultCollisionConfiguration
{
public:
  TesseractCollisionConfiguration(
      const TesseractCollisionConfigurationInfo& config_info = TesseractCollisionConfigurationInfo());

  btCollisionAlgorithmCreateFunc* getCollisionAlgorithmCreateFunc(int proxyType0, int proxyType1) override;
  btCollisionAlgorithmCreateFunc* getClosestPointsAlgorithmCreateFunc(int proxyType0, int proxyType1) override;

protected:
  /** @brief Convex vs SDF narrowphase that honors the contact distance threshold (stock Bullet does not) */
  bullet_internal::TesseractConvexSdfAlgorithm::CreateFunc convex_sdf_create_func_;
  bullet_internal::TesseractConvexSdfAlgorithm::SwappedCreateFunc swapped_convex_sdf_create_func_;
  /** @brief SDF vs SDF narrowphase backed by the implicit collision solver */
  bullet_internal::TesseractSdfSdfAlgorithm::CreateFunc sdf_sdf_create_func_;
  /** @brief Convex vs plane narrowphase colliding the plane as a two-sided sheet (stock Bullet: a half-space) */
  bullet_internal::TesseractConvexPlaneAlgorithm::CreateFunc convex_plane_create_func_;
  bullet_internal::TesseractConvexPlaneAlgorithm::SwappedCreateFunc swapped_convex_plane_create_func_;
};
}  // namespace tesseract::collision
#endif  // TESSERACT_COLLISION_TESSERACT_COLLISION_CONFIGURATION_H
