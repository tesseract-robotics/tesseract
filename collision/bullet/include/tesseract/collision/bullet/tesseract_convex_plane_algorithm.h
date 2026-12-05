/**
 * @file tesseract_convex_plane_algorithm.h
 * @brief Bullet narrowphase between a convex shape and a two-sided plane.
 *
 * @copyright Copyright (c) 2026, Tesseract Robotics
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef TESSERACT_COLLISION_TESSERACT_CONVEX_PLANE_ALGORITHM_H
#define TESSERACT_COLLISION_TESSERACT_CONVEX_PLANE_ALGORITHM_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <BulletCollision/CollisionDispatch/btActivatingCollisionAlgorithm.h>
#include <BulletCollision/CollisionDispatch/btCollisionCreateFunc.h>
#include <BulletCollision/CollisionDispatch/btCollisionDispatcher.h>
#include <BulletCollision/NarrowPhaseCollision/btPersistentManifold.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::collision::bullet_internal
{
/**
 * @brief Convex vs plane narrowphase that collides the plane as a two-sided sheet and honors the contact threshold
 *
 * Stock Bullet's btConvexPlaneCollisionAlgorithm treats a btStaticPlaneShape as a half-space, so a shape below the
 * plane is reported deep inside it, whereas FCL collides a Plane geometry as an infinite two-sided sheet.
 * This algorithm reads the convex shape's two extreme points along the plane normal (its support, swept hulls
 * included) and reports computePlaneContact, when its distance is within the pair's contact distance threshold.
 *
 * A plane against another concave shape (a plane, a signed distance field) has no algorithm: such a pair throws,
 * naming both links, where stock Bullet would report nothing.
 */
class TesseractConvexPlaneAlgorithm : public btActivatingCollisionAlgorithm
{
  bool m_isSwapped;
  bool m_ownManifold{ false };
  btPersistentManifold* m_manifoldPtr;

public:
  TesseractConvexPlaneAlgorithm(btPersistentManifold* mf,
                                const btCollisionAlgorithmConstructionInfo& ci,
                                const btCollisionObjectWrapper* body0Wrap,
                                const btCollisionObjectWrapper* body1Wrap,
                                bool isSwapped);

  ~TesseractConvexPlaneAlgorithm() override;
  TesseractConvexPlaneAlgorithm(const TesseractConvexPlaneAlgorithm&) = delete;
  TesseractConvexPlaneAlgorithm& operator=(const TesseractConvexPlaneAlgorithm&) = delete;
  TesseractConvexPlaneAlgorithm(TesseractConvexPlaneAlgorithm&&) = delete;
  TesseractConvexPlaneAlgorithm& operator=(TesseractConvexPlaneAlgorithm&&) = delete;

  void processCollision(const btCollisionObjectWrapper* body0Wrap,
                        const btCollisionObjectWrapper* body1Wrap,
                        const btDispatcherInfo& dispatchInfo,
                        btManifoldResult* resultOut) override;

  btScalar calculateTimeOfImpact(btCollisionObject* body0,
                                 btCollisionObject* body1,
                                 const btDispatcherInfo& dispatchInfo,
                                 btManifoldResult* resultOut) override;

  void getAllContactManifolds(btManifoldArray& manifoldArray) override
  {
    if (m_manifoldPtr != nullptr && m_ownManifold)
      manifoldArray.push_back(m_manifoldPtr);
  }

  /** @brief For a pair whose second shape is the plane */
  struct CreateFunc : public btCollisionAlgorithmCreateFunc
  {
    btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci,
                                                   const btCollisionObjectWrapper* body0Wrap,
                                                   const btCollisionObjectWrapper* body1Wrap) override
    {
      void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(TesseractConvexPlaneAlgorithm));
      return new (mem) TesseractConvexPlaneAlgorithm(ci.m_manifold, ci, body0Wrap, body1Wrap, false);  // NOLINT
    }
  };

  /** @brief For a pair whose first shape is the plane */
  struct SwappedCreateFunc : public btCollisionAlgorithmCreateFunc
  {
    btCollisionAlgorithm* CreateCollisionAlgorithm(btCollisionAlgorithmConstructionInfo& ci,
                                                   const btCollisionObjectWrapper* body0Wrap,
                                                   const btCollisionObjectWrapper* body1Wrap) override
    {
      void* mem = ci.m_dispatcher1->allocateCollisionAlgorithm(sizeof(TesseractConvexPlaneAlgorithm));
      return new (mem) TesseractConvexPlaneAlgorithm(ci.m_manifold, ci, body0Wrap, body1Wrap, true);  // NOLINT
    }
  };
};

}  // namespace tesseract::collision::bullet_internal
#endif  // TESSERACT_COLLISION_TESSERACT_CONVEX_PLANE_ALGORITHM_H
