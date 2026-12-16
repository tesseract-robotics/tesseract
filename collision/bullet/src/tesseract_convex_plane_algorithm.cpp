/**
 * @file tesseract_convex_plane_algorithm.cpp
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <BulletCollision/CollisionDispatch/btCollisionObject.h>
#include <BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h>
#include <BulletCollision/CollisionDispatch/btManifoldResult.h>
#include <BulletCollision/CollisionShapes/btConvexShape.h>
#include <BulletCollision/CollisionShapes/btStaticPlaneShape.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <stdexcept>
#include <string>

#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/bullet/tesseract_convex_plane_algorithm.h>
#include <tesseract/collision/plane_contact.h>

namespace tesseract::collision::bullet_internal
{
namespace
{
const std::string& linkName(const btCollisionObjectWrapper& wrap)
{
  return static_cast<const CollisionObjectWrapper*>(wrap.getCollisionObject())->getLinkId().name();  // NOLINT
}
}  // namespace

TesseractConvexPlaneAlgorithm::TesseractConvexPlaneAlgorithm(btPersistentManifold* mf,
                                                             const btCollisionAlgorithmConstructionInfo& ci,
                                                             const btCollisionObjectWrapper* /*body0Wrap*/,
                                                             const btCollisionObjectWrapper* /*body1Wrap*/,
                                                             bool isSwapped)
  : btActivatingCollisionAlgorithm(ci), m_isSwapped(isSwapped), m_manifoldPtr(mf)
{
}

TesseractConvexPlaneAlgorithm::~TesseractConvexPlaneAlgorithm()
{
  if (m_ownManifold && m_manifoldPtr != nullptr)
    m_dispatcher->releaseManifold(m_manifoldPtr);
}

void TesseractConvexPlaneAlgorithm::processCollision(const btCollisionObjectWrapper* body0Wrap,
                                                     const btCollisionObjectWrapper* body1Wrap,
                                                     const btDispatcherInfo& /*dispatchInfo*/,
                                                     btManifoldResult* resultOut)
{
  const btCollisionObjectWrapper* convexBodyWrap = m_isSwapped ? body1Wrap : body0Wrap;
  const btCollisionObjectWrapper* planeBodyWrap = m_isSwapped ? body0Wrap : body1Wrap;

  if (!btBroadphaseProxy::isConvex(convexBodyWrap->getCollisionShape()->getShapeType()))
    throw std::runtime_error("Links '" + linkName(*body0Wrap) + "' and '" + linkName(*body1Wrap) +
                             "': Bullet collides a plane with convex shapes and compounds of them only, not with " +
                             convexBodyWrap->getCollisionShape()->getName());

  const auto* plane = static_cast<const btStaticPlaneShape*>(planeBodyWrap->getCollisionShape());
  const auto* convex = static_cast<const btConvexShape*>(convexBodyWrap->getCollisionShape());

  const btTransform& plane_tf = planeBodyWrap->getWorldTransform();
  const btTransform& convex_tf = convexBodyWrap->getWorldTransform();
  const btVector3 normal = plane_tf.getBasis() * plane->getPlaneNormal();
  const btScalar offset = plane->getPlaneConstant() + normal.dot(plane_tf.getOrigin());

  // The convex shape's extremes along the normal, its collision margin included.
  const btVector3 normal_in_convex = normal * convex_tf.getBasis();
  const btVector3 highest = convex_tf * convex->localGetSupportingVertex(normal_in_convex);
  const btVector3 lowest = convex_tf * convex->localGetSupportingVertex(-normal_in_convex);

  const PlaneContact contact = computePlaneContact(
      convertBtToEigen(normal), static_cast<double>(offset), convertBtToEigen(highest), convertBtToEigen(lowest));
  if (contact.distance > static_cast<double>(resultOut->m_closestPointDistanceThreshold))
    return;

  if (m_manifoldPtr == nullptr)
  {
    m_manifoldPtr =
        m_dispatcher->getNewManifold(convexBodyWrap->getCollisionObject(), planeBodyWrap->getCollisionObject());
    m_ownManifold = true;
  }
  resultOut->setPersistentManifold(m_manifoldPtr);

  // Bullet expects the normal on body B (the plane) directed toward body A (the convex shape), at B's point.
  resultOut->addContactPoint(convertEigenToBt(contact.normal),
                             convertEigenToBt(contact.point_on_plane),
                             static_cast<btScalar>(contact.distance));
  resultOut->refreshContactPoints();
}

btScalar TesseractConvexPlaneAlgorithm::calculateTimeOfImpact(btCollisionObject* /*body0*/,
                                                              btCollisionObject* /*body1*/,
                                                              const btDispatcherInfo& /*dispatchInfo*/,
                                                              btManifoldResult* /*resultOut*/)
{
  // Tesseract's cast managers sweep convex hulls and report through processCollision, never through this.
  return btScalar(1.);
}

}  // namespace tesseract::collision::bullet_internal
