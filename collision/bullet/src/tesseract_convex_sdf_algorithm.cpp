/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If
you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not
required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original
software.
3. This notice may not be removed or altered from any source distribution.
*/

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <BulletCollision/CollisionDispatch/btCollisionObject.h>
#include <BulletCollision/CollisionDispatch/btCollisionObjectWrapper.h>
#include <BulletCollision/CollisionDispatch/btManifoldResult.h>
#include <BulletCollision/CollisionShapes/btBoxShape.h>
#include <BulletCollision/CollisionShapes/btCapsuleShape.h>
#include <BulletCollision/CollisionShapes/btConeShape.h>
#include <BulletCollision/CollisionShapes/btConvexShape.h>
#include <BulletCollision/CollisionShapes/btCylinderShape.h>
#include <BulletCollision/CollisionShapes/btSphereShape.h>
#include <BulletCollision/CollisionShapes/btTriangleShape.h>
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/logging.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/bullet/tesseract_convex_sdf_algorithm.h>
#include <tesseract/collision/bullet/tesseract_sdf_collision_shape.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/capsule.h>
#include <tesseract/geometry/impl/cone.h>
#include <tesseract/geometry/impl/cylinder.h>
#include <tesseract/geometry/impl/sphere.h>

namespace tesseract::collision::bullet_internal
{
namespace
{
ImplicitSDFShape makeBulletConvexShape(const btConvexShape& shape, const btTransform& world_transform)
{
  const Eigen::Isometry3d pose = convertBtToEigen(world_transform);
  switch (shape.getShapeType())
  {
    case BOX_SHAPE_PROXYTYPE:
    {
      const btVector3 half_extents = static_cast<const btBoxShape&>(shape).getHalfExtentsWithoutMargin();
      const tesseract::geometry::Box box(2.0 * static_cast<double>(half_extents.x()),
                                         2.0 * static_cast<double>(half_extents.y()),
                                         2.0 * static_cast<double>(half_extents.z()));
      return makeImplicitSDFShape(box, pose);
    }
    case SPHERE_SHAPE_PROXYTYPE:
    {
      const tesseract::geometry::Sphere sphere(
          static_cast<double>(static_cast<const btSphereShape&>(shape).getRadius()));
      return makeImplicitSDFShape(sphere, pose);
    }
    case CAPSULE_SHAPE_PROXYTYPE:
    {
      const auto& capsule_shape = static_cast<const btCapsuleShape&>(shape);
      const tesseract::geometry::Capsule capsule(static_cast<double>(capsule_shape.getRadius()),
                                                 2.0 * static_cast<double>(capsule_shape.getHalfHeight()));
      return makeImplicitSDFShape(capsule, pose);
    }
    case CYLINDER_SHAPE_PROXYTYPE:
    {
      const auto& cylinder_shape = static_cast<const btCylinderShape&>(shape);
      const tesseract::geometry::Cylinder cylinder(
          static_cast<double>(cylinder_shape.getRadius()),
          2.0 * static_cast<double>(cylinder_shape.getHalfExtentsWithoutMargin()[cylinder_shape.getUpAxis()]));
      return makeImplicitSDFShape(cylinder, pose);
    }
    case CONE_SHAPE_PROXYTYPE:
    {
      const auto& cone_shape = static_cast<const btConeShape&>(shape);
      const tesseract::geometry::Cone cone(static_cast<double>(cone_shape.getRadius()),
                                           static_cast<double>(cone_shape.getHeight()));
      return makeImplicitSDFShape(cone, pose);
    }
    default:
      return {};
  }
}
/**
 * @brief The face search's configuration for the request being answered: one contact, and stop at the
 * first, when only that is asked; up to the request's limit otherwise.
 */
ImplicitSDFCollisionConfig facesConfig(ImplicitSDFCollisionConfig config, const btCollisionObjectWrapper& wrapper)
{
  const auto* cdata = static_cast<const ContactTestData*>(wrapper.getCollisionObject()->getUserPointer());
  assert(cdata != nullptr);  // every manager sets it before checking
  if (cdata->req.type == ContactTestType::FIRST || cdata->req.type == ContactTestType::CLOSEST)
    config.max_contacts = 1;
  else if (cdata->req.contact_limit > 0)
    config.max_contacts =
        static_cast<int>(std::min<std::int64_t>(cdata->req.contact_limit, std::numeric_limits<int>::max()));
  config.stop_at_first_contact = (cdata->req.type == ContactTestType::FIRST);
  return config;
}
}  // namespace

TesseractConvexSdfAlgorithm::TesseractConvexSdfAlgorithm(btPersistentManifold* mf,
                                                         const btCollisionAlgorithmConstructionInfo& ci,
                                                         const btCollisionObjectWrapper* /*body0Wrap*/,
                                                         const btCollisionObjectWrapper* /*body1Wrap*/,
                                                         bool isSwapped)
  : btActivatingCollisionAlgorithm(ci), m_isSwapped(isSwapped), m_manifoldPtr(mf)
{
}

TesseractConvexSdfAlgorithm::~TesseractConvexSdfAlgorithm()
{
  if (m_ownManifold && m_manifoldPtr != nullptr)
    m_dispatcher->releaseManifold(m_manifoldPtr);
}

void TesseractConvexSdfAlgorithm::processCollision(const btCollisionObjectWrapper* body0Wrap,
                                                   const btCollisionObjectWrapper* body1Wrap,
                                                   const btDispatcherInfo& /*dispatchInfo*/,
                                                   btManifoldResult* resultOut)
{
  const btCollisionObjectWrapper* convexBodyWrap = m_isSwapped ? body1Wrap : body0Wrap;
  const btCollisionObjectWrapper* sdfBodyWrap = m_isSwapped ? body0Wrap : body1Wrap;

  const btCollisionShape& sdf_shape = *sdfBodyWrap->getCollisionShape();
  const auto* convex = static_cast<const btConvexShape*>(convexBodyWrap->getCollisionShape());
  const btTransform& convex_transform = convexBodyWrap->getWorldTransform();
  const btTransform& sdf_transform = sdfBodyWrap->getWorldTransform();

  ImplicitSDFCollisionConfig config;
  config.contact_margin = static_cast<double>(resultOut->m_closestPointDistanceThreshold);
  std::vector<ImplicitSDFContact> contacts;

  // Primitives are collided as exact implicit shapes; a convex mesh's hull and a mesh's triangles by
  // their faces (every point of them, not only their vertices).
  const ImplicitSDFShape implicit_convex = makeBulletConvexShape(*convex, convex_transform);
  if (implicit_convex.isValid())
  {
    contacts = collideImplicitSDF(implicit_convex, makeImplicitSdfShape(sdf_shape, sdf_transform), config);
  }
  else if (const auto* hull = dynamic_cast<const TesseractConvexHullShape*>(convex))
  {
    contacts = collideTrianglesSDF(hull->triangles->get(),
                                   convertBtToEigen(convex_transform),
                                   static_cast<const TesseractSdfCollisionShape&>(sdf_shape).getField(),
                                   convertBtToEigen(sdf_transform),
                                   facesConfig(config, *convexBodyWrap));
  }
  else if (convex->getShapeType() == TRIANGLE_SHAPE_PROXYTYPE)
  {
    const auto& triangle = static_cast<const btTriangleShape&>(*convex);
    auto vertices = std::make_shared<const tesseract::common::VectorVector3d>(
        tesseract::common::VectorVector3d{ convertBtToEigen(triangle.m_vertices1[0]),
                                           convertBtToEigen(triangle.m_vertices1[1]),
                                           convertBtToEigen(triangle.m_vertices1[2]) });
    contacts = collideTrianglesSDF(makeSDFTriangleTree(std::move(vertices), { { 0, 1, 2 } }),
                                   convertBtToEigen(convex_transform),
                                   static_cast<const TesseractSdfCollisionShape&>(sdf_shape).getField(),
                                   convertBtToEigen(sdf_transform),
                                   facesConfig(config, *convexBodyWrap));
  }
  else
  {
    if (!m_warned_unsupported)
    {
      TESSERACT_LOG_WARN("Convex shape type '{}' cannot be collision checked against a signed distance field; "
                         "only boxes, spheres, capsules, cylinders, cones, convex meshes and meshes are supported. "
                         "No contacts will be reported for this pair.",
                         convex->getName());
      m_warned_unsupported = true;
    }
    return;
  }

  if (m_manifoldPtr == nullptr)
  {
    m_manifoldPtr =
        m_dispatcher->getNewManifold(convexBodyWrap->getCollisionObject(), sdfBodyWrap->getCollisionObject());
    m_ownManifold = true;
  }
  resultOut->setPersistentManifold(m_manifoldPtr);

  for (const auto& contact : contacts)
  {
    // Bullet expects the normal on body B (the SDF) directed toward body A, whereas the shared
    // solvers return the normal from shape 0 (the convex) toward shape 1 (the SDF).
    resultOut->addContactPoint(convertEigenToBt(Eigen::Vector3d(-contact.normal)),
                               convertEigenToBt(contact.nearest_points[1]),
                               static_cast<btScalar>(contact.distance));
  }
  resultOut->refreshContactPoints();
}

btScalar TesseractConvexSdfAlgorithm::calculateTimeOfImpact(btCollisionObject* /*body0*/,
                                                            btCollisionObject* /*body1*/,
                                                            const btDispatcherInfo& /*dispatchInfo*/,
                                                            btManifoldResult* /*resultOut*/)
{
  // Continuous collision checking against SDF geometry is not supported; the cast managers reject
  // SDF shapes at addCollisionObject time so this is never reached in practice.
  return btScalar(1.);
}

}  // namespace tesseract::collision::bullet_internal
