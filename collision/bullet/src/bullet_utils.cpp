/**
 * @file bullet_utils.cpp
 * @brief Tesseract ROS Bullet environment utility function.
 *
 * @author John Schulman
 * @author Levi Armstrong
 * @date Dec 18, 2017
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
 * @copyright Copyright (c) 2013, John Schulman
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

#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/bullet/bullet_collision_shape_cache.h>
#include <tesseract/collision/bullet/tesseract_sdf_collision_shape.h>

TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <LinearMath/btConvexHullComputer.h>
#include <BulletCollision/CollisionDispatch/btConvexConvexAlgorithm.h>
#include <BulletCollision/CollisionShapes/btShapeHull.h>
#include <BulletCollision/Gimpact/btTriangleShapeEx.h>
#include <boost/thread/mutex.hpp>
#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <octomap/octomap.h>
#include <cassert>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/geometry/geometries.h>
#include <tesseract/common/utils.h>

namespace tesseract::collision::bullet_internal
{
btVector3 convertEigenToBt(const Eigen::Vector3d& v)
{
  return btVector3{ static_cast<btScalar>(v[0]), static_cast<btScalar>(v[1]), static_cast<btScalar>(v[2]) };
}

Eigen::Vector3d convertBtToEigen(const btVector3& v)
{
  return Eigen::Vector3d{ static_cast<double>(v.x()), static_cast<double>(v.y()), static_cast<double>(v.z()) };
}

btQuaternion convertEigenToBt(const Eigen::Quaterniond& q)
{
  return btQuaternion{ static_cast<btScalar>(q.x()),
                       static_cast<btScalar>(q.y()),
                       static_cast<btScalar>(q.z()),
                       static_cast<btScalar>(q.w()) };
}

btMatrix3x3 convertEigenToBt(const Eigen::Matrix3d& r)
{
  return btMatrix3x3{ static_cast<btScalar>(r(0, 0)), static_cast<btScalar>(r(0, 1)), static_cast<btScalar>(r(0, 2)),
                      static_cast<btScalar>(r(1, 0)), static_cast<btScalar>(r(1, 1)), static_cast<btScalar>(r(1, 2)),
                      static_cast<btScalar>(r(2, 0)), static_cast<btScalar>(r(2, 1)), static_cast<btScalar>(r(2, 2)) };
}

Eigen::Matrix3d convertBtToEigen(const btMatrix3x3& r)
{
  Eigen::Matrix3d m;
  m << static_cast<double>(r[0][0]), static_cast<double>(r[0][1]), static_cast<double>(r[0][2]),
      static_cast<double>(r[1][0]), static_cast<double>(r[1][1]), static_cast<double>(r[1][2]),
      static_cast<double>(r[2][0]), static_cast<double>(r[2][1]), static_cast<double>(r[2][2]);
  return m;
}

btTransform convertEigenToBt(const Eigen::Isometry3d& t)
{
  const Eigen::Matrix3d& rot = t.matrix().block<3, 3>(0, 0);
  const Eigen::Vector3d& tran = t.translation();

  return btTransform{ convertEigenToBt(rot), convertEigenToBt(tran) };
}

Eigen::Isometry3d convertBtToEigen(const btTransform& t)
{
  Eigen::Isometry3d i = Eigen::Isometry3d::Identity();
  i.linear() = convertBtToEigen(t.getBasis());
  i.translation() = convertBtToEigen(t.getOrigin());

  return i;
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Box::ConstPtr& geom)
{
  auto a = static_cast<btScalar>(geom->getX() / 2);
  auto b = static_cast<btScalar>(geom->getY() / 2);
  auto c = static_cast<btScalar>(geom->getZ() / 2);

  return std::make_shared<BulletCollisionShape>(std::make_shared<btBoxShape>(btVector3(a, b, c)));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Sphere::ConstPtr& geom)
{
  return std::make_shared<BulletCollisionShape>(
      std::make_shared<btSphereShape>(static_cast<btScalar>(geom->getRadius())));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Cylinder::ConstPtr& geom)
{
  auto radius = static_cast<btScalar>(geom->getRadius());
  auto length = static_cast<btScalar>(geom->getLength() / 2);
  return std::make_shared<BulletCollisionShape>(std::make_shared<btCylinderShapeZ>(btVector3(radius, radius, length)));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Cone::ConstPtr& geom)
{
  auto radius = static_cast<btScalar>(geom->getRadius());
  auto length = static_cast<btScalar>(geom->getLength());
  return std::make_shared<BulletCollisionShape>(std::make_shared<btConeShapeZ>(radius, length));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Capsule::ConstPtr& geom)
{
  auto radius = static_cast<btScalar>(geom->getRadius());
  auto length = static_cast<btScalar>(geom->getLength());
  return std::make_shared<BulletCollisionShape>(std::make_shared<btCapsuleShapeZ>(radius, length));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Plane::ConstPtr& geom)
{
  // The plane normal.dot(x) == d with its coefficients normalized, as FCL reads Plane(a, b, c, d).
  const Eigen::Vector3d normal(geom->getA(), geom->getB(), geom->getC());
  const double norm = normal.norm();
  if (!std::isfinite(norm) || !std::isfinite(geom->getD()) || norm <= 0.0)
    throw std::invalid_argument("Bullet planes need a finite, nonzero normal and a finite offset");

  return std::make_shared<BulletCollisionShape>(std::make_shared<btStaticPlaneShape>(
      convertEigenToBt(Eigen::Vector3d(normal / norm)), static_cast<btScalar>(geom->getD() / norm)));
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Mesh::ConstPtr& geom)
{
  int vertice_count = geom->getVertexCount();
  int triangle_count = geom->getFaceCount();
  const tesseract::common::VectorVector3d& vertices = *(geom->getVertices());
  const Eigen::VectorXi& triangles = *(geom->getFaces());

  auto collision_shape = std::make_shared<BulletCollisionShape>();
  if (vertice_count > 0 && triangle_count > 0)
  {
    auto compound = std::make_shared<btCompoundShape>(BULLET_COMPOUND_USE_DYNAMIC_AABB, triangle_count);
    compound->setMargin(BULLET_MARGIN);  // margin: compound. seems to have no
                                         // effect when positive but has an
                                         // effect when negative

    collision_shape->children.reserve(static_cast<std::size_t>(triangle_count));
    for (int i = 0; i < triangle_count; ++i)
    {
      btVector3 v[3];  // NOLINT
      assert(triangles[4L * i] == 3);
      for (unsigned x = 0; x < 3; ++x)
      {
        // Note: triangles structure is number of vertices that represent the triangle followed by vertex indexes
        const Eigen::Vector3d& vertice = vertices[static_cast<size_t>(triangles[(4 * i) + (static_cast<int>(x) + 1)])];
        for (unsigned y = 0; y < 3; ++y)
          v[x][y] = static_cast<btScalar>(vertice[y]);
      }

      std::shared_ptr<btCollisionShape> subshape = std::make_shared<btTriangleShapeEx>(v[0], v[1], v[2]);
      if (subshape != nullptr)
      {
        collision_shape->children.push_back(subshape);
        subshape->setMargin(BULLET_MARGIN);
        btTransform geomTrans;
        geomTrans.setIdentity();
        compound->addChildShape(geomTrans, subshape.get());
      }
    }
    collision_shape->top_level = compound;
    return collision_shape;
  }
  TESSERACT_LOG_ERROR("The mesh is empty!");
  return nullptr;
}

TesseractConvexHullShape::TesseractConvexHullShape(const std::shared_ptr<const tesseract::geometry::ConvexMesh>& mesh)
  : triangles(SDFTriangleTreeCache::get(mesh))
{
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::ConvexMesh::ConstPtr& geom)
{
  int vertice_count = geom->getVertexCount();
  int triangle_count = geom->getFaceCount();
  const tesseract::common::VectorVector3d& vertices = *(geom->getVertices());

  if (vertice_count > 0 && triangle_count > 0)
  {
    auto convex_hull_shape = std::make_shared<TesseractConvexHullShape>(geom);
    // recalcLocalAabb() caches the local AABB grown by the margin set at that time, and setMargin() does not
    // recompute it. Set the margin first, so the cached AABB does not keep Bullet's default
    // CONVEX_DISTANCE_MARGIN (0.04). addPoint() recalculates the AABB over all points by default, which makes
    // the build quadratic in the vertex count, so add the points without it and recalculate once.
    convex_hull_shape->setMargin(BULLET_MARGIN);
    for (const auto& v : vertices)
      convex_hull_shape->addPoint(
          btVector3(static_cast<btScalar>(v[0]), static_cast<btScalar>(v[1]), static_cast<btScalar>(v[2])), false);
    convex_hull_shape->recalcLocalAabb();

    return std::make_shared<BulletCollisionShape>(convex_hull_shape);
  }
  TESSERACT_LOG_ERROR("The mesh is empty!");
  return nullptr;
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::Octree::ConstPtr& geom)
{
  const octomap::OcTree& octree = *(geom->getOctree());
  double occupancy_threshold = octree.getOccupancyThres();
  auto subshape = std::make_shared<btCompoundShape>(BULLET_COMPOUND_USE_DYNAMIC_AABB, static_cast<int>(octree.size()));

  std::vector<std::shared_ptr<btCollisionShape>> managed_shapes;
  managed_shapes.resize(octree.getTreeDepth() + 1);
  switch (geom->getSubType())
  {
    case tesseract::geometry::OctreeSubType::BOX:
    {
      for (auto it = octree.begin(static_cast<unsigned char>(octree.getTreeDepth())), end = octree.end(); it != end;
           ++it)
      {
        if (it->getOccupancy() >= occupancy_threshold)
        {
          double size = it.getSize();
          btTransform geomTrans;
          geomTrans.setIdentity();
          geomTrans.setOrigin(btVector3(
              static_cast<btScalar>(it.getX()), static_cast<btScalar>(it.getY()), static_cast<btScalar>(it.getZ())));
          auto length = static_cast<btScalar>(size / 2.0);

          std::shared_ptr<btCollisionShape> childshape = managed_shapes.at(it.getDepth());
          if (childshape == nullptr)
          {
            childshape = std::make_shared<btBoxShape>(btVector3(length, length, length));
            childshape->setMargin(BULLET_MARGIN);
            managed_shapes.at(it.getDepth()) = childshape;
          }

          subshape->addChildShape(geomTrans, childshape.get());
        }
      }

      auto collision_shape = std::make_shared<BulletCollisionShape>();
      collision_shape->top_level = subshape;
      collision_shape->children.reserve(managed_shapes.size());
      for (const auto& managed_shape : managed_shapes)
      {
        if (managed_shape != nullptr)
          collision_shape->children.push_back(managed_shape);
      }

      return collision_shape;
    }
    case tesseract::geometry::OctreeSubType::SPHERE_INSIDE:
    {
      for (auto it = octree.begin(static_cast<unsigned char>(octree.getTreeDepth())), end = octree.end(); it != end;
           ++it)
      {
        if (it->getOccupancy() >= occupancy_threshold)
        {
          double size = it.getSize();
          btTransform geomTrans;
          geomTrans.setIdentity();
          geomTrans.setOrigin(btVector3(
              static_cast<btScalar>(it.getX()), static_cast<btScalar>(it.getY()), static_cast<btScalar>(it.getZ())));

          std::shared_ptr<btCollisionShape> childshape = managed_shapes.at(it.getDepth());
          if (childshape == nullptr)
          {
            childshape = std::make_shared<btSphereShape>(static_cast<btScalar>((size / 2)));
            // Sphere is a special case where you do not modify the margin which is internally set to the radius
            managed_shapes.at(it.getDepth()) = childshape;
          }

          subshape->addChildShape(geomTrans, childshape.get());
        }
      }

      auto collision_shape = std::make_shared<BulletCollisionShape>();
      collision_shape->top_level = subshape;
      collision_shape->children.reserve(managed_shapes.size());
      for (const auto& managed_shape : managed_shapes)
      {
        if (managed_shape != nullptr)
          collision_shape->children.push_back(managed_shape);
      }

      return collision_shape;
    }
    case tesseract::geometry::OctreeSubType::SPHERE_OUTSIDE:
    {
      for (auto it = octree.begin(static_cast<unsigned char>(octree.getTreeDepth())), end = octree.end(); it != end;
           ++it)
      {
        if (it->getOccupancy() >= occupancy_threshold)
        {
          double size = it.getSize();
          btTransform geomTrans;
          geomTrans.setIdentity();
          geomTrans.setOrigin(btVector3(
              static_cast<btScalar>(it.getX()), static_cast<btScalar>(it.getY()), static_cast<btScalar>(it.getZ())));

          std::shared_ptr<btCollisionShape> childshape = managed_shapes.at(it.getDepth());
          if (childshape == nullptr)
          {
            childshape =
                std::make_shared<btSphereShape>(static_cast<btScalar>(std::sqrt(2 * ((size / 2) * (size / 2)))));
            // Sphere is a special case where you do not modify the margin which is internally set to the radius
            managed_shapes.at(it.getDepth()) = childshape;
          }

          subshape->addChildShape(geomTrans, childshape.get());
        }
      }

      auto collision_shape = std::make_shared<BulletCollisionShape>();
      collision_shape->top_level = subshape;
      collision_shape->children.reserve(managed_shapes.size());
      for (const auto& managed_shape : managed_shapes)
      {
        if (managed_shape != nullptr)
          collision_shape->children.push_back(managed_shape);
      }

      return collision_shape;
    }
  }

  TESSERACT_LOG_ERROR("This bullet shape type ({}) is not supported for geometry octree",
                      static_cast<int>(geom->getSubType()));
  return nullptr;
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const tesseract::geometry::CompoundMesh::ConstPtr& geom)
{
  const auto& meshes = geom->getMeshes();
  auto compound_mesh =
      std::make_shared<btCompoundShape>(BULLET_COMPOUND_USE_DYNAMIC_AABB, static_cast<int>(meshes.size()));
  compound_mesh->setMargin(BULLET_MARGIN);  // margin: compound. seems to have no
                                            // effect when positive but has an
                                            // effect when negative

  auto shape = std::make_shared<BulletCollisionShape>(compound_mesh);
  btTransform trans;
  trans.setIdentity();
  for (const auto& mesh : meshes)
  {
    std::shared_ptr<BulletCollisionShape> subshape = createShapePrimitive(mesh);
    if (subshape != nullptr)
    {
      shape->children.push_back(subshape->top_level);
      shape->children.insert(shape->children.end(), subshape->children.begin(), subshape->children.end());
      compound_mesh->addChildShape(trans, subshape->top_level.get());
    }
  }

  return shape;
}

std::shared_ptr<BulletCollisionShape>
createShapePrimitive(const tesseract::geometry::SignedDistanceField::ConstPtr& geom)
{
  if (geom->getDimensions().minCoeff() < 2)
  {
    TESSERACT_LOG_ERROR("The SDF grid is empty!");
    return nullptr;
  }

  const Eigen::Vector3d& scale = geom->getScale();
  if (!scale.allFinite() || (scale.array() <= 0.0).any() || !scale.isApprox(Eigen::Vector3d::Constant(scale.x())))
    throw std::invalid_argument("Bullet signed distance fields need a finite, positive, uniform scale");

  // Bullet queries the field in place (dense, sparse or function-backed): no transcode to btMiniSDF.
  auto collision_shape = std::make_shared<BulletCollisionShape>();
  collision_shape->top_level = std::make_shared<TesseractSdfCollisionShape>(geom);  // children stays empty
  return collision_shape;
}

std::shared_ptr<BulletCollisionShape> createShapePrimitive(const CollisionShapeConstPtr& geom)
{
  std::shared_ptr<BulletCollisionShape> shape = BulletCollisionShapeCache::get(geom);
  if (shape != nullptr)
    return shape;

  switch (geom->getType())
  {
    case tesseract::geometry::GeometryType::BOX:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Box>(geom));
      shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::SPHERE:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Sphere>(geom));
      // Sphere is a special case where you do not modify the margin which is internally set to the radius
      break;
    }
    case tesseract::geometry::GeometryType::CYLINDER:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Cylinder>(geom));
      shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::CONE:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Cone>(geom));
      shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::CAPSULE:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Capsule>(geom));
      shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::PLANE:
    {
      // TesseractConvexPlaneAlgorithm reads the plane itself; a concave shape's margin is unused.
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Plane>(geom));
      break;
    }
    case tesseract::geometry::GeometryType::MESH:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Mesh>(geom));
      if (shape != nullptr)
        shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::CONVEX_MESH:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(geom));
      if (shape != nullptr)
        shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::OCTREE:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Octree>(geom));
      if (shape != nullptr)
        shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::COMPOUND_MESH:
    {
      shape = createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::CompoundMesh>(geom));
      shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    case tesseract::geometry::GeometryType::SIGNED_DISTANCE_FIELD:
    {
      const auto& sdf = std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(geom);
      shape = createShapePrimitive(sdf);
      if (shape != nullptr)
        shape->top_level->setMargin(BULLET_MARGIN);
      break;
    }
    // LCOV_EXCL_START
    default:
    {
      TESSERACT_LOG_ERROR("This geometric shape type ({}) is not supported using BULLET yet",
                          static_cast<int>(geom->getType()));
      break;
    }
      // LCOV_EXCL_STOP
  }

  BulletCollisionShapeCache::insert(geom, shape);
  return shape;
}

void updateCollisionObjectFilters(const std::unordered_set<tesseract::common::LinkId>& active, const COW::Ptr& cow)
{
  cow->m_collisionFilterGroup = btBroadphaseProxy::KinematicFilter;

  if (!isLinkActive(active, cow->getLinkId()))
  {
    cow->m_collisionFilterGroup = btBroadphaseProxy::StaticFilter;
  }

  if (cow->m_collisionFilterGroup == btBroadphaseProxy::StaticFilter)
  {
    cow->m_collisionFilterMask = btBroadphaseProxy::KinematicFilter;
  }
  else
  {
    cow->m_collisionFilterMask = btBroadphaseProxy::StaticFilter | btBroadphaseProxy::KinematicFilter;
  }
}

CollisionObjectWrapper::CollisionObjectWrapper(tesseract::common::LinkId id,
                                               const int& type_id,
                                               CollisionShapesConst shapes,
                                               tesseract::common::VectorIsometry3d shape_poses)
  : m_link_id(std::move(id)), m_type_id(type_id), m_shapes(std::move(shapes)), m_shape_poses(std::move(shape_poses))
{
  assert(!m_shapes.empty());
  assert(!m_shape_poses.empty());
  assert(m_link_id.isValid());
  assert(m_shapes.size() == m_shape_poses.size());

  m_collisionFilterGroup = btBroadphaseProxy::KinematicFilter;
  m_collisionFilterMask = btBroadphaseProxy::StaticFilter | btBroadphaseProxy::KinematicFilter;

  // A link added without one of its shapes would never report that shape's contacts: refuse it instead.
  const auto requireShapePrimitive = [this](const CollisionShapeConstPtr& geom) {
    std::shared_ptr<BulletCollisionShape> shape = createShapePrimitive(geom);
    if (shape == nullptr)
      throw std::runtime_error("Link '" + m_link_id.name() + "': Bullet cannot build a collision shape from its " +
                               tesseract::geometry::GeometryTypeStrings.at(static_cast<std::size_t>(geom->getType())) +
                               " geometry");
    return shape;
  };

  if (m_shapes.size() == 1 && m_shape_poses[0].matrix().isIdentity())
  {
    std::shared_ptr<BulletCollisionShape> shape = requireShapePrimitive(m_shapes[0]);
    manage(shape);
    setCollisionShape(shape->top_level.get());
  }
  else
  {
    auto compound =
        std::make_shared<btCompoundShape>(BULLET_COMPOUND_USE_DYNAMIC_AABB, static_cast<int>(m_shapes.size()));
    manage(std::make_shared<BulletCollisionShape>(compound));
    compound->setMargin(BULLET_MARGIN);  // margin: compound. seems to have no
                                         // effect when positive but has an
                                         // effect when negative
    setCollisionShape(compound.get());

    for (std::size_t j = 0; j < m_shapes.size(); ++j)
    {
      std::shared_ptr<BulletCollisionShape> subshape = requireShapePrimitive(m_shapes[j]);
      manage(subshape);
      btTransform geomTrans = convertEigenToBt(m_shape_poses[j]);
      compound->addChildShape(geomTrans, subshape->top_level.get());
    }
  }

  btTransform trans;
  trans.setIdentity();
  setWorldTransform(trans);
}

const tesseract::common::LinkId& CollisionObjectWrapper::getLinkId() const { return m_link_id; }

const int& CollisionObjectWrapper::getTypeID() const { return m_type_id; }

bool CollisionObjectWrapper::sameObject(const CollisionObjectWrapper& other) const
{
  return m_link_id == other.m_link_id && m_type_id == other.m_type_id && m_shapes.size() == other.m_shapes.size() &&
         m_shape_poses.size() == other.m_shape_poses.size() &&
         std::equal(m_shapes.begin(), m_shapes.end(), other.m_shapes.begin()) &&
         std::equal(m_shape_poses.begin(),
                    m_shape_poses.end(),
                    other.m_shape_poses.begin(),
                    [](const Eigen::Isometry3d& t1, const Eigen::Isometry3d& t2) { return t1.isApprox(t2); });
}

const CollisionShapesConst& CollisionObjectWrapper::getCollisionGeometries() const { return m_shapes; }

const tesseract::common::VectorIsometry3d& CollisionObjectWrapper::getCollisionGeometriesTransforms() const
{
  return m_shape_poses;
}

void CollisionObjectWrapper::getAABB(btVector3& aabb_min, btVector3& aabb_max) const
{
  getCollisionShape()->getAabb(getWorldTransform(), aabb_min, aabb_max);
  const btScalar& d = getContactProcessingThreshold() / 2.0;
  btVector3 contactThreshold(d, d, d);
  aabb_min -= contactThreshold;
  aabb_max += contactThreshold;
}

std::shared_ptr<CollisionObjectWrapper> CollisionObjectWrapper::clone()
{
  auto clone_cow = std::make_shared<CollisionObjectWrapper>();
  clone_cow->m_link_id = m_link_id;
  clone_cow->m_type_id = m_type_id;
  clone_cow->m_shapes = m_shapes;
  clone_cow->m_shape_poses = m_shape_poses;
  clone_cow->m_data = m_data;
  clone_cow->setCollisionShape(getCollisionShape());
  clone_cow->setWorldTransform(getWorldTransform());
  clone_cow->setContactProcessingThreshold(getContactProcessingThreshold());
  clone_cow->m_collisionFilterGroup = m_collisionFilterGroup;
  clone_cow->m_collisionFilterMask = m_collisionFilterMask;
  clone_cow->m_enabled = m_enabled;
  clone_cow->setBroadphaseHandle(nullptr);
  return clone_cow;
}

void CollisionObjectWrapper::manage(const std::shared_ptr<BulletCollisionShape>& t) { m_data.push_back(t); }

void CollisionObjectWrapper::manageReserve(std::size_t s) { m_data.reserve(s); }

CastHullShape::CastHullShape(btConvexShape* shape, const btTransform& t01) : m_shape(shape), m_t01(t01)
{
  m_shapeType = CUSTOM_CONVEX_SHAPE_TYPE;
}

void CastHullShape::updateCastTransform(const btTransform& t01) { m_t01 = t01; }
btVector3 CastHullShape::localGetSupportingVertex(const btVector3& vec) const
{
  btVector3 sv0 = m_shape->localGetSupportingVertex(vec);
  btVector3 sv1 = m_t01 * m_shape->localGetSupportingVertex(vec * m_t01.getBasis());
  return (vec.dot(sv0) > vec.dot(sv1)) ? sv0 : sv1;
}

/// getAabb's default implementation is brute force, expected derived classes to implement a fast dedicated version
void CastHullShape::getAabb(const btTransform& t_w0, btVector3& aabbMin, btVector3& aabbMax) const
{
  m_shape->getAabb(t_w0, aabbMin, aabbMax);
  btVector3 min1, max1;
  m_shape->getAabb(t_w0 * m_t01, min1, max1);
  aabbMin.setMin(min1);
  aabbMax.setMax(max1);
}

const char* CastHullShape::getName() const { return "CastHull"; }
btVector3 CastHullShape::localGetSupportingVertexWithoutMargin(const btVector3& v) const
{
  return localGetSupportingVertex(v);
}

// LCOV_EXCL_START
// notice that the vectors should be unit length
void CastHullShape::batchedUnitVectorGetSupportingVertexWithoutMargin(const btVector3* /*vectors*/,
                                                                      btVector3* /*supportVerticesOut*/,
                                                                      int /*numVectors*/) const
{
  throw std::runtime_error("If you are seeing this error message then something in Bullet must have changed. Attach "
                           "a debugger and inspect the call stack to find the function in Bullet calling this "
                           "function, then review commit history to determine what change.");
}

void CastHullShape::getAabbSlow(const btTransform& /*t*/, btVector3& /*aabbMin*/, btVector3& /*aabbMax*/) const
{
  throw std::runtime_error("If you are seeing this error message then something in Bullet must have changed. Attach "
                           "a debugger and inspect the call stack to find the function in Bullet calling this "
                           "function, then review commit history to determine what change.");
}

void CastHullShape::setLocalScaling(const btVector3& /*scaling*/)
{
  throw std::runtime_error("If you are seeing this error message then something in Bullet must have changed. Attach "
                           "a debugger and inspect the call stack to find the function in Bullet calling this "
                           "function, then review commit history to determine what change.");
}

const btVector3& CastHullShape::getLocalScaling() const
{
  static btVector3 out(1, 1, 1);
  return out;
}

void CastHullShape::setMargin(btScalar /*margin*/) {}

btScalar CastHullShape::getMargin() const { return 0; }

int CastHullShape::getNumPreferredPenetrationDirections() const { return 0; }

void CastHullShape::getPreferredPenetrationDirection(int /*index*/, btVector3& /*penetrationVector*/) const
{
  throw std::runtime_error("If you are seeing this error message then something in Bullet must have changed. Attach "
                           "a debugger and inspect the call stack to find the function in Bullet calling this "
                           "function, then review commit history to determine what change.");
}

void CastHullShape::calculateLocalInertia(btScalar, btVector3&) const
{
  throw std::runtime_error("If you are seeing this error message then something in Bullet must have changed. Attach "
                           "a debugger and inspect the call stack to find the function in Bullet calling this "
                           "function, then review commit history to determine what change.");
}
// LCOV_EXCL_STOP

void GetAverageSupport(const btConvexShape* shape, const btVector3& localNormal, btScalar& outsupport, btVector3& outpt)
{
  btVector3 ptSum(0, 0, 0);
  btScalar ptCount = 0;
  btScalar maxSupport = -1000;

  const auto* pshape = dynamic_cast<const btPolyhedralConvexShape*>(shape);
  if (pshape != nullptr)
  {
    int nPts = pshape->getNumVertices();

    for (int i = 0; i < nPts; ++i)
    {
      btVector3 pt;
      pshape->getVertex(i, pt);

      btScalar sup = pt.dot(localNormal);
      if (sup > maxSupport + BULLET_EPSILON)
      {
        ptCount = 1;
        ptSum = pt;
        maxSupport = sup;
      }
      else if (sup < maxSupport - BULLET_EPSILON)
      {
      }
      else
      {
        ptCount += 1;
        ptSum += pt;
      }
    }
    outsupport = maxSupport;
    outpt = ptSum / ptCount;
  }
  else
  {
    // The margins are set to zero for most shapes, but for a sphere the margin is used so must use
    // localGetSupportingVertex instead of localGetSupportingVertexWithoutMargin.
    outpt = shape->localGetSupportingVertex(localNormal);  // NOLINT
    outsupport = localNormal.dot(outpt);
  }
}

bool GetSupportSegmentDirection(const btConvexShape* shape, const btVector3& localNormal, btVector3& outdir)
{
  const auto* pshape = dynamic_cast<const btPolyhedralConvexShape*>(shape);
  if (pshape != nullptr)
  {
    // The support set is spanned by the vertices whose support is within BULLET_EPSILON of the maximum
    const int nPts = pshape->getNumVertices();
    btVector3 pt;
    btScalar maxSupport = -std::numeric_limits<btScalar>::max();
    for (int i = 0; i < nPts; ++i)
    {
      pshape->getVertex(i, pt);
      maxSupport = btMax(maxSupport, pt.dot(localNormal));
    }

    // The support vertex furthest from the first one gives the direction, if the support set is a segment
    btVector3 first(0, 0, 0);
    btVector3 furthest(0, 0, 0);
    btScalar furthestDist2 = -1;
    for (int i = 0; i < nPts; ++i)
    {
      pshape->getVertex(i, pt);
      if (pt.dot(localNormal) < maxSupport - BULLET_EPSILON)
        continue;

      if (furthestDist2 < 0)
      {
        first = pt;
        furthestDist2 = 0;
      }
      else if ((pt - first).length2() > furthestDist2)
      {
        furthest = pt;
        furthestDist2 = (pt - first).length2();
      }
    }

    // A single vertex
    if (furthestDist2 < BULLET_LENGTH_TOLERANCE * BULLET_LENGTH_TOLERANCE)
      return false;

    outdir = (furthest - first).normalized();

    // A face: a support vertex lies off the line through the two
    for (int i = 0; i < nPts; ++i)
    {
      pshape->getVertex(i, pt);
      if (pt.dot(localNormal) < maxSupport - BULLET_EPSILON)
        continue;

      const btVector3 offset = pt - first;
      if ((offset - offset.dot(outdir) * outdir).length2() > BULLET_LENGTH_TOLERANCE * BULLET_LENGTH_TOLERANCE)
        return false;
    }
    return true;
  }

  // The side of a cylinder or a capsule is a segment along the axis. It is the support set when its two ends are
  // both support points: their supports differ by the side's length along the normal.
  int axis{ 0 };
  btScalar length{ 0 };
  if (shape->getShapeType() == CYLINDER_SHAPE_PROXYTYPE)
  {
    const auto* cylinder = static_cast<const btCylinderShape*>(shape);  // NOLINT
    axis = cylinder->getUpAxis();
    length = 2 * cylinder->getHalfExtentsWithMargin()[axis];
  }
  else if (shape->getShapeType() == CAPSULE_SHAPE_PROXYTYPE)
  {
    const auto* capsule = static_cast<const btCapsuleShape*>(shape);  // NOLINT
    axis = capsule->getUpAxis();
    length = 2 * capsule->getHalfHeight();
  }
  else
  {
    return false;
  }

  if (btFabs(localNormal[axis]) * length > BULLET_EPSILON)
    return false;

  outdir.setValue(0, 0, 0);
  outdir[axis] = 1;
  return true;
}

btTransform getLinkTransformFromCOW(const btCollisionObjectWrapper* cow)
{
  while (cow->m_parent != nullptr)
    cow = cow->m_parent;

  return cow->getWorldTransform();
}

int getLinkShapeIndexFromCOW(const btCollisionObjectWrapper* cow)
{
  assert(dynamic_cast<const CollisionObjectWrapper*>(cow->getCollisionObject()) != nullptr);  // NOLINT
  const auto* cd = static_cast<const CollisionObjectWrapper*>(cow->getCollisionObject());     // NOLINT
  if (cd->getCollisionGeometries().size() == 1)
    return 0;

  // A link with several shapes has a compound top level shape, which Bullet never reports a contact on directly
  assert(cow->m_parent != nullptr);
  while (cow->m_parent->m_parent != nullptr)
    cow = cow->m_parent;

  return cow->m_index;
}

bool needsCollisionCheck(const COW& cow1,
                         const COW& cow2,
                         const tesseract::common::LinkIdPair& pair,
                         const std::shared_ptr<const tesseract::common::ContactAllowedValidator>& validator,
                         bool verbose)
{
  return cow1.m_enabled && cow2.m_enabled && (cow2.m_collisionFilterGroup & cow1.m_collisionFilterMask) &&  // NOLINT
         (cow1.m_collisionFilterGroup & cow2.m_collisionFilterMask) &&                                      // NOLINT
         !isContactAllowed(pair, validator, verbose);
}

bool needsCollisionCheck(const COW& cow1,
                         const COW& cow2,
                         const std::shared_ptr<const tesseract::common::ContactAllowedValidator>& validator,
                         bool verbose)
{
  return cow1.m_enabled && cow2.m_enabled && (cow2.m_collisionFilterGroup & cow1.m_collisionFilterMask) &&  // NOLINT
         (cow1.m_collisionFilterGroup & cow2.m_collisionFilterMask) &&                                      // NOLINT
         !isContactAllowed(cow1.getLinkId(), cow2.getLinkId(), validator, verbose);
}

btScalar addDiscreteSingleResult(btManifoldPoint& cp,
                                 const btCollisionObjectWrapper* colObj0Wrap,
                                 const btCollisionObjectWrapper* colObj1Wrap,
                                 ContactTestData& collisions)
{
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject()) != nullptr);  // NOLINT
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject()) != nullptr);  // NOLINT
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject());    // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject());    // NOLINT

  TESSERACT_THREAD_LOCAL tesseract::common::LinkIdPair key;
  key.assign(cd0->getLinkId(), cd1->getLinkId());
  const auto it = collisions.res->find(key);
  bool found = (it != collisions.res->end() && !it->second.empty());

  //    size_t l = 0;
  //    if (found)
  //    {
  //      l = it->second.size();
  //      if (m_collisions.req->type == DistanceRequestType::LIMITED && l >= m_collisions.req->max_contacts_per_body)
  //          return 0;

  //    }

  btTransform tf0 = getLinkTransformFromCOW(colObj0Wrap);
  btTransform tf1 = getLinkTransformFromCOW(colObj1Wrap);
  btTransform tf0_inv = tf0.inverse();
  btTransform tf1_inv = tf1.inverse();

  ContactResult contact;
  contact.link_ids[0] = cd0->getLinkId();
  contact.link_ids[1] = cd1->getLinkId();

  contact.shape_id[0] = getLinkShapeIndexFromCOW(colObj0Wrap);
  contact.shape_id[1] = getLinkShapeIndexFromCOW(colObj1Wrap);

  contact.subshape_id[0] = colObj0Wrap->m_index;
  contact.subshape_id[1] = colObj1Wrap->m_index;
  contact.nearest_points[0] = convertBtToEigen(cp.m_positionWorldOnA);
  contact.nearest_points[1] = convertBtToEigen(cp.m_positionWorldOnB);
  contact.nearest_points_local[0] = convertBtToEigen(tf0_inv * cp.m_positionWorldOnA);
  contact.nearest_points_local[1] = convertBtToEigen(tf1_inv * cp.m_positionWorldOnB);
  contact.transform[0] = convertBtToEigen(tf0);
  contact.transform[1] = convertBtToEigen(tf1);
  contact.type_id[0] = cd0->getTypeID();
  contact.type_id[1] = cd1->getTypeID();
  contact.distance = static_cast<double>(cp.m_distance1);
  contact.normal = convertBtToEigen(-1 * cp.m_normalWorldOnB);

  const double security_margin = collisions.collision_margin_data.getCollisionMargin(key);

  if (processResult(collisions, contact, key, security_margin, found) == nullptr)
    return 0;

  return 1;
}

void calculateContinuousData(ContactResult* col,
                             const btCollisionObjectWrapper* cow,
                             const btVector3& pt_world,
                             const btVector3& normal_world,
                             const btTransform& link_tf_inv,
                             size_t link_index)
{
  // makeCastCollisionObject keeps a plane as is and checkSweepable refuses to sweep it: like a static link's shape,
  // it has no continuous data.
  if (cow->getCollisionShape()->getShapeType() == STATIC_PLANE_PROXYTYPE)
    return;

  assert(dynamic_cast<const CastHullShape*>(cow->getCollisionShape()) != nullptr);
  const auto* shape = static_cast<const CastHullShape*>(cow->getCollisionShape());
  assert(shape != nullptr);

  // Get the start and final location of the shape
  const btTransform& shape_tfWorld0 = cow->getWorldTransform();
  btTransform shape_tfWorld1 = cow->getWorldTransform() * shape->m_t01;

  // Given the shapes final location calculate the links transform at the final location
  // NOLINTNEXTLINE
  Eigen::Isometry3d s = col->transform[link_index].inverse() * convertBtToEigen(shape_tfWorld0);
  col->cc_transform[link_index] = convertBtToEigen(shape_tfWorld1) * s.inverse();

  // Get the normal in the local shapes coordinate system at start and final location
  btVector3 shape_normalLocal0 = normal_world * shape_tfWorld0.getBasis();
  btVector3 shape_normalLocal1 = normal_world * shape_tfWorld1.getBasis();

  // Calculate the contact point at the start location using the casted normal vector in thapes local coordinate system
  btVector3 shape_ptLocal0;
  btScalar shape_localsup0{ std::numeric_limits<btScalar>::max() };
  GetAverageSupport(shape->m_shape, shape_normalLocal0, shape_localsup0, shape_ptLocal0);
  btVector3 shape_ptWorld0 = shape_tfWorld0 * shape_ptLocal0;

  // Calculate the contact point at the final location using the casted normal vector in thapes local coordinate system
  btVector3 shape_ptLocal1;
  btScalar shape_localsup1{ std::numeric_limits<btScalar>::max() };
  GetAverageSupport(shape->m_shape, shape_normalLocal1, shape_localsup1, shape_ptLocal1);
  btVector3 shape_ptWorld1 = shape_tfWorld1 * shape_ptLocal1;

  btScalar shape_sup0 = normal_world.dot(shape_ptWorld0);
  btScalar shape_sup1 = normal_world.dot(shape_ptWorld1);

  // TODO: this section is potentially problematic. think hard about the math
  if (shape_sup0 - shape_sup1 > BULLET_SUPPORT_FUNC_TOLERANCE)
  {
    col->cc_time[link_index] = 0;
    col->cc_type[link_index] = ContinuousCollisionType::CCType_Time0;
  }
  else if (shape_sup1 - shape_sup0 > BULLET_SUPPORT_FUNC_TOLERANCE)
  {
    col->cc_time[link_index] = 1;
    col->cc_type[link_index] = ContinuousCollisionType::CCType_Time1;
  }
  else
  {
    // Given the contact point at the start and final location along with the casted contact point
    // the time between 0 and 1 can be calculated along the path between the start and final location contact occurs.
    btScalar l0c = (pt_world - shape_ptWorld0).length();
    btScalar l1c = (pt_world - shape_ptWorld1).length();

    col->nearest_points_local[link_index] =
        convertBtToEigen(link_tf_inv * (shape_tfWorld0 * ((shape_ptLocal0 + shape_ptLocal1) / 2.0)));
    col->cc_type[link_index] = ContinuousCollisionType::CCType_Between;

    // When the support set is a segment (an edge of a polyhedron, the side of a cylinder or a capsule) the casted
    // contact point is offset from the support point along that segment, so it does not lie on the path between
    // the two support points and the ratio of its distances to them is not the time. The time is then where the
    // contact point projects onto the path across the segment: pt = pt0 + time * path + an offset along the segment.
    btVector3 path_across = shape_ptWorld1 - shape_ptWorld0;
    btVector3 segment_dir(0, 0, 0);
    btVector3 segment_dirLocal;
    if (GetSupportSegmentDirection(shape->m_shape, shape_normalLocal0, segment_dirLocal))
      segment_dir += shape_tfWorld0.getBasis() * segment_dirLocal;
    if (GetSupportSegmentDirection(shape->m_shape, shape_normalLocal1, segment_dirLocal))
    {
      const btVector3 segment_dir1 = shape_tfWorld1.getBasis() * segment_dirLocal;
      segment_dir += (segment_dir.dot(segment_dir1) < 0) ? -segment_dir1 : segment_dir1;
    }
    const bool is_segment = !segment_dir.fuzzyZero();
    if (is_segment)
    {
      segment_dir.normalize();
      path_across -= path_across.dot(segment_dir) * segment_dir;
    }

    if (l0c + l1c < BULLET_LENGTH_TOLERANCE)
    {
      col->cc_time[link_index] = .5;
    }
    else if (is_segment && path_across.length() > BULLET_LENGTH_TOLERANCE)
    {
      // How far along the path the contact point is. At an end of the path, or beyond it, the contact is at the
      // start or final location: the supports differ by less than BULLET_SUPPORT_FUNC_TOLERANCE there.
      const btScalar path_length = path_across.length();
      const btScalar along = (pt_world - shape_ptWorld0).dot(path_across) / path_length;
      if (along < BULLET_LENGTH_TOLERANCE)
      {
        col->cc_time[link_index] = 0;
        col->cc_type[link_index] = ContinuousCollisionType::CCType_Time0;
      }
      else if (along > path_length - BULLET_LENGTH_TOLERANCE)
      {
        col->cc_time[link_index] = 1;
        col->cc_type[link_index] = ContinuousCollisionType::CCType_Time1;
      }
      else
      {
        col->cc_time[link_index] = static_cast<double>(along / path_length);
      }
    }
    else
    {
      col->cc_time[link_index] = static_cast<double>(l0c / (l0c + l1c));
    }
  }
}

btScalar addCastSingleResult(btManifoldPoint& cp,
                             const btCollisionObjectWrapper* colObj0Wrap,
                             const btCollisionObjectWrapper* colObj1Wrap,
                             ContactTestData& collisions)
{
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject()) != nullptr);  // NOLINT
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject()) != nullptr);  // NOLINT
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject());    // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject());    // NOLINT

  TESSERACT_THREAD_LOCAL tesseract::common::LinkIdPair key;
  key.assign(cd0->getLinkId(), cd1->getLinkId());

  const auto it = collisions.res->find(key);
  bool found = (it != collisions.res->end() && !it->second.empty());

  //    size_t l = 0;
  //    if (found)
  //    {
  //      l = it->second.size();
  //      if (m_collisions.req->type == DistanceRequestType::LIMITED && l >= m_collisions.req->max_contacts_per_body)
  //          return 0;
  //    }

  btTransform tf0 = getLinkTransformFromCOW(colObj0Wrap);
  btTransform tf1 = getLinkTransformFromCOW(colObj1Wrap);
  btTransform tf0_inv = tf0.inverse();
  btTransform tf1_inv = tf1.inverse();

  ContactResult contact;
  contact.link_ids[0] = cd0->getLinkId();
  contact.link_ids[1] = cd1->getLinkId();

  contact.shape_id[0] = getLinkShapeIndexFromCOW(colObj0Wrap);
  contact.shape_id[1] = getLinkShapeIndexFromCOW(colObj1Wrap);

  contact.subshape_id[0] = colObj0Wrap->m_index;
  contact.subshape_id[1] = colObj1Wrap->m_index;
  contact.nearest_points[0] = convertBtToEigen(cp.m_positionWorldOnA);
  contact.nearest_points[1] = convertBtToEigen(cp.m_positionWorldOnB);
  contact.nearest_points_local[0] = convertBtToEigen(tf0_inv * cp.m_positionWorldOnA);
  contact.nearest_points_local[1] = convertBtToEigen(tf1_inv * cp.m_positionWorldOnB);
  contact.transform[0] = convertBtToEigen(tf0);
  contact.transform[1] = convertBtToEigen(tf1);
  contact.type_id[0] = cd0->getTypeID();
  contact.type_id[1] = cd1->getTypeID();
  contact.distance = static_cast<double>(cp.m_distance1);
  contact.normal = convertBtToEigen(-1 * cp.m_normalWorldOnB);

  const double security_margin = collisions.collision_margin_data.getCollisionMargin(key);

  ContactResult* col = processResult(collisions, contact, key, security_margin, found);
  if (col == nullptr)
    return 0;

  if (cd0->m_collisionFilterGroup == btBroadphaseProxy::KinematicFilter &&
      cd1->m_collisionFilterGroup == btBroadphaseProxy::KinematicFilter)
  {
    calculateContinuousData(col, colObj0Wrap, cp.m_positionWorldOnA, -1 * cp.m_normalWorldOnB, tf0_inv, 0);
    calculateContinuousData(col, colObj1Wrap, cp.m_positionWorldOnB, cp.m_normalWorldOnB, tf1_inv, 1);
  }
  else
  {
    bool castShapeIsFirst = (cd0->m_collisionFilterGroup == btBroadphaseProxy::KinematicFilter);
    btVector3 normalWorldFromCast = -(castShapeIsFirst ? 1 : -1) * cp.m_normalWorldOnB;
    const btCollisionObjectWrapper* firstColObjWrap = (castShapeIsFirst ? colObj0Wrap : colObj1Wrap);
    const btTransform& first_tf_inv = (castShapeIsFirst ? tf0_inv : tf1_inv);
    const btVector3& ptOnCast = castShapeIsFirst ? cp.m_positionWorldOnA : cp.m_positionWorldOnB;

    if (castShapeIsFirst)
    {
      std::swap(col->nearest_points[0], col->nearest_points[1]);
      std::swap(col->nearest_points_local[0], col->nearest_points_local[1]);
      std::swap(col->transform[0], col->transform[1]);
      std::swap(col->link_ids[0], col->link_ids[1]);
      std::swap(col->type_id[0], col->type_id[1]);
      std::swap(col->shape_id[0], col->shape_id[1]);
      std::swap(col->subshape_id[0], col->subshape_id[1]);
      col->normal *= -1;
    }

    calculateContinuousData(col, firstColObjWrap, ptOnCast, normalWorldFromCast, first_tf_inv, 1);
  }

  return 1;
}

TesseractBridgedManifoldResult::TesseractBridgedManifoldResult(const btCollisionObjectWrapper* obj0Wrap,
                                                               const btCollisionObjectWrapper* obj1Wrap,
                                                               btCollisionWorld::ContactResultCallback& resultCallback)
  : btManifoldResult(obj0Wrap, obj1Wrap), m_resultCallback(resultCallback)
{
  m_closestPointDistanceThreshold = m_resultCallback.m_closestDistanceThreshold;
}

void TesseractBridgedManifoldResult::addContactPoint(const btVector3& normalOnBInWorld,
                                                     const btVector3& pointInWorld,
                                                     btScalar depth)
{
  if (depth > m_closestPointDistanceThreshold)
    return;

  bool isSwapped = m_manifoldPtr->getBody0() != m_body0Wrap->getCollisionObject();
  btVector3 pointA = pointInWorld + normalOnBInWorld * depth;
  btVector3 localA;
  btVector3 localB;
  if (isSwapped)
  {
    localA = m_body1Wrap->getCollisionObject()->getWorldTransform().invXform(pointA);
    localB = m_body0Wrap->getCollisionObject()->getWorldTransform().invXform(pointInWorld);
  }
  else
  {
    localA = m_body0Wrap->getCollisionObject()->getWorldTransform().invXform(pointA);
    localB = m_body1Wrap->getCollisionObject()->getWorldTransform().invXform(pointInWorld);
  }

  btManifoldPoint newPt(localA, localB, normalOnBInWorld, depth);
  newPt.m_positionWorldOnA = pointA;
  newPt.m_positionWorldOnB = pointInWorld;

  // BP mod, store contact triangles.
  if (isSwapped)
  {
    newPt.m_partId0 = m_partId1;
    newPt.m_partId1 = m_partId0;
    newPt.m_index0 = m_index1;
    newPt.m_index1 = m_index0;
  }
  else
  {
    newPt.m_partId0 = m_partId0;
    newPt.m_partId1 = m_partId1;
    newPt.m_index0 = m_index0;
    newPt.m_index1 = m_index1;
  }

  // experimental feature info, for per-triangle material etc.
  const btCollisionObjectWrapper* obj0Wrap = isSwapped ? m_body1Wrap : m_body0Wrap;
  const btCollisionObjectWrapper* obj1Wrap = isSwapped ? m_body0Wrap : m_body1Wrap;
  m_resultCallback.addSingleResult(
      newPt, obj0Wrap, newPt.m_partId0, newPt.m_index0, obj1Wrap, newPt.m_partId1, newPt.m_index1);
}

BroadphaseContactResultCallback::BroadphaseContactResultCallback(ContactTestData& collisions, bool verbose)
  : collisions_(collisions), verbose_(verbose)
{
}

bool BroadphaseContactResultCallback::needsCollision(const CollisionObjectWrapper* cow0,
                                                     const CollisionObjectWrapper* cow1) const
{
  return !collisions_.done && needsCollisionCheck(*cow0, *cow1, collisions_.validator, verbose_);
}

DiscreteBroadphaseContactResultCallback::DiscreteBroadphaseContactResultCallback(ContactTestData& collisions,
                                                                                 bool verbose)
  : BroadphaseContactResultCallback(collisions, verbose)
{
}

btScalar DiscreteBroadphaseContactResultCallback::addSingleResult(btManifoldPoint& cp,
                                                                  const btCollisionObjectWrapper* colObj0Wrap,
                                                                  int /*partId0*/,
                                                                  int /*index0*/,
                                                                  const btCollisionObjectWrapper* colObj1Wrap,
                                                                  int /*partId1*/,
                                                                  int /*index1*/)
{
  assert(!(cp.m_distance1 > static_cast<btScalar>(collisions_.collision_margin_data.getMaxCollisionMargin())));
  return addDiscreteSingleResult(cp, colObj0Wrap, colObj1Wrap, collisions_);
}

CastBroadphaseContactResultCallback::CastBroadphaseContactResultCallback(ContactTestData& collisions, bool verbose)
  : BroadphaseContactResultCallback(collisions, verbose)
{
}

btScalar CastBroadphaseContactResultCallback::addSingleResult(btManifoldPoint& cp,
                                                              const btCollisionObjectWrapper* colObj0Wrap,
                                                              int /*partId0*/,
                                                              int /*index0*/,
                                                              const btCollisionObjectWrapper* colObj1Wrap,
                                                              int /*partId1*/,
                                                              int /*index1*/)
{
#ifndef NDEBUG
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject()) != nullptr);  // NOLINT
  assert(dynamic_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject()) != nullptr);  // NOLINT
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject());    // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject());    // NOLINT
  assert(!(cp.m_distance1 > static_cast<btScalar>(collisions_.collision_margin_data.getCollisionMargin(
                                cd0->getLinkId(), cd1->getLinkId()))));
#endif

  return addCastSingleResult(cp, colObj0Wrap, colObj1Wrap, collisions_);
}

TesseractBroadphaseBridgedManifoldResult::TesseractBroadphaseBridgedManifoldResult(
    const btCollisionObjectWrapper* obj0Wrap,
    const btCollisionObjectWrapper* obj1Wrap,
    BroadphaseContactResultCallback& result_callback)
  : btManifoldResult(obj0Wrap, obj1Wrap), result_callback_(result_callback)
{
  assert(dynamic_cast<const CollisionObjectWrapper*>(m_body0Wrap->getCollisionObject()) != nullptr);  // NOLINT
  assert(dynamic_cast<const CollisionObjectWrapper*>(m_body1Wrap->getCollisionObject()) != nullptr);  // NOLINT
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(m_body0Wrap->getCollisionObject());    // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(m_body1Wrap->getCollisionObject());    // NOLINT
  m_closestPointDistanceThreshold =
      result_callback_.collisions_.collision_margin_data.getCollisionMargin(cd0->getLinkId(), cd1->getLinkId());
}

void TesseractBroadphaseBridgedManifoldResult::addContactPoint(const btVector3& normalOnBInWorld,
                                                               const btVector3& pointInWorld,
                                                               btScalar depth)
{
  if (result_callback_.collisions_.done || depth > m_closestPointDistanceThreshold)
    return;

  bool isSwapped = m_manifoldPtr->getBody0() != m_body0Wrap->getCollisionObject();
  btVector3 pointA = pointInWorld + normalOnBInWorld * depth;
  btVector3 localA;
  btVector3 localB;
  if (isSwapped)
  {
    localA = m_body1Wrap->getCollisionObject()->getWorldTransform().invXform(pointA);
    localB = m_body0Wrap->getCollisionObject()->getWorldTransform().invXform(pointInWorld);
  }
  else
  {
    localA = m_body0Wrap->getCollisionObject()->getWorldTransform().invXform(pointA);
    localB = m_body1Wrap->getCollisionObject()->getWorldTransform().invXform(pointInWorld);
  }

  btManifoldPoint newPt(localA, localB, normalOnBInWorld, depth);
  newPt.m_positionWorldOnA = pointA;
  newPt.m_positionWorldOnB = pointInWorld;

  // BP mod, store contact triangles.
  if (isSwapped)
  {
    newPt.m_partId0 = m_partId1;
    newPt.m_partId1 = m_partId0;
    newPt.m_index0 = m_index1;
    newPt.m_index1 = m_index0;
  }
  else
  {
    newPt.m_partId0 = m_partId0;
    newPt.m_partId1 = m_partId1;
    newPt.m_index0 = m_index0;
    newPt.m_index1 = m_index1;
  }

  // experimental feature info, for per-triangle material etc.
  const btCollisionObjectWrapper* obj0Wrap = isSwapped ? m_body1Wrap : m_body0Wrap;
  const btCollisionObjectWrapper* obj1Wrap = isSwapped ? m_body0Wrap : m_body1Wrap;
  result_callback_.addSingleResult(
      newPt, obj0Wrap, newPt.m_partId0, newPt.m_index0, obj1Wrap, newPt.m_partId1, newPt.m_index1);
}

TesseractCollisionPairCallback::TesseractCollisionPairCallback(const btDispatcherInfo& dispatchInfo,
                                                               btCollisionDispatcher* dispatcher,
                                                               BroadphaseContactResultCallback& results_callback)
  : dispatch_info_(dispatchInfo), dispatcher_(dispatcher), results_callback_(results_callback)
{
}

bool TesseractCollisionPairCallback::processOverlap(btBroadphasePair& pair)
{
  if (results_callback_.collisions_.done)
    return false;

  const auto* cow0 = static_cast<const CollisionObjectWrapper*>(pair.m_pProxy0->m_clientObject);
  const auto* cow1 = static_cast<const CollisionObjectWrapper*>(pair.m_pProxy1->m_clientObject);

  if (results_callback_.needsCollision(cow0, cow1))
  {
    btCollisionObjectWrapper obj0Wrap(nullptr, cow0->getCollisionShape(), cow0, cow0->getWorldTransform(), -1, -1);
    btCollisionObjectWrapper obj1Wrap(nullptr, cow1->getCollisionShape(), cow1, cow1->getWorldTransform(), -1, -1);

    // dispatcher will keep algorithms persistent in the collision pair
    if (pair.m_algorithm == nullptr)
    {
      pair.m_algorithm = dispatcher_->findAlgorithm(&obj0Wrap, &obj1Wrap, nullptr, BT_CLOSEST_POINT_ALGORITHMS);
    }

    if (pair.m_algorithm != nullptr)
    {
      // The TesseractBroadphaseBridgedManifoldResult constructor seeds m_closestPointDistanceThreshold from the
      // pair's collision margin via the result callback, so we must not redundantly look it up again here.
      TesseractBroadphaseBridgedManifoldResult contactPointResult(&obj0Wrap, &obj1Wrap, results_callback_);

      // discrete collision detection query
      pair.m_algorithm->processCollision(&obj0Wrap, &obj1Wrap, dispatch_info_, &contactPointResult);
    }
  }
  return false;
}

TesseractOverlapFilterCallback::TesseractOverlapFilterCallback(bool verbose) : verbose_(verbose) {}

bool TesseractOverlapFilterCallback::needBroadphaseCollision(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1) const
{
  // Note: We do not pass the allowed collision matrix because if it changes we do not know and this function only
  // gets called under certain cases and it could cause overlapping pairs to not be processed.
  return needsCollisionCheck(*(static_cast<CollisionObjectWrapper*>(proxy0->m_clientObject)),
                             *(static_cast<CollisionObjectWrapper*>(proxy1->m_clientObject)),
                             nullptr,
                             verbose_);
}

COW::Ptr createCollisionObject(const tesseract::common::LinkId& id,
                               const int& type_id,
                               const CollisionShapesConst& shapes,
                               const tesseract::common::VectorIsometry3d& shape_poses,
                               bool enabled)
{
  // dont add object that does not have geometry
  if (shapes.empty() || shape_poses.empty() || (shapes.size() != shape_poses.size()))
  {
    TESSERACT_LOG_DEBUG("ignoring link {}", id.name());
    return nullptr;
  }

  auto new_cow = std::make_shared<COW>(id, type_id, shapes, shape_poses);

  new_cow->m_enabled = enabled;
  new_cow->setContactProcessingThreshold(BULLET_DEFAULT_CONTACT_DISTANCE);

  TESSERACT_LOG_DEBUG("Created collision object for link {}", new_cow->getLinkId().name());
  return new_cow;
}

DiscreteCollisionCollector::DiscreteCollisionCollector(ContactTestData& collisions, COW::Ptr cow, bool verbose)
  : collisions_(collisions), cow_(std::move(cow)), verbose_(verbose)
{
  m_closestDistanceThreshold = cow_->getContactProcessingThreshold();
  m_collisionFilterGroup = cow_->m_collisionFilterGroup;
  m_collisionFilterMask = cow_->m_collisionFilterMask;
}

btScalar DiscreteCollisionCollector::addSingleResult(btManifoldPoint& cp,
                                                     const btCollisionObjectWrapper* colObj0Wrap,
                                                     int /*partId0*/,
                                                     int /*index0*/,
                                                     const btCollisionObjectWrapper* colObj1Wrap,
                                                     int /*partId1*/,
                                                     int /*index1*/)
{
#ifndef NDEBUG
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject());  // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject());  // NOLINT
  const double threshold = collisions_.collision_margin_data.getCollisionMargin(cd0->getLinkId(), cd1->getLinkId());
  assert(!(cp.m_distance1 > static_cast<btScalar>(threshold)));
#endif

  return addDiscreteSingleResult(cp, colObj0Wrap, colObj1Wrap, collisions_);
}

bool DiscreteCollisionCollector::needsCollision(btBroadphaseProxy* proxy0) const
{
  return !collisions_.done &&
         needsCollisionCheck(
             *cow_, *(static_cast<CollisionObjectWrapper*>(proxy0->m_clientObject)), collisions_.validator, verbose_);
}

CastCollisionCollector::CastCollisionCollector(ContactTestData& collisions, COW::Ptr cow, bool verbose)
  : collisions_(collisions), cow_(std::move(cow)), verbose_(verbose)
{
  m_closestDistanceThreshold = cow_->getContactProcessingThreshold();
  m_collisionFilterGroup = cow_->m_collisionFilterGroup;
  m_collisionFilterMask = cow_->m_collisionFilterMask;
}

btScalar CastCollisionCollector::addSingleResult(btManifoldPoint& cp,
                                                 const btCollisionObjectWrapper* colObj0Wrap,
                                                 int /*partId0*/,
                                                 int /*index0*/,
                                                 const btCollisionObjectWrapper* colObj1Wrap,
                                                 int /*partId1*/,
                                                 int /*index1*/)
{
#ifndef NDEBUG
  const auto* cd0 = static_cast<const CollisionObjectWrapper*>(colObj0Wrap->getCollisionObject());  // NOLINT
  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(colObj1Wrap->getCollisionObject());  // NOLINT
  const double threshold = collisions_.collision_margin_data.getCollisionMargin(cd0->getLinkId(), cd1->getLinkId());
  assert(!(cp.m_distance1 > static_cast<btScalar>(threshold)));
#endif

  return addCastSingleResult(cp, colObj0Wrap, colObj1Wrap, collisions_);
}

bool CastCollisionCollector::needsCollision(btBroadphaseProxy* proxy0) const
{
  return !collisions_.done &&
         needsCollisionCheck(
             *cow_, *(static_cast<CollisionObjectWrapper*>(proxy0->m_clientObject)), collisions_.validator, verbose_);
}

namespace
{
/**
 * @brief Create the cast version of a collision shape, recursing into compound shapes
 * @param shape The collision shape
 * @param collision_shape Takes ownership of every shape created below the returned top level shape
 * @return The cast version of the shape
 */
std::shared_ptr<btCollisionShape> makeCastCollisionShape(btCollisionShape* shape, BulletCollisionShape& collision_shape)
{
  if (btBroadphaseProxy::isConvex(shape->getShapeType()))
  {
    assert(dynamic_cast<btConvexShape*>(shape) != nullptr);
    auto* convex = static_cast<btConvexShape*>(shape);           // NOLINT
    assert(convex->getShapeType() != CUSTOM_CONVEX_SHAPE_TYPE);  // This checks if already a cast collision object

    btTransform tf;
    tf.setIdentity();
    auto cast_shape = std::make_shared<CastHullShape>(convex, tf);
    cast_shape->setMargin(BULLET_MARGIN);
    return cast_shape;
  }

  if (btBroadphaseProxy::isCompound(shape->getShapeType()))
  {
    assert(dynamic_cast<btCompoundShape*>(shape) != nullptr);
    auto* compound = static_cast<btCompoundShape*>(shape);  // NOLINT
    auto cast_compound =
        std::make_shared<btCompoundShape>(BULLET_COMPOUND_USE_DYNAMIC_AABB, compound->getNumChildShapes());

    // The children keep their order, so contact results report the same child indices as the discrete managers
    for (int i = 0; i < compound->getNumChildShapes(); ++i)
    {
      btCollisionShape* child = compound->getChildShape(i);
      if (child->getShapeType() == STATIC_PLANE_PROXYTYPE)
      {
        // A plane is kept as is: it collides while the link is static, and checkSweepable refuses to sweep the link
        cast_compound->addChildShape(compound->getChildTransform(i), child);
        continue;
      }

      std::shared_ptr<btCollisionShape> cast_child = makeCastCollisionShape(child, collision_shape);
      collision_shape.children.push_back(cast_child);
      cast_compound->addChildShape(compound->getChildTransform(i), cast_child.get());
    }

    cast_compound->setMargin(BULLET_MARGIN);  // margin: compound. seems to
                                              // have no effect when positive
                                              // but has an effect when
                                              // negative
    return cast_compound;
  }

  // LCOV_EXCL_START
  throw std::runtime_error("I can only collision check convex shapes and compound shapes made of convex shapes");
  // LCOV_EXCL_STOP
}

/**
 * @brief Set the motion of a cast collision shape from link pose tf1 to tf2, recursing into compound shapes
 * @param shape The cast collision shape
 * @param tf1 The link pose at the start of the motion
 * @param tf2 The link pose at the end of the motion
 * @param shape_tf The transform of the shape in the link frame
 */
void updateCastShapeTransforms(btCollisionShape* shape,
                               const btTransform& tf1,
                               const btTransform& tf2,
                               const btTransform& shape_tf)
{
  if (btBroadphaseProxy::isConvex(shape->getShapeType()))
  {
    assert(dynamic_cast<CastHullShape*>(shape) != nullptr);
    static_cast<CastHullShape*>(shape)->updateCastTransform((tf1 * shape_tf).inverseTimes(tf2 * shape_tf));
  }
  else if (btBroadphaseProxy::isCompound(shape->getShapeType()))
  {
    assert(dynamic_cast<btCompoundShape*>(shape) != nullptr);
    auto* compound = static_cast<btCompoundShape*>(shape);
    for (int i = 0; i < compound->getNumChildShapes(); ++i)
    {
      const btTransform child_tf = compound->getChildTransform(i);
      updateCastShapeTransforms(compound->getChildShape(i), tf1, tf2, shape_tf * child_tf);

      // The child's AABB changed with its motion, and for a compound child only after its own update above. This
      // refreshes the child's node in the dynamic AABB tree, which the compound collision algorithms use to cull
      // children. recalculateLocalAabb() below does not touch that tree.
      compound->updateChildTransform(i, child_tf, false);
    }
    compound->recalculateLocalAabb();
  }
  else
  {
    throw std::runtime_error("I can only continuous collision check convex shapes and compound shapes made of convex "
                             "shapes");
  }
}
}  // namespace

COW::Ptr makeCastCollisionObject(const COW::Ptr& cow)
{
  COW::Ptr new_cow = cow->clone();

  // A lone plane is kept as is, like a plane in a compound
  if (new_cow->getCollisionShape()->getShapeType() == STATIC_PLANE_PROXYTYPE)
    return new_cow;

  auto collision_shape = std::make_shared<BulletCollisionShape>();
  collision_shape->top_level = makeCastCollisionShape(new_cow->getCollisionShape(), *collision_shape);

  new_cow->manage(collision_shape);
  new_cow->setCollisionShape(collision_shape->top_level.get());
  new_cow->setWorldTransform(cow->getWorldTransform());

  return new_cow;
}

void updateCastShapeTransforms(btCollisionShape* shape, const btTransform& tf1, const btTransform& tf2)
{
  updateCastShapeTransforms(shape, tf1, tf2, btTransform::getIdentity());
}

void checkSweepable(const COW& cast_cow)
{
  const btCollisionShape* shape = cast_cow.getCollisionShape();
  bool has_plane = (shape->getShapeType() == STATIC_PLANE_PROXYTYPE);
  if (btBroadphaseProxy::isCompound(shape->getShapeType()))
  {
    const auto* compound = static_cast<const btCompoundShape*>(shape);
    for (int i = 0; i < compound->getNumChildShapes() && !has_plane; ++i)
      has_plane = (compound->getChildShape(i)->getShapeType() == STATIC_PLANE_PROXYTYPE);
  }

  if (has_plane)
    throw std::runtime_error("Link '" + cast_cow.getLinkId().name() +
                             "': Bullet cannot sweep a PLANE geometry; set the link's transform without a cast");
}

void updateBroadphaseAABB(const COW::Ptr& cow,
                          const std::unique_ptr<btBroadphaseInterface>& broadphase,
                          const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  // Calculate the aabb
  btVector3 aabb_min, aabb_max;
  cow->getAABB(aabb_min, aabb_max);

  // Update the broadphase aabb
  assert(cow->getBroadphaseHandle() != nullptr);
  broadphase->setAabb(cow->getBroadphaseHandle(), aabb_min, aabb_max, dispatcher.get());
}

void removeCollisionObjectFromBroadphase(const COW::Ptr& cow,
                                         const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                         const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  btBroadphaseProxy* bp = cow->getBroadphaseHandle();
  if (bp != nullptr)
  {
    // destroyProxy removes every cached pair naming this proxy, freeing their algorithms on the way
    broadphase->destroyProxy(bp, dispatcher.get());
    cow->setBroadphaseHandle(nullptr);
  }
}

namespace
{
/** @brief Remove every cached pair naming any proxy in the set, in one pass over the pair array */
struct RemoveProxySetCallback : public btOverlapCallback
{
  explicit RemoveProxySetCallback(const std::unordered_set<const btBroadphaseProxy*>& proxies) : proxies_(proxies) {}

  bool processOverlap(btBroadphasePair& pair) override
  {
    // Returning true makes processAllOverlappingPairs remove the pair, which frees its algorithm on the way.
    return proxies_.find(pair.m_pProxy0) != proxies_.end() || proxies_.find(pair.m_pProxy1) != proxies_.end();
  }

  const std::unordered_set<const btBroadphaseProxy*>&
      proxies_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
};

/** @brief Clean every cached pair naming any proxy in the set, in one pass over the pair array */
struct CleanProxySetCallback : public btOverlapCallback
{
  CleanProxySetCallback(const std::unordered_set<const btBroadphaseProxy*>& proxies,
                        btOverlappingPairCache* pair_cache,
                        btDispatcher* dispatcher)
    : proxies_(proxies), pair_cache_(pair_cache), dispatcher_(dispatcher)
  {
  }

  bool processOverlap(btBroadphasePair& pair) override
  {
    if (proxies_.find(pair.m_pProxy0) != proxies_.end() || proxies_.find(pair.m_pProxy1) != proxies_.end())
      pair_cache_->cleanOverlappingPair(pair, dispatcher_);

    // False: the pair stays in the cache, only its cached algorithm is dropped. This is a clean, not a remove.
    return false;
  }

  const std::unordered_set<const btBroadphaseProxy*>&
      proxies_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  btOverlappingPairCache* pair_cache_;
  btDispatcher* dispatcher_;
};

/** @brief Collect the broadphase proxies of @p cows, skipping any object that has no handle */
std::unordered_set<const btBroadphaseProxy*> collectProxies(const std::vector<COW::Ptr>& cows)
{
  std::unordered_set<const btBroadphaseProxy*> proxies;
  proxies.reserve(cows.size());
  for (const auto& cow : cows)
  {
    if (cow->getBroadphaseHandle() != nullptr)
      proxies.insert(cow->getBroadphaseHandle());
  }

  return proxies;
}
}  // namespace

void removeCollisionObjectsFromBroadphase(const std::vector<COW::Ptr>& cows,
                                          const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                          const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  const std::unordered_set<const btBroadphaseProxy*> proxies = collectProxies(cows);
  if (proxies.empty())
    return;

  // One pass over the pair array for the whole batch, instead of one per proxy inside destroyProxy.
  RemoveProxySetCallback callback(proxies);
  broadphase->getOverlappingPairCache()->processAllOverlappingPairs(&callback, dispatcher.get());

  for (const auto& cow : cows)
  {
    btBroadphaseProxy* bp = cow->getBroadphaseHandle();
    if (bp != nullptr)
    {
      // Its pairs are already gone, so destroyProxy's own sweep finds nothing to remove.
      broadphase->destroyProxy(bp, dispatcher.get());
      cow->setBroadphaseHandle(nullptr);
    }
  }
}

void cleanCollisionObjectsFromPairs(const std::vector<COW::Ptr>& cows,
                                    const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                    const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  const std::unordered_set<const btBroadphaseProxy*> proxies = collectProxies(cows);
  if (proxies.empty())
    return;

  btOverlappingPairCache* pair_cache = broadphase->getOverlappingPairCache();
  CleanProxySetCallback callback(proxies, pair_cache, dispatcher.get());
  pair_cache->processAllOverlappingPairs(&callback, dispatcher.get());
}

void addCollisionObjectToBroadphase(const COW::Ptr& cow,
                                    const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                    const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  btVector3 aabb_min, aabb_max;
  cow->getAABB(aabb_min, aabb_max);

  // Add the active collision object to the broadphase
  int type{ cow->getCollisionShape()->getShapeType() };
  cow->setBroadphaseHandle(broadphase->createProxy(
      aabb_min, aabb_max, type, cow.get(), cow->m_collisionFilterGroup, cow->m_collisionFilterMask, dispatcher.get()));
}

void updateCollisionObjectFilters(const std::unordered_set<tesseract::common::LinkId>& active,
                                  const COW::Ptr& cow,
                                  const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                  const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  updateCollisionObjectFilters(active, cow);

  // Need to clean the proxy from broadphase cache so BroadPhaseFilter gets called again.
  // The BroadPhaseFilter only gets called once, so if you change when two objects can be in collision, like filters
  // this must be called or contacts between shapes will be missed.
  broadphase->getOverlappingPairCache()->cleanProxyFromPairs(cow->getBroadphaseHandle(), dispatcher.get());
}

void refreshBroadphaseProxy(const COW::Ptr& cow,
                            const std::unique_ptr<btBroadphaseInterface>& broadphase,
                            const std::unique_ptr<btCollisionDispatcher>& dispatcher)
{
  if (cow->getBroadphaseHandle() != nullptr)
  {
    broadphase->destroyProxy(cow->getBroadphaseHandle(), dispatcher.get());

    btVector3 aabb_min, aabb_max;
    cow->getAABB(aabb_min, aabb_max);

    // Add the active collision object to the broadphase
    int type{ cow->getCollisionShape()->getShapeType() };
    cow->setBroadphaseHandle(broadphase->createProxy(aabb_min,
                                                     aabb_max,
                                                     type,
                                                     cow.get(),
                                                     cow->m_collisionFilterGroup,
                                                     cow->m_collisionFilterMask,
                                                     dispatcher.get()));
  }
}
}  // namespace tesseract::collision::bullet_internal
