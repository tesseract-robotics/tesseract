/**
 * @file fcl_utils.cpp
 * @brief Tesseract ROS FCL Utility Functions.
 *
 * @author Levi Armstrong
 * @date Dec 18, 2017
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
 *
 * @par License
 * Software License Agreement (BSD)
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <cassert>
#include <fcl/geometry/bvh/BVH_model-inl.h>
#include <fcl/geometry/shape/box-inl.h>
#include <fcl/geometry/shape/cylinder-inl.h>
#include <fcl/geometry/shape/convex-inl.h>
#include <fcl/geometry/shape/plane-inl.h>
#include <fcl/geometry/shape/sphere-inl.h>
#include <fcl/geometry/shape/cone-inl.h>
#include <fcl/geometry/shape/capsule-inl.h>
#include <fcl/geometry/octree/octree-inl.h>
#include <fcl/narrowphase/detail/convexity_based_algorithm/minkowski_diff-inl.h>
#include <memory>
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/common/logging.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/collision/fcl/fcl_collision_geometry_cache.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/collision/plane_contact.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field.h>
#include <utility>

namespace tesseract::collision::fcl_internal
{
CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Plane::ConstPtr& geom)
{
  return std::make_shared<fcl::Planed>(geom->getA(), geom->getB(), geom->getC(), geom->getD());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Box::ConstPtr& geom)
{
  return std::make_shared<fcl::Boxd>(geom->getX(), geom->getY(), geom->getZ());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Sphere::ConstPtr& geom)
{
  return std::make_shared<fcl::Sphered>(geom->getRadius());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Cylinder::ConstPtr& geom)
{
  return std::make_shared<fcl::Cylinderd>(geom->getRadius(), geom->getLength());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Cone::ConstPtr& geom)
{
  return std::make_shared<fcl::Coned>(geom->getRadius(), geom->getLength());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Capsule::ConstPtr& geom)
{
  return std::make_shared<fcl::Capsuled>(geom->getRadius(), geom->getLength());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::SignedDistanceField::ConstPtr& geom)
{
  if (!makeImplicitSDFShape(*geom, Eigen::Isometry3d::Identity()).isValid())
    throw std::invalid_argument("FCL signed distance field geometry is invalid");

  // FCL has no native SDF geometry. Register a conservative box solely for broadphase dispatch;
  // SDF pairs are intercepted below and evaluated by the backend-neutral implicit solver.
  const Eigen::Vector3d scaled_min = geom->getDomain().min().cwiseProduct(geom->getScale());
  const Eigen::Vector3d scaled_max = geom->getDomain().max().cwiseProduct(geom->getScale());
  const Eigen::Vector3d half_extents = scaled_min.cwiseAbs().cwiseMax(scaled_max.cwiseAbs());
  return std::make_shared<fcl::Boxd>(2.0 * half_extents.x(), 2.0 * half_extents.y(), 2.0 * half_extents.z());
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Mesh::ConstPtr& geom)
{
  int vertice_count = geom->getVertexCount();
  int triangle_count = geom->getFaceCount();
  const tesseract::common::VectorVector3d& vertices = *(geom->getVertices());
  const Eigen::VectorXi& triangles = *(geom->getFaces());

  auto g = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
  if (vertice_count > 0 && triangle_count > 0)
  {
    std::vector<fcl::Triangle> tri_indices(static_cast<size_t>(triangle_count));
    for (int i = 0; i < triangle_count; ++i)
    {
      assert(triangles[4L * i] == 3);
      tri_indices[static_cast<size_t>(i)] = fcl::Triangle(static_cast<size_t>(triangles[(4 * i) + 1]),
                                                          static_cast<size_t>(triangles[(4 * i) + 2]),
                                                          static_cast<size_t>(triangles[(4 * i) + 3]));
    }

    g->beginModel();
    g->addSubModel(vertices, tri_indices);
    g->endModel();

    return g;
  }

  TESSERACT_LOG_ERROR("The mesh is empty!");
  return nullptr;
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::ConvexMesh::ConstPtr& geom)
{
  int vertice_count = geom->getVertexCount();
  int face_count = geom->getFaceCount();

  if (vertice_count > 0 && face_count > 0)
  {
    auto faces = std::make_shared<const std::vector<int>>(geom->getFaces()->data(),
                                                          geom->getFaces()->data() + geom->getFaces()->size());
    return std::make_shared<fcl::Convexd>(geom->getVertices(), face_count, faces);
  }

  TESSERACT_LOG_ERROR("The mesh is empty!");
  return nullptr;
}

CollisionGeometryPtr createShapePrimitive(const tesseract::geometry::Octree::ConstPtr& geom)
{
  switch (geom->getSubType())
  {
    case tesseract::geometry::OctreeSubType::BOX:
    {
      return std::make_shared<fcl::OcTreed>(geom->getOctree());
    }
    default:
    {
      TESSERACT_LOG_ERROR("This fcl octree sub shape type ({}) is not supported for geometry octree",
                          static_cast<int>(geom->getSubType()));
      return nullptr;
    }
  }
}

CollisionGeometryPtr createShapePrimitiveHelper(const CollisionShapeConstPtr& geom)
{
  switch (geom->getType())
  {
    case tesseract::geometry::GeometryType::PLANE:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Plane>(geom));
    }
    case tesseract::geometry::GeometryType::BOX:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Box>(geom));
    }
    case tesseract::geometry::GeometryType::SPHERE:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Sphere>(geom));
    }
    case tesseract::geometry::GeometryType::CYLINDER:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Cylinder>(geom));
    }
    case tesseract::geometry::GeometryType::CONE:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Cone>(geom));
    }
    case tesseract::geometry::GeometryType::CAPSULE:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Capsule>(geom));
    }
    case tesseract::geometry::GeometryType::SIGNED_DISTANCE_FIELD:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::SignedDistanceField>(geom));
    }
    case tesseract::geometry::GeometryType::MESH:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Mesh>(geom));
    }
    case tesseract::geometry::GeometryType::CONVEX_MESH:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(geom));
    }
    case tesseract::geometry::GeometryType::OCTREE:
    {
      return createShapePrimitive(std::static_pointer_cast<const tesseract::geometry::Octree>(geom));
    }
    case tesseract::geometry::GeometryType::COMPOUND_MESH:
    {
      throw std::runtime_error("CompundMesh type should not be passed to this function!");
    }
    default:
    {
      TESSERACT_LOG_ERROR("This geometric shape type ({}) is not supported using fcl yet",
                          static_cast<int>(geom->getType()));
      return nullptr;
    }
  }
}

CollisionGeometryPtr createShapePrimitive(const CollisionShapeConstPtr& geom)
{
  CollisionGeometryPtr shape = FCLCollisionGeometryCache::get(geom);
  if (shape != nullptr)
    return shape;

  shape = createShapePrimitiveHelper(geom);
  FCLCollisionGeometryCache::insert(geom, shape);
  return shape;
}

bool needsCollisionCheck(const CollisionObjectWrapper* cd1,
                         const CollisionObjectWrapper* cd2,
                         const tesseract::common::LinkIdPair& pair,
                         const std::shared_ptr<const tesseract::common::ContactAllowedValidator>& validator)
{
  return cd1->m_enabled && cd2->m_enabled && (cd2->m_collisionFilterGroup & cd1->m_collisionFilterMask) &&  // NOLINT
         (cd1->m_collisionFilterGroup & cd2->m_collisionFilterMask) &&                                      // NOLINT
         !isContactAllowed(pair, validator);
}

namespace
{
bool isImplicitSDFPair(const CollisionObjectWrapper& cow1,
                       const fcl::CollisionObjectd* object1,
                       const CollisionObjectWrapper& cow2,
                       const fcl::CollisionObjectd* object2)
{
  const int shape_index1 = CollisionObjectWrapper::getShapeIndex(object1);
  const int shape_index2 = CollisionObjectWrapper::getShapeIndex(object2);
  const auto& geometry1 = cow1.getCollisionGeometries()[static_cast<std::size_t>(shape_index1)];
  const auto& geometry2 = cow2.getCollisionGeometries()[static_cast<std::size_t>(shape_index2)];
  return geometry1->getType() == tesseract::geometry::GeometryType::SIGNED_DISTANCE_FIELD ||
         geometry2->getType() == tesseract::geometry::GeometryType::SIGNED_DISTANCE_FIELD;
}

bool processImplicitSDFPair(const CollisionObjectWrapper& cow1,
                            const fcl::CollisionObjectd* object1,
                            const CollisionObjectWrapper& cow2,
                            const fcl::CollisionObjectd* object2,
                            const tesseract::common::LinkIdPair& link_pair,
                            ContactTestData& cdata)
{
  const int shape_index1 = CollisionObjectWrapper::getShapeIndex(object1);
  const int shape_index2 = CollisionObjectWrapper::getShapeIndex(object2);
  const auto& geometry1 = cow1.getCollisionGeometries()[static_cast<std::size_t>(shape_index1)];
  const auto& geometry2 = cow2.getCollisionGeometries()[static_cast<std::size_t>(shape_index2)];
  const Eigen::Isometry3d geometry_pose1 =
      cow1.getCollisionObjectsTransform() *
      cow1.getCollisionGeometriesTransforms()[static_cast<std::size_t>(shape_index1)];
  const Eigen::Isometry3d geometry_pose2 =
      cow2.getCollisionObjectsTransform() *
      cow2.getCollisionGeometriesTransforms()[static_cast<std::size_t>(shape_index2)];

  const double security_margin = cdata.collision_margin_data.getCollisionMargin(link_pair);

  ImplicitSDFCollisionConfig config;
  config.contact_margin = security_margin;
  config.max_contacts =
      (cdata.req.contact_limit > 0) ?
          static_cast<int>(std::min<std::int64_t>(cdata.req.contact_limit, std::numeric_limits<int>::max())) :
          4;
  if (cdata.req.type == ContactTestType::FIRST || cdata.req.type == ContactTestType::CLOSEST)
    config.max_contacts = 1;

  // A mesh, convex or not, is collided with the field by its faces; other shapes as implicit shapes.
  const auto is_mesh = [](const tesseract::geometry::Geometry& geometry) {
    return geometry.getType() == tesseract::geometry::GeometryType::CONVEX_MESH ||
           geometry.getType() == tesseract::geometry::GeometryType::MESH;
  };
  std::vector<ImplicitSDFContact> implicit_contacts;
  if (is_mesh(*geometry1) || is_mesh(*geometry2))
  {
    const bool mesh_first = is_mesh(*geometry1);
    const auto& field =
        static_cast<const tesseract::geometry::SignedDistanceField&>(mesh_first ? *geometry2 : *geometry1);
    const LazySDFTriangleTree& triangles = *(mesh_first ? cow1.getSDFTriangles(static_cast<std::size_t>(shape_index1)) :
                                                          cow2.getSDFTriangles(static_cast<std::size_t>(shape_index2)));
    config.stop_at_first_contact = (cdata.req.type == ContactTestType::FIRST);
    implicit_contacts = collideTrianglesSDF(triangles.get(),
                                            mesh_first ? geometry_pose1 : geometry_pose2,
                                            field,
                                            mesh_first ? geometry_pose2 : geometry_pose1,
                                            config);
    if (!mesh_first)
    {
      for (auto& contact : implicit_contacts)
      {
        contact.normal = -contact.normal;
        std::swap(contact.nearest_points[0], contact.nearest_points[1]);
      }
    }
  }
  else
  {
    const ImplicitSDFShape shape1 = makeImplicitSDFShape(*geometry1, geometry_pose1);
    const ImplicitSDFShape shape2 = makeImplicitSDFShape(*geometry2, geometry_pose2);
    if (!shape1.isValid() || !shape2.isValid())
      throw std::runtime_error("FCL signed distance field collision does not support geometry pair types " +
                               std::to_string(static_cast<int>(geometry1->getType())) + " and " +
                               std::to_string(static_cast<int>(geometry2->getType())));
    implicit_contacts = collideImplicitSDF(shape1, shape2, config);
  }
  if (implicit_contacts.empty())
    return false;

  const Eigen::Isometry3d& link_pose1 = cow1.getCollisionObjectsTransform();
  const Eigen::Isometry3d& link_pose2 = cow2.getCollisionObjectsTransform();
  const Eigen::Isometry3d link_pose1_inv = link_pose1.inverse();
  const Eigen::Isometry3d link_pose2_inv = link_pose2.inverse();

  for (const auto& implicit_contact : implicit_contacts)
  {
    ContactResult contact;
    contact.link_ids = { cow1.getLinkId(), cow2.getLinkId() };
    contact.shape_id = { shape_index1, shape_index2 };
    contact.subshape_id = { -1, -1 };
    contact.nearest_points = implicit_contact.nearest_points;
    contact.nearest_points_local = { link_pose1_inv * contact.nearest_points[0],
                                     link_pose2_inv * contact.nearest_points[1] };
    contact.transform = { link_pose1, link_pose2 };
    contact.type_id = { cow1.getTypeID(), cow2.getTypeID() };
    contact.distance = implicit_contact.distance;
    contact.normal = implicit_contact.normal;

    const auto existing = cdata.res->find(link_pair);
    const bool found = (existing != cdata.res->end() && !existing->second.empty());
    processResult(cdata, contact, link_pair, security_margin, found);
    if (cdata.done)
      break;
  }
  return cdata.done;
}

bool isPlane(const fcl::CollisionObjectd* object)
{
  return object->collisionGeometry()->getNodeType() == fcl::GEOM_PLANE;
}

/**
 * @brief The points of @p object maximizing and minimizing direction.dot(x), in world coordinates
 *
 * FCL's distance query hands a Plane to libccd's GJK, which has no support function for it and calls a null pointer;
 * a plane pair is answered from these extremes instead (computePlaneContact).
 */
std::pair<Eigen::Vector3d, Eigen::Vector3d> extremePoints(const fcl::CollisionObjectd& object,
                                                          const Eigen::Vector3d& direction,
                                                          const CollisionObjectWrapper& cow)
{
  const fcl::Transform3d& tf = object.getTransform();
  const Eigen::Vector3d local = tf.linear().transpose() * direction;
  const fcl::CollisionGeometryd& geometry = *object.collisionGeometry();

  Eigen::Vector3d highest = Eigen::Vector3d::Zero();
  Eigen::Vector3d lowest = Eigen::Vector3d::Zero();
  double high = -std::numeric_limits<double>::infinity();
  double low = std::numeric_limits<double>::infinity();
  const auto include = [&](const Eigen::Vector3d& point) {
    const double height = local.dot(point);
    if (height > high)
    {
      high = height;
      highest = point;
    }
    if (height < low)
    {
      low = height;
      lowest = point;
    }
  };

  switch (geometry.getNodeType())
  {
    case fcl::GEOM_BOX:
    case fcl::GEOM_SPHERE:
    case fcl::GEOM_CAPSULE:
    case fcl::GEOM_CONE:
    case fcl::GEOM_CYLINDER:
    case fcl::GEOM_CONVEX:
    {
      const auto& shape = static_cast<const fcl::ShapeBased&>(geometry);
      include(fcl::detail::getSupport<double>(&shape, local));
      include(fcl::detail::getSupport<double>(&shape, Eigen::Vector3d(-local)));
      break;
    }
    case fcl::BV_OBBRSS:
    {
      const auto& model = static_cast<const fcl::BVHModel<fcl::OBBRSSd>&>(geometry);
      for (int i = 0; i < model.num_vertices; ++i)
        include(model.vertices[i]);
      break;
    }
    case fcl::GEOM_OCTREE:
    {
      for (const auto& box : static_cast<const fcl::OcTreed&>(geometry).toBoxes())
      {
        const Eigen::Vector3d center(box[0], box[1], box[2]);
        const Eigen::Vector3d corner = (box[3] / 2.0) * local.unaryExpr([](double v) { return v < 0 ? -1.0 : 1.0; });
        include(center + corner);
        include(center - corner);
      }
      break;
    }
    default:
      throw std::runtime_error("Link '" + cow.getLinkId().name() + "': FCL cannot compute a distance to a plane from " +
                               "FCL node type " + std::to_string(static_cast<int>(geometry.getNodeType())));
  }

  return { tf * highest, tf * lowest };
}

/** @brief A pair with a plane, at a positive margin: the two-sided plane contact, reported like fcl::distance's */
bool processPlanePair(const CollisionObjectWrapper& cow1,
                      const fcl::CollisionObjectd* object1,
                      const CollisionObjectWrapper& cow2,
                      const fcl::CollisionObjectd* object2,
                      const tesseract::common::LinkIdPair& link_pair,
                      ContactTestData& cdata)
{
  if (isPlane(object1) && isPlane(object2))
    throw std::runtime_error("Links '" + cow1.getLinkId().name() + "' and '" + cow2.getLinkId().name() +
                             "': FCL cannot compute the distance between two planes");

  const bool plane_first = isPlane(object1);
  const fcl::CollisionObjectd& plane_object = plane_first ? *object1 : *object2;
  const fcl::CollisionObjectd& other_object = plane_first ? *object2 : *object1;
  const CollisionObjectWrapper& other_cow = plane_first ? cow2 : cow1;

  const auto& plane = static_cast<const fcl::Planed&>(*plane_object.collisionGeometry());
  const fcl::Transform3d& plane_tf = plane_object.getTransform();
  const Eigen::Vector3d normal = plane_tf.linear() * plane.n;
  const double offset = plane.d + normal.dot(plane_tf.translation());

  const auto [highest, lowest] = extremePoints(other_object, normal, other_cow);
  const PlaneContact plane_contact = computePlaneContact(normal, offset, highest, lowest);

  const double security_margin = cdata.collision_margin_data.getCollisionMargin(link_pair);
  if (plane_contact.distance > security_margin)
    return false;

  const Eigen::Isometry3d& tf1 = cow1.getCollisionObjectsTransform();
  const Eigen::Isometry3d& tf2 = cow2.getCollisionObjectsTransform();

  ContactResult contact;
  contact.link_ids = { cow1.getLinkId(), cow2.getLinkId() };
  contact.shape_id = { CollisionObjectWrapper::getShapeIndex(object1), CollisionObjectWrapper::getShapeIndex(object2) };
  contact.subshape_id = { -1, -1 };
  contact.nearest_points =
      plane_first ? std::array<Eigen::Vector3d, 2>{ plane_contact.point_on_plane, plane_contact.point_on_shape } :
                    std::array<Eigen::Vector3d, 2>{ plane_contact.point_on_shape, plane_contact.point_on_plane };
  contact.nearest_points_local = { tf1.inverse() * contact.nearest_points[0],
                                   tf2.inverse() * contact.nearest_points[1] };
  contact.transform = { tf1, tf2 };
  contact.type_id = { cow1.getTypeID(), cow2.getTypeID() };
  contact.distance = plane_contact.distance;
  // From link 0 toward link 1; computePlaneContact's normal points from the plane toward the shape.
  contact.normal = plane_first ? plane_contact.normal : Eigen::Vector3d(-plane_contact.normal);

  const auto it = cdata.res->find(link_pair);
  const bool found = (it != cdata.res->end() && !it->second.empty());
  processResult(cdata, contact, link_pair, security_margin, found);
  return cdata.done;
}
}  // namespace

void updateCollisionObjects(fcl::BroadPhaseCollisionManagerd& manager,
                            const std::vector<CollisionObjectRawPtr>& objects)
{
  if (std::any_of(objects.begin(), objects.end(), [](const CollisionObjectRawPtr& object) { return isPlane(object); }))
    manager.update();
  else
    manager.update(objects);
}

bool collisionCallback(fcl::CollisionObjectd* o1, fcl::CollisionObjectd* o2, void* data)
{
  auto* cdata = reinterpret_cast<ContactTestData*>(data);  // NOLINT

  if (cdata->done)
    return true;

  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(o1->getUserData());
  const auto* cd2 = static_cast<const CollisionObjectWrapper*>(o2->getUserData());

  TESSERACT_THREAD_LOCAL tesseract::common::LinkIdPair link_pair;
  link_pair.assign(cd1->getLinkId(), cd2->getLinkId());

  if (!needsCollisionCheck(cd1, cd2, link_pair, cdata->validator))
    return false;

  if (isImplicitSDFPair(*cd1, o1, *cd2, o2))
    return processImplicitSDFPair(*cd1, o1, *cd2, o2, link_pair, *cdata);

  std::size_t num_contacts = (cdata->req.contact_limit > 0) ? static_cast<std::size_t>(cdata->req.contact_limit) :
                                                              std::numeric_limits<std::size_t>::max();
  if (cdata->req.type == ContactTestType::FIRST)
    num_contacts = 1;

  fcl::CollisionResultd col_result;
  fcl::collide(o1, o2, fcl::CollisionRequestd(num_contacts, cdata->req.calculate_penetration, 1, false), col_result);

  if (!col_result.isCollision())
    return false;

  const Eigen::Isometry3d& tf1 = cd1->getCollisionObjectsTransform();
  const Eigen::Isometry3d& tf2 = cd2->getCollisionObjectsTransform();
  Eigen::Isometry3d tf1_inv = tf1.inverse();
  Eigen::Isometry3d tf2_inv = tf2.inverse();

  const double security_margin = cdata->collision_margin_data.getCollisionMargin(link_pair);

  for (size_t i = 0; i < col_result.numContacts(); ++i)
  {
    const fcl::Contactd& fcl_contact = col_result.getContact(i);
    ContactResult contact;
    contact.link_ids[0] = cd1->getLinkId();
    contact.link_ids[1] = cd2->getLinkId();
    contact.shape_id[0] = CollisionObjectWrapper::getShapeIndex(o1);
    contact.shape_id[1] = CollisionObjectWrapper::getShapeIndex(o2);
    contact.subshape_id[0] = static_cast<int>(fcl_contact.b1);
    contact.subshape_id[1] = static_cast<int>(fcl_contact.b2);
    contact.nearest_points[0] = fcl_contact.pos;
    contact.nearest_points[1] = fcl_contact.pos;
    contact.nearest_points_local[0] = tf1_inv * contact.nearest_points[0];
    contact.nearest_points_local[1] = tf2_inv * contact.nearest_points[1];
    contact.transform[0] = tf1;
    contact.transform[1] = tf2;
    contact.type_id[0] = cd1->getTypeID();
    contact.type_id[1] = cd2->getTypeID();
    contact.distance = -1.0 * fcl_contact.penetration_depth;
    contact.normal = fcl_contact.normal;

    const auto it = cdata->res->find(link_pair);
    bool found = (it != cdata->res->end() && !it->second.empty());

    processResult(*cdata, contact, link_pair, security_margin, found);
  }

  return cdata->done;
}

bool distanceCallback(fcl::CollisionObjectd* o1, fcl::CollisionObjectd* o2, void* data)
{
  auto* cdata = reinterpret_cast<ContactTestData*>(data);  // NOLINT

  if (cdata->done)
    return true;

  const auto* cd1 = static_cast<const CollisionObjectWrapper*>(o1->getUserData());
  const auto* cd2 = static_cast<const CollisionObjectWrapper*>(o2->getUserData());

  TESSERACT_THREAD_LOCAL tesseract::common::LinkIdPair link_pair;
  link_pair.assign(cd1->getLinkId(), cd2->getLinkId());

  if (!needsCollisionCheck(cd1, cd2, link_pair, cdata->validator))
    return false;

  if (isImplicitSDFPair(*cd1, o1, *cd2, o2))
    return processImplicitSDFPair(*cd1, o1, *cd2, o2, link_pair, *cdata);

  if (isPlane(o1) || isPlane(o2))
    return processPlanePair(*cd1, o1, *cd2, o2, link_pair, *cdata);

  fcl::DistanceResultd fcl_result;
  fcl::DistanceRequestd fcl_request(true, true);
  double d = fcl::distance(o1, o2, fcl_request, fcl_result);

  const double security_margin = cdata->collision_margin_data.getCollisionMargin(link_pair);
  if (d > security_margin)
    return false;

  const Eigen::Isometry3d& tf1 = cd1->getCollisionObjectsTransform();
  const Eigen::Isometry3d& tf2 = cd2->getCollisionObjectsTransform();
  Eigen::Isometry3d tf1_inv = tf1.inverse();
  Eigen::Isometry3d tf2_inv = tf2.inverse();

  ContactResult contact;
  contact.link_ids[0] = cd1->getLinkId();
  contact.link_ids[1] = cd2->getLinkId();
  contact.shape_id[0] = CollisionObjectWrapper::getShapeIndex(o1);
  contact.shape_id[1] = CollisionObjectWrapper::getShapeIndex(o2);
  contact.subshape_id[0] = static_cast<int>(fcl_result.b1);
  contact.subshape_id[1] = static_cast<int>(fcl_result.b2);
  contact.nearest_points[0] = fcl_result.nearest_points[0];
  contact.nearest_points[1] = fcl_result.nearest_points[1];
  contact.nearest_points_local[0] = tf1_inv * contact.nearest_points[0];
  contact.nearest_points_local[1] = tf2_inv * contact.nearest_points[1];
  contact.transform[0] = tf1;
  contact.transform[1] = tf2;
  contact.type_id[0] = cd1->getTypeID();
  contact.type_id[1] = cd2->getTypeID();
  contact.distance = fcl_result.min_distance;
  contact.normal =
      (std::copysign(1.0, fcl_result.min_distance) * (contact.nearest_points[1] - contact.nearest_points[0]))
          .normalized();

  // TODO: There is an issue with FCL need to track down
  assert(!std::isnan(contact.nearest_points[0](0)));

  const auto it = cdata->res->find(link_pair);
  bool found = (it != cdata->res->end() && !it->second.empty());

  processResult(*cdata, contact, link_pair, security_margin, found);

  return cdata->done;
}

CollisionObjectWrapper::CollisionObjectWrapper(tesseract::common::LinkId id,
                                               const int& type_id,
                                               CollisionShapesConst shapes,
                                               tesseract::common::VectorIsometry3d shape_poses)
  : link_id_(std::move(id)), type_id_(type_id), shapes_(std::move(shapes)), shape_poses_(std::move(shape_poses))
{
  assert(!shapes_.empty());                       // NOLINT
  assert(!shape_poses_.empty());                  // NOLINT
  assert(link_id_.isValid());                     // NOLINT
  assert(shapes_.size() == shape_poses_.size());  // NOLINT

  m_collisionFilterGroup = CollisionFilterGroups::KinematicFilter;
  m_collisionFilterMask = CollisionFilterGroups::StaticFilter | CollisionFilterGroups::KinematicFilter;

  collision_geometries_.reserve(shapes_.size());
  sdf_triangles_.reserve(shapes_.size());
  for (const auto& shape : shapes_)
  {
    const bool is_mesh = shape->getType() == tesseract::geometry::GeometryType::MESH ||
                         shape->getType() == tesseract::geometry::GeometryType::CONVEX_MESH;
    sdf_triangles_.push_back(
        is_mesh ? SDFTriangleTreeCache::get(std::static_pointer_cast<const tesseract::geometry::PolygonMesh>(shape)) :
                  nullptr);
  }
  collision_objects_.reserve(shapes_.size());
  collision_objects_raw_.reserve(shapes_.size());
  for (std::size_t i = 0; i < shapes_.size(); ++i)  // NOLINT
  {
    if (shapes_[i]->getType() == tesseract::geometry::GeometryType::COMPOUND_MESH)
    {
      const auto& meshes = std::static_pointer_cast<const tesseract::geometry::CompoundMesh>(shapes_[i])->getMeshes();
      for (const auto& mesh : meshes)
      {
        CollisionGeometryPtr subshape = createShapePrimitive(mesh);
        if (subshape != nullptr)
        {
          collision_geometries_.push_back(subshape);
          auto co = std::make_shared<FCLCollisionObjectWrapper>(subshape);
          co->setUserData(this);
          co->setShapeIndex(static_cast<int>(i));
          co->setTransform(shape_poses_[i]);
          co->updateAABB();
          collision_objects_.push_back(co);
          collision_objects_raw_.push_back(co.get());
        }
      }
    }
    else
    {
      CollisionGeometryPtr subshape = createShapePrimitive(shapes_[i]);
      if (subshape != nullptr)
      {
        collision_geometries_.push_back(subshape);
        auto co = std::make_shared<FCLCollisionObjectWrapper>(subshape);
        co->setUserData(this);
        co->setShapeIndex(static_cast<int>(i));
        co->setTransform(shape_poses_[i]);
        co->updateAABB();
        collision_objects_.push_back(co);
        collision_objects_raw_.push_back(co.get());
      }
    }
  }
}

int CollisionObjectWrapper::getShapeIndex(const fcl::CollisionObjectd* co)
{
  return static_cast<const FCLCollisionObjectWrapper*>(co)->getShapeIndex();
}

}  // namespace tesseract::collision::fcl_internal
