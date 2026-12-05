/**
 * @file bullet_utils.h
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
#ifndef TESSERACT_COLLISION_BULLET_UTILS_H
#define TESSERACT_COLLISION_BULLET_UTILS_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <BulletCollision/CollisionShapes/btCollisionShape.h>
#include <BulletCollision/CollisionDispatch/btManifoldResult.h>
#include <btBulletCollisionCommon.h>
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/logging.h>
#include <tesseract/collision/types.h>
#include <tesseract/collision/common.h>
#include <tesseract/collision/bullet/bullet_collision_shape_cache.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>

namespace tesseract::collision::bullet_internal
{
#define METERS

const btScalar BULLET_MARGIN = btScalar(0.0);
const btScalar BULLET_SUPPORT_FUNC_TOLERANCE = btScalar(0.01) METERS;
const btScalar BULLET_LENGTH_TOLERANCE = btScalar(0.001) METERS;
const btScalar BULLET_EPSILON = btScalar(1e-3);
const btScalar BULLET_DEFAULT_CONTACT_DISTANCE = btScalar(0.05);
const bool BULLET_COMPOUND_USE_DYNAMIC_AABB = true;

btVector3 convertEigenToBt(const Eigen::Vector3d& v);

Eigen::Vector3d convertBtToEigen(const btVector3& v);

btQuaternion convertEigenToBt(const Eigen::Quaterniond& q);

btMatrix3x3 convertEigenToBt(const Eigen::Matrix3d& r);

Eigen::Matrix3d convertBtToEigen(const btMatrix3x3& r);

btTransform convertEigenToBt(const Eigen::Isometry3d& t);

Eigen::Isometry3d convertBtToEigen(const btTransform& t);

/**
 * @brief This is a tesseract bullet collsion object.
 *
 * It is a wrapper around bullet's collision object which
 * contains specific information related to tesseract
 */
class CollisionObjectWrapper : public btCollisionObject
{
public:
  // LCOV_EXCL_START
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  // LCOV_EXCL_STOP

  using Ptr = std::shared_ptr<CollisionObjectWrapper>;
  using ConstPtr = std::shared_ptr<const CollisionObjectWrapper>;

  CollisionObjectWrapper() = default;
  CollisionObjectWrapper(tesseract::common::LinkId id,
                         const int& type_id,
                         CollisionShapesConst shapes,
                         tesseract::common::VectorIsometry3d shape_poses);

  short int m_collisionFilterGroup{ btBroadphaseProxy::KinematicFilter };
  short int m_collisionFilterMask{ btBroadphaseProxy::StaticFilter | btBroadphaseProxy::KinematicFilter };
  bool m_enabled{ true };

  /** @brief Get the collision object id */
  const tesseract::common::LinkId& getLinkId() const;
  /** @brief Get a user defined type */
  const int& getTypeID() const;
  /** \brief Check if two CollisionObjectWrapper objects point to the same source object */
  bool sameObject(const CollisionObjectWrapper& other) const;

  const CollisionShapesConst& getCollisionGeometries() const;

  const tesseract::common::VectorIsometry3d& getCollisionGeometriesTransforms() const;

  /**
   * @brief Get the collision object's axis aligned bounding box
   * This AABB is extended by half of the contact processing threshold, so the broadphase takes
   * the full contact processing threshold into account when testing for the overlap of two AABBs.
   * @param aabb_min The minimum point
   * @param aabb_max The maximum point
   */
  void getAABB(btVector3& aabb_min, btVector3& aabb_max) const;

  /**
   * @brief This clones the collision objects but not the collision shape wich is const.
   * @return Shared Pointer to the cloned collision object
   */
  std::shared_ptr<CollisionObjectWrapper> clone();

  void manage(const std::shared_ptr<BulletCollisionShape>& t);

  void manageReserve(std::size_t s);

protected:
  /** @brief The id of the collision object */
  tesseract::common::LinkId m_link_id;
  /** @brief A user defined type id */
  int m_type_id{ -1 };
  /* @brief The shapes that define the collision object */
  CollisionShapesConst m_shapes;
  /**< @brief The shapes poses information */
  tesseract::common::VectorIsometry3d m_shape_poses;
  /** @brief This manages the collision shape pointer so they get destroyed */
  std::vector<std::shared_ptr<BulletCollisionShape>> m_data;
};

using COW = CollisionObjectWrapper;
using Link2Cow = std::unordered_map<tesseract::common::LinkId, COW::Ptr>;
using Link2ConstCow = std::unordered_map<tesseract::common::LinkId, COW::ConstPtr>;

/**
 * @brief A convex mesh's hull that also keeps the mesh's triangles. Bullet's hull keeps only its
 * points, and the signed distance field check reads the faces.
 */
class TesseractConvexHullShape : public btConvexHullShape
{
public:
  explicit TesseractConvexHullShape(const std::shared_ptr<const tesseract::geometry::ConvexMesh>& mesh);

  /** @brief The mesh's triangles, in the shape's frame, as the signed distance field check searches them */
  std::shared_ptr<const LazySDFTriangleTree> triangles;
};

/** @brief This is a casted collision shape used for checking if an object is collision free between two transforms */
struct CastHullShape : public btConvexShape
{
public:
  btConvexShape* m_shape;
  btTransform m_t01;

  CastHullShape(btConvexShape* shape, const btTransform& t01);

  void updateCastTransform(const btTransform& t01);
  btVector3 localGetSupportingVertex(const btVector3& vec) const override;

  /// getAabb's default implementation is brute force, expected derived classes to implement a fast dedicated version
  void getAabb(const btTransform& t_w0, btVector3& aabbMin, btVector3& aabbMax) const override;

  const char* getName() const override;
  btVector3 localGetSupportingVertexWithoutMargin(const btVector3& v) const override;

  // LCOV_EXCL_START
  // notice that the vectors should be unit length
  void batchedUnitVectorGetSupportingVertexWithoutMargin(const btVector3* vectors,
                                                         btVector3* supportVerticesOut,
                                                         int numVectors) const override;

  void getAabbSlow(const btTransform& t, btVector3& aabbMin, btVector3& aabbMax) const override;

  void setLocalScaling(const btVector3& scaling) override;

  const btVector3& getLocalScaling() const override;

  void setMargin(btScalar margin) override;

  btScalar getMargin() const override;

  int getNumPreferredPenetrationDirections() const override;

  void getPreferredPenetrationDirection(int index, btVector3& penetrationVector) const override;

  void calculateLocalInertia(btScalar, btVector3&) const override;
  // LCOV_EXCL_STOP
};

void GetAverageSupport(const btConvexShape* shape,
                       const btVector3& localNormal,
                       btScalar& outsupport,
                       btVector3& outpt);

/**
 * @brief Get the direction of a shape's support set when that set is a segment
 * @details The support set is a segment for a normal perpendicular to an edge of a polyhedron, or to the axis of a
 * cylinder or a capsule. A cone's side is not covered.
 * @param shape The convex shape
 * @param localNormal The unit normal in the shape's coordinate system
 * @param outdir The unit direction of the segment in the shape's coordinate system, set when true is returned
 * @return True if the support set is a segment, false if it is a point or a face
 */
bool GetSupportSegmentDirection(const btConvexShape* shape, const btVector3& localNormal, btVector3& outdir);

/**
 * @brief Walk the wrapper parent chain to the root and return its world transform, which is the link's transform
 * @details Bullet wraps each child of a compound shape in a wrapper whose parent is the compound's wrapper and whose
 * world transform is the parent's world transform times the child transform. The root wrapper holds the link's
 * collision object at the link's world transform. Shapes nest to any depth (e.g. a CompoundMesh of Mesh parts with a
 * pose on a link nests three compounds deep), so the whole chain is walked.
 * @param cow Bullet collision object wrapper.
 * @return Transform of link in world coordinates
 */
btTransform getLinkTransformFromCOW(const btCollisionObjectWrapper* cow);

/**
 * @brief Get the index of the link shape a contact wrapper belongs to, among the link's shapes added to its compound
 * @details A link with one geometry reports 0. Otherwise the link's top level shape is a compound, and the index is
 * the child index, in that compound, of the wrapper directly below the root, however deep the contact wrapper is
 * nested. A geometry without a Bullet shape is refused when the link is added, so the compound holds every geometry of
 * the link and the child index is the index in getCollisionGeometries().
 * @param cow Bullet collision object wrapper of the contacting (leaf) shape
 * @return Index of the contacting shape in the link's collision geometries
 */
int getLinkShapeIndexFromCOW(const btCollisionObjectWrapper* cow);

/**
 * @brief This is used to check if a collision check is required between the provided two collision objects
 * @param cow1 The first collision object
 * @param cow2 The second collision object
 * @param pair The link id pair of the two collision objects
 * @param validator  The contact allowed validator
 * @param verbose Indicate if verbose information should be printed to the terminal
 * @return True if the two collision objects should be checked for collision, otherwise false
 */
bool needsCollisionCheck(const COW& cow1,
                         const COW& cow2,
                         const tesseract::common::LinkIdPair& pair,
                         const std::shared_ptr<const tesseract::common::ContactAllowedValidator>& validator,
                         bool verbose = false);

/**
 * @brief This is used to check if a collision check is required between the provided two collision objects
 * (convenience overload; resolves the link id pair only when a validator decision requires it).
 * @param cow1 The first collision object
 * @param cow2 The second collision object
 * @param validator  The contact allowed validator
 * @param verbose Indicate if verbose information should be printed to the terminal
 * @return True if the two collision objects should be checked for collision, otherwise false
 */
bool needsCollisionCheck(const COW& cow1,
                         const COW& cow2,
                         const std::shared_ptr<const tesseract::common::ContactAllowedValidator>& validator,
                         bool verbose = false);

/**
 * @brief Calculate the continuous contact data for casted collision shape
 * @param col Contact results
 * @param cow Bullet Collision Object Wrapper
 * @param pt_world Casted contact point in world coordinates
 * @param normal_world Casted normal to move shape out of collision in world coordinates
 * @param link_tf_inv The links world transform inverse
 * @param link_index The link index in teh ContactResults the shape is associated with
 */
void calculateContinuousData(ContactResult* col,
                             const btCollisionObjectWrapper* cow,
                             const btVector3& pt_world,
                             const btVector3& normal_world,
                             const btTransform& link_tf_inv,
                             size_t link_index);

/** @brief This is copied directly out of BulletWorld */
struct TesseractBridgedManifoldResult : public btManifoldResult
{
  // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
  btCollisionWorld::ContactResultCallback& m_resultCallback;

  TesseractBridgedManifoldResult(const btCollisionObjectWrapper* obj0Wrap,
                                 const btCollisionObjectWrapper* obj1Wrap,
                                 btCollisionWorld::ContactResultCallback& resultCallback);

  void addContactPoint(const btVector3& normalOnBInWorld, const btVector3& pointInWorld, btScalar depth) override;
};

/** @brief The BroadphaseContactResultCallback is used to report contact points */
struct BroadphaseContactResultCallback
{
  ContactTestData& collisions_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  bool verbose_;

  BroadphaseContactResultCallback(ContactTestData& collisions, bool verbose = false);

  virtual ~BroadphaseContactResultCallback() = default;
  BroadphaseContactResultCallback(const BroadphaseContactResultCallback&) = default;
  BroadphaseContactResultCallback& operator=(const BroadphaseContactResultCallback&) = delete;
  BroadphaseContactResultCallback(BroadphaseContactResultCallback&&) = default;
  BroadphaseContactResultCallback& operator=(BroadphaseContactResultCallback&&) = delete;

  virtual bool needsCollision(const CollisionObjectWrapper* cow0, const CollisionObjectWrapper* cow1) const;

  virtual btScalar addSingleResult(btManifoldPoint& cp,
                                   const btCollisionObjectWrapper* colObj0Wrap,
                                   int partId0,
                                   int index0,
                                   const btCollisionObjectWrapper* colObj1Wrap,
                                   int partId1,
                                   int index1) = 0;
};

struct DiscreteBroadphaseContactResultCallback : public BroadphaseContactResultCallback
{
  DiscreteBroadphaseContactResultCallback(ContactTestData& collisions, bool verbose = false);

  btScalar addSingleResult(btManifoldPoint& cp,
                           const btCollisionObjectWrapper* colObj0Wrap,
                           int partId0,
                           int index0,
                           const btCollisionObjectWrapper* colObj1Wrap,
                           int partId1,
                           int index1) override;
};

struct CastBroadphaseContactResultCallback : public BroadphaseContactResultCallback
{
  CastBroadphaseContactResultCallback(ContactTestData& collisions, bool verbose = false);

  btScalar addSingleResult(btManifoldPoint& cp,
                           const btCollisionObjectWrapper* colObj0Wrap,
                           int partId0,
                           int index0,
                           const btCollisionObjectWrapper* colObj1Wrap,
                           int partId1,
                           int index1) override;
};

struct TesseractBroadphaseBridgedManifoldResult : public btManifoldResult
{
  BroadphaseContactResultCallback& result_callback_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)

  TesseractBroadphaseBridgedManifoldResult(const btCollisionObjectWrapper* obj0Wrap,
                                           const btCollisionObjectWrapper* obj1Wrap,
                                           BroadphaseContactResultCallback& result_callback);

  void addContactPoint(const btVector3& normalOnBInWorld, const btVector3& pointInWorld, btScalar depth) override;
};

/**
 * @brief A callback function that is called as part of the broadphase collision checking.
 *
 * If the AABB of two collision objects are overlapping the processOverlap method is called
 * and they are checked for collision/distance and the results are stored in collision_.
 */
class TesseractCollisionPairCallback : public btOverlapCallback
{
  const btDispatcherInfo& dispatch_info_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  btCollisionDispatcher* dispatcher_;
  BroadphaseContactResultCallback& results_callback_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)

public:
  TesseractCollisionPairCallback(const btDispatcherInfo& dispatchInfo,
                                 btCollisionDispatcher* dispatcher,
                                 BroadphaseContactResultCallback& results_callback);

  ~TesseractCollisionPairCallback() override = default;
  TesseractCollisionPairCallback(const TesseractCollisionPairCallback&) = default;
  TesseractCollisionPairCallback& operator=(const TesseractCollisionPairCallback&) = delete;
  TesseractCollisionPairCallback(TesseractCollisionPairCallback&&) = default;
  TesseractCollisionPairCallback& operator=(TesseractCollisionPairCallback&&) = delete;

  bool processOverlap(btBroadphasePair& pair) override;
};

/** @brief This class is used to filter broadphase */
class TesseractOverlapFilterCallback : public btOverlapFilterCallback
{
public:
  TesseractOverlapFilterCallback(bool verbose = false);

  bool needBroadphaseCollision(btBroadphaseProxy* proxy0, btBroadphaseProxy* proxy1) const override;

private:
  bool verbose_{ false };
};

/**
 * @brief Create a bullet collision shape from tesseract collision shape
 * @param geom Tesseract collision shape
 * @return Bullet collision shape.
 */
std::shared_ptr<BulletCollisionShape> createShapePrimitive(const CollisionShapeConstPtr& geom);

/**
 * @brief Update a collision objects filters
 * @param active Set of active collision object ids
 * @param cow The collision object to update.
 */
void updateCollisionObjectFilters(const std::unordered_set<tesseract::common::LinkId>& active, const COW::Ptr& cow);

COW::Ptr createCollisionObject(const tesseract::common::LinkId& id,
                               const int& type_id,
                               const CollisionShapesConst& shapes,
                               const tesseract::common::VectorIsometry3d& shape_poses,
                               bool enabled = true);

struct DiscreteCollisionCollector : public btCollisionWorld::ContactResultCallback
{
  ContactTestData& collisions_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  const COW::Ptr cow_;           // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  bool verbose_;

  DiscreteCollisionCollector(ContactTestData& collisions, COW::Ptr cow, bool verbose = false);

  btScalar addSingleResult(btManifoldPoint& cp,
                           const btCollisionObjectWrapper* colObj0Wrap,
                           int partId0,
                           int index0,
                           const btCollisionObjectWrapper* colObj1Wrap,
                           int partId1,
                           int index1) override;

  bool needsCollision(btBroadphaseProxy* proxy0) const override;
};

struct CastCollisionCollector : public btCollisionWorld::ContactResultCallback
{
  ContactTestData& collisions_;  // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  const COW::Ptr cow_;           // NOLINT(cppcoreguidelines-avoid-const-or-ref-data-members)
  bool verbose_;

  CastCollisionCollector(ContactTestData& collisions, COW::Ptr cow, bool verbose = false);

  btScalar addSingleResult(btManifoldPoint& cp,
                           const btCollisionObjectWrapper* colObj0Wrap,
                           int partId0,
                           int index0,
                           const btCollisionObjectWrapper* colObj1Wrap,
                           int partId1,
                           int index1) override;

  bool needsCollision(btBroadphaseProxy* proxy0) const override;
};

/**
 * @brief Create the cast version of a collision object
 * @details Every convex shape is wrapped in a CastHullShape. Compound shapes are rebuilt with the same children, in the
 * same order and with the same child transforms, at any depth of nesting. A plane has no swept hull and is kept as is,
 * so it collides while its link is static (see checkSweepable).
 * @param cow The collision object
 * @return The cast collision object
 */
COW::Ptr makeCastCollisionObject(const COW::Ptr& cow);

/**
 * @brief Set the motion of a cast collision shape, built by makeCastCollisionObject, from link pose tf1 to tf2
 * @details Each CastHullShape is swept by its full transform in the link frame, the product of the child transforms
 * of every compound above it. The AABB of every compound, at every depth, is refreshed for the swept children: both
 * its local AABB and the node of each child in its dynamic AABB tree, which is used to cull children.
 * @param shape The cast collision shape of the link
 * @param tf1 The link pose at the start of the motion
 * @param tf2 The link pose at the end of the motion
 */
void updateCastShapeTransforms(btCollisionShape* shape, const btTransform& tf1, const btTransform& tf2);

/**
 * @brief Throw, naming the link, if a cast collision object holds a shape that cannot be swept
 *
 * makeCastCollisionObject keeps a plane as is, so a static plane collides with swept shapes; a plane has no
 * swept hull, so sweeping its link is refused before any transform changes.
 * @param cast_cow The cast collision object about to be swept
 */
void checkSweepable(const COW& cast_cow);

/**
 * @brief Update the Broadphase AABB for the input collision object
 * @param cow The collision objects
 * @param broadphase The bullet broadphase interface
 * @param dispatcher The bullet collision dispatcher
 */
void updateBroadphaseAABB(const COW::Ptr& cow,
                          const std::unique_ptr<btBroadphaseInterface>& broadphase,
                          const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Remove the collision object from broadphase
 * @param cow The collision objects
 * @param broadphase The bullet broadphase interface
 * @param dispatcher The bullet collision dispatcher
 */
void removeCollisionObjectFromBroadphase(const COW::Ptr& cow,
                                         const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                         const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Remove a batch of collision objects from broadphase, clearing their cached pairs in one pass
 *
 * Observably equivalent to calling removeCollisionObjectFromBroadphase once per entry. The pair array is swept once
 * for the whole batch; destroyProxy still runs its own sweep per proxy, but finds nothing left to remove.
 *
 * @param cows The collision objects
 * @param broadphase The bullet broadphase interface
 * @param dispatcher The bullet collision dispatcher
 */
void removeCollisionObjectsFromBroadphase(const std::vector<COW::Ptr>& cows,
                                          const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                          const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Add the collision object to broadphase
 * @param cow The collision objects
 * @param broadphase The bullet broadphase interface
 * @param dispatcher The bullet collision dispatcher
 */
void addCollisionObjectToBroadphase(const COW::Ptr& cow,
                                    const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                    const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Update a collision objects filters for broadphase
 * @param active Set of active collision object LinkIds
 * @param cow The collision object to update.
 * @param broadphase The broadphase to update.
 * @param dispatcher The dispatcher.
 */
void updateCollisionObjectFilters(const std::unordered_set<tesseract::common::LinkId>& active,
                                  const COW::Ptr& cow,
                                  const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                  const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Drop the cached algorithm from every pair naming any of the given collision objects, in one pass
 *
 * Unlike removeCollisionObjectsFromBroadphase, the pairs themselves stay in the cache: only their cached algorithm
 * is dropped, so BroadPhaseFilter is consulted again for each on the next overlap test. Use after changing a
 * property, such as enabled state, that BroadPhaseFilter depends on.
 *
 * @param cows The collision objects whose pairs should be cleaned
 * @param broadphase The bullet broadphase interface
 * @param dispatcher The bullet collision dispatcher
 */
void cleanCollisionObjectsFromPairs(const std::vector<COW::Ptr>& cows,
                                    const std::unique_ptr<btBroadphaseInterface>& broadphase,
                                    const std::unique_ptr<btCollisionDispatcher>& dispatcher);

/**
 * @brief Refresh the broadphase data structure
 * @details When change certain properties of a collision object the broadphase is not aware so this function can be
 * called to trigger an update. For example, when changing active links this changes internal flags which may require
 * moving a collision object from the static BVH to the dynamic BVH so this function must be called.
 * @param cow The collision object to update.
 * @param broadphase The broadphase to update.
 * @param dispatcher The dispatcher.
 */
void refreshBroadphaseProxy(const COW::Ptr& cow,
                            const std::unique_ptr<btBroadphaseInterface>& broadphase,
                            const std::unique_ptr<btCollisionDispatcher>& dispatcher);
}  // namespace tesseract::collision::bullet_internal
#endif  // TESSERACT_COLLISION_BULLET_UTILS_H
