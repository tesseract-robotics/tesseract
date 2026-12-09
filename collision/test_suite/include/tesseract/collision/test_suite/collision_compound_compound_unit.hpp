#ifndef TESSERACT_COLLISION_COLLISION_COMPOUND_COMPOUND_UNIT_HPP
#define TESSERACT_COLLISION_COLLISION_COMPOUND_COMPOUND_UNIT_HPP

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <octomap/octomap.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/common/resource_locator.h>

#include <array>
#include <cmath>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tesseract::collision::test_suite
{
namespace detail
{
template <class T>
inline void addCollisionObjects(T& checker)
{
  /////////////////////////////////////////////////////////////////
  // Add Octomap
  /////////////////////////////////////////////////////////////////
  tesseract::common::GeneralResourceLocator locator;
  std::string path = locator.locateResource("package://tesseract/support/meshes/box_2m.bt")->getFilePath();
  auto ot = std::make_shared<octomap::OcTree>(path);
  CollisionShapePtr dense_octomap =
      std::make_shared<tesseract::geometry::Octree>(ot, tesseract::geometry::OctreeSubType::BOX);
  Eigen::Isometry3d octomap_pose;
  octomap_pose.setIdentity();
  octomap_pose.translation() = Eigen::Vector3d(1.1, 0, 0);

  CollisionShapesConst obj1_shapes;
  tesseract::common::VectorIsometry3d obj1_poses;
  obj1_shapes.push_back(dense_octomap);
  obj1_poses.push_back(octomap_pose);

  checker.addCollisionObject("octomap1_link", 0, obj1_shapes, obj1_poses);

  /////////////////////////////////////////////////////////////////
  // Add second octomap
  /////////////////////////////////////////////////////////////////
  auto ot_b = std::make_shared<octomap::OcTree>(path);
  CollisionShapePtr dense_octomap_b =
      std::make_shared<tesseract::geometry::Octree>(ot_b, tesseract::geometry::OctreeSubType::BOX);
  Eigen::Isometry3d octomap_pose_b;
  octomap_pose_b.setIdentity();
  octomap_pose_b.translation() = Eigen::Vector3d(-1.1, 0, 0);

  CollisionShapesConst obj2_shapes;
  tesseract::common::VectorIsometry3d obj2_poses;
  obj2_shapes.push_back(dense_octomap_b);
  obj2_poses.push_back(octomap_pose_b);

  checker.addCollisionObject("octomap2_link", 0, obj2_shapes, obj2_poses);

  EXPECT_TRUE(checker.getCollisionObjects().size() == 2);
  const auto& co = checker.getCollisionObjects();
  for (std::size_t i = 0; i < co.size(); ++i)
  {
    EXPECT_TRUE(checker.getCollisionObjectGeometries(co[i]).size() == 1);
    EXPECT_TRUE(checker.getCollisionObjectGeometriesTransforms(co[i]).size() == 1);
    const auto& cgt = checker.getCollisionObjectGeometriesTransforms(co[i]);
    if (i == 0)
    {
      EXPECT_TRUE(cgt[0].isApprox(octomap_pose, 1e-5));
    }
    else
    {
      EXPECT_TRUE(cgt[0].isApprox(octomap_pose_b, 1e-5));
    }
  }
}

inline void runTestCompound(DiscreteContactManager& checker)
{
  //////////////////////////////////////
  // Test when object is in collision
  //////////////////////////////////////
  std::vector<tesseract::common::LinkId> active_links{ "octomap1_link", "octomap2_link" };
  checker.setActiveCollisionObjects(active_links);
  EXPECT_EQ(checker.getActiveCollisionObjects(),
            std::unordered_set<tesseract::common::LinkId>(active_links.begin(), active_links.end()));

  EXPECT_TRUE(checker.getContactAllowedValidator() == nullptr);

  checker.setCollisionMarginData(CollisionMarginData(0.25));
  EXPECT_NEAR(checker.getCollisionMarginData().getMaxCollisionMargin(), 0.25, 1e-5);

  // Set the collision object transforms
  tesseract::common::LinkIdTransformMap location;
  location["octomap1_link"] = Eigen::Isometry3d::Identity();
  location["octomap2_link"] = Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);

  // Perform collision check
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));

  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);

  EXPECT_TRUE(!result_vector.empty());
  for (const auto& cr : result_vector)
  {
    EXPECT_NEAR(cr.distance, 0.20, 0.001);
  }
}

inline void runTestCompound(ContinuousContactManager& checker)
{
  //////////////////////////////////////
  // Test when object is in collision
  //////////////////////////////////////
  std::vector<tesseract::common::LinkId> active_links{ "octomap1_link" };
  checker.setActiveCollisionObjects(active_links);
  EXPECT_EQ(checker.getActiveCollisionObjects(),
            std::unordered_set<tesseract::common::LinkId>(active_links.begin(), active_links.end()));

  EXPECT_TRUE(checker.getContactAllowedValidator() == nullptr);

  checker.setCollisionMarginData(CollisionMarginData(0.5));
  EXPECT_NEAR(checker.getCollisionMarginData().getMaxCollisionMargin(), 0.5, 1e-5);

  // Set Pair
  checker.setCollisionMarginPair("octomap1_link", "octomap2_link", 0.25);

  // Set the collision object transforms
  tesseract::common::LinkIdTransformMap location;
  location["octomap2_link"] = Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);

  // Set the collision object transforms
  Eigen::Isometry3d start_pos, end_pos;
  start_pos = Eigen::Isometry3d::Identity();
  end_pos = Eigen::Isometry3d::Identity();
  start_pos.translation() = Eigen::Vector3d(0, -2.0, 0);
  end_pos.translation() = Eigen::Vector3d(0, 2.0, 0);
  checker.setCollisionObjectsTransform("octomap1_link", start_pos, end_pos);

  // Perform collision check
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));

  ContactResultVector result_vector;
  result.flattenCopyResults(result_vector);

  EXPECT_TRUE(!result_vector.empty());
  for (const auto& cr : result_vector)
  {
    EXPECT_NEAR(cr.distance, 0.20, 0.001);
  }
}

/** @brief Append the 12 triangles of an axis aligned box to a vertex and face list */
inline void appendBoxTriangles(tesseract::common::VectorVector3d& vertices,
                               std::vector<int>& faces,
                               const Eigen::Vector3d& center,
                               const Eigen::Vector3d& half_extents)
{
  const int offset = static_cast<int>(vertices.size());
  for (int i = 0; i < 8; ++i)
  {
    Eigen::Vector3d corner((i & 1) != 0 ? 1 : -1, (i & 2) != 0 ? 1 : -1, (i & 4) != 0 ? 1 : -1);
    vertices.emplace_back(center + corner.cwiseProduct(half_extents));
  }

  const std::array<std::array<int, 3>, 12> triangles{ { { 0, 2, 1 },
                                                        { 1, 2, 3 },
                                                        { 4, 5, 6 },
                                                        { 5, 7, 6 },
                                                        { 0, 1, 4 },
                                                        { 1, 5, 4 },
                                                        { 2, 6, 3 },
                                                        { 3, 6, 7 },
                                                        { 0, 4, 2 },
                                                        { 2, 4, 6 },
                                                        { 1, 3, 5 },
                                                        { 3, 7, 5 } } };
  for (const auto& t : triangles)
  {
    faces.push_back(3);
    for (int v : t)
      faces.push_back(offset + v);
  }
}

/** @brief A triangle mesh made of the surfaces of the given axis aligned boxes, each as {center, half extents} */
template <class MeshType>
inline std::shared_ptr<MeshType> makeBoxesMesh(const std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& boxes)
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  std::vector<int> face_list;
  for (const auto& box : boxes)
    appendBoxTriangles(*vertices, face_list, box.first, box.second);

  auto faces = std::make_shared<Eigen::VectorXi>(static_cast<Eigen::Index>(face_list.size()));
  for (std::size_t i = 0; i < face_list.size(); ++i)
    (*faces)[static_cast<Eigen::Index>(i)] = face_list[i];

  return std::make_shared<MeshType>(vertices, faces);
}

/** @brief A 0.2 m cube triangle mesh centered at the origin */
inline tesseract::geometry::Mesh::Ptr makeCubeMesh()
{
  return makeBoxesMesh<tesseract::geometry::Mesh>({ { Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(0.1) } });
}

/**
 * @brief A square ring triangle mesh in the xy plane, centered at the origin
 * @details Outer half width 0.3 m, hole half width 0.2 m, half height 0.05 m. It is symmetric under a quarter turn
 * about z, so a rotated pose of the ring occupies the same space as the unrotated ring.
 */
inline tesseract::geometry::Mesh::Ptr makeRingMesh()
{
  return makeBoxesMesh<tesseract::geometry::Mesh>({
      { Eigen::Vector3d(0.25, 0, 0), Eigen::Vector3d(0.05, 0.3, 0.05) },
      { Eigen::Vector3d(-0.25, 0, 0), Eigen::Vector3d(0.05, 0.3, 0.05) },
      { Eigen::Vector3d(0, 0.25, 0), Eigen::Vector3d(0.2, 0.05, 0.05) },
      { Eigen::Vector3d(0, -0.25, 0), Eigen::Vector3d(0.2, 0.05, 0.05) },
  });
}

/** @brief A 0.2 m cube octree of 0.1 m voxels centered at the origin */
inline tesseract::geometry::Octree::Ptr makeCubeOctree()
{
  auto ot = std::make_shared<octomap::OcTree>(0.1);
  for (double x : { -0.05, 0.05 })
    for (double y : { -0.05, 0.05 })
      for (double z : { -0.05, 0.05 })
        ot->updateNode(octomap::point3d(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)), true);

  return std::make_shared<tesseract::geometry::Octree>(ot, tesseract::geometry::OctreeSubType::BOX);
}

/** @brief Two 0.1 m cube parts side by side along y, as a CompoundMesh of MeshType parts */
template <class MeshType>
inline tesseract::geometry::CompoundMesh::Ptr makeTwoCubeCompoundMesh()
{
  std::vector<std::shared_ptr<MeshType>> parts;
  parts.push_back(makeBoxesMesh<MeshType>({ { Eigen::Vector3d(0, 0.05, 0), Eigen::Vector3d::Constant(0.05) } }));
  parts.push_back(makeBoxesMesh<MeshType>({ { Eigen::Vector3d(0, -0.05, 0), Eigen::Vector3d::Constant(0.05) } }));
  return std::make_shared<tesseract::geometry::CompoundMesh>(parts);
}

/** @brief A pose translated by (x, y, z) and rotated about z by yaw */
inline Eigen::Isometry3d makePose(double x, double y, double z, double yaw = 0)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, z);
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

/**
 * @brief Sweep the moving link from pose1 to pose2 past a static obstacle link and return the contacts, at zero margin
 * @param checker An empty continuous contact manager
 */
inline ContactResultVector sweepPastObstacle(ContinuousContactManager& checker,
                                             const CollisionShapesConst& moving_shapes,
                                             const tesseract::common::VectorIsometry3d& moving_shape_poses,
                                             const CollisionShapePtr& obstacle_shape,
                                             const Eigen::Isometry3d& obstacle_pose,
                                             const Eigen::Isometry3d& pose1,
                                             const Eigen::Isometry3d& pose2)
{
  checker.addCollisionObject("moving_link", 0, moving_shapes, moving_shape_poses);
  checker.addCollisionObject("obstacle_link", 0, CollisionShapesConst{ obstacle_shape }, { obstacle_pose });
  checker.setActiveCollisionObjects({ "moving_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.0));

  tesseract::common::LinkIdTransformMap location;
  location["obstacle_link"] = Eigen::Isometry3d::Identity();
  checker.setCollisionObjectsTransform(location);
  checker.setCollisionObjectsTransform("moving_link", pose1, pose2);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));

  ContactResultVector result_vector;
  result.flattenCopyResults(result_vector);
  return result_vector;
}

/**
 * @brief Sweep the moving link 2 m along x, from clear of a 0.1 m wall at the origin through it, and expect a contact
 * @details The link starts and ends 0.9 m from the wall, so only a correct sweep finds the contact.
 */
inline void runTestSweepThroughWall(ContinuousContactManager& checker,
                                    const CollisionShapesConst& shapes,
                                    const tesseract::common::VectorIsometry3d& shape_poses)
{
  auto wall = std::make_shared<tesseract::geometry::Box>(0.1, 2, 2);
  ContactResultVector result_vector = sweepPastObstacle(
      checker, shapes, shape_poses, wall, Eigen::Isometry3d::Identity(), makePose(-1, 0, 0), makePose(1, 0, 0));

  EXPECT_FALSE(result_vector.empty());
  for (const auto& cr : result_vector)
  {
    EXPECT_LT(cr.distance, 0.0);
    EXPECT_EQ(cr.link_ids[0], tesseract::common::LinkId("obstacle_link"));
    EXPECT_EQ(cr.link_ids[1], tesseract::common::LinkId("moving_link"));
  }
}
}  // namespace detail

/** @brief Nested cast compound: a Mesh with a non-identity pose */
inline void runTestCastNestedMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker, { detail::makeCubeMesh() }, { detail::makePose(0, 0, 0.05) });
}

/**
 * @brief Nested cast compound: a ring Mesh with a rotated pose, swept 0.1 m along -x toward a post in its hole
 * @details The rotation must be applied to the sweep: the +x bar of the ring reaches the post.
 */
inline void runTestCastNestedMeshRotatedPoseContact(ContinuousContactManager& checker)
{
  auto post = std::make_shared<tesseract::geometry::Box>(0.04, 0.04, 1.0);
  ContactResultVector result_vector = detail::sweepPastObstacle(checker,
                                                                { detail::makeRingMesh() },
                                                                { detail::makePose(0, 0, 0, M_PI_2) },
                                                                post,
                                                                detail::makePose(0.13, 0, 0),
                                                                Eigen::Isometry3d::Identity(),
                                                                detail::makePose(-0.1, 0, 0));
  EXPECT_FALSE(result_vector.empty());
}

/**
 * @brief Nested cast compound: a ring Mesh with a rotated pose, swept 0.1 m along -x past a post off its path
 * @details The post sits in the hole 0.05 m from the +y bar and the motion is along x, so there is no contact.
 */
inline void runTestCastNestedMeshRotatedPoseNoContact(ContinuousContactManager& checker)
{
  auto post = std::make_shared<tesseract::geometry::Box>(0.04, 0.04, 1.0);
  ContactResultVector result_vector = detail::sweepPastObstacle(checker,
                                                                { detail::makeRingMesh() },
                                                                { detail::makePose(0, 0, 0, M_PI_2) },
                                                                post,
                                                                detail::makePose(0, 0.13, 0),
                                                                Eigen::Isometry3d::Identity(),
                                                                detail::makePose(-0.1, 0, 0));
  EXPECT_TRUE(result_vector.empty());
}

/** @brief Nested cast compound: a Mesh with an identity pose and a second shape on the link */
inline void runTestCastNestedMeshSecondShape(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeCubeMesh(), std::make_shared<tesseract::geometry::Sphere>(0.05) },
                                  { Eigen::Isometry3d::Identity(), detail::makePose(0, 0, 1.5) });
}

/** @brief Nested cast compound: an Octree with a non-identity pose */
inline void runTestCastNestedOctreeOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker, { detail::makeCubeOctree() }, { detail::makePose(0, 0, 0.05) });
}

/** @brief Nested cast compound: an Octree with an identity pose and a second shape on the link */
inline void runTestCastNestedOctreeSecondShape(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeCubeOctree(), std::make_shared<tesseract::geometry::Sphere>(0.05) },
                                  { Eigen::Isometry3d::Identity(), detail::makePose(0, 0, 1.5) });
}

/** @brief Nested cast compound: a CompoundMesh of ConvexMesh parts with a non-identity pose */
inline void runTestCastNestedCompoundConvexMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeTwoCubeCompoundMesh<tesseract::geometry::ConvexMesh>() },
                                  { detail::makePose(0, 0, 0.05) });
}

/** @brief Nested cast compound: a CompoundMesh of Mesh parts with an identity pose, alone on its link */
inline void runTestCastNestedCompoundMesh(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(
      checker, { detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() }, { Eigen::Isometry3d::Identity() });
}

/**
 * @brief Cast compound nested three deep: a CompoundMesh of Mesh parts with a rotated and offset pose
 * @details The rotation must be applied to the sweep: swept along y instead of x, the link would miss the wall.
 */
inline void runTestCastNestedCompoundMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() },
                                  { detail::makePose(0, 0, 0.05, M_PI_2) });
}

inline void runTest(ContinuousContactManager& checker)
{
  detail::addCollisionObjects<ContinuousContactManager>(checker);

  // Call it again to test adding same object
  detail::addCollisionObjects<ContinuousContactManager>(checker);

  detail::runTestCompound(checker);

  ContinuousContactManager::Ptr cloned_checker = checker.clone();
  detail::runTestCompound(*cloned_checker);
}

inline void runTest(DiscreteContactManager& checker)
{
  detail::addCollisionObjects<DiscreteContactManager>(checker);

  // Call it again to test adding same object
  detail::addCollisionObjects<DiscreteContactManager>(checker);

  detail::runTestCompound(checker);

  DiscreteContactManager::Ptr cloned_checker = checker.clone();
  detail::runTestCompound(*cloned_checker);
}
}  // namespace tesseract::collision::test_suite
#endif  // TESSERACT_COLLISION_COLLISION_COMPOUND_COMPOUND_UNIT_HPP
