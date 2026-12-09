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
#include <set>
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
  checker.addCollisionObject(
      "obstacle_link", 0, CollisionShapesConst{ obstacle_shape }, { Eigen::Isometry3d::Identity() });
  checker.setActiveCollisionObjects({ "moving_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.0));

  // The obstacle is placed by its link pose, so its shape is the root of its collision object
  tesseract::common::LinkIdTransformMap location;
  location["obstacle_link"] = obstacle_pose;
  checker.setCollisionObjectsTransform(location);
  checker.setCollisionObjectsTransform("moving_link", pose1, pose2);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));

  ContactResultVector result_vector;
  result.flattenCopyResults(result_vector);
  return result_vector;
}

/**
 * @brief Tolerance for link frame quantities in a contact result: absolute in m for points, relative (Eigen isApprox,
 * Frobenius norm) for poses
 * @details Poses round trip through double precision Bullet transforms, so errors are a few ulp (~1e-15); 1e-9 leaves
 * margin while any wrong frame is off by at least the 0.05 m shape offsets used in these tests.
 */
constexpr double LINK_FRAME_TOLERANCE = 1e-9;

/** @brief Expect two poses to be equal within LINK_FRAME_TOLERANCE */
inline void expectPoseNear(const Eigen::Isometry3d& actual, const Eigen::Isometry3d& expected)
{
  EXPECT_TRUE(actual.isApprox(expected, LINK_FRAME_TOLERANCE)) << "actual:\n"
                                                               << actual.matrix() << "\nexpected:\n"
                                                               << expected.matrix();
}

/** @brief Expect two points to be equal within LINK_FRAME_TOLERANCE */
inline void expectPointNear(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected)
{
  EXPECT_LT((actual - expected).norm(), LINK_FRAME_TOLERANCE)
      << "actual: " << actual.transpose() << "\nexpected: " << expected.transpose();
}

/**
 * @brief Subshape id of a contact on a shape that is the root of its link's collision object, not a compound child
 * @details Bullet gives the root wrapper the index -1; a shape inside a compound gets its child index in that compound.
 */
constexpr int ROOT_SUBSHAPE_ID = -1;

/** @brief Number of triangles appendBoxTriangles adds per box */
constexpr int BOX_TRIANGLE_COUNT = 12;

/** @brief Expect a subshape id to be a triangle of the box_index-th box of a makeBoxesMesh mesh */
inline void expectTriangleSubshapeId(int subshape_id, int box_index)
{
  EXPECT_GE(subshape_id, box_index * BOX_TRIANGLE_COUNT);
  EXPECT_LT(subshape_id, (box_index + 1) * BOX_TRIANGLE_COUNT);
}

/**
 * @brief A 0.2 m cube octree of 0.1 m voxels centered at (0.4, 0, 0), away from the octree origin
 * @details Each voxel box is a child of the octree compound at its voxel center, so with a pose on the link the voxels
 * sit three levels deep with a non-identity transform at both the link compound and the octree compound.
 */
inline tesseract::geometry::Octree::Ptr makeOffsetCubeOctree()
{
  auto ot = std::make_shared<octomap::OcTree>(0.1);
  for (double x : { 0.35, 0.45 })
    for (double y : { -0.05, 0.05 })
      for (double z : { -0.05, 0.05 })
        ot->updateNode(octomap::point3d(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)), true);

  return std::make_shared<tesseract::geometry::Octree>(ot, tesseract::geometry::OctreeSubType::BOX);
}

/** @brief A triangle mesh of two 0.2 m cubes, the first centered at the origin and the second at (0.5, 0, 0) */
inline tesseract::geometry::Mesh::Ptr makeTwoSeparateCubesMesh()
{
  return makeBoxesMesh<tesseract::geometry::Mesh>({
      { Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(0.1) },
      { Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d::Constant(0.1) },
  });
}

/**
 * @brief Sweep the moving link 2 m along x, from clear of a 0.1 m wall at the origin through it, and expect a contact
 * @details The link starts and ends 0.9 m from the wall, so only a correct sweep finds the contact. The link frame data
 * must be the moving link's pose at the start and end of the sweep, whatever the nesting depth of the contacting
 * shape, and the shape id must be the index of the contacting shape on the link.
 * @param expected_shape_id Index in shapes of the shape that reaches the wall
 */
inline void runTestSweepThroughWall(ContinuousContactManager& checker,
                                    const CollisionShapesConst& shapes,
                                    const tesseract::common::VectorIsometry3d& shape_poses,
                                    int expected_shape_id)
{
  auto wall = std::make_shared<tesseract::geometry::Box>(0.1, 2, 2);
  const Eigen::Isometry3d pose1 = makePose(-1, 0, 0);
  const Eigen::Isometry3d pose2 = makePose(1, 0, 0);
  ContactResultVector result_vector =
      sweepPastObstacle(checker, shapes, shape_poses, wall, Eigen::Isometry3d::Identity(), pose1, pose2);

  EXPECT_FALSE(result_vector.empty());
  for (const auto& cr : result_vector)
  {
    EXPECT_LT(cr.distance, 0.0);
    EXPECT_EQ(cr.link_ids[0], tesseract::common::LinkId("obstacle_link"));
    EXPECT_EQ(cr.link_ids[1], tesseract::common::LinkId("moving_link"));
    EXPECT_EQ(cr.shape_id[0], 0);
    EXPECT_EQ(cr.shape_id[1], expected_shape_id);
    EXPECT_EQ(cr.subshape_id[0], ROOT_SUBSHAPE_ID);
    EXPECT_GE(cr.subshape_id[1], 0);
    expectPoseNear(cr.transform[0], Eigen::Isometry3d::Identity());
    expectPoseNear(cr.transform[1], pose1);
    expectPoseNear(cr.cc_transform[1], pose2);
    expectPointNear(cr.nearest_points_local[0], cr.nearest_points[0]);
  }
}

/** @brief Quarter turn about z of the moving link in the rotating sweeps, in rad */
constexpr double QUARTER_TURN = M_PI_2;

/**
 * @brief Rotate the moving link about the world z axis, from identity to a quarter turn, past a static post
 * @details The post is a 0.1 m x 0.1 m x 1 m box at post_position, alone on its link. Every contact must be a
 * penetration of the shape at expected_shape_id, reported with the link pose at the start and end of the motion.
 * @param expected_shape_id Index in shapes of the shape that reaches the post
 */
inline void runTestRotateIntoPost(ContinuousContactManager& checker,
                                  const CollisionShapesConst& shapes,
                                  const tesseract::common::VectorIsometry3d& shape_poses,
                                  const Eigen::Vector3d& post_position,
                                  int expected_shape_id)
{
  auto post = std::make_shared<tesseract::geometry::Box>(0.1, 0.1, 1.0);
  const Eigen::Isometry3d pose1 = Eigen::Isometry3d::Identity();
  const Eigen::Isometry3d pose2 = makePose(0, 0, 0, QUARTER_TURN);
  ContactResultVector result_vector =
      sweepPastObstacle(checker,
                        shapes,
                        shape_poses,
                        post,
                        makePose(post_position.x(), post_position.y(), post_position.z()),
                        pose1,
                        pose2);

  EXPECT_FALSE(result_vector.empty());
  for (const auto& cr : result_vector)
  {
    EXPECT_LT(cr.distance, 0.0);
    EXPECT_EQ(cr.link_ids[0], tesseract::common::LinkId("obstacle_link"));
    EXPECT_EQ(cr.link_ids[1], tesseract::common::LinkId("moving_link"));
    EXPECT_EQ(cr.shape_id[0], 0);
    EXPECT_EQ(cr.shape_id[1], expected_shape_id);
    EXPECT_EQ(cr.subshape_id[0], ROOT_SUBSHAPE_ID);
    EXPECT_GE(cr.subshape_id[1], 0);
    expectPoseNear(cr.transform[1], pose1);
    expectPoseNear(cr.cc_transform[1], pose2);
  }
}

/** @brief The (shape id, subshape id) pairs of every contact on the given link */
inline std::set<std::pair<int, int>> contactShapeIds(const ContactResultVector& result_vector,
                                                     const tesseract::common::LinkId& link_id)
{
  std::set<std::pair<int, int>> ids;
  for (const auto& cr : result_vector)
  {
    for (std::size_t i = 0; i < 2; ++i)
    {
      if (cr.link_ids[i] == link_id)
        ids.emplace(cr.shape_id[i], cr.subshape_id[i]);
    }
  }
  return ids;
}

/**
 * @brief Expect a discrete check and a zero motion cast check of the same contact to report the same shape and
 * subshape ids on the moving link
 * @details The moving link carries a sphere clear of everything and, as its second shape, the nested shape under test
 * with a rotated and offset pose. A static 0.1 m box sits at obstacle_pose in the frame of the nested shape. A cast
 * whose start and end poses coincide covers the same space as the discrete shape, so the same children must touch the
 * box. The cast shape is rebuilt from the discrete one, so equal subshape ids show it keeps the children in order.
 * @param discrete An empty discrete contact manager
 * @param cast An empty continuous contact manager
 * @param shape The nested shape under test
 * @param obstacle_pose Pose of the box in the frame of shape
 * @return The (shape id, subshape id) pairs on the moving link, equal for both checks
 */
inline std::set<std::pair<int, int>> expectDiscreteAndCastShapeIdsEqual(DiscreteContactManager& discrete,
                                                                        ContinuousContactManager& cast,
                                                                        const CollisionShapeConstPtr& shape,
                                                                        const Eigen::Isometry3d& obstacle_pose)
{
  const tesseract::common::LinkId moving_id("moving_link");
  const tesseract::common::LinkId obstacle_id("obstacle_link");
  const Eigen::Isometry3d moving_pose = makePose(0.1, -0.2, 0.05, 0.3);
  const Eigen::Isometry3d shape_pose = makePose(0, 0, 0.05, 0.4);
  const CollisionShapesConst shapes{ std::make_shared<tesseract::geometry::Sphere>(0.05), shape };
  const tesseract::common::VectorIsometry3d shape_poses{ makePose(0, 0, 1.5), shape_pose };
  auto box = std::make_shared<tesseract::geometry::Box>(0.1, 0.1, 0.1);
  const Eigen::Isometry3d box_world_pose = moving_pose * shape_pose * obstacle_pose;

  discrete.addCollisionObject("moving_link", 0, shapes, shape_poses);
  discrete.addCollisionObject("obstacle_link", 0, CollisionShapesConst{ box }, { Eigen::Isometry3d::Identity() });
  discrete.setActiveCollisionObjects({ "moving_link", "obstacle_link" });
  discrete.setCollisionMarginData(CollisionMarginData(0.0));
  tesseract::common::LinkIdTransformMap location;
  location[moving_id] = moving_pose;
  location[obstacle_id] = box_world_pose;
  discrete.setCollisionObjectsTransform(location);
  ContactResultMap discrete_result;
  discrete.contactTest(discrete_result, ContactRequest(ContactTestType::ALL));
  ContactResultVector discrete_vector;
  discrete_result.flattenCopyResults(discrete_vector);

  const ContactResultVector cast_vector =
      sweepPastObstacle(cast, shapes, shape_poses, box, box_world_pose, moving_pose, moving_pose);

  for (const ContactResultVector* results : std::array<const ContactResultVector*, 2>{ &discrete_vector, &cast_vector })
  {
    for (const auto& cr : *results)
    {
      const std::size_t o = (cr.link_ids[0] == obstacle_id) ? 0 : 1;
      EXPECT_EQ(cr.link_ids[o], obstacle_id);
      EXPECT_EQ(cr.shape_id[o], 0);
      EXPECT_EQ(cr.subshape_id[o], ROOT_SUBSHAPE_ID);
    }
  }

  const std::set<std::pair<int, int>> discrete_ids = contactShapeIds(discrete_vector, moving_id);
  const std::set<std::pair<int, int>> cast_ids = contactShapeIds(cast_vector, moving_id);
  EXPECT_FALSE(discrete_ids.empty());
  EXPECT_EQ(discrete_ids, cast_ids);
  for (const auto& ids : cast_ids)
    EXPECT_EQ(ids.first, 1);

  return cast_ids;
}

}  // namespace detail

/**
 * @brief Discrete contact between a static box and a link whose second shape is nested three compounds deep
 * @details The moving link carries a sphere clear of everything and a CompoundMesh of Mesh parts with a rotated and
 * offset pose, so the contacting triangles sit under the link compound, the CompoundMesh compound and a Mesh compound.
 * Both links have non-identity poses, so a contact reported in a nested shape's frame instead of the link's is caught.
 */
inline void runTestNestedCompoundMeshOffsetPose(DiscreteContactManager& checker)
{
  const tesseract::common::LinkId moving_id("moving_link");
  const tesseract::common::LinkId obstacle_id("obstacle_link");
  const Eigen::Isometry3d moving_pose = detail::makePose(0.5, 0.25, 0, 0.3);
  const Eigen::Isometry3d shape_pose = detail::makePose(0, 0, 0.05, M_PI_2);
  const Eigen::Isometry3d obstacle_pose = moving_pose * shape_pose;

  checker.addCollisionObject("moving_link",
                             0,
                             CollisionShapesConst{ std::make_shared<tesseract::geometry::Sphere>(0.05),
                                                   detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() },
                             tesseract::common::VectorIsometry3d{ detail::makePose(0, 0, 1.5), shape_pose });
  checker.addCollisionObject("obstacle_link",
                             0,
                             CollisionShapesConst{ std::make_shared<tesseract::geometry::Box>(0.1, 0.1, 0.1) },
                             tesseract::common::VectorIsometry3d{ Eigen::Isometry3d::Identity() });
  checker.setActiveCollisionObjects({ "moving_link", "obstacle_link" });
  checker.setCollisionMarginData(CollisionMarginData(0.0));

  tesseract::common::LinkIdTransformMap location;
  location[moving_id] = moving_pose;
  location[obstacle_id] = obstacle_pose;
  checker.setCollisionObjectsTransform(location);

  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::ALL));

  ContactResultVector result_vector;
  result.flattenCopyResults(result_vector);

  EXPECT_FALSE(result_vector.empty());
  for (const auto& cr : result_vector)
  {
    const std::size_t m = (cr.link_ids[0] == moving_id) ? 0 : 1;
    const std::size_t o = 1 - m;
    EXPECT_EQ(cr.link_ids[m], moving_id);
    EXPECT_EQ(cr.link_ids[o], obstacle_id);
    EXPECT_EQ(cr.shape_id[m], 1);
    EXPECT_EQ(cr.shape_id[o], 0);
    detail::expectTriangleSubshapeId(cr.subshape_id[m], 0);
    EXPECT_EQ(cr.subshape_id[o], detail::ROOT_SUBSHAPE_ID);
    detail::expectPoseNear(cr.transform[m], moving_pose);
    detail::expectPoseNear(cr.transform[o], obstacle_pose);
    detail::expectPointNear(cr.nearest_points_local[m], moving_pose.inverse() * cr.nearest_points[m]);
    detail::expectPointNear(cr.nearest_points_local[o], obstacle_pose.inverse() * cr.nearest_points[o]);
  }
}

/** @brief Nested cast compound: a Mesh with a non-identity pose */
inline void runTestCastNestedMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker, { detail::makeCubeMesh() }, { detail::makePose(0, 0, 0.05) }, 0);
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
                                  { Eigen::Isometry3d::Identity(), detail::makePose(0, 0, 1.5) },
                                  0);
}

/** @brief Nested cast compound: an Octree with a non-identity pose */
inline void runTestCastNestedOctreeOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker, { detail::makeCubeOctree() }, { detail::makePose(0, 0, 0.05) }, 0);
}

/** @brief Nested cast compound: an Octree with an identity pose and a second shape on the link */
inline void runTestCastNestedOctreeSecondShape(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeCubeOctree(), std::make_shared<tesseract::geometry::Sphere>(0.05) },
                                  { Eigen::Isometry3d::Identity(), detail::makePose(0, 0, 1.5) },
                                  0);
}

/** @brief Nested cast compound: a CompoundMesh of ConvexMesh parts with a non-identity pose */
inline void runTestCastNestedCompoundConvexMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeTwoCubeCompoundMesh<tesseract::geometry::ConvexMesh>() },
                                  { detail::makePose(0, 0, 0.05) },
                                  0);
}

/** @brief Nested cast compound: a CompoundMesh of Mesh parts with an identity pose, alone on its link */
inline void runTestCastNestedCompoundMesh(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(
      checker, { detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() }, { Eigen::Isometry3d::Identity() }, 0);
}

/**
 * @brief Cast compound nested three deep: a CompoundMesh of Mesh parts with a rotated and offset pose
 * @details The rotation must be applied to the sweep: swept along y instead of x, the link would miss the wall.
 */
inline void runTestCastNestedCompoundMeshOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() },
                                  { detail::makePose(0, 0, 0.05, M_PI_2) },
                                  0);
}

/**
 * @brief Cast compound nested three deep as the second shape on its link: a CompoundMesh of Mesh parts with a rotated
 * and offset pose, after a sphere clear of the wall
 * @details The contact must report shape id 1, the CompoundMesh's index on the link, not an index inside it.
 */
inline void runTestCastNestedCompoundMeshSecondShapeOffsetPose(ContinuousContactManager& checker)
{
  detail::runTestSweepThroughWall(checker,
                                  { std::make_shared<tesseract::geometry::Sphere>(0.05),
                                    detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() },
                                  { detail::makePose(0, 0, 1.5), detail::makePose(0, 0, 0.05, M_PI_2) },
                                  1);
}

// Rotating link sweeps. A pure translation d of the link gives every nested shape with link frame transform S the cast
// motion S^-1 T(d) S = T(R^T d), whatever the translation of S, so translation sweeps cannot tell a wrong S from the
// right one by its translation. A rotation Rz of the link about its origin moves a shape at S = T(p) R to Rz T(p) R:
// its origin swings from p to Rz p, a lever arm that depends on the translation of S. The cast is the convex hull of
// each leaf shape at its start and end pose, so the posts below sit where that hull passes for the correct S only.

/**
 * @brief Rotating cast: a 0.2 m cube Mesh at (0.5, 0, 0) on a link turning a quarter turn about z, past a post at
 * (0.25, 0.25, 0)
 * @details The cube moves from (0.5, 0) to (0, 0.5), so its cast hull passes over the post, midway along the chord
 * and clear of the start and end cube by 0.1 m. Swept as if spinning about its own center (outer translation dropped),
 * the cube would stay within 0.15 m of (0.5, 0) and miss the post by 0.14 m.
 */
inline void runTestCastRotatingMeshLeverArm(ContinuousContactManager& checker)
{
  detail::runTestRotateIntoPost(
      checker, { detail::makeCubeMesh() }, { detail::makePose(0.5, 0, 0) }, Eigen::Vector3d(0.25, 0.25, 0), 0);
}

/**
 * @brief Rotating cast: a 0.2 m cube Octree at (0.5, 0, 0) on a link turning a quarter turn about z, past a post at
 * (0.25, 0.25, 0)
 * @details The same motion and post as runTestCastRotatingMeshLeverArm, with the cube made of eight voxel boxes.
 */
inline void runTestCastRotatingOctreeLeverArm(ContinuousContactManager& checker)
{
  detail::runTestRotateIntoPost(
      checker, { detail::makeCubeOctree() }, { detail::makePose(0.5, 0, 0) }, Eigen::Vector3d(0.25, 0.25, 0), 0);
}

/**
 * @brief Rotating cast: a CompoundMesh of Mesh parts at (0.5, 0, 0), nested three compounds deep as the second shape
 * on a link turning a quarter turn about z, past a post at (0.25, 0.25, 0)
 * @details The same motion and post as runTestCastRotatingMeshLeverArm. The sphere on the link sits on the rotation
 * axis above the post, so it stays clear.
 */
inline void runTestCastRotatingCompoundMeshLeverArm(ContinuousContactManager& checker)
{
  detail::runTestRotateIntoPost(checker,
                                { std::make_shared<tesseract::geometry::Sphere>(0.05),
                                  detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>() },
                                { detail::makePose(0, 0, 1.5), detail::makePose(0.5, 0, 0) },
                                Eigen::Vector3d(0.25, 0.25, 0),
                                1);
}

/**
 * @brief Rotating cast: an Octree whose voxels are offset from its origin, on a link with a rotated and offset pose,
 * turning a quarter turn about z past a post at (-0.15, 0.4, 0)
 * @details Each voxel box sits three levels deep at S = A T(c): A = T(0.5, 0, 0) Rz(pi/2) is the octree pose on the
 * link and c its voxel center in the octree, c = (0.4, 0, 0) for the cube as a whole. Mesh and CompoundMesh children
 * have identity transforms, so this is the only nesting where the order of composition matters.
 * - Correct, S = A T(c): the cube moves from (0.5, 0.4) to (-0.4, 0.5) and its cast hull crosses the post, clear of
 *   the start and end cube by 0.5 m and 0.1 m.
 * - Reversed composition, T(c) A: the cast end is (-0.4, 1.3), and the hull misses the post by 0.22 m.
 * - Outer translation dropped, Rz(pi/2) T(c): the cast end is (0.1, 0), and the hull misses the post by 0.26 m.
 */
inline void runTestCastRotatingOffsetOctreeRotatedPose(ContinuousContactManager& checker)
{
  detail::runTestRotateIntoPost(checker,
                                { detail::makeOffsetCubeOctree() },
                                { detail::makePose(0.5, 0, 0, detail::QUARTER_TURN) },
                                Eigen::Vector3d(-0.15, 0.4, 0),
                                0);
}

/**
 * @brief Subshape ids: a Mesh of two separate cubes, touched by a box at the second cube only
 * @details Discrete and cast must report the same triangles, all of the second cube.
 */
inline void runTestNestedMeshSubshapeIds(DiscreteContactManager& discrete, ContinuousContactManager& cast)
{
  const std::set<std::pair<int, int>> ids = detail::expectDiscreteAndCastShapeIdsEqual(
      discrete, cast, detail::makeTwoSeparateCubesMesh(), detail::makePose(0.57, 0.06, 0.03, 0.2));
  for (const auto& id : ids)
    detail::expectTriangleSubshapeId(id.second, 1);
}

/**
 * @brief Subshape ids: an Octree of eight voxels, touched by a box at the four voxels with x center 0.45 m only
 * @details The box spans x in [0.41, 0.53] m, clear of the voxels with x center 0.35 m, and overlaps both voxel rows
 * in y and z. Discrete and cast must report the same four voxels.
 */
inline void runTestNestedOctreeSubshapeIds(DiscreteContactManager& discrete, ContinuousContactManager& cast)
{
  const std::set<std::pair<int, int>> ids = detail::expectDiscreteAndCastShapeIdsEqual(
      discrete, cast, detail::makeOffsetCubeOctree(), detail::makePose(0.47, 0.04, 0.03, 0.2));
  EXPECT_EQ(ids.size(), std::size_t{ 4 });
}

/**
 * @brief Subshape ids: a CompoundMesh of two cube Mesh parts, touched by a box at the +y part only
 * @details The subshape id is the triangle index in its Mesh part. Discrete and cast must report the same triangles.
 */
inline void runTestNestedCompoundMeshSubshapeIds(DiscreteContactManager& discrete, ContinuousContactManager& cast)
{
  const std::set<std::pair<int, int>> ids =
      detail::expectDiscreteAndCastShapeIdsEqual(discrete,
                                                 cast,
                                                 detail::makeTwoCubeCompoundMesh<tesseract::geometry::Mesh>(),
                                                 detail::makePose(0.03, 0.07, 0.02, 0.2));
  for (const auto& id : ids)
    detail::expectTriangleSubshapeId(id.second, 0);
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
