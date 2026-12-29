/**
 * @file collision_fcl_contact_order_unit.cpp
 * @brief FCL solves some pairs in the opposite order; a contact must still follow its own links
 *
 * @copyright Copyright (c) 2026, Parth Tomar
 *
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
#include <gtest/gtest.h>
#include <octomap/octomap.h>
#include <set>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/geometry/geometries.h>

using namespace tesseract::collision;
using tesseract::common::LinkId;

namespace
{
constexpr double RADIUS = 0.25;

/// Two occupied voxels of 0.5 m side by side along x. Their top faces are at z = 0.5.
CollisionShapePtr makeOctree()
{
  auto tree = std::make_shared<octomap::OcTree>(0.5);
  tree->updateNode(octomap::point3d(0.25F, 0.25F, 0.25F), true);
  tree->updateNode(octomap::point3d(0.75F, 0.25F, 0.25F), true);
  return std::make_shared<tesseract::geometry::Octree>(tree, tesseract::geometry::OctreeSubType::BOX);
}

/// Two triangles covering the same top faces.
CollisionShapePtr makeMesh()
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  vertices->emplace_back(0, 0, 0.5);
  vertices->emplace_back(1, 0, 0.5);
  vertices->emplace_back(1, 0.5, 0.5);
  vertices->emplace_back(0, 0.5, 0.5);
  auto faces = std::make_shared<Eigen::VectorXi>(8);
  *faces << 3, 0, 1, 2, 3, 0, 2, 3;
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/// Contacts between the shape on @p shape_link and a sphere on @p sphere_link.
ContactResultVector check(const CollisionShapePtr& shape,
                          const std::string& shape_link,
                          const std::string& sphere_link,
                          const Eigen::Vector3d& sphere_center,
                          double margin,
                          ContactTestType type)
{
  const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
  FCLDiscreteBVHManager manager;
  manager.addCollisionObject(shape_link, 0, { shape }, identity);
  manager.addCollisionObject(sphere_link, 0, { std::make_shared<tesseract::geometry::Sphere>(RADIUS) }, identity);
  manager.setActiveCollisionObjects(std::vector<LinkId>{ shape_link, sphere_link });
  manager.setDefaultCollisionMargin(margin);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = sphere_center;
  manager.setCollisionObjectsTransform(sphere_link, pose);

  ContactResultMap results;
  manager.contactTest(results, ContactRequest(type));
  ContactResultVector contacts;
  results.flattenMoveResults(contacts);
  return contacts;
}

/// The parameter tells whether the octree (or mesh) is on "link_a", with the sphere on "link_b", or the other way
/// round.
class FCLContactOrderUnit : public testing::TestWithParam<bool>
{
protected:
  std::string shape_link{ GetParam() ? "link_a" : "link_b" };
  std::string sphere_link{ GetParam() ? "link_b" : "link_a" };

  /// Slot of the octree (or mesh) in a contact. The sphere has the other one.
  std::size_t shapeSlot(const ContactResult& contact) const
  {
    return (contact.link_ids[0] == LinkId(shape_link)) ? 0 : 1;
  }
};
}  // namespace

TEST_P(FCLContactOrderUnit, OctreeDistance)  // NOLINT
{
  const ContactResultVector contacts =
      check(makeOctree(), shape_link, sphere_link, { 0.2, 0.3, 1.0 }, 0.5, ContactTestType::CLOSEST);
  ASSERT_EQ(contacts.size(), 1);
  const ContactResult& contact = contacts.front();
  const std::size_t i = shapeSlot(contact);

  EXPECT_GE(contact.subshape_id[i], 0);
  EXPECT_EQ(contact.subshape_id[1 - i], -1);
  EXPECT_NEAR(contact.distance, 0.25, 1e-4);
  EXPECT_NEAR(contact.nearest_points[i].z(), 0.5, 1e-3);
  EXPECT_NEAR(contact.nearest_points[1 - i].z(), 0.75, 1e-3);
  EXPECT_NEAR(contact.nearest_points_local[1 - i].z(), -RADIUS, 1e-3);
  // From the first link to the second
  EXPECT_NEAR(contact.normal.z(), (i == 0) ? 1 : -1, 1e-3);
}

TEST_P(FCLContactOrderUnit, OctreeCollision)  // NOLINT
{
  // Touches both voxels
  const ContactResultVector contacts =
      check(makeOctree(), shape_link, sphere_link, { 0.5, 0.25, 0.65 }, 0, ContactTestType::ALL);

  std::set<int> voxels;
  for (const ContactResult& contact : contacts)
  {
    const std::size_t i = shapeSlot(contact);
    EXPECT_GE(contact.subshape_id[i], 0);
    EXPECT_EQ(contact.subshape_id[1 - i], -1);
    EXPECT_GT((i == 0) ? contact.normal.z() : -contact.normal.z(), 0.5);
    voxels.insert(contact.subshape_id[i]);
  }
  EXPECT_EQ(voxels.size(), 2);
}

TEST_P(FCLContactOrderUnit, MeshDistance)  // NOLINT
{
  // Above the second triangle
  const ContactResultVector contacts =
      check(makeMesh(), shape_link, sphere_link, { 0.2, 0.4, 1.0 }, 0.5, ContactTestType::CLOSEST);
  ASSERT_EQ(contacts.size(), 1);
  const ContactResult& contact = contacts.front();
  const std::size_t i = shapeSlot(contact);

  EXPECT_EQ(contact.subshape_id[i], 1);
  EXPECT_EQ(contact.subshape_id[1 - i], -1);
  // The nearest points are not checked: FCL gives the one on the sphere in the frame of the sphere.
}

TEST(FCLOctreeSubshapeIdUnit, RepeatedQueryGivesTheSameIds)  // NOLINT
{
  const CollisionShapePtr octree = makeOctree();
  auto ids = [&octree] {
    std::multiset<int> ids;
    for (const auto& c : check(octree, "link_a", "link_b", { 0.5, 0.25, 0.65 }, 0, ContactTestType::ALL))
      ids.insert(std::max(c.subshape_id[0], c.subshape_id[1]));
    return ids;
  };
  EXPECT_EQ(ids(), ids());
}

INSTANTIATE_TEST_SUITE_P(BothOrders, FCLContactOrderUnit, testing::Bool());

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
