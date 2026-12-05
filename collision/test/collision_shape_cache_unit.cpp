#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <memory>
#include <string>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_collision_shape_cache.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/mesh_parser.h>

using namespace tesseract::collision;

namespace
{
const std::string MESH_URL = "package://tesseract/support/meshes/sphere_p25m.stl";

/** @brief Load a mesh as a separate environment would: its own resource, buffers and UUID */
template <typename T>
std::shared_ptr<T> load(const Eigen::Vector3d& scale = Eigen::Vector3d::Ones())
{
  tesseract::common::GeneralResourceLocator locator;
  auto meshes = tesseract::geometry::createMeshFromResource<T>(locator.locateResource(MESH_URL), scale);
  EXPECT_EQ(meshes.size(), 1U);
  return meshes.front();
}

const tesseract::common::VectorIsometry3d IDENTITY{ Eigen::Isometry3d::Identity() };
}  // namespace

TEST(TesseractCollisionShapeCacheUnit, BulletSharesShapesByContent)  // NOLINT
{
  // Two loads of one mesh file, as two environments make them: one built shape.
  const auto first = load<tesseract::geometry::Mesh>();
  const auto second = load<tesseract::geometry::Mesh>();
  ASSERT_NE(first->getUUID(), second->getUUID());
  const auto shape = bullet_internal::createShapePrimitive(first);
  ASSERT_NE(shape, nullptr);
  EXPECT_EQ(bullet_internal::createShapePrimitive(second), shape);

  // The collision objects of the two environments hold that one shape.
  auto cow_a = bullet_internal::createCollisionObject(
      tesseract::common::LinkId("a"), 0, CollisionShapesConst{ first }, IDENTITY);
  auto cow_b = bullet_internal::createCollisionObject(
      tesseract::common::LinkId("b"), 0, CollisionShapesConst{ second }, IDENTITY);
  EXPECT_EQ(cow_a->getCollisionShape(), cow_b->getCollisionShape());
  EXPECT_EQ(cow_a->getCollisionShape(), shape->top_level.get());

  // Other content gets its own shape: another scale, another type, another file.
  EXPECT_NE(bullet_internal::createShapePrimitive(load<tesseract::geometry::Mesh>(Eigen::Vector3d::Constant(2))),
            shape);
  EXPECT_NE(bullet_internal::createShapePrimitive(load<tesseract::geometry::ConvexMesh>()), shape);

  // Primitives too.
  const auto box = bullet_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Box>(1, 2, 3));
  EXPECT_EQ(bullet_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Box>(1, 2, 3)), box);
  EXPECT_NE(bullet_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Box>(1, 2, 4)), box);
}

TEST(TesseractCollisionShapeCacheUnit, BulletCacheReleasesShapes)  // NOLINT
{
  // The cache holds shapes weakly: once no geometry user holds one, the next request builds it again.
  const auto mesh = std::make_shared<tesseract::geometry::Box>(0.25, 0.5, 0.75);
  std::weak_ptr<BulletCollisionShape> weak = bullet_internal::createShapePrimitive(mesh);
  EXPECT_TRUE(weak.expired());
  BulletCollisionShapeCache::prune();
  const auto rebuilt = bullet_internal::createShapePrimitive(mesh);
  EXPECT_NE(rebuilt, nullptr);
}

TEST(TesseractCollisionShapeCacheUnit, FCLSharesGeometriesByContent)  // NOLINT
{
  const auto first = load<tesseract::geometry::Mesh>();
  const auto second = load<tesseract::geometry::Mesh>();
  const auto geometry = fcl_internal::createShapePrimitive(first);
  ASSERT_NE(geometry, nullptr);
  EXPECT_EQ(fcl_internal::createShapePrimitive(second), geometry);

  const fcl_internal::CollisionObjectWrapper cow_a(
      tesseract::common::LinkId("a"), 0, CollisionShapesConst{ first }, IDENTITY);
  const fcl_internal::CollisionObjectWrapper cow_b(
      tesseract::common::LinkId("b"), 0, CollisionShapesConst{ second }, IDENTITY);
  ASSERT_EQ(cow_a.getCollisionObjects().size(), 1U);
  ASSERT_EQ(cow_b.getCollisionObjects().size(), 1U);
  EXPECT_EQ(cow_a.getCollisionObjects().front()->collisionGeometry(),
            cow_b.getCollisionObjects().front()->collisionGeometry());

  EXPECT_NE(fcl_internal::createShapePrimitive(load<tesseract::geometry::Mesh>(Eigen::Vector3d::Constant(2))),
            geometry);
  const auto sphere = fcl_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Sphere>(0.3));
  EXPECT_EQ(fcl_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Sphere>(0.3)), sphere);
  EXPECT_NE(fcl_internal::createShapePrimitive(std::make_shared<tesseract::geometry::Sphere>(0.4)), sphere);
}

TEST(TesseractCollisionShapeCacheUnit, TriangleTreesShareByContent)  // NOLINT
{
  const auto first = load<tesseract::geometry::ConvexMesh>();
  const auto second = load<tesseract::geometry::ConvexMesh>();
  const auto tree = SDFTriangleTreeCache::get(first);
  EXPECT_EQ(SDFTriangleTreeCache::get(second), tree);
  EXPECT_NE(SDFTriangleTreeCache::get(load<tesseract::geometry::ConvexMesh>(Eigen::Vector3d::Constant(2))), tree);
}
