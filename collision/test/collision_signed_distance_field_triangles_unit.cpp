/**
 * @file collision_signed_distance_field_triangles_unit.cpp
 * @brief Discrete collision tests for meshes against a SignedDistanceField, checked over their triangles.
 *
 * A thin wall's edge pressed into a large flat face, far from the face's vertices, and the triangle
 * tree the Bullet and FCL backends build for a mesh paired with a field. The brute-force comparison
 * against the sampled field is in collision_signed_distance_field_sampled_unit.cpp.
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 */
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/collision/bullet/bullet_discrete_simple_manager.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/bullet/bullet_utils.h>
#include <tesseract/collision/fcl/fcl_discrete_managers.h>
#include <tesseract/collision/fcl/fcl_utils.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/collision/common.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

using namespace tesseract::collision;

namespace
{
/**
 * @brief A 200 x 200 x 20 mm slab centred at the origin with only its 8 corners as vertices: a
 * convex mesh of 6 quads, or a triangle mesh of 12 triangles.
 */
CollisionShapePtr makeSlab(bool convex)
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (double x : { -0.1, 0.1 })
    for (double y : { -0.1, 0.1 })
      for (double z : { -0.01, 0.01 })
        vertices->emplace_back(x, y, z);
  const std::vector<std::array<int, 4>> quads{ { 0, 1, 3, 2 }, { 4, 6, 7, 5 }, { 0, 4, 5, 1 },
                                               { 2, 3, 7, 6 }, { 0, 2, 6, 4 }, { 1, 5, 7, 3 } };
  auto faces = std::make_shared<Eigen::VectorXi>(quads.size() * (convex ? 5 : 8));
  Eigen::Index k = 0;
  for (const auto& q : quads)
  {
    if (convex)
    {
      (*faces)[k++] = 4;
      for (int v : q)
        (*faces)[k++] = v;
    }
    else
    {
      for (const auto& t : { std::array<int, 3>{ q[0], q[1], q[2] }, std::array<int, 3>{ q[0], q[2], q[3] } })
      {
        (*faces)[k++] = 3;
        for (int v : t)
          (*faces)[k++] = v;
      }
    }
  }
  if (convex)
    return std::make_shared<tesseract::geometry::ConvexMesh>(vertices, faces);
  return std::make_shared<tesseract::geometry::Mesh>(vertices, faces);
}

/** @brief A 1 mm thick wall in the plane x = 0 with its top edge along y at z = 0. */
double wall(const Eigen::Vector3d& p)
{
  const Eigen::Vector3d q = (p - Eigen::Vector3d(0, 0, -0.05)).cwiseAbs() - Eigen::Vector3d(0.0005, 0.1, 0.05);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

/** @brief The wall sampled at 1 mm over a 60 mm cube around the middle of its top edge. */
tesseract::geometry::SignedDistanceField::Ptr makeWallSDF(double band_clamp = 0.0)
{
  const tesseract::geometry::SignedDistanceFunction f = [band_clamp](const Eigen::Vector3d& p) {
    return (band_clamp > 0.0) ? std::clamp(wall(p), -band_clamp, band_clamp) : wall(p);
  };
  return tesseract::geometry::createDiscreteSignedDistanceField(
      f, Eigen::Vector3d::Constant(-0.03), Eigen::Vector3d::Constant(0.03), Eigen::Vector3i::Constant(61));
}

/** @brief Nearest contact with the slab's bottom face @p gap above the wall's edge (negative: into it). */
ContactResultVector slabOverWall(DiscreteContactManager& checker, double gap, double margin)
{
  checker.setDefaultCollisionMargin(margin);
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, gap + 0.01)));
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(ContactTestType::CLOSEST));
  ContactResultVector result_vector;
  result.flattenMoveResults(result_vector);
  return result_vector;
}

void addSlabAndWall(DiscreteContactManager& checker,
                    const CollisionShapePtr& slab,
                    const tesseract::geometry::SignedDistanceField::ConstPtr& field)
{
  const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("wall_link", 0, CollisionShapesConst{ field }, identity, true);
  checker.addCollisionObject("slab_link", 0, CollisionShapesConst{ slab }, identity, true);
  checker.setActiveCollisionObjects({ "wall_link", "slab_link" });
  checker.setCollisionObjectsTransform("wall_link", Eigen::Isometry3d::Identity());
}

/**
 * @brief A thin wall's edge pressed into the middle of a large flat face, far from its vertices
 * (100 mm and more, outside the field's domain). Checking only the vertices finds nothing.
 */
void runThinWallTest(const std::function<std::unique_ptr<DiscreteContactManager>()>& make_checker)
{
  for (const bool convex : { true, false })
  {
    SCOPED_TRACE(convex ? "convex mesh" : "mesh");
    const auto checker = make_checker();
    addSlabAndWall(*checker, makeSlab(convex), makeWallSDF());

    // The edge 1 mm into the face: the deepest point of the face is in the wall's middle, 0.5 mm in.
    // A reported distance may be up to 0.5 mm short (half a voxel), never long.
    ContactResultVector contacts = slabOverWall(*checker, -0.001, 0.0);
    ASSERT_FALSE(contacts.empty());
    EXPECT_LT(contacts[0].distance, 0.0);
    EXPECT_GT(contacts[0].distance, -0.0011);
    EXPECT_NEAR(contacts[0].normal.norm(), 1.0, 1e-3);

    // The edge 3 mm below the face: 3 mm, within the tolerance (0.5 mm).
    for (const double margin : { 0.005, 0.01 })
    {
      contacts = slabOverWall(*checker, 0.003, margin);
      ASSERT_FALSE(contacts.empty()) << margin;
      EXPECT_NEAR(contacts[0].distance, 0.003, 0.0005) << margin;
      // The normal points along the face's normal: the nearest surface is the edge, straight below.
      EXPECT_NEAR(std::abs(contacts[0].normal.z()), 1.0, 0.05) << margin;
    }

    // Far apart: 20 mm with a 10 mm margin, and wholly outside the field's domain.
    EXPECT_TRUE(slabOverWall(*checker, 0.02, 0.01).empty());
    EXPECT_TRUE(slabOverWall(*checker, 1.0, 0.01).empty());
  }
}

/**
 * @brief The same wall as a narrow band whose clamp (3 mm) is far smaller than the slab's triangles
 * (circumradius 141 mm): every read at a large triangle's centroid has no answer, which says only
 * that the wall is at least 3 mm away there, not that it is far.
 */
void runThinWallNarrowBandTest(const std::function<std::unique_ptr<DiscreteContactManager>()>& make_checker)
{
  const auto dense = makeWallSDF(0.003);
  const auto field = std::make_shared<tesseract::geometry::SignedDistanceField>(
      tesseract::geometry::writeSignedDistanceFieldNVDB(*dense), 0.003);
  for (const bool convex : { true, false })
  {
    SCOPED_TRACE(convex ? "convex mesh" : "mesh");
    const auto checker = make_checker();
    addSlabAndWall(*checker, makeSlab(convex), field);

    for (const double margin : { 0.0, 0.01 })
    {
      const ContactResultVector contacts = slabOverWall(*checker, -0.001, margin);
      ASSERT_FALSE(contacts.empty()) << margin;
      EXPECT_LT(contacts[0].distance, 0.0) << margin;
      EXPECT_GT(contacts[0].distance, -0.0011) << margin;
    }
    EXPECT_TRUE(slabOverWall(*checker, 0.02, 0.01).empty());
  }
}
}  // namespace

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<BulletDiscreteSimpleManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<BulletDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHThinWallIntoFace)  // NOLINT
{
  runThinWallTest([] { return std::make_unique<FCLDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteSimpleThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<BulletDiscreteSimpleManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletDiscreteBVHThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<BulletDiscreteBVHManager>(); });
}

TEST(TesseractCollisionSignedDistanceFieldUnit, FCLDiscreteBVHThinWallNarrowBand)  // NOLINT
{
  runThinWallNarrowBandTest([] { return std::make_unique<FCLDiscreteBVHManager>(); });
}
TEST(TesseractCollisionSignedDistanceFieldUnit, FlatFaceOverSmallBump)  // NOLINT
{
  // A plate with a 3 mm bump; a 200 mm slab face 10 mm above the plate, so 5 mm above the bump's top,
  // which sits away from the face's triangle centres. Most of the face ties at 10 mm, so the search
  // loosens its tolerance; the bump must still set the distance.
  const tesseract::geometry::SignedDistanceFunction plate = [](const Eigen::Vector3d& p) {
    const double bump = (p - Eigen::Vector3d(0.037, -0.023, 0.002)).norm() - 0.003;
    return std::min(p.z(), bump);
  };
  const auto field = tesseract::geometry::createDiscreteSignedDistanceField(
      plate, Eigen::Vector3d(-0.06, -0.06, -0.01), Eigen::Vector3d(0.06, 0.06, 0.02), Eigen::Vector3i(121, 121, 31));
  for (const bool fcl : { false, true })
  {
    SCOPED_TRACE(fcl ? "FCL" : "Bullet");
    std::unique_ptr<DiscreteContactManager> checker;
    if (fcl)
      checker = std::make_unique<FCLDiscreteBVHManager>();
    else
      checker = std::make_unique<BulletDiscreteBVHManager>();
    addSlabAndWall(*checker, makeSlab(true), field);
    const ContactResultVector contacts = slabOverWall(*checker, 0.01, 0.015);
    ASSERT_FALSE(contacts.empty());
    // Never more than the base tolerance too far; the loosened search may be a little cautious.
    EXPECT_LE(contacts[0].distance, 0.005 + 0.0005);
    EXPECT_GE(contacts[0].distance, 0.005 - 0.002);
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, SDFTriangleTree)  // NOLINT
{
  EXPECT_THROW(makeSDFTriangleTree(nullptr, {}), std::invalid_argument);  // NOLINT
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>(
      tesseract::common::VectorVector3d{ Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY() });
  EXPECT_THROW(makeSDFTriangleTree(vertices, { { 0, 1, 3 } }), std::invalid_argument);   // NOLINT
  EXPECT_THROW(makeSDFTriangleTree(vertices, { { -1, 1, 2 } }), std::invalid_argument);  // NOLINT
  EXPECT_TRUE(makeSDFTriangleTree(vertices, {}).nodes.empty());

  // A strip of 100 triangles: every triangle lands in exactly one leaf, and every node bounds what is below it.
  auto strip = std::make_shared<tesseract::common::VectorVector3d>();
  std::vector<std::array<int, 3>> triangles;
  for (int i = 0; i <= 50; ++i)
  {
    strip->emplace_back(0.01 * i, 0, 0);
    strip->emplace_back(0.01 * i, 0.01, 0.001 * i);
  }
  for (int i = 0; i < 50; ++i)
    for (const auto& t : { std::array<int, 3>{ 2 * i, (2 * i) + 1, (2 * i) + 2 },
                           std::array<int, 3>{ (2 * i) + 1, (2 * i) + 3, (2 * i) + 2 } })
      triangles.push_back(t);
  const SDFTriangleTree tree = makeSDFTriangleTree(strip, triangles);
  ASSERT_FALSE(tree.nodes.empty());
  EXPECT_EQ(tree.triangles.size(), triangles.size());
  std::vector<int> seen(tree.triangles.size(), 0);
  const std::function<void(int)> visit = [&](int index) {
    const SDFTriangleTree::Node& node = tree.nodes[static_cast<std::size_t>(index)];
    if (node.count == 0)
    {
      for (const int child : { node.left, node.right })
      {
        ASSERT_GE(child, 0);
        EXPECT_TRUE(node.box.contains(tree.nodes[static_cast<std::size_t>(child)].box));
        visit(child);
      }
      return;
    }
    for (int i = node.first; i < node.first + node.count; ++i)
    {
      ++seen[static_cast<std::size_t>(i)];
      for (const int v : tree.triangles[static_cast<std::size_t>(i)])
        EXPECT_TRUE(node.box.contains((*strip)[static_cast<std::size_t>(v)]));
    }
  };
  visit(0);
  for (const int count : seen)
    EXPECT_EQ(count, 1);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CollideTrianglesSDF)  // NOLINT
{
  // The slab's large face 1 mm into the thin wall's edge, called directly.
  const auto slab = std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(makeSlab(true));
  const SDFTriangleTree tree = makeSDFTriangleTree(slab->getVertices(), triangulateFaces(*slab->getFaces()));
  const auto field = makeWallSDF();
  const Eigen::Isometry3d slab_pose(Eigen::Translation3d(0, 0, 0.009));
  const Eigen::Isometry3d field_pose = Eigen::Isometry3d::Identity();

  ImplicitSDFCollisionConfig config;
  config.contact_margin = 0.01;
  config.max_contacts = 4;
  const std::vector<ImplicitSDFContact> all = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_FALSE(all.empty());
  EXPECT_LE(all.size(), 4U);
  for (std::size_t i = 0; i < all.size(); ++i)
  {
    const ImplicitSDFContact& c = all[i];
    if (i > 0)
    {
      EXPECT_LE(all[i - 1].distance, c.distance);  // nearest first
    }
    EXPECT_LE(c.distance, config.contact_margin);
    EXPECT_NEAR(c.normal.norm(), 1.0, 1e-6);
    // The nearest points are the distance apart, along the normal (from the mesh toward the field).
    EXPECT_TRUE((c.nearest_points[1] - (c.nearest_points[0] + (c.normal * c.distance))).isZero(1e-9));
    EXPECT_NEAR(c.nearest_points[0].z(), -0.001, 1e-9);  // on the slab's face
    for (std::size_t j = 0; j < i; ++j)
      EXPECT_FALSE(all[j].nearest_points[0].isApprox(c.nearest_points[0], 1e-9));  // separate places
  }

  config.max_contacts = 1;
  const std::vector<ImplicitSDFContact> closest = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_EQ(closest.size(), 1U);
  // Both are within the tolerance (0.5 mm) of the field's nearest distance on the face, so of each other.
  EXPECT_NEAR(closest[0].distance, all[0].distance, 0.0005);

  config.stop_at_first_contact = true;
  const std::vector<ImplicitSDFContact> first = collideTrianglesSDF(tree, slab_pose, *field, field_pose, config);
  ASSERT_EQ(first.size(), 1U);
  EXPECT_LE(first[0].distance, config.contact_margin);

  // Clear of the margin, and nowhere near the field's domain: nothing.
  config.stop_at_first_contact = false;
  EXPECT_TRUE(collideTrianglesSDF(tree, Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.05)), *field, field_pose, config)
                  .empty());
  EXPECT_TRUE(
      collideTrianglesSDF(tree, Eigen::Isometry3d(Eigen::Translation3d(5, 0, 0)), *field, field_pose, config).empty());
  EXPECT_TRUE(collideTrianglesSDF(SDFTriangleTree{}, slab_pose, *field, field_pose, config).empty());

  // Invalid input.
  ImplicitSDFCollisionConfig bad = config;
  bad.max_contacts = 0;
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  bad = config;
  bad.contact_margin = -0.001;
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  bad.contact_margin = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, *field, field_pose, bad), std::invalid_argument);  // NOLINT
  Eigen::Isometry3d nan_pose = slab_pose;
  nan_pose.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(collideTrianglesSDF(tree, nan_pose, *field, field_pose, config), std::invalid_argument);  // NOLINT
  const tesseract::geometry::SignedDistanceField stretched(
      field->getDomain(), field->getDimensions(), field->getDistances(), Eigen::Vector3d(1, 2, 1));
  EXPECT_THROW(collideTrianglesSDF(tree, slab_pose, stretched, field_pose, config), std::invalid_argument);  // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletConvexMeshKeepsItsTriangles)  // NOLINT
{
  // Bullet's hull keeps only points; the shape Tesseract builds for a convex mesh also keeps its faces.
  const auto slab = makeSlab(true);
  const auto shape = bullet_internal::createShapePrimitive(slab);
  ASSERT_NE(shape, nullptr);
  const auto* hull = dynamic_cast<const bullet_internal::TesseractConvexHullShape*>(shape->top_level.get());
  ASSERT_NE(hull, nullptr);
  EXPECT_EQ(hull->triangles->get().triangles.size(), 12U);      // 6 quads
  EXPECT_EQ(&hull->triangles->get(), &hull->triangles->get());  // built once
  EXPECT_EQ(hull->getNumPoints(), 8);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, MeshesShareOneLazyTreeAcrossBackends)  // NOLINT
{
  // One tree per mesh, built on first use, shared by Bullet, FCL and their clones; other shapes have none.
  using tesseract::collision::fcl_internal::CollisionObjectWrapper;
  const auto slab = makeSlab(true);
  const tesseract::common::VectorIsometry3d poses{ Eigen::Isometry3d::Identity(), Eigen::Isometry3d::Identity() };
  const CollisionObjectWrapper cow(tesseract::common::LinkId("slab"),
                                   0,
                                   CollisionShapesConst{ slab, std::make_shared<tesseract::geometry::Sphere>(0.1) },
                                   poses);
  ASSERT_NE(cow.getSDFTriangles(0), nullptr);
  EXPECT_EQ(cow.getSDFTriangles(1), nullptr);
  EXPECT_EQ(cow.clone()->getSDFTriangles(0), cow.getSDFTriangles(0));

  const auto shape = bullet_internal::createShapePrimitive(slab);
  ASSERT_NE(shape, nullptr);
  const auto* hull = dynamic_cast<const bullet_internal::TesseractConvexHullShape*>(shape->top_level.get());
  ASSERT_NE(hull, nullptr);
  EXPECT_EQ(hull->triangles.get(), cow.getSDFTriangles(0));
  EXPECT_EQ(cow.getSDFTriangles(0)->get().triangles.size(), 12U);  // 6 quads

  // A copy of the mesh with a nil UUID cannot be told apart from others, so it gets its own tree.
  auto anonymous = std::make_shared<tesseract::geometry::ConvexMesh>(
      *std::static_pointer_cast<const tesseract::geometry::ConvexMesh>(slab));
  anonymous->setUUID(boost::uuids::uuid{});
  EXPECT_NE(SDFTriangleTreeCache::get(anonymous).get(), cow.getSDFTriangles(0));
  EXPECT_THROW(SDFTriangleTreeCache::get(nullptr), std::invalid_argument);  // NOLINT
  EXPECT_THROW(LazySDFTriangleTree(nullptr), std::invalid_argument);        // NOLINT
}

TEST(TesseractCollisionSignedDistanceFieldUnit, BulletFacesFollowTheRequest)  // NOLINT
{
  // FIRST and CLOSEST get one contact per pair; ALL up to its contact limit, else up to four.
  BulletDiscreteBVHManager checker;
  addSlabAndWall(checker, makeSlab(true), makeWallSDF());
  checker.setDefaultCollisionMargin(0.01);
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.009)));
  const auto count = [&checker](const ContactRequest& request) {
    ContactResultMap result;
    checker.contactTest(result, request);
    ContactResultVector contacts;
    result.flattenMoveResults(contacts);
    return contacts.size();
  };
  EXPECT_EQ(count(ContactRequest(ContactTestType::FIRST)), 1U);
  EXPECT_EQ(count(ContactRequest(ContactTestType::CLOSEST)), 1U);
  const std::size_t all = count(ContactRequest(ContactTestType::ALL));
  EXPECT_GT(all, 1U);
  EXPECT_LE(all, 4U);
  ContactRequest limited(ContactTestType::ALL);
  limited.contact_limit = 2;
  EXPECT_LE(count(limited), 2U);
}

TEST(TesseractCollisionSignedDistanceFieldUnit, CoarsenedToleranceStaysBounded)  // NOLINT
{
  // A plate 2 mm under most of the slab's face, so most of the face ties and the search coarsens its
  // tolerance, and a 1 mm thick wall 0.3 mm into the face at the field's domain edge. The slab's side faces
  // lie on the domain's other edges, where the field has no answer. The work there must not coarsen the
  // answer, and the tolerance must stop at its ceiling (4 mm): the wall is reported, at no more than
  // 4 mm deeper than it is.
  const tesseract::geometry::SignedDistanceFunction scene = [](const Eigen::Vector3d& p) {
    const auto box = [&p](const Eigen::Vector3d& centre, const Eigen::Vector3d& half) {
      const Eigen::Vector3d q = (p - centre).cwiseAbs() - half;
      return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
    };
    const double plate = box(Eigen::Vector3d(-0.025, 0, -0.0053), Eigen::Vector3d(0.075, 0.11, 0.003));  // top -2.3 mm
    const double wall = box(Eigen::Vector3d(0.08, 0, -0.0053), Eigen::Vector3d(0.0005, 0.11, 0.0053));   // top 0
    return std::min(plate, wall);
  };
  const auto field = tesseract::geometry::createDiscreteSignedDistanceField(
      scene, Eigen::Vector3d(-0.1, -0.1, -0.01), Eigen::Vector3d(0.081, 0.1, 0.01), Eigen::Vector3i(182, 201, 21));
  for (int m = 0; m < 3; ++m)
  {
    std::unique_ptr<DiscreteContactManager> checker;
    if (m == 0)
      checker = std::make_unique<BulletDiscreteSimpleManager>();
    else if (m == 1)
      checker = std::make_unique<BulletDiscreteBVHManager>();
    else
      checker = std::make_unique<FCLDiscreteBVHManager>();
    SCOPED_TRACE(m);
    addSlabAndWall(*checker, makeSlab(true), field);
    const ContactResultVector contacts = slabOverWall(*checker, -0.0003, 0.005);
    ASSERT_FALSE(contacts.empty());
    EXPECT_LT(contacts.front().distance, 0.0);                     // the wall, not the plate 2 mm away
    EXPECT_GT(contacts.front().distance, -0.0003 - 0.004 - 1e-6);  // within the ceiling
  }
}

TEST(TesseractCollisionSignedDistanceFieldUnit, TriangulateFaces)  // NOLINT
{
  Eigen::VectorXi faces(9);
  faces << 3, 0, 1, 2, 4, 3, 4, 5, 6;
  const std::vector<std::array<int, 3>> triangles = triangulateFaces(faces);
  ASSERT_EQ(triangles.size(), 3U);
  EXPECT_EQ(triangles[1], (std::array<int, 3>{ 3, 4, 5 }));
  EXPECT_EQ(triangles[2], (std::array<int, 3>{ 3, 5, 6 }));

  Eigen::VectorXi truncated(4);
  truncated << 4, 0, 1, 2;
  EXPECT_THROW(triangulateFaces(truncated), std::invalid_argument);  // NOLINT
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
