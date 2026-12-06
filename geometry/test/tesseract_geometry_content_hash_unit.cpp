#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <atomic>
#include <cmath>
#include <memory>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>
#include <boost/uuid/random_generator.hpp>
#include <octomap/octomap.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/serialization.h>
#include <tesseract/geometry/cereal_serialization.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/mesh_parser.h>
#include <tesseract/geometry/impl/octree_utils.h>

using namespace tesseract::geometry;

namespace
{
/** @brief A ring of quads in memory, large enough that hashing is not instantaneous */
std::pair<std::shared_ptr<tesseract::common::VectorVector3d>, std::shared_ptr<Eigen::VectorXi>>
makeTriangles(int segments = 64)
{
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  auto faces = std::make_shared<Eigen::VectorXi>(segments * 8);
  for (int i = 0; i < segments; ++i)
  {
    const double a = 2.0 * M_PI * i / segments;
    vertices->emplace_back(std::cos(a), std::sin(a), 0);
    vertices->emplace_back(std::cos(a), std::sin(a), 1);
  }
  const int n = 2 * segments;
  for (int i = 0; i < segments; ++i)
  {
    const int v0 = 2 * i;
    const int v1 = (2 * i + 2) % n;
    const Eigen::Index row = 8 * static_cast<Eigen::Index>(i);
    (*faces).segment<4>(row) << 3, v0, v1, v0 + 1;
    (*faces).segment<4>(row + 4) << 3, v1, v1 + 1, v0 + 1;
  }
  return { vertices, faces };
}

/** @brief A geometry type that does not override computeContentHash() */
class OpaqueGeometry : public Geometry
{
public:
  OpaqueGeometry() : Geometry(GeometryType::UNINITIALIZED) {}
  Geometry::Ptr clone() const override { return std::make_shared<OpaqueGeometry>(); }
};

std::shared_ptr<const octomap::OcTree> makeOctree(const PointCloud& cloud)
{
  return createOctree(cloud, 0.1, false, false);
}

PointCloud makeCloud()
{
  PointCloud cloud;
  for (int i = 0; i < 10; ++i)
    cloud.addPoint(0.1 * i, 0.05 * i, -0.02 * i);
  return cloud;
}
}  // namespace

TEST(TesseractGeometryContentHashUnit, ContentHashValue)  // NOLINT
{
  const ContentHash a{ 0x0123456789abcdefULL, 0xfedcba9876543210ULL };
  EXPECT_EQ(a.toString(), "fedcba98765432100123456789abcdef");
  EXPECT_EQ(ContentHash{}.toString(), std::string(32, '0'));
  EXPECT_EQ(a, (ContentHash{ 0x0123456789abcdefULL, 0xfedcba9876543210ULL }));
  EXPECT_NE(a, (ContentHash{ 0x0123456789abcdefULL, 0 }));
  EXPECT_TRUE((ContentHash{ 5, 0 }) < (ContentHash{ 0, 1 }));  // ordered by the high word first
  EXPECT_FALSE((ContentHash{ 0, 1 }) < (ContentHash{ 5, 0 }));

  std::unordered_set<ContentHash> set{ a, a, ContentHash{} };
  EXPECT_EQ(set.size(), 2U);
}

TEST(TesseractGeometryContentHashUnit, Hasher)  // NOLINT
{
  // Deterministic, and the framing distinguishes how the same bytes were split.
  const auto hash = [](const std::vector<double>& a, const std::vector<double>& b) {
    ContentHasher hasher;
    hasher.addRange(a).addRange(b);
    return hasher.digest();
  };
  EXPECT_EQ(hash({ 1, 2 }, { 3 }), hash({ 1, 2 }, { 3 }));
  EXPECT_NE(hash({ 1, 2 }, { 3 }), hash({ 1 }, { 2, 3 }));

  // Scalars are hashed by value: -0.0 and 0.0 are the same parameter.
  ContentHasher zero;
  ContentHasher negative_zero;
  EXPECT_EQ(zero.add(0.0).digest(), negative_zero.add(-0.0).digest());

  // digest() leaves the hasher usable.
  ContentHasher hasher;
  hasher.add(1);
  const ContentHash first = hasher.digest();
  EXPECT_EQ(hasher.digest(), first);
  hasher.add(2);
  EXPECT_NE(hasher.digest(), first);
}

TEST(TesseractGeometryContentHashUnit, Primitives)  // NOLINT
{
  // Equal parameters, separately constructed: equal hashes, despite different UUIDs.
  EXPECT_NE(Box(1, 2, 3).getUUID(), Box(1, 2, 3).getUUID());
  EXPECT_EQ(Box(1, 2, 3).getContentHash(), Box(1, 2, 3).getContentHash());
  EXPECT_EQ(Sphere(0.5).getContentHash(), Sphere(0.5).getContentHash());
  EXPECT_EQ(Cylinder(1, 2).getContentHash(), Cylinder(1, 2).getContentHash());
  EXPECT_EQ(Capsule(1, 2).getContentHash(), Capsule(1, 2).getContentHash());
  EXPECT_EQ(Cone(1, 2).getContentHash(), Cone(1, 2).getContentHash());
  EXPECT_EQ(Plane(1, 2, 3, 4).getContentHash(), Plane(1, 2, 3, 4).getContentHash());

  // Any parameter changed: different hashes.
  EXPECT_NE(Box(1, 2, 3).getContentHash(), Box(1, 2, 3.0000001).getContentHash());
  EXPECT_NE(Box(1, 2, 3).getContentHash(), Box(3, 2, 1).getContentHash());
  EXPECT_NE(Sphere(0.5).getContentHash(), Sphere(0.6).getContentHash());
  EXPECT_NE(Cylinder(1, 2).getContentHash(), Cylinder(2, 1).getContentHash());
  EXPECT_NE(Plane(1, 2, 3, 4).getContentHash(), Plane(1, 2, 3, 5).getContentHash());

  // Same parameters, different types: different hashes.
  EXPECT_NE(Cylinder(1, 2).getContentHash(), Capsule(1, 2).getContentHash());
  EXPECT_NE(Cylinder(1, 2).getContentHash(), Cone(1, 2).getContentHash());
  EXPECT_NE(Capsule(1, 2).getContentHash(), Cone(1, 2).getContentHash());

  // The UUID is identity, not content.
  Box box(1, 2, 3);
  const ContentHash before = box.getContentHash();
  box.setUUID(boost::uuids::random_generator()());
  EXPECT_EQ(box.getContentHash(), before);
}

TEST(TesseractGeometryContentHashUnit, MeshInMemory)  // NOLINT
{
  auto [vertices, faces] = makeTriangles();
  const Mesh mesh(vertices, faces);

  // The same data, in separate buffers.
  auto vertices_copy = std::make_shared<tesseract::common::VectorVector3d>(*vertices);
  auto faces_copy = std::make_shared<Eigen::VectorXi>(*faces);
  EXPECT_EQ(Mesh(vertices_copy, faces_copy).getContentHash(), mesh.getContentHash());

  // One vertex moved by one ulp.
  auto moved = std::make_shared<tesseract::common::VectorVector3d>(*vertices);
  (*moved)[7].z() = std::nextafter((*moved)[7].z(), 2.0);
  EXPECT_NE(Mesh(moved, faces).getContentHash(), mesh.getContentHash());

  // One face rewound.
  auto rewound = std::make_shared<Eigen::VectorXi>(*faces);
  std::swap((*rewound)(1), (*rewound)(2));
  EXPECT_NE(Mesh(vertices, rewound).getContentHash(), mesh.getContentHash());

  // Scale.
  EXPECT_NE(Mesh(vertices, faces, nullptr, Eigen::Vector3d(1, 1, 2)).getContentHash(), mesh.getContentHash());

  // The same data as another mesh type.
  EXPECT_NE(ConvexMesh(vertices, faces).getContentHash(), mesh.getContentHash());
  EXPECT_NE(PolygonMesh(vertices, faces).getContentHash(), mesh.getContentHash());
  EXPECT_NE(ConvexMesh(vertices, faces).getContentHash(), PolygonMesh(vertices, faces).getContentHash());

  // Provenance and appearance are not content.
  tesseract::common::GeneralResourceLocator locator;
  auto resource = locator.locateResource("package://tesseract/support/meshes/box_2m.stl");
  auto normals = std::make_shared<tesseract::common::VectorVector3d>(vertices->size(), Eigen::Vector3d::UnitZ());
  auto colors = std::make_shared<tesseract::common::VectorVector4d>(vertices->size(), Eigen::Vector4d::Ones());
  auto material = std::make_shared<MeshMaterial>(Eigen::Vector4d(1, 0, 0, 1), 0.5, 0.5, Eigen::Vector4d::Zero());
  EXPECT_EQ(Mesh(vertices, faces, resource, Eigen::Vector3d(1, 1, 1), normals, colors, material).getContentHash(),
            mesh.getContentHash());

  ConvexMesh convex(vertices, faces);
  const ContentHash convex_hash = convex.getContentHash();
  convex.setCreationMethod(ConvexMesh::CONVERTED);
  EXPECT_EQ(convex.getContentHash(), convex_hash);
}

TEST(TesseractGeometryContentHashUnit, MeshFromFile)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  const std::string url = "package://tesseract/support/meshes/sphere_p25m.stl";
  auto first = createMeshFromResource<Mesh>(locator.locateResource(url));
  auto second = createMeshFromResource<Mesh>(locator.locateResource(url));
  ASSERT_EQ(first.size(), 1U);
  ASSERT_EQ(second.size(), 1U);
  EXPECT_NE(first.front()->getUUID(), second.front()->getUUID());
  EXPECT_NE(first.front()->getVertices(), second.front()->getVertices());  // separate buffers
  EXPECT_EQ(first.front()->getContentHash(), second.front()->getContentHash());

  // Loaded at another scale.
  auto scaled = createMeshFromResource<Mesh>(locator.locateResource(url), Eigen::Vector3d(2, 2, 2));
  ASSERT_EQ(scaled.size(), 1U);
  EXPECT_NE(scaled.front()->getContentHash(), first.front()->getContentHash());

  // Rebuilt in memory from the loaded data: the same content as the file.
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>(*first.front()->getVertices());
  auto faces = std::make_shared<Eigen::VectorXi>(*first.front()->getFaces());
  EXPECT_EQ(Mesh(vertices, faces).getContentHash(), first.front()->getContentHash());

  // A different file.
  auto other = createMeshFromResource<Mesh>(locator.locateResource("package://tesseract/support/meshes/box_2m.stl"));
  ASSERT_EQ(other.size(), 1U);
  EXPECT_NE(other.front()->getContentHash(), first.front()->getContentHash());
}

TEST(TesseractGeometryContentHashUnit, CopiesAndClones)  // NOLINT
{
  auto [vertices, faces] = makeTriangles();
  std::vector<Geometry::Ptr> geometries{ std::make_shared<Box>(1, 2, 3),
                                         std::make_shared<Sphere>(0.25),
                                         std::make_shared<Cylinder>(1, 2),
                                         std::make_shared<Capsule>(1, 2),
                                         std::make_shared<Cone>(1, 2),
                                         std::make_shared<Plane>(0, 0, 1, 0),
                                         std::make_shared<Mesh>(vertices, faces),
                                         std::make_shared<ConvexMesh>(vertices, faces),
                                         std::make_shared<PolygonMesh>(vertices, faces),
                                         std::make_shared<Octree>(makeOctree(makeCloud()), OctreeSubType::BOX) };
  for (const auto& geometry : geometries)
  {
    // A clone made before the hash is computed, and one made after.
    Geometry::Ptr early = geometry->clone();
    const ContentHash hash = geometry->getContentHash();
    Geometry::Ptr late = geometry->clone();
    EXPECT_NE(early->getUUID(), geometry->getUUID());
    EXPECT_EQ(early->getContentHash(), hash) << GeometryTypeStrings[static_cast<std::size_t>(geometry->getType())];
    EXPECT_EQ(late->getContentHash(), hash) << GeometryTypeStrings[static_cast<std::size_t>(geometry->getType())];
    EXPECT_EQ(geometry->getContentHash(), hash);  // stable on repeated calls
  }

  // Copy construction and assignment carry the cached value, and agree with a fresh computation.
  Box box(1, 2, 3);
  const ContentHash hash = box.getContentHash();
  Box copy(box);  // NOLINT(performance-unnecessary-copy-initialization)
  EXPECT_EQ(copy.getContentHash(), hash);
  Box assigned(4, 5, 6);
  EXPECT_NE(assigned.getContentHash(), hash);
  assigned = box;
  EXPECT_EQ(assigned.getContentHash(), hash);
}

TEST(TesseractGeometryContentHashUnit, AssignmentAndMove)  // NOLINT
{
  // Copy assignment from a geometry whose hash is not computed drops the target's cached hash
  Box target(4, 5, 6);
  const ContentHash old_hash = target.getContentHash();
  const Box source(1, 2, 3);
  target = source;
  EXPECT_NE(target.getContentHash(), old_hash);
  EXPECT_EQ(target.getContentHash(), Box(1, 2, 3).getContentHash());

  // Self-assignment keeps it
  const ContentHash hash = target.getContentHash();
  const Box& alias = target;
  target = alias;
  EXPECT_EQ(target.getContentHash(), hash);

  // Moves carry a computed hash, and a move from a geometry without one drops the target's
  OpaqueGeometry hashed;
  const ContentHash opaque_hash = hashed.getContentHash();
  OpaqueGeometry moved(std::move(hashed));
  EXPECT_EQ(moved.getContentHash(), opaque_hash);

  OpaqueGeometry unhashed;
  const ContentHash unhashed_hash = OpaqueGeometry(unhashed).getContentHash();  // a copy, so unhashed stays cold
  moved = std::move(unhashed);
  EXPECT_EQ(moved.getContentHash(), unhashed_hash);
  EXPECT_NE(unhashed_hash, opaque_hash);

  OpaqueGeometry move_assigned;
  move_assigned = std::move(moved);
  EXPECT_EQ(move_assigned.getContentHash(), unhashed_hash);
}

TEST(TesseractGeometryContentHashUnit, EmptyGeometries)  // NOLINT
{
  // Default-constructed meshes and octrees, as a deserializer makes them before reading, hash without data
  const Mesh mesh;
  const Octree octree;
  EXPECT_EQ(mesh.getContentHash(), Mesh().getContentHash());
  auto [vertices, faces] = makeTriangles(8);
  EXPECT_NE(mesh.getContentHash(), Mesh(vertices, faces).getContentHash());
  EXPECT_EQ(octree.getContentHash(), Octree().getContentHash());
  EXPECT_NE(octree.getContentHash(), Octree(makeOctree(makeCloud()), OctreeSubType::BOX).getContentHash());
}

TEST(TesseractGeometryContentHashUnit, SerializationRoundTrip)  // NOLINT
{
  // The hash is not serialized: a deserialized geometry computes it again, to the same value.
  tesseract::common::GeneralResourceLocator locator;
  auto mesh = createMeshFromResource<Mesh>(locator.locateResource("package://tesseract/support/meshes/sphere_p25m.stl"))
                  .front();
  const std::vector<Geometry::Ptr> geometries{ std::make_shared<Box>(1, 2, 3), mesh };
  for (const auto& geometry : geometries)
  {
    const std::vector<std::uint8_t> data =
        tesseract::common::Serialization::toArchiveBinaryData<Geometry::Ptr>(geometry, "geometry");
    auto restored = tesseract::common::Serialization::fromArchiveBinaryData<Geometry::Ptr>(data, "geometry");
    EXPECT_EQ(restored->getContentHash(), geometry->getContentHash());
  }
}

TEST(TesseractGeometryContentHashUnit, CompoundMesh)  // NOLINT
{
  auto [vertices, faces] = makeTriangles(16);
  auto [vertices2, faces2] = makeTriangles(24);
  const auto make = [](const auto& v1, const auto& f1, const auto& v2, const auto& f2) {
    return CompoundMesh(std::vector<std::shared_ptr<PolygonMesh>>{ std::make_shared<PolygonMesh>(v1, f1),
                                                                   std::make_shared<PolygonMesh>(v2, f2) });
  };
  EXPECT_EQ(make(vertices, faces, vertices2, faces2).getContentHash(),
            make(vertices, faces, vertices2, faces2).getContentHash());
  EXPECT_NE(make(vertices, faces, vertices2, faces2).getContentHash(),
            make(vertices2, faces2, vertices, faces).getContentHash());  // order is content
  EXPECT_NE(make(vertices, faces, vertices2, faces2).getContentHash(),
            make(vertices, faces, vertices, faces).getContentHash());
}

TEST(TesseractGeometryContentHashUnit, Octree)  // NOLINT
{
  const PointCloud cloud = makeCloud();
  const Octree octree(makeOctree(cloud), OctreeSubType::BOX);
  EXPECT_EQ(Octree(makeOctree(cloud), OctreeSubType::BOX).getContentHash(), octree.getContentHash());
  EXPECT_NE(Octree(makeOctree(cloud), OctreeSubType::SPHERE_INSIDE).getContentHash(), octree.getContentHash());

  PointCloud more = cloud;
  more.addPoint(-1, -1, -1);
  EXPECT_NE(Octree(makeOctree(more), OctreeSubType::BOX).getContentHash(), octree.getContentHash());

  auto threshold = std::make_shared<octomap::OcTree>(*makeOctree(cloud));
  threshold->setOccupancyThres(0.9);
  EXPECT_NE(Octree(threshold, OctreeSubType::BOX).getContentHash(), octree.getContentHash());
}

TEST(TesseractGeometryContentHashUnit, SignedDistanceField)  // NOLINT
{
  const Eigen::AlignedBox3d domain(Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 1));
  const Eigen::Vector3i dimensions(3, 3, 3);
  std::vector<double> distances(27);
  for (std::size_t i = 0; i < distances.size(); ++i)
    distances[i] = 0.1 * static_cast<double>(i) - 1.0;

  const SignedDistanceField field(domain, dimensions, distances);
  EXPECT_EQ(SignedDistanceField(domain, dimensions, distances).getContentHash(), field.getContentHash());

  std::vector<double> changed = distances;
  changed[13] += 1e-9;
  EXPECT_NE(SignedDistanceField(domain, dimensions, changed).getContentHash(), field.getContentHash());
  EXPECT_NE(SignedDistanceField(domain, dimensions, distances, Eigen::Vector3d::Constant(2)).getContentHash(),
            field.getContentHash());
  EXPECT_NE(SignedDistanceField(
                Eigen::AlignedBox3d(Eigen::Vector3d(-1, -1, -1), Eigen::Vector3d(1, 1, 2)), dimensions, distances)
                .getContentHash(),
            field.getContentHash());

  // Changing how the field is read changes its content, and drops a cached hash.
  SignedDistanceField tricubic(domain, dimensions, distances);
  EXPECT_EQ(tricubic.getContentHash(), field.getContentHash());
  tricubic.setInterpolation(SignedDistanceFieldInterpolation::TRICUBIC);
  const ContentHash tricubic_hash = tricubic.getContentHash();
  EXPECT_NE(tricubic_hash, field.getContentHash());
  tricubic.setGradientInterpolation(SignedDistanceFieldInterpolation::TRILINEAR);
  EXPECT_NE(tricubic.getContentHash(), tricubic_hash);
  EXPECT_NE(tricubic.getContentHash(), field.getContentHash());
  EXPECT_EQ(tricubic.clone()->getContentHash(), tricubic.getContentHash());

  // A function-backed field answers from its function, which cannot be compared: its hash is its identity.
  const BatchedSignedDistanceFunction sampler = [](const std::vector<Eigen::Vector3d>& points) {
    std::vector<double> out;
    out.reserve(points.size());
    for (const auto& p : points)
      out.push_back(p.norm() - 0.5);
    return out;
  };
  SignedDistanceField lazy(domain, dimensions, sampler);
  SignedDistanceField lazy_twin(domain, dimensions, sampler);
  EXPECT_NE(lazy.getContentHash(), lazy_twin.getContentHash());
  EXPECT_EQ(lazy.getContentHash(), lazy.getContentHash());
  EXPECT_FALSE(lazy.isDiscretized());  // hashing does not sample the function
  const ContentHash lazy_hash = lazy.getContentHash();
  lazy.setUUID(lazy_twin.getUUID());
  EXPECT_NE(lazy.getContentHash(), lazy_hash);
  EXPECT_EQ(lazy.getContentHash(), lazy_twin.getContentHash());

  // A sparse field: its grid, read twice.
  const std::vector<std::uint8_t> nvdb = writeSignedDistanceFieldNVDB(field);
  auto sparse = readSparseSignedDistanceFieldNVDB(nvdb, 0.0);
  ASSERT_TRUE(sparse->isSparse());
  EXPECT_EQ(readSparseSignedDistanceFieldNVDB(nvdb, 0.0)->getContentHash(), sparse->getContentHash());
  EXPECT_NE(sparse->getContentHash(), field.getContentHash());
  EXPECT_NE(readSparseSignedDistanceFieldNVDB(nvdb, 0.5)->getContentHash(), sparse->getContentHash());
  EXPECT_NE(readSparseSignedDistanceFieldNVDB(nvdb, 0.0, Eigen::Vector3d::Constant(2))->getContentHash(),
            sparse->getContentHash());
  EXPECT_EQ(sparse->clone()->getContentHash(), sparse->getContentHash());
  std::vector<double> other = distances;
  other[13] += 0.25;  // NanoVDB stores floats: a change that survives the conversion
  EXPECT_NE(readSparseSignedDistanceFieldNVDB(
                writeSignedDistanceFieldNVDB(SignedDistanceField(domain, dimensions, other)), 0.0)
                ->getContentHash(),
            sparse->getContentHash());

  // A multi-level field: its levels, in order.
  auto coarse = readSparseSignedDistanceFieldNVDB(nvdb, 0.0);
  const SignedDistanceField levels(std::vector<SignedDistanceField::ConstPtr>{ sparse, coarse });
  EXPECT_EQ(SignedDistanceField(std::vector<SignedDistanceField::ConstPtr>{ coarse, sparse }).getContentHash(),
            levels.getContentHash());  // the two levels hold equal grids
  EXPECT_NE(levels.getContentHash(), sparse->getContentHash());
}

TEST(TesseractGeometryContentHashUnit, IdentityFallback)  // NOLINT
{
  // A geometry type without its own content definition hashes its identity: never a false match.
  OpaqueGeometry a;
  OpaqueGeometry b;
  EXPECT_NE(a.getContentHash(), b.getContentHash());
  const ContentHash before = a.getContentHash();
  EXPECT_EQ(a.getContentHash(), before);
  a.setUUID(b.getUUID());
  EXPECT_EQ(a.getContentHash(), b.getContentHash());
}

TEST(TesseractGeometryContentHashUnit, ConcurrentFirstUse)  // NOLINT
{
  auto [vertices, faces] = makeTriangles(20000);
  const ContentHash expected = Mesh(vertices, faces).getContentHash();

  for (int round = 0; round < 20; ++round)
  {
    const auto mesh = std::make_shared<const Mesh>(vertices, faces);
    constexpr int thread_count = 16;
    std::vector<ContentHash> results(thread_count);
    std::atomic<int> waiting{ thread_count };
    std::vector<std::thread> threads;
    threads.reserve(thread_count);
    for (int t = 0; t < thread_count; ++t)
    {
      threads.emplace_back([&, t] {
        --waiting;
        while (waiting.load() > 0)
          std::this_thread::yield();  // release all threads at once
        for (int i = 0; i < 100; ++i)
          results[static_cast<std::size_t>(t)] = mesh->getContentHash();
      });
    }
    for (auto& thread : threads)
      thread.join();
    for (const ContentHash& result : results)
      EXPECT_EQ(result, expected);
  }
}
