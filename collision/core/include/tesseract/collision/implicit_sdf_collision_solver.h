/**
 * @file implicit_sdf_collision_solver.h
 * @brief Backend-neutral collision queries between implicit signed-distance shapes.
 *
 * @copyright Copyright (c) 2026, Tesseract Robotics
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
#ifndef TESSERACT_COLLISION_IMPLICIT_SDF_COLLISION_SOLVER_H
#define TESSERACT_COLLISION_IMPLICIT_SDF_COLLISION_SOLVER_H

#include <Eigen/Geometry>
#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

#include <tesseract/common/eigen_types.h>

namespace tesseract::geometry
{
class Geometry;
class PolygonMesh;  // NOLINT(bugprone-forward-declaration-namespace)
class SignedDistanceField;
}  // namespace tesseract::geometry

namespace tesseract::collision
{
/** @brief An implicit shape whose signed-distance queries and bounds are expressed in world coordinates. */
struct ImplicitSDFShape
{
  using DistanceFunction = std::function<double(const Eigen::Vector3d&)>;
  using GradientFunction = std::function<Eigen::Vector3d(const Eigen::Vector3d&)>;

  DistanceFunction distance;
  /** @brief Distance gradient; it may be non-unit or zero at nondifferentiable points. */
  GradientFunction gradient;
  Eigen::AlignedBox3d aabb;

  /** @brief Return whether the shape has all data required by the solver. */
  bool isValid() const;
};

/** @brief Configuration for the multi-start implicit SDF collision solver. */
struct ImplicitSDFCollisionConfig
{
  int initial_sample_count{ 16 };
  int max_iterations{ 20 };
  int max_contacts{ 4 };
  double contact_margin{ 0.0 };
  double minimum_step{ 1e-4 };
  double duplicate_tolerance{ 1e-5 };
  /** @brief Stop at the first contact found within the margin (a yes/no query; @ref collideTrianglesSDF only) */
  bool stop_at_first_contact{ false };
};

/** @brief Contact produced by the implicit SDF collision solver. */
struct ImplicitSDFContact
{
  double distance{ 0.0 };
  Eigen::Vector3d point{ Eigen::Vector3d::Zero() };
  Eigen::Vector3d normal{ Eigen::Vector3d::UnitX() };
  std::array<Eigen::Vector3d, 2> nearest_points{ Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() };
};

/**
 * @brief Find contacts between two implicit signed-distance shapes.
 *
 * This adapts MuJoCo's multi-start SDF collision strategy: deterministic Halton seeds are optimized
 * over the overlap of the shapes' margin-expanded AABBs using a composite collision objective and
 * backtracking gradient descent. Contact distance and nearest points are then recovered by projecting
 * the converged point onto both zero level sets.
 *
 * @param shape0 First implicit shape
 * @param shape1 Second implicit shape
 * @param config Solver configuration
 * @return Contacts with normals directed from @p shape0 toward @p shape1
 * @throws std::invalid_argument If either shape or any solver configuration value is invalid
 */
std::vector<ImplicitSDFContact> collideImplicitSDF(const ImplicitSDFShape& shape0,
                                                   const ImplicitSDFShape& shape1,
                                                   const ImplicitSDFCollisionConfig& config = {});

/**
 * @brief Create a world-coordinate implicit representation of a supported Tesseract geometry.
 *
 * Supported geometries are box, sphere, cylinder, cone, capsule, and signed distance field.
 * This adapter is backend-neutral and is used by the FCL and Bullet backends; a backend may instead
 * wrap its own distance representation in an @ref ImplicitSDFShape and call @ref collideImplicitSDF.
 *
 * @param geometry Geometry to represent
 * @param pose Geometry pose in world coordinates
 * @return A valid implicit shape when the geometry is supported, otherwise an invalid shape
 * @throws std::invalid_argument If the pose or supported geometry data is invalid, or if an SDF has nonuniform scale
 */
ImplicitSDFShape makeImplicitSDFShape(const tesseract::geometry::Geometry& geometry, const Eigen::Isometry3d& pose);

/**
 * @brief A mesh's triangles with a bounding volume hierarchy over them, for @ref collideTrianglesSDF.
 * Build it once per shape with @ref makeSDFTriangleTree.
 */
struct SDFTriangleTree
{
  struct Node
  {
    Eigen::AlignedBox3d box;  ///< Bounds of the node's triangles, in the mesh frame
    int first{ 0 };           ///< A leaf's first triangle
    int count{ 0 };           ///< A leaf's triangle count; 0 for an inner node
    int left{ -1 };           ///< An inner node's children
    int right{ -1 };
  };

  std::shared_ptr<const tesseract::common::VectorVector3d> vertices;
  std::vector<std::array<int, 3>> triangles;  ///< Ordered so each leaf's triangles are contiguous
  std::vector<Node> nodes;                    ///< The root first; empty for a mesh without triangles
};

/**
 * @brief Build the tree @ref collideTrianglesSDF searches.
 * @param vertices Mesh vertices, in the mesh frame
 * @param triangles Triangles, as indices into @p vertices (see @ref triangulateFaces)
 * @throws std::invalid_argument If @p vertices is null or a triangle index is out of range
 */
SDFTriangleTree makeSDFTriangleTree(std::shared_ptr<const tesseract::common::VectorVector3d> vertices,
                                    std::vector<std::array<int, 3>> triangles);

/**
 * @brief A mesh's @ref SDFTriangleTree, built on first use and kept. Thread-safe.
 *
 * Contact managers build their shapes whenever an environment changes. Keeping one of these beside a
 * mesh shape, rather than the tree itself, means only meshes actually checked against a signed distance
 * field pay to build one.
 */
class LazySDFTriangleTree
{
public:
  /** @throws std::invalid_argument If @p mesh is null */
  explicit LazySDFTriangleTree(std::shared_ptr<const tesseract::geometry::PolygonMesh> mesh);

  /** @brief The mesh's tree, built by the first call */
  const SDFTriangleTree& get() const;

private:
  std::shared_ptr<const tesseract::geometry::PolygonMesh> mesh_;
  mutable std::once_flag built_;
  mutable std::unique_ptr<const SDFTriangleTree> tree_;
};

/**
 * @brief Hands out one @ref LazySDFTriangleTree per mesh content (by content hash) while any holder lives, so every
 * contact manager and backend checking the same mesh shares one tree. Backends fetch it when they build a
 * shape, never during a check. Thread-safe.
 */
class SDFTriangleTreeCache
{
public:
  /**
   * @brief The tree holder for @p mesh, created on the first request; meshes with equal content hashes share one.
   * @throws std::invalid_argument If @p mesh is null
   */
  static std::shared_ptr<const LazySDFTriangleTree>
  get(const std::shared_ptr<const tesseract::geometry::PolygonMesh>& mesh);
};

/**
 * @brief Find contacts between the surface of a triangle mesh (a convex hull or any mesh) and a signed
 * distance field.
 *
 * Every point of every triangle is accounted for, not only the vertices. A region (a node of the
 * tree, or a piece of a triangle) is read at its centre c, at radius r: a signed distance is
 * 1-Lipschitz, so nothing in the region is nearer than sdf(c) - r. A region that cannot come within the
 * margin, or beat the contacts already held, is dropped, as is one where the field has no answer at
 * all (@ref tesseract::geometry::SignedDistanceField::mayAnswerIn). Where the field has no answer at a
 * region's centre (past a narrow band, or a gap in the data) nothing is assumed about the surface: the
 * region is searched wherever the field could answer in it. Otherwise a region is split, nearest
 * first, down to pieces of half a field voxel or 0.5 mm, whichever is smaller (the tolerance); such a
 * piece is a contact at distance sdf(c) - r. So every contact within the margin that the field can see
 * is found, and the nearest distance reported is within the tolerance of the field's own, either way.
 *
 * With @c stop_at_first_contact the search ends at the first contact. Where many pieces tie (a large
 * face lying flat against a surface needs about its area / tolerance^2 reads to settle), the tolerance
 * doubles after every ten thousand reads the field answers, up to 4 mm: nothing is missed, and distances
 * are coarser but never off by more than the tolerance reached. A piece whose centre the field cannot
 * answer is never taken whole at the coarser tolerance unless the field still bounds it off the surface
 * (past a narrow band); beside a gap or at the domain's edge it is searched down to half a voxel.
 *
 * @note This assumes the field is a true distance (1-Lipschitz). A sampled field is one only
 * approximately, between and near its samples.
 *
 * @param tree The mesh (see @ref makeSDFTriangleTree)
 * @param mesh_pose Mesh frame in world coordinates
 * @param field The signed distance field (uniformly scaled)
 * @param field_pose Field frame in world coordinates
 * @param config Only @c contact_margin, @c max_contacts and @c stop_at_first_contact are used
 * @return Up to @c max_contacts contacts, nearest first, with normals directed from the mesh toward the field
 * @throws std::invalid_argument If the configuration, a pose or the field's scale is invalid
 */
std::vector<ImplicitSDFContact> collideTrianglesSDF(const SDFTriangleTree& tree,
                                                    const Eigen::Isometry3d& mesh_pose,
                                                    const tesseract::geometry::SignedDistanceField& field,
                                                    const Eigen::Isometry3d& field_pose,
                                                    const ImplicitSDFCollisionConfig& config = {});

/**
 * @brief Split Tesseract polygon faces (each a vertex count followed by that many indices) into
 * triangles, as fans.
 * @throws std::invalid_argument If a face is malformed
 */
std::vector<std::array<int, 3>> triangulateFaces(const Eigen::VectorXi& faces);

}  // namespace tesseract::collision

#endif  // TESSERACT_COLLISION_IMPLICIT_SDF_COLLISION_SOLVER_H
