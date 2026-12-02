/**
 * @page convex_mesh_sdf_example Convex Mesh vs Signed Distance Field Example
 *
 * @section convex_mesh_sdf_example_overview Overview
 *
 * A signed distance field (SDF) stores, for every point of a volume, how far the nearest surface is
 * (negative inside). It answers one question: "how far is this point from the surface?". It holds no
 * shapes, so checking a mesh against it means deciding which points of the mesh to ask about.
 *
 * Checking only a mesh's vertices misses any feature of the field narrower than the gap between
 * them: a thin wall pressed into the middle of a large flat face reads as clear. A convex hull keeps
 * as few vertices as it can, so its faces are often large. Tesseract instead checks every point of
 * the mesh's surface, splitting its faces only where the field is near, so a contact anywhere on a
 * face is found.
 *
 * This example builds the hard case: a 200 x 200 x 20 mm slab whose only vertices are its 8 corners,
 * and a 1 mm thick wall whose edge meets the middle of the slab's large face, 100 mm from any corner.
 *

 * @section convex_mesh_sdf_example_concepts Key Concepts
 *
 * - **Signed distance field**: @ref tesseract::geometry::SignedDistanceField, dense (sampled on a
 *   grid), backed by a function, or sparse (a NanoVDB grid, often a narrow band around the surface).
 * - **Narrow band**: a sparse field that stores distances only near the surface. Past its band clamp it
 *   knows only "at least this far". @ref tesseract::geometry::SignedDistanceField::getDistanceLowerBound
 *   tells that apart from having no data at all, and
 *   @ref tesseract::geometry::SignedDistanceField::mayAnswerIn says whether a region holds any answer.
 * - **Contact test type**: `FIRST` stops at the first contact, `CLOSEST` reports the nearest, and
 *   `ALL` reports up to the request's contact limit (four by default) for each pair.
 * - **Tolerance**: a reported distance is within half a field voxel or 0.5 mm, whichever is smaller,
 *   of the field's own nearest distance on the mesh (up to 4 mm in the expensive case under Notes).
 *
 * @section convex_mesh_sdf_example_field Building the field
 *
 * A dense field of a 1 mm thick wall in the plane x = 0, sampled at 1 mm around the middle of its top
 * edge (z = 0):
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_field
 *
 * @section convex_mesh_sdf_example_mesh Building the convex mesh
 *
 * A slab with only its 8 corners as vertices. Its large faces are two triangles each:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_mesh
 *
 * @section convex_mesh_sdf_example_manager Checking through a contact manager
 *
 * Add both as collision objects, as with any other geometry:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_manager
 *
 * Press the wall's edge 1 mm into the middle of the slab's face, then hold the face 3 mm above it:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_contact
 *
 * @section convex_mesh_sdf_example_request Choosing what to ask for
 *
 * A yes/no check is cheapest with `FIRST`; `ALL` returns several contacts at separate places:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_request
 *
 * @section convex_mesh_sdf_example_band Narrow-band fields
 *
 * Store the same wall as a sparse narrow band clamped at 3 mm. Past the clamp the field says only
 * "at least 3 mm away"; where it has no data it says nothing:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_band
 *
 * @section convex_mesh_sdf_example_direct Calling the face search directly
 *
 * Without a contact manager, build the mesh's triangle tree once and search it against the field:
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_direct
 *
 * @section convex_mesh_sdf_example_notes Notes
 *
 * - The search assumes the field is a true distance: it changes no faster than distance itself.
 *   A sampled field is one only approximately, between and near its samples.
 * - Its cost grows with how much of the mesh lies near the field. A large face lying flat against a
 *   surface within the margin is the expensive case; the search then doubles its tolerance after every
 *   ten thousand reads the field answers, up to 4 mm. Nothing is missed, but distances are coarser.
 * - The Bullet and FCL discrete managers both use it for meshes and convex meshes against a field.
 *
 * @section convex_mesh_sdf_example_full_code Full source code
 *
 * @snippet convex_mesh_sdf_example.cpp convex_mesh_sdf_example_full_source
 */

//! [convex_mesh_sdf_example_full_source]
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <memory>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/logging.h>
#include <tesseract/collision/bullet/bullet_discrete_bvh_manager.h>
#include <tesseract/collision/implicit_sdf_collision_solver.h>
#include <tesseract/geometry/geometries.h>
#include <tesseract/geometry/impl/signed_distance_field_utils.h>

using namespace tesseract::collision;
using namespace tesseract::geometry;

namespace
{
/** @brief Signed distance to a 1 mm thick wall in the plane x = 0, its top edge along y at z = 0. */
double wall(const Eigen::Vector3d& p)
{
  const Eigen::Vector3d q = (p - Eigen::Vector3d(0, 0, -0.05)).cwiseAbs() - Eigen::Vector3d(0.0005, 0.1, 0.05);
  return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

/** @brief The contacts a query of @p type reports. */
ContactResultVector check(DiscreteContactManager& checker, ContactTestType type)
{
  ContactResultMap result;
  checker.contactTest(result, ContactRequest(type));
  ContactResultVector contacts;
  result.flattenMoveResults(contacts);
  return contacts;
}
}  // namespace

int main(int /*argc*/, char** /*argv*/)
{
  //! [convex_mesh_sdf_example_field]
  const SignedDistanceFunction wall_function = [](const Eigen::Vector3d& p) { return wall(p); };
  SignedDistanceField::Ptr field = createDiscreteSignedDistanceField(
      wall_function, Eigen::Vector3d::Constant(-0.03), Eigen::Vector3d::Constant(0.03), Eigen::Vector3i::Constant(61));
  //! [convex_mesh_sdf_example_field]

  //! [convex_mesh_sdf_example_mesh]
  auto vertices = std::make_shared<tesseract::common::VectorVector3d>();
  for (const double x : { -0.1, 0.1 })
    for (const double y : { -0.1, 0.1 })
      for (const double z : { -0.01, 0.01 })
        vertices->emplace_back(x, y, z);
  // Six quads, each written as its vertex count followed by its vertex indices.
  auto faces = std::make_shared<Eigen::VectorXi>(30);
  *faces << 4, 0, 1, 3, 2, 4, 4, 6, 7, 5, 4, 0, 4, 5, 1, 4, 2, 3, 7, 6, 4, 0, 2, 6, 4, 4, 1, 5, 7, 3;
  auto slab = std::make_shared<ConvexMesh>(vertices, faces);
  //! [convex_mesh_sdf_example_mesh]

  //! [convex_mesh_sdf_example_manager]
  BulletDiscreteBVHManager checker;
  const tesseract::common::VectorIsometry3d identity{ Eigen::Isometry3d::Identity() };
  checker.addCollisionObject("wall_link", 0, CollisionShapesConst{ field }, identity);
  checker.addCollisionObject("slab_link", 0, CollisionShapesConst{ slab }, identity);
  checker.setActiveCollisionObjects({ "wall_link", "slab_link" });
  checker.setDefaultCollisionMargin(0.005);
  checker.setCollisionObjectsTransform("wall_link", Eigen::Isometry3d::Identity());
  //! [convex_mesh_sdf_example_manager]

  //! [convex_mesh_sdf_example_contact]
  // The slab's bottom face 1 mm below the wall's edge: the edge is 1 mm into the face's middle.
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.009)));
  ContactResultVector contacts = check(checker, ContactTestType::CLOSEST);
  TESSERACT_LOG_INFO("Edge 1 mm into the face: {} contact(s), distance {:.2f} mm (negative: penetrating)",
                     contacts.size(),
                     contacts.empty() ? 0.0 : contacts.front().distance * 1e3);

  // The face 3 mm above the edge: a 3 mm separation, within the 5 mm margin.
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.013)));
  contacts = check(checker, ContactTestType::CLOSEST);
  TESSERACT_LOG_INFO("Face 3 mm above the edge: distance {:.2f} mm",
                     contacts.empty() ? 0.0 : contacts.front().distance * 1e3);
  //! [convex_mesh_sdf_example_contact]

  //! [convex_mesh_sdf_example_request]
  checker.setCollisionObjectsTransform("slab_link", Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.009)));
  TESSERACT_LOG_INFO("FIRST: {} contact(s); ALL: {} contact(s)",
                     check(checker, ContactTestType::FIRST).size(),
                     check(checker, ContactTestType::ALL).size());
  //! [convex_mesh_sdf_example_request]

  //! [convex_mesh_sdf_example_band]
  const SignedDistanceFunction band_function = [](const Eigen::Vector3d& p) {
    return std::clamp(wall(p), -0.003, 0.003);
  };
  const SignedDistanceField::Ptr band_grid = createDiscreteSignedDistanceField(
      band_function, Eigen::Vector3d::Constant(-0.03), Eigen::Vector3d::Constant(0.03), Eigen::Vector3i::Constant(61));
  const SignedDistanceField band(writeSignedDistanceFieldNVDB(*band_grid), 0.003);

  bool answered = false;
  const double near_edge = band.getDistanceLowerBound(Eigen::Vector3d(0, 0, 0.001), &answered);
  TESSERACT_LOG_INFO("1 mm above the edge: {:.2f} mm (answered: {})", near_edge * 1e3, answered);
  const double past_band = band.getDistanceLowerBound(Eigen::Vector3d(0, 0, 0.02), &answered);
  TESSERACT_LOG_INFO("20 mm above the edge: at least {:.2f} mm (answered: {})", past_band * 1e3, answered);
  TESSERACT_LOG_INFO(
      "May answer within 15-25 mm above the edge: {}",
      band.mayAnswerIn(Eigen::AlignedBox3d(Eigen::Vector3d(-0.01, -0.01, 0.015), Eigen::Vector3d(0.01, 0.01, 0.025))));
  //! [convex_mesh_sdf_example_band]

  //! [convex_mesh_sdf_example_direct]
  const SDFTriangleTree tree = makeSDFTriangleTree(vertices, triangulateFaces(*faces));
  ImplicitSDFCollisionConfig config;
  config.contact_margin = 0.005;
  config.max_contacts = 1;
  const std::vector<ImplicitSDFContact> direct = collideTrianglesSDF(
      tree, Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.009)), *field, Eigen::Isometry3d::Identity(), config);
  if (!direct.empty())
  {
    const ImplicitSDFContact& c = direct.front();
    TESSERACT_LOG_INFO("Direct search: {:.2f} mm at ({:.1f}, {:.1f}, {:.1f}) mm on the slab",
                       c.distance * 1e3,
                       c.nearest_points[0].x() * 1e3,
                       c.nearest_points[0].y() * 1e3,
                       c.nearest_points[0].z() * 1e3);
  }
  //! [convex_mesh_sdf_example_direct]
  return 0;
}
//! [convex_mesh_sdf_example_full_source]
