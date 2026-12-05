/**
 * @file polygon_mesh.cpp
 * @brief Tesseract PolygonMesh Geometry
 *
 * @author Levi Armstrong
 * @author Matthew Powelson
 * @date March 16, 2022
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

#include <tesseract/common/utils.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/geometry/impl/polygon_mesh.h>
#include <tesseract/geometry/impl/mesh_material.h>

namespace tesseract::geometry
{
namespace
{
bool texturesEqual(const std::shared_ptr<const std::vector<MeshTexture::Ptr>>& a,
                   const std::shared_ptr<const std::vector<MeshTexture::Ptr>>& b)
{
  if (a == b)
    return true;
  // A null vector and an empty one both mean no textures
  const std::size_t a_size = (a != nullptr) ? a->size() : 0;
  const std::size_t b_size = (b != nullptr) ? b->size() : 0;
  if (a_size != b_size)
    return false;
  for (std::size_t i = 0; i < a_size; ++i)
  {
    if (!tesseract::common::pointersEqual((*a)[i], (*b)[i]))
      return false;
  }
  return true;
}
}  // namespace

PolygonMesh::PolygonMesh(std::shared_ptr<const tesseract::common::VectorVector3d> vertices,
                         std::shared_ptr<const Eigen::VectorXi> faces,
                         std::shared_ptr<const tesseract::common::Resource> resource,
                         const Eigen::Vector3d& scale,  // NOLINT
                         std::shared_ptr<const tesseract::common::VectorVector3d> normals,
                         std::shared_ptr<const tesseract::common::VectorVector4d> vertex_colors,
                         std::shared_ptr<MeshMaterial> mesh_material,
                         std::shared_ptr<const std::vector<std::shared_ptr<MeshTexture>>> mesh_textures,
                         GeometryType type)
  : Geometry(type)
  , vertices_(std::move(vertices))
  , faces_(std::move(faces))
  , vertex_count_(static_cast<int>(vertices_->size()))
  , resource_(std::move(resource))
  , scale_(scale)
  , normals_(std::move(normals))
  , vertex_colors_(std::move(vertex_colors))
  , mesh_material_(std::move(mesh_material))
  , mesh_textures_(std::move(mesh_textures))
{
  for (int i = 0; i < faces_->size(); ++i)
  {
    ++face_count_;
    int num_verts = (*faces_)(i);  // NOLINT
    i += num_verts;
  }
}

PolygonMesh::PolygonMesh(std::shared_ptr<const tesseract::common::VectorVector3d> vertices,
                         std::shared_ptr<const Eigen::VectorXi> faces,
                         int face_count,
                         tesseract::common::Resource::ConstPtr resource,
                         const Eigen::Vector3d& scale,  // NOLINT
                         std::shared_ptr<const tesseract::common::VectorVector3d> normals,
                         std::shared_ptr<const tesseract::common::VectorVector4d> vertex_colors,
                         MeshMaterial::Ptr mesh_material,
                         std::shared_ptr<const std::vector<MeshTexture::Ptr>> mesh_textures,
                         GeometryType type)
  : Geometry(type)
  , vertices_(std::move(vertices))
  , faces_(std::move(faces))
  , vertex_count_(static_cast<int>(vertices_->size()))
  , face_count_(face_count)
  , resource_(std::move(resource))
  , scale_(scale)
  , normals_(std::move(normals))
  , vertex_colors_(std::move(vertex_colors))
  , mesh_material_(std::move(mesh_material))
  , mesh_textures_(std::move(mesh_textures))
{
}

const std::shared_ptr<const tesseract::common::VectorVector3d>& PolygonMesh::getVertices() const { return vertices_; }

const std::shared_ptr<const Eigen::VectorXi>& PolygonMesh::getFaces() const { return faces_; }

int PolygonMesh::getVertexCount() const { return vertex_count_; }

int PolygonMesh::getFaceCount() const { return face_count_; }

tesseract::common::Resource::ConstPtr PolygonMesh::getResource() const { return resource_; }

const Eigen::Vector3d& PolygonMesh::getScale() const { return scale_; }

const std::shared_ptr<const tesseract::common::VectorVector3d>& PolygonMesh::getNormals() const { return normals_; }

const std::shared_ptr<const tesseract::common::VectorVector4d>& PolygonMesh::getVertexColors() const
{
  return vertex_colors_;
}

MeshMaterial::ConstPtr PolygonMesh::getMaterial() const { return mesh_material_; }

const std::shared_ptr<const std::vector<MeshTexture::Ptr>>& PolygonMesh::getTextures() const { return mesh_textures_; }

MeshMaterial::Ptr PolygonMesh::cloneMaterial() const
{
  return (mesh_material_ != nullptr) ? std::make_shared<MeshMaterial>(*mesh_material_) : nullptr;
}

Geometry::Ptr PolygonMesh::clone() const
{
  return std::make_shared<PolygonMesh>(
      vertices_, faces_, face_count_, resource_, scale_, normals_, vertex_colors_, cloneMaterial(), mesh_textures_);
}

bool PolygonMesh::operator==(const PolygonMesh& rhs) const
{
  bool equal = true;
  equal &= Geometry::operator==(rhs);
  equal &= vertex_count_ == rhs.vertex_count_;
  equal &= face_count_ == rhs.face_count_;
  equal &= tesseract::common::almostEqualRelativeAndAbs(scale_, rhs.scale_);
  equal &= tesseract::common::pointersEqual(vertices_, rhs.vertices_);
  equal &= tesseract::common::pointersEqual(faces_, rhs.faces_);
  equal &= tesseract::common::pointersEqual(mesh_material_, rhs.mesh_material_);
  equal &= texturesEqual(mesh_textures_, rhs.mesh_textures_);
  /// @todo Compare resource, normals and vertex colors
  return equal;
}
bool PolygonMesh::operator!=(const PolygonMesh& rhs) const { return !operator==(rhs); }

ContentHash PolygonMesh::computeContentHash() const
{
  // What a collision backend builds from: the type (a convex mesh and a mesh of the same data differ), the vertices,
  // the faces and the scale. Not the resource it was loaded from (content, not provenance), nor the normals, colors,
  // material or textures, which no collision shape reads.
  static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double), "Eigen::Vector3d must be three packed doubles");
  ContentHasher hasher;
  hasher.add(getType());
  if (vertices_ != nullptr)
    hasher.addRange(vertices_->data(), vertices_->size());
  else
    hasher.add(std::uint64_t{ 0 });
  if (faces_ != nullptr)
    hasher.addRange(faces_->data(), static_cast<std::size_t>(faces_->size()));
  else
    hasher.add(std::uint64_t{ 0 });
  hasher.add(face_count_);
  hasher.add(scale_.x()).add(scale_.y()).add(scale_.z());
  return hasher.digest();
}

}  // namespace tesseract::geometry
