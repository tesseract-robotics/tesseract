/**
 * @file geometry.h
 * @brief Tesseract Geometries
 *
 * @author Levi Armstrong
 * @date January 18, 2018
 *
 * @copyright Copyright (c) 2017, Southwest Research Institute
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
#ifndef TESSERACT_GEOMETRY_GEOMETRY_H
#define TESSERACT_GEOMETRY_GEOMETRY_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <boost/uuid/uuid.hpp>
#include <atomic>
#include <memory>
#include <string>
#include <vector>
#include <cstdint>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/fwd.h>
#include <tesseract/geometry/content_hash.h>

namespace tesseract::geometry
{
enum class GeometryType : std::uint8_t
{
  UNINITIALIZED,
  SPHERE,
  CYLINDER,
  CAPSULE,
  CONE,
  BOX,
  PLANE,
  MESH,
  CONVEX_MESH,
  // Value 9 was formerly SDF_MESH (now removed). It is reused for SIGNED_DISTANCE_FIELD so the
  // serialized numeric values of the types below (OCTREE = 10, POLYGON_MESH = 11,
  // COMPOUND_MESH = 12) are preserved for archives written before SDF_MESH was removed.
  SIGNED_DISTANCE_FIELD,
  OCTREE,
  POLYGON_MESH,
  COMPOUND_MESH
};
static const std::vector<std::string> GeometryTypeStrings = {
  "UNINITIALIZED",         "SPHERE", "CYLINDER",     "CAPSULE",      "CONE", "BOX", "PLANE", "MESH", "CONVEX_MESH",
  "SIGNED_DISTANCE_FIELD", "OCTREE", "POLYGON_MESH", "COMPOUND_MESH"
};
class Geometry;
template <class Archive>
void serialize(Archive& ar, Geometry& obj);

class Geometry
{
public:
  using Ptr = std::shared_ptr<Geometry>;
  using ConstPtr = std::shared_ptr<const Geometry>;

  explicit Geometry(GeometryType type = GeometryType::UNINITIALIZED);
  virtual ~Geometry() = default;
  Geometry(const Geometry&) = default;
  Geometry& operator=(const Geometry&) = default;
  Geometry(Geometry&&) = default;
  Geometry& operator=(Geometry&&) = default;

  /** @brief Create a copy of this shape */
  virtual Geometry::Ptr clone() const = 0;

  /** @brief Get the geometry type */
  GeometryType getType() const;

  /** @brief Set the geometry UUID */
  void setUUID(const boost::uuids::uuid& uuid);

  /** @brief Get the geometry UUID */
  const boost::uuids::uuid& getUUID() const;

  /**
   * @brief A 128-bit hash of the geometry's content, as opposed to its identity (the UUID).
   * @details Two geometries with the same content have the same hash, however and wherever they were constructed: the
   * same mesh loaded twice, or built in memory, hashes alike. The content is what a collision backend builds from: the
   * type and its parameters, and for meshes the vertices, faces and scale (not the resource it was loaded from, nor
   * normals, colors, materials or textures). A field backed by a function has no comparable content; its hash falls
   * back to its identity (type and UUID).
   *
   * The hash is computed on first use and cached in the object; it is not serialized. Concurrent first use from several
   * threads is safe (each may compute it, all publish the same value). Copies carry the cached value.
   */
  ContentHash getContentHash() const;

  bool operator==(const Geometry& rhs) const;
  bool operator!=(const Geometry& rhs) const;

protected:
  /**
   * @brief Compute the content hash (see getContentHash()). Called at most once per object until the content changes.
   * @details The default hashes the type and the UUID: identity, never a false match. Each geometry type overrides it
   * with its content.
   */
  virtual ContentHash computeContentHash() const;

  /** @brief Drop the cached content hash; call from any method that changes the content. Not thread-safe. */
  void invalidateContentHash();

private:
  /** @brief The lazily computed content hash, published lock-free; copies carry a computed value. */
  class ContentHashCache
  {
  public:
    ContentHashCache() = default;
    ~ContentHashCache() = default;
    ContentHashCache(const ContentHashCache& other);
    ContentHashCache& operator=(const ContentHashCache& other);
    ContentHashCache(ContentHashCache&& other) noexcept;
    ContentHashCache& operator=(ContentHashCache&& other) noexcept;

    /** @brief The cached value, if computed */
    bool get(ContentHash& value) const;
    /** @brief Publish a computed value (racing writers publish the same value) */
    void set(const ContentHash& value) const;
    void reset();

  private:
    mutable std::atomic<std::uint64_t> low_{ 0 };
    mutable std::atomic<std::uint64_t> high_{ 0 };
    mutable std::atomic<bool> ready_{ false };
  };

  /** @brief The type of the shape */
  GeometryType type_;

  /** @brief The uuid of the shape */
  boost::uuids::uuid uuid_{};

  /** @brief The cached content hash (not serialized) */
  ContentHashCache content_hash_;

  template <class Archive>
  friend void ::tesseract::geometry::serialize(Archive& ar, Geometry& obj);
};

using Geometrys = std::vector<Geometry::Ptr>;
using GeometrysConst = std::vector<Geometry::ConstPtr>;
}  // namespace tesseract::geometry

#endif  // TESSERACT_GEOMETRY_GEOMETRY_H
