/**
 * @file content_hash.h
 * @brief A 128-bit hash of a geometry's content, and the hasher that computes it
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
#ifndef TESSERACT_GEOMETRY_CONTENT_HASH_H
#define TESSERACT_GEOMETRY_CONTENT_HASH_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

namespace tesseract::geometry
{
/**
 * @brief A 128-bit hash of a geometry's content (see Geometry::getContentHash())
 * @details 128 bits so that equal hashes can be trusted on their own, without a confirming comparison of the content.
 * The value is stable within one build of Tesseract; it is not serialized and is not meant to be persisted.
 */
struct ContentHash
{
  std::uint64_t low{ 0 };
  std::uint64_t high{ 0 };

  bool operator==(const ContentHash& rhs) const { return low == rhs.low && high == rhs.high; }
  bool operator!=(const ContentHash& rhs) const { return !operator==(rhs); }
  bool operator<(const ContentHash& rhs) const { return high < rhs.high || (high == rhs.high && low < rhs.low); }

  /** @brief The hash as 32 lowercase hexadecimal digits, most significant first */
  std::string toString() const;
};

/**
 * @brief Incremental hasher behind ContentHash (XXH3, 128-bit)
 * @details Feed it the defining data of a geometry, framed so that different contents cannot produce the same byte
 * stream (prefix variable-length data with its length, see addRange()). Floating-point scalars passed to add() are
 * hashed by value, with -0.0 folded into 0.0; arrays passed to update() or addRange() are hashed bit for bit.
 */
class ContentHasher
{
public:
  ContentHasher();
  ~ContentHasher();
  ContentHasher(const ContentHasher&) = delete;
  ContentHasher& operator=(const ContentHasher&) = delete;
  ContentHasher(ContentHasher&&) = delete;
  ContentHasher& operator=(ContentHasher&&) = delete;

  /** @brief Hash @p size raw bytes at @p data */
  ContentHasher& update(const void* data, std::size_t size);

  /** @brief Hash a trivially copyable value (an arithmetic type, an enum, or a ContentHash) */
  template <typename T>
  ContentHasher& add(T value)
  {
    static_assert(std::is_trivially_copyable_v<T>, "ContentHasher::add takes trivially copyable values");
    if constexpr (std::is_floating_point_v<T>)
    {
      if (value == T(0))
        value = T(0);  // fold -0.0 into 0.0
    }
    return update(&value, sizeof(T));
  }

  /** @brief Hash a contiguous array of trivially copyable elements, prefixed by its element count */
  template <typename T, typename Allocator>
  ContentHasher& addRange(const std::vector<T, Allocator>& values)
  {
    return addRange(values.data(), values.size());
  }

  /** @brief Hash @p count contiguous elements at @p data, prefixed by the count */
  template <typename T>
  ContentHasher& addRange(const T* data, std::size_t count)
  {
    add(static_cast<std::uint64_t>(count));
    return update(data, count * sizeof(T));
  }

  /** @brief The hash of everything fed so far (the hasher stays usable) */
  ContentHash digest() const;

private:
  struct Implementation;
  std::unique_ptr<Implementation> impl_;
};

}  // namespace tesseract::geometry

template <>
struct std::hash<tesseract::geometry::ContentHash>
{
  std::size_t operator()(const tesseract::geometry::ContentHash& hash) const noexcept
  {
    return static_cast<std::size_t>(hash.low);  // already uniformly distributed
  }
};

#endif  // TESSERACT_GEOMETRY_CONTENT_HASH_H
