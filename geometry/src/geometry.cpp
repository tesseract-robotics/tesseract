/**
 * @file box.cpp
 * @brief Tesseract Box Geometry
 *
 * @author Levi Armstrong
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <boost/uuid/random_generator.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/geometry/geometry.h>

namespace tesseract::geometry
{
Geometry::Geometry(GeometryType type) : type_(type), uuid_(boost::uuids::random_generator()()) {}

GeometryType Geometry::getType() const { return type_; }

void Geometry::setUUID(const boost::uuids::uuid& uuid)
{
  uuid_ = uuid;
  invalidateContentHash();  // the default (identity) hash depends on the UUID
}

const boost::uuids::uuid& Geometry::getUUID() const { return uuid_; }

ContentHash Geometry::getContentHash() const
{
  ContentHash hash;
  if (content_hash_.get(hash))
    return hash;

  hash = computeContentHash();
  content_hash_.set(hash);
  return hash;
}

ContentHash Geometry::computeContentHash() const
{
  ContentHasher hasher;
  hasher.add(type_);
  hasher.update(uuid_.begin(), uuid_.size());
  return hasher.digest();
}

void Geometry::invalidateContentHash() { content_hash_.reset(); }

Geometry::ContentHashCache::ContentHashCache(const ContentHashCache& other)
{
  ContentHash value;
  if (other.get(value))
    set(value);
}

Geometry::ContentHashCache& Geometry::ContentHashCache::operator=(const ContentHashCache& other)
{
  if (this == &other)
    return *this;

  ContentHash value;
  if (other.get(value))
    set(value);
  else
    reset();
  return *this;
}

// The cache holds atomics, which can only be copied, so moving is copying: the moved-from cache keeps its value, which
// is still the hash of the moved-from object's content until that content changes and resets it.
Geometry::ContentHashCache::ContentHashCache(ContentHashCache&& other) noexcept
{
  ContentHash value;
  if (other.get(value))
    set(value);
}

Geometry::ContentHashCache& Geometry::ContentHashCache::operator=(ContentHashCache&& other) noexcept
{
  ContentHash value;
  if (other.get(value))
    set(value);
  else
    reset();
  return *this;
}

bool Geometry::ContentHashCache::get(ContentHash& value) const
{
  if (!ready_.load(std::memory_order_acquire))
    return false;

  value.low = low_.load(std::memory_order_relaxed);
  value.high = high_.load(std::memory_order_relaxed);
  return true;
}

void Geometry::ContentHashCache::set(const ContentHash& value) const
{
  // Threads racing on first use all computed the same value, so their relaxed stores agree; the release store of the
  // flag publishes them to every reader that sees it.
  low_.store(value.low, std::memory_order_relaxed);
  high_.store(value.high, std::memory_order_relaxed);
  ready_.store(true, std::memory_order_release);
}

void Geometry::ContentHashCache::reset() { ready_.store(false, std::memory_order_release); }

bool Geometry::operator==(const Geometry& rhs) const { return (type_ == rhs.type_ && uuid_ == rhs.uuid_); }
bool Geometry::operator!=(const Geometry& rhs) const { return !operator==(rhs); }  // LCOV_EXCL_LINE

}  // namespace tesseract::geometry
