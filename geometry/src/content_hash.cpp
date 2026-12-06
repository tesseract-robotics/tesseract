/**
 * @file content_hash.cpp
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
#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <array>
#include <stdexcept>
// Header-only and private to this translation unit: no xxHash symbol leaves libtesseract_geometry.
#define XXH_INLINE_ALL
#include <xxhash/xxhash.h>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/geometry/content_hash.h>

namespace tesseract::geometry
{
std::string ContentHash::toString() const
{
  static constexpr std::array<char, 16> digits{ '0', '1', '2', '3', '4', '5', '6', '7',
                                                '8', '9', 'a', 'b', 'c', 'd', 'e', 'f' };
  std::string out(32, '0');
  for (std::size_t i = 0; i < 16; ++i)
  {
    out[15 - i] = digits[(high >> (4 * i)) & 0xF];
    out[31 - i] = digits[(low >> (4 * i)) & 0xF];
  }
  return out;
}

struct ContentHasher::Implementation
{
  XXH3_state_t state{};
};

ContentHasher::ContentHasher() : impl_(std::make_unique<Implementation>())
{
  if (XXH3_128bits_reset(&impl_->state) != XXH_OK)
    throw std::runtime_error("ContentHasher: failed to initialize the hash state");  // LCOV_EXCL_LINE
}

ContentHasher::~ContentHasher() = default;

ContentHasher& ContentHasher::update(const void* data, std::size_t size)
{
  if (size > 0 && XXH3_128bits_update(&impl_->state, data, size) != XXH_OK)
    throw std::runtime_error("ContentHasher: failed to update the hash state");  // LCOV_EXCL_LINE
  return *this;
}

ContentHash ContentHasher::digest() const
{
  const XXH128_hash_t hash = XXH3_128bits_digest(&impl_->state);
  return ContentHash{ hash.low64, hash.high64 };
}

}  // namespace tesseract::geometry
