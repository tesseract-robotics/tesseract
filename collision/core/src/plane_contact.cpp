/**
 * @file plane_contact.cpp
 * @brief Backend-neutral contact between a shape and a two-sided plane.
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

#include <tesseract/collision/plane_contact.h>

namespace tesseract::collision
{
PlaneContact computePlaneContact(const Eigen::Vector3d& normal,
                                 double offset,
                                 const Eigen::Vector3d& highest,
                                 const Eigen::Vector3d& lowest)
{
  // Heights of the shape's extremes above the plane: clearing it upward takes -low, downward takes high.
  const double high = normal.dot(highest) - offset;
  const double low = normal.dot(lowest) - offset;

  PlaneContact contact;
  if (low + high >= 0)
  {
    contact.distance = low;
    contact.normal = normal;
    contact.point_on_shape = lowest;
  }
  else
  {
    contact.distance = -high;
    contact.normal = -normal;
    contact.point_on_shape = highest;
  }
  contact.point_on_plane = contact.point_on_shape - (contact.distance * contact.normal);
  return contact;
}
}  // namespace tesseract::collision
