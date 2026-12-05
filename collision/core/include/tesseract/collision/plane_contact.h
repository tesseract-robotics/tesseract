/**
 * @file plane_contact.h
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
#ifndef TESSERACT_COLLISION_PLANE_CONTACT_H
#define TESSERACT_COLLISION_PLANE_CONTACT_H

#include <Eigen/Core>

namespace tesseract::collision
{
/** @brief The contact between a shape and a two-sided plane, in world coordinates */
struct PlaneContact
{
  /** @brief Signed distance: the gap to the plane, or minus the shallower depth when the shape crosses it */
  double distance{ 0 };
  /** @brief The shape's point nearest the plane, or deepest past it */
  Eigen::Vector3d point_on_shape{ Eigen::Vector3d::Zero() };
  /** @brief The point of the plane facing point_on_shape */
  Eigen::Vector3d point_on_plane{ Eigen::Vector3d::Zero() };
  /** @brief Unit normal from the plane toward the side the shape is reported on */
  Eigen::Vector3d normal{ Eigen::Vector3d::UnitZ() };
};

/**
 * @brief The contact between a shape and the two-sided plane normal.dot(x) == offset
 *
 * A Plane geometry is an infinite two-sided sheet, as FCL collides it: a shape on one side is separated by
 * its gap to the plane, and a shape that crosses it penetrates by the smaller of the two depths that would clear it
 * to either side. Both follow from the shape's two extreme points along the normal, so the result is exact for any
 * shape, convex or not, whose extreme points are given.
 *
 * @param normal Unit plane normal, in world coordinates
 * @param offset Plane offset along the normal
 * @param highest A point of the shape maximizing normal.dot(x)
 * @param lowest A point of the shape minimizing normal.dot(x)
 * @return The contact, reported on the side the shape is nearer to clearing
 */
PlaneContact computePlaneContact(const Eigen::Vector3d& normal,
                                 double offset,
                                 const Eigen::Vector3d& highest,
                                 const Eigen::Vector3d& lowest);
}  // namespace tesseract::collision

#endif  // TESSERACT_COLLISION_PLANE_CONTACT_H
