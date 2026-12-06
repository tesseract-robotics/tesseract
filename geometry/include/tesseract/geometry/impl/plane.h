/**
 * @file plane.h
 * @brief Tesseract Plane Geometry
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
#ifndef TESSERACT_GEOMETRY_PLANE_H
#define TESSERACT_GEOMETRY_PLANE_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/geometry/geometry.h>

namespace tesseract::geometry
{
class Plane;
template <class Archive>
void serialize(Archive& ar, Plane& obj);

class Plane : public Geometry
{
public:
  using Ptr = std::shared_ptr<Plane>;
  using ConstPtr = std::shared_ptr<const Plane>;

  Plane(double a, double b, double c, double d);
  Plane() = default;
  ~Plane() override = default;

  double getA() const;
  double getB() const;
  double getC() const;
  double getD() const;

  Geometry::Ptr clone() const override final;
  bool operator==(const Plane& rhs) const;
  bool operator!=(const Plane& rhs) const;

protected:
  ContentHash computeContentHash() const override;

private:
  double a_{ 0 };
  double b_{ 0 };
  double c_{ 0 };
  double d_{ 0 };

  template <class Archive>
  friend void ::tesseract::geometry::serialize(Archive& ar, Plane& obj);
};
}  // namespace tesseract::geometry

#endif
