/**
 * @file urdf_parser.h
 * @brief A urdf parser for tesseract
 *
 * @author Levi Armstrong
 * @date September 1, 2019
 *
 * @copyright Copyright (c) 2019, Southwest Research Institute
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
#ifndef TESSERACT_URDF_URDF_PARSER_H
#define TESSERACT_URDF_URDF_PARSER_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <string>
#include <memory>
#include <string_view>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/scene_graph/fwd.h>
#include <tesseract/common/fwd.h>

namespace tesseract::urdf
{
/**
 * @brief Parse a URDF string into a Tesseract Scene Graph
 * @param urdf_xml_string URDF xml string
 * @param locator The resource locator function
 * @throws std::nested_exception Thrown if error occurs during parsing. Use printNestedException to print contents of
 * the nested exception.
 * @return Tesseract Scene Graph, nullptr if failed to parse URDF
 */
std::unique_ptr<tesseract::scene_graph::SceneGraph> parseURDFString(const std::string& urdf_xml_string,
                                                                    const tesseract::common::ResourceLocator& locator);

/**
 * @brief Parse a URDF file into a Tesseract Scene Graph
 * @param URDF file path
 * @param The resource locator function
 * @throws std::nested_exception Thrown if error occurs during parsing. Use printNestedException to print contents of
 * the nested exception.
 * @return Tesseract Scene Graph, nullptr if failed to parse URDF
 */
std::unique_ptr<tesseract::scene_graph::SceneGraph> parseURDFFile(const std::string& path,
                                                                  const tesseract::common::ResourceLocator& locator);

/** @brief Suffix of the joints generated when a planar joint is split, see splitJoint */
static constexpr std::string_view PLANAR_JOINT_SUFFIX = "planar";

/** @brief The links and joints that replace a single URDF joint in the scene graph */
struct SplitJointResult
{
  std::vector<std::shared_ptr<tesseract::scene_graph::Link>> links;
  std::vector<std::shared_ptr<tesseract::scene_graph::Joint>> joints;
};

/**
 * @brief Expand joint types the state solver can not represent directly into a chain of single-dof joints
 *
 * A planar joint `<name>` with plane normal `axis` becomes
 *   parent -> `<name>_x_planar` (prismatic) -> `<name>_x_planar_link`
 *          -> `<name>_y_planar` (prismatic) -> `<name>_y_planar_link`
 *          -> `<name>_yaw_planar` (continuous, about `axis`) -> child
 * The x/y axes span the plane and reduce to the joint frame x and y axes when `axis` is (0, 0, 1). The required
 * `<limit>` on the planar joint bounds the x/y translation, which must be finite since the state solvers sample
 * within it, and sets effort/velocity/acceleration/jerk of all three joints. Yaw is limited to [-pi, pi]. Dynamics,
 * safety and calibration are copied to each generated joint.
 *
 * All other joint types, including floating joints, are returned unchanged.
 *
 * @todo Replace with native multi-variable joints (cf. moveit::core::PlanarJointModel) in the state solver
 * @param joint Input joint
 * @throws std::nested_exception if the joint is null, or a planar joint that is a mimic joint, has a zero length
 * axis, or has missing, non-finite or inverted (lower > upper) limits
 * @return The links and joints to add to the scene graph in place of the input joint
 */
SplitJointResult splitJoint(const std::shared_ptr<tesseract::scene_graph::Joint>& joint);

void writeURDFFile(const std::shared_ptr<const tesseract::scene_graph::SceneGraph>& sg,
                   const std::string& package_path,
                   const std::string& urdf_name = "");
}  // namespace tesseract::urdf

#endif
