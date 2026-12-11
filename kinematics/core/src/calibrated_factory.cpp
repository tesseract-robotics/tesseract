/**
 * @file calibrated_factory.cpp
 * @brief Factory for inverse kinematics on a calibrated chain.
 *
 * @author Jelle Feringa
 * @date December 5, 2026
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

#include <tesseract/common/types.h>
#include <tesseract/kinematics/calibrated_factory.h>
#include <tesseract/kinematics/calibrated_inv_kin.h>
#include <tesseract/kinematics/forward_kinematics.h>

#include <tesseract/common/schema_registration.h>
#include <tesseract/common/property_tree.h>
#include <tesseract/common/yaml_extensions.h>

namespace
{
tesseract::common::PropertyTree calibratedInvKinFactorySchema()
{
  using namespace tesseract::common;

  // clang-format off
  return PropertyTreeBuilder()
    .attribute(property_attribute::TYPE, property_type::CONTAINER)
    .customType("nominal", "tesseract::kinematics::InvKinFactory")
      .doc("Closed-form solver on the nominal kinematics").required().acceptsDerivedTypes().done()
    .customType("calibrated", "tesseract::kinematics::FwdKinFactory")
      .doc("Forward kinematics of the calibrated chain").required().acceptsDerivedTypes().done()
    .int32("max_iterations").doc("Maximum Gauss-Newton steps per solution").minimum(0).done()
    .float64("position_tolerance").doc("Tip position tolerance in metres").done()
    .float64("orientation_tolerance").doc("Tip orientation tolerance in radians").done()
    .float64("damping").doc("Levenberg damping of the normal equations").minimum(0.0).done()
    .float64("max_joint_displacement").doc("Largest per-joint change from the nominal solution").done()
    .build();
  // clang-format on
}
}  // namespace

namespace tesseract::kinematics
{
tesseract::common::PropertyTree CalibratedInvKinFactory::schema() const { return calibratedInvKinFactorySchema(); }

std::unique_ptr<InverseKinematics>
CalibratedInvKinFactory::createImpl(const std::string& solver_name,
                                    const tesseract::scene_graph::SceneGraph& scene_graph,
                                    const tesseract::scene_graph::SceneState& scene_state,
                                    const KinematicsPluginFactory& plugin_factory,
                                    const tesseract::common::PropertyTree& config) const
{
  CalibratedInvKin::Config refine_config;
  if (const auto* value = config.find("max_iterations"); value != nullptr && !value->isNull())
    refine_config.max_iterations = value->as<int>();
  if (const auto* value = config.find("position_tolerance"); value != nullptr && !value->isNull())
    refine_config.position_tolerance = value->as<double>();
  if (const auto* value = config.find("orientation_tolerance"); value != nullptr && !value->isNull())
    refine_config.orientation_tolerance = value->as<double>();
  if (const auto* value = config.find("damping"); value != nullptr && !value->isNull())
    refine_config.damping = value->as<double>();
  if (const auto* value = config.find("max_joint_displacement"); value != nullptr && !value->isNull())
    refine_config.max_joint_displacement = value->as<double>();

  const auto n_info = config.at("nominal").as<tesseract::common::PluginInfo>();
  auto nominal = plugin_factory.createInvKin(n_info.class_name, n_info, scene_graph, scene_state);
  if (nominal == nullptr)
    throw std::runtime_error("CalibratedInvKinFactory, failed to create nominal inverse kinematics!");

  const auto c_info = config.at("calibrated").as<tesseract::common::PluginInfo>();
  auto calibrated = plugin_factory.createFwdKin(c_info.class_name, c_info, scene_graph, scene_state);
  if (calibrated == nullptr)
    throw std::runtime_error("CalibratedInvKinFactory, failed to create calibrated forward kinematics!");

  return std::make_unique<CalibratedInvKin>(std::move(nominal), std::move(calibrated), refine_config, solver_name);
}

PLUGIN_ANCHOR_IMPL(CalibratedInvKinFactoriesAnchor)

}  // namespace tesseract::kinematics

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
TESSERACT_ADD_INV_KIN_PLUGIN(tesseract::kinematics::CalibratedInvKinFactory, CalibratedInvKinFactory);
TESSERACT_SCHEMA_REGISTER(CalibratedInvKinFactory, calibratedInvKinFactorySchema);
TESSERACT_SCHEMA_REGISTER_DERIVED_TYPE(tesseract::kinematics::InvKinFactory, CalibratedInvKinFactory);
