/**
 * @file calibrated_factory.h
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
#ifndef TESSERACT_KINEMATICS_CALIBRATED_FACTORY_H
#define TESSERACT_KINEMATICS_CALIBRATED_FACTORY_H

#include <tesseract/kinematics/kinematics_plugin_factory.h>
#include <boost_plugin_loader/macros.h>

namespace tesseract::kinematics
{
/**
 * @brief Creates a CalibratedInvKin
 *
 * @details Configuration:
 * @code{.yaml}
 * CalibratedInvKin:
 *   class: CalibratedInvKinFactory
 *   config:
 *     nominal:                       # closed-form solver on the nominal kinematics
 *       class: OPWInvKinFactory
 *       config: { ... }
 *     calibrated:                    # forward kinematics of the calibrated chain
 *       class: KDLFwdKinChainFactory
 *       config: { base_link: base_link, tip_link: tool0 }
 *     max_iterations: 10             # optional
 *     position_tolerance: 1.0e-6     # optional, metres
 *     orientation_tolerance: 1.0e-6  # optional, radians
 *     damping: 1.0e-9                # optional
 *     max_joint_displacement: 0.1    # optional
 * @endcode
 */
class CalibratedInvKinFactory : public InvKinFactory
{
public:
  tesseract::common::PropertyTree schema() const override;

protected:
  std::unique_ptr<InverseKinematics> createImpl(const std::string& solver_name,
                                                const tesseract::scene_graph::SceneGraph& scene_graph,
                                                const tesseract::scene_graph::SceneState& scene_state,
                                                const KinematicsPluginFactory& plugin_factory,
                                                const tesseract::common::PropertyTree& config) const override final;
};

PLUGIN_ANCHOR_DECL(CalibratedInvKinFactoriesAnchor)

}  // namespace tesseract::kinematics

#endif  // TESSERACT_KINEMATICS_CALIBRATED_FACTORY_H
