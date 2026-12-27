/**
 * @file calibrated_inv_kin.h
 * @brief Inverse kinematics on a calibrated chain: closed-form seed, refined on the calibrated forward kinematics.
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
#ifndef TESSERACT_KINEMATICS_CALIBRATED_INV_KIN_H
#define TESSERACT_KINEMATICS_CALIBRATED_INV_KIN_H

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <memory>
#include <Eigen/Core>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/types.h>
#include <tesseract/kinematics/inverse_kinematics.h>

namespace tesseract::kinematics
{
static const std::string DEFAULT_CALIBRATED_INV_KIN_SOLVER_NAME = "CalibratedInvKin";
class ForwardKinematics;

/** @brief Refinement parameters of CalibratedInvKin */
struct CalibratedInvKinConfig
{
  /** @brief Maximum number of Gauss-Newton steps per nominal solution */
  int max_iterations{ 10 };
  /** @brief Convergence tolerance on the tip position error, in metres */
  double position_tolerance{ 1e-6 };
  /** @brief Convergence tolerance on the tip orientation error (rotation angle), in radians */
  double orientation_tolerance{ 1e-6 };
  /** @brief Levenberg damping added to the normal equations; keeps steps bounded near singularities */
  double damping{ 1e-9 };
  /** @brief Largest per-joint change from the nominal seed before the solution counts as having left its branch */
  double max_joint_displacement{ 0.2 };
};

/**
 * @brief Inverse kinematics for a calibrated manipulator.
 *
 * @details A closed-form solver (e.g. OPW) on the nominal kinematics enumerates every branch. Each nominal solution
 * then seeds a damped Gauss-Newton refinement on the calibrated forward kinematics, typically a chain solver built
 * from the scene graph whose joint origins carry the calibration. The result keeps all branches of the closed form
 * and the accuracy of the calibrated model.
 *
 * A nominal solution is dropped when its refinement does not reach the tolerances within @ref
 * CalibratedInvKinConfig::max_iterations, or when it moves any joint further than @ref
 * CalibratedInvKinConfig::max_joint_displacement from the nominal seed, i.e. when it leaves the branch it started on.
 * The decorator maps nominal solutions to calibrated ones one-to-one and does not deduplicate.
 *
 * Joint limits are not checked here, as with the other inverse kinematics solvers: the calling KinematicGroup
 * harmonizes revolute joints and then filters on limits, and filtering before harmonization would drop valid
 * solutions that differ by a full turn.
 *
 * With zero calibration offsets the nominal solutions already satisfy the tolerances, refinement takes no step,
 * and the result is that of the wrapped solver.
 */
class CalibratedInvKin : public InverseKinematics
{
public:
  // LCOV_EXCL_START
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  // LCOV_EXCL_STOP

  using Ptr = std::shared_ptr<CalibratedInvKin>;
  using ConstPtr = std::shared_ptr<const CalibratedInvKin>;
  using UPtr = std::unique_ptr<CalibratedInvKin>;
  using ConstUPtr = std::unique_ptr<const CalibratedInvKin>;

  /** @brief Refinement parameters */
  using Config = CalibratedInvKinConfig;

  ~CalibratedInvKin() override = default;
  CalibratedInvKin(const CalibratedInvKin& other);
  CalibratedInvKin& operator=(const CalibratedInvKin& other);
  CalibratedInvKin(CalibratedInvKin&&) = default;
  CalibratedInvKin& operator=(CalibratedInvKin&&) = default;

  /**
   * @brief Construct calibrated inverse kinematics
   * @param nominal Closed-form solver on the nominal kinematics; supplies all branches
   * @param calibrated Forward kinematics of the calibrated chain. Its base link must be the working frame of
   * @p nominal, its joints must be those of @p nominal in the same order, and it must report the tip link of
   * @p nominal.
   * @param config Refinement parameters
   * @param solver_name The name given to the solver
   */
  CalibratedInvKin(InverseKinematics::UPtr nominal,
                   std::unique_ptr<ForwardKinematics> calibrated,
                   Config config = Config(),
                   std::string solver_name = DEFAULT_CALIBRATED_INV_KIN_SOLVER_NAME);

  using InverseKinematics::calcInvKin;

  void calcInvKin(IKSolutions& solutions,
                  const tesseract::common::LinkIdTransformMap& tip_link_poses,
                  const Eigen::Ref<const Eigen::VectorXd>& seed) const override final;

  std::vector<tesseract::common::JointId> getJointIds() const override final;
  Eigen::Index numJoints() const override final;
  tesseract::common::LinkId getBaseLinkId() const override final;
  tesseract::common::LinkId getWorkingFrame() const override final;
  std::vector<tesseract::common::LinkId> getTipLinkIds() const override final;
  std::string getSolverName() const override final;
  InverseKinematics::UPtr clone() const override final;

  /** @brief The refinement parameters */
  const Config& getConfig() const;

  /**
   * @brief Refine one solution on the calibrated forward kinematics
   * @param solution In: the nominal solution. Out: the refined solution, valid only if true is returned.
   * @param target The tip link pose in the working frame
   * @return True if the tolerances are met within the iteration budget without leaving the branch
   */
  bool refine(Eigen::Ref<Eigen::VectorXd> solution, const Eigen::Isometry3d& target) const;

private:
  InverseKinematics::UPtr nominal_;
  std::unique_ptr<ForwardKinematics> calibrated_;
  Config config_;
  tesseract::common::LinkId tip_link_;
  std::string solver_name_{ DEFAULT_CALIBRATED_INV_KIN_SOLVER_NAME };
};
}  // namespace tesseract::kinematics
#endif  // TESSERACT_KINEMATICS_CALIBRATED_INV_KIN_H
