/**
 * @file calibrated_inv_kin.cpp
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

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/kinematics/calibrated_inv_kin.h>
#include <tesseract/kinematics/forward_kinematics.h>

namespace tesseract::kinematics
{
CalibratedInvKin::CalibratedInvKin(InverseKinematics::UPtr nominal,
                                   std::unique_ptr<ForwardKinematics> calibrated,
                                   Config config,
                                   std::string solver_name)
  : nominal_(std::move(nominal))
  , calibrated_(std::move(calibrated))
  , config_(config)
  , solver_name_(std::move(solver_name))
{
  if (solver_name_.empty())
    throw std::runtime_error("CalibratedInvKin: solver name must not be empty.");

  if (nominal_ == nullptr)
    throw std::runtime_error("CalibratedInvKin: nominal inverse kinematics is a nullptr.");

  if (calibrated_ == nullptr)
    throw std::runtime_error("CalibratedInvKin: calibrated forward kinematics is a nullptr.");

  if (config_.max_iterations < 0)
    throw std::runtime_error("CalibratedInvKin: max_iterations must not be negative.");

  if (!(config_.position_tolerance > 0) || !(config_.orientation_tolerance > 0))
    throw std::runtime_error("CalibratedInvKin: tolerances must be greater than zero.");

  if (!(config_.damping >= 0))
    throw std::runtime_error("CalibratedInvKin: damping must not be negative.");

  if (!(config_.max_joint_displacement > 0))
    throw std::runtime_error("CalibratedInvKin: max_joint_displacement must be greater than zero.");

  const auto nominal_tips = nominal_->getTipLinkIds();
  if (nominal_tips.size() != 1)
    throw std::runtime_error("CalibratedInvKin: the nominal solver must have exactly one tip link.");
  tip_link_ = nominal_tips.front();

  const auto calibrated_tips = calibrated_->getTipLinkIds();
  if (std::find(calibrated_tips.begin(), calibrated_tips.end(), tip_link_) == calibrated_tips.end())
    throw std::runtime_error("CalibratedInvKin: the calibrated forward kinematics does not report tip link '" +
                             tip_link_.name() + "'.");

  if (calibrated_->getBaseLinkId() != nominal_->getWorkingFrame())
    throw std::runtime_error("CalibratedInvKin: the calibrated forward kinematics base link '" +
                             calibrated_->getBaseLinkId().name() + "' differs from the nominal working frame '" +
                             nominal_->getWorkingFrame().name() + "'.");

  if (calibrated_->getJointIds() != nominal_->getJointIds())
    throw std::runtime_error("CalibratedInvKin: the calibrated forward kinematics and the nominal solver must have the "
                             "same joints in the same order.");
}

CalibratedInvKin::CalibratedInvKin(const CalibratedInvKin& other) { *this = other; }

CalibratedInvKin& CalibratedInvKin::operator=(const CalibratedInvKin& other)
{
  if (this == &other)
    return *this;

  nominal_ = other.nominal_->clone();
  calibrated_ = other.calibrated_->clone();
  config_ = other.config_;
  tip_link_ = other.tip_link_;
  solver_name_ = other.solver_name_;
  return *this;
}

InverseKinematics::UPtr CalibratedInvKin::clone() const { return std::make_unique<CalibratedInvKin>(*this); }

bool CalibratedInvKin::refine(Eigen::Ref<Eigen::VectorXd> solution, const Eigen::Isometry3d& target) const
{
  const Eigen::VectorXd seed = solution;
  const Eigen::Index n = solution.size();

  tesseract::common::LinkIdTransformMap poses;
  Eigen::MatrixXd jacobian(6, n);
  Eigen::Matrix<double, 6, 1> error;
  Eigen::MatrixXd normal(n, n);

  for (int iteration = 0;; ++iteration)
  {
    calibrated_->calcFwdKin(poses, solution);
    const Eigen::Isometry3d& current = poses.at(tip_link_);

    // Error twist in the working frame: translation, then rotation vector of target * current^-1
    const Eigen::AngleAxisd rotation_error(target.linear() * current.linear().transpose());
    error.head<3>() = target.translation() - current.translation();
    error.tail<3>() = rotation_error.angle() * rotation_error.axis();

    if (error.head<3>().norm() <= config_.position_tolerance &&
        std::abs(rotation_error.angle()) <= config_.orientation_tolerance)
      return true;

    if (iteration >= config_.max_iterations)
      return false;

    // Damped Gauss-Newton step: (J^T J + lambda I) dq = J^T e
    calibrated_->calcJacobian(jacobian, solution, tip_link_);
    normal.noalias() = jacobian.transpose() * jacobian;
    normal.diagonal().array() += config_.damping;
    solution += normal.ldlt().solve(jacobian.transpose() * error);

    if (!solution.allFinite() || (solution - seed).cwiseAbs().maxCoeff() > config_.max_joint_displacement)
      return false;
  }
}

void CalibratedInvKin::calcInvKin(IKSolutions& solutions,
                                  const tesseract::common::LinkIdTransformMap& tip_link_poses,
                                  const Eigen::Ref<const Eigen::VectorXd>& seed) const
{
  const auto first = static_cast<std::ptrdiff_t>(solutions.size());
  nominal_->calcInvKin(solutions, tip_link_poses, seed);

  const Eigen::Isometry3d& target = tip_link_poses.at(tip_link_);
  auto last = std::remove_if(solutions.begin() + first, solutions.end(), [this, &target](Eigen::VectorXd& solution) {
    return !refine(solution, target);
  });
  solutions.erase(last, solutions.end());
}

std::vector<tesseract::common::JointId> CalibratedInvKin::getJointIds() const { return nominal_->getJointIds(); }
Eigen::Index CalibratedInvKin::numJoints() const { return nominal_->numJoints(); }
tesseract::common::LinkId CalibratedInvKin::getBaseLinkId() const { return nominal_->getBaseLinkId(); }
tesseract::common::LinkId CalibratedInvKin::getWorkingFrame() const { return nominal_->getWorkingFrame(); }
std::vector<tesseract::common::LinkId> CalibratedInvKin::getTipLinkIds() const { return nominal_->getTipLinkIds(); }
std::string CalibratedInvKin::getSolverName() const { return solver_name_; }
const CalibratedInvKin::Config& CalibratedInvKin::getConfig() const { return config_; }

}  // namespace tesseract::kinematics
