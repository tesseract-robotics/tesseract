#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <random>
#include <Eigen/Geometry>
#include <Eigen/SVD>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include "kinematics_test_utils.h"
#include "abb_opw_fixture.h"

#include <tesseract/kinematics/calibrated_inv_kin.h>
#include <tesseract/kinematics/kdl/kdl_fwd_kin_chain.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/joint.h>

using namespace tesseract::kinematics;
using namespace tesseract::kinematics::test_suite;
using tesseract::common::JointId;
using tesseract::scene_graph::SceneGraph;

namespace
{
/** @brief Position and orientation tolerance every refined solution must meet on the calibrated chain */
constexpr double TOLERANCE = 1e-6;

/** @brief Every joint of the IRB2400 arm whose origin a calibration identifies */
const std::vector<std::string> ARM_JOINTS{ "joint_1", "joint_2", "joint_3",      "joint_4",
                                           "joint_5", "joint_6", "joint_6-tool0" };  // NOLINT(cert-err58-cpp)

/**
 * @brief Perturb every arm joint origin by up to @p translation metres and @p rotation radians per axis, as a
 * kinematic calibration would.
 */
void perturbJointOrigins(SceneGraph& scene_graph, double translation, double rotation, unsigned seed)
{
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  for (const auto& name : ARM_JOINTS)
  {
    const JointId id(name);
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    delta.translation() = translation * Eigen::Vector3d(u(gen), u(gen), u(gen));
    delta.linear() = (Eigen::AngleAxisd(rotation * u(gen), Eigen::Vector3d::UnitX()) *
                      Eigen::AngleAxisd(rotation * u(gen), Eigen::Vector3d::UnitY()) *
                      Eigen::AngleAxisd(rotation * u(gen), Eigen::Vector3d::UnitZ()))
                         .toRotationMatrix();
    const Eigen::Isometry3d origin = scene_graph.getJoint(id)->parent_to_joint_origin_transform * delta;
    ASSERT_TRUE(scene_graph.changeJointOrigin(id, origin));
  }
}

/** @brief The IRB2400, its calibrated forward kinematics, the nominal OPW solver and the calibrated solver */
struct CalibratedABB
{
  SceneGraph::UPtr scene_graph;
  ForwardKinematics::UPtr fwd_kin;
  InverseKinematics::UPtr opw;
  std::unique_ptr<CalibratedInvKin> inv_kin;

  CalibratedABB(double translation, double rotation, CalibratedInvKin::Config config = CalibratedInvKin::Config())
  {
    const tesseract::common::GeneralResourceLocator locator;
    scene_graph = getSceneGraphABB(locator);
    if (translation > 0 || rotation > 0)
      perturbJointOrigins(*scene_graph, translation, rotation, 42);

    fwd_kin = std::make_unique<KDLFwdKinChain>(*scene_graph, ABB_BASE_LINK, ABB_MANIP_TIP_LINK);
    opw = makeOPWInvKinABB(*scene_graph);
    inv_kin = std::make_unique<CalibratedInvKin>(makeOPWInvKinABB(*scene_graph), fwd_kin->clone(), config);
  }

  Eigen::Isometry3d fk(const Eigen::VectorXd& q) const { return fwd_kin->calcFwdKin(q).at(ABB_MANIP_TIP_LINK); }

  /** @brief Smallest singular value of the calibrated jacobian; small near a singularity */
  double sigmaMin(const Eigen::VectorXd& q) const
  {
    const Eigen::MatrixXd jacobian = fwd_kin->calcJacobian(q, ABB_MANIP_TIP_LINK);
    return Eigen::JacobiSVD<Eigen::MatrixXd>(jacobian).singularValues().minCoeff();
  }
};

/** @brief Random joint configurations within the IRB2400 limits */
std::vector<Eigen::VectorXd> sampleConfigurations(const SceneGraph& scene_graph, int count, unsigned seed)
{
  std::mt19937 gen(seed);
  std::vector<Eigen::VectorXd> samples;
  samples.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i)
  {
    Eigen::VectorXd q(6);
    for (Eigen::Index j = 0; j < 6; ++j)
    {
      const auto& limits = scene_graph.getJoint(JointId(ARM_JOINTS[static_cast<std::size_t>(j)]))->limits;
      // Stay within +-pi so the nominal and calibrated solutions are compared in the same revolution
      std::uniform_real_distribution<double> u(std::max(limits->lower, -3.0), std::min(limits->upper, 3.0));
      q(j) = u(gen);
    }
    samples.push_back(q);
  }
  return samples;
}

void poseError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b, double& position, double& orientation)
{
  position = (a.translation() - b.translation()).norm();
  orientation = Eigen::AngleAxisd(a.linear() * b.linear().transpose()).angle();
}

tesseract::common::LinkIdTransformMap target(const Eigen::Isometry3d& pose) { return { { ABB_MANIP_TIP_LINK, pose } }; }
}  // namespace

TEST(TesseractKinematicsUnit, CalibratedInvKinZeroOffsetsEqualNominal)  // NOLINT
{
  const CalibratedABB abb(0.0, 0.0);
  const Eigen::VectorXd seed = Eigen::VectorXd::Zero(6);

  int compared{ 0 };
  for (const auto& q : sampleConfigurations(*abb.scene_graph, 200, 7))
  {
    const auto pose = abb.fk(q);
    const IKSolutions nominal = abb.opw->calcInvKin(target(pose), seed);
    const IKSolutions calibrated = abb.inv_kin->calcInvKin(target(pose), seed);

    ASSERT_EQ(calibrated.size(), nominal.size());
    for (std::size_t i = 0; i < nominal.size(); ++i)
      EXPECT_EQ(calibrated[i], nominal[i]);
    compared += static_cast<int>(nominal.size());
  }
  EXPECT_GT(compared, 200);
}

TEST(TesseractKinematicsUnit, CalibratedInvKinCalibratedChain)  // NOLINT
{
  // Every joint origin off by up to 1 mm and 1 mrad per axis: several millimetres at the tool
  const CalibratedABB abb(0.001, 0.001);
  const Eigen::VectorXd seed = Eigen::VectorXd::Zero(6);

  int regular_poses{ 0 };
  int solutions{ 0 };
  double worst_nominal_position{ 0 };
  for (const auto& q : sampleConfigurations(*abb.scene_graph, 200, 11))
  {
    const auto pose = abb.fk(q);
    const IKSolutions nominal = abb.opw->calcInvKin(target(pose), seed);
    const IKSolutions calibrated = abb.inv_kin->calcInvKin(target(pose), seed);
    ASSERT_FALSE(nominal.empty());

    // Every returned branch reaches the target on the calibrated chain
    for (const auto& sol : calibrated)
    {
      double dp{ 0 };
      double dr{ 0 };
      poseError(abb.fk(sol), pose, dp, dr);
      EXPECT_LE(dp, TOLERANCE);
      EXPECT_LE(dr, TOLERANCE);
    }
    solutions += static_cast<int>(calibrated.size());

    // The nominal solutions do not
    for (const auto& sol : nominal)
    {
      double dp{ 0 };
      double dr{ 0 };
      poseError(abb.fk(sol), pose, dp, dr);
      worst_nominal_position = std::max(worst_nominal_position, dp);
    }

    // Away from singularities every nominal branch survives refinement
    const bool regular = std::all_of(
        nominal.begin(), nominal.end(), [&abb](const Eigen::VectorXd& sol) { return abb.sigmaMin(sol) > 0.05; });
    if (regular)
    {
      ++regular_poses;
      EXPECT_EQ(calibrated.size(), nominal.size());
    }
  }

  EXPECT_GT(regular_poses, 100);
  EXPECT_GT(solutions, 800);
  EXPECT_GT(worst_nominal_position, 1e-3);
}

TEST(TesseractKinematicsUnit, CalibratedInvKinDropsFailures)  // NOLINT
{
  const Eigen::VectorXd seed = Eigen::VectorXd::Zero(6);
  const Eigen::VectorXd q = (Eigen::VectorXd(6) << 0.3, 0.2, 0.1, 0.5, 0.7, -0.4).finished();

  {  // Unreachable pose: no nominal solution, nothing to refine
    const CalibratedABB abb(0.001, 0.001);
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translation() = Eigen::Vector3d(10.0, 0.0, 0.0);
    EXPECT_TRUE(abb.inv_kin->calcInvKin(target(pose), seed).empty());
  }

  {  // No iterations: with offsets no nominal solution meets the tolerance, so all are dropped
    CalibratedInvKin::Config config;
    config.max_iterations = 0;
    const CalibratedABB abb(0.001, 0.001, config);
    EXPECT_FALSE(abb.opw->calcInvKin(target(abb.fk(q)), seed).empty());
    EXPECT_TRUE(abb.inv_kin->calcInvKin(target(abb.fk(q)), seed).empty());
  }

  {  // A branch guard tighter than the calibration offsets drops every solution
    CalibratedInvKin::Config config;
    config.max_joint_displacement = 1e-6;
    const CalibratedABB abb(0.001, 0.001, config);
    EXPECT_TRUE(abb.inv_kin->calcInvKin(target(abb.fk(q)), seed).empty());
  }

  {  // Appends to existing solutions without touching them
    const CalibratedABB abb(0.001, 0.001);
    IKSolutions solutions{ Eigen::VectorXd::Constant(6, 42.0) };
    abb.inv_kin->calcInvKin(solutions, target(abb.fk(q)), seed);
    ASSERT_GT(solutions.size(), 1);
    EXPECT_EQ(solutions.front(), Eigen::VectorXd::Constant(6, 42.0));
  }
}

TEST(TesseractKinematicsUnit, CalibratedInvKinInterfaceAndClone)  // NOLINT
{
  const CalibratedABB abb(0.001, 0.001);
  const auto& inv_kin = *abb.inv_kin;

  EXPECT_EQ(inv_kin.getSolverName(), DEFAULT_CALIBRATED_INV_KIN_SOLVER_NAME);
  EXPECT_EQ(inv_kin.numJoints(), 6);
  EXPECT_EQ(inv_kin.getJointIds(), abb.opw->getJointIds());
  EXPECT_EQ(inv_kin.getBaseLinkId(), ABB_BASE_LINK);
  EXPECT_EQ(inv_kin.getWorkingFrame(), ABB_BASE_LINK);
  EXPECT_EQ(inv_kin.getTipLinkIds(), std::vector<tesseract::common::LinkId>{ ABB_MANIP_TIP_LINK });
  EXPECT_EQ(inv_kin.getConfig().max_iterations, 10);

  const Eigen::VectorXd q = (Eigen::VectorXd(6) << 0.3, 0.2, 0.1, 0.5, 0.7, -0.4).finished();
  const Eigen::VectorXd seed = Eigen::VectorXd::Zero(6);
  const auto expected = inv_kin.calcInvKin(target(abb.fk(q)), seed);

  const auto cloned = inv_kin.clone();
  EXPECT_EQ(cloned->getSolverName(), inv_kin.getSolverName());
  EXPECT_EQ(cloned->calcInvKin(target(abb.fk(q)), seed), expected);

  CalibratedInvKin assigned(makeOPWInvKinABB(*abb.scene_graph), abb.fwd_kin->clone(), {}, "other");
  assigned = inv_kin;
  EXPECT_EQ(assigned.getSolverName(), inv_kin.getSolverName());
  EXPECT_EQ(assigned.calcInvKin(target(abb.fk(q)), seed), expected);
}

TEST(TesseractKinematicsUnit, CalibratedInvKinConstructionErrors)  // NOLINT
{
  const tesseract::common::GeneralResourceLocator locator;
  const auto scene_graph = getSceneGraphABB(locator);
  auto fwd = [&] { return std::make_unique<KDLFwdKinChain>(*scene_graph, ABB_BASE_LINK, ABB_MANIP_TIP_LINK); };
  auto opw = [&] { return makeOPWInvKinABB(*scene_graph); };

  EXPECT_NO_THROW((CalibratedInvKin{ opw(), fwd() }));           // NOLINT
  EXPECT_ANY_THROW((CalibratedInvKin{ nullptr, fwd() }));        // NOLINT
  EXPECT_ANY_THROW((CalibratedInvKin{ opw(), nullptr }));        // NOLINT
  EXPECT_ANY_THROW((CalibratedInvKin{ opw(), fwd(), {}, "" }));  // NOLINT

  {  // Tip link not reported by the calibrated forward kinematics
    auto short_chain = std::make_unique<KDLFwdKinChain>(*scene_graph, ABB_BASE_LINK, "link_6");
    EXPECT_ANY_THROW((CalibratedInvKin{ opw(), std::move(short_chain) }));  // NOLINT
  }
  {  // Base link differs from the nominal working frame
    auto other_base = std::make_unique<KDLFwdKinChain>(*scene_graph, "link_1", ABB_MANIP_TIP_LINK);
    EXPECT_ANY_THROW((CalibratedInvKin{ opw(), std::move(other_base) }));  // NOLINT
  }
  {  // Same joints in a different order
    auto chain = std::make_unique<KDLFwdKinChain>(*scene_graph, ABB_BASE_LINK, ABB_MANIP_TIP_LINK);
    auto nominal = std::make_unique<OPWInvKin>(getOPWKinematicsParamABB(),
                                               ABB_BASE_LINK,
                                               ABB_MANIP_TIP_LINK,
                                               std::vector<JointId>{ JointId("joint_1"),
                                                                     JointId("joint_2"),
                                                                     JointId("joint_3"),
                                                                     JointId("joint_4"),
                                                                     JointId("joint_6"),
                                                                     JointId("joint_5") });
    EXPECT_ANY_THROW((CalibratedInvKin{ std::move(nominal), std::move(chain) }));  // NOLINT
  }

  const auto config_throws = [&](const CalibratedInvKin::Config& config) {
    EXPECT_ANY_THROW((CalibratedInvKin{ opw(), fwd(), config }));  // NOLINT
  };
  CalibratedInvKin::Config config;
  config.max_iterations = -1;
  config_throws(config);
  config = {};
  config.position_tolerance = 0;
  config_throws(config);
  config = {};
  config.orientation_tolerance = -1;
  config_throws(config);
  config = {};
  config.damping = -1;
  config_throws(config);
  config = {};
  config.max_joint_displacement = 0;
  config_throws(config);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
