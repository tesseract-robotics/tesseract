#include <tesseract/common/macros.h>
#include <tesseract/common/logging.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <algorithm>
#include <unordered_set>
#include <vector>
#include <omp.h>
#include <cmath>
#include <fstream>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/urdf/urdf_parser.h>

#include <tesseract/srdf/srdf_model.h>

#include <tesseract/geometry/impl/box.h>
#include <tesseract/geometry/impl/sphere.h>

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/manipulator_info.h>
#include <tesseract/common/utils.h>

#include <tesseract/scene_graph/graph.h>
#include <tesseract/scene_graph/link.h>
#include <tesseract/scene_graph/joint.h>
#include <tesseract/scene_graph/scene_state.h>

#include <tesseract/state_solver/state_solver.h>
#include <tesseract/state_solver/kdl/kdl_state_solver.h>

#include <tesseract/kinematics/joint_group.h>
#include <tesseract/kinematics/kinematic_group.h>

#include <tesseract/collision/discrete_contact_manager.h>
#include <tesseract/collision/continuous_contact_manager.h>
#include <tesseract/collision/types.h>

#include <tesseract/environment/environment.h>
#include <tesseract/environment/environment_monitor_interface.h>
#include <tesseract/environment/command.h>
#include <tesseract/environment/commands.h>
#include <tesseract/environment/utils.h>
#include <tesseract/common/types.h>

using namespace tesseract::scene_graph;
using namespace tesseract::srdf;
using namespace tesseract::collision;
using namespace tesseract::environment;
using tesseract::common::JointId;
using tesseract::common::LinkId;

Eigen::Isometry3d tcpCallback(const tesseract::common::ManipulatorInfo& mi)
{
  const std::string& tcp_offset_name = std::get<0>(mi.tcp_offset).name();
  if (tcp_offset_name == "laser_callback")
    return Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.1);

  throw std::runtime_error("TCPCallback failed to find tcp!");
}

SceneGraph::Ptr getSceneGraph(const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf";
  return tesseract::urdf::parseURDFFile(locator.locateResource(path)->getFilePath(), locator);
}

SRDFModel::Ptr getSRDFModel(const SceneGraph& scene_graph, const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf";

  auto srdf = std::make_shared<SRDFModel>();
  srdf->initFile(scene_graph, locator.locateResource(path)->getFilePath(), locator);

  return srdf;
}

std::string getSceneGraphString(const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf";

  std::ifstream f(locator.locateResource(path)->getFilePath());
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

std::string getSRDFModelString(const tesseract::common::ResourceLocator& locator)
{
  std::string path = "package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf";

  std::ifstream f(locator.locateResource(path)->getFilePath());
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

SceneGraph::Ptr getSubSceneGraph()
{
  SceneGraph::Ptr subgraph = std::make_shared<SceneGraph>();
  subgraph->setName("subgraph");

  // Now add a link to empty environment
  auto visual = std::make_shared<Visual>();
  visual->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);
  auto collision = std::make_shared<Collision>();
  collision->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);

  const std::string link_name1 = "subgraph_base_link";
  const std::string link_name2 = "subgraph_link_1";
  const std::string joint_name1 = "subgraph_joint1";
  Link link_1(link_name1);
  link_1.visual.push_back(visual);
  link_1.collision.push_back(collision);
  Link link_2(link_name2);

  Joint joint_1(joint_name1);
  joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
  joint_1.parent_link_id = link_name1;
  joint_1.child_link_id = link_name2;
  joint_1.type = JointType::FIXED;

  subgraph->addLink(link_1);
  subgraph->addLink(link_2);
  subgraph->addJoint(joint_1);

  return subgraph;
}

void runGetLinkTransformsTest(Environment& env)
{
  StateSolver::Ptr state_solver = env.getStateSolver();
  for (int i = 0; i < 20; ++i)
  {
    SceneState random_state = state_solver->getRandomState();
    env.setState(random_state.joints);

    std::vector<tesseract::common::LinkId> link_ids = env.getLinkIds();

    std::vector<tesseract::common::JointId> joint_ids = env.getActiveJointIds();
    Eigen::VectorXd joint_values = random_state.getJointValues(joint_ids);

    SceneState env_state = env.getState();
    tesseract::common::VectorIsometry3d link_transforms = env.getLinkTransforms();
    tesseract::common::LinkIdTransformMap link_transforms2;
    env.getLinkTransforms(link_transforms2, joint_ids, joint_values);

    tesseract::common::LinkIdTransformMap link_transforms3;
    env.getLinkTransforms(link_transforms3, joint_ids, joint_values, env.getCurrentFloatingJointValues());
    for (std::size_t i = 0; i < link_ids.size(); ++i)
    {
      const tesseract::common::LinkId& link_id = link_ids.at(i);
      EXPECT_TRUE(env_state.link_transforms.at(link_id).isApprox(link_transforms.at(i), 1e-6));
      EXPECT_TRUE(env_state.link_transforms.at(link_id).isApprox(link_transforms2.at(link_id), 1e-6));
      EXPECT_TRUE(env_state.link_transforms.at(link_id).isApprox(link_transforms3.at(link_id), 1e-6));
      EXPECT_TRUE(env_state.link_transforms.at(link_id).isApprox(env.getLinkTransform(link_id), 1e-6));
    }
  }

  // Check relative link transform
  std::vector<tesseract::common::LinkId> link_ids = env.getLinkIds();
  SceneState env_state = env.getState();
  for (const auto& link1 : link_ids)
  {
    for (const auto& link2 : link_ids)
    {
      Eigen::Isometry3d t1 = env_state.link_transforms.at(link1).inverse() * env_state.link_transforms.at(link2);
      Eigen::Isometry3d t2 = env.getRelativeLinkTransform(link1, link2);
      EXPECT_TRUE(t1.isApprox(t2, 1e-6));
    }
  }
}

enum class EnvironmentInitType : std::uint8_t
{
  OBJECT,
  STRING,
  FILEPATH
};

Environment::Ptr getEnvironment(EnvironmentInitType init_type = EnvironmentInitType::OBJECT)
{
  tesseract::common::GeneralResourceLocator locator;

  auto env = std::make_shared<Environment>();
  EXPECT_TRUE(env != nullptr);
  EXPECT_EQ(0, env->getRevision());
  EXPECT_EQ(0, env->getInitRevision());
  EXPECT_EQ(0, env->getCommandHistory().size());
  EXPECT_FALSE(env->reset());
  EXPECT_FALSE(env->isInitialized());
  EXPECT_TRUE(env->clone() != nullptr);
  EXPECT_TRUE(env->getEventCallbacks().empty());
  EXPECT_TRUE(env->getResourceLocator() == nullptr);

  bool success = false;
  switch (init_type)
  {
    case EnvironmentInitType::OBJECT:
    {
      tesseract::scene_graph::SceneGraph::Ptr scene_graph = getSceneGraph(locator);
      EXPECT_TRUE(scene_graph != nullptr);

      // Check to make sure all links are enabled
      for (const auto& link : scene_graph->getLinks())
      {
        EXPECT_TRUE(scene_graph->getLinkCollisionEnabled(link->getName()));
        EXPECT_TRUE(scene_graph->getLinkVisibility(link->getName()));
      }

      auto srdf = getSRDFModel(*scene_graph, locator);
      EXPECT_TRUE(srdf != nullptr);

      success = env->init(*scene_graph, srdf);
      EXPECT_TRUE(env->getResourceLocator() == nullptr);
      env->setResourceLocator(std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
    case EnvironmentInitType::STRING:
    {
      std::string urdf_string = getSceneGraphString(locator);
      std::string srdf_string = getSRDFModelString(locator);
      success = env->init(urdf_string, srdf_string, std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
    case EnvironmentInitType::FILEPATH:
    {
      std::filesystem::path urdf_path(
          locator.locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
      std::filesystem::path srdf_path(
          locator.locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());

      success = env->init(urdf_path, srdf_path, std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
  }

  Environment::ConstPtr env_const = env;
  EXPECT_TRUE(success);
  EXPECT_EQ(3, env->getRevision());
  EXPECT_EQ(3, env->getInitRevision());
  EXPECT_TRUE(env->isInitialized());

  // Check to make sure all links are enabled
  for (const auto& link : env->getSceneGraph()->getLinks())
  {
    EXPECT_TRUE(env->getSceneGraph()->getLinkCollisionEnabled(link->getName()));
    EXPECT_TRUE(env->getSceneGraph()->getLinkVisibility(link->getName()));
  }

  EXPECT_EQ(env->getFindTCPOffsetCallbacks().size(), 0);
  env->addFindTCPOffsetCallback(tcpCallback);
  EXPECT_EQ(env->getFindTCPOffsetCallbacks().size(), 1);

  // Check Group Names
  tesseract::srdf::GroupNames group_names = env->getGroupNames();
  std::vector<std::string> group_names_v(group_names.begin(), group_names.end());
  EXPECT_EQ(group_names_v.size(), 2);
  EXPECT_EQ(group_names_v[0], "manipulator");
  EXPECT_EQ(group_names_v[1], "manipulator_joint_group");

  // Check Group Joint Names
  std::vector<tesseract::common::JointId> target_joint_ids = { "joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                                               "joint_a5", "joint_a6", "joint_a7" };
  {
    std::vector<tesseract::common::JointId> joint_ids = env->getGroupJointIds("manipulator");
    EXPECT_TRUE(tesseract::common::isIdentical(joint_ids, target_joint_ids));
  }

  {
    std::vector<tesseract::common::JointId> joint_ids = env->getGroupJointIds("manipulator_joint_group");
    EXPECT_TRUE(tesseract::common::isIdentical(joint_ids, target_joint_ids));
  }

  // Check Get Joint Group
  auto jg = env->getJointGroup("manipulator");
  EXPECT_TRUE(jg != nullptr);

  EXPECT_ANY_THROW(env->getJointGroup("does_not_exist"));  // NOLINT

  // Check Get Joint Group
  auto kg = env->getKinematicGroup("manipulator");
  EXPECT_TRUE(kg != nullptr);

  EXPECT_ANY_THROW(env->getKinematicGroup("does_not_exist"));  // NOLINT

  // Check Kinematics Information
  tesseract::srdf::KinematicsInformation kin_info = env->getKinematicsInformation();
  std::vector<std::string> group_names_ki(kin_info.group_names.begin(), kin_info.group_names.end());
  EXPECT_EQ(group_names_ki.size(), 2);
  EXPECT_EQ(group_names_ki[0], "manipulator");
  EXPECT_EQ(group_names_ki[1], "manipulator_joint_group");

  // Check allowed collision matrix is not nullptr
  EXPECT_TRUE(env->getDiscreteContactManager()->getContactAllowedValidator() != nullptr);
  EXPECT_TRUE(env->getContinuousContactManager()->getContactAllowedValidator() != nullptr);

  // Get active contact managers
  {
    tesseract::common::ContactManagersPluginInfo cm_info = env->getContactManagersPluginInfo();
    EXPECT_EQ(cm_info.discrete_plugin_infos.default_plugin, "BulletDiscreteBVHManager");
    EXPECT_EQ(cm_info.continuous_plugin_infos.default_plugin, "BulletCastBVHManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteBVHManager");
    EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastBVHManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getCollisionObjects().size(), 8);
    EXPECT_EQ(env->getContinuousContactManager()->getCollisionObjects().size(), 8);
  }
  {
    env->setActiveDiscreteContactManager("BulletDiscreteSimpleManager");
    env->setActiveContinuousContactManager("BulletCastSimpleManager");
    tesseract::common::ContactManagersPluginInfo cm_info = env->getContactManagersPluginInfo();
    EXPECT_EQ(cm_info.discrete_plugin_infos.default_plugin, "BulletDiscreteSimpleManager");
    EXPECT_EQ(cm_info.continuous_plugin_infos.default_plugin, "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteSimpleManager");
    EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getCollisionObjects().size(), 8);
    EXPECT_EQ(env->getContinuousContactManager()->getCollisionObjects().size(), 8);
  }
  {
    env->setActiveDiscreteContactManager("does_not_exist");
    env->setActiveContinuousContactManager("does_not_exist");
    tesseract::common::ContactManagersPluginInfo cm_info = env->getContactManagersPluginInfo();
    EXPECT_EQ(cm_info.discrete_plugin_infos.default_plugin, "BulletDiscreteSimpleManager");
    EXPECT_EQ(cm_info.continuous_plugin_infos.default_plugin, "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteSimpleManager");
    EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getCollisionObjects().size(), 8);
    EXPECT_EQ(env->getContinuousContactManager()->getCollisionObjects().size(), 8);
  }
  {
    env->clearCachedDiscreteContactManager();
    env->clearCachedContinuousContactManager();
    tesseract::common::ContactManagersPluginInfo cm_info = env->getContactManagersPluginInfo();
    EXPECT_EQ(cm_info.discrete_plugin_infos.default_plugin, "BulletDiscreteSimpleManager");
    EXPECT_EQ(cm_info.continuous_plugin_infos.default_plugin, "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteSimpleManager");
    EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastSimpleManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getCollisionObjects().size(), 8);
    EXPECT_EQ(env->getContinuousContactManager()->getCollisionObjects().size(), 8);
  }
  {
    env->setActiveDiscreteContactManager("BulletDiscreteBVHManager");
    env->setActiveContinuousContactManager("BulletCastBVHManager");
    tesseract::common::ContactManagersPluginInfo cm_info = env->getContactManagersPluginInfo();
    EXPECT_EQ(cm_info.discrete_plugin_infos.default_plugin, "BulletDiscreteBVHManager");
    EXPECT_EQ(cm_info.continuous_plugin_infos.default_plugin, "BulletCastBVHManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteBVHManager");
    EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastBVHManager");
    EXPECT_EQ(env->getDiscreteContactManager()->getCollisionObjects().size(), 8);
    EXPECT_EQ(env->getContinuousContactManager()->getCollisionObjects().size(), 8);
  }

  // Test getting contact managers
  {
    EXPECT_EQ(env->getDiscreteContactManager("BulletDiscreteSimpleManager")->getName(), "BulletDiscreteSimpleManager");
    EXPECT_EQ(env->getContinuousContactManager("BulletCastSimpleManager")->getName(), "BulletCastSimpleManager");
  }

  // Failed
  EXPECT_TRUE(env->getDiscreteContactManager("does_not_exist") == nullptr);
  EXPECT_TRUE(env->getContinuousContactManager("does_not_exist") == nullptr);

  return env;
}

Environment::Ptr getEnvironmentURDFOnly(EnvironmentInitType init_type)
{
  tesseract::common::GeneralResourceLocator locator;

  auto env = std::make_shared<Environment>();
  EXPECT_TRUE(env != nullptr);
  EXPECT_EQ(0, env->getRevision());
  EXPECT_EQ(0, env->getInitRevision());
  EXPECT_EQ(0, env->getCommandHistory().size());
  EXPECT_FALSE(env->reset());
  EXPECT_FALSE(env->isInitialized());
  EXPECT_TRUE(env->clone() != nullptr);

  bool success = false;
  switch (init_type)
  {
    case EnvironmentInitType::OBJECT:
    {
      tesseract::scene_graph::SceneGraph::Ptr scene_graph = getSceneGraph(locator);
      EXPECT_TRUE(scene_graph != nullptr);

      // Check to make sure all links are enabled
      for (const auto& link : scene_graph->getLinks())
      {
        EXPECT_TRUE(scene_graph->getLinkCollisionEnabled(link->getName()));
        EXPECT_TRUE(scene_graph->getLinkVisibility(link->getName()));
      }

      success = env->init(*scene_graph);
      EXPECT_TRUE(env->getResourceLocator() == nullptr);
      env->setResourceLocator(std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
    case EnvironmentInitType::STRING:
    {
      std::string urdf_string = getSceneGraphString(locator);
      success = env->init(urdf_string, std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
    case EnvironmentInitType::FILEPATH:
    {
      std::filesystem::path urdf_path(
          locator.locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
      success = env->init(urdf_path, std::make_shared<tesseract::common::GeneralResourceLocator>());
      EXPECT_TRUE(env->getResourceLocator() != nullptr);
      break;
    }
  }

  Environment::ConstPtr env_const = env;
  EXPECT_TRUE(success);
  EXPECT_EQ(1, env->getRevision());
  EXPECT_EQ(1, env->getInitRevision());
  EXPECT_TRUE(env->isInitialized());

  // Check to make sure all links are enabled
  for (const auto& link : env->getSceneGraph()->getLinks())
  {
    EXPECT_TRUE(env->getSceneGraph()->getLinkCollisionEnabled(link->getName()));
    EXPECT_TRUE(env->getSceneGraph()->getLinkVisibility(link->getName()));
  }

  EXPECT_TRUE(env->getDiscreteContactManager() == nullptr);
  EXPECT_TRUE(env->getContinuousContactManager() == nullptr);

  return env;
}

TEST(TesseractEnvironmentUnit, EnvInitURDFOnlyUnit)  // NOLINT
{
  getEnvironmentURDFOnly(EnvironmentInitType::OBJECT);
  getEnvironmentURDFOnly(EnvironmentInitType::STRING);
  getEnvironmentURDFOnly(EnvironmentInitType::FILEPATH);
}

TEST(TesseractEnvironmentUnit, EnvInitFailuresUnit)  // NOLINT
{
  auto rl = std::make_shared<tesseract::common::GeneralResourceLocator>();
  {
    auto env = std::make_shared<Environment>();
    EXPECT_TRUE(env != nullptr);
    EXPECT_EQ(0, env->getRevision());
    EXPECT_EQ(0, env->getInitRevision());
    EXPECT_FALSE(env->reset());
    EXPECT_FALSE(env->isInitialized());
    EXPECT_TRUE(env->clone() != nullptr);
  }

  {  // Test Empty commands
    Commands commands;
    auto env = std::make_shared<Environment>();

    EXPECT_FALSE(env->init(commands));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test scene graph is not first command
    Commands commands;
    auto env = std::make_shared<Environment>();
    auto cmd = std::make_shared<MoveJointCommand>("joint_name", "parent_link");
    commands.push_back(cmd);
    EXPECT_FALSE(env->init(commands));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test Empty URDF String
    auto env = std::make_shared<Environment>();
    std::string urdf_string;
    EXPECT_FALSE(env->init(urdf_string, rl));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test bad URDF file path
    auto env = std::make_shared<Environment>();
    std::filesystem::path urdf_path("/usr/tmp/doesnotexist.urdf");
    EXPECT_FALSE(env->init(urdf_path, rl));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test Empty URDF String with srdf
    auto env = std::make_shared<Environment>();
    std::string urdf_string;
    std::string srdf_string = getSRDFModelString(*rl);
    EXPECT_FALSE(env->init(urdf_string, srdf_string, rl));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test bad URDF file path with srdf
    auto env = std::make_shared<Environment>();
    std::filesystem::path urdf_path("/usr/tmp/doesnotexist.urdf");
    std::filesystem::path srdf_path(
        rl->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.srdf")->getFilePath());
    EXPECT_FALSE(env->init(urdf_path, srdf_path, rl));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test URDF String with empty srdf
    auto env = std::make_shared<Environment>();
    std::string urdf_string = getSceneGraphString(*rl);
    std::string srdf_string;
    EXPECT_FALSE(env->init(urdf_string, srdf_string, rl));
    EXPECT_FALSE(env->isInitialized());
  }

  {  // Test URDF file path with bad srdf path
    auto env = std::make_shared<Environment>();
    std::filesystem::path urdf_path(
        rl->locateResource("package://tesseract/support/urdf/lbr_iiwa_14_r820.urdf")->getFilePath());
    std::filesystem::path srdf_path("/usr/tmp/doesnotexist.srdf");
    EXPECT_FALSE(env->init(urdf_path, srdf_path, rl));
    EXPECT_FALSE(env->isInitialized());
  }
}

TEST(TesseractEnvironmentUnit, EnvCloneContactManagerUnit)  // NOLINT
{
  {  // Get the environment
    auto env = getEnvironment(EnvironmentInitType::OBJECT);

    // Test after clone if active list correct
    tesseract::collision::DiscreteContactManager::Ptr discrete_manager = env->getDiscreteContactManager();
    const std::vector<tesseract::common::LinkId> e_active_list = env->getActiveLinkIds();
    const std::unordered_set<tesseract::common::LinkId> expected(e_active_list.begin(), e_active_list.end());
    EXPECT_EQ(discrete_manager->getActiveCollisionObjects(), expected);

    tesseract::collision::ContinuousContactManager::Ptr cast_manager = env->getContinuousContactManager();
    EXPECT_EQ(cast_manager->getActiveCollisionObjects(), expected);
  }

  {  // Get the environment
    auto env = getEnvironment(EnvironmentInitType::STRING);

    // Test after clone if active list correct
    tesseract::collision::DiscreteContactManager::Ptr discrete_manager = env->getDiscreteContactManager();
    const std::vector<tesseract::common::LinkId> e_active_list = env->getActiveLinkIds();
    const std::unordered_set<tesseract::common::LinkId> expected(e_active_list.begin(), e_active_list.end());
    EXPECT_EQ(discrete_manager->getActiveCollisionObjects(), expected);

    tesseract::collision::ContinuousContactManager::Ptr cast_manager = env->getContinuousContactManager();
    EXPECT_EQ(cast_manager->getActiveCollisionObjects(), expected);
  }

  {  // Get the environment
    auto env = getEnvironment(EnvironmentInitType::FILEPATH);

    // Test after clone if active list correct
    tesseract::collision::DiscreteContactManager::Ptr discrete_manager = env->getDiscreteContactManager();
    const std::vector<tesseract::common::LinkId> e_active_list = env->getActiveLinkIds();
    const std::unordered_set<tesseract::common::LinkId> expected(e_active_list.begin(), e_active_list.end());
    EXPECT_EQ(discrete_manager->getActiveCollisionObjects(), expected);

    tesseract::collision::ContinuousContactManager::Ptr cast_manager = env->getContinuousContactManager();
    EXPECT_EQ(cast_manager->getActiveCollisionObjects(), expected);
  }
}

TEST(TesseractEnvironmentUnit, EnvAddAndRemoveAllowedCollisionCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  int callback_counter{ 0 };
  EventCallbackFn callback = [&callback_counter](const Event& /*event*/) { ++callback_counter; };

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->removeEventCallback(0);
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->clearEventCallbacks();
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  EXPECT_EQ(callback_counter, 0);

  std::string l1 = "link_1";
  std::string l2 = "link_6";
  std::string r = "Unit Test";

  tesseract::common::AllowedCollisionMatrix::ConstPtr acm = env->getAllowedCollisionMatrix();
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "base_link" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_2" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_3" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_4" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_5" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_6" }));
  EXPECT_TRUE(acm->isCollisionAllowed({ l1, "link_7" }));
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  // Remove allowed collision
  tesseract::common::AllowedCollisionMatrix remove_ac;
  remove_ac.addAllowedCollision(l1, l2, "remove");
  auto cmd_remove = std::make_shared<ModifyAllowedCollisionsCommand>(remove_ac, ModifyAllowedCollisionsType::REMOVE);
  EXPECT_EQ(cmd_remove->getType(), CommandType::MODIFY_ALLOWED_COLLISIONS);
  EXPECT_EQ(cmd_remove->getAllowedCollisionMatrix().getAllAllowedCollisions().size(), 1);
  EXPECT_TRUE(cmd_remove->getAllowedCollisionMatrix().isCollisionAllowed({ l1, l2 }));

  EXPECT_TRUE(env->applyCommand(cmd_remove));
  EXPECT_EQ(callback_counter, 2);

  EXPECT_FALSE(acm->isCollisionAllowed({ l1, l2 }));
  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_EQ(env->getCommandHistory().back(), cmd_remove);

  // Add allowed collision back
  tesseract::common::AllowedCollisionMatrix add_ac;
  add_ac.addAllowedCollision(l1, l2, r);
  auto cmd_add = std::make_shared<ModifyAllowedCollisionsCommand>(add_ac, ModifyAllowedCollisionsType::ADD);
  EXPECT_EQ(cmd_add->getType(), CommandType::MODIFY_ALLOWED_COLLISIONS);
  EXPECT_EQ(cmd_add->getAllowedCollisionMatrix().getAllAllowedCollisions().size(), 1);
  EXPECT_TRUE(cmd_add->getAllowedCollisionMatrix().isCollisionAllowed({ l1, l2 }));

  EXPECT_TRUE(env->applyCommand(cmd_add));
  EXPECT_EQ(callback_counter, 4);

  EXPECT_TRUE(acm->isCollisionAllowed({ l1, l2 }));
  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);
  EXPECT_EQ(env->getCommandHistory().back(), cmd_add);

  // Remove allowed collision
  auto cmd_remove_link = std::make_shared<RemoveAllowedCollisionLinkCommand>(l1);
  EXPECT_EQ(cmd_remove_link->getType(), CommandType::REMOVE_ALLOWED_COLLISION_LINK);
  EXPECT_EQ(cmd_remove_link->getLinkId(), l1);

  EXPECT_TRUE(env->applyCommand(cmd_remove_link));
  EXPECT_EQ(callback_counter, 6);

  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "base_link" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_2" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_3" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_4" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_5" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_6" }));
  EXPECT_FALSE(acm->isCollisionAllowed({ l1, "link_7" }));
  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);
  EXPECT_EQ(env->getCommandHistory().back(), cmd_remove_link);
}

TEST(TesseractEnvironmentUnit, EnvAddandRemoveLink)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  auto visual = std::make_shared<Visual>();
  visual->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);
  auto collision = std::make_shared<Collision>();
  collision->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);

  const std::string link_name1 = "link_n1";
  const std::string link_name2 = "link_n2";
  const std::string joint_name1 = "joint_n1";
  Link link_1(link_name1);
  link_1.visual.push_back(visual);
  link_1.collision.push_back(collision);
  Link link_2(link_name2);

  Joint joint_1(joint_name1);
  joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
  joint_1.parent_link_id = link_name1;
  joint_1.child_link_id = link_name2;
  joint_1.type = JointType::FIXED;

  {
    auto cmd = std::make_shared<AddLinkCommand>(link_1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_LINK);
    EXPECT_TRUE(cmd->getLink() != nullptr);
    EXPECT_TRUE(cmd->getJoint() == nullptr);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_TRUE(env->getDiscreteContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getDiscreteContactManager()->hasCollisionObject(link_name2));
  EXPECT_TRUE(env->getContinuousContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getContinuousContactManager()->hasCollisionObject(link_name2));

  std::vector<std::string> link_names = tesseract::common::toNames(env->getLinkIds());
  std::vector<std::string> joint_names = tesseract::common::toNames(env->getJointIds());
  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), "joint_" + link_name1) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("joint_" + link_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("joint_" + link_name1) == state.joints.end());

  {
    auto cmd = std::make_shared<AddLinkCommand>(link_2, joint_1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_LINK);
    EXPECT_TRUE(cmd->getLink() != nullptr);
    EXPECT_TRUE(cmd->getJoint() != nullptr);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  link_names = tesseract::common::toNames(env->getLinkIds());
  joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "before_remove_link_unit.dot");

  {
    auto cmd = std::make_shared<RemoveLinkCommand>(link_name1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_LINK);
    EXPECT_EQ(cmd->getLinkId(), link_name1);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);
  EXPECT_FALSE(env->getDiscreteContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getDiscreteContactManager()->hasCollisionObject(link_name2));
  EXPECT_FALSE(env->getContinuousContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getContinuousContactManager()->hasCollisionObject(link_name2));

  link_names = tesseract::common::toNames(env->getLinkIds());
  joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) == link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), "joint_" + link_name1) == joint_names.end());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) == link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) == joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name1) == state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("joint_" + link_name1) == state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("joint_" + link_name1) == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) == state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) == state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "after_remove_link_unit.dot");

  // Test against double removing
  {
    auto cmd = std::make_shared<RemoveLinkCommand>(link_name1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_LINK);
    EXPECT_EQ(cmd->getLinkId(), link_name1);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);

  {
    auto cmd = std::make_shared<RemoveLinkCommand>(link_name2);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_LINK);
    EXPECT_EQ(cmd->getLinkId(), link_name2);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);

  {
    auto cmd = std::make_shared<RemoveJointCommand>(joint_name1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_JOINT);
    EXPECT_EQ(cmd->getJointId(), joint_name1);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);

  {
    auto cmd = std::make_shared<RemoveJointCommand>("joint_" + link_name1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_JOINT);
    EXPECT_EQ(cmd->getJointId(), "joint_" + link_name1);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);

  {  // Test when joint child link name does not match link names
    const std::string link_name3 = "link_n3";
    const std::string joint_name3 = "joint_n3";
    Link link_3(link_name3);

    Joint joint_3(joint_name3);
    joint_3.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_3.parent_link_id = link_name1;
    joint_3.child_link_id = "does_not_exist";
    joint_3.type = JointType::FIXED;

    EXPECT_ANY_THROW((void)std::make_shared<AddLinkCommand>(link_3, joint_3));  // NOLINT
  }
}

void runEnvAddandRemoveTrajectoryLink(AddTrajectoryLinkCommand::Method method)
{
  // Get the environment
  auto env = getEnvironment();

  tesseract::common::JointTrajectory trajectory;
  trajectory.push_back(tesseract::common::JointState({ "joint_a1", "joint_a2" }, Eigen::VectorXd::Zero(2)));
  trajectory.push_back(tesseract::common::JointState({ "joint_a1", "joint_a2" }, Eigen::VectorXd::Ones(2)));

  std::string link_name = "traj_link";
  std::string parent_link_name = "base_link";

  {
    auto cmd = std::make_shared<AddTrajectoryLinkCommand>(link_name, parent_link_name, trajectory, false, method);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_TRAJECTORY_LINK);
    EXPECT_TRUE(cmd->getLinkId() == link_name);
    EXPECT_TRUE(cmd->getParentLinkId() == parent_link_name);
    EXPECT_TRUE(!cmd->getTrajectory().empty());
    EXPECT_TRUE(cmd->replaceAllowed() == false);
    EXPECT_EQ(cmd->getMethod(), method);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_TRUE(env->getDiscreteContactManager()->hasCollisionObject(link_name));
  EXPECT_TRUE(env->getContinuousContactManager()->hasCollisionObject(link_name));

  std::vector<std::string> link_names = tesseract::common::toNames(env->getLinkIds());
  std::vector<std::string> joint_names = tesseract::common::toNames(env->getJointIds());
  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), "joint_" + link_name) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("joint_" + link_name) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("joint_" + link_name) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "before_remove_traj_link_unit.dot");

  {
    auto cmd = std::make_shared<RemoveLinkCommand>(link_name);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_LINK);
    EXPECT_EQ(cmd->getLinkId(), link_name);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);
  EXPECT_FALSE(env->getDiscreteContactManager()->hasCollisionObject(link_name));
  EXPECT_FALSE(env->getContinuousContactManager()->hasCollisionObject(link_name));

  link_names = tesseract::common::toNames(env->getLinkIds());
  joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name) == link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), "joint_" + link_name) == joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), link_name) == joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name) == state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("joint_" + link_name) == state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("joint_" + link_name) == state.joints.end());
  EXPECT_TRUE(state.joint_transforms.find(link_name) == state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(link_name) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "after_remove_traj_link_unit.dot");

  // Test against double removing
  {
    auto cmd = std::make_shared<RemoveLinkCommand>(link_name);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_LINK);
    EXPECT_EQ(cmd->getLinkId(), link_name);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  {
    auto cmd = std::make_shared<RemoveJointCommand>("joint_" + link_name);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::REMOVE_JOINT);
    EXPECT_EQ(cmd->getJointId(), "joint_" + link_name);
    EXPECT_FALSE(env->applyCommand(cmd));
  }
  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);
}

TEST(TesseractEnvironmentUnit, EnvAddandRemoveTrajectoryLink)  // NOLINT
{
  runEnvAddandRemoveTrajectoryLink(AddTrajectoryLinkCommand::Method::PER_STATE_OBJECTS);
  runEnvAddandRemoveTrajectoryLink(AddTrajectoryLinkCommand::Method::PER_STATE_CONVEX_HULL);
  runEnvAddandRemoveTrajectoryLink(AddTrajectoryLinkCommand::Method::GLOBAL_PER_LINK_CONVEX_HULL);
  runEnvAddandRemoveTrajectoryLink(AddTrajectoryLinkCommand::Method::GLOBAL_CONVEX_HULL);
}

void runEnvAddTrajectoryLinkMultiState(AddTrajectoryLinkCommand::Method method)
{
  // Get the environment
  auto env = getEnvironment();

  // Build a trajectory that (a) spans more than two states, so AddTrajectoryLinkCommand's
  // per-state loop body runs repeatedly, and (b) changes its joint ID set between states, so
  // the loop re-resolves the joint ids on the !isIdentical path as well as the empty path.
  tesseract::common::JointTrajectory trajectory;
  trajectory.push_back(tesseract::common::JointState({ "joint_a1", "joint_a2" }, Eigen::VectorXd::Zero(2)));
  trajectory.push_back(
      tesseract::common::JointState({ "joint_a1", "joint_a2", "joint_a3" }, Eigen::VectorXd::Constant(3, 0.25)));
  trajectory.push_back(
      tesseract::common::JointState({ "joint_a1", "joint_a2", "joint_a3" }, Eigen::VectorXd::Constant(3, 0.5)));

  const std::string link_name = "traj_link_multi";
  const std::string parent_link_name = "base_link";

  auto cmd = std::make_shared<AddTrajectoryLinkCommand>(link_name, parent_link_name, trajectory, false, method);
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::ADD_TRAJECTORY_LINK);
  EXPECT_EQ(cmd->getLinkId(), link_name);
  EXPECT_EQ(cmd->getParentLinkId(), parent_link_name);
  EXPECT_EQ(cmd->getMethod(), method);
  EXPECT_EQ(cmd->getTrajectory().size(), 3U);
  ASSERT_TRUE(env->applyCommand(cmd));

  EXPECT_TRUE(env->getDiscreteContactManager()->hasCollisionObject(link_name));
  EXPECT_TRUE(env->getContinuousContactManager()->hasCollisionObject(link_name));

  const std::vector<std::string> link_names = tesseract::common::toNames(env->getLinkIds());
  const std::vector<std::string> joint_names = tesseract::common::toNames(env->getJointIds());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), "joint_" + link_name) != joint_names.end());
}

TEST(TesseractEnvironmentUnit, EnvAddTrajectoryLinkMultiState)  // NOLINT
{
  runEnvAddTrajectoryLinkMultiState(AddTrajectoryLinkCommand::Method::PER_STATE_OBJECTS);
  runEnvAddTrajectoryLinkMultiState(AddTrajectoryLinkCommand::Method::PER_STATE_CONVEX_HULL);
  runEnvAddTrajectoryLinkMultiState(AddTrajectoryLinkCommand::Method::GLOBAL_PER_LINK_CONVEX_HULL);
  runEnvAddTrajectoryLinkMultiState(AddTrajectoryLinkCommand::Method::GLOBAL_CONVEX_HULL);
}

TEST(TesseractEnvironmentUnit, EnvAddKinematicsInformationCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  KinematicsInformation kin_info;

  auto cmd = std::make_shared<AddKinematicsInformationCommand>(kin_info);

  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::ADD_KINEMATICS_INFORMATION);
  KinematicsInformation kin_info2 = cmd->getKinematicsInformation();
  EXPECT_TRUE(kin_info2.group_names == kin_info.group_names);
  EXPECT_TRUE(kin_info2.group_names == kin_info.group_names);
  EXPECT_TRUE(kin_info2.chain_groups == kin_info.chain_groups);
  EXPECT_TRUE(kin_info2.joint_groups == kin_info.joint_groups);
  EXPECT_TRUE(kin_info2.link_groups == kin_info.link_groups);
  EXPECT_TRUE(kin_info2.group_states == kin_info.group_states);
  EXPECT_TRUE(env->applyCommand(cmd));

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
}

TEST(TesseractEnvironmentUnit, EnvAddSceneGraphCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  SceneGraph::Ptr subgraph = std::make_shared<SceneGraph>();
  subgraph->setName("subgraph");

  {  // Adding an empty scene graph which should fail
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_FALSE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  Joint joint_1("provided_subgraph_joint");
  joint_1.parent_link_id = "base_link";
  joint_1.child_link_id = "prefix_subgraph_base_link";
  joint_1.type = JointType::FIXED;

  {  // Adding an empty scene graph which should fail with joint
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph, joint_1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_FALSE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  subgraph = getSubSceneGraph();

  const std::string link_name1 = "subgraph_base_link";
  const std::string link_name2 = "subgraph_link_1";

  {
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_TRUE(env->getDiscreteContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getDiscreteContactManager()->hasCollisionObject(link_name2));
  EXPECT_TRUE(env->getContinuousContactManager()->hasCollisionObject(link_name1));
  EXPECT_FALSE(env->getContinuousContactManager()->hasCollisionObject(link_name2));

  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_TRUE(env->getJoint("subgraph_joint") != nullptr);
  EXPECT_TRUE(env->getLink(link_name1) != nullptr);
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("subgraph_joint") != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("subgraph_joint") == state.joints.end());

  {  // Adding twice with the same name should fail
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_FALSE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);

  // Add subgraph with prefix
  {
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph, "prefix_");
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  state = env->getState();
  EXPECT_TRUE(env->getJoint("prefix_subgraph_joint") != nullptr);
  EXPECT_TRUE(env->getLink("prefix_subgraph_base_link") != nullptr);
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("subgraph_joint") != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("subgraph_joint") == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find("prefix_subgraph_base_link") != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("prefix_subgraph_joint") != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("prefix_subgraph_joint") == state.joints.end());

  // Add subgraph with prefix and joint
  joint_1.child_link_id = "prefix2_subgraph_base_link";
  {
    auto cmd = std::make_shared<AddSceneGraphCommand>(*subgraph, joint_1, "prefix2_");
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::ADD_SCENE_GRAPH);
    EXPECT_TRUE(cmd->getSceneGraph() != nullptr);
    EXPECT_TRUE(env->applyCommand(cmd));
  }

  EXPECT_EQ(env->getRevision(), 6);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 6);

  state = env->getState();
  EXPECT_TRUE(env->getJoint("provided_subgraph_joint") != nullptr);
  EXPECT_TRUE(env->getLink("prefix2_subgraph_base_link") != nullptr);
  EXPECT_TRUE(state.link_transforms.find("prefix2_subgraph_base_link") != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find("provided_subgraph_joint") != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find("provided_subgraph_joint") == state.joints.end());
}

TEST(TesseractEnvironmentUnit, EnvChangeJointLimitsCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  {
    JointLimits::ConstPtr limits = env->getJointLimits("not_in_graph");
    EXPECT_TRUE(limits == nullptr);
  }

  {  // Note that this will fail artificially if the urdf is changed for some reason
    JointLimits::ConstPtr limits = env->getJointLimits("joint_a1");
    EXPECT_NEAR(limits->lower, -2.9668, 1e-5);
    EXPECT_NEAR(limits->upper, 2.9668, 1e-5);
    EXPECT_NEAR(limits->velocity, 1.4834, 1e-5);
    EXPECT_NEAR(limits->effort, 0, 1e-5);
  }

  {
    double new_lower = 1.0;
    double new_upper = 2.0;
    double new_velocity = 3.0;
    double new_acceleration = 4.0;

    int revision = env->getRevision();
    auto cmd_jpl = std::make_shared<ChangeJointPositionLimitsCommand>("joint_a1", new_lower, new_upper);
    EXPECT_EQ(cmd_jpl->getType(), CommandType::CHANGE_JOINT_POSITION_LIMITS);
    EXPECT_EQ(cmd_jpl->getLimits().size(), 1);
    auto it_jpl = cmd_jpl->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jpl != cmd_jpl->getLimits().end());
    EXPECT_EQ(it_jpl->first, "joint_a1");
    EXPECT_NEAR(it_jpl->second.first, new_lower, 1e-6);
    EXPECT_NEAR(it_jpl->second.second, new_upper, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jpl));
    EXPECT_EQ(revision + 1, env->getRevision());
    EXPECT_EQ(revision + 1, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jpl);

    auto cmd_jvl = std::make_shared<ChangeJointVelocityLimitsCommand>("joint_a1", new_velocity);
    EXPECT_EQ(cmd_jvl->getType(), CommandType::CHANGE_JOINT_VELOCITY_LIMITS);
    EXPECT_EQ(cmd_jvl->getLimits().size(), 1);
    auto it_jvl = cmd_jvl->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jvl != cmd_jvl->getLimits().end());
    EXPECT_EQ(it_jvl->first, "joint_a1");
    EXPECT_NEAR(it_jvl->second, new_velocity, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jvl));
    EXPECT_EQ(revision + 2, env->getRevision());
    EXPECT_EQ(revision + 2, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jvl);

    auto cmd_jal = std::make_shared<ChangeJointAccelerationLimitsCommand>("joint_a1", new_acceleration);
    EXPECT_EQ(cmd_jal->getType(), CommandType::CHANGE_JOINT_ACCELERATION_LIMITS);
    EXPECT_EQ(cmd_jal->getLimits().size(), 1);
    auto it_jal = cmd_jal->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jal != cmd_jal->getLimits().end());
    EXPECT_EQ(it_jal->first, "joint_a1");
    EXPECT_NEAR(it_jal->second, new_acceleration, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jal));
    EXPECT_EQ(revision + 3, env->getRevision());
    EXPECT_EQ(revision + 3, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jal);

    // Check that the environment returns the correct limits
    JointLimits new_limits = *(env->getJointLimits("joint_a1"));
    EXPECT_NEAR(new_limits.lower, new_lower, 1e-5);
    EXPECT_NEAR(new_limits.upper, new_upper, 1e-5);
    EXPECT_NEAR(new_limits.velocity, new_velocity, 1e-5);
    EXPECT_NEAR(new_limits.acceleration, new_acceleration, 1e-5);
  }
  {  // call map method
    double new_lower = 1.0;
    double new_upper = 2.0;
    double new_velocity = 3.0;
    double new_acceleration = 4.0;

    std::unordered_map<tesseract::common::JointId, std::pair<double, double>> position_limit_map;
    position_limit_map["joint_a1"] = std::make_pair(new_lower, new_upper);

    std::unordered_map<tesseract::common::JointId, double> velocity_limit_map;
    velocity_limit_map["joint_a1"] = new_velocity;

    std::unordered_map<tesseract::common::JointId, double> acceleration_limit_map;
    acceleration_limit_map["joint_a1"] = new_acceleration;

    int revision = env->getRevision();
    auto cmd_jpl = std::make_shared<ChangeJointPositionLimitsCommand>(position_limit_map);
    EXPECT_EQ(cmd_jpl->getType(), CommandType::CHANGE_JOINT_POSITION_LIMITS);
    EXPECT_EQ(cmd_jpl->getLimits().size(), 1);
    auto it_jpl = cmd_jpl->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jpl != cmd_jpl->getLimits().end());
    EXPECT_EQ(it_jpl->first, "joint_a1");
    EXPECT_NEAR(it_jpl->second.first, new_lower, 1e-6);
    EXPECT_NEAR(it_jpl->second.second, new_upper, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jpl));
    EXPECT_EQ(revision + 1, env->getRevision());
    EXPECT_EQ(revision + 1, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jpl);

    auto cmd_jvl = std::make_shared<ChangeJointVelocityLimitsCommand>(velocity_limit_map);
    EXPECT_EQ(cmd_jvl->getType(), CommandType::CHANGE_JOINT_VELOCITY_LIMITS);
    EXPECT_EQ(cmd_jvl->getLimits().size(), 1);
    auto it_jvl = cmd_jvl->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jvl != cmd_jvl->getLimits().end());
    EXPECT_EQ(it_jvl->first, "joint_a1");
    EXPECT_NEAR(it_jvl->second, new_velocity, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jvl));
    EXPECT_EQ(revision + 2, env->getRevision());
    EXPECT_EQ(revision + 2, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jvl);

    auto cmd_jal = std::make_shared<ChangeJointAccelerationLimitsCommand>(acceleration_limit_map);
    EXPECT_EQ(cmd_jal->getType(), CommandType::CHANGE_JOINT_ACCELERATION_LIMITS);
    EXPECT_EQ(cmd_jal->getLimits().size(), 1);
    auto it_jal = cmd_jal->getLimits().find("joint_a1");
    EXPECT_TRUE(it_jal != cmd_jal->getLimits().end());
    EXPECT_EQ(it_jal->first, "joint_a1");
    EXPECT_NEAR(it_jal->second, new_acceleration, 1e-6);
    EXPECT_TRUE(env->applyCommand(cmd_jal));
    EXPECT_EQ(revision + 3, env->getRevision());
    EXPECT_EQ(revision + 3, env->getCommandHistory().size());
    EXPECT_EQ(env->getCommandHistory().back(), cmd_jal);

    // Check that the environment returns the correct limits
    JointLimits new_limits = *(env->getJointLimits("joint_a1"));
    EXPECT_NEAR(new_limits.lower, new_lower, 1e-5);
    EXPECT_NEAR(new_limits.upper, new_upper, 1e-5);
    EXPECT_NEAR(new_limits.velocity, new_velocity, 1e-5);
    EXPECT_NEAR(new_limits.acceleration, new_acceleration, 1e-5);
  }
}

TEST(TesseractEnvironmentUnit, EnvChangeJointOriginCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  const std::string link_name1 = "link_n1";
  const std::string joint_name1 = "joint_n1";
  Link link_1(link_name1);

  Joint joint_1(joint_name1);
  joint_1.parent_link_id = env->getRootLinkId();
  joint_1.child_link_id = link_name1;
  joint_1.type = JointType::FIXED;

  EXPECT_TRUE(env->applyCommand(std::make_shared<AddLinkCommand>(link_1, joint_1)));
  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "before_change_joint_origin_unit.dot");

  Eigen::Isometry3d new_origin = Eigen::Isometry3d::Identity();
  new_origin.translation()(0) += 1.234;

  auto cmd = std::make_shared<ChangeJointOriginCommand>(joint_name1, new_origin);
  EXPECT_EQ(cmd->getType(), CommandType::CHANGE_JOINT_ORIGIN);
  EXPECT_EQ(cmd->getJointId(), joint_name1);
  EXPECT_TRUE(new_origin.isApprox(cmd->getOrigin()));
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  // Check that the origin got updated
  state = env->getState();
  EXPECT_TRUE(env->getJoint(joint_name1)->parent_to_joint_origin_transform.isApprox(new_origin));
  EXPECT_TRUE(state.link_transforms.at(link_name1).isApprox(new_origin));
  EXPECT_TRUE(state.joint_transforms.at(joint_name1).isApprox(new_origin));

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "after_change_joint_origin_unit.dot");
}

TEST(TesseractEnvironmentUnit, EnvChangeLinkOriginCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  std::string link_name = "base_link";
  Eigen::Isometry3d new_origin = Eigen::Isometry3d::Identity();
  new_origin.translation()(0) += 1.234;

  auto cmd = std::make_shared<ChangeLinkOriginCommand>(link_name, new_origin);
  EXPECT_EQ(cmd->getType(), CommandType::CHANGE_LINK_ORIGIN);
  EXPECT_EQ(cmd->getLinkId(), link_name);
  EXPECT_TRUE(new_origin.isApprox(cmd->getOrigin()));
  EXPECT_ANY_THROW(env->applyCommand(cmd));  // NOLINT
}

TEST(TesseractEnvironmentUnit, EnvChangeLinkCollisionEnabledCommandUnit)  // NOLINT
{
  // Get the environment
  /** @todo update contact manager to have function to check collision object enabled state */
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  std::string link_name = "link_1";
  EXPECT_TRUE(env->getSceneGraph()->getLinkCollisionEnabled(link_name));

  {  // Disable Link collision
    auto cmd = std::make_shared<ChangeLinkCollisionEnabledCommand>(link_name, false);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_LINK_COLLISION_ENABLED);
    EXPECT_EQ(cmd->getEnabled(), false);
    EXPECT_EQ(cmd->getLinkId(), link_name);
    EXPECT_TRUE(env->applyCommand(cmd));
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
  }

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_FALSE(env->getSceneGraph()->getLinkCollisionEnabled(link_name));

  {  // Enable Link collision
    auto cmd = std::make_shared<ChangeLinkCollisionEnabledCommand>(link_name, true);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_LINK_COLLISION_ENABLED);
    EXPECT_EQ(cmd->getEnabled(), true);
    EXPECT_EQ(cmd->getLinkId(), link_name);
    EXPECT_TRUE(env->applyCommand(cmd));
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
  }

  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);
  EXPECT_TRUE(env->getSceneGraph()->getLinkCollisionEnabled(link_name));
}

TEST(TesseractEnvironmentUnit, EnvChangeLinkCollisionEnabledSurvivesManagerRebuildUnit)  // NOLINT
{
  auto env = getEnvironment();
  const tesseract::common::LinkId link_id("link_1");
  EXPECT_TRUE(env->applyCommand(std::make_shared<ChangeLinkCollisionEnabledCommand>(link_id, false)));
  ASSERT_FALSE(env->getLinkCollisionEnabled(link_id));

  // The cached managers were edited in place by the command
  EXPECT_FALSE(env->getDiscreteContactManager()->isCollisionObjectEnabled(link_id));
  EXPECT_FALSE(env->getContinuousContactManager()->isCollisionObjectEnabled(link_id));

  // Managers built from scratch must honour the same flag
  env->clearCachedDiscreteContactManager();
  env->clearCachedContinuousContactManager();
  EXPECT_FALSE(env->getDiscreteContactManager()->isCollisionObjectEnabled(link_id));
  EXPECT_FALSE(env->getContinuousContactManager()->isCollisionObjectEnabled(link_id));

  EXPECT_FALSE(env->getDiscreteContactManager("BulletDiscreteSimpleManager")->isCollisionObjectEnabled(link_id));
  EXPECT_FALSE(env->getContinuousContactManager("BulletCastSimpleManager")->isCollisionObjectEnabled(link_id));

  EXPECT_TRUE(env->setActiveDiscreteContactManager("BulletDiscreteSimpleManager"));
  EXPECT_TRUE(env->setActiveContinuousContactManager("BulletCastSimpleManager"));
  EXPECT_FALSE(env->getDiscreteContactManager()->isCollisionObjectEnabled(link_id));
  EXPECT_FALSE(env->getContinuousContactManager()->isCollisionObjectEnabled(link_id));

  // Re-enabling still reaches a rebuilt manager
  EXPECT_TRUE(env->applyCommand(std::make_shared<ChangeLinkCollisionEnabledCommand>(link_id, true)));
  env->clearCachedDiscreteContactManager();
  env->clearCachedContinuousContactManager();
  EXPECT_TRUE(env->getDiscreteContactManager()->isCollisionObjectEnabled(link_id));
  EXPECT_TRUE(env->getContinuousContactManager()->isCollisionObjectEnabled(link_id));
}

TEST(TesseractEnvironmentUnit, EnvChangeLinkVisibilityCommandUnit)  // NOLINT
{
  // Get the environment
  /** @todo update contact manager to have function to check collision object enabled state */
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  std::string link_name = "link_1";
  EXPECT_TRUE(env->getSceneGraph()->getLinkVisibility(link_name));

  auto cmd = std::make_shared<ChangeLinkVisibilityCommand>(link_name, false);
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::CHANGE_LINK_VISIBILITY);
  EXPECT_EQ(cmd->getEnabled(), false);
  EXPECT_EQ(cmd->getLinkId(), link_name);
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_FALSE(env->getSceneGraph()->getLinkVisibility(link_name));
}

TEST(TesseractEnvironmentUnit, EnvSetActiveContinuousContactManagerCommandUnit)  // NOLINT
{
  // Get the environment
  /** @todo update contact manager to have function to check collision object enabled state */
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  auto cmd = std::make_shared<SetActiveContinuousContactManagerCommand>("BulletCastSimpleManager");
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::SET_ACTIVE_CONTINUOUS_CONTACT_MANAGER);
  EXPECT_EQ(cmd->getName(), "BulletCastSimpleManager");
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_EQ(env->getContinuousContactManager()->getName(), "BulletCastSimpleManager");
}

TEST(TesseractEnvironmentUnit, EnvSetActiveDiscreteContactManagerCommandUnit)  // NOLINT
{
  // Get the environment
  /** @todo update contact manager to have function to check collision object enabled state */
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  auto cmd = std::make_shared<SetActiveDiscreteContactManagerCommand>("BulletDiscreteSimpleManager");
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::SET_ACTIVE_DISCRETE_CONTACT_MANAGER);
  EXPECT_EQ(cmd->getName(), "BulletDiscreteSimpleManager");
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);
  EXPECT_EQ(env->getDiscreteContactManager()->getName(), "BulletDiscreteSimpleManager");
}

TEST(TesseractEnvironmentUnit, EnvChangeCollisionMarginsCommandUnit)  // NOLINT
{
  {  // MODIFY_PAIR_MARGIN  and OVERRIDE_PAIR_MARGIN Unit Test
    std::string link_name1 = "link_1";
    std::string link_name2 = "link_2";
    double margin = 0.1;

    auto env = getEnvironment();
    EXPECT_EQ(env->getRevision(), 3);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 3);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0.0,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0.0,
                1e-6);

    // Test MODIFY_PAIR_MARGIN
    tesseract::common::CollisionMarginPairData pair_margin_data;
    pair_margin_data.setCollisionMargin(link_name1, link_name2, margin);
    tesseract::common::CollisionMarginPairOverrideType overrid_type =
        tesseract::common::CollisionMarginPairOverrideType::MODIFY;

    auto cmd = std::make_shared<ChangeCollisionMarginsCommand>(pair_margin_data, overrid_type);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_FALSE(cmd->getDefaultCollisionMargin().has_value());
    EXPECT_EQ(cmd->getCollisionMarginPairData(), pair_margin_data);
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), tesseract::common::CollisionMarginPairOverrideType::MODIFY);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 4);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 4);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                margin,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                margin,
                1e-6);

    // Test
    std::string link_name3 = "link_3";
    std::string link_name4 = "link_4";
    margin = 0.2;
    pair_margin_data = tesseract::common::CollisionMarginPairData();
    pair_margin_data.setCollisionMargin(link_name3, link_name4, margin);
    overrid_type = tesseract::common::CollisionMarginPairOverrideType::REPLACE;

    cmd = std::make_shared<ChangeCollisionMarginsCommand>(pair_margin_data, overrid_type);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_FALSE(cmd->getDefaultCollisionMargin().has_value());
    EXPECT_EQ(cmd->getCollisionMarginPairData(), pair_margin_data);
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), tesseract::common::CollisionMarginPairOverrideType::REPLACE);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 5);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 5);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    // Link1 and Link2 should be reset
    EXPECT_NEAR(
        env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2), 0, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0,
                1e-6);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name3, link_name4),
                margin,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name3, link_name4),
                margin,
                1e-6);
  }

  {  // OVERRIDE_DEFAULT_MARGIN Unit Test
    auto env = getEnvironment();
    EXPECT_EQ(env->getRevision(), 3);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 3);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.0, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.0, 1e-6);

    const double defaut_margin{ 0.1 };
    auto cmd = std::make_shared<ChangeCollisionMarginsCommand>(defaut_margin);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_TRUE(cmd->getDefaultCollisionMargin().has_value());
    EXPECT_NEAR(cmd->getDefaultCollisionMargin().value(), defaut_margin, 0.0001);  // NOLINT
    EXPECT_TRUE(cmd->getCollisionMarginPairData().empty());
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), tesseract::common::CollisionMarginPairOverrideType::NONE);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 4);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 4);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.1, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.1, 1e-6);
  }

  {  // MODIFY_PAIR_MARGIN  and OVERRIDE_PAIR_MARGIN Constructor Unit Test
    std::string link_name1 = "link_1";
    std::string link_name2 = "link_2";
    double margin = 0.1;

    auto env = getEnvironment();
    EXPECT_EQ(env->getRevision(), 3);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 3);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0.0,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0.0,
                1e-6);

    // Test MODIFY_PAIR_MARGIN constructor
    CollisionMarginPairData pcmd;
    pcmd.setCollisionMargin(link_name1, link_name2, margin);
    auto overrid_type = tesseract::common::CollisionMarginPairOverrideType::MODIFY;

    auto cmd = std::make_shared<ChangeCollisionMarginsCommand>(pcmd, overrid_type);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_FALSE(cmd->getDefaultCollisionMargin().has_value());
    EXPECT_EQ(cmd->getCollisionMarginPairData(), pcmd);
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), overrid_type);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 4);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 4);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                margin,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                margin,
                1e-6);

    // Test
    std::string link_name3 = "link_3";
    std::string link_name4 = "link_4";
    margin = 0.2;
    pcmd.clear();
    pcmd.setCollisionMargin(link_name3, link_name4, margin);
    overrid_type = tesseract::common::CollisionMarginPairOverrideType::REPLACE;

    cmd = std::make_shared<ChangeCollisionMarginsCommand>(pcmd, overrid_type);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_FALSE(cmd->getDefaultCollisionMargin().has_value());
    EXPECT_EQ(cmd->getCollisionMarginPairData(), pcmd);
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), overrid_type);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 5);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 5);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    // Link1 and Link2 should be reset
    EXPECT_NEAR(
        env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2), 0, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name1, link_name2),
                0,
                1e-6);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getCollisionMargin(link_name3, link_name4),
                margin,
                1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getCollisionMargin(link_name3, link_name4),
                margin,
                1e-6);
  }

  {  // OVERRIDE_DEFAULT_MARGIN Constructor Unit Test
    auto env = getEnvironment();
    EXPECT_EQ(env->getRevision(), 3);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 3);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.0, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.0, 1e-6);

    auto cmd = std::make_shared<ChangeCollisionMarginsCommand>(0.1);
    EXPECT_TRUE(cmd != nullptr);
    EXPECT_EQ(cmd->getType(), CommandType::CHANGE_COLLISION_MARGINS);
    EXPECT_NEAR(cmd->getDefaultCollisionMargin().value(), 0.1, 0.00001);  // NOLINT
    EXPECT_TRUE(cmd->getCollisionMarginPairData().empty());
    EXPECT_EQ(cmd->getCollisionMarginPairOverrideType(), tesseract::common::CollisionMarginPairOverrideType::NONE);
    EXPECT_TRUE(env->applyCommand(cmd));

    EXPECT_EQ(env->getRevision(), 4);
    EXPECT_EQ(env->getInitRevision(), 3);
    EXPECT_EQ(env->getCommandHistory().size(), 4);
    EXPECT_EQ(env->getCommandHistory().back(), cmd);
    EXPECT_NEAR(env->getDiscreteContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.1, 1e-6);
    EXPECT_NEAR(env->getContinuousContactManager()->getCollisionMarginData().getDefaultCollisionMargin(), 0.1, 1e-6);
  }
}

TEST(TesseractEnvironmentUnit, EnvMoveJointCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  const std::string link_name1 = "link_n1";
  const std::string link_name2 = "link_n2";
  const std::string joint_name1 = "joint_n1";
  const std::string joint_name2 = "joint_n2";
  Link link_1(link_name1);
  Link link_2(link_name2);

  Joint joint_1(joint_name1);
  joint_1.parent_link_id = env->getRootLinkId();
  joint_1.child_link_id = link_name1;
  joint_1.type = JointType::FIXED;

  Joint joint_2(joint_name2);
  joint_2.parent_to_joint_origin_transform.translation()(0) = 1.25;
  joint_2.parent_link_id = link_name1;
  joint_2.child_link_id = link_name2;
  joint_2.type = JointType::FIXED;

  env->applyCommand(std::make_shared<AddLinkCommand>(link_1, joint_1));
  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);

  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());

  env->applyCommand(std::make_shared<AddLinkCommand>(link_2, joint_2));
  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  std::vector<std::string> link_names = tesseract::common::toNames(env->getLinkIds());
  std::vector<std::string> joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) != link_names.end());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) != joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name2) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name2) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name2) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "before_move_joint_unit.dot");

  auto cmd = std::make_shared<MoveJointCommand>(joint_name1, "tool0");
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::MOVE_JOINT);
  EXPECT_EQ(cmd->getJointId(), joint_name1);
  EXPECT_EQ(cmd->getParentLink(), "tool0");
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  link_names = tesseract::common::toNames(env->getLinkIds());
  joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(env->getJoint(joint_name1)->parent_link_id == "tool0");
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) != link_names.end());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) != joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name2) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name2) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name2) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "after_move_joint_unit.dot");
}

TEST(TesseractEnvironmentUnit, EnvMoveLinkCommandUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getRevision(), 3);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 3);

  const std::string link_name1 = "link_n1";
  const std::string link_name2 = "link_n2";
  const std::string joint_name1 = "joint_n1";
  const std::string joint_name2 = "joint_n2";
  Link link_1(link_name1);
  Link link_2(link_name2);

  Joint joint_1(joint_name1);
  joint_1.parent_link_id = env->getRootLinkId();
  joint_1.child_link_id = link_name1;
  joint_1.type = JointType::FIXED;

  Joint joint_2(joint_name2);
  joint_2.parent_to_joint_origin_transform.translation()(0) = 1.25;
  joint_2.parent_link_id = link_name1;
  joint_2.child_link_id = link_name2;
  joint_2.type = JointType::FIXED;

  env->applyCommand(std::make_shared<AddLinkCommand>(link_1, joint_1));
  tesseract::scene_graph::SceneState state = env->getState();
  EXPECT_EQ(env->getRevision(), 4);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 4);

  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());

  env->applyCommand(std::make_shared<AddLinkCommand>(link_2, joint_2));
  EXPECT_EQ(env->getRevision(), 5);
  EXPECT_EQ(env->getInitRevision(), 3);
  EXPECT_EQ(env->getCommandHistory().size(), 5);

  std::vector<std::string> link_names = tesseract::common::toNames(env->getLinkIds());
  std::vector<std::string> joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) != link_names.end());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) != joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name2) != joint_names.end());
  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name2) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name2) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "before_move_link_unit.dot");

  std::string moved_joint_name = joint_name1 + "_moved";
  Joint move_link_joint = joint_1.clone(moved_joint_name);
  move_link_joint.parent_link_id = "tool0";

  auto cmd = std::make_shared<MoveLinkCommand>(move_link_joint);
  EXPECT_TRUE(cmd != nullptr);
  EXPECT_EQ(cmd->getType(), CommandType::MOVE_LINK);
  EXPECT_TRUE(cmd->getJoint() != nullptr);
  EXPECT_TRUE(env->applyCommand(cmd));
  EXPECT_EQ(env->getCommandHistory().back(), cmd);

  link_names = tesseract::common::toNames(env->getLinkIds());
  joint_names = tesseract::common::toNames(env->getJointIds());
  state = env->getState();
  EXPECT_TRUE(env->getJoint(moved_joint_name)->parent_link_id == "tool0");
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name1) != link_names.end());
  EXPECT_TRUE(std::find(link_names.begin(), link_names.end(), link_name2) != link_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name1) == joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), moved_joint_name) != joint_names.end());
  EXPECT_TRUE(std::find(joint_names.begin(), joint_names.end(), joint_name2) != joint_names.end());

  EXPECT_TRUE(state.link_transforms.find(link_name1) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name1) == state.joint_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(moved_joint_name) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name1) == state.joints.end());
  EXPECT_TRUE(state.link_transforms.find(link_name2) != state.link_transforms.end());
  EXPECT_TRUE(state.joint_transforms.find(joint_name2) != state.joint_transforms.end());
  EXPECT_TRUE(state.joints.find(joint_name2) == state.joints.end());

  env->getSceneGraph()->saveDOT(tesseract::common::getTempPath() + "after_move_link_unit.dot");
}

TEST(TesseractEnvironmentUnit, EnvCurrentStatePreservedWhenEnvChanges)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  auto timestamp1 = env->getTimestamp();

  int callback_counter{ 0 };
  EventCallbackFn callback = [&callback_counter](const Event& /*event*/) { ++callback_counter; };

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->removeEventCallback(0);
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->clearEventCallbacks();
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  EXPECT_EQ(callback_counter, 0);

  // Check if visibility and collision enabled
  for (const auto& link_id : env->getLinkIds())
  {
    EXPECT_TRUE(env->getLinkCollisionEnabled(link_id));
    EXPECT_TRUE(env->getLinkVisibility(link_id));
  }

  // Get current timestamp
  auto current_state_timestamp1 = env->getCurrentStateTimestamp();

  // Set the initial state of the robot
  tesseract::scene_graph::SceneState::JointValues joint_states;
  joint_states["joint_a1"] = 0.0;
  joint_states["joint_a2"] = 0.0;
  joint_states["joint_a3"] = 0.0;
  joint_states["joint_a4"] = -1.57;
  joint_states["joint_a5"] = 0.0;
  joint_states["joint_a6"] = 0.0;
  joint_states["joint_a7"] = 0.0;
  env->setState(joint_states);
  EXPECT_EQ(callback_counter, 1);

  // Get new timestamp
  auto current_state_timestamp2 = env->getCurrentStateTimestamp();
  auto timestamp2 = env->getTimestamp();

  EXPECT_TRUE(current_state_timestamp2 > current_state_timestamp1);
  EXPECT_TRUE(timestamp2 > timestamp1);

  SceneState state = env->getState();
  for (auto& joint_state : joint_states)
  {
    EXPECT_NEAR(state.joints.at(joint_state.first), joint_state.second, 1e-5);
  }

  Link link("link_n1");

  Joint joint("joint_n1");
  joint.parent_link_id = env->getRootLinkId();
  joint.child_link_id = "link_n1";
  joint.type = JointType::FIXED;

  env->applyCommand(std::make_shared<AddLinkCommand>(link, joint));

  // Get new timestamp
  auto current_state_timestamp3 = env->getCurrentStateTimestamp();
  auto timestamp3 = env->getTimestamp();

  EXPECT_TRUE(current_state_timestamp3 > current_state_timestamp2);
  EXPECT_TRUE(timestamp3 > timestamp2);

  state = env->getState();
  for (auto& joint_state : joint_states)
  {
    EXPECT_NEAR(state.joints.at(joint_state.first), joint_state.second, 1e-5);
  }

  // Check if visibility and collision enabled
  for (const auto& link_id : env->getLinkIds())
  {
    EXPECT_TRUE(env->getLinkCollisionEnabled(link_id));
    EXPECT_TRUE(env->getLinkVisibility(link_id));
  }
}

TEST(TesseractEnvironmentUnit, EnvResetUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  // Check if visibility and collision enabled
  for (const auto& link_id : env->getLinkIds())
  {
    EXPECT_TRUE(env->getLinkCollisionEnabled(link_id));
    EXPECT_TRUE(env->getLinkVisibility(link_id));
  }

  EXPECT_EQ(env->getRevision(), env->getInitRevision());
  int init_rev = env->getInitRevision();

  Link link("link_n1");
  Joint joint("joint_n1");
  joint.parent_link_id = env->getRootLinkId();
  joint.child_link_id = "link_n1";
  joint.type = JointType::FIXED;

  env->applyCommand(std::make_shared<AddLinkCommand>(link, joint));
  EXPECT_EQ(env->getRevision(), init_rev + 1);
  EXPECT_EQ(env->getInitRevision(), init_rev);
  EXPECT_EQ(env->getCommandHistory().size(), init_rev + 1);

  Commands commands = env->getCommandHistory();

  // Check reset
  EXPECT_TRUE(env->reset());
  EXPECT_EQ(env->getRevision(), init_rev);
  EXPECT_EQ(env->getInitRevision(), init_rev);
  EXPECT_EQ(env->getCommandHistory().size(), init_rev);
  EXPECT_TRUE(env->isInitialized());

  // Check if visibility and collision enabled
  for (const auto& link_id : env->getLinkIds())
  {
    EXPECT_TRUE(env->getLinkCollisionEnabled(link_id));
    EXPECT_TRUE(env->getLinkVisibility(link_id));
  }

  // Check reinit
  EXPECT_TRUE(env->init(commands));
  EXPECT_EQ(env->getRevision(), init_rev + 1);
  EXPECT_EQ(env->getInitRevision(), init_rev + 1);
  EXPECT_EQ(env->getCommandHistory().size(), init_rev + 1);
  EXPECT_TRUE(env->isInitialized());

  // Check if visibility and collision enabled
  for (const auto& link_id : env->getLinkIds())
  {
    EXPECT_TRUE(env->getLinkCollisionEnabled(link_id));
    EXPECT_TRUE(env->getLinkVisibility(link_id));
  }
}

TEST(TesseractEnvironmentUnit, EnvChangeNameUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();
  EXPECT_EQ(env->getName(), "kuka_lbr_iiwa_14_r820");

  std::string env_changed_name = "env_unit_change_name";
  env->setName(env_changed_name);
  EXPECT_EQ(env->getName(), env_changed_name);
  EXPECT_EQ(env->getSceneGraph()->getName(), env_changed_name);
}

void runCompareSceneStates(const SceneState& base_state, const SceneState& compare_state)
{
  EXPECT_EQ(base_state.joints.size(), compare_state.joints.size());
  EXPECT_EQ(base_state.joint_transforms.size(), compare_state.joint_transforms.size());
  EXPECT_EQ(base_state.link_transforms.size(), compare_state.link_transforms.size());

  for (const auto& pair : base_state.joints)
  {
    EXPECT_NEAR(pair.second, compare_state.joints.at(pair.first), 1e-6);
  }

  for (const auto& pair : base_state.joint_transforms)
  {
    EXPECT_TRUE(pair.second.isApprox(compare_state.joint_transforms.at(pair.first), 1e-6));
  }

  for (const auto& link_pair : base_state.link_transforms)
  {
    EXPECT_TRUE(link_pair.second.isApprox(compare_state.link_transforms.at(link_pair.first), 1e-6));
  }
}

void runCompareStateSolver(const StateSolver& base_solver, StateSolver& comp_solver)
{
  EXPECT_EQ(base_solver.getBaseLinkId(), comp_solver.getBaseLinkId());
  EXPECT_TRUE(tesseract::common::isIdentical(base_solver.getJointIds(), comp_solver.getJointIds(), false));
  EXPECT_TRUE(tesseract::common::isIdentical(base_solver.getActiveJointIds(), comp_solver.getActiveJointIds(), false));
  EXPECT_TRUE(tesseract::common::isIdentical(base_solver.getLinkIds(), comp_solver.getLinkIds(), false));
  EXPECT_TRUE(tesseract::common::isIdentical(base_solver.getActiveLinkIds(), comp_solver.getActiveLinkIds(), false));
  EXPECT_TRUE(tesseract::common::isIdentical(base_solver.getStaticLinkIds(), comp_solver.getStaticLinkIds(), false));

  for (int i = 0; i < 10; ++i)
  {
    SceneState base_random_state = base_solver.getRandomState();
    SceneState comp_state_const = comp_solver.getState(base_random_state.joints);
    comp_solver.setState(base_random_state.joints);
    const SceneState& comp_state = comp_solver.getState();

    runCompareSceneStates(base_random_state, comp_state_const);
    runCompareSceneStates(base_random_state, comp_state);
  }
}

TEST(TesseractEnvironmentUnit, EnvApplyCommandsStateSolverCompareUnit)  // NOLINT
{
  // This is testing commands that modify the connectivity of scene graph
  // It checks that the state solver are updated correctly
  tesseract::common::GeneralResourceLocator locator;
  {  // Add new link no joint
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_n1");
    Commands commands{ std::make_shared<AddLinkCommand>(link_1) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Add new link with joint
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_n1");
    Joint joint_1("joint_link_n1");
    joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_1.parent_link_id = "base_link";
    joint_1.child_link_id = "link_n1";
    joint_1.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, joint_1) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace link
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_1");

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, true) };
    EXPECT_TRUE(compare_env->applyCommands(commands));
    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();

    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }
  {  // Replace link and joint which is allowed
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_1");
    Joint joint_1("joint_a1");
    joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_1.parent_link_id = "base_link";
    joint_1.child_link_id = "link_1";
    joint_1.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, joint_1, true) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace link and joint which is not allowed
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_1");
    Joint joint_1("joint_a1");
    joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_1.parent_link_id = "base_link";
    joint_1.child_link_id = "link_1";
    joint_1.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, joint_1, false) };
    EXPECT_FALSE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint which exist but the link does not which should fail
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_2_does_not_exist");
    Joint joint_1("joint_a1");
    joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_1.parent_link_id = "base_link";
    joint_1.child_link_id = "link_2_does_not_exist";
    joint_1.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, joint_1, true) };
    EXPECT_FALSE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace link and joint which is not allowed but they are not currently linked
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_2");
    Joint joint_1("joint_a1");
    joint_1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    joint_1.parent_link_id = "base_link";
    joint_1.child_link_id = "link_2";
    joint_1.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, joint_1, false) };
    EXPECT_FALSE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace link which is not allowed
    // Get the environment
    auto compare_env = getEnvironment();

    Link link_1("link_1");

    Commands commands{ std::make_shared<AddLinkCommand>(link_1, false) };
    EXPECT_FALSE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint but not move and same type
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a1 = compare_env->getJoint("joint_a1")->clone();
    new_joint_a1.parent_to_joint_origin_transform.translation()(0) = 1.25;

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a1) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint but not move with different type (Fixed)
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a1 = compare_env->getJoint("joint_a1")->clone();
    new_joint_a1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    new_joint_a1.type = JointType::FIXED;

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a1) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint but not move with different type (Continuous)
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a1 = compare_env->getJoint("joint_a1")->clone();
    new_joint_a1.parent_to_joint_origin_transform.translation()(0) = 1.25;
    new_joint_a1.type = JointType::CONTINUOUS;

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a1) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint and move with same type
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a3 = compare_env->getJoint("joint_a3")->clone();
    new_joint_a3.parent_link_id = "base_link";

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a3) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint and move with different type (Fixed)
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a3 = compare_env->getJoint("joint_a3")->clone();
    new_joint_a3.parent_link_id = "base_link";
    new_joint_a3.type = JointType::FIXED;

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a3) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Replace joint and move with different type (Prismatic)
    // Get the environment
    auto compare_env = getEnvironment();

    Joint new_joint_a3 = compare_env->getJoint("joint_a3")->clone();
    new_joint_a3.parent_link_id = "base_link";
    new_joint_a3.type = JointType::PRISMATIC;

    Commands commands{ std::make_shared<ReplaceJointCommand>(new_joint_a3) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // move link
    auto compare_env = getEnvironment();

    Joint new_joint_a3 = compare_env->getJoint("joint_a3")->clone();
    new_joint_a3.parent_link_id = "base_link";
    new_joint_a3.type = JointType::FIXED;

    Commands commands{ std::make_shared<MoveLinkCommand>(new_joint_a3) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // move joint
    auto compare_env = getEnvironment();

    Commands commands{ std::make_shared<MoveJointCommand>("joint_a3", "base_link") };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // remove link
    auto compare_env = getEnvironment();

    Commands commands{ std::make_shared<RemoveLinkCommand>("link_4") };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // remove link
    auto compare_env = getEnvironment();

    Commands commands{ std::make_shared<RemoveJointCommand>("joint_a3") };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Change Joint Origin
    auto compare_env = getEnvironment();

    Eigen::Isometry3d joint_origin = compare_env->getJoint("joint_a3")->parent_to_joint_origin_transform;
    joint_origin.translation() = joint_origin.translation() + Eigen::Vector3d(0, 0, 1);
    Commands commands{ std::make_shared<ChangeJointOriginCommand>("joint_a3", joint_origin) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Add SceneGraph case 1
    auto compare_env = getEnvironment();

    auto subgraph = getSubSceneGraph();

    Commands commands{ std::make_shared<AddSceneGraphCommand>(*subgraph) };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Add SceneGraph case 2
    auto compare_env = getEnvironment();

    auto subgraph = getSceneGraph(locator);
    Commands commands{ std::make_shared<AddSceneGraphCommand>(*subgraph, "prefix_") };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }

  {  // Add SceneGraph case 3
    auto compare_env = getEnvironment();

    auto subgraph = getSceneGraph(locator);
    Joint attach_joint("prefix_base_link_joint");
    attach_joint.parent_link_id = "tool0";
    attach_joint.child_link_id = "prefix_base_link";
    attach_joint.type = JointType::FIXED;

    Commands commands{ std::make_shared<AddSceneGraphCommand>(*subgraph, attach_joint, "prefix_") };
    EXPECT_TRUE(compare_env->applyCommands(commands));

    auto base_state_solver = std::make_unique<KDLStateSolver>(*compare_env->getSceneGraph());
    auto compare_state_solver = compare_env->getStateSolver();
    runCompareStateSolver(*base_state_solver, *compare_state_solver);
    runGetLinkTransformsTest(*compare_env);
  }
}

TEST(TesseractEnvironmentUnit, EnvMultithreadedApplyCommandsTest)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

#pragma omp parallel for num_threads(10) shared(env)
  for (long i = 0; i < 10; ++i)  // NOLINT
  {
    // NOLINTNEXTLINE(cppcoreguidelines-init-variables)
    const int tn = omp_get_thread_num();
    TESSERACT_LOG_DEBUG("Thread (ID: {}): {} of {}", tn, i, 10);

    auto visual = std::make_shared<Visual>();
    visual->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);
    auto collision = std::make_shared<Collision>();
    collision->geometry = std::make_shared<tesseract::geometry::Box>(1, 1, 1);

    const std::string link_name1 = "link_n" + std::to_string(i);
    Link link_1(link_name1);
    link_1.visual.push_back(visual);
    link_1.collision.push_back(collision);

    for (int idx = 0; idx < 10; idx++)
    {
      // addLink
      EXPECT_TRUE(env->applyCommand(std::make_shared<AddLinkCommand>(link_1)));

      // removeLink
      EXPECT_TRUE(env->applyCommand(std::make_shared<RemoveLinkCommand>(link_1.getName())));
    }
  }
}

TEST(TesseractEnvironmentUnit, EnvClone)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  int callback_counter{ 0 };
  EventCallbackFn callback = [&callback_counter](const Event& /*event*/) { ++callback_counter; };

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());

  // Modifying collision margin from default
  tesseract::common::CollisionMarginPairData pair_margin_data;
  pair_margin_data.setCollisionMargin("link_1", "link_2", 0.1);
  auto overrid_type = tesseract::common::CollisionMarginPairOverrideType::REPLACE;

  auto cmd = std::make_shared<ChangeCollisionMarginsCommand>(0.1, pair_margin_data, overrid_type);
  env->applyCommand(cmd);
  auto timestamp = env->getTimestamp();
  auto current_state_timestamp = env->getCurrentStateTimestamp();

  // Clone the environment
  auto clone = env->clone();
  EXPECT_TRUE(clone->getEventCallbacks().empty());
  EXPECT_TRUE(clone->getResourceLocator() != nullptr);

  // Timestamp should be identical after clone
  EXPECT_TRUE(timestamp == clone->getTimestamp());
  EXPECT_TRUE(current_state_timestamp == clone->getCurrentStateTimestamp());

  // Check the basics
  EXPECT_EQ(clone->getName(), env->getName());
  EXPECT_EQ(clone->getRevision(), env->getRevision());
  EXPECT_EQ(clone->getInitRevision(), env->getInitRevision());
  EXPECT_EQ(clone->getResourceLocator(), env->getResourceLocator());

  // Check that all links got cloned
  std::vector<tesseract::common::LinkId> link_ids = env->getLinkIds();
  std::vector<tesseract::common::LinkId> clone_link_ids = clone->getLinkIds();
  for (const auto& link_id : link_ids)
    EXPECT_TRUE(std::find(clone_link_ids.begin(), clone_link_ids.end(), link_id) != clone_link_ids.end());

  // Check that all joints got cloned
  std::vector<tesseract::common::JointId> joint_ids = env->getJointIds();
  std::vector<tesseract::common::JointId> clone_joint_ids = clone->getJointIds();
  for (const auto& joint_id : joint_ids)
    EXPECT_TRUE(std::find(clone_joint_ids.begin(), clone_joint_ids.end(), joint_id) != clone_joint_ids.end());

  // Check that the command history is preserved
  auto history = env->getCommandHistory();
  auto clone_history = clone->getCommandHistory();
  ASSERT_EQ(history.size(), clone_history.size());
  for (std::size_t i = 0; i < history.size(); i++)
  {
    EXPECT_EQ(history[i]->getType(), clone_history[i]->getType());
  }

  {
    // Check active links
    std::vector<tesseract::common::LinkId> active_link_ids = env->getActiveLinkIds();
    std::vector<tesseract::common::LinkId> clone_active_link_ids = clone->getActiveLinkIds();
    EXPECT_EQ(active_link_ids.size(), clone_active_link_ids.size());
    for (const auto& link_id : active_link_ids)
      EXPECT_TRUE(std::find(clone_active_link_ids.begin(), clone_active_link_ids.end(), link_id) !=
                  clone_active_link_ids.end());

    // Check static links
    std::vector<tesseract::common::LinkId> static_link_ids = env->getStaticLinkIds();
    std::vector<tesseract::common::LinkId> clone_static_link_ids = clone->getStaticLinkIds();
    EXPECT_EQ(static_link_ids.size(), clone_static_link_ids.size());
    for (const auto& link_id : static_link_ids)
      EXPECT_TRUE(std::find(clone_static_link_ids.begin(), clone_static_link_ids.end(), link_id) !=
                  clone_static_link_ids.end());
  }
  {
    // Check active links with joint ids
    std::vector<tesseract::common::LinkId> active_link_ids = env->getActiveLinkIds(env->getActiveJointIds());
    EXPECT_TRUE(tesseract::common::isIdentical(active_link_ids, env->getActiveLinkIds(), false));

    std::vector<tesseract::common::LinkId> clone_active_link_ids = clone->getActiveLinkIds(env->getActiveJointIds());
    EXPECT_TRUE(tesseract::common::isIdentical(clone_active_link_ids, clone->getActiveLinkIds(), false));

    EXPECT_EQ(active_link_ids.size(), clone_active_link_ids.size());
    for (const auto& link_id : active_link_ids)
      EXPECT_TRUE(std::find(clone_active_link_ids.begin(), clone_active_link_ids.end(), link_id) !=
                  clone_active_link_ids.end());

    // Check static links with joint ids
    std::vector<tesseract::common::LinkId> static_link_ids = env->getStaticLinkIds(env->getActiveJointIds());
    EXPECT_TRUE(tesseract::common::isIdentical(static_link_ids, env->getStaticLinkIds(), false));

    std::vector<tesseract::common::LinkId> clone_static_link_ids = clone->getStaticLinkIds(env->getActiveJointIds());
    EXPECT_TRUE(tesseract::common::isIdentical(clone_static_link_ids, clone->getStaticLinkIds(), false));

    EXPECT_EQ(static_link_ids.size(), clone_static_link_ids.size());
    for (const auto& link_id : static_link_ids)
      EXPECT_TRUE(std::find(clone_static_link_ids.begin(), clone_static_link_ids.end(), link_id) !=
                  clone_static_link_ids.end());
  }

  // Check active joints
  std::vector<tesseract::common::JointId> active_joint_ids = env->getActiveJointIds();
  std::vector<tesseract::common::JointId> clone_active_joint_ids = clone->getActiveJointIds();
  for (const auto& joint_id : active_joint_ids)
    EXPECT_TRUE(std::find(clone_active_joint_ids.begin(), clone_active_joint_ids.end(), joint_id) !=
                clone_active_joint_ids.end());

  // Check that the state is preserved
  Eigen::VectorXd joint_vals = env->getState().getJointValues(active_joint_ids);
  Eigen::VectorXd clone_joint_vals = clone->getState().getJointValues(active_joint_ids);
  EXPECT_TRUE(joint_vals.isApprox(clone_joint_vals));

  // Check that the collision margin data is preserved
  EXPECT_EQ(env->getCollisionMarginData(), clone->getCollisionMarginData());
}

TEST(TesseractEnvironmentUnit, EnvSetState)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  int callback_counter{ 0 };
  EventCallbackFn callback = [&callback_counter](const Event& /*event*/) { ++callback_counter; };

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->removeEventCallback(0);
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  env->clearEventCallbacks();
  EXPECT_TRUE(env->getEventCallbacks().empty());

  env->addEventCallback(0, callback);
  EXPECT_FALSE(env->getEventCallbacks().empty());
  EXPECT_EQ(callback_counter, 0);

  //////////////////////////////////////////////////////////////////
  // Test forward kinematics when tip link is the base of the chain
  //////////////////////////////////////////////////////////////////
  Eigen::Isometry3d pose;
  std::vector<double> std_jvals = { 0, 0, 0, 0, 0, 0, 0 };
  tesseract::scene_graph::SceneState::JointValues map_jvals;
  Eigen::VectorXd jvals;
  jvals.resize(7);
  jvals.setZero();

  // Check current joint values
  Eigen::VectorXd cjv = env->getCurrentJointValues();
  EXPECT_TRUE(cjv.isApprox(jvals, 1e-6));

  std::vector<std::string> joint_names = { "base_link-base", "joint_a1", "joint_a2", "joint_a3",      "joint_a4",
                                           "joint_a5",       "joint_a6", "joint_a7", "joint_a7-tool0" };
  std::vector<std::string> link_names = { "base",   "base_link", "link_1", "link_2", "link_3",
                                          "link_4", "link_5",    "link_6", "link_7", "tool0" };
  std::vector<tesseract::common::JointId> active_joint_ids = { "joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                                               "joint_a5", "joint_a6", "joint_a7" };

  for (const auto& jn : active_joint_ids)
    map_jvals[jn] = 0;

  std::vector<SceneState> states;

  env->setState(active_joint_ids, jvals);
  states.push_back(env->getState());
  EXPECT_EQ(callback_counter, 1);

  // Set the environment to a random state
  env->setState(env->getStateSolver()->getRandomState().joints);
  cjv = env->getCurrentJointValues(active_joint_ids);
  EXPECT_FALSE(cjv.isApprox(jvals, 1e-6));
  EXPECT_EQ(callback_counter, 2);

  states.push_back(env->getState(active_joint_ids, jvals));
  states.push_back(env->getState(map_jvals));

  env->setState(env->getStateSolver()->getRandomState().joints);
  cjv = env->getCurrentJointValues(active_joint_ids);
  EXPECT_FALSE(cjv.isApprox(jvals, 1e-6));
  EXPECT_EQ(callback_counter, 3);

  env->setState(active_joint_ids, jvals);
  cjv = env->getCurrentJointValues();
  EXPECT_TRUE(cjv.isApprox(jvals, 1e-6));
  states.push_back(env->getState());
  EXPECT_EQ(callback_counter, 4);

  env->setState(env->getStateSolver()->getRandomState().joints);
  cjv = env->getCurrentJointValues();
  EXPECT_FALSE(cjv.isApprox(jvals, 1e-6));
  EXPECT_EQ(callback_counter, 5);

  env->setState(active_joint_ids, jvals);
  cjv = env->getCurrentJointValues(active_joint_ids);
  EXPECT_TRUE(cjv.isApprox(jvals, 1e-6));
  states.push_back(env->getState());
  EXPECT_EQ(callback_counter, 6);

  env->setState(env->getStateSolver()->getRandomState().joints);
  cjv = env->getCurrentJointValues(active_joint_ids);
  EXPECT_FALSE(cjv.isApprox(jvals, 1e-6));
  EXPECT_EQ(callback_counter, 7);

  env->setState(map_jvals);
  cjv = env->getCurrentJointValues();
  EXPECT_TRUE(cjv.isApprox(jvals, 1e-6));
  states.push_back(env->getState());
  EXPECT_EQ(callback_counter, 8);

  for (auto& current_state : states)
  {
    // Check joints and links size
    EXPECT_EQ(current_state.joint_transforms.size(), 9);
    EXPECT_EQ(current_state.link_transforms.size(), 10);
    EXPECT_EQ(current_state.joints.size(), 7);

    // Check joints and links names
    for (const auto& joint_name : joint_names)
    {
      EXPECT_TRUE(current_state.joint_transforms.find(joint_name) != current_state.joint_transforms.end());
    }

    for (const auto& link_name : link_names)
    {
      EXPECT_TRUE(current_state.link_transforms.find(link_name) != current_state.link_transforms.end());
    }

    for (const auto& joint_id : active_joint_ids)
    {
      EXPECT_TRUE(current_state.joints.find(joint_id) != current_state.joints.end());
    }

    EXPECT_TRUE(current_state.link_transforms.at("base_link").isApprox(Eigen::Isometry3d::Identity()));

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
      EXPECT_TRUE(current_state.link_transforms.at("link_1").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(-0.00043624, 0, 0.36);
      EXPECT_TRUE(current_state.link_transforms.at("link_2").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(-0.00043624, 0, 0.36);
      EXPECT_TRUE(current_state.link_transforms.at("link_3").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.36 + 0.42);
      EXPECT_TRUE(current_state.link_transforms.at("link_4").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.36 + 0.42);
      EXPECT_TRUE(current_state.link_transforms.at("link_5").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.36 + 0.42 + 0.4);
      EXPECT_TRUE(current_state.link_transforms.at("link_6").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.36 + 0.42 + 0.4);
      EXPECT_TRUE(current_state.link_transforms.at("link_7").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 1.306);
      EXPECT_TRUE(current_state.link_transforms.at("tool0").isApprox(result));
    }
  }
}

TEST(TesseractEnvironmentUnit, EnvSetState2)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  //////////////////////////////////////////////////////////////////
  // Test forward kinematics when tip link is the base of the chain
  //////////////////////////////////////////////////////////////////
  Eigen::Isometry3d pose;
  Eigen::VectorXd jvals;
  jvals.resize(7);
  jvals.setZero();
  std::vector<std::string> joint_names = { "base_link-base", "joint_a1", "joint_a2", "joint_a3",      "joint_a4",
                                           "joint_a5",       "joint_a6", "joint_a7", "joint_a7-tool0" };
  std::vector<std::string> link_names = { "base",   "base_link", "link_1", "link_2", "link_3",
                                          "link_4", "link_5",    "link_6", "link_7", "tool0" };
  std::vector<tesseract::common::JointId> active_joint_ids = { "joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                                               "joint_a5", "joint_a6", "joint_a7" };

  Eigen::Vector3d axis(0, 1, 0);
  jvals(1) = M_PI_2;
  std::vector<SceneState> states;

  env->setState(active_joint_ids, jvals);
  states.push_back(env->getState());
  states.push_back(env->getState(active_joint_ids, jvals));

  for (auto& current_state : states)
  {
    // Check joints and links size
    EXPECT_EQ(current_state.joint_transforms.size(), 9);
    EXPECT_EQ(current_state.link_transforms.size(), 10);
    EXPECT_EQ(current_state.joints.size(), 7);

    // Check joints and links names
    for (const auto& joint_name : joint_names)
    {
      EXPECT_TRUE(current_state.joint_transforms.find(joint_name) != current_state.joint_transforms.end());
    }

    for (const auto& link_name : link_names)
    {
      EXPECT_TRUE(current_state.link_transforms.find(link_name) != current_state.link_transforms.end());
    }

    int cnt = 0;
    for (const auto& joint_id : active_joint_ids)
    {
      EXPECT_TRUE(current_state.joints.find(joint_id) != current_state.joints.end());
      EXPECT_NEAR(current_state.joints.at(joint_id), jvals(cnt++), 1e-5);
    }

    EXPECT_TRUE(current_state.link_transforms.at("base_link").isApprox(Eigen::Isometry3d::Identity()));
    EXPECT_TRUE(current_state.link_transforms.at("base").isApprox(Eigen::Isometry3d::Identity()));

    {
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
      EXPECT_TRUE(current_state.link_transforms.at("link_1").isApprox(result));
    }

    {
      Eigen::Isometry3d result = Eigen::Translation3d(-0.00043624, 0, 0.36) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_2").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result = Eigen::Translation3d(-0.00043624, 0, 0.36) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_3").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result =
          Eigen::Translation3d(0.42 - 0.00043624, 0, 0.36 - 0.00043624) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_4").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result =
          Eigen::Translation3d(0.42 - 0.00043624, 0, 0.36 - 0.00043624) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_5").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result =
          Eigen::Translation3d(0.42 + 0.4 - 0.00043624, 0, 0.36 - 0.00043624) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_6").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result =
          Eigen::Translation3d(0.42 + 0.4 - 0.00043624, 0, 0.36 - 0.00043624) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("link_7").isApprox(result, 1e-4));
    }

    {
      Eigen::Isometry3d result =
          Eigen::Translation3d(1.306 - 0.36 - 0.00043624, 0, 0.36 - 0.00043624) * Eigen::AngleAxisd(M_PI_2, axis);
      EXPECT_TRUE(current_state.link_transforms.at("tool0").isApprox(result, 1e-4));
    }
  }
}

TEST(TesseractEnvironmentUnit, EnvFindTCPUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  {  // Should return the solution form the provided callback
    Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
    tcp.translation() = Eigen::Vector3d(0, 0, 0.1);
    tesseract::common::ManipulatorInfo manip_info("manipulator", "unknown", "unknown", tcp);
    Eigen::Isometry3d found_tcp = env->findTCPOffset(manip_info);
    EXPECT_TRUE(std::get<Eigen::Isometry3d>(manip_info.tcp_offset).isApprox(found_tcp, 1e-6));
  }

  {  // If the manipulator has a tcp transform then it should be returned
    Eigen::Isometry3d tcp = Eigen::Isometry3d::Identity();
    tcp.translation() = Eigen::Vector3d(0, 0, 0.25);
    tesseract::common::ManipulatorInfo manip_info("manipulator", LinkId{}, LinkId{});
    manip_info.tcp_offset = "laser_callback";
    Eigen::Isometry3d found_tcp = env->findTCPOffset(manip_info);
    EXPECT_TRUE(found_tcp.isApprox(Eigen::Isometry3d::Identity() * Eigen::Translation3d(0, 0, 0.1), 1e-6));
  }

  {  // The tcp offset name is a link in the environment so it should throw an exception
    tesseract::common::ManipulatorInfo manip_info("manipulator", "unknown", "unknown");
    manip_info.tcp_offset = "tool0";
    EXPECT_ANY_THROW(env->findTCPOffset(manip_info));  // NOLINT
  }

  {  // If the tcp offset name does not exist it should throw an exception
    tesseract::common::ManipulatorInfo manip_info("manipulator", "unknown", "unknown");
    manip_info.tcp_offset = "unknown";
    EXPECT_ANY_THROW(env->findTCPOffset(manip_info));  // NOLINT
  }
}

TEST(TesseractEnvironmentUnit, getActiveLinkIdsRecursiveUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  std::vector<tesseract::common::LinkId> active_links;
  getActiveLinkIdsRecursive(active_links, *env->getSceneGraph(), env->getRootLinkId(), false);
  std::vector<tesseract::common::LinkId> target_active_links = env->getActiveLinkIds();
  EXPECT_TRUE(tesseract::common::isIdentical(active_links, target_active_links, false));
}

TEST(TesseractEnvironmentUnit, GetActiveLinkIdsByJointIdsNoRecursiveLockUnit)  // NOLINT
{
  // The joint-filtered active link query must not recursively shared_lock mutex_ (UB per the
  // C++ standard, even if glibc's pthread_rwlock historically tolerates it). Hammering the
  // overload from the same thread exercises the path; under TSan it would catch the recursion.
  auto env = getEnvironment();
  auto joint_ids = env->getActiveJointIds();

  for (int i = 0; i < 100; ++i)
  {
    auto active_link_ids = env->getActiveLinkIds(joint_ids);
    EXPECT_FALSE(active_link_ids.empty());
  }
}

void checkProcessInterpolatedResults(const std::vector<tesseract::collision::ContactResultMap>& contacts)
{
  for (const auto& c : contacts)
  {
    for (const auto& pair : c)
    {
      for (const auto& r : pair.second)
      {
        for (std::size_t j = 0; j < 2; ++j)
        {
          if (!(r.cc_time[j] < 0))
          {
            if (tesseract::common::almostEqualRelativeAndAbs(r.cc_time[j], 0.0))
              EXPECT_EQ(r.cc_type[j], tesseract::collision::ContinuousCollisionType::CCType_Time0);
            else if (tesseract::common::almostEqualRelativeAndAbs(r.cc_time[j], 1.0))
              EXPECT_EQ(r.cc_type[j], tesseract::collision::ContinuousCollisionType::CCType_Time1);
            else
              EXPECT_EQ(r.cc_type[j], tesseract::collision::ContinuousCollisionType::CCType_Between);
          }
          else
          {
            EXPECT_EQ(r.cc_type[j], tesseract::collision::ContinuousCollisionType::CCType_None);
          }
        }

        EXPECT_TRUE((r.cc_type[0] != tesseract::collision::ContinuousCollisionType::CCType_None ||
                     r.cc_type[1] != tesseract::collision::ContinuousCollisionType::CCType_None));
      }
    }
  }
}

/**
 * @brief Verify that no contact results is at Time0
 * @param contacts The contacts to check
 */
void checkProcessInterpolatedResultsNoTime0(const tesseract::collision::ContactResultMap& contacts)
{
  for (const auto& pair : contacts)
  {
    for (const auto& r : pair.second)
    {
      EXPECT_NE(r.cc_type[0], tesseract::collision::ContinuousCollisionType::CCType_Time0);
      EXPECT_NE(r.cc_type[1], tesseract::collision::ContinuousCollisionType::CCType_Time0);
    }
  }
}

/**
 * @brief Verify that no contact results is at Time1
 * @param contacts The contacts to check
 */
void checkProcessInterpolatedResultsNoTime1(const tesseract::collision::ContactResultMap& contacts)
{
  for (const auto& pair : contacts)
  {
    for (const auto& r : pair.second)
    {
      EXPECT_NE(r.cc_type[0], tesseract::collision::ContinuousCollisionType::CCType_Time1);
      EXPECT_NE(r.cc_type[1], tesseract::collision::ContinuousCollisionType::CCType_Time1);
    }
  }
}

/**
 * @brief Verify that the results contain Time0
 * @param contacts The contacts to check
 */
bool hasProcessInterpolatedResultsTime0(const tesseract::collision::ContactResultMap& contacts)
{
  for (const auto& pair : contacts)
  {
    for (const auto& r : pair.second)
    {
      if (r.cc_type[0] == tesseract::collision::ContinuousCollisionType::CCType_Time0)
        return true;

      if (r.cc_type[1] == tesseract::collision::ContinuousCollisionType::CCType_Time0)
        return true;
    }
  }
  return false;
}

/**
 * @brief Verify that the results contain Time1
 * @param contacts The contacts to check
 */
bool hasProcessInterpolatedResultsTime1(const tesseract::collision::ContactResultMap& contacts)
{
  for (const auto& pair : contacts)
  {
    for (const auto& r : pair.second)
    {
      if (r.cc_type[0] == tesseract::collision::ContinuousCollisionType::CCType_Time1)
        return true;

      if (r.cc_type[1] == tesseract::collision::ContinuousCollisionType::CCType_Time1)
        return true;
    }
  }
  return false;
}

/** @brief Get the total number of contacts */
long getContactCount(const std::vector<tesseract::collision::ContactResultMap>& contacts)
{
  long total{ 0 };
  for (const auto& c : contacts)
    total += c.count();

  return total;
}

TEST(TesseractEnvironmentUnit, checkTrajectoryUnit)  // NOLINT
{
  // Get the environment
  auto env = getEnvironment();

  // Add sphere to environment
  Link link_sphere("sphere_attached");

  Visual::Ptr visual = std::make_shared<Visual>();
  visual->origin = Eigen::Isometry3d::Identity();
  visual->origin.translation() = Eigen::Vector3d(0.5, 0, 0.55);
  visual->geometry = std::make_shared<tesseract::geometry::Sphere>(0.15);
  link_sphere.visual.push_back(visual);

  Collision::Ptr collision = std::make_shared<Collision>();
  collision->origin = visual->origin;
  collision->geometry = visual->geometry;
  link_sphere.collision.push_back(collision);

  Joint joint_sphere("joint_sphere_attached");
  joint_sphere.parent_link_id = "base_link";
  joint_sphere.child_link_id = link_sphere.getName();
  joint_sphere.type = JointType::FIXED;

  auto cmd = std::make_shared<tesseract::environment::AddLinkCommand>(link_sphere, joint_sphere);

  EXPECT_TRUE(env->applyCommand(cmd));

  // Set the robot initial state
  std::vector<tesseract::common::JointId> joint_ids;
  joint_ids.emplace_back("joint_a1");
  joint_ids.emplace_back("joint_a2");
  joint_ids.emplace_back("joint_a3");
  joint_ids.emplace_back("joint_a4");
  joint_ids.emplace_back("joint_a5");
  joint_ids.emplace_back("joint_a6");
  joint_ids.emplace_back("joint_a7");

  Eigen::VectorXd joint_start_pos(7);
  joint_start_pos(0) = -0.4;
  joint_start_pos(1) = 0.2762;
  joint_start_pos(2) = 0.0;
  joint_start_pos(3) = -1.3348;
  joint_start_pos(4) = 0.0;
  joint_start_pos(5) = 1.4959;
  joint_start_pos(6) = 0.0;

  Eigen::VectorXd joint_end_pos(7);
  joint_end_pos(0) = 0.4;
  joint_end_pos(1) = 0.2762;
  joint_end_pos(2) = 0.0;
  joint_end_pos(3) = -1.3348;
  joint_end_pos(4) = 0.0;
  joint_end_pos(5) = 1.4959;
  joint_end_pos(6) = 0.0;

  Eigen::VectorXd joint_pos_collision(7);
  joint_pos_collision(0) = 0.0;
  joint_pos_collision(1) = 0.2762;
  joint_pos_collision(2) = 0.0;
  joint_pos_collision(3) = -1.3348;
  joint_pos_collision(4) = 0.0;
  joint_pos_collision(5) = 1.4959;
  joint_pos_collision(6) = 0.0;

  // Only intermediat states are in collision
  tesseract::common::TrajArray traj(5, joint_start_pos.size());
  for (int i = 0; i < joint_start_pos.size(); ++i)
    traj.col(i) = Eigen::VectorXd::LinSpaced(5, joint_start_pos(i), joint_end_pos(i));

  // Only start state is not in collision
  tesseract::common::TrajArray traj2(3, joint_start_pos.size());
  for (int i = 0; i < joint_start_pos.size(); ++i)
    traj2.col(i) = Eigen::VectorXd::LinSpaced(3, joint_start_pos(i), joint_pos_collision(i));

  // Only start state is not in collision
  tesseract::common::TrajArray traj3(3, joint_start_pos.size());
  for (int i = 0; i < joint_start_pos.size(); ++i)
    traj3.col(i) = Eigen::VectorXd::LinSpaced(3, joint_pos_collision(i), joint_end_pos(i));

  // Only two states
  tesseract::common::TrajArray traj4(2, joint_start_pos.size());
  traj4.row(0) = joint_pos_collision;
  traj4.row(1) = joint_end_pos;

  tesseract::common::TrajArray traj5(2, joint_start_pos.size());
  traj5.row(0) = joint_start_pos;
  traj5.row(1) = joint_pos_collision;

  // A single state, so it is both the start and the end of the trajectory
  tesseract::common::TrajArray traj6(1, joint_start_pos.size());
  traj6.row(0) = joint_pos_collision;

  // Use Bullet explicitly — expected contact counts are calibrated for Bullet.
  env->setActiveDiscreteContactManager("BulletDiscreteBVHManager");
  env->setActiveContinuousContactManager("BulletCastBVHManager");
  auto discrete_manager = env->getDiscreteContactManager();
  auto continuous_manager = env->getContinuousContactManager();
  auto state_solver = env->getStateSolver();
  auto joint_group = env->getJointGroup("manipulator");

  using tesseract::environment::checkTrajectory;

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::ALL
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(6));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_results2 =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj_results2);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj_results2.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj_results2.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_step1 = traj_results2.steps.at(1);
    EXPECT_EQ(traj2_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_results3 =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj_results3);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj_results3.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj_results3.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_step0 = traj_results3.steps.at(0);
    EXPECT_EQ(traj3_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step1 = traj_first_results.steps.at(1);
    EXPECT_EQ(traj_first_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_first_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_first_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_step1 = traj2_first_results.steps.at(1);
    EXPECT_EQ(traj2_first_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_first_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_first_step0 = traj3_first_results.steps.at(0);
    EXPECT_EQ(traj3_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_first_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_first_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(6));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj2_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj2_one_per_step_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_step1 =
        traj2_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj2_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_one_per_step_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_one_per_step_step0 =
        traj3_one_per_step_results.steps.at(0);
    EXPECT_EQ(traj3_one_per_step_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_one_per_step_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_one_per_step_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_END
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_START
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::INTERMEDIATE_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::END_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::DISCRETE && CollisionCheckProgramType::START_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::DISCRETE && a single-state trajectory
    // The one state is both the trajectory's start and its end. The start wins the tie, so the
    // contact is typed Time0 at cc_time 0 rather than Time1.
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj6, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(3));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_step1 = traj2_results.steps.at(1);
    EXPECT_EQ(traj2_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step1 = traj_first_results.steps.at(1);
    EXPECT_EQ(traj_first_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_step1 = traj2_first_results.steps.at(1);
    EXPECT_EQ(traj2_first_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_first_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(3));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_one_per_step_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_one_per_step_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_step1 =
        traj2_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj2_one_per_step_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_one_per_step_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, joint_start_pos.transpose(), config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(6));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj2_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj2_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_step1 = traj2_results.steps.at(1);
    EXPECT_EQ(traj2_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj3_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj3_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_step0 = traj3_results.steps.at(0);
    EXPECT_EQ(traj3_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj4_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config);
    EXPECT_TRUE(traj4_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj4.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj4_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj4_results.numSteps(), static_cast<std::size_t>(traj4.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj4_step0 = traj4_results.steps.at(0);
    EXPECT_EQ(traj4_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj4_step0.state0.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj4_step0.state1.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj5_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config);
    EXPECT_TRUE(traj5_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj5.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj5_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj5_results.numSteps(), static_cast<std::size_t>(traj5.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj5_step1 = traj5_results.steps.at(1);
    EXPECT_EQ(traj5_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj5_step1.state0.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj5_step1.state1.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step1 = traj_first_results.steps.at(1);
    EXPECT_EQ(traj_first_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_first_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_first_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_step1 = traj2_first_results.steps.at(1);
    EXPECT_EQ(traj2_first_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_first_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_first_step0 = traj3_first_results.steps.at(0);
    EXPECT_EQ(traj3_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_first_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_first_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj4_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config);
    EXPECT_TRUE(traj4_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj4_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj4_first_results.numSteps(), static_cast<std::size_t>(traj4.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj4_first_step0 = traj4_first_results.steps.at(0);
    EXPECT_EQ(traj4_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj4_first_step0.state0.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj4_first_step0.state1.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj5_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config);
    EXPECT_TRUE(traj5_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj5_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj5_first_results.numSteps(), static_cast<std::size_t>(traj5.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj5_first_step1 = traj5_first_results.steps.at(1);
    EXPECT_EQ(traj5_first_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj5_first_step1.state0.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj5_first_step1.state1.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(6));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj2_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj2_one_per_step_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_step1 =
        traj2_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj2_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_one_per_step_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_one_per_step_step0 =
        traj3_one_per_step_results.steps.at(0);
    EXPECT_EQ(traj3_one_per_step_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_one_per_step_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_one_per_step_step0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj4_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config);
    EXPECT_TRUE(traj4_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj4.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj4_one_per_step_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj4_one_per_step_results.numSteps(), static_cast<std::size_t>(traj4.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj4_one_per_step_step0 =
        traj4_one_per_step_results.steps.at(0);
    EXPECT_EQ(traj4_one_per_step_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj4_one_per_step_step0.state0.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj4_one_per_step_step0.state1.isApprox(traj4.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj5_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config);
    EXPECT_TRUE(traj5_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj5.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj5_one_per_step_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj5_one_per_step_results.numSteps(), static_cast<std::size_t>(traj5.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj5_one_per_step_step1 =
        traj5_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj5_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj5_one_per_step_step1.state0.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj5_one_per_step_step1.state1.isApprox(traj5.row(1).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_END && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj4.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj5.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_START && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj4.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj5.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::INTERMEDIATE_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj4, config));
    EXPECT_TRUE(contacts.empty());

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj5, config));
    EXPECT_TRUE(contacts.empty());
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::END_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::START_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(3));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_step1 = traj2_results.steps.at(1);
    EXPECT_EQ(traj2_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step1 = traj_first_results.steps.at(1);
    EXPECT_EQ(traj_first_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_first_results);
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_step1 = traj2_first_results.steps.at(1);
    EXPECT_EQ(traj2_first_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_first_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(3));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj2_one_per_step_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_one_per_step_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_step1 =
        traj2_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj2_one_per_step_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_one_per_step_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_step1.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(285));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(285));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(80));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults most_coll_step = traj_results.mostCollisionsStep();
    EXPECT_EQ(most_coll_step.step, static_cast<int>(2));
    EXPECT_EQ(most_coll_step.numContacts(), static_cast<int>(117));
    EXPECT_TRUE(most_coll_step.state0.isApprox(traj.row(2).transpose(), 1e-6));
    EXPECT_TRUE(most_coll_step.state1.isApprox(traj.row(3).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults substep0 = most_coll_step.substeps.at(0);
    EXPECT_EQ(substep0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(substep0.state0.isApprox(traj.row(2).transpose(), 1e-6));
    EXPECT_TRUE(substep0.state1.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    EXPECT_EQ(traj2_results.numContacts(), static_cast<int>(125));
    EXPECT_EQ(traj2_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_step1 = traj2_results.steps.at(1);
    EXPECT_EQ(traj2_step1.numContacts(), static_cast<int>(80));
    EXPECT_TRUE(traj2_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_step1.state1.isApprox(traj2.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj2_most_coll_step = traj2_results.mostCollisionsStep();
    EXPECT_EQ(traj2_most_coll_step.step, static_cast<int>(1));
    EXPECT_EQ(traj2_most_coll_step.numContacts(), static_cast<int>(80));
    EXPECT_TRUE(traj2_most_coll_step.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj2_substep0 = traj2_most_coll_step.substeps.at(0);
    EXPECT_EQ(traj2_substep0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_substep0.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_substep0.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(160));
    EXPECT_EQ(traj3_results.numContacts(), static_cast<int>(160));
    EXPECT_EQ(traj3_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_step0 = traj3_results.steps.at(0);
    EXPECT_EQ(traj3_step0.numContacts(), static_cast<int>(115));
    EXPECT_TRUE(traj3_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_step0.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj3_most_coll_step = traj3_results.mostCollisionsStep();
    EXPECT_EQ(traj3_most_coll_step.step, static_cast<int>(0));
    EXPECT_EQ(traj3_most_coll_step.numContacts(), static_cast<int>(115));
    EXPECT_TRUE(traj3_most_coll_step.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_most_coll_step.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj3_substep0 = traj3_most_coll_step.substeps.at(0);
    EXPECT_EQ(traj3_substep0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_substep0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_substep0.state1.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_first_most_coll_step =
        traj_first_results.mostCollisionsStep();
    EXPECT_EQ(traj_first_most_coll_step.step, static_cast<int>(0));
    EXPECT_EQ(traj_first_most_coll_step.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_most_coll_step.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_most_coll_step.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_most_coll_substep =
        traj_first_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_most_coll_substep.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_most_coll_substep.substep, 14);
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj2_first_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_step0 = traj2_first_results.steps.at(0);
    EXPECT_EQ(traj2_first_step0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_first_step0.state0.isApprox(traj2.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_step0.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj2_first_most_coll_step =
        traj2_first_results.mostCollisionsStep();
    EXPECT_EQ(traj2_first_most_coll_step.step, static_cast<int>(0));
    EXPECT_EQ(traj2_first_most_coll_step.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj2_first_most_coll_step.state0.isApprox(traj2.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj2_first_most_coll_step.state1.isApprox(traj2.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj2_first_most_coll_substep =
        traj2_first_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj2_first_most_coll_substep.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj2_first_most_coll_substep.substep, 14);
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_first_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj3_first_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_first_step0 = traj3_first_results.steps.at(0);
    EXPECT_EQ(traj3_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_first_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_first_step0.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj3_first_most_coll_step =
        traj3_first_results.mostCollisionsStep();
    EXPECT_EQ(traj3_first_most_coll_step.step, static_cast<int>(0));
    EXPECT_EQ(traj3_first_most_coll_step.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_first_most_coll_step.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_first_most_coll_step.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj3_first_most_coll_substep =
        traj3_first_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj3_first_most_coll_substep.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj3_first_most_coll_substep.substep, 0);
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(7));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_most_coll_step =
        traj_one_per_step_results.mostCollisionsStep();
    EXPECT_EQ(traj_one_per_step_most_coll_step.step, static_cast<int>(1));
    EXPECT_EQ(traj_one_per_step_most_coll_step.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_most_coll_step.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_most_coll_step.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_one_per_step_most_coll_substep =
        traj_one_per_step_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_one_per_step_most_coll_substep.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj_one_per_step_most_coll_substep.substep, 0);
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj2_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config);
    EXPECT_TRUE(traj2_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    EXPECT_EQ(traj2_one_per_step_results.numContacts(), static_cast<int>(5));
    EXPECT_EQ(traj2_one_per_step_results.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_step1 =
        traj2_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj2_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_one_per_step_step1.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_step1.state1.isApprox(traj2.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj2_one_per_step_most_coll_step =
        traj2_one_per_step_results.mostCollisionsStep();
    EXPECT_EQ(traj2_one_per_step_most_coll_step.step, static_cast<int>(1));
    EXPECT_EQ(traj2_one_per_step_most_coll_step.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj2_one_per_step_most_coll_step.state0.isApprox(traj2.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj2_one_per_step_most_coll_step.state1.isApprox(traj2.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj2_one_per_step_most_coll_substep =
        traj2_one_per_step_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj2_one_per_step_most_coll_substep.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj2_one_per_step_most_coll_substep.substep, 0);
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj3_one_per_step_results =
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config);
    EXPECT_TRUE(traj3_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj3_one_per_step_results.numSteps(), static_cast<std::size_t>(traj3.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj3_one_per_step_step0 =
        traj3_one_per_step_results.steps.at(0);
    EXPECT_EQ(traj3_one_per_step_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_one_per_step_step0.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_one_per_step_step0.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj3_one_per_step_most_coll_step =
        traj3_one_per_step_results.mostCollisionsStep();
    EXPECT_EQ(traj3_one_per_step_most_coll_step.step, static_cast<int>(0));
    EXPECT_EQ(traj3_one_per_step_most_coll_step.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj3_one_per_step_most_coll_step.state0.isApprox(traj3.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj3_one_per_step_most_coll_step.state1.isApprox(traj3.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj3_one_per_step_most_coll_substep =
        traj3_one_per_step_most_coll_step.mostCollisionsSubstep();
    EXPECT_EQ(traj3_one_per_step_most_coll_substep.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj3_one_per_step_most_coll_substep.substep, 0);
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_END
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(285));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(123));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(160));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::ALL_EXCEPT_START
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(285));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows()));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(158));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::INTERMEDIATE_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(285));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(2)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(3)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(123));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(158));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::END_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_DISCRETE && CollisionCheckProgramType::START_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::FIRST;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *discrete_manager, *joint_group, joint_start_pos.transpose(), config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(6));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    // FIRST-mode boundary-segment pair count is broadphase-iteration-order (std::hash) dependent; assert presence.
    EXPECT_GE(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_GE(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(134));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    // FIRST-mode boundary-segment pair count is broadphase-iteration-order (std::hash) dependent; assert presence.
    EXPECT_GE(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(67));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_DISCRETE;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(contacts.at(4).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(285));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *discrete_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows()));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(1)));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(2)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::ALL
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(9));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_END
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(2));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_START
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 7 instead of 4 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(1));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::INTERMEDIATE_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(2));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::END_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::CONTINUOUS && CollisionCheckProgramType::START_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(9));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(2));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_END && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(2));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_START && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 7 instead of 4 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(1));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::INTERMEDIATE_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(5));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(2));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 2));
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::END_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::START_ONLY && LVS max
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    // Under FIRST each substep records only the pair it reaches first, so a step whose substeps can
    // reach more than one pair ends up holding one or two of them depending on broadphase iteration
    // order. The contact totals below are independent of that order and are what pin the behavior.
    EXPECT_GE(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_GE(contacts.at(2).size(), 1);
    EXPECT_GE(contacts.at(3).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(135));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(135));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(40));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults most_collision_step = traj_results.mostCollisionsStep();
    EXPECT_EQ(most_collision_step.step, 2);
    EXPECT_EQ(most_collision_step.numContacts(), static_cast<int>(41));
    EXPECT_TRUE(most_collision_step.state0.isApprox(traj.row(2).transpose(), 1e-6));
    EXPECT_TRUE(most_collision_step.state1.isApprox(traj.row(3).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults substep0 = most_collision_step.substeps.at(0);
    EXPECT_EQ(substep0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(substep0.state0.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_GE(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(67));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_first_most_collision_step =
        traj_first_results.mostCollisionsStep();
    EXPECT_EQ(traj_first_most_collision_step.step, 0);
    EXPECT_EQ(traj_first_most_collision_step.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_most_collision_step.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_most_collision_step.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_first_most_coll_substep0 =
        traj_first_most_collision_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_first_most_coll_substep0.substep, 13);
    EXPECT_EQ(traj_first_most_coll_substep0.numContacts(), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(contacts.at(2).size(), 1);
    EXPECT_EQ(contacts.at(3).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(4));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_most_collision_step =
        traj_one_per_step_results.mostCollisionsStep();
    EXPECT_EQ(traj_one_per_step_most_collision_step.step, 0);
    EXPECT_EQ(traj_one_per_step_most_collision_step.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_one_per_step_most_collision_step.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_most_collision_step.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_one_per_step_most_coll_substep0 =
        traj_one_per_step_most_collision_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_one_per_step_most_coll_substep0.substep, 13);
    EXPECT_EQ(traj_one_per_step_most_coll_substep0.numContacts(), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    tesseract::collision::ContactTrajectoryResults traj_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 288 instead of 285 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(288));
    EXPECT_EQ(traj_results.numContacts(), static_cast<int>(288));
    EXPECT_EQ(traj_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_step1 = traj_results.steps.at(1);
    EXPECT_EQ(traj_step1.numContacts(), static_cast<int>(80));
    EXPECT_TRUE(traj_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults most_collision_step = traj_results.mostCollisionsStep();
    EXPECT_EQ(most_collision_step.step, 2);
    EXPECT_EQ(most_collision_step.numContacts(), static_cast<int>(118));
    EXPECT_TRUE(most_collision_step.state0.isApprox(traj.row(2).transpose(), 1e-6));
    EXPECT_TRUE(most_collision_step.state1.isApprox(traj.row(3).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults substep0 = most_collision_step.substeps.at(0);
    EXPECT_EQ(substep0.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(substep0.state0.isApprox(traj.row(2).transpose(), 1e-6));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(161));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to FIRST
    config.exit_condition = CollisionCheckExitType::FIRST;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_first_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_first_results);
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numContacts(), static_cast<int>(1));
    EXPECT_EQ(traj_first_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_first_step0 = traj_first_results.steps.at(0);
    EXPECT_EQ(traj_first_step0.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_step0.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_step0.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_first_most_collision_step =
        traj_first_results.mostCollisionsStep();
    EXPECT_EQ(traj_first_most_collision_step.step, 0);
    EXPECT_EQ(traj_first_most_collision_step.numContacts(), static_cast<int>(1));
    EXPECT_TRUE(traj_first_most_collision_step.state0.isApprox(traj.row(0).transpose(), 1e-6));
    EXPECT_TRUE(traj_first_most_collision_step.state1.isApprox(traj.row(1).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_first_most_coll_substep0 =
        traj_first_most_collision_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_first_most_coll_substep0.substep, 13);
    EXPECT_EQ(traj_first_most_coll_substep0.numContacts(), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Change exit condition to ONE_PER_STEP
    config.exit_condition = CollisionCheckExitType::ONE_PER_STEP;
    contacts.clear();
    tesseract::collision::ContactTrajectoryResults traj_one_per_step_results =
        checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config);
    EXPECT_TRUE(traj_one_per_step_results);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 2);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    EXPECT_EQ(traj_one_per_step_results.numContacts(), static_cast<int>(7));
    EXPECT_EQ(traj_one_per_step_results.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_step1 = traj_one_per_step_results.steps.at(1);
    EXPECT_EQ(traj_one_per_step_step1.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_step1.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_step1.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectoryStepResults traj_one_per_step_most_collision_step =
        traj_one_per_step_results.mostCollisionsStep();
    EXPECT_EQ(traj_one_per_step_most_collision_step.step, 1);
    EXPECT_EQ(traj_one_per_step_most_collision_step.numContacts(), static_cast<int>(2));
    EXPECT_TRUE(traj_one_per_step_most_collision_step.state0.isApprox(traj.row(1).transpose(), 1e-6));
    EXPECT_TRUE(traj_one_per_step_most_collision_step.state1.isApprox(traj.row(2).transpose(), 1e-6));
    tesseract::collision::ContactTrajectorySubstepResults traj_one_per_step_most_coll_substep0 =
        traj_one_per_step_most_collision_step.mostCollisionsSubstep();
    EXPECT_EQ(traj_one_per_step_most_coll_substep0.substep, 0);
    EXPECT_EQ(traj_one_per_step_most_coll_substep0.numContacts(), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(3));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_END
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_END;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(288));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(123));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(161));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::ALL_EXCEPT_START
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::ALL_EXCEPT_START;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 7 instead of 4 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(288));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(159));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::INTERMEDIATE_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::INTERMEDIATE_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(288));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(123));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj3.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 3);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(159));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::END_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::END_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS && CollisionCheckProgramType::START_ONLY
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.check_program_mode = CollisionCheckProgramType::START_ONLY;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_FALSE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 0);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(0));

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj3, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(2));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime0(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {  // CollisionEvaluatorType::LVS_CONTINUOUS, sub-segments long enough to resolve the segment end
    // traj2's first step travels into collision and ends there, so the contact in its final
    // sub-segment lies at the end of the segment and must be typed Time1 with a cc_time of 1, the
    // same as when the segment is not subdivided at all. The sub-segments have to be long enough for
    // the continuous checker to place the contact decisively at the sub-segment end; the default
    // length interpolates finely enough that every contact is genuinely between its two sub-states.
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = 0.1;
    config.check_program_mode = CollisionCheckProgramType::ALL;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj2, config));
    EXPECT_EQ(contacts.size(), 2);
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(7));
    EXPECT_TRUE(hasProcessInterpolatedResultsTime1(contacts.at(0)));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.exit_condition = CollisionCheckExitType::FIRST;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 9 instead of 6 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(9));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(4));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.contact_request.type = tesseract::collision::ContactTestType::FIRST;
    config.longest_valid_segment_length = std::numeric_limits<double>::max();
    config.exit_condition = CollisionCheckExitType::FIRST;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    EXPECT_TRUE(checkTrajectory(contacts, *continuous_manager, *joint_group, traj2, config));
    EXPECT_EQ(contacts.size(), 1);
    EXPECT_EQ(contacts.at(0).size(), 1);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(1));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);
  }

  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::LVS_CONTINUOUS;
    config.exit_condition = CollisionCheckExitType::ALL;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    auto traj_res1 = checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config);
    EXPECT_TRUE(traj_res1);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(contacts.at(2).size(), 3);
    EXPECT_EQ(contacts.at(3).size(), 2);
    /**< @todo we are getting 288 instead of 285 because duplicate contacts at states */
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(288));
    EXPECT_EQ(traj_res1.numContacts(), static_cast<int>(288));
    EXPECT_EQ(traj_res1.numSteps(), static_cast<std::size_t>(traj.rows()));
    tesseract::collision::ContactTrajectoryStepResults most_coll_step1 = traj_res1.mostCollisionsStep();
    EXPECT_EQ(most_coll_step1.step, 2);
    EXPECT_EQ(most_coll_step1.numContacts(), static_cast<int>(118));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(3));
    checkProcessInterpolatedResults(contacts);

    contacts.clear();
    auto traj_res2 = checkTrajectory(contacts, *continuous_manager, *joint_group, traj2, config);
    EXPECT_TRUE(traj_res2);
    EXPECT_EQ(contacts.size(), static_cast<std::size_t>(traj2.rows() - 1));
    EXPECT_EQ(contacts.at(0).size(), 2);
    EXPECT_EQ(contacts.at(1).size(), 2);
    EXPECT_EQ(getContactCount(contacts), static_cast<int>(125));
    EXPECT_EQ(traj_res2.numContacts(), static_cast<int>(125));
    EXPECT_EQ(traj_res2.numSteps(), static_cast<std::size_t>(traj2.rows()));
    tesseract::collision::ContactTrajectoryStepResults most_coll_step2 = traj_res2.mostCollisionsStep();
    EXPECT_EQ(most_coll_step2.step, 1);
    EXPECT_EQ(most_coll_step2.numContacts(), static_cast<int>(80));
    EXPECT_EQ(most_coll_step2.numSubsteps(), static_cast<int>(40));
    tesseract::collision::ContactTrajectorySubstepResults substep0 = most_coll_step2.substeps.at(0);
    EXPECT_EQ(substep0.substep, 0);
    EXPECT_EQ(substep0.numContacts(), static_cast<int>(2));
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResultsNoTime1(contacts.at(1));
    checkProcessInterpolatedResults(contacts);
    checkProcessInterpolatedResultsNoTime0(contacts.at(0));
    checkProcessInterpolatedResults(contacts);

    // Compare joint states
    EXPECT_EQ(joint_ids.size(), traj_res2.joint_ids.size());
    for (std::size_t i = 0; i < joint_ids.size(); ++i)
    {
      EXPECT_EQ(joint_ids.at(i), traj_res2.joint_ids.at(i));
    }
    // Get state at step 0
    tesseract::collision::ContactTrajectoryStepResults step0 = traj_res2.steps.at(0);
    EXPECT_TRUE(step0.state0.isApprox(traj2.row(0).transpose()));
    EXPECT_TRUE(step0.state1.isApprox(traj2.row(1).transpose()));
    tesseract::collision::ContactTrajectoryStepResults step1 = traj_res2.steps.at(1);
    EXPECT_TRUE(step1.state0.isApprox(traj2.row(1).transpose()));
    EXPECT_TRUE(step1.state1.isApprox(traj2.row(2).transpose()));
  }

  // Failures
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, traj, config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(checkTrajectory(contacts, *discrete_manager, *joint_group, traj, config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(
        checkTrajectory(contacts, *discrete_manager, *state_solver, joint_ids, tesseract::common::TrajArray(), config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(
        checkTrajectory(contacts, *discrete_manager, *joint_group, tesseract::common::TrajArray(), config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(checkTrajectory(contacts, *continuous_manager, *state_solver, joint_ids, traj, config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::DISCRETE;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(checkTrajectory(contacts, *continuous_manager, *joint_group, traj, config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(checkTrajectory(
        contacts, *continuous_manager, *state_solver, joint_ids, tesseract::common::TrajArray(), config));
  }
  {
    tesseract::collision::CollisionCheckConfig config;
    config.type = CollisionEvaluatorType::CONTINUOUS;
    std::vector<tesseract::collision::ContactResultMap> contacts;
    // NOLINTNEXTLINE
    EXPECT_ANY_THROW(
        checkTrajectory(contacts, *continuous_manager, *joint_group, tesseract::common::TrajArray(), config));
  }
}

TEST(TesseractEnvironmentUnit, EnvJointIdOverloadsUnit)  // NOLINT
{
  using tesseract::common::JointId;
  using tesseract::common::LinkId;

  auto env = getEnvironment();

  // The IIWA fixture defines 7 active joints.
  const std::vector<JointId> active_joint_ids = { "joint_a1", "joint_a2", "joint_a3", "joint_a4",
                                                  "joint_a5", "joint_a6", "joint_a7" };
  Eigen::VectorXd jvals = Eigen::VectorXd::Zero(7);
  jvals[0] = 0.1;
  jvals[2] = -0.15;
  const tesseract::common::JointIdTransformMap empty_floating;

  // ID accessors.
  const std::vector<JointId> all_joint_ids = env->getJointIds();
  EXPECT_FALSE(all_joint_ids.empty());

  const std::vector<LinkId> all_link_ids = env->getLinkIds();
  EXPECT_FALSE(all_link_ids.empty());

  const std::vector<LinkId> static_link_ids = env->getStaticLinkIds();
  EXPECT_FALSE(static_link_ids.empty());

  const std::vector<LinkId> static_link_ids_from_joints = env->getStaticLinkIds(active_joint_ids);
  EXPECT_FALSE(static_link_ids_from_joints.empty());

  // Id-keyed current-value accessors.
  Eigen::VectorXd current_vals = env->getCurrentJointValues(active_joint_ids);
  EXPECT_EQ(current_vals.size(), static_cast<Eigen::Index>(active_joint_ids.size()));

  // IIWA has no floating joints; pass an empty id vector so SceneState::getFloatingJointValues does not throw.
  // Still exercises the ID-taking wrapper and its Implementation counterpart.
  const std::vector<JointId> empty_joint_ids;
  tesseract::common::JointIdTransformMap current_fj = env->getCurrentFloatingJointValues(empty_joint_ids);
  EXPECT_TRUE(current_fj.empty());

  // setState with vector<JointId> + values + floating.
  env->setState(active_joint_ids, jvals, empty_floating);

  // setState with JointValues map + floating (takes JointId keys via scene_graph::SceneState::JointValues).
  tesseract::scene_graph::SceneState::JointValues id_map;
  for (Eigen::Index i = 0; i < jvals.size(); ++i)
    id_map[active_joint_ids[static_cast<std::size_t>(i)]] = jvals[i];
  env->setState(id_map, empty_floating);

  // setState(floating_joints) — IIWA has no floating joints so this is a no-op setState pass.
  env->setState(empty_floating);

  // getState overloads.
  tesseract::scene_graph::SceneState s_from_ids = env->getState(active_joint_ids, jvals, empty_floating);
  EXPECT_FALSE(s_from_ids.link_transforms.empty());

  tesseract::scene_graph::SceneState s_from_map = env->getState(id_map, empty_floating);
  EXPECT_FALSE(s_from_map.link_transforms.empty());

  tesseract::scene_graph::SceneState s_floating_only = env->getState(empty_floating);
  EXPECT_FALSE(s_floating_only.link_transforms.empty());

  // getLinkTransforms — ID-keyed, with and without floating.
  tesseract::common::LinkIdTransformMap tfs_ids_fj;
  env->getLinkTransforms(tfs_ids_fj, active_joint_ids, jvals, empty_floating);
  EXPECT_GT(tfs_ids_fj.size(), 0U);

  tesseract::common::LinkIdTransformMap tfs_ids;
  env->getLinkTransforms(tfs_ids, active_joint_ids, jvals);
  EXPECT_GT(tfs_ids.size(), 0U);

  // Group-level ID accessors. The IIWA test fixture registers a "manipulator" group.
  const std::vector<JointId> group_joint_ids = env->getGroupJointIds("manipulator");
  EXPECT_FALSE(group_joint_ids.empty());

  auto jg = env->getJointGroup("manipulator", group_joint_ids);
  ASSERT_NE(jg, nullptr);
  EXPECT_FALSE(jg->getJointIds().empty());
}

namespace
{
class FakeMonitor : public tesseract::environment::EnvironmentMonitorInterface
{
public:
  using EnvironmentMonitorInterface::EnvironmentMonitorInterface;

  // Keep the inline delegating overloads visible in this derived class
  // (otherwise name-hiding from the ID overrides below would shadow them).
  using EnvironmentMonitorInterface::setEnvironmentState;

  // Counters for how many times each ID-taking setEnvironmentState override is invoked,
  // whether directly or via one of the inline delegating overloads.
  mutable int id_setstate_ns_id_calls = 0;
  mutable int id_setstate_ns_vec_calls = 0;
  mutable int id_setstate_id_calls = 0;
  mutable int id_setstate_vec_calls = 0;

  // Pure-virtual stubs (not exercised by this test, but required to instantiate).
  bool wait(std::chrono::duration<double> /*duration*/) const override { return true; }
  bool waitForNamespace(const std::string& /*monitor_namespace*/,
                        std::chrono::duration<double> /*duration*/) const override
  {
    return true;
  }
  void addNamespace(std::string /*monitor_namespace*/) override {}
  void removeNamespace(const std::string& /*monitor_namespace*/) override {}

  std::vector<std::string> applyCommand(const tesseract::environment::Command& /*command*/) const override
  {
    return {};
  }
  std::vector<std::string>
  applyCommands(const std::vector<std::shared_ptr<const tesseract::environment::Command>>& /*commands*/) const override
  {
    return {};
  }
  std::vector<std::string>
  applyCommands(const std::vector<tesseract::environment::Command>& /*commands*/) const override
  {
    return {};
  }
  bool applyCommand(const std::string& /*monitor_namespace*/,
                    const tesseract::environment::Command& /*command*/) const override
  {
    return true;
  }
  bool
  applyCommands(const std::string& /*monitor_namespace*/,
                const std::vector<std::shared_ptr<const tesseract::environment::Command>>& /*commands*/) const override
  {
    return true;
  }
  bool applyCommands(const std::string& /*monitor_namespace*/,
                     const std::vector<tesseract::environment::Command>& /*commands*/) const override
  {
    return true;
  }

  tesseract::scene_graph::SceneState getEnvironmentState(const std::string& /*monitor_namespace*/) const override
  {
    return {};
  }

  bool setEnvironmentState(const std::string& /*monitor_namespace*/,
                           const tesseract::scene_graph::SceneState::JointValues& /*joints*/,
                           const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    ++id_setstate_ns_id_calls;
    return true;
  }
  bool setEnvironmentState(const std::string& /*monitor_namespace*/,
                           const std::vector<tesseract::common::JointId>& /*joint_ids*/,
                           const Eigen::Ref<const Eigen::VectorXd>& /*joint_values*/,
                           const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    ++id_setstate_ns_vec_calls;
    return true;
  }
  bool setEnvironmentState(const std::string& /*monitor_namespace*/,
                           const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    return true;
  }

  std::vector<std::string>
  setEnvironmentState(const tesseract::scene_graph::SceneState::JointValues& /*joints*/,
                      const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    ++id_setstate_id_calls;
    return {};
  }
  std::vector<std::string>
  setEnvironmentState(const std::vector<tesseract::common::JointId>& /*joint_ids*/,
                      const Eigen::Ref<const Eigen::VectorXd>& /*joint_values*/,
                      const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    ++id_setstate_vec_calls;
    return {};
  }
  std::vector<std::string>
  setEnvironmentState(const tesseract::common::JointIdTransformMap& /*floating_joints*/) const override
  {
    return {};
  }

  std::unique_ptr<tesseract::environment::Environment>
  getEnvironment(const std::string& /*monitor_namespace*/) const override
  {
    return nullptr;
  }
};
}  // namespace

TEST(TesseractEnvironmentUnit, EnvMonitorInterfaceDelegatingOverloads)  // NOLINT
{
  FakeMonitor m("test_env");

  tesseract::scene_graph::SceneState::JointValues joints_map{ { "j1", 0.0 } };
  std::vector<tesseract::common::JointId> ids{ "j1" };
  std::vector<double> vals{ 0.0 };
  Eigen::VectorXd evals(1);
  evals << 0.0;

  tesseract::common::JointIdTransformMap floating;

  // Namespace overloads.
  EXPECT_TRUE(m.setEnvironmentState("ns", joints_map, floating));
  EXPECT_EQ(m.id_setstate_ns_id_calls, 1);

  EXPECT_TRUE(m.setEnvironmentState("ns", ids, vals));
  EXPECT_TRUE(m.setEnvironmentState("ns", ids, evals, floating));
  EXPECT_EQ(m.id_setstate_ns_vec_calls, 2);

  // All-namespaces overloads.
  auto r1 = m.setEnvironmentState(joints_map, floating);
  auto r2 = m.setEnvironmentState(ids, vals);
  auto r3 = m.setEnvironmentState(ids, evals, floating);
  EXPECT_TRUE(r1.empty());
  EXPECT_TRUE(r2.empty());
  EXPECT_TRUE(r3.empty());
  EXPECT_EQ(m.id_setstate_id_calls, 1);
  EXPECT_EQ(m.id_setstate_vec_calls, 2);
}

TEST(TesseractEnvironmentUnit, EnvSetActiveContinuousManagerMixedLinks)  // NOLINT
{
  auto env = getEnvironment();

  // Confirm fixture has BOTH active and static links (precondition for hitting the branch)
  ASSERT_FALSE(env->getActiveLinkIds().empty());
  ASSERT_FALSE(env->getStaticLinkIds().empty());

  // Attaching a continuous manager triggers cloneCollisionManager() and currentStateChanged(),
  // which seed and then update the manager's collision object transforms.
  ASSERT_TRUE(env->setActiveContinuousContactManager("BulletCastBVHManager"));
  auto mgr = env->getContinuousContactManager();
  ASSERT_NE(mgr, nullptr);

  // Trigger state changes to re-exercise currentStateChanged() -> continuous branch.
  const std::vector<tesseract::common::JointId> active_joint_ids = env->getActiveJointIds();
  Eigen::VectorXd jvals = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(active_joint_ids.size()));
  env->setState(active_joint_ids, jvals);
  jvals.setConstant(0.3);
  env->setState(active_joint_ids, jvals);

  // If the active/static split regresses to an all-links-as-active path, Bullet's
  // KinematicFilter assert() fires in Debug builds. Reaching this line means no assertion.
  SUCCEED();
}

TEST(TesseractEnvironmentUnit, EnvApplyAddSceneGraphSrdfCalibrationUnit)  // NOLINT
{
  // An SRDF's calibration_info is applied at init as ChangeJointOriginCommands.
  tesseract::common::GeneralResourceLocator locator;
  auto scene_graph = getSceneGraph(locator);
  ASSERT_TRUE(scene_graph != nullptr);
  auto srdf = getSRDFModel(*scene_graph, locator);
  ASSERT_TRUE(srdf != nullptr);

  // Inject a calibration entry for joint_a2 before init
  Eigen::Isometry3d cal_tf = Eigen::Isometry3d::Identity();
  cal_tf.translation() = Eigen::Vector3d(0.0, 0.0, 0.123);
  srdf->calibration_info.joints["joint_a2"] = cal_tf;

  auto env = std::make_shared<Environment>();
  ASSERT_TRUE(env->init(*scene_graph, srdf));

  // The calibration command should have replaced joint_a2's origin with cal_tf
  const auto sg_after = env->getSceneGraph();
  auto j = sg_after->getJoint("joint_a2");
  ASSERT_NE(j, nullptr);
  EXPECT_TRUE(j->parent_to_joint_origin_transform.isApprox(cal_tf, 1e-6));
}

TEST(TesseractEnvironmentUnit, EnvCurrentFloatingJointValuesByIdUnit)  // NOLINT
{
  // The by-id overload of getCurrentFloatingJointValues returns only the requested joints.
  using tesseract::common::JointId;
  using tesseract::scene_graph::Joint;
  using tesseract::scene_graph::JointType;
  using tesseract::scene_graph::Link;
  using tesseract::scene_graph::SceneGraph;

  auto sg = std::make_shared<SceneGraph>();
  sg->setName("env_floating_value_by_id");
  sg->addLink(Link("base_link"));
  sg->addLink(Link("end_link"));

  Joint j("floating_1");
  j.parent_link_id = "base_link";
  j.child_link_id = "end_link";
  j.type = JointType::FLOATING;
  sg->addJoint(j);

  auto env = std::make_shared<Environment>();
  ASSERT_TRUE(env->init(*sg));

  auto m = env->getCurrentFloatingJointValues(std::vector<JointId>{ "floating_1" });
  EXPECT_EQ(m.size(), 1U);
  ASSERT_EQ(m.count("floating_1"), 1U);
  EXPECT_TRUE(m.at("floating_1").isApprox(Eigen::Isometry3d::Identity(), 1e-6));
}

TEST(TesseractEnvironmentUnit, EnvFindTcpOffsetByGroupTcpUnit)  // NOLINT
{
  // findTCPOffset resolves a TCP name against kinematics_information.group_tcps.
  // iiwa.srdf defines group_tcps for "manipulator" with names "laser" and "welder".
  auto env = getEnvironment();

  tesseract::common::ManipulatorInfo manip_info("manipulator", LinkId{}, LinkId{});
  manip_info.tcp_offset = "laser";
  Eigen::Isometry3d found_tcp = env->findTCPOffset(manip_info);

  // laser TCP in iiwa.srdf: xyz="1 .1 1" rpy="0 1.57 0"
  Eigen::Isometry3d expected = Eigen::Isometry3d::Identity();
  expected.translation() = Eigen::Vector3d(1.0, 0.1, 1.0);
  expected.linear() =
      (Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(1.57, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()))
          .toRotationMatrix();
  EXPECT_TRUE(found_tcp.isApprox(expected, 1e-6));
}

TEST(TesseractEnvironmentUnit, EnvApplyModifyACMReplaceUnit)  // NOLINT
{
  // ModifyAllowedCollisionsCommand with type REPLACE discards the existing ACM entries.
  auto env = getEnvironment();

  // Confirm fixture already has some allowed collisions
  auto acm = env->getAllowedCollisionMatrix();
  ASSERT_FALSE(acm->getAllAllowedCollisions().empty());
  ASSERT_TRUE(acm->isCollisionAllowed({ "base_link", "link_1" }));  // pre-seeded from iiwa srdf

  // Build a replacement ACM with only one pair that was NOT previously allowed
  tesseract::common::AllowedCollisionMatrix replacement;
  replacement.addAllowedCollision("link_2", "link_7", "replace-unit-test");

  auto cmd = std::make_shared<ModifyAllowedCollisionsCommand>(replacement, ModifyAllowedCollisionsType::REPLACE);
  EXPECT_TRUE(env->applyCommand(cmd));

  auto acm_after = env->getAllowedCollisionMatrix();
  // Old entries cleared
  EXPECT_FALSE(acm_after->isCollisionAllowed({ "base_link", "link_1" }));
  // New entry present
  EXPECT_TRUE(acm_after->isCollisionAllowed({ "link_2", "link_7" }));
  EXPECT_EQ(acm_after->getAllAllowedCollisions().size(), 1U);
}

TEST(TesseractEnvironmentUnit, CommandPolymorphicEqualityUnit)  // NOLINT
{
  Link link_a("link_a");
  Link link_b("link_b");

  // Compare through the base class, as Environment does with its command history
  {
    const AddLinkCommand cmd_a(link_a);
    const AddLinkCommand cmd_a_copy(link_a);
    const AddLinkCommand cmd_b(link_b);
    const Command& base_a = cmd_a;
    const Command& base_a_copy = cmd_a_copy;
    const Command& base_b = cmd_b;

    EXPECT_TRUE(base_a == base_a_copy);
    EXPECT_FALSE(base_a != base_a_copy);
    EXPECT_FALSE(base_a == base_b);
    EXPECT_TRUE(base_a != base_b);

    // Derived and mixed comparisons use the same override
    EXPECT_TRUE(cmd_a == cmd_a_copy);
    EXPECT_TRUE(cmd_a != cmd_b);
    EXPECT_TRUE(cmd_a != base_b);
  }

  // Commands of different types are never equal, in either order
  {
    const AddLinkCommand add_cmd(link_a);
    const RemoveLinkCommand remove_cmd("link_a");
    const Command& base_add = add_cmd;
    const Command& base_remove = remove_cmd;

    EXPECT_FALSE(base_add == base_remove);
    EXPECT_FALSE(base_remove == base_add);
    EXPECT_TRUE(base_add != base_remove);
  }

  // A command whose state is a plain value
  {
    const ChangeLinkVisibilityCommand visible("link_a", true);
    const ChangeLinkVisibilityCommand hidden("link_a", false);
    const Command& base_visible = visible;
    const Command& base_hidden = hidden;

    EXPECT_FALSE(base_visible == base_hidden);
    EXPECT_TRUE(base_visible != base_hidden);
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  // Set to debug to also exercies debug code
  tesseract::common::getLogger()->set_level(spdlog::level::debug);

  return RUN_ALL_TESTS();
}
