/**
 * @file kinematics_factory_unit.cpp
 * @brief Tesseract kinematics factory test
 *
 * @author Levi Armstrong
 * @date Feb 4, 2021
 *
 * @copyright Copyright (c) 2021, Southwest Research Institute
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
#include <gtest/gtest.h>
#include <stdexcept>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include "kinematics_test_utils.h"
#include <tesseract/kinematics/kinematics_plugin_factory.h>
#include <tesseract/kinematics/rop_factory.h>
#include <tesseract/kinematics/rep_factory.h>
#include <tesseract/kinematics/calibrated_factory.h>
#include <tesseract/kinematics/calibrated_inv_kin.h>
#include <tesseract/kinematics/kdl/kdl_factories.h>
#include <tesseract/kinematics/opw/opw_factory.h>
#include <tesseract/kinematics/ur/ur_factory.h>
#include <tesseract/state_solver/kdl/kdl_state_solver.h>
#include <tesseract/common/resource_locator.h>
#include <tesseract/common/property_tree.h>
#include <tesseract/common/yaml_utils.h>

using namespace tesseract::kinematics::test_suite;
using namespace tesseract::kinematics;

void runKinematicsFactoryTest(const std::filesystem::path& config_path)
{
  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr iiwa_scene_graph = getSceneGraphIIWA(locator);
  tesseract::scene_graph::KDLStateSolver iiwa_state_solver(*iiwa_scene_graph);
  tesseract::scene_graph::SceneState iiwa_scene_state = iiwa_state_solver.getState();

  tesseract::scene_graph::SceneGraph::UPtr abb_scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver abb_state_solver(*abb_scene_graph);
  tesseract::scene_graph::SceneState abb_scene_state = abb_state_solver.getState();

  tesseract::scene_graph::SceneGraph::UPtr ur_scene_graph = getSceneGraphUR(UR10Parameters, 0.220941, -0.1719);
  tesseract::scene_graph::KDLStateSolver ur_state_solver(*ur_scene_graph);
  tesseract::scene_graph::SceneState ur_scene_state = ur_state_solver.getState();

  tesseract::scene_graph::SceneGraph::UPtr rop_scene_graph = getSceneGraphABBOnPositioner(locator);
  tesseract::scene_graph::KDLStateSolver rop_state_solver(*rop_scene_graph);
  tesseract::scene_graph::SceneState rop_scene_state = rop_state_solver.getState();

  tesseract::scene_graph::SceneGraph::UPtr rep_scene_graph = getSceneGraphABBExternalPositioner(locator);
  tesseract::scene_graph::KDLStateSolver rep_state_solver(*rep_scene_graph);
  tesseract::scene_graph::SceneState rep_scene_state = rep_state_solver.getState();

  KinematicsPluginFactory factory(config_path, locator);
  YAML::Node plugin_config = tesseract::common::loadYamlFile(config_path.string(), locator);

  const YAML::Node& plugin_info = plugin_config["kinematic_plugins"];
  const YAML::Node& search_paths = plugin_info["search_paths"];
  const YAML::Node& search_libraries = plugin_info["search_libraries"];
  const YAML::Node& fwd_kin_plugins = plugin_info["fwd_kin_plugins"];
  const YAML::Node& inv_kin_plugins = plugin_info["inv_kin_plugins"];

  {
    std::vector<std::string> sp = factory.getSearchPaths();
    EXPECT_EQ(sp.size(), 2);

    for (auto it = search_paths.begin(); it != search_paths.end(); ++it)
    {
      EXPECT_TRUE(std::find(sp.begin(), sp.end(), it->as<std::string>()) != sp.end());
    }
  }

  {
    std::vector<std::string> sl = factory.getSearchLibraries();
    EXPECT_EQ(sl.size(), 4);

    for (auto it = search_libraries.begin(); it != search_libraries.end(); ++it)
    {
      EXPECT_TRUE(std::find(sl.begin(), sl.end(), it->as<std::string>()) != sl.end());
    }
  }

  EXPECT_EQ(fwd_kin_plugins.size(), 1);
  for (auto group_it = fwd_kin_plugins.begin(); group_it != fwd_kin_plugins.end(); ++group_it)
  {
    auto group_name = group_it->first.as<std::string>();
    auto plugins = group_it->second["plugins"];
    for (auto solver_it = plugins.begin(); solver_it != plugins.end(); ++solver_it)
    {
      YAML::Node plugin = solver_it->second;
      auto solver_name = solver_it->first.as<std::string>();

      tesseract::common::PluginInfo info;
      info.class_name = plugin["class"].as<std::string>();
      info.config = plugin["config"];

      ForwardKinematics::UPtr kin;
      if (group_name == "iiwa_manipulator")
        kin = factory.createFwdKin(group_name, solver_name, *iiwa_scene_graph, iiwa_scene_state);
      else if (group_name == "abb_manipulator")
        kin = factory.createFwdKin(group_name, solver_name, *abb_scene_graph, abb_scene_state);
      else if (group_name == "ur_manipulator")
        kin = factory.createFwdKin(group_name, solver_name, *ur_scene_graph, ur_scene_state);

      EXPECT_TRUE(kin != nullptr);
    }
  }

  EXPECT_EQ(inv_kin_plugins.size(), 5);
  for (auto group_it = inv_kin_plugins.begin(); group_it != inv_kin_plugins.end(); ++group_it)
  {
    auto group_name = group_it->first.as<std::string>();
    auto plugins = group_it->second["plugins"];
    for (auto solver_it = plugins.begin(); solver_it != plugins.end(); ++solver_it)
    {
      YAML::Node plugin = solver_it->second;
      auto solver_name = solver_it->first.as<std::string>();

      tesseract::common::PluginInfo info;
      info.class_name = plugin["class"].as<std::string>();
      info.config = plugin["config"];

      InverseKinematics::UPtr kin;
      if (group_name == "iiwa_manipulator")
        kin = factory.createInvKin(group_name, solver_name, *iiwa_scene_graph, iiwa_scene_state);
      else if (group_name == "abb_manipulator")
        kin = factory.createInvKin(group_name, solver_name, *abb_scene_graph, abb_scene_state);
      else if (group_name == "ur_manipulator")
        kin = factory.createInvKin(group_name, solver_name, *ur_scene_graph, ur_scene_state);
      else if (group_name == "rop_manipulator")
        kin = factory.createInvKin(group_name, solver_name, *rop_scene_graph, rop_scene_state);
      else if (group_name == "rep_manipulator")
        kin = factory.createInvKin(group_name, solver_name, *rep_scene_graph, rep_scene_state);

      EXPECT_TRUE(kin != nullptr);
    }
  }

  factory.saveConfig(std::filesystem::path(tesseract::common::getTempPath()) / "kinematic_plugins_export.yaml");
}

TEST(TesseractKinematicsFactoryUnit, KDL_OPW_UR_ROP_REP_PluginTest)  // NOLINT
{
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path config_path = file_path.parent_path() / "kinematic_plugins.yaml";
  runKinematicsFactoryTest(config_path);

  std::filesystem::path export_config_path = std::filesystem::path(tesseract::common::getTempPath()) / "kinema"
                                                                                                       "tic_"
                                                                                                       "plugin"
                                                                                                       "s_"
                                                                                                       "export"
                                                                                                       ".yaml";
  runKinematicsFactoryTest(export_config_path);
}

TEST(TesseractKinematicsFactoryUnit, InvalidDiscoveryMetadataFailsBeforeLibraryLoad)  // NOLINT
{
  const std::string config = R"(
kinematic_plugins:
  search_paths: /tmp/plugins
  search_libraries: [library_that_does_not_exist]
)";

  tesseract::common::GeneralResourceLocator locator;
  try
  {
    KinematicsPluginFactory factory(config, locator);
    FAIL() << "Expected plugin discovery validation to fail";
  }
  catch (const std::runtime_error& error)
  {
    const std::string message = error.what();
    EXPECT_NE(message.find("Plugin discovery validation failed"), std::string::npos);
    EXPECT_NE(message.find("search_paths"), std::string::npos);
  }
}

TEST(TesseractKinematicsFactoryUnit, RopRepFactoryMissingPositionerJointUnit)  // NOLINT
{
  // InvKinFactory::create propagates implementation failures. The ROP and REP factories fail with
  // "positioner sample resolution missing joint" when the sample_res_map has the correct count but
  // contains joint names that do not match the fwd_kin positioner joint ids. The sample names must
  // still refer to real scene-graph joints (to pass the earlier getJoint check), so abb-manipulator
  // joints are used while the positioner fwd_kin reports the positioner_joint_* ids.
  tesseract::common::GeneralResourceLocator locator;
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path config_path = file_path.parent_path() / "kinematic_plugins.yaml";
  KinematicsPluginFactory factory(config_path, locator);

  const char* rop_config = R"(
manipulator_reach: 2.0
positioner_sample_resolution:
  - name: joint_1
    value: 0.1
positioner:
  class: KDLFwdKinChainFactory
  config:
    base_link: positioner_base_link
    tip_link: positioner_tool0
manipulator:
  class: OPWInvKinFactory
  config:
    base_link: base_link
    tip_link: tool0
    params:
      a1: 0.100
      a2: -0.135
      b: 0.00
      c1: 0.615
      c2: 0.705
      c3: 0.755
      c4: 0.086
      offsets: [0, 0, -1.57079632679, 0, 0, 0]
      sign_corrections: [1, 1, 1, 1, 1, 1]
)";

  const char* rep_config = R"(
manipulator_reach: 2.0
positioner_sample_resolution:
  - name: joint_1
    value: 0.1
  - name: joint_2
    value: 0.1
positioner:
  class: KDLFwdKinChainFactory
  config:
    base_link: positioner_base_link
    tip_link: positioner_tool0
manipulator:
  class: OPWInvKinFactory
  config:
    base_link: base_link
    tip_link: tool0
    params:
      a1: 0.100
      a2: -0.135
      b: 0.00
      c1: 0.615
      c2: 0.705
      c3: 0.755
      c4: 0.086
      offsets: [0, 0, -1.57079632679, 0, 0, 0]
      sign_corrections: [1, 1, 1, 1, 1, 1]
)";

  {
    auto rop_sg = getSceneGraphABBOnPositioner(locator);
    tesseract::scene_graph::KDLStateSolver ss(*rop_sg);
    auto state = ss.getState();

    const ROPInvKinFactory rop_factory;
    const InvKinFactory& inv_kin_factory = rop_factory;
    EXPECT_ANY_THROW(inv_kin_factory.create("ROPInvKin", *rop_sg, state, factory, YAML::Load(rop_config)));  // NOLINT
  }

  {
    auto rep_sg = getSceneGraphABBExternalPositioner(locator);
    tesseract::scene_graph::KDLStateSolver ss(*rep_sg);
    auto state = ss.getState();

    const REPInvKinFactory rep_factory;
    const InvKinFactory& inv_kin_factory = rep_factory;
    EXPECT_ANY_THROW(inv_kin_factory.create("REPInvKin", *rep_sg, state, factory, YAML::Load(rep_config)));  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, RopRepFactoryCreatePropagatesConstructionFailureUnit)  // NOLINT
{
  // InvKinFactory::create propagates implementation failures. Neither factory checks that
  // 'manipulator_reach' is positive, but both solver constructors reject it, so a reach of zero is
  // a config that parses and builds both sub-solvers before construction fails.
  tesseract::common::GeneralResourceLocator locator;
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path config_path = file_path.parent_path() / "kinematic_plugins.yaml";
  KinematicsPluginFactory factory(config_path, locator);

  const char* manipulator_config = R"(
  class: OPWInvKinFactory
  config:
    base_link: base_link
    tip_link: tool0
    params:
      a1: 0.100
      a2: -0.135
      b: 0.00
      c1: 0.615
      c2: 0.705
      c3: 0.755
      c4: 0.086
      offsets: [0, 0, -1.57079632679, 0, 0, 0]
      sign_corrections: [1, 1, 1, 1, 1, 1]
)";

  const std::string rop_config = std::string(R"(
manipulator_reach: 0.0
positioner_sample_resolution:
  - name: positioner_joint_1
    value: 0.1
positioner:
  class: KDLFwdKinChainFactory
  config:
    base_link: positioner_base_link
    tip_link: positioner_tool0
manipulator:)") + manipulator_config;

  const std::string rep_config = std::string(R"(
manipulator_reach: 0.0
positioner_sample_resolution:
  - name: positioner_joint_1
    value: 0.1
  - name: positioner_joint_2
    value: 0.1
positioner:
  class: KDLFwdKinChainFactory
  config:
    base_link: positioner_base_link
    tip_link: positioner_tool0
manipulator:)") + manipulator_config;

  {
    auto rop_sg = getSceneGraphABBOnPositioner(locator);
    tesseract::scene_graph::KDLStateSolver ss(*rop_sg);
    auto state = ss.getState();

    const ROPInvKinFactory rop_factory;
    const InvKinFactory& inv_kin_factory = rop_factory;
    EXPECT_ANY_THROW(inv_kin_factory.create("ROPInvKin", *rop_sg, state, factory, YAML::Load(rop_config)));  // NOLINT
  }

  {
    auto rep_sg = getSceneGraphABBExternalPositioner(locator);
    tesseract::scene_graph::KDLStateSolver ss(*rep_sg);
    auto state = ss.getState();

    const REPInvKinFactory rep_factory;
    const InvKinFactory& inv_kin_factory = rep_factory;
    EXPECT_ANY_THROW(inv_kin_factory.create("REPInvKin", *rep_sg, state, factory, YAML::Load(rep_config)));  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, KdlFactoryCreatePropagatesConstructionFailureUnit)  // NOLINT
{
  // FwdKinFactory::create and InvKinFactory::create propagate implementation failures. The KDL
  // solvers require a scene graph that is a tree, and an unparented link makes the iiwa graph fail
  // that check while base_link and tool0 stay valid links -- so the config parses and the solver
  // constructor is what fails. The KDL factories ignore the scene state, so a default one is passed.
  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphIIWA(locator);
  scene_graph->addLink(tesseract::scene_graph::Link("unparented_link"));
  ASSERT_FALSE(scene_graph->isTree());

  const tesseract::scene_graph::SceneState scene_state;
  const KinematicsPluginFactory plugin_factory;
  YAML::Node config = YAML::Load(R"(base_link: base_link
tip_link: tool0)");

  {
    const KDLFwdKinChainFactory kdl_factory;
    const FwdKinFactory& factory = kdl_factory;
    EXPECT_ANY_THROW(factory.create("KDLFwdKinChain", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }

  {
    const KDLInvKinChainLMAFactory kdl_factory;
    const InvKinFactory& factory = kdl_factory;
    EXPECT_ANY_THROW(factory.create("KDLInvKinChainLMA", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }

  {
    const KDLInvKinChainNRFactory kdl_factory;
    const InvKinFactory& factory = kdl_factory;
    EXPECT_ANY_THROW(factory.create("KDLInvKinChainNR", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }

  {
    const KDLInvKinChainNR_JLFactory kdl_factory;
    const InvKinFactory& factory = kdl_factory;
    EXPECT_ANY_THROW(
        factory.create("KDLInvKinChainNR_JL", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, FactoryCreateAggregatesSchemaValidationErrors)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  const auto scene_graph = getSceneGraphIIWA(locator);
  const tesseract::scene_graph::SceneState scene_state;
  const KinematicsPluginFactory plugin_factory;
  const KDLInvKinChainLMAFactory factory;
  const YAML::Node config = YAML::Load(R"(base_link: ""
task_weights: [1, 2]
unknown: true)");

  try
  {
    static_cast<void>(factory.create("KDLInvKinChainLMA", *scene_graph, scene_state, plugin_factory, config));
    FAIL() << "Expected schema validation to fail";
  }
  catch (const tesseract::common::PropertyTreeValidationError& exception)
  {
    EXPECT_GE(exception.errors().size(), 4);
    const std::string message = exception.what();
    EXPECT_NE(message.find("base_link"), std::string::npos);
    EXPECT_NE(message.find("tip_link"), std::string::npos);
    EXPECT_NE(message.find("task_weights"), std::string::npos);
    EXPECT_NE(message.find("unknown"), std::string::npos);
  }
}

TEST(TesseractKinematicsFactoryUnit, OpwUrFactoryCreatePropagatesConstructionFailureUnit)  // NOLINT
{
  // InvKinFactory::create propagates implementation failures. Both solvers only support six
  // joints, and the iiwa base_link -> tool0 path has seven, so getShortestPath succeeds and the
  // solver constructor is what fails. Both factories ignore the scene state, so a default one is
  // passed.
  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphIIWA(locator);
  ASSERT_EQ(scene_graph->getShortestPath("base_link", "tool0").active_joints.size(), 7);

  const tesseract::scene_graph::SceneState scene_state;
  const KinematicsPluginFactory plugin_factory;

  {
    YAML::Node config = YAML::Load(R"(base_link: base_link
tip_link: tool0
params:
  a1: 0.100
  a2: -0.135
  b: 0.00
  c1: 0.615
  c2: 0.705
  c3: 0.755
  c4: 0.086)");

    const OPWInvKinFactory opw_factory;
    const InvKinFactory& factory = opw_factory;
    EXPECT_ANY_THROW(factory.create("OPWInvKin", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }

  {
    YAML::Node config = YAML::Load(R"(base_link: base_link
tip_link: tool0
model: UR10)");

    const URInvKinFactory ur_factory;
    const InvKinFactory& factory = ur_factory;
    EXPECT_ANY_THROW(factory.create("URInvKin", *scene_graph, scene_state, plugin_factory, config));  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, PluginFactorAPIUnit)  // NOLINT
{
  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  KinematicsPluginFactory factory;
  EXPECT_FALSE(factory.getSearchPaths().empty());
  EXPECT_EQ(factory.getSearchPaths().size(), 1);
  EXPECT_FALSE(factory.getSearchLibraries().empty());
  EXPECT_EQ(factory.getSearchLibraries().size(), 4);
  EXPECT_EQ(factory.getFwdKinPlugins().size(), 0);
  EXPECT_EQ(factory.getInvKinPlugins().size(), 0);

  factory.addSearchPath("/usr/local/lib");
  EXPECT_EQ(factory.getSearchPaths().size(), 2);
  EXPECT_EQ(factory.getSearchLibraries().size(), 4);

  factory.addSearchLibrary("tesseract_collision");
  EXPECT_EQ(factory.getSearchPaths().size(), 2);
  EXPECT_EQ(factory.getSearchLibraries().size(), 5);

  {
    std::map<std::string, tesseract::common::PluginInfoContainer> map = factory.getFwdKinPlugins();
    EXPECT_TRUE(map.find("manipulator") == map.end());

    tesseract::common::PluginInfo pi;
    pi.class_name = "KDLFwdKin";
    factory.addFwdKinPlugin("manipulator", "KDLFwdKin", pi);
    EXPECT_EQ(factory.getFwdKinPlugins().size(), 1);

    map = factory.getFwdKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_TRUE(map.at("manipulator").plugins.find("KDLFwdKin") != map.at("manipulator").plugins.end());
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 1);
    EXPECT_EQ(factory.getDefaultFwdKinPlugin("manipulator"), "KDLFwdKin");

    tesseract::common::PluginInfo pi2;
    pi2.class_name = "KDLFwdKin";
    factory.addFwdKinPlugin("manipulator", "default", pi2);
    EXPECT_EQ(factory.getFwdKinPlugins().size(), 1);

    map = factory.getFwdKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_TRUE(map.at("manipulator").plugins.find("default") != map.at("manipulator").plugins.end());
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 2);
    EXPECT_EQ(factory.getDefaultFwdKinPlugin("manipulator"), "KDLFwdKin");
    factory.setDefaultFwdKinPlugin("manipulator", "default");
    EXPECT_EQ(factory.getDefaultFwdKinPlugin("manipulator"), "default");

    EXPECT_ANY_THROW(factory.setDefaultFwdKinPlugin("group_does_not_exist", "default"));       // NOLINT
    EXPECT_ANY_THROW(factory.setDefaultFwdKinPlugin("manipulator", "solver_does_not_exist"));  // NOLINT
    EXPECT_ANY_THROW(factory.removeFwdKinPlugin(
        "group_does_not_exist",
        "default"));  // NOLINTEXPECT_ANY_THROW(factory.removeFwdKinPlugin("group_does_not_exist",
                      // "default")); // NOLINT
    EXPECT_ANY_THROW(factory.removeFwdKinPlugin("manipulator", "solver_does_not_exist"));  // NOLINT
    EXPECT_TRUE(factory.createFwdKin("group_does_not_exist", "default", *scene_graph, scene_state) == nullptr);
    EXPECT_TRUE(factory.createFwdKin("manipulator", "solver_does_not_exist", *scene_graph, scene_state) == nullptr);

    factory.removeFwdKinPlugin("manipulator", "default");

    map = factory.getFwdKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_EQ(factory.getFwdKinPlugins().size(), 1);
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 1);
    // The default was removed so it should now be the first solver
    EXPECT_EQ(factory.getDefaultFwdKinPlugin("manipulator"), "KDLFwdKin");
  }

  {
    std::map<std::string, tesseract::common::PluginInfoContainer> map = factory.getInvKinPlugins();
    EXPECT_TRUE(map.find("manipulator") == map.end());

    tesseract::common::PluginInfo pi;
    pi.class_name = "KDLInvKin";
    factory.addInvKinPlugin("manipulator", "KDLInvKin", pi);
    EXPECT_EQ(factory.getInvKinPlugins().size(), 1);

    map = factory.getInvKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_TRUE(map.at("manipulator").plugins.find("KDLInvKin") != map.at("manipulator").plugins.end());
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 1);
    EXPECT_EQ(factory.getDefaultInvKinPlugin("manipulator"), "KDLInvKin");

    tesseract::common::PluginInfo pi2;
    pi2.class_name = "KDLInvKin";
    factory.addInvKinPlugin("manipulator", "default", pi2);
    EXPECT_EQ(factory.getInvKinPlugins().size(), 1);

    map = factory.getInvKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_TRUE(map.at("manipulator").plugins.find("default") != map.at("manipulator").plugins.end());
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 2);
    EXPECT_EQ(factory.getDefaultInvKinPlugin("manipulator"), "KDLInvKin");
    factory.setDefaultInvKinPlugin("manipulator", "default");
    EXPECT_EQ(factory.getDefaultInvKinPlugin("manipulator"), "default");

    EXPECT_ANY_THROW(factory.setDefaultInvKinPlugin("group_does_not_exist", "default"));       // NOLINT
    EXPECT_ANY_THROW(factory.setDefaultInvKinPlugin("manipulator", "solver_does_not_exist"));  // NOLINT
    EXPECT_ANY_THROW(factory.removeInvKinPlugin("group_does_not_exist", "default"));           // NOLINT
    EXPECT_ANY_THROW(factory.removeInvKinPlugin("manipulator", "solver_does_not_exist"));      // NOLINT
    EXPECT_TRUE(factory.createInvKin("group_does_not_exist", "default", *scene_graph, scene_state) == nullptr);
    EXPECT_TRUE(factory.createInvKin("manipulator", "solver_does_not_exist", *scene_graph, scene_state) == nullptr);

    factory.removeInvKinPlugin("manipulator", "default");

    map = factory.getInvKinPlugins();
    EXPECT_TRUE(map.find("manipulator") != map.end());
    EXPECT_EQ(factory.getInvKinPlugins().size(), 1);
    EXPECT_EQ(map.find("manipulator")->second.plugins.size(), 1);
    // The default was removed so it should now be the first solver
    EXPECT_EQ(factory.getDefaultInvKinPlugin("manipulator"), "KDLInvKin");
  }
}

TEST(TesseractKinematicsFactoryUnit, RemoveLastFwdKinPluginRemovesGroupUnit)  // NOLINT
{
  KinematicsPluginFactory factory;
  tesseract::common::PluginInfo pi;
  pi.class_name = "KDLFwdKin";

  factory.addFwdKinPlugin("new_group", "only_solver", pi);
  factory.setDefaultFwdKinPlugin("new_group", "only_solver");

  auto map = factory.getFwdKinPlugins();
  EXPECT_EQ(map.at("new_group").plugins.size(), 1);
  EXPECT_EQ(map.at("new_group").default_plugin, "only_solver");

  factory.removeFwdKinPlugin("new_group", "only_solver");
  map = factory.getFwdKinPlugins();
  EXPECT_TRUE(map.find("new_group") == map.end());
}

TEST(TesseractKinematicsFactoryUnit, RemoveLastInvKinPluginRemovesGroupUnit)  // NOLINT
{
  KinematicsPluginFactory factory;
  tesseract::common::PluginInfo pi;
  pi.class_name = "KDLInvKin";

  factory.addInvKinPlugin("new_group", "only_solver", pi);
  factory.setDefaultInvKinPlugin("new_group", "only_solver");

  auto map = factory.getInvKinPlugins();
  EXPECT_EQ(map.at("new_group").plugins.size(), 1);
  EXPECT_EQ(map.at("new_group").default_plugin, "only_solver");

  factory.removeInvKinPlugin("new_group", "only_solver");
  map = factory.getInvKinPlugins();
  EXPECT_TRUE(map.find("new_group") == map.end());
}

TEST(TesseractKinematicsFactoryUnit, LoadKinematicsPluginInfoUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: OPWInvKin
               plugins:
                 OPWInvKin:
                   class: OPWInvKinFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     params:
                       a1: 0.100
                       a2: -0.135
                       b: 0.00
                       c1: 0.615
                       c2: 0.705
                       c3: 0.755
                       c4: 0.086
                       offsets: [0, 0, -1.57079632679, 0, 0, 0]
                       sign_corrections: [1, 1, 1, -1, 1, 1])";

  {  // missing entry
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"];
    plugin.remove("OPWInvKin");

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "OPWInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // missing class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin.remove("class");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing default (which is allowed)
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin.remove("default");

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "OPWInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadIKFastKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string = std::string(R"(kinematic_plugins:
           search_paths:
             - )") + std::string(PLUGIN_DIR) +
                            R"(
           search_libraries:
             - tesseract_kinematics_ikfast_abb_irb2400
           inv_kin_plugins:
             manipulator:
               default: AbbIRB2400IKFast
               plugins:
                 AbbIRB2400IKFast:
                   class: AbbIRB2400Kinematics
                   config:
                     base_link: base_link
                     tip_link: tool0
                     n_joints: 6)";

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "AbbIRB2400IKFast", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "AbbIRB2400IKFast");
  }
  {  // AbbIRB2400IKFast missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["AbbIRB2400IKFast"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // AbbIRB2400IKFast missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["AbbIRB2400IKFast"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // AbbIRB2400IKFast missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["AbbIRB2400IKFast"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }

  yaml_string = std::string(R"(kinematic_plugins:
           search_paths:
             - )") +
                std::string(PLUGIN_DIR) + R"(
           search_libraries:
             - tesseract_kinematics_ikfast_abb_irb2400
           inv_kin_plugins:
             manipulator:
               default: AbbIRB2400IKFast
               plugins:
                 AbbIRB2400IKFast:
                   class: AbbIRB2400Kinematics
                   config:
                     base_link: base_link
                     tip_link: tool0
                     n_joints: 6
                     free_joint_states:
                       - [])";

  {
    EXPECT_THROW(KinematicsPluginFactory factory(yaml_string, locator), std::runtime_error);  // NOLINT
  }
  /** @todo Add test to test IKFast with free joints */
}

TEST(TesseractKinematicsFactoryUnit, LoadOPWKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: OPWInvKin
               plugins:
                 OPWInvKin:
                   class: OPWInvKinFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     params:
                       a1: 0.100
                       a2: -0.135
                       b: 0.00
                       c1: 0.615
                       c2: 0.705
                       c3: 0.755
                       c4: 0.086
                       offsets: [0, 0, -1.57079632679, 0, 0, 0]
                       sign_corrections: [1, 1, 1, -1, 1, 1])";

  KinematicsPluginFactory factory(yaml_string, locator);
  auto inv_kin = factory.createInvKin("manipulator", "OPWInvKin", *scene_graph, scene_state);
  EXPECT_TRUE(inv_kin != nullptr);
  EXPECT_EQ(inv_kin->getSolverName(), "OPWInvKin");

  {  // missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing params
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"].remove("params");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing a1
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("a1");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing a2
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("a2");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing b
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("b");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing c1
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("c1");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing c2
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("c2");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing c3
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("c3");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing c4
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("c4");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing offset is allowed
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("offset");

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "OPWInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
  }
  {  // missing sign_corrections is allowed
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"].remove("sign_corrections");

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "OPWInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
  }

  {  // invalid a1
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["a1"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid a2
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["a2"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid b
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["b"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid c1
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["c1"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid c2
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["c2"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid c3
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["c3"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid c4
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["c4"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid offset
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["offsets"][0] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid offset size
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["offsets"].push_back(0);

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid sign_corrections
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["sign_corrections"][0] = "a";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid sign_corrections
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["sign_corrections"][0] = 5;

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid sign_corrections size
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["OPWInvKin"];
    plugin["config"]["params"]["sign_corrections"].push_back(0);

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadURKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphUR(UR10Parameters, 0.220941, -0.1719);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_model_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: URInvKin
               plugins:
                 URInvKin:
                   class: URInvKinFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     model: UR10)";

  std::string yaml_params_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: URInvKin
               plugins:
                 URInvKin:
                   class: URInvKinFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     params:
                       d1: 0.1273
                       a2: -0.612
                       a3: -0.5723
                       d4: 0.163941
                       d5: 0.1157
                       d6: 0.0922)";

  {  // Test loading UR10
    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading UR10e
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "UR10e";

    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading UR5
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "UR5";

    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading UR5e
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "UR5e";

    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading UR3
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "UR3";

    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading UR3e
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "UR3e";

    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // Test loading custom UR parameters
    KinematicsPluginFactory factory(yaml_model_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "URInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "URInvKin");
  }
  {  // invalid ur model
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"]["config"]["model"] = "DoesNotE"
                                                                                                              "xist";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing model and params
    YAML::Node config = tesseract::common::loadYamlString(yaml_model_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"].remove("model");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing model and params
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"].remove("params");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing d1
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("d1");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing a2
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("a2");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing a3
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("a3");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing d4
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("d4");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing d5
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("d5");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing d6
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"].remove("d6");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid d1
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["d1"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid a2
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["a2"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid a3
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["a3"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid d4
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["d4"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid d5
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["d5"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // invalid d6
    YAML::Node config = tesseract::common::loadYamlString(yaml_params_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["URInvKin"];
    plugin["config"]["params"]["d6"] = "abcd";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadREPKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABBExternalPositioner(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: REPInvKin
               plugins:
                 REPInvKin:
                   class: REPInvKinFactory
                   config:
                     manipulator_reach: 2.0
                     positioner_sample_resolution:
                       - name: positioner_joint_1
                         value: 0.1
                         min: -1.0
                         max: 1.0
                       - name: positioner_joint_2
                         value: 0.1
                     positioner:
                       class: KDLFwdKinChainFactory
                       config:
                         base_link: positioner_base_link
                         tip_link: positioner_tool0
                     manipulator:
                       class: OPWInvKinFactory
                       config:
                         base_link: base_link
                         tip_link: tool0
                         params:
                           a1: 0.100
                           a2: -0.135
                           b: 0.00
                           c1: 0.615
                           c2: 0.705
                           c3: 0.755
                           c4: 0.086
                           offsets: [0, 0, -1.57079632679, 0, 0, 0]
                           sign_corrections: [1, 1, 1, 1, 1, 1])";

  KinematicsPluginFactory factory(yaml_string, locator);
  auto inv_kin = factory.createInvKin("manipulator", "REPInvKin", *scene_graph, scene_state);
  EXPECT_TRUE(inv_kin != nullptr);
  EXPECT_EQ(inv_kin->getSolverName(), "REPInvKin");

  {  // Invalid positioner sample resolution joint name
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["name"] = "joint_does_not_exist";

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "REPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint min
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["min"] = -10000;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "REPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint max
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["max"] = 10000;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "REPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint max is less than min
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["min"] = 0.6;
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["max"] = 0.3;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "REPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]["positioner"]["clas"
                                                                                                                  "s"] =
        "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // Invalid manipulator class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"]["config"]["manipulator"]
          ["class"] = "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator_reach
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"].remove("manipulator_reach");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"].remove("positioner_sample_resolution");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution entry name
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"]["positioner_sample_resolution"][0].remove("name");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution entry value
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"]["positioner_sample_resolution"][0].remove("value");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"].remove("positioner");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner entry class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"]["positioner"].remove("class");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"].remove("manipulator");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator entry class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["REPInvKin"];
    plugin["config"]["manipulator"].remove("class");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadCalibratedKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: CalibratedInvKin
               plugins:
                 CalibratedInvKin:
                   class: CalibratedInvKinFactory
                   config:
                     nominal:
                       class: OPWInvKinFactory
                       config:
                         base_link: base_link
                         tip_link: tool0
                         params:
                           a1: 0.100
                           a2: -0.135
                           b: 0.00
                           c1: 0.615
                           c2: 0.705
                           c3: 0.755
                           c4: 0.085
                           offsets: [0, 0, -1.57079632679, 0, 0, 0]
                           sign_corrections: [1, 1, 1, 1, 1, 1]
                     calibrated:
                       class: KDLFwdKinChainFactory
                       config:
                         base_link: base_link
                         tip_link: tool0
                     max_iterations: 7
                     position_tolerance: 1.0e-7
                     orientation_tolerance: 2.0e-7
                     damping: 1.0e-8
                     max_joint_displacement: 0.05)";

  const auto plugin_path = [](YAML::Node& config) {
    return config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["CalibratedInvKin"];
  };

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "CalibratedInvKin", *scene_graph, scene_state);
    ASSERT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "CalibratedInvKin");
    EXPECT_EQ(inv_kin->numJoints(), 6);

    const auto* calibrated = dynamic_cast<const CalibratedInvKin*>(inv_kin.get());
    ASSERT_TRUE(calibrated != nullptr);
    EXPECT_EQ(calibrated->getConfig().max_iterations, 7);
    EXPECT_DOUBLE_EQ(calibrated->getConfig().position_tolerance, 1.0e-7);
    EXPECT_DOUBLE_EQ(calibrated->getConfig().orientation_tolerance, 2.0e-7);
    EXPECT_DOUBLE_EQ(calibrated->getConfig().damping, 1.0e-8);
    EXPECT_DOUBLE_EQ(calibrated->getConfig().max_joint_displacement, 0.05);
  }
  {  // Refinement parameters are optional
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    YAML::Node plugin_config = plugin_path(config)["config"];
    for (const auto* key :
         { "max_iterations", "position_tolerance", "orientation_tolerance", "damping", "max_joint_displacement" })
      plugin_config.remove(key);

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "CalibratedInvKin", *scene_graph, scene_state);
    ASSERT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(dynamic_cast<const CalibratedInvKin&>(*inv_kin).getConfig().max_iterations, 10);
  }
  {  // Calibrated chain does not end at the nominal tip link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    plugin_path(config)["config"]["calibrated"]["config"]["tip_link"] = "link_6";

    KinematicsPluginFactory factory(config, locator);
    EXPECT_TRUE(factory.createInvKin("manipulator", "CalibratedInvKin", *scene_graph, scene_state) == nullptr);
  }
  {  // Invalid tolerance
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    plugin_path(config)["config"]["position_tolerance"] = 0.0;

    KinematicsPluginFactory factory(config, locator);
    EXPECT_TRUE(factory.createInvKin("manipulator", "CalibratedInvKin", *scene_graph, scene_state) == nullptr);
  }
  {  // Invalid nominal class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    plugin_path(config)["config"]["nominal"]["class"] = "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // Invalid calibrated class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    plugin_path(config)["config"]["calibrated"]["class"] = "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // Missing nominal
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    plugin_path(config)["config"].remove("nominal");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadROPKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABBOnPositioner(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           inv_kin_plugins:
             manipulator:
               default: ROPInvKin
               plugins:
                 ROPInvKin:
                   class: ROPInvKinFactory
                   config:
                     manipulator_reach: 2.0
                     positioner_sample_resolution:
                       - name: positioner_joint_1
                         value: 0.1
                         min: -1.0
                         max: 1.0
                     positioner:
                       class: KDLFwdKinChainFactory
                       config:
                         base_link: positioner_base_link
                         tip_link: positioner_tool0
                     manipulator:
                       class: OPWInvKinFactory
                       config:
                         base_link: base_link
                         tip_link: tool0
                         params:
                           a1: 0.100
                           a2: -0.135
                           b: 0.00
                           c1: 0.615
                           c2: 0.705
                           c3: 0.755
                           c4: 0.086
                           offsets: [0, 0, -1.57079632679, 0, 0, 0]
                           sign_corrections: [1, 1, 1, 1, 1, 1])";

  KinematicsPluginFactory factory(yaml_string, locator);
  auto inv_kin = factory.createInvKin("manipulator", "ROPInvKin", *scene_graph, scene_state);
  EXPECT_TRUE(inv_kin != nullptr);
  EXPECT_EQ(inv_kin->getSolverName(), "ROPInvKin");

  {  // Invalid positioner sample resolution joint name
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["name"] = "joint_does_not_exist";

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "ROPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint min
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["min"] = -10000;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "ROPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint max
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["max"] = 10000;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "ROPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner sample resolution joint max is less than min
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["min"] = 0.6;
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]
          ["positioner_sample_resolution"][0]["max"] = 0.3;

    KinematicsPluginFactory factory(config, locator);
    auto inv_kin = factory.createInvKin("manipulator", "ROPInvKin", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin == nullptr);
  }
  {  // Invalid positioner class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]["positioner"]["clas"
                                                                                                                  "s"] =
        "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // Invalid manipulator class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"]["config"]["manipulator"]
          ["class"] = "DoesNotExistFactory";

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator_reach
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"].remove("manipulator_reach");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"].remove("positioner_sample_resolution");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution entry name
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"]["positioner_sample_resolution"][0].remove("name");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner_sample_resolution entry value
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"]["positioner_sample_resolution"][0].remove("value");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"].remove("positioner");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing positioner entry class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"]["positioner"].remove("class");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"].remove("manipulator");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // missing manipulator entry class
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["ROPInvKin"];
    plugin["config"]["manipulator"].remove("class");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

TEST(TesseractKinematicsFactoryUnit, LoadKDLKinematicsUnit)  // NOLINT
{
  using namespace tesseract::scene_graph;

  tesseract::common::GeneralResourceLocator locator;
  tesseract::scene_graph::SceneGraph::UPtr scene_graph = getSceneGraphABB(locator);
  tesseract::scene_graph::KDLStateSolver state_solver(*scene_graph);
  tesseract::scene_graph::SceneState scene_state = state_solver.getState();

  std::string yaml_string =
      R"(kinematic_plugins:
           fwd_kin_plugins:
             manipulator:
               default: KDLFwdKinChain
               plugins:
                 KDLFwdKinChain:
                   class: KDLFwdKinChainFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
           inv_kin_plugins:
             manipulator:
               default: KDLInvKinChainLMA
               plugins:
                 KDLInvKinChainLMA:
                   class: KDLInvKinChainLMAFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                 KDLInvKinChainNR:
                   class: KDLInvKinChainNRFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                 KDLInvKinChainNR_JL:
                   class: KDLInvKinChainNR_JLFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                 KDLInvKinChainLMA_AllParams:
                   class: KDLInvKinChainLMAFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     task_weights: [1, 1, 1, 0.1, 0.1, 0.1]
                     eps: 1e-5
                     max_iterations: 500
                     eps_joints: 1e-15
                 KDLInvKinChainNR_AllParams:
                   class: KDLInvKinChainNRFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     velocity_eps: 0.00001
                     velocity_iterations: 150
                     position_eps: 1e-6
                     position_iterations: 100
                 KDLInvKinChainNR_JL_AllParams:
                   class: KDLInvKinChainNR_JLFactory
                   config:
                     base_link: base_link
                     tip_link: tool0
                     velocity_eps: 0.00001
                     velocity_iterations: 150
                     position_eps: 1e-6
                     position_iterations: 100)";

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto fwd_kin = factory.createFwdKin("manipulator", "KDLFwdKinChain", *scene_graph, scene_state);
    EXPECT_TRUE(fwd_kin != nullptr);
    EXPECT_EQ(fwd_kin->getSolverName(), "KDLFwdKinChain");
  }

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "KDLInvKinChainLMA", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "KDLInvKinChainLMA");
  }

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "KDLInvKinChainNR", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "KDLInvKinChainNR");
  }

  {
    KinematicsPluginFactory factory(yaml_string, locator);
    auto inv_kin = factory.createInvKin("manipulator", "KDLInvKinChainNR_JL", *scene_graph, scene_state);
    EXPECT_TRUE(inv_kin != nullptr);
    EXPECT_EQ(inv_kin->getSolverName(), "KDLInvKinChainNR_JL");
  }

  {  // KDLFwdKinChain missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["fwd_kin_plugins"]["manipulator"]["plugins"]["KDLFwdKinChain"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainLMA missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainLMA"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR_JL missing config
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR_JL"];
    plugin.remove("config");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLFwdKinChain missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["fwd_kin_plugins"]["manipulator"]["plugins"]["KDLFwdKinChain"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainLMA missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainLMA"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR_JL missing base_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR_JL"];
    plugin["config"].remove("base_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLFwdKinChain missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["fwd_kin_plugins"]["manipulator"]["plugins"]["KDLFwdKinChain"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainLMA missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainLMA"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
  {  // KDLInvKinChainNR_JL missing tip_link
    YAML::Node config = tesseract::common::loadYamlString(yaml_string, locator);
    auto plugin = config["kinematic_plugins"]["inv_kin_plugins"]["manipulator"]["plugins"]["KDLInvKinChainNR_JL"];
    plugin["config"].remove("tip_link");

    EXPECT_THROW(KinematicsPluginFactory factory(config, locator), std::runtime_error);  // NOLINT
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
