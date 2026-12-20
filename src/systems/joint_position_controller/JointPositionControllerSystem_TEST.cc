/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */

#include "JointPositionController.hh"

#include <chrono>

#include <gtest/gtest.h>

#include <sdf/Plugin.hh>

#include <gz/transport/parameters/Registry.hh>


#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/components/JointForceCmd.hh"
#include "gz/sim/components/JointPosition.hh"

#include "helpers/UnitTestUtil.hh"

using namespace gz;
using namespace sim;
using namespace systems;
using namespace test;

/// \brief Test topic name resolution for JointPositionController system
/// \param[in] _sdfString The SDF string to load
/// \param[in] _expectedTopicNames The expected resolved topic names
void TestTopicNames(const std::string &_sdfString,
  const JointPositionController::TopicNames &_expectedTopicNames)
{
  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;
  sdf::Plugin pluginSdf;

  LoadModelContext(_sdfString, ecm, eventMgr, modelEntity, pluginSdf);

  JointPositionController plugin;
  plugin.Configure(modelEntity, pluginSdf.Element(), ecm, eventMgr);

  const auto topics = plugin.ResolvedTopicNames();

  EXPECT_EQ(topics.cmdTopic, _expectedTopicNames.cmdTopic);
}

TEST(JointPositionControllerTest, AbsoluteTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>/test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "/test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, RelativeTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, DefaultTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>false</use_actuator_msg>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>true</use_actuator_msg>
            <actuator_number>1</actuator_number>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "ns/actuators";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, CustomTopicNamesWithoutNs)
{
  // Verify that explicitly configured topic names remain unchanged when no
  // namespace is specified.
  // Incomplete sdf, only used to test topic resolution behavior
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <topic>test_cmd_pos</topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "test_cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, DefaultTopicNamesWithoutNs)
{
  // Verify that the original default topic names are preserved when no
  // namespace is specified.
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>false</use_actuator_msg>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic =
    "/model/joint_position_controller/joint/test_joint/0/cmd_pos";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <use_actuator_msg>true</use_actuator_msg>
            <actuator_number>1</actuator_number>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "/actuators";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, SubTopicNames)
{
  // Incomplete sdf, only used to test topic resolution behavior
  std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller' namespace='ns'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <sub_topic>/sub_topic</sub_topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  JointPositionController::TopicNames expectedTopicNames;
  expectedTopicNames.cmdTopic = "ns/sub_topic";
  TestTopicNames(sdfString, expectedTopicNames);

  // Incomplete sdf, only used to test topic resolution behavior
  sdfString = R"(
    <sdf version='1.10'>
      <world name='joint_position_controller_test_world'>
        <model name='joint_position_controller'>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>test_joint</joint_name>
            <sub_topic>/sub_topic</sub_topic>
          </plugin>
        </model>
      </world>
    </sdf>)";

  expectedTopicNames.cmdTopic = "/model/joint_position_controller/sub_topic";
  TestTopicNames(sdfString, expectedTopicNames);
}

TEST(JointPositionControllerTest, SharedPidAdvancesOncePerStep)
{
  using namespace std::chrono_literals;
  const std::string sdfString = R"(
    <sdf version='1.10'>
      <world name='world'>
        <model name='model'>
          <link name='base'/>
          <link name='left'/>
          <link name='right'/>
          <joint name='j1' type='revolute'>
            <parent>base</parent><child>left</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>
          <joint name='j2' type='revolute'>
            <parent>base</parent><child>right</child>
            <axis><xyz>0 0 1</xyz></axis>
          </joint>
          <plugin name='gz::sim::systems::JointPositionController'
                  filename='gz-sim-joint-position-controller-system'>
            <joint_name>j1</joint_name><joint_name>j2</joint_name>
            <p_gain>0</p_gain><i_gain>1</i_gain><d_gain>0</d_gain>
            <initial_position>1</initial_position>
          </plugin>
        </model>
      </world>
    </sdf>)";

  EntityComponentManager ecm;
  EventManager eventMgr;
  Entity modelEntity;
  sdf::Plugin pluginSdf;
  LoadModelContext(sdfString, ecm, eventMgr, modelEntity, pluginSdf);
  const Model model(modelEntity);
  const auto first = model.JointByName(ecm, "j1");
  const auto second = model.JointByName(ecm, "j2");
  ASSERT_NE(kNullEntity, first);
  ASSERT_NE(kNullEntity, second);
  ecm.CreateComponent(first, components::JointPosition({0.0}));

  transport::parameters::ParametersRegistry registry("shared_pid_test");
  JointPositionController plugin;
  plugin.Configure(modelEntity, pluginSdf.Element(), ecm, eventMgr);
  plugin.ConfigureParameters(registry, ecm);

  UpdateInfo info;
  info.paused = false;
  info.dt = 100ms;
  // A constant unit error adds 0.1 to the integral each step, regardless
  // of how many joints receive the resulting force.
  for (const double expected : {0.1, 0.2})
  {
    plugin.PreUpdate(info, ecm);
    for (const auto joint : {first, second})
    {
      const auto *cmd = ecm.Component<components::JointForceCmd>(joint);
      ASSERT_NE(nullptr, cmd);
      ASSERT_EQ(1u, cmd->Data().size());
      EXPECT_DOUBLE_EQ(expected, cmd->Data()[0]);
    }
  }
}
