/**
 * @file add_trajectory_link_command.cpp
 * @brief Used to add a  trajectory link to the environment
 *
 * @author Levi Armstrong
 * @date March 29, 2023
 *
 * @copyright Copyright (c) 2023, Levi Armstrong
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

#include <tesseract/common/utils.h>
#include <tesseract/environment/commands/add_trajectory_link_command.h>

namespace tesseract::environment
{
AddTrajectoryLinkCommand::AddTrajectoryLinkCommand() : Command(CommandType::ADD_TRAJECTORY_LINK) {}

AddTrajectoryLinkCommand::AddTrajectoryLinkCommand(common::LinkId link_id,
                                                   common::LinkId parent_link_id,
                                                   tesseract::common::JointTrajectory trajectory,
                                                   bool replace_allowed,
                                                   Method method)
  : Command(CommandType::ADD_TRAJECTORY_LINK)
  , link_id_(std::move(link_id))
  , parent_link_id_(std::move(parent_link_id))
  , trajectory_(std::move(trajectory))
  , replace_allowed_(replace_allowed)
  , method_(method)
{
}

const common::LinkId& AddTrajectoryLinkCommand::getLinkId() const { return link_id_; }
const common::LinkId& AddTrajectoryLinkCommand::getParentLinkId() const { return parent_link_id_; }
const tesseract::common::JointTrajectory& AddTrajectoryLinkCommand::getTrajectory() const { return trajectory_; }
bool AddTrajectoryLinkCommand::replaceAllowed() const { return replace_allowed_; }
AddTrajectoryLinkCommand::Method AddTrajectoryLinkCommand::getMethod() const { return method_; }

bool AddTrajectoryLinkCommand::operator==(const Command& rhs) const
{
  // checks type_
  if (!Command::operator==(rhs))
    return false;
  const auto& other = static_cast<const AddTrajectoryLinkCommand&>(rhs);
  bool equal = true;
  equal &= (link_id_ == other.link_id_);
  equal &= (parent_link_id_ == other.parent_link_id_);
  equal &= (trajectory_ == other.trajectory_);
  equal &= (replace_allowed_ == other.replace_allowed_);
  equal &= (method_ == other.method_);
  return equal;
}

}  // namespace tesseract::environment
