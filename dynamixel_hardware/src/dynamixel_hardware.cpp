// Copyright 2020 Yutaka Kondo <yutaka.kondo@youtalk.jp>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "dynamixel_hardware/dynamixel_hardware.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace dynamixel_hardware
{
constexpr const char * kDynamixelHardware = "DynamixelHardware";
constexpr uint8_t kGoalPositionIndex = 0;
constexpr uint8_t kGoalVelocityIndex = 1;
constexpr uint8_t kGoalCurrentIndex = 2;
constexpr uint8_t kPresentPositionVelocityCurrentIndex = 0;
constexpr const char * kGoalPositionItem = "Goal_Position";
constexpr const char * kGoalVelocityItem = "Goal_Velocity";
constexpr const char * kGoalCurrentItem = "Goal_Current";
constexpr const char * kMovingSpeedItem = "Moving_Speed";
constexpr const char * kPresentPositionItem = "Present_Position";
constexpr const char * kPresentVelocityItem = "Present_Velocity";
constexpr const char * kPresentSpeedItem = "Present_Speed";
constexpr const char * kPresentCurrentItem = "Present_Current";
constexpr const char * kPresentLoadItem = "Present_Load";
constexpr const char * const kExtraJointParameters[] = {
  "Profile_Velocity",
  "Profile_Acceleration",
  "Position_P_Gain",
  "Position_I_Gain",
  "Position_D_Gain",
  "Velocity_P_Gain",
  "Velocity_I_Gain",
  "Goal_Current",
  "Goal_Position"

};

CallbackReturn DynamixelHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "configure");
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  joints_.resize(info_.joints.size(), Joint());
  joint_ids_.resize(info_.joints.size(), 0);

  for (uint i = 0; i < info_.joints.size(); i++) {
    joint_ids_[i] = std::stoi(info_.joints[i].parameters.at("id"));
    joints_[i].state.position = std::numeric_limits<double>::quiet_NaN();
    joints_[i].state.velocity = std::numeric_limits<double>::quiet_NaN();
    joints_[i].state.effort = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.position = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.velocity = std::numeric_limits<double>::quiet_NaN();
    joints_[i].command.effort = std::numeric_limits<double>::quiet_NaN();
    joints_[i].prev_command.position = joints_[i].command.position;
    joints_[i].prev_command.velocity = joints_[i].command.velocity;
    joints_[i].prev_command.effort = joints_[i].command.effort;
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "joint_id %d: %d", i, joint_ids_[i]);

    try {
      const std::string mode_str = info_.joints[i].parameters.at("control_mode");
      joints_[i].control_mode = control_modes.at(mode_str);
    } catch (const std::out_of_range &) {
      RCLCPP_FATAL(
        rclcpp::get_logger(kDynamixelHardware),
        "Parameter 'control_mode' not set for joint '%s'", info_.joints[i].name.c_str());
      return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
      rclcpp::get_logger(kDynamixelHardware),
      "Joint '%s' (ID: %d) is in '%s' control mode.",
      info_.joints[i].name.c_str(), joint_ids_[i], info_.joints[i].parameters.at("control_mode").c_str()
    );

  }
  auto usb_port = info_.hardware_parameters.at("usb_port");
  auto baud_rate = std::stoi(info_.hardware_parameters.at("baud_rate"));
  const char * log = nullptr;

  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "usb_port: %s", usb_port.c_str());
  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "baud_rate: %d", baud_rate);

  if (!dynamixel_workbench_.init(usb_port.c_str(), baud_rate, &log)) {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  for (uint i = 0; i < info_.joints.size(); ++i) {
    uint16_t model_number = 0;
    if (!dynamixel_workbench_.ping(joint_ids_[i], &model_number, &log)) {
      RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
      return CallbackReturn::ERROR;
    }
  }

  enable_torque(false);

  for (uint i = 0; i < info_.joints.size(); ++i) {
  if (set_control_mode(joint_ids_[i], joints_[i].control_mode) != return_type::OK) {
      RCLCPP_FATAL(
          rclcpp::get_logger(kDynamixelHardware),
          "Failed to set control mode for joint ID %d", joint_ids_[i]);
      return CallbackReturn::ERROR;
  }
}

  const ControlItem * goal_position =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kGoalPositionItem);
  if (goal_position == nullptr) {
    return CallbackReturn::ERROR;
  }

  const ControlItem * goal_velocity =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kGoalVelocityItem);
  if (goal_velocity == nullptr) {
    goal_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[0], kMovingSpeedItem);
  }
  if (goal_velocity == nullptr) {
    return CallbackReturn::ERROR;
  }

  const ControlItem * goal_current =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kGoalCurrentItem);
  if (goal_current == nullptr) {
    return CallbackReturn::ERROR;
  }

  const ControlItem * present_position =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentPositionItem);
  if (present_position == nullptr) {
    return CallbackReturn::ERROR;
  }

  const ControlItem * present_velocity =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentVelocityItem);
  if (present_velocity == nullptr) {
    present_velocity = dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentSpeedItem);
  }
  if (present_velocity == nullptr) {
    return CallbackReturn::ERROR;
  }

  const ControlItem * present_current =
    dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentCurrentItem);
  if (present_current == nullptr) {
    present_current = dynamixel_workbench_.getItemInfo(joint_ids_[0], kPresentLoadItem);
  }
  if (present_current == nullptr) {
    return CallbackReturn::ERROR;
  }

  control_items_[kGoalPositionItem] = goal_position;
  control_items_[kGoalVelocityItem] = goal_velocity;
  control_items_[kGoalCurrentItem] = goal_current;
  control_items_[kPresentPositionItem] = present_position;
  control_items_[kPresentVelocityItem] = present_velocity;
  control_items_[kPresentCurrentItem] = present_current;

  if (!dynamixel_workbench_.addSyncWriteHandler(
      control_items_[kGoalPositionItem]->address, control_items_[kGoalPositionItem]->data_length,
      &log))
  {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  if (!dynamixel_workbench_.addSyncWriteHandler(
      control_items_[kGoalVelocityItem]->address, control_items_[kGoalVelocityItem]->data_length,
      &log))
  {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  if (!dynamixel_workbench_.addSyncWriteHandler(
        control_items_[kGoalCurrentItem]->address, control_items_[kGoalCurrentItem]->data_length,
        &log)) {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  uint16_t start_address = std::min(
    control_items_[kPresentPositionItem]->address, control_items_[kPresentCurrentItem]->address);
  uint16_t read_length = control_items_[kPresentPositionItem]->data_length +
    control_items_[kPresentVelocityItem]->data_length +
    control_items_[kPresentCurrentItem]->data_length + 2;
  if (!dynamixel_workbench_.addSyncReadHandler(start_address, read_length, &log)) {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DynamixelHardware::export_state_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_state_interfaces");
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].state.position));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].state.velocity));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joints_[i].state.effort));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DynamixelHardware::export_command_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_command_interfaces");
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].command.position));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].command.velocity));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joints_[i].command.effort));
  }

  return command_interfaces;
}

CallbackReturn DynamixelHardware::on_activate(const rclcpp_lifecycle::State & /* previous_state */)
{

  enable_torque(true);
  activated_ = true;

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::on_deactivate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  activated_ = false;
  
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "stop");
  return CallbackReturn::SUCCESS;
}

return_type DynamixelHardware::read(
  const rclcpp::Time & /* time */,
  const rclcpp::Duration & /* period */)
{
  if(!activated_)
  {
    return return_type::OK;
  }

  std::vector<uint8_t> ids(info_.joints.size(), 0);
  std::vector<int32_t> positions(info_.joints.size(), 0);
  std::vector<int32_t> velocities(info_.joints.size(), 0);
  std::vector<int32_t> currents(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());
  const char * log = nullptr;

  if (!dynamixel_workbench_.syncRead(
      kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(), &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }

  if (!dynamixel_workbench_.getSyncReadData(
      kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
      control_items_[kPresentCurrentItem]->address,
      control_items_[kPresentCurrentItem]->data_length, currents.data(), &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }

  if (!dynamixel_workbench_.getSyncReadData(
      kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
      control_items_[kPresentVelocityItem]->address,
      control_items_[kPresentVelocityItem]->data_length, velocities.data(), &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }

  if (!dynamixel_workbench_.getSyncReadData(
      kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
      control_items_[kPresentPositionItem]->address,
      control_items_[kPresentPositionItem]->data_length, positions.data(), &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }

  for (uint i = 0; i < ids.size(); i++) {
    joints_[i].state.position = dynamixel_workbench_.convertValue2Radian(ids[i], positions[i]);
    joints_[i].state.velocity = dynamixel_workbench_.convertValue2Velocity(ids[i], velocities[i]);
    joints_[i].state.effort = dynamixel_workbench_.convertValue2Current(currents[i]);
  }
  return return_type::OK;
}

return_type DynamixelHardware::write(
  const rclcpp::Time & /* time */,
  const rclcpp::Duration & /* period */)
{
  if(!activated_) 
  {
    return return_type::OK;
  }
  const char * log_msg = nullptr;

  std::vector<uint8_t> position_joint_ids;
  std::vector<int32_t> position_commands;

  std::vector<uint8_t> velocity_joint_ids;
  std::vector<int32_t> velocity_commands;

  std::vector<uint8_t> current_joint_ids;
  std::vector<int32_t> current_commands;

  std::vector<uint8_t> current_based_position_joint_ids;

  for (uint i = 0; i < joints_.size(); ++i) {
    if (std::isnan(joints_[i].command.position) && std::isnan(joints_[i].command.velocity) && std::isnan(joints_[i].command.effort)) {
        continue;
    }

    switch (joints_[i].control_mode) {
      case ControlMode::Position:
        position_joint_ids.push_back(joint_ids_[i]);
        position_commands.push_back(dynamixel_workbench_.convertRadian2Value(joint_ids_[i], joints_[i].command.position));
        break;

      case ControlMode::Velocity:
        velocity_joint_ids.push_back(joint_ids_[i]);
        velocity_commands.push_back(dynamixel_workbench_.convertVelocity2Value(joint_ids_[i], joints_[i].command.velocity));
        break;

      case ControlMode::Current:
        current_joint_ids.push_back(joint_ids_[i]);
        current_commands.push_back(dynamixel_workbench_.convertCurrent2Value(joints_[i].command.effort));
        break;

      case ControlMode::ExtendedPosition:
        position_joint_ids.push_back(joint_ids_[i]);
        position_commands.push_back(dynamixel_workbench_.convertRadian2Value(joint_ids_[i], joints_[i].command.position));
        break;

      case ControlMode::CurrentBasedPosition:
        {
          int32_t position_value = dynamixel_workbench_.convertRadian2Value(joint_ids_[i], joints_[i].command.position);
          dynamixel_workbench_.goalPosition(joint_ids_[i], position_value, &log_msg);
        }
        break;
      default:
        break;
    }
  }

  if (!position_joint_ids.empty()) {
    if (!dynamixel_workbench_.syncWrite(kGoalPositionIndex, position_joint_ids.data(), position_joint_ids.size(), position_commands.data(), 1, &log_msg)) {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Position SyncWrite failed: %s", log_msg);
    }
  }

  if (!velocity_joint_ids.empty()) {
    if (!dynamixel_workbench_.syncWrite(kGoalVelocityIndex, velocity_joint_ids.data(), velocity_joint_ids.size(), velocity_commands.data(), 1, &log_msg)) {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Velocity SyncWrite failed: %s", log_msg);
    }
  }

  if (!current_joint_ids.empty()) {
     if (!dynamixel_workbench_.syncWrite(kGoalCurrentIndex, current_joint_ids.data(), current_joint_ids.size(), current_commands.data(), 1, &log_msg)) {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Current SyncWrite failed: %s", log_msg);
    }
  }

  if (!current_based_position_joint_ids.empty()) {
     if (!dynamixel_workbench_.syncWrite(kGoalCurrentIndex, current_joint_ids.data(), current_joint_ids.size(), current_commands.data(), 1, &log_msg)) {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Current SyncWrite failed: %s", log_msg);
    }
  }

  return hardware_interface::return_type::OK;
}


return_type DynamixelHardware::enable_torque(const bool enabled)
{
  const char * log = nullptr;

  if (enabled) {
    for (uint i = 0; i < info_.joints.size(); ++i) {
      if (!dynamixel_workbench_.torqueOn(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    reset_command();
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Torque enabled");
  } else if (!enabled) {
    for (uint i = 0; i < info_.joints.size(); ++i) {
      if (!dynamixel_workbench_.torqueOff(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Torque disabled");
  }

  return return_type::OK;
}

hardware_interface::return_type DynamixelHardware::set_control_mode(const uint8_t joint_id, const ControlMode & mode)
{
  const char * log = nullptr;

  switch (mode) {
    case ControlMode::Velocity:
      if (!dynamixel_workbench_.setVelocityControlMode(joint_id, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] set to Velocity Control.", joint_id);
      break;

    case ControlMode::Position:
      if (!dynamixel_workbench_.setPositionControlMode(joint_id, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] set to Position Control.", joint_id);
      break;

    case ControlMode::Current:
      if (!dynamixel_workbench_.setTorqueControlMode(joint_id, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] set to Current/Torque Control.", joint_id);
      break;

    case ControlMode::CurrentBasedPosition:
      if (!dynamixel_workbench_.setCurrentBasedPositionControlMode(joint_id, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] set to Current Based Position Control.", joint_id);
      break;

    case ControlMode::ExtendedPosition:
      if (!dynamixel_workbench_.setExtendedPositionControlMode(joint_id, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] set to Extended Position Control.", joint_id);
      break;


    case ControlMode::None:
      RCLCPP_WARN(
        rclcpp::get_logger(kDynamixelHardware),
        "Joint ID [%d] has no control mode specified. It will remain in its current state.", joint_id);
      break;

    default:
      RCLCPP_FATAL(
        rclcpp::get_logger(kDynamixelHardware),
        "Control mode for Joint ID [%d] is not implemented!", joint_id);
      return hardware_interface::return_type::ERROR;
  }

  set_joint_params_for_joint(joint_id);

  return hardware_interface::return_type::OK;
}

return_type DynamixelHardware::reset_command()
{
  for (uint i = 0; i < joints_.size(); i++) {
    joints_[i].command.position = joints_[i].state.position;
    joints_[i].command.velocity = 0.0;
    joints_[i].command.effort = 0.0;
    joints_[i].prev_command.position = joints_[i].command.position;
    joints_[i].prev_command.velocity = joints_[i].command.velocity;
    joints_[i].prev_command.effort = joints_[i].command.effort;
  }

  return return_type::OK;
}

CallbackReturn DynamixelHardware::set_joint_positions()
{
  const char * log = nullptr;
  std::vector<int32_t> commands(info_.joints.size(), 0);
  std::vector<uint8_t> ids(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());
  for (uint i = 0; i < ids.size(); i++) {
    commands[i] = dynamixel_workbench_.convertRadian2Value(ids[i], joints_[i].command.position);
  }
  if (!dynamixel_workbench_.syncWrite(
      kGoalPositionIndex, ids.data(), ids.size(), commands.data(), 1, &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_velocities()
{
  const char * log = nullptr;
  std::vector<int32_t> commands(info_.joints.size(), 0);
  std::vector<uint8_t> ids(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());
  for (uint i = 0; i < ids.size(); i++) {
    commands[i] = dynamixel_workbench_.convertVelocity2Value(ids[i], joints_[i].command.velocity);
  }
  if (!dynamixel_workbench_.syncWrite(
      kGoalVelocityIndex, ids.data(), ids.size(), commands.data(), 1, &log))
  {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_currents()
{
  const char * log = nullptr;
  std::vector<int32_t> commands(info_.joints.size(), 0);
  std::vector<uint8_t> ids(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());
  for (uint i = 0; i < ids.size(); i++) {
    commands[i] = dynamixel_workbench_.convertCurrent2Value(
      ids[i], static_cast<float>(joints_[i].command.effort));
  }
  if (!dynamixel_workbench_.syncWrite(
        kGoalCurrentIndex, ids.data(), ids.size(), commands.data(), 1, &log)) {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_currents_based_position()
{
  const char * log = nullptr;
  
  std::vector<int32_t> position_commands(info_.joints.size(), 0);
  std::vector<int32_t> current_commands(info_.joints.size(), 0);
  
  std::vector<uint8_t> ids(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());

  for (uint i = 0; i < ids.size(); i++) {
    position_commands[i] = dynamixel_workbench_.convertRadian2Value(ids[i], joints_[i].command.position);
    current_commands[i] = dynamixel_workbench_.convertCurrent2Value(ids[i], static_cast<float>(joints_[i].command.effort));
  }
  
  bool current_write_fail = !dynamixel_workbench_.syncWrite(
        kGoalCurrentIndex, ids.data(), ids.size(), current_commands.data(), 1, &log);
  if (current_write_fail) {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Failed to write Goal Current: %s", log);
  }

  bool position_write_fail = !dynamixel_workbench_.syncWrite(
        kGoalPositionIndex, ids.data(), ids.size(), position_commands.data(), 1, &log);
  if (position_write_fail) {
    RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "Failed to write Goal Position: %s", log);
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::set_joint_params_for_joint(const uint8_t joint_id)
{
  const char * log = nullptr;

  auto it = std::find(joint_ids_.begin(), joint_ids_.end(), joint_id);

  if (it == joint_ids_.end()) {
    RCLCPP_ERROR(
      rclcpp::get_logger(kDynamixelHardware),
      "Joint with ID %d not found in the list of configured joints.", joint_id);
    return CallbackReturn::ERROR;
  }

  const uint joint_index = std::distance(joint_ids_.begin(), it);

  for (const auto & paramName : kExtraJointParameters){
    if (info_.joints[joint_index].parameters.find(paramName) != info_.joints[joint_index].parameters.end()){
      auto value = std::stoi(info_.joints[joint_index].parameters.at(paramName));
      if (!dynamixel_workbench_.itemWrite(joint_id, paramName, value, &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return CallbackReturn::ERROR;
      }
      RCLCPP_INFO(
        rclcpp::get_logger(
          kDynamixelHardware),"Parameter '%s' set to %d for joint ID %d",
        paramName, value, joint_id);
    }
  }
  return CallbackReturn::SUCCESS;
}

}  // namespace dynamixel_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(dynamixel_hardware::DynamixelHardware, hardware_interface::SystemInterface)
