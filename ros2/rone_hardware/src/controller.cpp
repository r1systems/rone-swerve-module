#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <stdexcept>
#include <vector>
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "rone/rone.h"

namespace rone_hardware {
using CallbackReturn = controller_interface::CallbackReturn;

class SwerveController : public controller_interface::ControllerInterface {
 public:
  CallbackReturn on_init() override {
    try {
      auto_declare<std::vector<std::string>>("module_names", {});
      for (const auto * key : {"x_m", "y_m", "wheel_radius_m", "steering_min_rad", "steering_max_rad"})
        auto_declare<std::vector<double>>(key, {});
      auto_declare<double>("max_speed_mps", 0.5);
      auto_declare<double>("max_acceleration_mps2", 1.0);
      auto_declare<double>("max_yaw_rate_rad_s", 1.0);
      auto_declare<double>("max_steering_rate_rad_s", 1.0);
      auto_declare<double>("command_timeout_s", 0.5);
      auto_declare<double>("feedback_timeout_s", 0.5);
      auto_declare<std::string>("base_frame", "base_link");
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration result;
    result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & name : names_) {
      result.names.push_back(name + "_steering_joint/position");
      result.names.push_back(name + "_drive_joint/velocity");
    }
    return result;
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration result;
    result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto & name : names_) {
      for (const auto * field : {"position", "feedback_age", "reference_confirmed", "fault"})
        result.names.push_back(name + "_steering_joint/" + field);
      for (const auto * field : {"velocity", "feedback_age", "fault"})
        result.names.push_back(name + "_drive_joint/" + field);
    }
    return result;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    try {
      auto node = get_node();
      names_ = node->get_parameter("module_names").as_string_array();
      count_ = names_.size();
      if (count_ == 0 || count_ > RONE_MAX_MODULES) throw std::invalid_argument("Invalid module count");
      const auto x = node->get_parameter("x_m").as_double_array();
      const auto y = node->get_parameter("y_m").as_double_array();
      const auto radius = node->get_parameter("wheel_radius_m").as_double_array();
      const auto lower = node->get_parameter("steering_min_rad").as_double_array();
      const auto upper = node->get_parameter("steering_max_rad").as_double_array();
      for (const auto * values : {&x, &y, &radius, &lower, &upper})
        if (values->size() != count_) throw std::invalid_argument("Module parameter arrays must match module_names");
      limits_ = {node->get_parameter("max_speed_mps").as_double(),
        node->get_parameter("max_acceleration_mps2").as_double(),
        node->get_parameter("max_yaw_rate_rad_s").as_double(),
        node->get_parameter("max_steering_rate_rad_s").as_double(),
        node->get_parameter("command_timeout_s").as_double(),
        node->get_parameter("feedback_timeout_s").as_double()};
      base_frame_ = node->get_parameter("base_frame").as_string();
      for (size_t i = 0; i < count_; ++i) {
        configs_[i] = {};
        auto & config = configs_[i];
        config.x_m = x[i]; config.y_m = y[i]; config.wheel_radius_m = radius[i];
        // Hardware state/command interfaces already use physical wheel and steering units.
        config.drive_gear_ratio = 1.0;
        config.steering_direction = config.drive_direction = 1;
        config.steering_node_id = static_cast<uint8_t>(i + 1);
        config.drive_node_id = static_cast<uint8_t>(i);
        config.steering_min_rad = lower[i]; config.steering_max_rad = upper[i];
        config.steering_configured = config.drive_calibrated = 1;
        config.experimental_extended_range = lower[i] < -RONE_PI || upper[i] > RONE_PI;
      }
      if (rone_validate_config(configs_.data(), count_, &limits_) != RONE_OK)
        throw std::invalid_argument("Invalid geometry or motion limits");
      command_.writeFromNonRT(Command{});
      subscription_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
        "cmd_vel", rclcpp::QoS(1), [this](const geometry_msgs::msg::TwistStamped::SharedPtr message) {
          Command command;
          const auto & value = message->twist;
          if ((!message->header.frame_id.empty() && message->header.frame_id != base_frame_) ||
              !std::isfinite(value.linear.x) || !std::isfinite(value.linear.y) ||
              !std::isfinite(value.angular.z)) {
            command_.writeFromNonRT(command);
            return;
          }
          const rclcpp::Time stamp(message->header.stamp, get_node()->get_clock()->get_clock_type());
          {
            const auto age = (get_node()->now() - stamp).seconds();
            if (age > limits_.command_timeout_s || age < -0.1) {
              command_.writeFromNonRT(command);
              return;
            }
          }
          command.vx = value.linear.x; command.vy = value.linear.y; command.wz = value.angular.z;
          command.received_at = steady_now(); command.valid = true;
          command_.writeFromNonRT(command);
        });
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    try {
      for (size_t i = 0; i < count_; ++i) {
        command_indices_[i][0] = find_command(names_[i] + "_steering_joint/position");
        command_indices_[i][1] = find_command(names_[i] + "_drive_joint/velocity");
        size_t k = 0;
        for (const auto * field : {"position", "feedback_age", "reference_confirmed", "fault"})
          state_indices_[i][k++] = find_state(names_[i] + "_steering_joint/" + field);
        for (const auto * field : {"velocity", "feedback_age", "fault"})
          state_indices_[i][k++] = find_state(names_[i] + "_drive_joint/" + field);
        const double angle = state_interfaces_[state_indices_[i][0]].get_value();
        if (!std::isfinite(angle)) throw std::invalid_argument("Missing measured steering position");
        previous_[i] = {angle, 0.0};
      }
      command_.writeFromNonRT(Command{});
      halt();
      return CallbackReturn::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
      return CallbackReturn::ERROR;
    }
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    halt(); command_.writeFromNonRT(Command{}); return CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration & period) override {
    const auto command = *command_.readFromRT();
    const double age = steady_now() - command.received_at;
    if (!command.valid || age < 0 || age > limits_.command_timeout_s) {
      halt();
      return controller_interface::return_type::OK;
    }
    for (size_t i = 0; i < count_; ++i) {
      auto & s = states_[i]; s = {};
      auto get = [this, i](size_t index) { return state_interfaces_[state_indices_[i][index]].get_value(); };
      s.steering_angle_rad = get(0); s.drive_velocity_rad_s = get(4);
      const double steering_age = get(1), drive_age = get(5);
      const bool extended = configs_[i].experimental_extended_range;
      const bool boundary = std::abs(std::abs(s.steering_angle_rad) - RONE_PI) < 0.01;
      if (!std::isfinite(s.steering_angle_rad) || !std::isfinite(s.drive_velocity_rad_s) ||
          !std::isfinite(steering_age) || !std::isfinite(drive_age) ||
          steering_age < 0 || drive_age < 0 || steering_age > limits_.feedback_timeout_s ||
          drive_age > limits_.feedback_timeout_s || get(3) != 0 || get(6) != 0 ||
          ((extended || boundary) && get(2) != 1.0)) {
        halt();
        return controller_interface::return_type::ERROR;
      }
      s.have_steering = s.have_drive = 1;
      s.reference_confirmed = get(2) == 1.0;
    }
    const double dt = period.seconds();
    if (!std::isfinite(dt) || dt <= 0 || dt > limits_.feedback_timeout_s ||
        rone_solve(configs_.data(), count_, states_.data(), previous_.data(), command.vx,
          command.vy, command.wz, dt, &limits_, targets_.data()) != RONE_OK) {
      halt();
      return controller_interface::return_type::ERROR;
    }
    for (size_t i = 0; i < count_; ++i) {
      (void)command_interfaces_[command_indices_[i][0]].set_value(targets_[i].steering_angle_rad);
      (void)command_interfaces_[command_indices_[i][1]].set_value(targets_[i].speed_mps / configs_[i].wheel_radius_m);
      previous_[i] = targets_[i];
    }
    return controller_interface::return_type::OK;
  }

 private:
  struct Command {double vx=0, vy=0, wz=0, received_at=0; bool valid=false;};
  static double steady_now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  size_t find_state(const std::string & name) {
    for (size_t i=0;i<state_interfaces_.size();++i) if (state_interfaces_[i].get_name()==name) return i;
    throw std::invalid_argument("Missing state interface " + name);
  }
  size_t find_command(const std::string & name) {
    for (size_t i=0;i<command_interfaces_.size();++i) if (command_interfaces_[i].get_name()==name) return i;
    throw std::invalid_argument("Missing command interface " + name);
  }
  void halt() {
    for (size_t i=0;i<count_;++i) {
      if (command_indices_[i][1] < command_interfaces_.size())
        (void)command_interfaces_[command_indices_[i][1]].set_value(0.0);
      if (command_indices_[i][0] < command_interfaces_.size())
        (void)command_interfaces_[command_indices_[i][0]].set_value(previous_[i].steering_angle_rad);
      previous_[i].speed_mps=0;
    }
  }
  size_t count_=0;
  std::vector<std::string> names_;
  std::string base_frame_;
  rone_limits limits_{};
  std::array<rone_module_config,RONE_MAX_MODULES> configs_{};
  std::array<rone_module_state,RONE_MAX_MODULES> states_{};
  std::array<rone_target,RONE_MAX_MODULES> previous_{},targets_{};
  std::array<std::array<size_t,2>,RONE_MAX_MODULES> command_indices_{};
  std::array<std::array<size_t,7>,RONE_MAX_MODULES> state_indices_{};
  realtime_tools::RealtimeBuffer<Command> command_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subscription_;
};
}  // namespace rone_hardware
PLUGINLIB_EXPORT_CLASS(rone_hardware::SwerveController, controller_interface::ControllerInterface)
