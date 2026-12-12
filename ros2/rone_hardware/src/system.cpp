#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <stdexcept>
#include <unordered_map>
#include <vector>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rone/rone.h"

namespace rone_hardware {
using CallbackReturn = hardware_interface::CallbackReturn;
using Return = hardware_interface::return_type;
using Params = std::unordered_map<std::string, std::string>;
static double monotonic_now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static double number(const Params & p, const std::string & key) {
  const auto result = std::stod(p.at(key));
  if (!std::isfinite(result)) throw std::invalid_argument("Nonfinite parameter: " + key);
  return result;
}
static bool flag(const Params & p, const std::string & key) {
  return p.at(key) == "true" || p.at(key) == "1";
}

class SwerveSystem : public hardware_interface::SystemInterface {
 public:
  ~SwerveSystem() override { close_bus(); }
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override {
    if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    try {
      if (info_.joints.empty() || info_.joints.size() % 2 || info_.joints.size() > 2 * RONE_MAX_MODULES)
        throw std::invalid_argument("Expected steering/drive joint pairs");
      count_ = info_.joints.size() / 2;
      const auto & p = info_.hardware_parameters;
      mock_ = p.at("backend") == "mock";
      if (!mock_ && p.at("backend") != "socketcan") throw std::invalid_argument("Native backend must be mock or socketcan");
      channel_ = p.at("channel");
      limits_ = {number(p,"max_speed_mps"), number(p,"max_acceleration_mps2"), number(p,"max_yaw_rate_rad_s"),
                 number(p,"max_steering_rate_rad_s"), number(p,"command_timeout_s"), number(p,"feedback_timeout_s")};
      for (size_t i = 0; i < count_; ++i) {
        const auto & joint = info_.joints[2*i];
        const auto & q = joint.parameters;
        names_[i] = q.at("module_name");
        auto & c = configs_[i];
        c.x_m=number(q,"x_m"); c.y_m=number(q,"y_m"); c.wheel_radius_m=number(q,"wheel_radius_m");
        c.drive_gear_ratio=number(q,"drive_gear_ratio"); c.steering_min_rad=number(q,"min_angle_rad");
        c.steering_max_rad=number(q,"max_angle_rad"); c.steering_zero_offset_rad=number(q,"zero_offset_rad");
        c.steering_direction=static_cast<int>(number(q,"steering_direction"));
        c.drive_direction=static_cast<int>(number(q,"drive_direction"));
        c.steering_node_id=static_cast<uint8_t>(number(q,"steering_node_id"));
        const double offset = number(q, "drive_node_id");
        const double axis = number(q, "drive_axis");
        if (offset < 0 || offset > 62 || offset != std::floor(offset) || (axis != 1 && axis != 2))
          throw std::invalid_argument("Invalid R1 motor driver address offset or motor selection");
        c.drive_node_id = static_cast<uint8_t>(offset);
        c.drive_axis = static_cast<uint8_t>(axis - 1);
        c.drive_watchdog_configured = flag(q, "drive_watchdog_verified");
        c.steering_configured=flag(q,"steering_configured"); c.drive_calibrated=flag(q,"drive_calibrated");
        c.experimental_extended_range=flag(q,"experimental_extended_range");
        if (joint.name != names_[i]+"_steering_joint" || info_.joints[2*i+1].name != names_[i]+"_drive_joint")
          throw std::invalid_argument("Joint pair naming does not match module_name");
        for (size_t axis=0;axis<2;++axis) {
          const auto & j=info_.joints[2*i+axis];
          const std::string required=axis?"velocity":"position";
          if(j.command_interfaces.size()!=1 || j.command_interfaces[0].name!=required)
            throw std::invalid_argument("Incorrect joint command interface");
        }
        reference_request_[i] = std::numeric_limits<double>::quiet_NaN();
      }
      if(rone_validate_config(configs_.data(),count_,&limits_)!=RONE_OK) throw std::invalid_argument("Invalid RONE geometry/limits");
      return CallbackReturn::SUCCESS;
    } catch(const std::exception & e) {
      RCLCPP_ERROR(rclcpp::get_logger("rone_hardware"), "%s", e.what());
      return CallbackReturn::ERROR;
    }
  }
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> result;
    for(size_t i=0;i<count_;++i) {
      auto & s=exported_[i];
      const auto steering=names_[i]+"_steering_joint", drive=names_[i]+"_drive_joint";
      result.emplace_back(steering,"position",&s[0]);
      result.emplace_back(steering,"feedback_age",&s[1]);
      result.emplace_back(steering,"sample_id",&s[2]);
      result.emplace_back(steering,"reference_confirmed",&s[3]);
      result.emplace_back(steering,"fault",&s[4]);
      result.emplace_back(drive,"position",&s[5]);
      result.emplace_back(drive,"velocity",&s[6]);
      result.emplace_back(drive,"feedback_age",&s[7]);
      result.emplace_back(drive,"sample_id",&s[8]);
      result.emplace_back(drive,"fault",&s[9]);
    }
    return result;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for(size_t i=0;i<count_;++i) {
      result.emplace_back(names_[i]+"_steering_joint","position",&commands_[i][0]);
      result.emplace_back(names_[i]+"_drive_joint","velocity",&commands_[i][1]);
    }
    return result;
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    close_bus(); active_=false;
    if(!mock_) {
      // SDK SocketCAN uses the same lock: only one RONE command owner per bus.
      if(channel_.empty() || channel_.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")!=std::string::npos)
        return CallbackReturn::ERROR;
      lock_fd_=::open(("/tmp/rone-swerve-"+channel_+".lock").c_str(),O_CREAT|O_RDWR,0600);
      if(lock_fd_<0 || flock(lock_fd_,LOCK_EX|LOCK_NB)<0) {close_bus();return CallbackReturn::ERROR;}
      socket_=::socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK,CAN_RAW);
      if(socket_<0) {close_bus();return CallbackReturn::ERROR;}
      ifreq request{};
      if(channel_.size()>=IFNAMSIZ) {close_bus();return CallbackReturn::ERROR;}
      std::strncpy(request.ifr_name,channel_.c_str(),IFNAMSIZ-1);
      if(ioctl(socket_,SIOCGIFINDEX,&request)<0) {close_bus();return CallbackReturn::ERROR;}
      sockaddr_can address{};address.can_family=AF_CAN;address.can_ifindex=request.ifr_ifindex;
      if(bind(socket_,reinterpret_cast<sockaddr*>(&address),sizeof(address))<0) {close_bus();return CallbackReturn::ERROR;}
    }
    if(rone_controller_init(&controller_,configs_.data(),count_,&limits_,send_callback,this)!=RONE_OK) return CallbackReturn::ERROR;
    if(!mock_) {
      if (rone_controller_stop(&controller_) != RONE_OK) {
        close_bus();
        return CallbackReturn::ERROR;
      }
    }
    for(size_t i=0;i<count_;++i) {
      commands_[i]={0.0,0.0};exported_[i].fill(0.0);
      exported_[i][1]=exported_[i][7]=std::numeric_limits<double>::infinity();
      if(mock_) {
        auto & s=controller_.states[i];s.have_steering=s.have_drive=s.have_status=s.have_speed=1;
        s.reference_confirmed=1;
      }
    }
    if(auto node=get_node()) {
      reference_service_=node->create_service<rcl_interfaces::srv::SetParameters>("~/confirm_reference",
        [this](const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
               std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
          std::lock_guard<std::mutex> guard(reference_mutex_);
          for(const auto & parameter:request->parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful=false;result.reason="Unknown module or non-double physical angle";
            if(active_) {result.reason="Deactivate hardware before confirming a steering reference";response->results.push_back(result);continue;}
            for(size_t i=0;i<count_;++i) if(parameter.name==names_[i] && parameter.value.type==3 && std::isfinite(parameter.value.double_value)) {
              reference_request_[i]=parameter.value.double_value;
              result.successful=true;result.reason="Queued for next read cycle; inspect reference_confirmed state";
            }
            response->results.push_back(result);
          }
        });
    }
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    for(size_t i=0;i<count_;++i) {commands_[i][0]=controller_.states[i].steering_angle_rad;commands_[i][1]=0.0;}
    if(!mock_ && rone_controller_start(&controller_,monotonic_now())!=RONE_OK) {
      RCLCPP_ERROR(rclcpp::get_logger("rone_hardware"),"Activation prerequisites missing: fresh feedback, commissioning and current steering reference are required");
      return CallbackReturn::FAILURE;
    }
    active_=true;return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {
    active_=false;rone_controller_stop(&controller_);for(auto & command:commands_)command[1]=0.0;
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override {close_bus();return CallbackReturn::SUCCESS;}
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override {close_bus();return CallbackReturn::SUCCESS;}
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override {close_bus();return CallbackReturn::SUCCESS;}
  Return read(const rclcpp::Time &,const rclcpp::Duration & period) override {
    const auto now=monotonic_now();
    if(mock_) {
      const double dt=std::clamp(period.seconds(),0.0,0.1);
      for(size_t i=0;i<count_;++i) {
        auto & s=controller_.states[i];
        if(active_) {
          s.steering_angle_rad += std::clamp(commands_[i][0]-s.steering_angle_rad,-limits_.max_steering_rate_rad_s*dt,limits_.max_steering_rate_rad_s*dt);
          s.drive_velocity_rad_s=commands_[i][1];s.drive_position_rad+=s.drive_velocity_rad_s*dt;
        } else s.drive_velocity_rad_s=0.0;
        s.steering_received_at=s.drive_received_at=s.status_received_at=s.speed_received_at=now;
      }
    } else if(socket_>=0) {
      for(size_t read_count=0;read_count<256;++read_count) {
        can_frame frame{};auto bytes=::read(socket_,&frame,sizeof(frame));
        if(bytes<0 && (errno==EAGAIN || errno==EWOULDBLOCK))break;
        if(bytes<0 && errno==EINTR)continue;
        if(bytes!=sizeof(frame))return Return::ERROR;
        if(frame.can_id & CAN_ERR_FLAG) {rone_controller_stop(&controller_);return Return::ERROR;}
        rone_can_frame input{};input.arbitration_id=frame.can_id & ((frame.can_id&CAN_EFF_FLAG)?CAN_EFF_MASK:CAN_SFF_MASK);
        input.is_extended=(frame.can_id&CAN_EFF_FLAG)!=0;input.is_remote=(frame.can_id&CAN_RTR_FLAG)!=0;
        input.size=frame.can_dlc;input.timestamp=now;std::memcpy(input.data,frame.data,8);
        rone_controller_ingest(&controller_,&input);
      }
      if(!active_ && rone_controller_tick(&controller_,now)==RONE_IO)return Return::ERROR;
    }
    {
      std::unique_lock<std::mutex> guard(reference_mutex_,std::try_to_lock);
      if(guard.owns_lock())for(size_t i=0;i<count_;++i)if(std::isfinite(reference_request_[i])) {
        if(!active_)rone_controller_confirm_reference(&controller_,i,reference_request_[i]);
        reference_request_[i]=std::numeric_limits<double>::quiet_NaN();
      }
    }
    for(size_t i=0;i<count_;++i) {
      const auto & s=controller_.states[i];auto & e=exported_[i];
      e[0]=s.steering_angle_rad;e[1]=s.have_steering?now-s.steering_received_at:std::numeric_limits<double>::infinity();
      e[2]=s.steering_received_at;e[3]=s.reference_confirmed;e[4]=s.steering_faults;
      e[5]=s.drive_position_rad;e[6]=s.drive_velocity_rad_s;
      const bool valid = s.have_drive && s.have_speed && s.have_status &&
          now - s.speed_received_at <= limits_.feedback_timeout_s &&
          now - s.status_received_at <= limits_.feedback_timeout_s;
      e[7] = valid ? now - s.drive_received_at : std::numeric_limits<double>::infinity();
      e[8] = s.drive_received_at;
      e[9] = s.drive_faults;
    }
    return Return::OK;
  }
  Return write(const rclcpp::Time &,const rclcpp::Duration &) override {
    if(!active_ || mock_)return Return::OK;
    const auto now=monotonic_now();
    for(size_t i=0;i<count_;++i) {
      if(!std::isfinite(commands_[i][0])||!std::isfinite(commands_[i][1])) {rone_controller_stop(&controller_);return Return::ERROR;}
      pending_targets_[i]={commands_[i][0],commands_[i][1]*configs_[i].wheel_radius_m};
    }
    if(controller_.state==RONE_RUNNING && rone_controller_command_targets(&controller_,pending_targets_.data(),count_,now)!=RONE_OK) {
      rone_controller_stop(&controller_);return Return::ERROR;
    }
    const auto result=rone_controller_tick(&controller_,now);
    return result==RONE_OK || result==RONE_NOT_READY ? Return::OK : Return::ERROR;
  }
 private:
  static int send_callback(void * user,const rone_can_frame * input) {
    auto self=static_cast<SwerveSystem*>(user);
    if(self->mock_)return 0;
    if(self->socket_<0)return -1;
    can_frame frame{};frame.can_id=input->arbitration_id|(input->is_extended?CAN_EFF_FLAG:0)|(input->is_remote?CAN_RTR_FLAG:0);
    frame.can_dlc=input->size;std::memcpy(frame.data,input->data,8);
    return ::write(self->socket_,&frame,sizeof(frame))==sizeof(frame)?0:-1;
  }
  void close_bus() {
    if(socket_>=0) {rone_controller_stop(&controller_);::close(socket_);socket_=-1;}
    if(lock_fd_>=0) {flock(lock_fd_,LOCK_UN);::close(lock_fd_);lock_fd_=-1;}
    active_=false;
  }
  rone_controller controller_{};rone_limits limits_{};
  std::array<rone_module_config,RONE_MAX_MODULES> configs_{};
  std::array<std::string,RONE_MAX_MODULES> names_{};
  std::array<std::array<double,10>,RONE_MAX_MODULES> exported_{};
  std::array<std::array<double,2>,RONE_MAX_MODULES> commands_{};
  std::array<rone_target,RONE_MAX_MODULES> pending_targets_{};
  std::array<double,RONE_MAX_MODULES> reference_request_{};
  std::mutex reference_mutex_;
  rclcpp::Service<rcl_interfaces::srv::SetParameters>::SharedPtr reference_service_;
  size_t count_=0;int socket_=-1,lock_fd_=-1;bool mock_=false;std::atomic<bool> active_{false};
  std::string channel_;
};
}  // namespace rone_hardware
PLUGINLIB_EXPORT_CLASS(rone_hardware::SwerveSystem,hardware_interface::SystemInterface)
