#ifndef AMR_IX1_HARDWARE__AMR_IX1_HARDWARE_HPP_
#define AMR_IX1_HARDWARE__AMR_IX1_HARDWARE_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "amr_ix1_hardware/protocol_v0.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"

namespace amr_ix1_hardware
{

class AmrIx1Hardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool open_serial();
  void close_serial();
  void send_frame(uint8_t type, const std::vector<uint8_t> & payload = {});
  void handle_frame(const Frame & f);

  std::string serial_port_{"/dev/esp32"};
  int baud_rate_{115200};
  int cmd_timeout_ms_{250};
  int fd_{-1};
  uint8_t tx_seq_{0};
  FrameParser parser_;

  bool motors_enabled_fb_{false};
  bool estop_active_fb_{false};
  uint32_t fault_mask_fb_{0};
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_hb_tx_;

  std::vector<std::string> joint_names_;
  std::vector<double> hw_pos_;
  std::vector<double> hw_vel_;
  std::vector<double> hw_cmd_vel_;
  std::vector<double> hw_cmd_pos_;
  std::vector<int> wheel_idx_;  // F_L, B_L, F_R, B_R
  std::vector<int> arm_idx_;    // shoulder, elbow, cam_stand, cam_box

  rclcpp::Node::SharedPtr pub_node_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr gas_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr batt_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
};

}  // namespace amr_ix1_hardware

#endif  // AMR_IX1_HARDWARE__AMR_IX1_HARDWARE_HPP_
