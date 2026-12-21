#include "amr_ix1_hardware/amr_ix1_hardware.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace amr_ix1_hardware
{

hardware_interface::CallbackReturn AmrIx1Hardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.count("serial_port")) {
    serial_port_ = info_.hardware_parameters.at("serial_port");
  }
  if (info_.hardware_parameters.count("baud_rate")) {
    baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  }
  if (info_.hardware_parameters.count("cmd_timeout_ms")) {
    cmd_timeout_ms_ = std::stoi(info_.hardware_parameters.at("cmd_timeout_ms"));
  }

  const std::size_t n = info_.joints.size();
  joint_names_.resize(n);
  hw_pos_.assign(n, 0.0);
  hw_vel_.assign(n, 0.0);
  hw_cmd_vel_.assign(n, 0.0);
  hw_cmd_pos_.assign(n, 0.0);
  wheel_idx_.assign(4, -1);
  arm_idx_.assign(4, -1);

  for (std::size_t i = 0; i < n; ++i) {
    const auto & name = info_.joints[i].name;
    joint_names_[i] = name;
    if (name == "F_L_W_joint") {wheel_idx_[0] = static_cast<int>(i);}
    else if (name == "B_L_W_joint") {wheel_idx_[1] = static_cast<int>(i);}
    else if (name == "F_R_W_joint") {wheel_idx_[2] = static_cast<int>(i);}
    else if (name == "B_R_W_joint") {wheel_idx_[3] = static_cast<int>(i);}
    else if (name == "shoulder_joint") {arm_idx_[0] = static_cast<int>(i);}
    else if (name == "elbow_joint") {arm_idx_[1] = static_cast<int>(i);}
    else if (name == "cam_stand_joint") {arm_idx_[2] = static_cast<int>(i);}
    else if (name == "cam_box_joint") {arm_idx_[3] = static_cast<int>(i);}
  }

  pub_node_ = std::make_shared<rclcpp::Node>("amr_ix1_hardware_sensors");
  gas_pub_ = pub_node_->create_publisher<std_msgs::msg::Float32>("/gas/ch4", 10);
  batt_pub_ = pub_node_->create_publisher<sensor_msgs::msg::BatteryState>("/battery_state", 10);
  estop_pub_ = pub_node_->create_publisher<std_msgs::msg::Bool>("/estop/hw_active", 10);

  start_time_ = std::chrono::steady_clock::now();
  last_hb_tx_ = start_time_;

  RCLCPP_INFO(
    pub_node_->get_logger(),
    "AmrIx1Hardware initialized (port=%s, baud=%d, timeout=%dms, joints=%zu)",
    serial_port_.c_str(), baud_rate_, cmd_timeout_ms_, n);
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> AmrIx1Hardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_pos_[i]);
    out.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_vel_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> AmrIx1Hardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    for (const auto & ci : info_.joints[i].command_interfaces) {
      if (ci.name == hardware_interface::HW_IF_VELOCITY) {
        out.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_cmd_vel_[i]);
      } else if (ci.name == hardware_interface::HW_IF_POSITION) {
        out.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_cmd_pos_[i]);
      }
    }
  }
  return out;
}

bool AmrIx1Hardware::open_serial()
{
  fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR(pub_node_->get_logger(), "Failed to open serial port %s", serial_port_.c_str());
    return false;
  }
  struct termios tty;
  if (::tcgetattr(fd_, &tty) != 0) {
    close_serial();
    return false;
  }
  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, B115200);
  ::cfsetospeed(&tty, B115200);
  tty.c_cflag |= (CLOCAL | CREAD | CS8);
  tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    close_serial();
    return false;
  }
  return true;
}

void AmrIx1Hardware::close_serial()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void AmrIx1Hardware::send_frame(uint8_t type, const std::vector<uint8_t> & payload)
{
  if (fd_ < 0) {
    return;
  }
  const auto frame = encode_frame(type, tx_seq_++, payload);
  (void)::write(fd_, frame.data(), frame.size());
}

hardware_interface::CallbackReturn AmrIx1Hardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!open_serial()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  send_frame(MSG_HELLO_REQ);
  // Safety: always start with motors disabled until explicitly commanded/enabled
  send_frame(MSG_ENABLE_CMD, {0, 0});
  RCLCPP_INFO(pub_node_->get_logger(), "AmrIx1Hardware activated (motors disabled at start)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn AmrIx1Hardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  send_frame(MSG_ENABLE_CMD, {0, 0});
  close_serial();
  RCLCPP_INFO(pub_node_->get_logger(), "AmrIx1Hardware deactivated (motors disabled)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

void AmrIx1Hardware::handle_frame(const Frame & f)
{
  if (f.type == MSG_DRIVE_FB && f.payload.size() == 24) {
    for (int i = 0; i < 4; ++i) {
      const int idx = wheel_idx_[i];
      if (idx >= 0) {
        hw_pos_[idx] = static_cast<double>(read_le<int32_t>(f.payload.data() + i * 4)) / 1000.0;
        hw_vel_[idx] = static_cast<double>(read_le<int16_t>(f.payload.data() + 16 + i * 2)) / 100.0;
      }
    }
  } else if (f.type == MSG_ARM_FB && f.payload.size() == 17) {
    for (int i = 0; i < 4; ++i) {
      const int idx = arm_idx_[i];
      if (idx >= 0) {
        hw_pos_[idx] = static_cast<double>(read_le<int16_t>(f.payload.data() + i * 2)) / 1000.0;
        hw_vel_[idx] = static_cast<double>(read_le<int16_t>(f.payload.data() + 8 + i * 2)) / 1000.0;
      }
    }
  } else if (f.type == MSG_SENSORS_FB && f.payload.size() == 15) {
    const uint16_t gas_ppm_raw = read_le<uint16_t>(f.payload.data() + 2);
    const uint16_t batt_mv = read_le<uint16_t>(f.payload.data() + 5);
    const int16_t batt_ma10 = read_le<int16_t>(f.payload.data() + 7);

    std_msgs::msg::Float32 gas_msg;
    gas_msg.data = (gas_ppm_raw == 0xFFFF) ?
      std::numeric_limits<float>::quiet_NaN() : (static_cast<float>(gas_ppm_raw) / 10.0f);
    gas_pub_->publish(gas_msg);

    sensor_msgs::msg::BatteryState batt_msg;
    batt_msg.header.stamp = pub_node_->now();
    batt_msg.voltage = static_cast<float>(batt_mv) / 1000.0f;
    batt_msg.current = -static_cast<float>(batt_ma10) * 0.01f;
    batt_msg.present = true;
    batt_pub_->publish(batt_msg);
  } else if (f.type == MSG_STATUS_FAULTS && f.payload.size() == 6) {
    motors_enabled_fb_ = (f.payload[0] != 0);
    estop_active_fb_ = (f.payload[1] != 0);
    fault_mask_fb_ = read_le<uint32_t>(f.payload.data() + 2);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = estop_active_fb_;
    estop_pub_->publish(estop_msg);
  }
}

hardware_interface::return_type AmrIx1Hardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::OK;
  }
  uint8_t buf[256];
  for (int iter = 0; iter < 4; ++iter) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n <= 0) {
      break;
    }
    const auto frames = parser_.feed(buf, static_cast<std::size_t>(n));
    for (const auto & f : frames) {
      handle_frame(f);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type AmrIx1Hardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (fd_ < 0) {
    return hardware_interface::return_type::OK;
  }

  // Send 10 Hz heartbeat
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_hb_tx_).count() >= 100) {
    last_hb_tx_ = now;
    const uint32_t uptime_ms = static_cast<uint32_t>(
      std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time_).count());
    std::vector<uint8_t> hb;
    append_le<uint32_t>(hb, uptime_ms);
    send_frame(MSG_HEARTBEAT, hb);
  }

  // DRIVE_CMD
  std::vector<uint8_t> drive_payload;
  drive_payload.reserve(8);
  for (int i = 0; i < 4; ++i) {
    const double v = (wheel_idx_[i] >= 0) ? hw_cmd_vel_[wheel_idx_[i]] : 0.0;
    const int16_t v_i16 = static_cast<int16_t>(std::clamp(std::lround(v * 100.0), -32768L, 32767L));
    append_le<int16_t>(drive_payload, v_i16);
  }
  send_frame(MSG_DRIVE_CMD, drive_payload);

  // ARM_CMD
  std::vector<uint8_t> arm_payload;
  arm_payload.reserve(16);
  for (int i = 0; i < 4; ++i) {
    const double p = (arm_idx_[i] >= 0) ? hw_cmd_pos_[arm_idx_[i]] : 0.0;
    const int16_t p_i16 = static_cast<int16_t>(std::clamp(std::lround(p * 1000.0), -32768L, 32767L));
    append_le<int16_t>(arm_payload, p_i16);
  }
  for (int i = 0; i < 4; ++i) {
    append_le<uint16_t>(arm_payload, 0);
  }
  send_frame(MSG_ARM_CMD, arm_payload);

  return hardware_interface::return_type::OK;
}

}  // namespace amr_ix1_hardware

PLUGINLIB_EXPORT_CLASS(amr_ix1_hardware::AmrIx1Hardware, hardware_interface::SystemInterface)
