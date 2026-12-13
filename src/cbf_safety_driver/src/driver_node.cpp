#include "cbf_safety_driver/driver_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace cbf_safety_driver {
namespace {

struct LinkStep {
  double x, y, z, sr, cr;
};

// Цепь звеньев Panda из simulation/scene.xml.
constexpr std::array<LinkStep, 7> kPandaChain{{
    {0.0, 0.0, 0.333, 0.0, 1.0},
    {0.0, 0.0, 0.0, -1.0, 0.0},
    {0.0, -0.316, 0.0, 1.0, 0.0},
    {0.0825, 0.0, 0.0, 1.0, 0.0},
    {-0.0825, 0.384, 0.0, -1.0, 0.0},
    {0.0, 0.0, 0.0, 1.0, 0.0},
    {0.088, 0.0, 0.0, 1.0, 0.0},
}};

constexpr std::array<const char*, 7> kArmJointNames{
    {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"}};

void compute_panda_fk_and_jac(const std::array<double, 7>& q,
                              Eigen::Vector3d& tcp_out,
                              Eigen::Matrix<double, 3, 7>& jac_out) {
  std::array<Eigen::Vector3d, 7> origins;
  std::array<Eigen::Vector3d, 7> axes;
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();

  for (size_t i = 0; i < 7; ++i) {
    const auto& s = kPandaChain[i];
    const double cq = std::cos(q[i]);
    const double sq = std::sin(q[i]);
    Eigen::Matrix4d step = Eigen::Matrix4d::Identity();
    step(0, 0) = cq;      step(0, 1) = -sq;      step(0, 2) = 0.0;   step(0, 3) = s.x;
    step(1, 0) = s.cr*sq; step(1, 1) = s.cr*cq;  step(1, 2) = -s.sr; step(1, 3) = s.y;
    step(2, 0) = s.sr*sq; step(2, 1) = s.sr*cq;  step(2, 2) = s.cr;  step(2, 3) = s.z;
    t = t * step;
    origins[i] = t.block<3, 1>(0, 3);
    axes[i] = t.block<3, 1>(0, 2);
  }

  // Сайт tcp смещён на 0.11 м по оси Z звена link7.
  tcp_out = origins[6] + 0.11 * axes[6];
  for (int i = 0; i < 7; ++i) {
    jac_out.col(i) = axes[i].cross(tcp_out - origins[i]);
  }
}

}  // namespace

CbfSafetyDriverNode::CbfSafetyDriverNode(const rclcpp::NodeOptions& options)
    : Node("cbf_safety_driver", options) {
  const std::string mode_str = this->declare_parameter<std::string>("safety_mode", "cbf_force");
  input_.zone_name = this->declare_parameter<std::string>("zone_name", "head");
  input_.zone_radius = this->declare_parameter<double>("zone_radius", 0.095);
  params_.v_limit = this->declare_parameter<double>("v_limit", 0.25);
  params_.alpha = this->declare_parameter<double>("alpha", 4.0);
  params_.d_active = this->declare_parameter<double>("d_active", 0.25);
  params_.d_safe = this->declare_parameter<double>("d_safe", 0.02);
  params_.r_reach = this->declare_parameter<double>("r_reach", 0.01);
  params_.eff_mass = this->declare_parameter<double>("eff_mass", 3.5);
  params_.qdot_max = this->declare_parameter<double>("qdot_max", 2.0);
  const double rate_hz = this->declare_parameter<double>("rate_hz", 50.0);

  filter_ = make_safety_filter(parse_safety_mode(mode_str), params_);
  compute_panda_fk_and_jac({0.0, -0.4, 0.0, -1.8, 0.0, 1.4, 0.0}, input_.tcp_pos, input_.jac_tcp);

  twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "desired_tcp_twist", 10,
      std::bind(&CbfSafetyDriverNode::on_twist, this, std::placeholders::_1));
  joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      std::bind(&CbfSafetyDriverNode::on_joints, this, std::placeholders::_1));

  status_pub_ = this->create_publisher<cbf_safety_interfaces::msg::SafetyStatus>("safety_status", 10);
  cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("arm_commands", 10);
  mode_srv_ = this->create_service<cbf_safety_interfaces::srv::SetSafetyMode>(
      "set_safety_mode",
      std::bind(&CbfSafetyDriverNode::on_set_mode, this, std::placeholders::_1, std::placeholders::_2));

  const auto period = std::chrono::duration<double>(1.0 / std::max(rate_hz, 1.0));
  timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&CbfSafetyDriverNode::on_control_tick, this));
  RCLCPP_INFO(this->get_logger(), "Запущен cbf_safety_driver (режим '%s', %.0f Гц)", mode_str.c_str(), rate_hz);
}

void CbfSafetyDriverNode::on_twist(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
  input_.v_desired = Eigen::Vector3d(msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z);
}

void CbfSafetyDriverNode::on_joints(const sensor_msgs::msg::JointState::SharedPtr msg) {
  // Извлекаем координаты манекена и углы суставов руки по именам из /joint_states.
  std::unordered_map<std::string, size_t> idx;
  for (size_t i = 0; i < msg->name.size(); ++i) {
    idx[msg->name[i]] = i;
  }

  auto get_pv = [&](const std::string& name, double& pos_out, double& vel_out) -> bool {
    const auto it = idx.find(name);
    if (it == idx.end() || it->second >= msg->position.size()) {
      return false;
    }
    pos_out = msg->position[it->second];
    vel_out = (it->second < msg->velocity.size()) ? msg->velocity[it->second] : 0.0;
    return true;
  };

  double hx = 0.0, hy = 0.0, hz = 0.0, hvx = 0.0, hvy = 0.0, hvz = 0.0;
  if (get_pv("human_x", hx, hvx) && get_pv("human_y", hy, hvy) && get_pv("human_z", hz, hvz)) {
    input_.zone_visible = true;
    input_.zone_center = Eigen::Vector3d(hx, hy, hz);
    input_.zone_vel = Eigen::Vector3d(hvx, hvy, hvz);
  } else {
    input_.zone_visible = false;
  }

  std::array<double, 7> q{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool have_arm = false;
  if (!msg->name.empty()) {
    have_arm = true;
    for (size_t i = 0; i < 7; ++i) {
      double dummy_vel = 0.0;
      if (!get_pv(kArmJointNames[i], q[i], dummy_vel)) {
        have_arm = false;
        break;
      }
    }
  } else if (msg->position.size() >= 7) {
    have_arm = true;
    for (size_t i = 0; i < 7; ++i) {
      q[i] = msg->position[i];
    }
  }

  if (have_arm) {
    compute_panda_fk_and_jac(q, input_.tcp_pos, input_.jac_tcp);
  }
}

void CbfSafetyDriverNode::on_set_mode(
    const std::shared_ptr<cbf_safety_interfaces::srv::SetSafetyMode::Request> req,
    std::shared_ptr<cbf_safety_interfaces::srv::SetSafetyMode::Response> res) {
  try {
    filter_ = make_safety_filter(parse_safety_mode(req->mode), params_);
    res->accepted = true;
    res->message = "Режим защиты переключён на " + req->mode;
  } catch (const std::invalid_argument& err) {
    res->accepted = false;
    res->message = err.what();
  }
}

void CbfSafetyDriverNode::on_control_tick() {
  const FilterOutput out = filter_->apply(input_);

  std_msgs::msg::Float64MultiArray cmd;
  cmd.data.assign(out.qdot_ref.data(), out.qdot_ref.data() + out.qdot_ref.size());
  cmd_pub_->publish(cmd);

  cbf_safety_interfaces::msg::SafetyStatus status;
  status.header.stamp = this->now();
  status.mode = to_string(filter_->mode());
  status.intervened = out.intervened;
  status.emergency_stop = out.emergency_stop;
  status.min_barrier_residual = out.min_barrier_residual;
  status.slack = out.slack;
  status.qp_ms = out.qp_ms;
  status_pub_->publish(status);
}

}  // namespace cbf_safety_driver
