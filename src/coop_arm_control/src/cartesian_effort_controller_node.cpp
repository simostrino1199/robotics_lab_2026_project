#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>

#include "coop_interfaces/action/arm_cartesian_task.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

using namespace std::chrono_literals;
using ArmCartesianTask = coop_interfaces::action::ArmCartesianTask;
using GoalHandleArm = rclcpp_action::ServerGoalHandle<ArmCartesianTask>;

namespace {
constexpr double kD1 = 0.18;
constexpr double kL1 = 0.36;
constexpr double kL2 = 0.34;
constexpr double kL3 = 0.14;

constexpr double kM1 = 1.50;
constexpr double kC1 = 0.18;
constexpr double kM2 = 1.20;
constexpr double kC2 = 0.17;
constexpr double kM3 = 0.50;
constexpr double kC3 = 0.07;
constexpr double kG = 9.81;

inline double wrapAngle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
}  // namespace

class CartesianEffortControllerNode : public rclcpp::Node {
 public:
  CartesianEffortControllerNode() : Node("cartesian_effort_controller_node") {
    kp_pos_ = this->declare_parameter<double>("kp_pos", 155.0);
    kd_pos_ = this->declare_parameter<double>("kd_pos", 19.0);
    ki_pos_ = this->declare_parameter<double>("ki_pos", 45.0);
    kp_phi_ = this->declare_parameter<double>("kp_phi", 8.0);
    kd_phi_ = this->declare_parameter<double>("kd_phi", 0.55);
    ki_phi_ = this->declare_parameter<double>("ki_phi", 1.5);
    dq_damping_ = this->declare_parameter<double>("joint_damping", 0.35);
    pos_tol_ = this->declare_parameter<double>("position_tolerance", 0.018);
    log_path_ = this->declare_parameter<std::string>("telemetry_csv", "/tmp/arm_telemetry.csv");

    effort_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/effort_controller/commands", 10);
    ee_pose_pub_ = this->create_publisher<geometry_msgs::msg::Point>(
        "/arm/ee_position", 10);

    joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 20,
        std::bind(&CartesianEffortControllerNode::jointStateCallback, this, std::placeholders::_1));

    action_server_ = rclcpp_action::create_server<ArmCartesianTask>(
        this, "/arm/cartesian_task",
        std::bind(&CartesianEffortControllerNode::handleGoal, this, std::placeholders::_1,
                  std::placeholders::_2),
        std::bind(&CartesianEffortControllerNode::handleCancel, this, std::placeholders::_1),
        std::bind(&CartesianEffortControllerNode::handleAccepted, this, std::placeholders::_1));

    log_file_.open(log_path_, std::ios::out | std::ios::trunc);
    if (log_file_.is_open()) {
      log_file_ << "time_s,x,y,z,phi,xd,yd,zd,phid,pos_err,q0,q1,q2,q3,tau0,tau1,tau2,tau3\n";
    }

    start_time_ = this->now();
    control_timer_ = this->create_wall_timer(
        5ms, std::bind(&CartesianEffortControllerNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(),
                "Cartesian Operational-Space Effort Controller ready (kp_pos=%.1f, kd_pos=%.1f).",
                kp_pos_, kd_pos_);
  }

  ~CartesianEffortControllerNode() override {
    if (log_file_.is_open()) {
      log_file_.close();
    }
  }

 private:
  Eigen::Vector4d computeFK(const Eigen::Vector4d& q) const {
    const double a1 = q(1);
    const double a2 = q(1) + q(2);
    const double a3 = q(1) + q(2) + q(3);

    const double r = kL1 * std::sin(a1) + kL2 * std::sin(a2) + kL3 * std::sin(a3);
    const double z = kD1 + kL1 * std::cos(a1) + kL2 * std::cos(a2) + kL3 * std::cos(a3);

    Eigen::Vector4d x;
    x(0) = r * std::cos(q(0));
    x(1) = r * std::sin(q(0));
    x(2) = z;
    x(3) = a3;
    return x;
  }

  Eigen::Matrix4d computeJacobian(const Eigen::Vector4d& q) const {
    const double a1 = q(1);
    const double a2 = q(1) + q(2);
    const double a3 = q(1) + q(2) + q(3);

    const double s1 = kL1 * std::sin(a1);
    const double s2 = kL2 * std::sin(a2);
    const double s3 = kL3 * std::sin(a3);

    const double c1 = kL1 * std::cos(a1);
    const double c2 = kL2 * std::cos(a2);
    const double c3 = kL3 * std::cos(a3);

    const double r = s1 + s2 + s3;
    const double c0 = std::cos(q(0));
    const double s0 = std::sin(q(0));

    const double dr1 = c1 + c2 + c3;
    const double dr2 = c2 + c3;
    const double dr3 = c3;

    const double dz1 = -(s1 + s2 + s3);
    const double dz2 = -(s2 + s3);
    const double dz3 = -s3;

    Eigen::Matrix4d J;
    J << -r * s0, c0 * dr1, c0 * dr2, c0 * dr3,
          r * c0, s0 * dr1, s0 * dr2, s0 * dr3,
          0.0,    dz1,      dz2,      dz3,
          0.0,    1.0,      1.0,      1.0;
    return J;
  }

  Eigen::Vector4d computeGravityTorque(const Eigen::Vector4d& q) const {
    const double a1 = q(1);
    const double a2 = q(1) + q(2);
    const double a3 = q(1) + q(2) + q(3);

    const double term3 = kM3 * kC3 * std::sin(a3);
    const double term2 = (kM2 * kC2 + kM3 * kL2) * std::sin(a2) + term3;
    const double term1 = (kM1 * kC1 + (kM2 + kM3) * kL1) * std::sin(a1) + term2;

    Eigen::Vector4d g;
    g(0) = 0.0;
    g(1) = -kG * term1;
    g(2) = -kG * term2;
    g(3) = -kG * term3;
    return g;
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::array<bool, 4> found{false, false, false, false};

    for (size_t i = 0; i < msg->name.size(); ++i) {
      int idx = -1;
      if (msg->name[i] == "j0") idx = 0;
      else if (msg->name[i] == "j1") idx = 1;
      else if (msg->name[i] == "j2") idx = 2;
      else if (msg->name[i] == "j3") idx = 3;

      if (idx >= 0) {
        if (i < msg->position.size()) q_(idx) = msg->position[i];
        if (i < msg->velocity.size()) {
          qd_(idx) = 0.30 * msg->velocity[i] + 0.70 * qd_(idx);
        }
        found[idx] = true;
      }
    }

    if (found[0] && found[1] && found[2] && found[3]) {
      if (!has_joint_state_) {
        has_joint_state_ = true;
        x_start_ = computeFK(q_);
        x_target_ = x_start_;
        x_des_ = x_start_;
        xd_des_.setZero();
        traj_active_ = false;
      }
    }
  }

  rclcpp_action::GoalResponse handleGoal(
      const rclcpp_action::GoalUUID&,
      std::shared_ptr<const ArmCartesianTask::Goal>) {
    if (!has_joint_state_) {
      RCLCPP_WARN(this->get_logger(), "Rejecting goal: no /joint_states received yet.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal_active_) {
      RCLCPP_WARN(this->get_logger(), "Rejecting goal: another Cartesian task is active.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleArm>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleArm> goal_handle) {
    std::thread{std::bind(&CartesianEffortControllerNode::executeGoal, this, std::placeholders::_1),
                goal_handle}
        .detach();
  }

  void executeGoal(const std::shared_ptr<GoalHandleArm> goal_handle) {
    const auto goal = goal_handle->get_goal();
    double duration = std::max(0.6, goal->duration_sec);

    Eigen::Vector4d target;
    if (goal->task_name == "HOME") {
      target << 0.20, 0.0, 0.48, M_PI;
    } else {
      target << goal->target_position.x, goal->target_position.y, goal->target_position.z,
          goal->target_pitch;
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      x_start_ = x_des_;
      x_target_ = target;
      traj_start_time_ = this->now();
      traj_duration_ = duration;
      traj_active_ = true;
      goal_active_ = true;
      err_int_.setZero();
      sq_err_sum_ = 0.0;
      err_samples_ = 0;
    }

    RCLCPP_INFO(this->get_logger(),
                "Executing Cartesian task '%s' -> (%.3f, %.3f, %.3f, phi=%.2f) in %.2fs",
                goal->task_name.c_str(), target(0), target(1), target(2), target(3), duration);

    auto feedback = std::make_shared<ArmCartesianTask::Feedback>();
    auto result = std::make_shared<ArmCartesianTask::Result>();

    rclcpp::Rate rate(20);
    const double max_wait = duration + 2.5;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        traj_active_ = false;
        goal_active_ = false;
        result->success = false;
        result->message = "Goal canceled";
        goal_handle->canceled(result);
        return;
      }

      double elapsed = 0.0;
      double pos_err = 0.0;
      Eigen::Vector4d x_cur;
      Eigen::Vector4d tau_cur;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        elapsed = (this->now() - traj_start_time_).seconds();
        x_cur = computeFK(q_);
        pos_err = (target.head<3>() - x_cur.head<3>()).norm();
        tau_cur = last_tau_;
      }

      feedback->progress = std::clamp(elapsed / duration, 0.0, 1.0);
      feedback->position_error = pos_err;
      for (int i = 0; i < 4; ++i) feedback->joint_efforts[i] = tau_cur(i);
      goal_handle->publish_feedback(feedback);

      if (elapsed >= duration && pos_err <= pos_tol_) {
        break;
      }
      if (elapsed >= max_wait) {
        break;
      }
      rate.sleep();
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    Eigen::Vector4d x_final = computeFK(q_);
    double final_err = (target.head<3>() - x_final.head<3>()).norm();
    double rms_err = (err_samples_ > 0) ? std::sqrt(sq_err_sum_ / err_samples_) : final_err;
    goal_active_ = false;

    result->final_position.x = x_final(0);
    result->final_position.y = x_final(1);
    result->final_position.z = x_final(2);
    result->final_position_error = final_err;
    result->rms_tracking_error = rms_err;
    result->success = (final_err <= 0.035);
    result->message = result->success ? "Cartesian target reached via Effort control"
                                      : "Cartesian target finished outside tight tolerance";

    RCLCPP_INFO(this->get_logger(),
                "Task '%s' finished: final_err=%.4f m, rms_err=%.4f m",
                goal->task_name.c_str(), final_err, rms_err);
    goal_handle->succeed(result);
  }

  void controlLoop() {
    Eigen::Vector4d q, qd, x_des, xd_des, tau;
    Eigen::Vector4d x_cur;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!has_joint_state_) return;

      q = q_;
      qd = qd_;

      // Quintic Cartesian trajectory interpolation
      if (traj_active_) {
        double t = (this->now() - traj_start_time_).seconds();
        double s_norm = std::clamp(t / traj_duration_, 0.0, 1.0);
        double s2 = s_norm * s_norm;
        double s3 = s2 * s_norm;
        double s4 = s3 * s_norm;
        double s5 = s4 * s_norm;

        double alpha = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
        double alpha_dot = (30.0 * s2 - 60.0 * s3 + 30.0 * s4) / traj_duration_;
        if (s_norm >= 1.0) alpha_dot = 0.0;

        Eigen::Vector4d delta = x_target_ - x_start_;
        delta(3) = wrapAngle(delta(3));

        x_des_ = x_start_ + alpha * delta;
        x_des_(3) = wrapAngle(x_des_(3));
        xd_des_ = alpha_dot * delta;
      }

      x_des = x_des_;
      xd_des = xd_des_;

      x_cur = computeFK(q);
      Eigen::Matrix4d J = computeJacobian(q);
      Eigen::Vector4d x_dot = J * qd;

      Eigen::Vector4d e_x = x_des - x_cur;
      e_x(3) = wrapAngle(e_x(3));
      Eigen::Vector4d ed_x = xd_des - x_dot;

      // Clamped anti-windup integral action
      constexpr double dt = 0.005;
      err_int_ += e_x * dt;
      for (int i = 0; i < 3; ++i) err_int_(i) = std::clamp(err_int_(i), -0.25, 0.25);
      err_int_(3) = std::clamp(err_int_(3), -0.4, 0.4);

      Eigen::Vector4d wrench;
      wrench(0) = kp_pos_ * e_x(0) + kd_pos_ * ed_x(0) + ki_pos_ * err_int_(0);
      wrench(1) = kp_pos_ * e_x(1) + kd_pos_ * ed_x(1) + ki_pos_ * err_int_(1);
      wrench(2) = kp_pos_ * e_x(2) + kd_pos_ * ed_x(2) + ki_pos_ * err_int_(2);
      wrench(3) = kp_phi_ * e_x(3) + kd_phi_ * ed_x(3) + ki_phi_ * err_int_(3);

      Eigen::Vector4d g_torque = computeGravityTorque(q);
      tau = J.transpose() * wrench + g_torque - dq_damping_ * qd;

      // Saturate to actuator limits
      tau(0) = std::clamp(tau(0), -60.0, 60.0);
      tau(1) = std::clamp(tau(1), -60.0, 60.0);
      tau(2) = std::clamp(tau(2), -60.0, 60.0);
      tau(3) = std::clamp(tau(3), -25.0, 25.0);
      last_tau_ = tau;

      if (goal_active_) {
        double track_err = e_x.head<3>().norm();
        sq_err_sum_ += track_err * track_err;
        err_samples_++;
      }

      if ((log_counter_++ % 4) == 0 && log_file_.is_open()) {
        double t_now = (this->now() - start_time_).seconds();
        double pos_err = (x_des.head<3>() - x_cur.head<3>()).norm();
        log_file_ << t_now << "," << x_cur(0) << "," << x_cur(1) << "," << x_cur(2) << ","
                  << x_cur(3) << "," << x_des(0) << "," << x_des(1) << "," << x_des(2) << ","
                  << x_des(3) << "," << pos_err << "," << q(0) << "," << q(1) << "," << q(2)
                  << "," << q(3) << "," << tau(0) << "," << tau(1) << "," << tau(2) << ","
                  << tau(3) << "\n";
        log_file_.flush();
      }
    }

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data = {tau(0), tau(1), tau(2), tau(3)};
    effort_pub_->publish(cmd);

    geometry_msgs::msg::Point ee_msg;
    ee_msg.x = x_cur(0);
    ee_msg.y = x_cur(1);
    ee_msg.z = x_cur(2);
    ee_pose_pub_->publish(ee_msg);
  }

  double kp_pos_, kd_pos_, ki_pos_;
  double kp_phi_, kd_phi_, ki_phi_;
  double dq_damping_, pos_tol_;
  std::string log_path_;

  std::mutex state_mutex_;
  bool has_joint_state_{false};
  bool traj_active_{false};
  bool goal_active_{false};

  Eigen::Vector4d q_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d qd_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d x_start_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d x_target_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d x_des_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d xd_des_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d err_int_{Eigen::Vector4d::Zero()};
  Eigen::Vector4d last_tau_{Eigen::Vector4d::Zero()};

  rclcpp::Time start_time_;
  rclcpp::Time traj_start_time_;
  double traj_duration_{1.0};
  double sq_err_sum_{0.0};
  size_t err_samples_{0};
  size_t log_counter_{0};
  std::ofstream log_file_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr effort_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr ee_pose_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp_action::Server<ArmCartesianTask>::SharedPtr action_server_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CartesianEffortControllerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
