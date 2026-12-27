#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/bool.hpp>

class PickupNode : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;

  explicit PickupNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class State
  {
    WAIT_READY,
    APPROACH,
    PICK,
    SUCTION_ON,
    WAIT_SEALED,
    LIFT,
    RELEASE,
    DONE,
    FAILED,
  };

  void step();
  void check_timeouts();
  void set_state(State state);
  void send_trajectory(const std::vector<double> & positions);
  void call_suction(bool enable);
  void on_goal_response(GoalHandle::SharedPtr goal_handle);
  void on_action_result(const GoalHandle::WrappedResult & result);
  void on_sealed(const std_msgs::msg::Bool::SharedPtr msg);
  void fail(const std::string & reason);
  static const char * state_name(State state);

  std::string arm_action_;
  std::string suction_service_;
  std::string sealed_topic_;

  std::vector<std::string> joint_names_;
  std::vector<double> approach_joints_;
  std::vector<double> pick_joints_;
  std::vector<double> lift_joints_;
  double trajectory_time_{2.0};
  double action_timeout_{10.0};
  double seal_timeout_{3.0};
  bool release_at_end_{false};

  State state_{State::WAIT_READY};
  rclcpp::Time state_started_{0, 0, RCL_ROS_TIME};
  bool sealed_{false};
  bool suction_enabled_{false};

  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr arm_client_;
  GoalHandle::SharedPtr current_goal_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr suction_client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sealed_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
