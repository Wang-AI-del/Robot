#include "training_control/pickup_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

using namespace std::chrono_literals;

PickupNode::PickupNode(const rclcpp::NodeOptions & options)
: Node("pickup_node", options)
{
  arm_action_ = declare_parameter<std::string>(
    "arm_action", "/arm_controller/follow_joint_trajectory");
  suction_service_ = declare_parameter<std::string>(
    "suction_service", "/suction/set");
  sealed_topic_ = declare_parameter<std::string>(
    "sealed_topic", "/suction/sealed");

  joint_names_ = declare_parameter<std::vector<std::string>>(
    "joint_names", {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint"});
  approach_joints_ = declare_parameter<std::vector<double>>(
    "approach_joints", std::vector<double>{});
  pick_joints_ = declare_parameter<std::vector<double>>(
    "pick_joints", std::vector<double>{});
  lift_joints_ = declare_parameter<std::vector<double>>(
    "lift_joints", std::vector<double>{});
  trajectory_time_ = declare_parameter<double>("trajectory_time", 2.0);
  action_timeout_ = declare_parameter<double>("action_timeout", 10.0);
  seal_timeout_ = declare_parameter<double>("seal_timeout", 3.0);
  release_at_end_ = declare_parameter<bool>("release_at_end", false);

  arm_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
    this, arm_action_);
  suction_client_ = create_client<std_srvs::srv::SetBool>(suction_service_);

  sealed_sub_ = create_subscription<std_msgs::msg::Bool>(
    sealed_topic_, rclcpp::QoS(1).transient_local(),
    std::bind(&PickupNode::on_sealed, this, std::placeholders::_1));

  timer_ = create_wall_timer(100ms, std::bind(&PickupNode::step, this));

  set_state(State::WAIT_READY);
  RCLCPP_INFO(
    get_logger(), "waiting for action '%s' and service '%s'",
    arm_action_.c_str(), suction_service_.c_str());
}

const char * PickupNode::state_name(State state)
{
  switch (state) {
    case State::WAIT_READY: return "WAIT_READY";
    case State::APPROACH: return "APPROACH";
    case State::PICK: return "PICK";
    case State::SUCTION_ON: return "SUCTION_ON";
    case State::WAIT_SEALED: return "WAIT_SEALED";
    case State::LIFT: return "LIFT";
    case State::RELEASE: return "RELEASE";
    case State::DONE: return "DONE";
    case State::FAILED: return "FAILED";
  }
  return "UNKNOWN";
}

void PickupNode::set_state(State state)
{
  state_ = state;
  state_started_ = now();
  RCLCPP_INFO(get_logger(), "state -> %s", state_name(state));
}

void PickupNode::step()
{
  if (state_ == State::DONE || state_ == State::FAILED) {
    return;
  }

  check_timeouts();
  if (state_ == State::FAILED) {
    return;
  }

  if (state_ == State::WAIT_READY) {
    if (!arm_client_->action_server_is_ready() ||
      !suction_client_->service_is_ready())
    {
      return;
    }
    set_state(State::APPROACH);
    send_trajectory(approach_joints_);
    return;
  }

  if (state_ == State::WAIT_SEALED && sealed_) {
    set_state(State::LIFT);
    send_trajectory(lift_joints_);
    return;
  }

  if (state_ == State::LIFT && !sealed_) {
    fail("seal lost during lift");
  }
}

void PickupNode::check_timeouts()
{
  double timeout = 0.0;
  if (state_ == State::APPROACH || state_ == State::PICK ||
    state_ == State::LIFT)
  {
    timeout = action_timeout_;
  } else if (state_ == State::SUCTION_ON ||
    state_ == State::WAIT_SEALED || state_ == State::RELEASE)
  {
    timeout = seal_timeout_;
  } else {
    return;
  }

  if ((now() - state_started_).seconds() > timeout) {
    fail(std::string("timeout in ") + state_name(state_));
  }
}

void PickupNode::send_trajectory(const std::vector<double> & positions)
{
  if (positions.size() != joint_names_.size()) {
    fail("joint position vector size mismatch");
    return;
  }

  if (!arm_client_->action_server_is_ready()) {
    fail("arm action server is not ready");
    return;
  }

  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = joint_names_;

  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = positions;
  const double whole_seconds = std::floor(trajectory_time_);
  point.time_from_start.sec = static_cast<int32_t>(whole_seconds);
  point.time_from_start.nanosec =
    static_cast<uint32_t>((trajectory_time_ - whole_seconds) * 1e9);
  goal.trajectory.points.push_back(point);

  rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions options;
  options.goal_response_callback =
    std::bind(&PickupNode::on_goal_response, this, std::placeholders::_1);
  options.result_callback =
    std::bind(&PickupNode::on_action_result, this, std::placeholders::_1);

  RCLCPP_INFO(
    get_logger(), "sending trajectory from %s", state_name(state_));
  arm_client_->async_send_goal(goal, options);
}

void PickupNode::on_goal_response(GoalHandle::SharedPtr goal_handle)
{
  if (state_ == State::FAILED) {
    return;
  }
  if (!goal_handle) {
    fail("trajectory goal rejected");
    return;
  }
  current_goal_ = goal_handle;
  RCLCPP_INFO(get_logger(), "trajectory goal accepted");
}

void PickupNode::on_action_result(const GoalHandle::WrappedResult & result)
{
  if (state_ == State::FAILED) {
    return;
  }
  current_goal_.reset();

  if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    fail("trajectory action did not succeed");
    return;
  }
  if (!result.result ||
    result.result->error_code != FollowJointTrajectory::Result::SUCCESSFUL)
  {
    const std::string error = result.result ? result.result->error_string :
      "empty trajectory result";
    fail("trajectory controller error: " + error);
    return;
  }

  RCLCPP_INFO(get_logger(), "trajectory result successful");

  if (state_ == State::APPROACH) {
    set_state(State::PICK);
    send_trajectory(pick_joints_);
  } else if (state_ == State::PICK) {
    set_state(State::SUCTION_ON);
    call_suction(true);
  } else if (state_ == State::LIFT) {
    if (release_at_end_) {
      set_state(State::RELEASE);
      call_suction(false);
    } else {
      set_state(State::DONE);
      RCLCPP_INFO(get_logger(), "pickup sequence complete");
    }
  }
}

void PickupNode::call_suction(bool enable)
{
  if (!suction_client_->service_is_ready()) {
    fail("suction service is not ready");
    return;
  }

  suction_enabled_ = enable;
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = enable;
  RCLCPP_INFO(
    get_logger(), "requesting suction %s", enable ? "ON" : "OFF");
  suction_client_->async_send_request(
    request,
    [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      if (state_ == State::FAILED) {
        return;
      }
      auto response = future.get();
      if (!response->success) {
        fail("suction service rejected request");
        return;
      }
      if (state_ == State::SUCTION_ON) {
        set_state(State::WAIT_SEALED);
      } else if (state_ == State::RELEASE) {
        set_state(State::DONE);
        RCLCPP_INFO(get_logger(), "pickup and release complete");
      }
    });
}

void PickupNode::on_sealed(const std_msgs::msg::Bool::SharedPtr msg)
{
  sealed_ = msg->data;
  RCLCPP_INFO(get_logger(), "suction sealed: %s", sealed_ ? "true" : "false");
}

void PickupNode::fail(const std::string & reason)
{
  if (state_ == State::FAILED) {
    return;
  }
  RCLCPP_ERROR(
    get_logger(), "FAILED in %s: %s", state_name(state_), reason.c_str());
  set_state(State::FAILED);

  if (current_goal_) {
    arm_client_->async_cancel_goal(current_goal_);
    current_goal_.reset();
  }
  if (suction_enabled_ || sealed_) {
    call_suction(false);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PickupNode>());
  rclcpp::shutdown();
  return 0;
}
