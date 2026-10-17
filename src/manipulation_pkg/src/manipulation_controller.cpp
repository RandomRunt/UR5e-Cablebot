#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <cablebot_interfaces/action/manipulate_cable.hpp>
#include <cablebot_interfaces/msg/workspace_waypoints.hpp>
#include <cablebot_interfaces/msg/connector_detection.hpp>
#include <cablebot_interfaces/msg/port_detection.hpp>
#include <cablebot_interfaces/msg/gripper_state.hpp>
#include <cablebot_interfaces/srv/verify_connection.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include "manipulation_pkg/task_modules.hpp"

class ManipulationController : public rclcpp::Node {
 public:
  using Task = cablebot_interfaces::action::ManipulateCable;
  using Handle = rclcpp_action::ServerGoalHandle<Task>;
  ManipulationController() : Node("manipulation_controller") {
    declare_parameter("enable_visual_port_refinement", false);
    declare_parameter("planning_group", "ur_manipulator");
    declare_parameter("tcp_link", "gripper_tcp");
    server_ = rclcpp_action::create_server<Task>(this, "/manipulate_cable",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal>) {
        RCLCPP_WARN(get_logger(), "Rejected: manipulation is a non-moving scaffold");
        return rclcpp_action::GoalResponse::REJECT;
      },
      [](std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::REJECT; },
      [](std::shared_ptr<Handle>) {});
    verify_ = create_client<cablebot_interfaces::srv::VerifyConnection>("/verify_connection");
    gripper_ = rclcpp_action::create_client<control_msgs::action::GripperCommand>(this, "/gripper_command");
    waypoints_ = create_subscription<cablebot_interfaces::msg::WorkspaceWaypoints>(
      "/workspace_waypoints", 10, [](cablebot_interfaces::msg::WorkspaceWaypoints::ConstSharedPtr) {});
    connector_ = create_subscription<cablebot_interfaces::msg::ConnectorDetection>(
      "/cable_pose", 10, [](cablebot_interfaces::msg::ConnectorDetection::ConstSharedPtr) {});
    ports_ = create_subscription<cablebot_interfaces::msg::PortDetection>(
      "/port_pose", 10, [](cablebot_interfaces::msg::PortDetection::ConstSharedPtr) {
        // TODO: accept only if refinement enabled, fresh and correct target ID.
      });
    grip_ = create_subscription<cablebot_interfaces::msg::GripperState>(
      "/gripper_state", 10, [](cablebot_interfaces::msg::GripperState::ConstSharedPtr) {});
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [](sensor_msgs::msg::JointState::ConstSharedPtr) {});
    wrench_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      "/tcp_wrench", 10, [](geometry_msgs::msg::WrenchStamped::ConstSharedPtr) {});
    // TODO: initialise MoveGroupInterface after shared ownership exists.
    // Keep monitoring/cancellation callbacks responsive while task work executes.
  }
 private:
  rclcpp_action::Server<Task>::SharedPtr server_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_;
  rclcpp::Client<cablebot_interfaces::srv::VerifyConnection>::SharedPtr verify_;
  rclcpp::Subscription<cablebot_interfaces::msg::WorkspaceWaypoints>::SharedPtr waypoints_;
  rclcpp::Subscription<cablebot_interfaces::msg::ConnectorDetection>::SharedPtr connector_;
  rclcpp::Subscription<cablebot_interfaces::msg::PortDetection>::SharedPtr ports_;
  rclcpp::Subscription<cablebot_interfaces::msg::GripperState>::SharedPtr grip_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ManipulationController>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
