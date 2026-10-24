#include <atomic>
#include <cmath>
#include <mutex>
#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <cablebot_interfaces/srv/move_to_pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// Same endpoint is used by mission steps and independent planning tests.
class MotionController : public rclcpp::Node {
 public:
  using Move = cablebot_interfaces::srv::MoveToPose;
  MotionController() : Node("motion_controller", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {}
  template<class T> T param(const std::string &name, T value) {
    if (!has_parameter(name)) declare_parameter<T>(name, value);
    return get_parameter(name).get_value<T>();
  }
  void initialise() {
    required_objects_ = param<std::vector<std::string>>("required_scene_objects", {});
    enabled_ = param<bool>("execution_enabled", false);
    scene_ready_ = param<bool>("scene_ready", false);
    payload_ready_ = param<bool>("payload_geometry_configured", false);
    group_name_ = param<std::string>("planning_group", "ur_manipulator");
    tcp_ = param<std::string>("tcp_link", "gripper_tcp");
    frame_ = param<std::string>("frame", "base_link");
    speed_ = param<double>("velocity_scale", 0.05);
    accel_ = param<double>("acceleration_scale", 0.05);
    dims_ = param<std::vector<double>>("payload_dimensions", {0.06, 0.025, 0.025});
    offset_ = param<std::vector<double>>("payload_offset", {0.0, 0.0, 0.03});
    touch_ = param<std::vector<std::string>>("touch_links", {tcp_});
    if (!(speed_ > 0 && speed_ <= 1 && accel_ > 0 && accel_ <= 1))
      throw std::runtime_error("Motion scaling must be in (0, 1]");
    move_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), group_name_);
    if (!move_->getRobotModel()->hasLinkModel(tcp_))
      throw std::runtime_error("tcp_link is absent from robot model");
    move_->setEndEffectorLink(tcp_);
    move_->setPoseReferenceFrame(frame_);
    move_->setPlanningTime(10.0);
    move_->setMaxVelocityScalingFactor(speed_);
    move_->setMaxAccelerationScalingFactor(accel_);
    work_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    stop_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    service_ = create_service<Move>("/motion/move", [this](Move::Request::SharedPtr req, Move::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->reason = "Motion busy"; return; }
      try {
        if (stopped_) throw std::runtime_error("Motion stop latched; confirm stationary then call /motion/rearm");
        if (req->execute && (!enabled_ || !scene_ready_))
          throw std::runtime_error("Execution disabled or collision scene not validated");
        if (req->target.header.frame_id != frame_)
          throw std::runtime_error("Target must be expressed in configured frame");
        const auto &p = req->target.pose.position;
        auto pose = req->target.pose;
        auto &q = pose.orientation;
        double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(norm) || norm < 1e-6)
          throw std::runtime_error("Invalid target pose");
        q.x/=norm; q.y/=norm; q.z/=norm; q.w/=norm;
        checkRequiredScene();
        move_->setStartStateToCurrentState();
        move_->clearPoseTargets();
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        if (req->cartesian) {
          moveit_msgs::msg::RobotTrajectory trajectory;
          res->fraction = move_->computeCartesianPath({pose}, 0.005, 1.5, trajectory, true);
          if (res->fraction < 0.999)
            throw std::runtime_error("Cartesian path incomplete; nothing executed");
          auto state = move_->getCurrentState(2.0);
          if (!state) throw std::runtime_error("No fresh robot state");
          robot_trajectory::RobotTrajectory timed(move_->getRobotModel(), group_name_);
          timed.setRobotTrajectoryMsg(*state, trajectory);
          trajectory_processing::IterativeParabolicTimeParameterization timing;
          if (!timing.computeTimeStamps(timed, speed_, accel_))
            throw std::runtime_error("Trajectory timing failed");
          timed.getRobotTrajectoryMsg(plan.trajectory_);
        } else {
          move_->setPoseTarget(pose, tcp_);
          if (move_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
            throw std::runtime_error("Planning failed");
          res->fraction = 1.0;
        }
        move_->clearPoseTargets();
        if (stopped_) throw std::runtime_error("Stop requested during planning");
        if (req->execute) checkRequiredScene();
        if (req->execute && move_->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
          throw std::runtime_error("Trajectory execution failed/stopped");
        if (stopped_) throw std::runtime_error("Motion stopped");
        res->success = true;
        res->reason = req->execute ? "Executed" : "Plan valid; not executed";
      } catch (const std::exception &e) {
        move_->clearPoseTargets();
        res->reason = e.what();
      }
    }, rmw_qos_profile_services_default, stop_group_);
    stop_ = create_service<std_srvs::srv::Trigger>("/motion/stop", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
      stopped_ = true;
      move_->stop();
      res->success = true;
      res->message = "Trajectory stop requested; confirm robot stationary";
    }, rmw_qos_profile_services_default, stop_group_);
    rearm_ = create_service<std_srvs::srv::Trigger>("/motion/rearm", [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->message = "Motion still busy"; return; }
      stopped_ = false;
      res->success = true;
      res->message = "Stop latch cleared; no motion commanded";
    }, rmw_qos_profile_services_default, stop_group_);
    payload_ = create_service<std_srvs::srv::SetBool>("/motion/held_connector", [this](std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->message = "Motion busy"; return; }
      if (!payload_ready_ || dims_.size()!=3 || offset_.size()!=3) {
        res->message = "Configure measured payload dimensions/offset first"; return;
      }
      for (double d : dims_) if (!(d>0 && std::isfinite(d))) { res->message="Invalid payload dimensions"; return; }
      for (double d : offset_) if (!std::isfinite(d)) { res->message="Invalid payload offset"; return; }
      moveit_msgs::msg::AttachedCollisionObject object;
      object.link_name = tcp_;
      object.touch_links = touch_;
      object.object.id = "held_connector";
      object.object.header.frame_id = tcp_;
      object.object.operation = req->data ? moveit_msgs::msg::CollisionObject::ADD : moveit_msgs::msg::CollisionObject::REMOVE;
      if (req->data) {
        shape_msgs::msg::SolidPrimitive box;
        box.type = box.BOX; box.dimensions.assign(dims_.begin(), dims_.end());
        geometry_msgs::msg::Pose pose;
        pose.orientation.w=1.0;
        pose.position.x=offset_[0]; pose.position.y=offset_[1]; pose.position.z=offset_[2];
        object.object.primitives.push_back(box);
        object.object.primitive_poses.push_back(pose);
      }
      res->success = scene_.applyAttachedCollisionObject(object);
      res->message = res->success ? "Payload scene updated" : "Scene update failed";
    }, rmw_qos_profile_services_default, stop_group_);
    RCLCPP_INFO(get_logger(), "Motion ready; execution=%s", enabled_ ? "enabled" : "disabled");
  }
 private:
  void checkRequiredScene() {
    if (required_objects_.empty()) return;
    auto objects = scene_.getObjects(required_objects_);
    for (const auto &id : required_objects_)
      if (objects.find(id) == objects.end())
        throw std::runtime_error("Required simulation collision object missing: " + id);
  }
  bool enabled_, scene_ready_, payload_ready_;
  double speed_, accel_;
  std::atomic<bool> stopped_{false};
  std::mutex mutex_;
  std::string frame_, tcp_, group_name_;
  std::vector<double> dims_, offset_;
  std::vector<std::string> touch_, required_objects_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  rclcpp::CallbackGroup::SharedPtr work_group_, stop_group_;
  rclcpp::Service<Move>::SharedPtr service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_, rearm_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr payload_;
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node=std::make_shared<MotionController>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  // Spin MoveIt callbacks while model/state acquisition and service work run.
  std::thread spin([&executor] { executor.spin(); });
  try { node->initialise(); }
  catch (const std::exception &e) { RCLCPP_ERROR(node->get_logger(), "%s", e.what()); rclcpp::shutdown(); spin.join(); return 1; }
  spin.join();
  rclcpp::shutdown();
  return 0;
}
