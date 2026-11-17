#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <memory>
#include <thread>
#include <tuple>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cablebot_interfaces/srv/move_to_pose.hpp>
#include <cablebot_interfaces/srv/move_to_named.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <moveit/collision_detection/collision_matrix.h>
#include <shape_msgs/msg/solid_primitive.hpp>

// Same endpoint is used by mission steps, the representative path and
// independent planning tests.
//   /motion/move   free-space or Cartesian pose target
//   /motion/named  free-space joint target from parameters (e.g. home)
// Free-space moves behave like a UR movej: the goal is the collision-free IK
// solution nearest the current joints (several seeds, joints wrapped by 2*pi),
// reached by a straight joint-space Pilz PTP motion. OMPL (RRTConnect) is the
// fallback when that straight motion collides or Pilz is unavailable.
//   /motion/stop, /motion/rearm, /motion/held_connector
//   /motion/insertion_contact  allow ONLY held_connector <-> insertion_contact_objects
//                              (e.g. backplate) so the plug may enter the port
//   /motion/table_contact      allow ONLY table_contact_links <-> table_contact_objects
//                              (finger tips vs table) for a force-guarded descent
// Execution requires execution_enabled AND scene_ready; plan-only otherwise.
class MotionController : public rclcpp::Node {
 public:
  using Move = cablebot_interfaces::srv::MoveToPose;
  using Named = cablebot_interfaces::srv::MoveToNamed;
  using Plan = moveit::planning_interface::MoveGroupInterface::Plan;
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
    cartesian_speed_ = param<double>("cartesian_velocity_scale", 0.03);
    planner_id_ = param<std::string>("planner_id", "RRTConnectkConfigDefault");
    planning_time_ = param<double>("planning_time", 5.0);
    attempts_ = param<int>("planning_attempts", 5);
    step_ = param<double>("cartesian_step", 0.002);
    jump_ = param<double>("cartesian_jump_threshold", 0.0);
    min_fraction_ = param<double>("cartesian_min_fraction", 0.999);
    seeded_ik_ = param<bool>("seeded_ik_goal", true);
    ptp_pipeline_ = param<std::string>("ptp_pipeline", "pilz_industrial_motion_planner");
    ptp_planner_ = param<std::string>("ptp_planner_id", "PTP");
    ompl_pipeline_ = param<std::string>("ompl_pipeline", "ompl");
    max_joint_rate_ = param<double>("cartesian_max_joint_rate", 15.0);
    line_margin_ = param<double>("line_singularity_margin", 0.15);
    line_extension_ = param<double>("line_check_extension", 0.05);
    // Arm configuration for IK goals: +1/-1 = sign of the elbow joint / of
    // sin(wrist 2) ("wrist up" vs "wrist down"); 0 = same as the home posture.
    preferred_elbow_ = param<int>("preferred_elbow_sign", 0);
    preferred_wrist_ = param<int>("preferred_wrist_sign", 0);
    // Wrist configuration when the target tool axis is (nearly) horizontal, e.g.
    // inserting a plug from the side just above the table (0 = as above).
    horizontal_wrist_ = param<int>("horizontal_tool_wrist_sign", 0);
    ik_timeout_ = param<double>("ik_timeout", 0.5);
    dims_ = param<std::vector<double>>("payload_dimensions", {0.06, 0.025, 0.025});
    offset_ = param<std::vector<double>>("payload_offset", {0.0, 0.0, 0.03});
    auto touch = param<std::vector<std::string>>("touch_links", {tcp_});
    contact_objects_ = param<std::vector<std::string>>("insertion_contact_objects", {"backplate", "pc_case"});
    table_links_ = param<std::vector<std::string>>("table_contact_links", {"gripper_jaws_link"});
    table_objects_ = param<std::vector<std::string>>("table_contact_objects", {"table"});
    for (const auto &name : param<std::vector<std::string>>("named_target_names", {"home"}))
      named_[name] = param<std::vector<double>>("named_targets." + name,
          name == "home" ? std::vector<double>{-0.0052, -1.3671, 0.9458, -1.1493, -1.5727, -0.0086}
                         : std::vector<double>{});
    for (double s : {speed_, accel_, cartesian_speed_})
      if (!(s > 0 && s <= 1)) throw std::runtime_error("Motion scaling must be in (0, 1]");
    if (!(step_ > 0 && step_ <= 0.05) || !(min_fraction_ > 0 && min_fraction_ <= 1) ||
        !(planning_time_ > 0) || attempts_ < 1)
      throw std::runtime_error("Invalid planning/Cartesian parameters");
    move_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), group_name_);
    const auto model = move_->getRobotModel();
    if (!model->hasLinkModel(tcp_))
      throw std::runtime_error("tcp_link is absent from robot model");
    // Touch links that do not exist in this model (e.g. no gripper) are ignored.
    for (const auto &link : touch) if (model->hasLinkModel(link)) touch_.push_back(link);
    if (touch_.empty()) touch_.push_back(tcp_);
    const auto *group = model->getJointModelGroup(group_name_);
    for (const auto &[name, joints] : named_)
      if (joints.size() != group->getVariableCount())
        throw std::runtime_error("named_targets." + name + " must list every joint of " + group_name_);
    move_->setEndEffectorLink(tcp_);
    move_->setPoseReferenceFrame(frame_);
    useOmpl();
    move_->setPlanningTime(planning_time_);
    move_->setNumPlanningAttempts(attempts_);
    move_->setMaxVelocityScalingFactor(speed_);
    move_->setMaxAccelerationScalingFactor(accel_);
    display_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path", 10);
    target_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/motion/target_pose", 10);
    ik_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik", rmw_qos_profile_services_default, ik_group_);
    validity_client_ = create_client<moveit_msgs::srv::GetStateValidity>("/check_state_validity",
                                                                         rmw_qos_profile_services_default, ik_group_);
    work_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    stop_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    service_ = create_service<Move>("/motion/move", [this](Move::Request::SharedPtr req, Move::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->reason = "Motion busy"; return; }
      try {
        checkGates(req->execute);
        if (req->target.header.frame_id != frame_)
          throw std::runtime_error("Target must be expressed in configured frame");
        const auto &p = req->target.pose.position;
        auto pose = req->target.pose;
        auto &q = pose.orientation;
        double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
        if (std::isfinite(norm) && norm < 1e-9) {
          // All-zero quaternion = keep the TCP's current orientation (move the
          // position only), e.g. the terminal plan/move/linear commands.
          auto state = move_->getCurrentState(2.0);
          if (!state) throw std::runtime_error("No fresh robot state");
          const Eigen::Quaterniond now_q((state->getGlobalLinkTransform(frame_).inverse() *
                                          state->getGlobalLinkTransform(tcp_)).rotation());
          q.x = now_q.x(); q.y = now_q.y(); q.z = now_q.z(); q.w = now_q.w();
          norm = 1.0;
        }
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(norm) || norm < 1e-6)
          throw std::runtime_error("Invalid target pose");
        q.x/=norm; q.y/=norm; q.z/=norm; q.w/=norm;
        geometry_msgs::msg::PoseStamped shown;
        shown.header.frame_id = frame_; shown.header.stamp = now(); shown.pose = pose;
        target_pub_->publish(shown);
        checkRequiredScene();
        move_->setStartStateToCurrentState();
        move_->clearPoseTargets();
        Plan plan;
        if (req->cartesian) {
          // Straight-line TCP path (alignment/insertion/approach/lift).
          moveit_msgs::msg::RobotTrajectory trajectory;
          res->fraction = move_->computeCartesianPath({pose}, step_, jump_, trajectory, true);
          if (res->fraction < min_fraction_)
            throw std::runtime_error("Cartesian path incomplete (" + std::to_string(res->fraction) +
                                     "); nothing executed");
          auto state = move_->getCurrentState(2.0);
          if (!state) throw std::runtime_error("No fresh robot state");
          checkJointSteps(*state, trajectory);
          robot_trajectory::RobotTrajectory timed(move_->getRobotModel(), group_name_);
          timed.setRobotTrajectoryMsg(*state, trajectory);
          trajectory_processing::IterativeParabolicTimeParameterization timing;
          double scale = cartesian_speed_;
          if (req->velocity_scale > 0 && std::isfinite(req->velocity_scale))
            scale = std::min(scale, req->velocity_scale);  // slower only
          if (!timing.computeTimeStamps(timed, scale, std::min(accel_, scale)))
            throw std::runtime_error("Trajectory timing failed");
          timed.getRobotTrajectoryMsg(plan.trajectory_);
          moveit::core::robotStateToRobotStateMsg(*state, plan.start_state_);
        } else {
          if (req->velocity_scale > 0 && std::isfinite(req->velocity_scale))
            move_->setMaxVelocityScalingFactor(std::min(speed_, req->velocity_scale));
          // Free-space move: nearest IK goal, Pilz PTP then OMPL; pose goal last.
          bool planned = false;
          if (seeded_ik_) {
            std::vector<std::vector<double>> goals;
            std::string why;
            const auto &f = req->follow_up;
            if (std::isfinite(f.x) && std::isfinite(f.y) && std::isfinite(f.z) &&
                std::sqrt(f.x*f.x + f.y*f.y + f.z*f.z) > 1e-4) {
              // Solve the END of the follow-up line first, then this target seeded
              // from it: both lie on one IK branch, so the later Cartesian line works.
              auto end = pose;
              end.position.x += f.x; end.position.y += f.y; end.position.z += f.z;
              const auto ends = ikCandidates(end, why);
              const auto &o = pose.orientation;
              const bool tool_down = 1.0 - 2.0 * (o.x * o.x + o.y * o.y) < -0.9;
              for (size_t i = 0; i < ends.size() && i < kIkAlternatives; ++i) {
                // Walk the line backwards from its end: this start is on the end's
                // branch by construction. Separate IK of the start is only the fallback.
                auto starts = ikCandidates(pose, why, &ends[i]);
                std::vector<double> walked;
                if (walkBack(ends[i], pose, walked)) starts.insert(starts.begin(), walked);
                for (size_t k = 0; k < starts.size() && k < kIkAlternatives; ++k) {
                  // Gripper pointing down (above a cable): only the working posture (preferred
                  // elbow and wrist sides, facing the target), never a flipped one; the mission then
                  // tries a lower waypoint. Turning moves (gripper to horizontal) are unchanged.
                  if (tool_down && !workConfiguration(starts[k], pose)) {
                    RCLCPP_INFO(get_logger(), "Start %s rejected: would flip the arm configuration",
                                fmt(starts[k]).c_str());
                    continue;
                  }
                  // Wrap first: KDL follows a different path from a start 2*pi away.
                  wrapNear(starts[k], move_->getCurrentJointValues());
                  if (!lineWorks(starts[k], pose, f, why)) {
                    RCLCPP_INFO(get_logger(), "Start %s rejected: %s", fmt(starts[k]).c_str(), why.c_str());
                    continue;
                  }
                  goals.push_back(starts[k]);
                  break;
                }
              }
              // Never fall through to an unchecked pose goal: its arm configuration
              // could turn the straight line after it into a wild joint motion.
              if (goals.empty())
                throw std::runtime_error("No arm configuration can do the straight line after this move: " + why);
            } else {
              goals = ikCandidates(pose, why);
            }
            // The nearest solution can be valid yet unreachable by a straight motion
            // (e.g. an awkward arm posture whose path sweeps a wall): try the next
            // nearest ones with PTP before falling back to OMPL on the nearest.
            for (size_t i = 0; i < goals.size() && i < kIkAlternatives && !planned; ++i) {
              planned = planPtpChain(goals[i], plan);
              if (planned && i > 0)
                RCLCPP_INFO(get_logger(), "Nearest IK goal blocked; using alternative %zu: %s", i, fmt(goals[i]).c_str());
            }
            if (!planned && !goals.empty()) {
              if (!ptp_pipeline_.empty())
                RCLCPP_WARN(get_logger(), "PTP blocked for %zu IK goals; using %s",
                            std::min(goals.size(), kIkAlternatives), planner_id_.c_str());
              useOmpl();
              planned = move_->setJointValueTarget(goals[0]) &&
                        move_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
            }
            if (!planned) RCLCPP_WARN(get_logger(), "Seeded IK goal failed (%s); retrying with pose goal",
                                      why.empty() ? "planning" : why.c_str());
          }
          if (!planned) {
            useOmpl();
            move_->setPoseTarget(pose, tcp_);
            if (move_->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
              throw std::runtime_error("Planning failed");
          }
          res->fraction = 1.0;
          move_->setMaxVelocityScalingFactor(speed_);
        }
        move_->clearPoseTargets();
        res->reason = finish(plan, req->execute);
        res->success = true;
      } catch (const std::exception &e) {
        move_->clearPoseTargets();
        move_->setMaxVelocityScalingFactor(speed_);
        res->reason = e.what();
      }
    }, rmw_qos_profile_services_default, stop_group_);

    named_service_ = create_service<Named>("/motion/named", [this](Named::Request::SharedPtr req, Named::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->reason = "Motion busy"; return; }
      try {
        checkGates(req->execute);
        auto found = named_.find(req->name);
        if (found == named_.end()) throw std::runtime_error("Unknown named target: " + req->name);
        checkRequiredScene();
        move_->setStartStateToCurrentState();
        move_->clearPoseTargets();
        Plan plan;
        if (!planJoints(found->second, plan))
          throw std::runtime_error("Planning failed (or named target outside joint limits)");
        res->reason = finish(plan, req->execute);
        res->success = true;
      } catch (const std::exception &e) {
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
      if (res->success && !req->data) {
        // Detaching leaves the box behind as a WORLD object at the TCP, where it
        // would collide with the jaws; remove it from the world as well.
        moveit_msgs::msg::CollisionObject world;
        world.id = "held_connector";
        world.header.frame_id = frame_;
        world.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        res->success = scene_.applyCollisionObject(world);
      }
      res->message = res->success ? (req->data ? "Held connector attached" : "Held connector removed")
                                  : "Scene update failed";
    }, rmw_qos_profile_services_default, stop_group_);
    scene_client_ = create_client<moveit_msgs::srv::GetPlanningScene>("/get_planning_scene",
                                                                       rmw_qos_profile_services_default, ik_group_);
    contact_ = create_service<std_srvs::srv::SetBool>("/motion/insertion_contact", [this](std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->message = "Motion busy"; return; }
      try {
        setContact({"held_connector"}, contact_objects_, req->data);
        res->success = true;
        res->message = std::string(req->data ? "Allowed" : "Revoked") +
                       " held_connector contact with insertion objects; all other checks unchanged";
      } catch (const std::exception &e) {
        res->message = e.what();
      }
    }, rmw_qos_profile_services_default, stop_group_);
    table_contact_ = create_service<std_srvs::srv::SetBool>("/motion/table_contact", [this](std_srvs::srv::SetBool::Request::SharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
      std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
      if (!lock.owns_lock()) { res->message = "Motion busy"; return; }
      try {
        setContact(table_links_, table_objects_, req->data);
        res->success = true;
        res->message = std::string(req->data ? "Allowed" : "Revoked") +
                       " finger-tip contact with the table; all other checks unchanged";
      } catch (const std::exception &e) {
        res->message = e.what();
      }
    }, rmw_qos_profile_services_default, stop_group_);
    RCLCPP_INFO(get_logger(), "Motion ready; planner=%s tcp=%s execution=%s",
                planner_id_.c_str(), tcp_.c_str(), enabled_ ? "enabled" : "disabled");
  }
 private:
  // Allow (or revoke) collisions between each of `links` and each of `objects` only.
  // Full ACM round trip: a diff with ACM entries replaces MoveIt's matrix.
  void setContact(const std::vector<std::string> &links, const std::vector<std::string> &objects, bool allow) {
    if (!scene_client_->wait_for_service(std::chrono::seconds(2)))
      throw std::runtime_error("/get_planning_scene unavailable");
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;
    auto future = scene_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
      throw std::runtime_error("Planning scene request timed out");
    collision_detection::AllowedCollisionMatrix acm(future.get()->scene.allowed_collision_matrix);
    for (const auto &link : links)
      for (const auto &object : objects) acm.setEntry(link, object, allow);
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    diff.robot_state.is_diff = true;
    acm.getMessage(diff.allowed_collision_matrix);
    if (!scene_.applyPlanningScene(diff)) throw std::runtime_error("Scene update failed");
  }
  void useOmpl() {
    move_->setPlanningPipelineId(ompl_pipeline_);
    move_->setPlannerId(planner_id_);
  }
  // One PTP segment from `start` (nullptr = current state); move_group rejects it
  // if any sampled state collides.
  bool planPtp(const std::vector<double> *start, const std::vector<double> &goal, Plan &plan) {
    if (start) {
      auto state = move_->getCurrentState(2.0);
      if (!state) return false;
      state->setJointGroupPositions(group_name_, *start);
      move_->setStartState(*state);
    }
    move_->setPlanningPipelineId(ptp_pipeline_);
    move_->setPlannerId(ptp_planner_);
    const bool ok = move_->setJointValueTarget(goal) &&
                    move_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    move_->setStartStateToCurrentState();
    return ok;
  }
  // Straight joint-space PTP first (shortest joint path, deterministic, like a UR
  // movej). If that sweeps through an obstacle, try two straight segments the way
  // a robot programmer would: turn the base first then reach, or reach first then
  // turn the base. Both segments are planned and checked before anything moves.
  // OMPL only if all of these fail.
  bool planJoints(const std::vector<double> &joints, Plan &plan) {
    if (planPtpChain(joints, plan)) return true;
    if (!ptp_pipeline_.empty())
      RCLCPP_WARN(get_logger(), "PTP (direct and via base turn) blocked; using %s", planner_id_.c_str());
    useOmpl();
    return move_->setJointValueTarget(joints) &&
           move_->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  }
  bool planPtpChain(const std::vector<double> &joints, Plan &plan) {
    if (!ptp_pipeline_.empty()) {
      if (planPtp(nullptr, joints, plan)) return true;
      const auto current = move_->getCurrentJointValues();
      if (current.size() == joints.size() && !current.empty()) {
        auto turn_first = current, reach_first = joints;
        turn_first[0] = joints[0];
        reach_first[0] = current[0];
        const std::vector<std::pair<const char *, std::vector<double>>> vias{
            {"base turn first", turn_first}, {"reach first", reach_first}};
        for (const auto &[label, via] : vias) {
          Plan first, second;
          if (distance(via, current) < 1e-3 || distance(via, joints) < 1e-3) continue;
          if (!planPtp(nullptr, via, first) || !planPtp(&via, joints, second)) continue;
          append(first, second);
          plan = first;
          RCLCPP_INFO(get_logger(), "Straight joint motion blocked; using two PTP segments via %s",
                      label);
          return true;
        }
      }
    }
    return false;
  }
  // Appends `second` (which starts where `first` ends, at rest) to `first`.
  static void append(Plan &first, const Plan &second) {
    auto &points = first.trajectory_.joint_trajectory.points;
    const auto &more = second.trajectory_.joint_trajectory.points;
    if (more.empty()) return;
    const rclcpp::Duration offset(points.empty() ? builtin_interfaces::msg::Duration() : points.back().time_from_start);
    for (size_t i = points.empty() ? 0 : 1; i < more.size(); ++i) {
      auto point = more[i];
      point.time_from_start = offset + rclcpp::Duration(point.time_from_start);
      points.push_back(point);
    }
  }
  // Same geometry, nearest angle: shift each joint by 2*pi toward the reference
  // while it stays inside its limits (stops wrists unwinding a full turn).
  void wrapNear(std::vector<double> &joints, const std::vector<double> &reference) {
    const auto *group = move_->getRobotModel()->getJointModelGroup(group_name_);
    const auto &models = group->getActiveJointModels();
    for (size_t i = 0; i < joints.size() && i < reference.size() && i < models.size(); ++i) {
      const auto &bounds = models[i]->getVariableBounds()[0];
      while (joints[i] - reference[i] > M_PI && joints[i] - 2 * M_PI >= bounds.min_position_) joints[i] -= 2 * M_PI;
      while (reference[i] - joints[i] > M_PI && joints[i] + 2 * M_PI <= bounds.max_position_) joints[i] += 2 * M_PI;
    }
  }
  static std::string fmt(const std::vector<double> &v) {
    std::string out;
    char buf[16];
    for (double x : v) { std::snprintf(buf, sizeof(buf), "%.2f ", x); out += buf; }
    return out;
  }
  static double distance(const std::vector<double> &a, const std::vector<double> &b) {
    double d = 0;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) d += std::abs(a[i] - b[i]);
    return d;
  }
  // Collision-free IK nearest `reference` (default: current joints). KDL only
  // converges to a nearby solution from a nearby seed, so also seed with the base
  // turned toward the target and with the named home posture; nearest first.
  // Each seed is solved WITHOUT collision checking (deterministic: the solution
  // near that seed) and then checked against the planning scene. Collision-aware
  // IK restarts from random seeds whenever its first answer collides, which made
  // the chosen arm branch differ between identical runs; it is the fallback only.
  // Returns every distinct valid solution, nearest (lowest cost) first.
  std::vector<std::vector<double>> ikCandidates(const geometry_msgs::msg::Pose &pose, std::string &why,
                                                const std::vector<double> *reference = nullptr) {
    std::vector<std::tuple<int, double, std::vector<double>>> found;  // flips, distance, joints
    auto state = move_->getCurrentState(2.0);
    if (!state) { why = "no robot state"; return {}; }
    std::vector<double> current;
    state->copyJointGroupPositions(group_name_, current);
    std::vector<std::vector<double>> seeds;
    if (reference) seeds.push_back(*reference);
    seeds.push_back(current);
    const Eigen::Vector3d tcp = (state->getGlobalLinkTransform(frame_).inverse() *
                                 state->getGlobalLinkTransform(tcp_)).translation();
    const double turn = std::remainder(std::atan2(pose.position.y, pose.position.x) -
                                       std::atan2(tcp.y(), tcp.x()), 2 * M_PI);
    if (!current.empty() && std::abs(turn) > 0.1) {
      auto aimed = current;
      aimed[0] += turn;
      seeds.push_back(aimed);
    }
    auto home = named_.find("home");
    if (home != named_.end()) seeds.push_back(home->second);
    // Re-orienting the tool (e.g. pointing down to horizontal for insertion) is far
    // from every posture above, so KDL may not converge from them. Wrist-rotated
    // variants give it a nearby start for such targets.
    const size_t base_seeds = seeds.size();
    for (size_t k = 0; k < base_seeds && current.size() >= 6; ++k) {
      auto flipped = seeds[k];  // same flange pose, other wrist configuration
      flipped[3] += M_PI; flipped[4] = -flipped[4]; flipped[5] += M_PI;
      seeds.push_back(flipped);
    }
    for (size_t k = reference ? 1 : 0; k < base_seeds && current.size() >= 5; ++k)
      for (size_t joint : {3u, 4u})
        for (double step : {M_PI / 2, -M_PI / 2}) {
          auto variant = seeds[k];
          variant[joint] += step;
          seeds.push_back(variant);
        }
    const auto &near = reference ? *reference : current;
    // Keep every work pose in ONE arm configuration (elbow side, wrist up/down), so
    // moving between them never flips the elbow or spins the wrist through 180 deg.
    // Default: the home posture's configuration; preferred_*_sign override it.
    const auto &branch = home != named_.end() ? home->second : near;
    const int elbow_sign = preferred_elbow_ ? preferred_elbow_ : (branch.size() > 2 && branch[2] > 0 ? 1 : -1);
    int wrist_sign = preferred_wrist_ ? preferred_wrist_ : (branch.size() > 4 && std::sin(branch[4]) > 0 ? 1 : -1);
    const auto &o = pose.orientation;  // target tool z axis, vertical component
    const double tool_z_up = 1.0 - 2.0 * (o.x * o.x + o.y * o.y);
    if (horizontal_wrist_ && std::abs(tool_z_up) < 0.5) wrist_sign = horizontal_wrist_;
    // The arm plane must face the target: the same pose is also reachable with the base
    // turned about pi and the shoulder folded back, a long way round that looks wrong.
    const double azimuth = std::atan2(pose.position.y, pose.position.x);
    auto penalty = [&](const std::vector<double> &q) {
      int flips = 0;
      if (q.size() > 4) {
        flips += std::cos(q[0] - azimuth) < 0;
        flips += (q[2] > 0 ? 1 : -1) != elbow_sign;
        flips += (std::sin(q[4]) > 0 ? 1 : -1) != wrist_sign;
      }
      return flips;
    };
    for (bool fallback : {false, true}) {
      for (const auto &seed : seeds) {
        std::vector<double> candidate;
        if (!seededIk(pose, candidate, why, &seed, /*avoid_collisions=*/fallback)) continue;
        wrapNear(candidate, near);
        bool duplicate = false;
        for (const auto &f : found) duplicate = duplicate || distance(std::get<2>(f), candidate) < 1e-3;
        if (duplicate) continue;
        if (!fallback && !validState(candidate)) { why = "seeded IK solution collides"; continue; }
        found.emplace_back(penalty(candidate), distance(candidate, near), candidate);
      }
      if (!found.empty()) break;
    }
    std::sort(found.begin(), found.end());  // fewest configuration flips, then nearest
    // Only alternatives in the best configuration: falling back to another one
    // (e.g. wrist down where wrist up is needed) just moves the flip to the next,
    // more cramped motion. OMPL plans around obstacles to the right one instead.
    std::vector<std::vector<double>> out;
    for (const auto &f : found)
      if (std::get<0>(f) == std::get<0>(found.front())) out.push_back(std::get<2>(f));
    if (!out.empty())
      RCLCPP_INFO(get_logger(), "IK goal %.2f rad from %s joints (%zu solutions, %zu seeds): %s",
                  distance(out[0], near), reference ? "reference" : "current", out.size(), seeds.size(),
                  fmt(out[0]).c_str());
    return out;
  }
  // Working posture for tool-down poses: preferred_elbow/wrist_sign (home's when 0), facing the target.
  bool workConfiguration(const std::vector<double> &q, const geometry_msgs::msg::Pose &pose) {
    if (q.size() < 5) return true;
    auto home = named_.find("home");
    const bool have_home = home != named_.end() && home->second.size() > 4;
    const int elbow = preferred_elbow_ ? preferred_elbow_ : (have_home && home->second[2] > 0 ? 1 : -1);
    const int wrist = preferred_wrist_ ? preferred_wrist_ : (have_home && std::sin(home->second[4]) > 0 ? 1 : -1);
    return (q[2] > 0 ? 1 : -1) == elbow && (std::sin(q[4]) > 0 ? 1 : -1) == wrist &&
           std::cos(q[0] - std::atan2(pose.position.y, pose.position.x)) > 0;
  }
  // Straight line from joint state `end` back to `pose`; `start` is where it arrives.
  bool walkBack(const std::vector<double> &end, const geometry_msgs::msg::Pose &pose, std::vector<double> &start) {
    auto state = move_->getCurrentState(2.0);
    if (!state) return false;
    state->setJointGroupPositions(group_name_, end);
    move_->setStartState(*state);
    moveit_msgs::msg::RobotTrajectory path;
    const double fraction = move_->computeCartesianPath({pose}, step_, jump_, path, true);
    move_->setStartStateToCurrentState();
    if (fraction < min_fraction_ || path.joint_trajectory.points.empty()) return false;
    state->setVariablePositions(path.joint_trajectory.joint_names, path.joint_trajectory.points.back().positions);
    state->copyJointGroupPositions(group_name_, start);
    return true;
  }
  // Would the straight line after a free-space goal really work from `joints`?
  // Collision-checked up to its end, then continuity and distance from the wrist and
  // straight-arm singularities a little further on (the insertion goes past the end).
  bool lineWorks(const std::vector<double> &joints, const geometry_msgs::msg::Pose &pose,
                 const geometry_msgs::msg::Vector3 &line, std::string &why) {
    if (joints.empty() || std::cos(joints[0] - std::atan2(pose.position.y, pose.position.x)) < 0) {
      why = "arm would reach over its back";
      return false;
    }
    auto state = move_->getCurrentState(2.0);
    if (!state) { why = "no robot state"; return false; }
    state->setJointGroupPositions(group_name_, joints);
    move_->setStartState(*state);
    auto end = pose, past = pose;
    const double length = std::sqrt(line.x*line.x + line.y*line.y + line.z*line.z);
    const double more = 1.0 + line_extension_ / length;
    end.position.x += line.x; end.position.y += line.y; end.position.z += line.z;
    past.position.x += more*line.x; past.position.y += more*line.y; past.position.z += more*line.z;
    bool ok = false;
    try {
      moveit_msgs::msg::RobotTrajectory checked, extended;
      if (move_->computeCartesianPath({end}, step_, jump_, checked, true) < min_fraction_) {
        why = "straight line blocked";
      } else if (move_->computeCartesianPath({past}, step_, jump_, extended, false) < min_fraction_) {
        why = "straight line not reachable";
      } else {
        // Both: a collision on the line makes the collision-aware IK restart from random
        // seeds, so `checked` can reach the end through a wild detour that `extended` avoids.
        checkJointSteps(*state, checked);
        checkJointSteps(*state, extended);
        ok = true;
        for (const auto &point : extended.joint_trajectory.points)
          ok = ok && point.positions.size() > 4 && std::abs(std::sin(point.positions[2])) >= line_margin_ &&
               std::abs(std::sin(point.positions[4])) >= line_margin_;
        if (!ok) why = "straight line passes too close to a singularity";
      }
    } catch (const std::exception &e) {
      why = e.what();
    }
    move_->setStartStateToCurrentState();
    return ok;
  }
  // A straight TCP line must stay straight and must not need much joint motion per
  // metre: anything else is a singularity or a wrist/elbow branch switch.
  void checkJointSteps(const moveit::core::RobotState &start, const moveit_msgs::msg::RobotTrajectory &trajectory) {
    if (!(max_joint_rate_ > 0)) return;
    const auto &jt = trajectory.joint_trajectory;
    if (jt.points.empty()) return;
    moveit::core::RobotState state(start);
    state.update();
    const Eigen::Vector3d from = state.getGlobalLinkTransform(tcp_).translation();
    state.setVariablePositions(jt.joint_names, jt.points.back().positions);
    state.update();
    const Eigen::Vector3d to = state.getGlobalLinkTransform(tcp_).translation();
    const double length = (to - from).norm();
    const Eigen::Vector3d along = length > 1e-9 ? Eigen::Vector3d((to - from) / length) : Eigen::Vector3d::Zero();
    Eigen::Vector3d last = from;
    std::vector<double> previous, travel;
    for (const auto &name : jt.joint_names) previous.push_back(start.getVariablePosition(name));
    travel.assign(previous.size(), 0.0);
    for (const auto &point : jt.points) {
      state.setVariablePositions(jt.joint_names, point.positions);
      state.update();
      const Eigen::Vector3d tcp = state.getGlobalLinkTransform(tcp_).translation();
      const Eigen::Vector3d offset = tcp - from;
      const double deviation = (offset - offset.dot(along) * along).norm();
      if (deviation > kLineTolerance)
        throw std::runtime_error("Cartesian path leaves the straight line by " + std::to_string(deviation * 1000) +
                                 " mm over a " + std::to_string(length * 1000) + " mm line; nothing executed");
      const double allowed = max_joint_rate_ * (tcp - last).norm() + kJointStepNoise;
      for (size_t i = 0; i < point.positions.size() && i < previous.size(); ++i) {
        const double step = std::abs(point.positions[i] - previous[i]);
        if (step > allowed)
          throw std::runtime_error("Cartesian path needs a joint jump on " + jt.joint_names[i] + " (" +
                                   std::to_string(step) + " rad in one step); nothing executed");
        travel[i] += step;
      }
      previous = point.positions;
      last = tcp;
    }
    for (size_t i = 0; i < travel.size(); ++i)
      if (travel[i] > max_joint_rate_ * length + kJointTravelFloor)
        throw std::runtime_error("Cartesian path turns " + jt.joint_names[i] + " " + std::to_string(travel[i]) +
                                 " rad over " + std::to_string(length * 1000) + " mm; nothing executed");
  }
  void checkGates(bool execute) {
    if (stopped_) throw std::runtime_error("Motion stop latched; confirm stationary then call /motion/rearm");
    if (execute && (!enabled_ || !scene_ready_))
      throw std::runtime_error("Execution disabled or collision scene not validated");
  }
  // Shows the plan in RViz, then executes only when requested and permitted.
  std::string finish(const Plan &plan, bool execute) {
    if (plan.trajectory_.joint_trajectory.points.empty())
      throw std::runtime_error("Empty trajectory");
    moveit_msgs::msg::DisplayTrajectory display;
    display.model_id = move_->getRobotModel()->getName();
    display.trajectory_start = plan.start_state_;
    display.trajectory.push_back(plan.trajectory_);
    display_->publish(display);
    if (stopped_) throw std::runtime_error("Stop requested during planning");
    if (execute) checkRequiredScene();
    if (execute && move_->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("Trajectory execution failed/stopped");
    if (stopped_) throw std::runtime_error("Motion stopped");
    const auto &points = plan.trajectory_.joint_trajectory.points;
    const auto &d = points.back().time_from_start;
    char text[96];
    std::snprintf(text, sizeof(text), " (%zu points, %.2f s)", points.size(), d.sec + d.nanosec * 1e-9);
    return std::string(execute ? "Executed" : "Plan valid; not executed") + text;
  }
  // Joint positions valid in the current planning scene (attached objects kept).
  bool validState(const std::vector<double> &joints) {
    if (!validity_client_->wait_for_service(std::chrono::seconds(2))) return false;
    auto request = std::make_shared<moveit_msgs::srv::GetStateValidity::Request>();
    request->group_name = group_name_;
    request->robot_state.is_diff = true;
    request->robot_state.joint_state.name = move_->getJointNames();
    request->robot_state.joint_state.position = joints;
    auto future = validity_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) return false;
    return future.get()->valid;
  }
  // IK from MoveIt's /compute_ik, seeded with `seed` (default: current joints).
  bool seededIk(const geometry_msgs::msg::Pose &pose, std::vector<double> &joints, std::string &why,
                const std::vector<double> *seed = nullptr, bool avoid_collisions = true) {
    auto state = move_->getCurrentState(2.0);
    if (!state) { why = "no robot state"; return false; }
    if (seed) state->setJointGroupPositions(group_name_, *seed);
    if (!ik_client_->wait_for_service(std::chrono::seconds(2))) { why = "/compute_ik unavailable"; return false; }
    auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    request->ik_request.group_name = group_name_;
    moveit::core::robotStateToRobotStateMsg(*state, request->ik_request.robot_state);
    request->ik_request.avoid_collisions = avoid_collisions;
    request->ik_request.ik_link_name = tcp_;
    request->ik_request.pose_stamped.header.frame_id = frame_;
    request->ik_request.pose_stamped.pose = pose;
    request->ik_request.timeout = rclcpp::Duration::from_seconds(ik_timeout_);
    auto future = ik_client_->async_send_request(request);
    if (future.wait_for(std::chrono::duration<double>(ik_timeout_ + 3.0)) != std::future_status::ready) {
      why = "IK timeout"; return false;
    }
    auto response = future.get();
    if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      why = avoid_collisions ? "no collision-free IK" : "no IK solution"; return false;
    }
    const auto &names = response->solution.joint_state.name;
    const auto &values = response->solution.joint_state.position;
    joints.clear();
    for (const auto &joint : move_->getJointNames()) {
      auto it = std::find(names.begin(), names.end(), joint);
      if (it == names.end()) { why = "IK solution missing " + joint; return false; }
      joints.push_back(values[it - names.begin()]);
    }
    return true;
  }
  void checkRequiredScene() {
    if (required_objects_.empty()) return;
    auto objects = scene_.getObjects(required_objects_);
    for (const auto &id : required_objects_)
      if (objects.find(id) == objects.end())
        throw std::runtime_error("Required simulation collision object missing: " + id);
  }
  static constexpr size_t kIkAlternatives = 4;
  static constexpr double kJointStepNoise = 0.02;  // rad, IK tolerance
  static constexpr double kJointTravelFloor = 0.1;  // rad, so very short lines are not over-judged
  static constexpr double kLineTolerance = 0.002;  // m
  int preferred_elbow_ = 0, preferred_wrist_ = 0, horizontal_wrist_ = 0;
  bool enabled_, scene_ready_, payload_ready_, seeded_ik_;
  double speed_, accel_, cartesian_speed_, planning_time_, step_, jump_, min_fraction_, ik_timeout_, max_joint_rate_, line_margin_, line_extension_;
  int attempts_;
  std::atomic<bool> stopped_{false};
  std::mutex mutex_;
  std::string frame_, tcp_, group_name_, planner_id_, ptp_pipeline_, ptp_planner_, ompl_pipeline_;
  std::vector<double> dims_, offset_;
  std::vector<std::string> touch_, required_objects_, contact_objects_, table_links_, table_objects_;
  std::map<std::string, std::vector<double>> named_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_;
  moveit::planning_interface::PlanningSceneInterface scene_;
  rclcpp::CallbackGroup::SharedPtr work_group_, stop_group_, ik_group_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr validity_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr scene_client_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_pub_;
  rclcpp::Service<Move>::SharedPtr service_;
  rclcpp::Service<Named>::SharedPtr named_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_, rearm_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr payload_, contact_, table_contact_;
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
