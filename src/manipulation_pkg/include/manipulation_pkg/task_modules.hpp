#pragma once

namespace cablebot {
// Internal modules, not extra ROS nodes. Implement before enabling task execution.
struct MotionExecutor {
  // TODO: own MoveGroupInterface, plan/execute/cancel and validate Cartesian paths.
};
struct SceneManager {
  // TODO: load fixture obstacles; attach/detach held connector; await scene updates.
};
struct TargetResolver {
  // TODO: timestamped TF, registered port frames and connector-to-TCP transforms.
};
struct InsertionSupervisor {
  // TODO: continuous grip/wrench/status monitoring, limits and confirmed stopping.
};
enum class Stage {
  Validate, Waypoint1, ObserveConnector, Pregrasp, Grip, Lift,
  ReturnWaypoint1, Waypoint2, ResolvePort, Align, Insert, Verify,
  Release, Retreat, Complete, Failed
};
}  // namespace cablebot
