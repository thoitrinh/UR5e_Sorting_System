#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <vector>
#include <algorithm>
#include <limits>
#include <map>
#include <utility>
#include <builtin_interfaces/msg/duration.hpp>
#include <atomic>
#include <functional>
#include <stdexcept>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/allowed_collision_matrix.hpp>
#include <moveit_msgs/msg/allowed_collision_entry.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <runtime_link_attacher/srv/attach_link.hpp>
#include <runtime_link_attacher/srv/detach_link.hpp>

using namespace std::chrono_literals;
using GripperCommand = control_msgs::action::GripperCommand;
using GripperClient = rclcpp_action::Client<GripperCommand>;

class PickPlaceController
{
public:
  PickPlaceController(
    const rclcpp::Node::SharedPtr & node,
    const std::shared_ptr<moveit::planning_interface::MoveGroupInterface> & arm)
  : node_(node), arm_(arm)
  {
    execute_motion_ = node_->declare_parameter<bool>("execute_motion", false);
    approach_height_ = node_->declare_parameter<double>("approach_height", 0.08);
    lift_height_ = node_->declare_parameter<double>("lift_height", 0.18);
    pick_tcp_offset_ = node_->declare_parameter<double>("pick_tcp_offset", 0.0225);  // Shift TCP to the geometric centre of the fingertip collision band.
    bin_drop_z_ = node_->declare_parameter<double>("bin_drop_z", 0.12);
    bin_approach_height_ = node_->declare_parameter<double>("bin_approach_height", 0.10);
    transit_height_ = node_->declare_parameter<double>("transit_height", 0.50);
    // Separate fast transit from precise near-contact motion. These are
    // conservative simulation defaults and can be overridden from launch.
    transit_velocity_scale_ = node_->declare_parameter<double>("transit_velocity_scale", 0.55);
    transit_acceleration_scale_ = node_->declare_parameter<double>("transit_acceleration_scale", 0.45);
    precision_velocity_scale_ = node_->declare_parameter<double>("precision_velocity_scale", 0.20);
    precision_acceleration_scale_ = node_->declare_parameter<double>("precision_acceleration_scale", 0.18);
    velocity_scale_ = transit_velocity_scale_;
    acceleration_scale_ = transit_acceleration_scale_;
    cartesian_step_ = node_->declare_parameter<double>("cartesian_step", 0.005);
    gripper_open_position_ = node_->declare_parameter<double>("gripper_open_position", 0.0);
    gripper_close_position_ = node_->declare_parameter<double>("gripper_close_position", 0.60);
    gripper_max_effort_ = node_->declare_parameter<double>("gripper_max_effort", 50.0);
    gripper_contact_position_margin_ = node_->declare_parameter<double>(
      "gripper_contact_position_margin", 0.03);
    // A stall at the fully-closed endpoint is not a grasp: it can be the
    // gripper reaching its mechanical stop after passing beside/through a part.
    // Runtime samples for valid 72 mm collision-box workpieces were ~0.142-0.148 rad.
    // Reject low-angle mechanical stops that can occur after an empty/through-grasp.
    gripper_contact_position_min_ = node_->declare_parameter<double>(
      "gripper_contact_position_min", 0.12);

    // Gazebo's DART DetachableJoint is a simulated grasp constraint. It is
    // created ONLY after the Robotiq action reports a genuine stall/contact.
    // Registering it while the fingers are open can make an empty grasp look valid.
    robot_model_name_ = node_->declare_parameter<std::string>("gazebo_robot_model", "ur5e");
    gripper_parent_link_ = node_->declare_parameter<std::string>("gazebo_gripper_link", "wrist_3_link");
    planning_scene_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();
    get_planning_scene_client_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>(
      "/get_planning_scene");
    gazebo_attach_client_ = node_->create_client<runtime_link_attacher::srv::AttachLink>(
      "/runtime_link_attacher/attach");
    gazebo_detach_client_ = node_->create_client<runtime_link_attacher::srv::DetachLink>(
      "/runtime_link_attacher/detach");

    done_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/robot/pick_place_done", 10);
    lifted_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/robot/pick_lifted", 10);
    failed_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/robot/pick_place_failed", 10);
    auto reentrant_group = node_->create_callback_group(
      rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = reentrant_group;

    command_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/robot/pick_place_command", 10,
      std::bind(&PickPlaceController::commandCallback, this, std::placeholders::_1),
      sub_options);

    // Action responses must be serviced while commandCallback is waiting for
    // a goal/result. Keep the action client in the same Reentrant group and
    // use the MultiThreadedExecutor configured in main().
    gripper_client_ = rclcpp_action::create_client<GripperCommand>(
      node_, "/gripper_controller/gripper_cmd", reentrant_group);

    // Capture the launch-time six-joint pose as HOME. The conveyor manager
    // publishes STOPPED only after its graceful drain has completed; HOME is
    // therefore reached once at end-of-run, never between products.
    if (auto home_state = arm_->getCurrentState(5.0)) {
      if (const auto * group = home_state->getJointModelGroup(arm_->getName())) {
        std::vector<double> home_positions;
        home_state->copyJointGroupPositions(group, home_positions);
        const auto & names = group->getVariableNames();
        if (names.size() == home_positions.size()) {
          for (std::size_t i = 0; i < names.size(); ++i) {
            home_joint_target_[names[i]] = home_positions[i];
          }
          home_target_valid_ = !home_joint_target_.empty();
        }
      }
    }
    if (!home_target_valid_) {
      RCLCPP_ERROR(node_->get_logger(),
        "Could not capture startup HOME joint state. STOPPED will not command an unverified HOME motion.");
    }

    conveyor_state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/conveyor/state", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (msg->data == "RUNNING") {
          std::lock_guard<std::mutex> lock(cycle_mutex_);
          home_returned_ = false;
          return;
        }
        if (msg->data != "STOPPED") return;
        std::lock_guard<std::mutex> lock(cycle_mutex_);
        if (home_returned_) return;
        if (cycle_active_.load()) {
          RCLCPP_WARN(node_->get_logger(),
            "Conveyor reports STOPPED while a cycle is active; HOME deferred.");
          return;
        }
        returnHomeAfterDrain();
      });

    arm_->setPoseReferenceFrame("world");
    arm_->setEndEffectorLink("gripper_tip_link");
    arm_->setPlanningTime(4.0);
    arm_->setNumPlanningAttempts(3);
    arm_->setMaxVelocityScalingFactor(velocity_scale_);
    arm_->setMaxAccelerationScalingFactor(acceleration_scale_);
    arm_->setGoalPositionTolerance(0.008);
    arm_->setGoalOrientationTolerance(0.08);

    RCLCPP_INFO(node_->get_logger(),
      "PickPlace ready | execute_motion=%s | transit=%.2f/%.2f precision=%.2f/%.2f | HOME only after conveyor STOPPED",
      execute_motion_ ? "true" : "false", transit_velocity_scale_, transit_acceleration_scale_,
      precision_velocity_scale_, precision_acceleration_scale_);
    RCLCPP_INFO(node_->get_logger(),
      "Sequence: pick -> lift -> color bin -> release -> next product; no HOME between products.");
  }

private:
  static bool extractNumber(const std::string & text, const std::string & key, double & value)
  {
    const std::regex pattern("\"" + key + "\"\\s*:\\s*(-?[0-9]+(?:\\.[0-9]+)?)");
    std::smatch match;
    if (!std::regex_search(text, match, pattern)) return false;
    value = std::stod(match[1].str());
    return true;
  }

  static bool extractString(const std::string & text, const std::string & key, std::string & value)
  {
    const std::regex pattern("\"" + key + "\"\\s*:\\s*\"([^\"]+)\"");
    std::smatch match;
    if (!std::regex_search(text, match, pattern)) return false;
    value = match[1].str();
    return true;
  }

  void setMotionProfile(bool transit)
  {
    velocity_scale_ = transit ? transit_velocity_scale_ : precision_velocity_scale_;
    acceleration_scale_ = transit ? transit_acceleration_scale_ : precision_acceleration_scale_;
    arm_->setMaxVelocityScalingFactor(velocity_scale_);
    arm_->setMaxAccelerationScalingFactor(acceleration_scale_);
  }

  // Targets and currentToolOrientation() are both expressed in the MoveIt planning frame (world).
  // Use world coordinates directly so the orientation is not mixed between world and base_link.
  geometry_msgs::msg::Pose worldPose(
    double wx, double wy, double wz,
    const geometry_msgs::msg::Quaternion & orientation) const
  {
    geometry_msgs::msg::Pose p;
    p.position.x = wx;
    p.position.y = wy;
    p.position.z = wz;
    p.orientation = orientation;
    return p;
  }

  geometry_msgs::msg::Quaternion currentToolOrientation()
  {
    return arm_->getCurrentPose("gripper_tip_link").pose.orientation;
  }

  static geometry_msgs::msg::Quaternion normalizeQuaternion(
    geometry_msgs::msg::Quaternion q)
  {
    const double n = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (n < 1e-9) {
      q.x = q.y = q.z = 0.0;
      q.w = 1.0;
      return q;
    }
    q.x /= n; q.y /= n; q.z /= n; q.w /= n;
    return q;
  }

  // Left-multiply by a rotation about WORLD Z, keeping the gripper pointing down.
  static geometry_msgs::msg::Quaternion rotateWorldZ(
    const geometry_msgs::msg::Quaternion & input, double yaw)
  {
    const double c = std::cos(yaw * 0.5);
    const double s = std::sin(yaw * 0.5);
    geometry_msgs::msg::Quaternion q;
    q.x = c * input.x - s * input.y;
    q.y = c * input.y + s * input.x;
    q.z = c * input.z + s * input.w;
    q.w = c * input.w - s * input.z;
    return normalizeQuaternion(q);
  }

  // Correct the current TCP's local +Z axis to point vertically down in WORLD.
  // The current measured tool axis is slightly tilted; this removes that tilt
  // without imposing any joint-angle or elbow constraint.
  static geometry_msgs::msg::Quaternion makeVerticalDown(
    const geometry_msgs::msg::Quaternion & input)
  {
    const auto q = normalizeQuaternion(input);

    // Third column of the quaternion rotation matrix = local +Z in WORLD.
    const double ax = 2.0 * (q.x*q.z + q.w*q.y);
    const double ay = 2.0 * (q.y*q.z - q.w*q.x);
    const double az = 1.0 - 2.0 * (q.x*q.x + q.y*q.y);

    // Rotate current axis a onto target b=(0,0,-1).
    const double cx = -ay;
    const double cy = ax;
    const double cz = 0.0;
    const double dot = std::max(-1.0, std::min(1.0, -az));
    const double angle = std::acos(dot);
    const double cross_norm = std::sqrt(cx*cx + cy*cy + cz*cz);

    if (cross_norm < 1e-8 || angle < 1e-8) return q;

    const double sh = std::sin(angle * 0.5) / cross_norm;
    geometry_msgs::msg::Quaternion correction;
    correction.x = cx * sh;
    correction.y = cy * sh;
    correction.z = cz * sh;
    correction.w = std::cos(angle * 0.5);

    // correction * q
    geometry_msgs::msg::Quaternion out;
    out.x = correction.w*q.x + correction.x*q.w +
            correction.y*q.z - correction.z*q.y;
    out.y = correction.w*q.y - correction.x*q.z +
            correction.y*q.w + correction.z*q.x;
    out.z = correction.w*q.z + correction.x*q.y -
            correction.y*q.x + correction.z*q.w;
    out.w = correction.w*q.w - correction.x*q.x -
            correction.y*q.y - correction.z*q.z;
    return normalizeQuaternion(out);
  }

  // Fast, reachable return route from a sorting bin to the next workpiece.
  // First make a short joint-space retreat while preserving the release
  // orientation. Then move to a collision-checked overhead pose above the next
  // workpiece. This avoids the unreachable 0.66 m vertical LIN at the bin and
  // keeps the gripper above the queued workpiece during the cross-conveyor move.
  // Select the next-pick IK branch by validating BOTH the transit and the
  // complete vertical descent before committing to the overhead configuration.
  // This prevents the old behavior: execute the shortest PTP IK branch first,
  // then discover that its upper-arm/forearm sweep intersects conveyor_zone2_belt.
  // The physical route is unchanged: bin retreat -> overhead -> direct descent.
  bool routeToNextPickStaging(
    double pick_x, double pick_y, double pick_z,
    geometry_msgs::msg::Quaternion & selected_orientation,
    moveit_msgs::msg::RobotTrajectory & selected_descent)
  {
    setMotionProfile(true);

    const auto current_pose = arm_->getCurrentPose("gripper_tip_link").pose;
    const auto release_orientation = normalizeQuaternion(current_pose.orientation);
    const auto vertical = makeVerticalDown(release_orientation);
    const double overhead_clearance_z = pick_z + approach_height_ + 0.055;
    const double bin_retreat_z = std::max(current_pose.position.z + 0.065, 0.50);
    const double overhead_pick_z = std::max(overhead_clearance_z, 0.62);

    RCLCPP_INFO(node_->get_logger(),
      "NEXT-PICK SAFE ROUTE: existing bin retreat z=%.3f, overhead z=%.3f; "
      "screen IK branches against the full descent before executing overhead transfer.",
      bin_retreat_z, overhead_pick_z);

    const auto bin_retreat_pose = worldPose(
      current_pose.position.x, current_pose.position.y,
      bin_retreat_z, release_orientation);
    if (!planAndExecutePose(
        bin_retreat_pose, "NEXT-PICK-BIN-RETREAT-PTP", 1.8)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Cannot execute the short reachable retreat from the bin; stopping safely.");
      return false;
    }

    moveit::core::RobotStatePtr start_state = execute_motion_
      ? arm_->getCurrentState(5.0) : planning_state_;
    if (!start_state) {
      RCLCPP_ERROR(node_->get_logger(), "Cannot read robot state after bin retreat.");
      return false;
    }
    const auto * group = start_state->getJointModelGroup(arm_->getName());
    if (!group) return false;
    const auto & names = group->getVariableNames();

    const std::vector<geometry_msgs::msg::Quaternion> orientations = {
      vertical,
      rotateWorldZ(vertical, 1.5707963267948966),
      rotateWorldZ(vertical, 3.1415926535897932),
      rotateWorldZ(vertical, 4.7123889803846899),
      release_orientation
    };
    const std::vector<std::pair<std::string, double>> seed_offsets = {
      {"", 0.0},
      {"shoulder_pan_joint", 0.30}, {"shoulder_pan_joint", -0.30},
      {"elbow_joint", 0.30}, {"elbow_joint", -0.30},
      {"wrist_1_joint", 0.25}, {"wrist_1_joint", -0.25},
      {"wrist_3_joint", 0.35}, {"wrist_3_joint", -0.35},
      {"shoulder_pan_joint", 0.75}, {"shoulder_pan_joint", -0.75},
      {"elbow_joint", 0.75}, {"elbow_joint", -0.75}
    };

    struct Candidate {
      moveit::core::RobotStatePtr state;
      std::map<std::string, double> joints;
      double score{0.0};
      std::size_t orientation_index{0};
    };

    // Keep a small, diverse set of genuinely distinct IK branches per yaw.
    // The score is only used to order attempts; it no longer decides which
    // branch is executed without checking the descent.
    for (std::size_t oi = 0; oi < orientations.size(); ++oi) {
      const auto overhead = worldPose(pick_x, pick_y, overhead_pick_z, orientations[oi]);
      std::vector<Candidate> candidates;

      for (const auto & offset : seed_offsets) {
        moveit::core::RobotState seed(*start_state);
        if (!offset.first.empty()) {
          seed.setVariablePosition(offset.first,
            seed.getVariablePosition(offset.first) + offset.second);
          seed.update();
          if (!seed.satisfiesBounds(group)) continue;
        }

        moveit::core::RobotState goal(seed);
        if (!goal.setFromIK(group, overhead, "gripper_tip_link", 0.18)) continue;
        goal.update();

        Candidate candidate;
        candidate.state = std::make_shared<moveit::core::RobotState>(goal);
        candidate.orientation_index = oi;
        bool valid = true;
        for (const auto & name : names) {
          const double q_now = start_state->getVariablePosition(name);
          const double q_raw = goal.getVariablePosition(name);
          const double q_near = q_now + std::remainder(
            q_raw - q_now, 2.0 * std::acos(-1.0));
          goal.setVariablePosition(name, q_near);
          goal.update();
          double q_goal = q_near;
          if (!goal.satisfiesBounds(group)) {
            goal.setVariablePosition(name, q_raw);
            goal.update();
            q_goal = q_raw;
          }
          if (!goal.satisfiesBounds(group)) { valid = false; break; }
          const double delta = std::abs(std::remainder(
            q_goal - q_now, 2.0 * std::acos(-1.0)));
          const bool wrist = (name == "wrist_2_joint" || name == "wrist_3_joint");
          candidate.joints.emplace(name, q_goal);
          candidate.score += (wrist ? 1.7 : 1.0) * delta;
        }
        if (!valid || !goal.satisfiesBounds(group)) continue;
        candidate.state = std::make_shared<moveit::core::RobotState>(goal);

        bool duplicate = false;
        for (const auto & existing : candidates) {
          double distance = 0.0;
          for (const auto & name : names) {
            distance += std::abs(std::remainder(
              candidate.joints.at(name) - existing.joints.at(name),
              2.0 * std::acos(-1.0)));
          }
          if (distance < 0.05) { duplicate = true; break; }
        }
        if (!duplicate) candidates.push_back(std::move(candidate));
      }

      std::stable_sort(candidates.begin(), candidates.end(),
        [](const Candidate & a, const Candidate & b) { return a.score < b.score; });
      if (candidates.size() > 6) candidates.resize(6);

      for (std::size_t ci = 0; ci < candidates.size(); ++ci) {
        auto & candidate = candidates[ci];
        RCLCPP_INFO(node_->get_logger(),
          "NEXT-PICK IK screen: yaw %zu/%zu, branch %zu/%zu, weighted joint travel %.3f rad.",
          oi + 1, orientations.size(), ci + 1, candidates.size(), candidate.score);

        // Plan the existing direct joint-space transfer to this exact IK branch.
        arm_->setStartState(*start_state);
        arm_->clearPoseTargets();
        if (!arm_->setJointValueTarget(candidate.joints)) continue;
        arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
        arm_->setPlannerId("PTP");
        arm_->setNumPlanningAttempts(1);
        arm_->setPlanningTime(2.5);
        moveit::planning_interface::MoveGroupInterface::Plan transit_plan;
        auto transit_result = arm_->plan(transit_plan);

        if (transit_result != moveit::core::MoveItErrorCode::SUCCESS) {
          arm_->setStartState(*start_state);
          arm_->clearPoseTargets();
          if (!arm_->setJointValueTarget(candidate.joints)) continue;
          arm_->setPlanningPipelineId("ompl");
          arm_->setPlannerId("RRTConnectkConfigDefault");
          arm_->setNumPlanningAttempts(2);
          arm_->setPlanningTime(3.0);
          transit_result = arm_->plan(transit_plan);
        }
        if (transit_result != moveit::core::MoveItErrorCode::SUCCESS ||
            transit_plan.trajectory.joint_trajectory.points.empty()) {
          RCLCPP_WARN(node_->get_logger(),
            "NEXT-PICK IK branch rejected: no collision-free overhead transfer (code=%d).",
            transit_result.val);
          continue;
        }

        // Crucial change: validate the exact vertical descent FROM this IK
        // endpoint before moving there. MoveIt's collision checks stay enabled.
        setMotionProfile(false);
        const auto pick_pose = worldPose(pick_x, pick_y, pick_z, orientations[oi]);
        arm_->setStartState(*candidate.state);
        arm_->clearPoseTargets();
        bool descent_valid = false;
        moveit_msgs::msg::RobotTrajectory descent;

        if (arm_->setPoseTarget(pick_pose, "gripper_tip_link")) {
          arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
          arm_->setPlannerId("LIN");
          arm_->setNumPlanningAttempts(1);
          arm_->setPlanningTime(3.0);
          moveit::planning_interface::MoveGroupInterface::Plan descent_plan;
          const auto lin_result = arm_->plan(descent_plan);
          if (lin_result == moveit::core::MoveItErrorCode::SUCCESS &&
              !descent_plan.trajectory.joint_trajectory.points.empty()) {
            descent = descent_plan.trajectory;
            descent_valid = true;
          } else {
            RCLCPP_INFO(node_->get_logger(),
              "NEXT-PICK IK branch descent LIN rejected (code=%d); checking full Cartesian path.",
              lin_result.val);
          }
        }

        if (!descent_valid) {
          arm_->setStartState(*candidate.state);
          arm_->clearPoseTargets();
          std::vector<geometry_msgs::msg::Pose> waypoints{pick_pose};
          moveit_msgs::msg::MoveItErrorCodes cartesian_error;
          const double fraction = arm_->computeCartesianPath(
            waypoints, cartesian_step_, 0.0, descent, true, &cartesian_error);
          descent_valid = fraction >= 0.99 &&
            !descent.joint_trajectory.points.empty();
          RCLCPP_INFO(node_->get_logger(),
            "NEXT-PICK IK branch descent Cartesian validation: fraction=%.3f, error=%d, points=%zu.",
            fraction, cartesian_error.val, descent.joint_trajectory.points.size());
        }

        arm_->setStartStateToCurrentState();
        arm_->clearPoseTargets();
        arm_->setPlanningPipelineId("ompl");
        arm_->setPlannerId("");
        arm_->setNumPlanningAttempts(3);
        arm_->setPlanningTime(4.0);
        if (!descent_valid) {
          RCLCPP_WARN(node_->get_logger(),
            "NEXT-PICK IK branch rejected before motion: descent intersects an obstacle.");
          setMotionProfile(true);
          continue;
        }

        // Execute only after BOTH parts of the route have passed collision
        // validation. The saved descent starts at the exact joint endpoint
        // used by transit_plan, so no alternate IK branch can be substituted.
        if (execute_motion_) {
          moveit::planning_interface::MoveGroupInterface::Plan transit;
          transit.trajectory = transit_plan.trajectory;
          const auto exec_result = arm_->execute(transit);
          if (exec_result != moveit::core::MoveItErrorCode::SUCCESS) {
            RCLCPP_ERROR(node_->get_logger(),
              "NEXT-PICK overhead transfer execution failed (code=%d).", exec_result.val);
            return false;
          }
        } else if (!updatePlanningStateFromTrajectory(transit_plan.trajectory)) {
          return false;
        }

        selected_orientation = orientations[oi];
        selected_descent = std::move(descent);
        RCLCPP_INFO(node_->get_logger(),
          "NEXT-PICK SAFE BRANCH SELECTED: yaw %zu, IK branch %zu; transit and full descent validated.",
          oi + 1, ci + 1);
        return true;
      }
    }

    arm_->setStartStateToCurrentState();
    arm_->clearPoseTargets();
    arm_->setPlanningPipelineId("ompl");
    arm_->setPlannerId("");
    setMotionProfile(true);
    RCLCPP_ERROR(node_->get_logger(),
      "No IK branch has both a collision-free overhead transfer and a collision-free full descent. "
      "Robot remains at the bin-retreat pose; no unsafe descent was executed.");
    return false;
  }

  bool planPickOverheadWithOrientation(
    double wx, double wy, double wz,
    geometry_msgs::msg::Quaternion & selected_orientation)
  {
    const auto current = normalizeQuaternion(currentToolOrientation());
    const auto vertical = makeVerticalDown(current);

    // The previous runtime log showed candidate 1 (current TCP orientation)
    // failing and candidate 2 (vertical-down) succeeding. Try that proven
    // orientation first to avoid an unnecessary full planning-time wait.
    const std::vector<geometry_msgs::msg::Quaternion> candidates = {
      vertical,
      current,
      rotateWorldZ(vertical, 1.5707963267948966),
      rotateWorldZ(vertical, 3.1415926535897932),
      rotateWorldZ(vertical, 4.7123889803846899)
    };

    const double pick_z = wz + pick_tcp_offset_;
    const double overhead_z = std::max(pick_z + approach_height_ + 0.055, 0.62);

    for (std::size_t i = 0; i < candidates.size(); ++i) {
      const auto target = worldPose(wx, wy, overhead_z, candidates[i]);
      RCLCPP_INFO(node_->get_logger(),
        "PICK-OVERHEAD orientation candidate %zu/%zu | q=(%.3f %.3f %.3f %.3f) | target=(%.3f %.3f %.3f)",
        i + 1, candidates.size(),
        candidates[i].x, candidates[i].y, candidates[i].z, candidates[i].w,
        wx, wy, overhead_z);

      if (planAndExecutePose(target, "PICK-OVERHEAD", 6.0)) {
        selected_orientation = candidates[i];
        RCLCPP_INFO(node_->get_logger(),
          "PICK-OVERHEAD orientation selected: candidate %zu.", i + 1);
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
      "All %zu downward-facing PICK-OVERHEAD orientation candidates failed from the current staged state. "
      "No overhead trajectory was executed.", candidates.size());
    return false;
  }

  bool setPlanningStartState()
  {
    if (execute_motion_) {
      arm_->setStartStateToCurrentState();
      return true;
    }
    if (!planning_state_) {
      RCLCPP_ERROR(node_->get_logger(), "PLAN ONLY has no simulated planning start state.");
      return false;
    }
    arm_->setStartState(*planning_state_);
    return true;
  }

  bool updatePlanningStateFromTrajectory(const moveit_msgs::msg::RobotTrajectory & trajectory)
  {
    if (execute_motion_) return true;
    if (!planning_state_ || trajectory.joint_trajectory.points.empty()) return false;

    const auto & names = trajectory.joint_trajectory.joint_names;
    const auto & positions = trajectory.joint_trajectory.points.back().positions;
    if (names.size() != positions.size()) return false;

    // The trajectory is generated for the configured MoveIt planning group,
    // so its joint names are already part of this RobotModel. MoveIt Jazzy's
    // RobotModel API does not provide hasVariable(); set positions directly.
    for (std::size_t i = 0; i < names.size(); ++i) {
      planning_state_->setVariablePosition(names[i], positions[i]);
    }
    planning_state_->update();
    return true;
  }

  static int64_t durationToNanoseconds(
    const builtin_interfaces::msg::Duration & duration)
  {
    return static_cast<int64_t>(duration.sec) * 1000000000LL
      + static_cast<int64_t>(duration.nanosec);
  }

  static void setDurationFromNanoseconds(
    builtin_interfaces::msg::Duration & duration,
    int64_t nanoseconds)
  {
    duration.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
    duration.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
  }

  bool reverseTrajectory(
    const moveit_msgs::msg::RobotTrajectory & forward,
    moveit_msgs::msg::RobotTrajectory & reverse)
  {
    const auto & source = forward.joint_trajectory.points;

    if (source.size() < 2 ||
        !forward.multi_dof_joint_trajectory.points.empty()) {
      RCLCPP_ERROR(node_->get_logger(),
        "Cannot reverse trajectory: invalid trajectory.");
      return false;
    }

    const int64_t total_time =
      durationToNanoseconds(source.back().time_from_start);

    if (total_time <= 0) {
      RCLCPP_ERROR(node_->get_logger(),
        "Cannot reverse trajectory: invalid duration.");
      return false;
    }

    reverse = forward;
    auto & points = reverse.joint_trajectory.points;
    std::reverse(points.begin(), points.end());

    int64_t previous_time = -1;

    for (auto & point : points) {
      const int64_t old_time =
        durationToNanoseconds(point.time_from_start);

      if (old_time < 0 || old_time > total_time) {
        RCLCPP_ERROR(node_->get_logger(),
          "Cannot reverse trajectory: invalid timestamp.");
        return false;
      }

      const int64_t new_time = total_time - old_time;

      if (new_time <= previous_time) {
        RCLCPP_ERROR(node_->get_logger(),
          "Cannot reverse trajectory: timestamps are not increasing.");
        return false;
      }

      setDurationFromNanoseconds(point.time_from_start, new_time);
      previous_time = new_time;

      for (double & velocity : point.velocities) {
        velocity = -velocity;
      }
    }

    RCLCPP_INFO(node_->get_logger(),
      "Reverse trajectory generated: %zu points.", points.size());
    return true;
  }


  // Fast IK pre-check from the current planning start state. This filters
  // geometrically unreachable TCP poses before spending time in OMPL.
  bool hasIKSolution(const geometry_msgs::msg::Pose & target, double timeout = 0.15)
  {
    if (!setPlanningStartState()) return false;

    moveit::core::RobotStatePtr start_state;
    if (execute_motion_) {
      start_state = arm_->getCurrentState(5.0);
    } else {
      start_state = planning_state_;
    }
    if (!start_state) {
      RCLCPP_WARN(node_->get_logger(), "IK pre-check: current planning state unavailable.");
      return false;
    }

    const auto * joint_model_group = start_state->getJointModelGroup(arm_->getName());
    if (!joint_model_group) {
      RCLCPP_ERROR(node_->get_logger(), "IK pre-check: joint group '%s' not found.", arm_->getName().c_str());
      return false;
    }

    moveit::core::RobotState ik_state(*start_state);
    const bool solved = ik_state.setFromIK(
      joint_model_group, target, "gripper_tip_link", timeout);
    if (solved) ik_state.update();
    return solved;
  }

  // Solve bin-approach IK from the LIVE joint state and pass that joint
  // solution to OMPL. This favors the nearby elbow/wrist branch and avoids
  // needless wrist-2/wrist-3 rotations from an unconstrained pose goal.
  bool planPoseNearCurrentJoints(
    const geometry_msgs::msg::Pose & target,
    const std::string & label,
    const std::string & color,
    double planning_time = 6.0)
  {
    if (!setPlanningStartState()) return false;

    moveit::core::RobotStatePtr start_state = execute_motion_
      ? arm_->getCurrentState(5.0) : planning_state_;
    if (!start_state) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Current robot state unavailable.", label.c_str());
      return false;
    }
    const auto * group = start_state->getJointModelGroup(arm_->getName());
    if (!group) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Joint group '%s' unavailable.",
        label.c_str(), arm_->getName().c_str());
      return false;
    }

    moveit::core::RobotState goal_state(*start_state);
    if (!goal_state.setFromIK(group, target, "gripper_tip_link", 0.35)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Seeded IK failed for %s bin.",
        label.c_str(), color.c_str());
      return false;
    }
    goal_state.update();

    std::vector<double> goal_positions;
    goal_state.copyJointGroupPositions(group, goal_positions);
    const auto & names = group->getVariableNames();
    if (goal_positions.size() != names.size()) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] IK joint vector size mismatch.", label.c_str());
      return false;
    }

    std::map<std::string, double> joint_goal;
    double weighted_delta = 0.0;
    for (std::size_t i = 0; i < names.size(); ++i) {
      const double current = start_state->getVariablePosition(names[i]);
      const double delta = std::remainder(goal_positions[i] - current, 2.0 * std::acos(-1.0));
      const bool wrist_56 = names[i] == "wrist_2_joint" || names[i] == "wrist_3_joint";
      weighted_delta += (wrist_56 ? 1.8 : 1.0) * std::abs(delta);
      joint_goal.emplace(names[i], goal_positions[i]);
    }
    RCLCPP_INFO(node_->get_logger(),
      "[%s] Seeded IK for %s: weighted joint travel metric %.3f rad; IK seeded from current joints.",
      label.c_str(), color.c_str(), weighted_delta);

    arm_->clearPoseTargets();
    if (!arm_->setJointValueTarget(joint_goal)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] MoveIt rejected joint-space target.", label.c_str());
      return false;
    }

    arm_->setNumPlanningAttempts(4);
    arm_->setPlanningTime(planning_time);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const auto result = arm_->plan(plan);
    arm_->setNumPlanningAttempts(3);
    arm_->setPlanningTime(4.0);
    arm_->clearPoseTargets();
    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Collision-aware joint route failed (code=%d).",
        label.c_str(), result.val);
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "[%s] Joint route planned: %zu points.",
      label.c_str(), plan.trajectory.joint_trajectory.points.size());

    if (!execute_motion_) return updatePlanningStateFromTrajectory(plan.trajectory);
    const auto execution = arm_->execute(plan);
    if (execution != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Joint route execution failed (code=%d).",
        label.c_str(), execution.val);
      return false;
    }
    return true;
  }

  // Legacy orientation search retained for diagnostics; bin transfer now uses
  // the current-state seeded joint-space target above.
  bool planBinRouteWithOrientationSearch(
    double bin_x, double bin_y, double transit_z,
    const geometry_msgs::msg::Quaternion & pick_orientation,
    geometry_msgs::msg::Quaternion & selected_orientation,
    const std::string & color)
  {
    const auto down = makeVerticalDown(pick_orientation);
    // A carried workpiece can make the original pick yaw collide with the
    // pedestal or the bin-side geometry. Try the proven vertical-down pose and
    // equivalent world-Z yaw variants. The TCP remains vertical-down; only its
    // yaw changes, and all candidates retain full collision checking.
    const std::vector<geometry_msgs::msg::Quaternion> candidates = {
      down,
      normalizeQuaternion(pick_orientation),
      rotateWorldZ(down, 1.5707963267948966),
      rotateWorldZ(down, 3.1415926535897932),
      rotateWorldZ(down, 4.7123889803846899)
    };

    for (std::size_t i = 0; i < candidates.size(); ++i) {
      const auto target = worldPose(bin_x, bin_y, transit_z, candidates[i]);
      RCLCPP_INFO(node_->get_logger(),
        "BIN ROUTE %s candidate %zu/%zu | target=(%.3f %.3f %.3f) | q=(%.3f %.3f %.3f %.3f)",
        color.c_str(), i + 1, candidates.size(), bin_x, bin_y, transit_z,
        candidates[i].x, candidates[i].y, candidates[i].z, candidates[i].w);

      RCLCPP_INFO(node_->get_logger(),
        "BIN ROUTE %s candidate %zu: multi-seed IK + Pilz PTP, OMPL obstacle-avoidance fallback.",
        color.c_str(), i + 1);

      const bool route_planned =
        planAndExecutePose(target, "PLAN-ROUTE-TO-COLOR-BIN", 6.0);
      if (route_planned) {
        selected_orientation = candidates[i];
        RCLCPP_INFO(node_->get_logger(),
          "BIN ROUTE %s selected orientation candidate %zu.", color.c_str(), i + 1);
        return true;
      }
      RCLCPP_WARN(node_->get_logger(),
        "BIN ROUTE %s candidate %zu has IK but OMPL could not find a collision-free route.",
        color.c_str(), i + 1);
    }

    RCLCPP_ERROR(node_->get_logger(),
      "No reachable, collision-free route found for %s bin after %zu orientation candidates.",
      color.c_str(), candidates.size());
    return false;
  }

  bool planAndExecutePose(
    const geometry_msgs::msg::Pose & target,
    const std::string & label,
    double planning_time = 8.0)
  {
    if (!setPlanningStartState()) return false;

    moveit::core::RobotStatePtr start_state = execute_motion_
      ? arm_->getCurrentState(5.0) : planning_state_;
    if (!start_state) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Cannot read current robot state.", label.c_str());
      return false;
    }
    const auto * group = start_state->getJointModelGroup(arm_->getName());
    if (!group) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Planning group '%s' is unavailable.",
        label.c_str(), arm_->getName().c_str());
      return false;
    }

    // Deterministic multi-seed IK. Small, repeatable seed offsets explore
    // nearby elbow/wrist branches without imposing arbitrary hard joint limits.
    const std::vector<std::pair<std::string, double>> seed_offsets = {
      {"", 0.0},
      {"shoulder_pan_joint", 0.30}, {"shoulder_pan_joint", -0.30},
      {"elbow_joint", 0.30}, {"elbow_joint", -0.30},
      {"wrist_1_joint", 0.25}, {"wrist_1_joint", -0.25},
      {"wrist_3_joint", 0.35}, {"wrist_3_joint", -0.35}
    };

    struct Candidate {
      std::map<std::string, double> joints;
      double score{std::numeric_limits<double>::max()};
    };
    std::vector<Candidate> candidates;
    const auto & names = group->getVariableNames();

    for (const auto & offset : seed_offsets) {
      moveit::core::RobotState seed(*start_state);
      if (!offset.first.empty()) {
        seed.setVariablePosition(offset.first,
          seed.getVariablePosition(offset.first) + offset.second);
        seed.update();
        if (!seed.satisfiesBounds(group)) continue;
      }

      moveit::core::RobotState goal(seed);
      if (!goal.setFromIK(group, target, "gripper_tip_link", 0.18)) continue;
      goal.update();

      Candidate candidate;
      double score = 0.0;
      double wrist_2 = 0.0;
      bool valid_bounds = true;
      for (const auto & name : names) {
        const double q_now = start_state->getVariablePosition(name);
        const double raw_goal = goal.getVariablePosition(name);
        // Select the equivalent angle nearest the current joint position.
        // Keep the original IK angle if the unwrapped state violates model bounds.
        const double unwrapped = q_now + std::remainder(raw_goal - q_now, 2.0 * std::acos(-1.0));
        goal.setVariablePosition(name, unwrapped);
        goal.update();
        double q_goal = unwrapped;
        if (!goal.satisfiesBounds(group)) {
          goal.setVariablePosition(name, raw_goal);
          goal.update();
          q_goal = raw_goal;
        }
        const double delta = std::abs(std::remainder(q_goal - q_now, 2.0 * std::acos(-1.0)));
        const bool wrist = (name == "wrist_2_joint" || name == "wrist_3_joint");
        score += (wrist ? 1.7 : 1.0) * delta;
        if (name == "wrist_2_joint") wrist_2 = q_goal;
        candidate.joints.emplace(name, q_goal);
      }
      valid_bounds = goal.satisfiesBounds(group);
      if (!valid_bounds) continue;

      // Discard numerically different IK seeds that converged to the same branch.
      bool duplicate = false;
      for (const auto & existing : candidates) {
        double joint_distance = 0.0;
        for (const auto & name : names) {
          joint_distance += std::abs(std::remainder(
            candidate.joints.at(name) - existing.joints.at(name), 2.0 * std::acos(-1.0)));
        }
        if (joint_distance < 0.05) {
          duplicate = true;
          break;
        }
      }
      if (duplicate) continue;

      // Prefer not to finish exactly at the wrist-5 singularity (q5 ~= 0).
      if (std::abs(wrist_2) < 0.12) score += 0.8;
      candidate.score = score;
      candidates.push_back(std::move(candidate));
    }

    if (candidates.empty()) {
      RCLCPP_ERROR(node_->get_logger(), "[%s] Multi-seed IK found no valid solution.", label.c_str());
      return false;
    }
    std::stable_sort(candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) { return a.score < b.score; });

    auto executePlan = [&](const moveit::planning_interface::MoveGroupInterface::Plan & plan) {
      if (!execute_motion_) return updatePlanningStateFromTrajectory(plan.trajectory);
      return arm_->execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    };

    const std::size_t branch_count = std::min<std::size_t>(2, candidates.size());
    for (std::size_t i = 0; i < branch_count; ++i) {
      RCLCPP_INFO(node_->get_logger(),
        "[%s] IK branch %zu/%zu weighted joint travel %.3f rad.",
        label.c_str(), i + 1, branch_count, candidates[i].score);

      arm_->clearPoseTargets();
      if (!arm_->setJointValueTarget(candidates[i].joints)) continue;
      moveit::planning_interface::MoveGroupInterface::Plan plan;

      // Primary: Pilz PTP generates a synchronized, repeatable joint-space move.
      // Pilz does not route around obstacles; any collision/invalid path is
      // rejected and the collision-aware OMPL planner is then used as fallback.
      arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
      arm_->setPlannerId("PTP");
      arm_->setNumPlanningAttempts(1);
      arm_->setPlanningTime(std::min(4.0, planning_time));
      auto result = arm_->plan(plan);
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        arm_->setPlanningPipelineId("ompl");
        arm_->setPlannerId("");
        arm_->setNumPlanningAttempts(3);
        arm_->setPlanningTime(4.0);
        arm_->clearPoseTargets();
        if (executePlan(plan)) {
          RCLCPP_INFO(node_->get_logger(),
            "[%s] Executed Pilz PTP branch %zu (%zu points).",
            label.c_str(), i + 1, plan.trajectory.joint_trajectory.points.size());
          return true;
        }
        RCLCPP_ERROR(node_->get_logger(), "[%s] Pilz PTP execution failed.", label.c_str());
        return false;
      }
      RCLCPP_WARN(node_->get_logger(),
        "[%s] Pilz PTP rejected branch %zu (code=%d); trying OMPL collision-aware route.",
        label.c_str(), i + 1, result.val);

      // Fallback: OMPL is retained specifically for obstacle avoidance when
      // the deterministic PTP segment is not collision-free.
      arm_->setPlanningPipelineId("ompl");
      arm_->setPlannerId("");
      arm_->setPlannerId("RRTConnectkConfigDefault");
      arm_->setNumPlanningAttempts(1);
      arm_->setPlanningTime(std::min(2.0, planning_time));
      result = arm_->plan(plan);
      arm_->setNumPlanningAttempts(3);
      arm_->setPlanningTime(4.0);
      arm_->clearPoseTargets();
      if (result == moveit::core::MoveItErrorCode::SUCCESS) {
        if (executePlan(plan)) {
          RCLCPP_INFO(node_->get_logger(),
            "[%s] Executed OMPL fallback branch %zu (%zu points).",
            label.c_str(), i + 1, plan.trajectory.joint_trajectory.points.size());
          return true;
        }
        RCLCPP_ERROR(node_->get_logger(), "[%s] OMPL fallback execution failed.", label.c_str());
        return false;
      }
    }

    arm_->setPlanningPipelineId("ompl");
    arm_->setPlannerId("");
    arm_->setNumPlanningAttempts(3);
    arm_->setPlanningTime(4.0);
    arm_->clearPoseTargets();
    RCLCPP_ERROR(node_->get_logger(),
      "[%s] All %zu selected IK branches failed both Pilz PTP and OMPL; no motion executed.",
      label.c_str(), branch_count);
    return false;
  }


  bool executeTrajectory(
    const moveit_msgs::msg::RobotTrajectory & trajectory,
    const std::string & label)
  {
    if (trajectory.joint_trajectory.points.empty()) {
      RCLCPP_ERROR(node_->get_logger(),
        "Empty trajectory at %s.", label.c_str());
      return false;
    }

    if (!execute_motion_) {
      if (!updatePlanningStateFromTrajectory(trajectory)) {
        RCLCPP_ERROR(node_->get_logger(),
          "Could not update planning state at %s.", label.c_str());
        return false;
      }

      RCLCPP_INFO(node_->get_logger(),
        "PLAN ONLY: trajectory validated at %s.", label.c_str());
      return true;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory = trajectory;

    const auto result = arm_->execute(plan);

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(),
        "Trajectory execution failed at %s (code=%d).",
        label.c_str(), result.val);
      return false;
    }

    RCLCPP_INFO(node_->get_logger(),
      "Trajectory executed: %s.", label.c_str());
    return true;
  }

  bool cartesianAndExecute(
    const geometry_msgs::msg::Pose & target,
    const std::string & label,
    moveit_msgs::msg::RobotTrajectory * saved_trajectory = nullptr)
  {
    if (!setPlanningStartState()) return false;

    // Primary: Pilz LIN for a straight Cartesian segment with a trapezoidal
    // Cartesian speed profile. The pipeline performs final collision validation.
    arm_->clearPoseTargets();
    if (arm_->setPoseTarget(target, "gripper_tip_link")) {
      arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
      arm_->setPlannerId("LIN");
      arm_->setNumPlanningAttempts(1);
      arm_->setPlanningTime(3.0);
      moveit::planning_interface::MoveGroupInterface::Plan lin_plan;
      const auto lin_result = arm_->plan(lin_plan);
      arm_->setPlanningPipelineId("ompl");
      arm_->setPlannerId("");
      arm_->setNumPlanningAttempts(3);
      arm_->setPlanningTime(4.0);
      arm_->clearPoseTargets();

      if (lin_result == moveit::core::MoveItErrorCode::SUCCESS &&
          !lin_plan.trajectory.joint_trajectory.points.empty()) {
        if (saved_trajectory) *saved_trajectory = lin_plan.trajectory;
        if (!execute_motion_) return updatePlanningStateFromTrajectory(lin_plan.trajectory);
        const auto execution = arm_->execute(lin_plan);
        if (execution == moveit::core::MoveItErrorCode::SUCCESS) {
          RCLCPP_INFO(node_->get_logger(),
            "[%s] Pilz LIN executed (%zu points).", label.c_str(),
            lin_plan.trajectory.joint_trajectory.points.size());
          return true;
        }
        RCLCPP_ERROR(node_->get_logger(), "[%s] Pilz LIN execution failed (code=%d).",
          label.c_str(), execution.val);
        return false;
      }
      RCLCPP_WARN(node_->get_logger(),
        "[%s] Pilz LIN could not produce a valid segment (code=%d); trying collision-checked Cartesian interpolation.",
        label.c_str(), lin_result.val);
    }

    // Fallback: MoveGroup Cartesian interpolation. Collision checking is
    // explicitly TRUE; incomplete paths are never executed.
    if (!setPlanningStartState()) return false;
    std::vector<geometry_msgs::msg::Pose> waypoints{target};
    moveit_msgs::msg::RobotTrajectory trajectory;
    moveit_msgs::msg::MoveItErrorCodes error_code;
    const double fraction = arm_->computeCartesianPath(
      waypoints, cartesian_step_, 0.0, trajectory, true, &error_code);
    const std::size_t points = trajectory.joint_trajectory.points.size();
    RCLCPP_INFO(node_->get_logger(),
      "[%s] Cartesian fallback COLLISION CHECK ON | fraction=%.3f | error=%d | points=%zu",
      label.c_str(), fraction, error_code.val, points);

    if (fraction < 0.99 || points == 0) {
      RCLCPP_ERROR(node_->get_logger(),
        "[%s] Both Pilz LIN and collision-checked Cartesian interpolation failed. No trajectory executed.",
        label.c_str());
      return false;
    }
    if (saved_trajectory) *saved_trajectory = trajectory;
    return executeTrajectory(trajectory, label);
  }

  // Read the authoritative Allowed Collision Matrix from MoveIt's monitored
  // planning scene. PlanningSceneInterface intentionally has no getPlanningScene()
  // method in MoveIt 2 Jazzy; the supported read path is GetPlanningScene service.
  bool getAllowedCollisionMatrix(
    moveit_msgs::msg::AllowedCollisionMatrix & acm)
  {
    if (!get_planning_scene_client_->wait_for_service(5s)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt service /get_planning_scene is unavailable.");
      return false;
    }

    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
      moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX;

    auto future = get_planning_scene_client_->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(),
        "Timed out reading the Allowed Collision Matrix from MoveIt.");
      return false;
    }

    const auto response = future.get();
    if (!response) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt returned an empty GetPlanningScene response.");
      return false;
    }

    acm = response->scene.allowed_collision_matrix;
    return true;
  }

  // Toggle only the requested ACM pairs and verify the resulting matrix.
  // In particular, target/finger contact is OFF while approaching/descending,
  // then ON only at the final grasp pose so the fingers can close around it.
  bool setCollisionPairsAllowed(
    const std::vector<std::pair<std::string, std::string>> & pairs,
    bool allowed)
  {
    moveit_msgs::msg::AllowedCollisionMatrix acm;
    if (!getAllowedCollisionMatrix(acm)) {
      return false;
    }

    std::map<std::string, std::size_t> index;
    for (std::size_t i = 0; i < acm.entry_names.size(); ++i) {
      index[acm.entry_names[i]] = i;
    }

    // Normalize existing rows before extending the matrix.
    for (auto & row : acm.entry_values) {
      row.enabled.resize(acm.entry_names.size(), false);
    }
    while (acm.entry_values.size() < acm.entry_names.size()) {
      moveit_msgs::msg::AllowedCollisionEntry row;
      row.enabled.resize(acm.entry_names.size(), false);
      acm.entry_values.push_back(row);
    }

    auto ensureName = [&](const std::string & name) {
      if (index.find(name) != index.end()) return;
      const std::size_t old_size = acm.entry_names.size();
      acm.entry_names.push_back(name);
      for (auto & row : acm.entry_values) row.enabled.push_back(false);
      moveit_msgs::msg::AllowedCollisionEntry new_row;
      new_row.enabled.resize(old_size + 1, false);
      acm.entry_values.push_back(new_row);
      index[name] = old_size;
    };

    for (const auto & pair : pairs) {
      ensureName(pair.first);
      ensureName(pair.second);
      const auto a = index.at(pair.first);
      const auto b = index.at(pair.second);
      acm.entry_values[a].enabled[b] = allowed;
      acm.entry_values[b].enabled[a] = allowed;
    }

    // Apply only the ACM diff. Do not resend robot state or world geometry.
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    diff.allowed_collision_matrix = acm;
    if (!planning_scene_->applyPlanningScene(diff)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt rejected the grasp collision-matrix update.");
      return false;
    }

    // Query MoveIt again and verify every requested pair before lifting.
    moveit_msgs::msg::AllowedCollisionMatrix verify;
    if (!getAllowedCollisionMatrix(verify)) {
      return false;
    }

    std::map<std::string, std::size_t> verify_index;
    for (std::size_t i = 0; i < verify.entry_names.size(); ++i) {
      verify_index[verify.entry_names[i]] = i;
    }
    for (const auto & pair : pairs) {
      const auto a = verify_index.find(pair.first);
      const auto b = verify_index.find(pair.second);
      if (a == verify_index.end() || b == verify_index.end() ||
          a->second >= verify.entry_values.size() ||
          b->second >= verify.entry_values[a->second].enabled.size() ||
          verify.entry_values[a->second].enabled[b->second] != allowed) {
        RCLCPP_ERROR(node_->get_logger(),
          "ACM verification failed for collision pair '%s' - '%s'.",
          pair.first.c_str(), pair.second.c_str());
        return false;
      }
    }

    RCLCPP_INFO(node_->get_logger(),
      "ACM verified: %zu collision pairs set to %s.", pairs.size(),
      allowed ? "ALLOWED" : "BLOCKED");
    return true;
  }

  bool waitForWorldObject(const std::string & id, bool should_exist)
  {
    for (int attempt = 0; attempt < 30 && rclcpp::ok(); ++attempt) {
      const auto objects = planning_scene_->getObjects({id});
      const bool exists = objects.find(id) != objects.end();
      if (exists == should_exist) return true;
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  bool waitForAttachedObject(const std::string & id, bool should_be_attached)
  {
    for (int attempt = 0; attempt < 30 && rclcpp::ok(); ++attempt) {
      const auto objects = planning_scene_->getAttachedObjects({id});
      const bool attached = objects.find(id) != objects.end();
      if (attached == should_be_attached) return true;
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  bool addProductCollisionObject(
    const std::string & id, double wx, double wy, double wz)
  {
    // Match the Gazebo collision envelope: 72 x 72 x 50 mm. The visual
    // workpiece remains 70 x 70 x 50 mm, leaving a 1 mm lateral safety margin
    // per face so finger contact is detected before visible mesh penetration.
    const auto existing_attached = planning_scene_->getAttachedObjects({id});
    if (existing_attached.find(id) != existing_attached.end()) {
      RCLCPP_ERROR(node_->get_logger(),
        "Product %s is already attached in MoveIt; refusing an unsafe retry.", id.c_str());
      return false;
    }
    planning_scene_->removeCollisionObjects({id});
    if (!waitForWorldObject(id, false)) {
      RCLCPP_ERROR(node_->get_logger(), "Stale MoveIt world object %s could not be removed.", id.c_str());
      return false;
    }

    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = "world";
    object.id = id;

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions = {0.072, 0.072, 0.05};

    geometry_msgs::msg::Pose pose;
    pose.position.x = wx;
    pose.position.y = wy;
    pose.position.z = wz;
    pose.orientation.w = 1.0;

    object.primitives.push_back(box);
    object.primitive_poses.push_back(pose);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    if (!planning_scene_->applyCollisionObject(object)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt rejected collision object for product %s.", id.c_str());
      return false;
    }
    if (!waitForWorldObject(id, true)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Product %s was not visible in the MoveIt world scene.", id.c_str());
      return false;
    }
    return true;
  }

  bool attachGazeboProduct(const std::string & id)
  {
    if (!gazebo_attach_client_->wait_for_service(10s)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Gazebo attach service /runtime_link_attacher/attach is unavailable.");
      return false;
    }
    auto request = std::make_shared<runtime_link_attacher::srv::AttachLink::Request>();
    request->parent_link = robot_model_name_ + "::" + gripper_parent_link_;
    request->child_link = id + "::body";
    auto future = gazebo_attach_client_->async_send_request(request);
    if (future.wait_for(4s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "Timed out attaching Gazebo product %s.", id.c_str());
      return false;
    }
    const auto response = future.get();
    if (!response || !response->success) {
      RCLCPP_ERROR(node_->get_logger(), "Gazebo attach failed for %s: %s",
        id.c_str(), response ? response->message.c_str() : "empty response");
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "Gazebo detachable-joint component registered: %s::body -> %s::%s",
      id.c_str(), robot_model_name_.c_str(), gripper_parent_link_.c_str());
    return true;
  }

  bool detachGazeboProduct(const std::string & id)
  {
    if (!gazebo_detach_client_->wait_for_service(10s)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Gazebo detach service /runtime_link_attacher/detach is unavailable.");
      return false;
    }
    auto request = std::make_shared<runtime_link_attacher::srv::DetachLink::Request>();
    request->parent_link = robot_model_name_ + "::" + gripper_parent_link_;
    request->child_link = id + "::body";
    auto future = gazebo_detach_client_->async_send_request(request);
    if (future.wait_for(4s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "Timed out detaching Gazebo product %s.", id.c_str());
      return false;
    }
    const auto response = future.get();
    if (!response || !response->success) {
      RCLCPP_ERROR(node_->get_logger(), "Gazebo detach failed for %s: %s",
        id.c_str(), response ? response->message.c_str() : "empty response");
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "Gazebo fixed joint removed for %s.", id.c_str());
    return true;
  }

  bool attachProductToGripper(const std::string & id)
  {
    // Gazebo DetachableJoint is created explicitly by attachGazeboProduct()
    // only after the gripper reports contact. This mirrors the confirmed
    // attachment in MoveIt's planning scene.
    const std::vector<std::string> touch_links = {
      "robotiq_85_left_finger_link",
      "robotiq_85_right_finger_link",
      "robotiq_85_left_finger_tip_link",
      "robotiq_85_right_finger_tip_link",
      "robotiq_85_left_inner_knuckle_link",
      "robotiq_85_right_inner_knuckle_link",
      "robotiq_85_left_knuckle_link",
      "robotiq_85_right_knuckle_link"
    };

    // Keep MoveIt's attachment frame identical to the Gazebo DetachableJoint
    // parent frame (wrist_3_link). The previous rewrite attached the Gazebo
    // object to wrist_3_link but attached its MoveIt collision object to
    // gripper_tip_link. Those frames have a non-zero transform; using different
    // parents makes the simulated object and MoveIt's carried collision body
    // disagree, which can appear as object/finger penetration or false contacts.
    if (!arm_->attachObject(id, gripper_parent_link_, touch_links)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt could not attach product %s after physical gripper contact.", id.c_str());
      return false;
    }
    if (!waitForAttachedObject(id, true)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Product %s was not confirmed attached in the MoveIt scene.", id.c_str());
      (void)arm_->detachObject(id);
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "Product %s registered as attached in MoveIt using the same wrist_3_link parent as Gazebo.",
      id.c_str());
    return true;
  }

  bool detachProductIntoBin(const std::string & gazebo_id, const std::string & scene_id)
  {
    // Release the Gazebo detachable joint first so gravity can drop the
    // workpiece into the bin. The MoveIt attachment is removed immediately
    // afterwards to keep the planning scene synchronized with Gazebo.
    if (!detachGazeboProduct(gazebo_id)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Gazebo could not release product %s into the bin.", gazebo_id.c_str());
      return false;
    }
    if (!arm_->detachObject(scene_id)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt could not detach product %s from the gripper.", gazebo_id.c_str());
      return false;
    }
    if (!waitForAttachedObject(scene_id, false)) {
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt still reports product %s as attached.", gazebo_id.c_str());
      return false;
    }

    // Gazebo keeps the released workpiece in the physical sorting bin.
    // Remove the temporary MoveIt collision object so the next workpiece
    // can use the same drop location without colliding with a stale virtual
    // object. Static bin walls/floor remain in the planning scene.
    planning_scene_->removeCollisionObjects({scene_id});
    if (!waitForWorldObject(scene_id, false)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Released product %s remains in the MoveIt world scene.", gazebo_id.c_str());
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "Product %s detached; Gazebo retains it in the sorting bin.", gazebo_id.c_str());
    return true;
  }

  bool commandGripper(double position, const std::string & label)
  {
    if (!execute_motion_) {
      RCLCPP_INFO(node_->get_logger(), "PLAN ONLY: gripper %s at position %.3f",
        label.c_str(), position);
      return true;
    }

    if (!gripper_client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper action server unavailable.");
      return false;
    }

    GripperCommand::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = gripper_max_effort_;

    auto send_future = gripper_client_->async_send_goal(goal);
    if (send_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(), "Timeout sending gripper goal (%s).", label.c_str());
      return false;
    }
    auto goal_handle = send_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper goal rejected (%s).", label.c_str());
      return false;
    }

    auto result_future = gripper_client_->async_get_result(goal_handle);
    // The Gazebo gripper action should finish when the target is reached or
    // when contact stalls the knuckle. The controller's stall detector is
    // configured for the DART simulation (see ur_gz_2f85_controllers.yaml).
    // Use a bounded wait: a 20 s wait previously stopped the whole production
    // cycle when low-level joint velocity noise prevented stall detection.
    if (result_future.wait_for(8s) != std::future_status::ready) {
      RCLCPP_ERROR(node_->get_logger(),
        "Gripper action did not report completion within 8 s (%s).", label.c_str());
      auto cancel_future = gripper_client_->async_cancel_goal(goal_handle);
      (void)cancel_future.wait_for(1s);
      return false;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result) {
      RCLCPP_ERROR(node_->get_logger(), "Gripper action failed (%s).", label.c_str());
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "Gripper %s: position=%.3f effort=%.1f stalled=%s reached_goal=%s",
      label.c_str(), wrapped.result->position, wrapped.result->effort,
      wrapped.result->stalled ? "true" : "false",
      wrapped.result->reached_goal ? "true" : "false");
    // A successful action alone is NOT proof of a grasp. Reaching the fully
    // closed target can mean the fingers passed beside/through the workpiece.
    // For this simulated cell, allow_stalling=true and the configured stall
    // detector are enabled; require an actual stall before creating any fixed
    // Gazebo constraint. This prevents an empty grasp from being teleported
    // into a seemingly successful pick by the link-attacher plugin.
    const bool stalled_before_closed_endpoint = wrapped.result->position <
      (position - gripper_contact_position_margin_);
    const bool stopped_at_expected_part_width =
      wrapped.result->position >= gripper_contact_position_min_;
    if (label == "CLOSE" &&
        (!wrapped.result->stalled || !stalled_before_closed_endpoint ||
         !stopped_at_expected_part_width)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Gripper CLOSE did not prove a workpiece grasp (position=%.3f, target=%.3f, "
        "minimum_contact_position=%.3f, stalled=%s, reached_goal=%s). "
        "No Gazebo fixed joint will be created; refusing to lift.",
        wrapped.result->position, position, gripper_contact_position_min_,
        wrapped.result->stalled ? "true" : "false",
        wrapped.result->reached_goal ? "true" : "false");
      return false;
    }
    return true;
  }

  bool runCycle(
    const std::string & id, const std::string & color,
    double wx, double wy, double wz)
  {
    // MoveIt uses one reusable collision-object identity. Gazebo continues to
    // use the real per-product model id for attach/detach services.
    const std::string scene_id = "active_workpiece";

    // In PLAN ONLY, carry each planned endpoint forward as the next segment's start state.
    // Plan each waypoint from the robot's actual current state.
    if (!execute_motion_) {
      planning_state_ = arm_->getCurrentState(5.0);
      if (!planning_state_) {
        RCLCPP_ERROR(node_->get_logger(), "Cannot obtain current robot state for PLAN ONLY.");
        return false;
      }
    }

    // Try the measured orientation first, then a geometrically corrected vertical-down
    // TCP orientation and four yaw variants. MoveIt remains free to solve all six joints.
    // No elbow-angle constraint is imposed.
    geometry_msgs::msg::Quaternion orientation;

    const double pick_z = wz + pick_tcp_offset_;

    // Use the final PICK pose as the LIFT start.
    // Lifting retraces the same vertical Cartesian line as the single descent.
    auto pick = worldPose(wx, wy, pick_z, geometry_msgs::msg::Quaternion{});

    // Keep RED and BLUE at their surveyed positions. GREEN is moved 0.20 m
    // farther from the robot along world -Y, matching the Gazebo world file.
    double bin_wx = 1.25, bin_wy = -1.75;
    if (color == "RED") { bin_wx = 0.75; bin_wy = -1.55; }
    else if (color == "GREEN") { bin_wx = 1.25; bin_wy = -1.75; }
    else if (color == "BLUE") { bin_wx = 1.75; bin_wy = -1.55; }
    else {
      RCLCPP_ERROR(node_->get_logger(), "Unknown product color '%s'.", color.c_str());
      return false;
    }

    // The sorting-bin walls extend to z=0.260 m. The TCP tracks the
    // workpiece centre (50 mm tall), so release above the rim with 30 mm
    // clearance: the workpiece bottom is then at z>=0.290 m. Releasing
    // above the opening lets gravity place it inside without inserting the
    // fingers or attached collision body through the bin walls.
    const double safe_bin_drop_z = std::max(bin_drop_z_, 0.315);
    const double safe_bin_approach_z =
      std::max(safe_bin_drop_z + std::max(bin_approach_height_, 0.12), 0.435);
    RCLCPP_INFO(node_->get_logger(),
      "CYCLE %s %s | pick world=(%.3f %.3f %.3f), bin=(%.2f %.2f), above-rim drop_z=%.3f approach_z=%.3f",
      id.c_str(), color.c_str(), wx, wy, wz, bin_wx, bin_wy,
      safe_bin_drop_z, safe_bin_approach_z);

    if (!commandGripper(gripper_open_position_, "OPEN-BEFORE-PICK")) return false;

    // Add the real workpiece to MoveIt's world scene BEFORE planning the
    // approach/descent. Actual finger and fingertip pad collisions remain
    // BLOCKED. Only the linkage/knuckle mesh pairs are allowed in MoveIt because
    // the runtime log showed those meshes alone falsely blocked the final
    // descent samples. The arm, wrist, palm and jaw-pad links remain checked.
    if (execute_motion_) {
      if (!addProductCollisionObject(scene_id, wx, wy, wz)) return false;
      const std::vector<std::pair<std::string, std::string>> fixed_safe_contacts = {
        {"base_link_inertia", "ur5e_pedestal"},
        {scene_id, "conveyor_zone2_belt"},
        // Finger links may touch the conveyor belt at the final pick height;
        // this exception does NOT permit them to pass through the workpiece.
        {"conveyor_zone2_belt", "robotiq_85_left_finger_link"},
        {"conveyor_zone2_belt", "robotiq_85_right_finger_link"},
        {"conveyor_zone2_belt", "robotiq_85_left_finger_tip_link"},
        {"conveyor_zone2_belt", "robotiq_85_right_finger_tip_link"},
        {"conveyor_zone2_belt", "robotiq_85_left_inner_knuckle_link"},
        {"conveyor_zone2_belt", "robotiq_85_right_inner_knuckle_link"},
        {"conveyor_zone2_belt", "robotiq_85_left_knuckle_link"},
        {"conveyor_zone2_belt", "robotiq_85_right_knuckle_link"}
      };
      // The previous runtime log showed that the descent was rejected only
      // because the *linkage* meshes (inner knuckles) intersected the workpiece
      // collision box in the last 3 Cartesian samples. These are not the jaw
      // contact pads. Keep the four actual finger/pad links collision-checked,
      // while allowing only the four knuckle/linkage pairs in MoveIt's ACM.
      // Gazebo's physical collision engine remains enabled for every link.
      const std::vector<std::pair<std::string, std::string>> target_linkage_contacts = {
        {scene_id, "robotiq_85_left_inner_knuckle_link"},
        {scene_id, "robotiq_85_right_inner_knuckle_link"},
        {scene_id, "robotiq_85_left_knuckle_link"},
        {scene_id, "robotiq_85_right_knuckle_link"}
      };
      const std::vector<std::pair<std::string, std::string>> target_finger_contacts = {
        {scene_id, "robotiq_85_left_finger_link"},
        {scene_id, "robotiq_85_right_finger_link"},
        {scene_id, "robotiq_85_left_finger_tip_link"},
        {scene_id, "robotiq_85_right_finger_tip_link"}
      };
      if (!setCollisionPairsAllowed(fixed_safe_contacts, true) ||
          !setCollisionPairsAllowed(target_linkage_contacts, true) ||
          !setCollisionPairsAllowed(target_finger_contacts, false)) {
        planning_scene_->removeCollisionObjects({scene_id});
        RCLCPP_ERROR(node_->get_logger(),
          "Cannot enforce collision checking for the target workpiece; refusing the grasp.");
        return false;
      }
    }

    // The first product starts from the captured startup/home pose and does
    // not need a bin-exit staging route. Later products use the fast overhead
    // transfer from the previous release pose.
    moveit_msgs::msg::RobotTrajectory prevalidated_next_pick_descent;
    const bool next_pick_descent_prevalidated = has_completed_cycle_;

    if (has_completed_cycle_) {
      if (!routeToNextPickStaging(
          wx, wy, wz + pick_tcp_offset_, orientation,
          prevalidated_next_pick_descent)) {
        if (execute_motion_) planning_scene_->removeCollisionObjects({scene_id});
        return false;
      }
    } else if (!planPickOverheadWithOrientation(wx, wy, wz, orientation)) {
      if (execute_motion_) planning_scene_->removeCollisionObjects({scene_id});
      return false;
    }

    // The final TCP coordinates and the existing pick pose are unchanged.
    // For later cycles, execute the exact descent trajectory that was already
    // collision-validated from the selected overhead IK branch.
    pick.orientation = orientation;
    setMotionProfile(false);
    const bool descended_to_pick = next_pick_descent_prevalidated
      ? executeTrajectory(prevalidated_next_pick_descent, "DESCEND-TO-PICK-PREVALIDATED")
      : cartesianAndExecute(pick, "DESCEND-TO-PICK");

    if (!descended_to_pick) {
      if (execute_motion_) planning_scene_->removeCollisionObjects({scene_id});
      return false;
    }

    // At the final grasp pose, permit the four jaw-pad links to contact the
    // workpiece so the gripper can close. The linkage pairs were already
    // selectively allowed above; the finger/pad pairs were collision-checked
    // throughout the approach and descent.
    if (execute_motion_) {
      const std::vector<std::pair<std::string, std::string>> target_finger_contacts = {
        {scene_id, "robotiq_85_left_finger_link"},
        {scene_id, "robotiq_85_right_finger_link"},
        {scene_id, "robotiq_85_left_finger_tip_link"},
        {scene_id, "robotiq_85_right_finger_tip_link"},
        {scene_id, "robotiq_85_left_inner_knuckle_link"},
        {scene_id, "robotiq_85_right_inner_knuckle_link"},
        {scene_id, "robotiq_85_left_knuckle_link"},
        {scene_id, "robotiq_85_right_knuckle_link"}
      };
      if (!setCollisionPairsAllowed(target_finger_contacts, true)) {
        planning_scene_->removeCollisionObjects({scene_id});
        RCLCPP_ERROR(node_->get_logger(),
          "Cannot enable finger contact at the final grasp pose; refusing to close gripper.");
        return false;
      }
    }

    // First close the real Robotiq fingers against the workpiece. The action
    // must report stalled=true; reached_goal alone is rejected because it can
    // indicate that the fingers closed without contacting the object.
    if (!commandGripper(gripper_close_position_, "CLOSE")) {
      RCLCPP_ERROR(node_->get_logger(),
        "No verified gripper contact. No Gazebo attachment was created; refusing to lift.");
      if (execute_motion_) planning_scene_->removeCollisionObjects({scene_id});
      return false;
    }

    // Only after verified finger contact do we create the Gazebo fixed joint.
    // RuntimeLinkAttacher acknowledges registration; Gazebo consumes the
    // DetachableJoint on a subsequent simulation update, so allow that update
    // before commanding the lift. The joint preserves the current relative pose.
    if (execute_motion_) {
      if (!attachGazeboProduct(id)) {
        RCLCPP_ERROR(node_->get_logger(),
          "Verified gripper contact but Gazebo attachment failed; refusing to lift.");
        planning_scene_->removeCollisionObjects({scene_id});
        return false;
      }
      std::this_thread::sleep_for(150ms);
    }

    // Mirror the confirmed Gazebo grasp in MoveIt's planning scene.
    if (execute_motion_ && !attachProductToGripper(scene_id)) {
      (void)detachGazeboProduct(id);
      planning_scene_->removeCollisionObjects({scene_id});
      RCLCPP_ERROR(node_->get_logger(),
        "MoveIt could not register the attached workpiece; refusing to lift.");
      return false;
    }

    // Lift in ONE commanded motion. The previous 50 mm loop caused four
    // separate starts/stops and visible hesitation. First try one collision-
    // checked vertical Pilz LIN to the full lift height. If the outer workspace
    // makes that endpoint unreachable, use one collision-checked PTP to a
    // nearby inward-shifted endpoint; never staircase the lift into small hops.
    setMotionProfile(true);
    const auto full_lift_pose = worldPose(
      wx, wy, pick_z + lift_height_, orientation);
    bool lift_ok = cartesianAndExecute(full_lift_pose, "LIFT-WORKPIECE-ONE-SHOT-LIN");
    if (!lift_ok) {
      const double base_x = 1.25;
      const double base_y = -0.75;
      double inward_x = base_x - wx;
      double inward_y = base_y - wy;
      const double inward_norm = std::hypot(inward_x, inward_y);
      if (inward_norm > 1e-6) {
        inward_x /= inward_norm;
        inward_y /= inward_norm;
      }

      for (const double offset : {0.02, 0.04, 0.06}) {
        const double candidate_x = wx + inward_x * offset;
        const double candidate_y = wy + inward_y * offset;
        const auto recovery_pose = worldPose(
          candidate_x, candidate_y, pick_z + lift_height_, orientation);
        const std::string recovery_label =
          "LIFT-WORKPIECE-ONE-SHOT-PTP-INWARD-" +
          std::to_string(static_cast<int>(std::round(offset * 1000.0))) + "mm";
        if (planAndExecutePose(recovery_pose, recovery_label, 4.0)) {
          wx = candidate_x;
          wy = candidate_y;
          lift_ok = true;
          RCLCPP_WARN(node_->get_logger(),
            "One-shot lift recovered with %.0f mm inward endpoint offset.",
            offset * 1000.0);
          break;
        }
      }
    }

    if (!lift_ok) {
      RCLCPP_ERROR(node_->get_logger(),
        "One-shot lift failed at full height %.3f m. Keeping gripper closed; "
        "refusing to traverse to the bin.", lift_height_);
      return false;
    }
    RCLCPP_INFO(node_->get_logger(),
      "ONE-SHOT WORKPIECE LIFT COMPLETE: %.3f m in one trajectory.", lift_height_);

    // Notify the conveyor only after the workpiece is confirmed attached and
    // the full lift trajectory has succeeded. This permits one next item to
    // advance while the arm is travelling to the sorting bin.
    if (execute_motion_) {
      std_msgs::msg::String lifted;
      lifted.data = id;
      lifted_pub_->publish(lifted);
      RCLCPP_INFO(node_->get_logger(),
        "PICK_LIFTED acknowledgement published for %s; conveyor may stage next item.",
        id.c_str());
    }

    // The old approach pose was z=0.22 m (0.12 + 0.10), below the bin rim
    // at z=0.26 m. That made the Cartesian MOVE-ABOVE segment drive the
    // attached gripper/workpiece through the bin wall. Keep the TCP above the
    // rim, then use a seeded joint-space route directly from the post-lift pose.
    // Reassert the above-rim approach/drop targets after the lift.
    // Do not first ask OMPL to reach the lower drop pose: the carried collision
    // body and the bin rim can make that goal invalid even when the high pose
    // is reachable. Search several vertical-down yaw branches and route only
    // to a safe point above the opening. Release from this high point; gravity
    // drops the workpiece into the bin without inserting the gripper through
    // the walls.
    setMotionProfile(true);
    geometry_msgs::msg::Quaternion bin_orientation;
    if (!planBinRouteWithOrientationSearch(
          bin_wx, bin_wy, safe_bin_approach_z,
          orientation, bin_orientation, color)) {
      RCLCPP_ERROR(node_->get_logger(),
        "No collision-free high approach to %s bin; keeping gripper closed.", color.c_str());
      return false;
    }
    orientation = bin_orientation;

    RCLCPP_INFO(node_->get_logger(),
      "Reached high release pose for %s at z=%.3f m; releasing above bin rim.",
      color.c_str(), safe_bin_approach_z);
    if (!commandGripper(gripper_open_position_, "OPEN-RELEASE-ABOVE-BIN")) return false;
    if (execute_motion_ && !detachProductIntoBin(id, scene_id)) return false;
    has_completed_cycle_ = true;

    // The robot is already above the bin rim after release. Do not add a
    // redundant retreat-to-the-same-pose plan; the next cycle starts from this
    // valid current state and uses the collision-checked staging waypoint.
    return true;
  }

  bool returnHomeAfterDrain()
  {
    if (home_returned_) return true;
    if (!execute_motion_) {
      RCLCPP_INFO(node_->get_logger(),
        "Conveyor STOPPED in PLAN ONLY mode; HOME motion intentionally not executed.");
      home_returned_ = true;
      return true;
    }
    if (!home_target_valid_) {
      RCLCPP_ERROR(node_->get_logger(),
        "Conveyor STOPPED but startup HOME target is unavailable; robot remains at safe final pose.");
      return false;
    }

    if (!setPlanningStartState()) return false;
    arm_->clearPoseTargets();
    if (!arm_->setJointValueTarget(home_joint_target_)) {
      RCLCPP_ERROR(node_->get_logger(), "MoveIt rejected captured HOME joint target.");
      return false;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    arm_->setPlanningPipelineId("pilz_industrial_motion_planner");
    arm_->setPlannerId("PTP");
    arm_->setNumPlanningAttempts(1);
    arm_->setPlanningTime(4.0);
    auto result = arm_->plan(plan);

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(node_->get_logger(),
        "Pilz PTP HOME route rejected (code=%d); trying OMPL with collision checking.", result.val);
      arm_->setPlanningPipelineId("ompl");
      arm_->setPlannerId("");
      arm_->setNumPlanningAttempts(5);
      arm_->setPlanningTime(8.0);
      result = arm_->plan(plan);
    }

    arm_->setPlanningPipelineId("ompl");
    arm_->setPlannerId("");
    arm_->setNumPlanningAttempts(3);
    arm_->setPlanningTime(4.0);
    arm_->clearPoseTargets();

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(),
        "Conveyor STOPPED, but no collision-free HOME trajectory exists. Robot remains stationary.");
      return false;
    }
    if (arm_->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(), "HOME trajectory execution failed.");
      return false;
    }
    home_returned_ = true;
    RCLCPP_INFO(node_->get_logger(),
      "GRACEFUL STOP COMPLETE: all products drained; robot returned to captured startup HOME once.");
    return true;
  }

  void commandCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(cycle_mutex_);

    std::string product_id, color;
    double wx = 0.0, wy = 0.0, wz = 0.4875;
    if (!extractString(msg->data, "product_id", product_id) ||
        !extractString(msg->data, "color", color) ||
        !extractNumber(msg->data, "x", wx) ||
        !extractNumber(msg->data, "y", wy) ||
        !extractNumber(msg->data, "z", wz)) {
      RCLCPP_ERROR(node_->get_logger(), "Invalid pick command JSON.");
      return;
    }

    if (product_id == last_product_id_ || product_id == failed_product_id_) {
      RCLCPP_WARN(node_->get_logger(),
        "Ignoring repeated command for already completed/failed product %s.", product_id.c_str());
      return;
    }

    RCLCPP_INFO(node_->get_logger(), "%s for %s.",
      execute_motion_ ? "Starting automatic pick/place" : "Validating complete pick/place plan (NO MOTION)",
      product_id.c_str());
    cycle_active_.store(true);
    bool success = false;
    try {
      success = runCycle(product_id, color, wx, wy, wz);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node_->get_logger(),
        "Unhandled exception during cycle %s: %s", product_id.c_str(), error.what());
      success = false;
    } catch (...) {
      RCLCPP_ERROR(node_->get_logger(),
        "Unknown exception during cycle %s.", product_id.c_str());
      success = false;
    }
    cycle_active_.store(false);

    if (!success) {
      failed_product_id_ = product_id;
      RCLCPP_ERROR(node_->get_logger(),
        "%s for %s. Robot will not automatically retry this product; conveyor will enter FAULT.",
        execute_motion_ ? "CYCLE FAILED" : "PLAN VALIDATION FAILED", product_id.c_str());
      if (execute_motion_) {
        std_msgs::msg::String failed;
        failed.data = product_id;
        failed_pub_->publish(failed);
      }
      return;
    }

    // Suppress duplicate command publications only after the complete sequence
    // has passed (PLAN ONLY) or completed (execution mode).
    last_product_id_ = product_id;

    if (!execute_motion_) {
      RCLCPP_INFO(node_->get_logger(),
        "PLAN VALIDATION PASSED for %s. Robot/gripper were NOT commanded and Conveyor was NOT acknowledged. "
        "Restart this node with execute_motion:=true only after reviewing the planned poses.",
        product_id.c_str());
      return;
    }

    std_msgs::msg::String done;
    done.data = product_id;
    done_pub_->publish(done);
    RCLCPP_INFO(node_->get_logger(),
      "CYCLE COMPLETE: %s released into %s bin. Robot stays at sorting station; Conveyor Manager acknowledged.",
      product_id.c_str(), color.c_str());
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr conveyor_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr done_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lifted_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr failed_pub_;
  rclcpp_action::Client<GripperCommand>::SharedPtr gripper_client_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_planning_scene_client_;
  rclcpp::Client<runtime_link_attacher::srv::AttachLink>::SharedPtr gazebo_attach_client_;
  rclcpp::Client<runtime_link_attacher::srv::DetachLink>::SharedPtr gazebo_detach_client_;
  std::string robot_model_name_{"ur5e"};
  std::string gripper_parent_link_{"wrist_3_link"};
  std::mutex cycle_mutex_;
  std::atomic<bool> cycle_active_{false};
  std::string last_product_id_;
  std::string failed_product_id_;
  moveit::core::RobotStatePtr planning_state_;
  std::map<std::string, double> home_joint_target_;
  bool home_target_valid_{false};
  bool home_returned_{false};
  bool has_completed_cycle_{false};

  bool execute_motion_{false};
  double approach_height_{0.15};
  double lift_height_{0.18};
  double pick_tcp_offset_{0.0225};
  double bin_drop_z_{0.12};
  double bin_approach_height_{0.10};
  double transit_height_{0.50};
  double velocity_scale_{0.50};
  double acceleration_scale_{0.40};
  double transit_velocity_scale_{0.55};
  double transit_acceleration_scale_{0.45};
  double precision_velocity_scale_{0.20};
  double precision_acceleration_scale_{0.18};
  double cartesian_step_{0.005};
  double gripper_open_position_{0.0};
  double gripper_close_position_{0.60};
  double gripper_max_effort_{50.0};
  double gripper_contact_position_margin_{0.03};
  double gripper_contact_position_min_{0.12};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ur5e_moveit_connection");

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  try {
    std::promise<std::string> urdf_promise;
    auto urdf_future = urdf_promise.get_future();
    auto urdf_sub = node->create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).reliable().transient_local(),
      [&urdf_promise](const std_msgs::msg::String::SharedPtr msg) {
        try { urdf_promise.set_value(msg->data); } catch (...) {}
      });

    RCLCPP_INFO(node->get_logger(), "Waiting for /robot_description...");
    if (urdf_future.wait_for(15s) != std::future_status::ready)
      throw std::runtime_error("Timed out waiting for /robot_description");
    const std::string urdf = urdf_future.get();

    auto param_client = std::make_shared<rclcpp::AsyncParametersClient>(node, "/move_group");
    if (!param_client->wait_for_service(15s))
      throw std::runtime_error("Cannot connect to /move_group parameter service");

    auto srdf_future = param_client->get_parameters({"robot_description_semantic"});
    if (srdf_future.wait_for(15s) != std::future_status::ready)
      throw std::runtime_error("Timed out getting SRDF");
    const auto srdf_params = srdf_future.get();
    if (srdf_params.empty() ||
        srdf_params[0].get_type() != rclcpp::ParameterType::PARAMETER_STRING)
      throw std::runtime_error("robot_description_semantic missing or invalid");
    const std::string srdf = srdf_params[0].as_string();

    auto names_future = param_client->list_parameters({"robot_description_kinematics"}, 10);
    if (names_future.wait_for(15s) != std::future_status::ready)
      throw std::runtime_error("Timed out listing IK parameters");
    const auto names = names_future.get().names;
    if (names.empty()) throw std::runtime_error("No robot_description_kinematics parameters found");

    auto values_future = param_client->get_parameters(names);
    if (values_future.wait_for(15s) != std::future_status::ready)
      throw std::runtime_error("Timed out reading IK parameters");
    const auto values = values_future.get();

    node->declare_parameter<std::string>("robot_description", urdf);
    node->declare_parameter<std::string>("robot_description_semantic", srdf);
    for (const auto & p : values) {
      if (!node->has_parameter(p.get_name()))
        node->declare_parameter(p.get_name(), p.get_type());
      node->set_parameter(p);
    }

    RCLCPP_INFO(node->get_logger(), "URDF, SRDF and IK parameters loaded.");
    auto arm = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
      node, "ur_manipulator");
    arm->setEndEffectorLink("gripper_tip_link");
    arm->setPoseReferenceFrame("world");

    auto controller = std::make_shared<PickPlaceController>(node, arm);
    (void)urdf_sub;
    (void)controller;

    while (rclcpp::ok()) std::this_thread::sleep_for(200ms);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "Startup error: %s", e.what());
  }

  executor.cancel();
  if (spinner.joinable()) spinner.join();
  rclcpp::shutdown();
  return 0;
}
