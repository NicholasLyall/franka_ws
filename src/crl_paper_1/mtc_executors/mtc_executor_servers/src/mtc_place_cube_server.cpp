#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif

#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <franka_msgs/action/move.hpp>

#include <mtc_executor_interfaces/action/mtc_place_cube.hpp>
#include "mtc_executor_servers/static_scene_setup.hpp"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

namespace mtc = moveit::task_constructor;

/**
 * @brief ROS 2 action server that wraps an MTC place-cube pipeline.
 *
 * Accepts MTCPlaceCube goals supplying the target place pose and cube side
 * length. The cube is assumed to already be gripped by the robot.
 *
 * Pipeline:
 *   1. Add cube as attached collision object (already in gripper).
 *   2. Move to approach position (above target).
 *   3. Approach downward (Cartesian).
 *   4. Open gripper to release cube.
 *   5. Detach cube, add placed cube to scene.
 *   6. Retreat upward (Cartesian).
 *   7. Return to "ready" named state.
 *   8. Remove collision objects from scene.
 *
 * Execution model:
 *   - Only one goal active at a time; additional goals rejected.
 *   - Cancel requests are rejected.
 *   - Execution runs in a detached thread.
 */
class MtcPlaceCubeServer
{
public:
  using MTCPlaceCube = mtc_executor_interfaces::action::MTCPlaceCube;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MTCPlaceCube>;
  using Move = franka_msgs::action::Move;
  using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

  explicit MtcPlaceCubeServer(const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("mtc_place_cube_server", options)}
  {
    // --- Gripper action client (open only — no grasp needed for place) ---
    move_client_ = rclcpp_action::create_client<Move>(node_, "/panda_gripper/move");

    RCLCPP_INFO(node_->get_logger(), "Waiting for gripper action server...");
    if (!move_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(node_->get_logger(), "Move action server not available after 10s");
    }
    RCLCPP_INFO(node_->get_logger(), "Connected to gripper action server");

    // --- MoveIt / MTC group parameters ---
    node_->get_parameter_or("arm_group", arm_group_name_, std::string("fr3_arm"));
    node_->get_parameter_or("eef_group", eef_group_name_, std::string("fr3_hand"));
    node_->get_parameter_or("ik_frame", ik_frame_, std::string("fr3_hand_tcp"));

    RCLCPP_INFO(node_->get_logger(),
      "Parameters:\n  arm_group:  %s\n  eef_group:  %s\n  ik_frame:   %s",
      arm_group_name_.c_str(), eef_group_name_.c_str(), ik_frame_.c_str());

    // --- Static planning scene obstacles (added once, persist between goals) ---
    mtc_executor_servers::setupStaticObstacles();

    // --- Action server ---
    using namespace std::placeholders;
    action_server_ = rclcpp_action::create_server<MTCPlaceCube>(
      node_,
      "mtc_place_cube",
      std::bind(&MtcPlaceCubeServer::handleGoal,     this, _1, _2),
      std::bind(&MtcPlaceCubeServer::handleCancel,   this, _1),
      std::bind(&MtcPlaceCubeServer::handleAccepted, this, _1)
    );

    RCLCPP_INFO(node_->get_logger(), "MTCPlaceCube action server ready on /mtc_place_cube");
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface()
  {
    return node_->get_node_base_interface();
  }

private:
  // ---------------------------------------------------------------------------
  // Action server callbacks
  // ---------------------------------------------------------------------------

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const MTCPlaceCube::Goal> goal)
  {
    if (goal_active_.load()) {
      RCLCPP_WARN(node_->get_logger(),
        "Goal rejected: another goal is already active");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->cube_place_pose.header.frame_id != "world") {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: cube_place_pose.header.frame_id must be 'world', got '%s'",
        goal->cube_place_pose.header.frame_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    geometry_msgs::msg::Quaternion normalized_orientation = goal->cube_place_pose.pose.orientation;
    std::string orientation_error;
    if (!normalizeQuaternionInPlace(normalized_orientation, orientation_error)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: cube_place_pose.pose.orientation is invalid: %s",
        orientation_error.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_->get_logger(),
      "Goal accepted: place cube at (%.3f, %.3f, %.3f), side=%.3f",
      goal->cube_place_pose.pose.position.x,
      goal->cube_place_pose.pose.position.y,
      goal->cube_place_pose.pose.position.z,
      goal->side_length);

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandle> /*goal_handle*/)
  {
    RCLCPP_WARN(node_->get_logger(),
      "Cancel requested but not implemented - rejecting");
    return rclcpp_action::CancelResponse::REJECT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    goal_active_.store(true);
    std::thread{std::bind(&MtcPlaceCubeServer::execute, this, goal_handle)}.detach();
  }

  // ---------------------------------------------------------------------------
  // Execution thread
  // ---------------------------------------------------------------------------

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    // RAII guard: clear goal_active_ on any exit path
    struct GoalGuard {
      std::atomic<bool> & flag;
      ~GoalGuard() { flag.store(false); }
    } guard{goal_active_};

    auto result = std::make_shared<MTCPlaceCube::Result>();
    auto feedback = std::make_shared<MTCPlaceCube::Feedback>();

    const auto & goal = goal_handle->get_goal();
    auto place_pose = goal->cube_place_pose;
    const double side_length = goal->side_length;

    // Helper lambda: abort goal with error message
    auto abort = [&](const std::string & msg) {
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      cleanupScene();
      result->success = false;
      result->error_message = msg;
      goal_handle->abort(result);
    };

    std::string orientation_error;
    if (!normalizeQuaternionInPlace(place_pose.pose.orientation, orientation_error)) {
      abort("Invalid goal orientation: " + orientation_error);
      return;
    }

    // --- 1. Add cube as attached collision object (already in gripper) ---
    feedback->status = "attaching_cube";
    goal_handle->publish_feedback(feedback);

    RCLCPP_INFO(node_->get_logger(), "Adding cube as attached collision object");
    attachCubeToGripper(side_length);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // --- 2. Transport task (move to approach + approach down) ---
    feedback->status = "executing_transport_task";
    goal_handle->publish_feedback(feedback);

    auto transport_task = createTransportTask(place_pose);
    if (!executeMTCTask(transport_task, "transport")) {
      executeRecoveryTask();
      abort("Transport task failed - could not reach place approach position");
      return;
    }

    // --- 3. Open gripper to release cube ---
    feedback->status = "opening_gripper";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      executeRecoveryTask();
      abort("Failed to open gripper");
      return;
    }

    // Wait for joint states to settle after gripper opens
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // --- 4. Detach cube, add placed cube to scene ---
    feedback->status = "detaching_cube";
    goal_handle->publish_feedback(feedback);

    RCLCPP_INFO(node_->get_logger(), "Detaching cube and adding placed cube to scene");
    detachAndAddPlacedCube(place_pose, side_length);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // --- 5. Retreat task (lift up + return home) ---
    feedback->status = "executing_retreat_task";
    goal_handle->publish_feedback(feedback);

    auto retreat_task = createRetreatTask();
    if (!executeMTCTask(retreat_task, "retreat")) {
      executeRecoveryTask();
      abort("Retreat task failed");
      return;
    }

    // --- 6. Cleanup planning scene ---
    cleanupScene();

    result->success = true;
    result->error_message = "";
    goal_handle->succeed(result);
    RCLCPP_INFO(node_->get_logger(),
      "MTCPlaceCube action succeeded. Cube placed, robot at 'ready'.");
  }

  // ---------------------------------------------------------------------------
  // Planning scene helpers
  // ---------------------------------------------------------------------------

  /**
   * @brief Add the cube as an attached collision object on the gripper.
   *
   * The cube is centered at fr3_hand_tcp with a 180-degree pitch rotation
   * (matching the grasp from pick cube).
   */
  void attachCubeToGripper(double side_length)
  {
    moveit_msgs::msg::AttachedCollisionObject attached_object;
    attached_object.link_name = "panda_hand";
    attached_object.object.header.frame_id = "panda_hand_tcp";
    attached_object.object.id = "target_cube";
    attached_object.touch_links = {"panda_hand", "panda_leftfinger", "panda_rightfinger"};

    shape_msgs::msg::SolidPrimitive cube;
    cube.type = shape_msgs::msg::SolidPrimitive::BOX;
    cube.dimensions = {side_length, side_length, side_length};

    // Transform: 180 deg pitch (rotate around Y-axis)
    // This matches the expected grasp orientation from pick cube
    geometry_msgs::msg::Pose cube_pose;
    cube_pose.position.x = 0.0;
    cube_pose.position.y = 0.0;
    cube_pose.position.z = 0.0;
    cube_pose.orientation.x = 0.0;
    cube_pose.orientation.y = 1.0;  // 180 deg pitch
    cube_pose.orientation.z = 0.0;
    cube_pose.orientation.w = 0.0;

    attached_object.object.primitives = {cube};
    attached_object.object.primitive_poses = {cube_pose};
    attached_object.object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyAttachedCollisionObject(attached_object);
    RCLCPP_INFO(node_->get_logger(),
      "Attached target_cube (side=%.3f) with touch_links=[%s, %s, %s]",
      side_length,
      attached_object.touch_links[0].c_str(),
      attached_object.touch_links[1].c_str(),
      attached_object.touch_links[2].c_str());
  }

  /**
   * @brief Detach the cube from the gripper and add it back to the planning
   *        scene at the place location (prevents collision during retreat).
   */
  void detachAndAddPlacedCube(
    const geometry_msgs::msg::PoseStamped & place_pose,
    double side_length)
  {
    moveit::planning_interface::PlanningSceneInterface psi;

    // Detach from gripper
    moveit_msgs::msg::AttachedCollisionObject detach_object;
    detach_object.object.id = "target_cube";
    detach_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObject(detach_object);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Add cube back to planning scene at place location
    moveit_msgs::msg::CollisionObject cube_at_place;
    cube_at_place.header.frame_id = "world";
    cube_at_place.id = "placed_cube";

    shape_msgs::msg::SolidPrimitive cube;
    cube.type = shape_msgs::msg::SolidPrimitive::BOX;
    cube.dimensions = {side_length, side_length, side_length};

    cube_at_place.primitives = {cube};
    cube_at_place.primitive_poses = {place_pose.pose};
    cube_at_place.operation = moveit_msgs::msg::CollisionObject::ADD;

    psi.applyCollisionObject(cube_at_place);
  }

  /**
   * @brief Remove all cube-related collision objects from the planning scene.
   */
  void cleanupScene()
  {
    moveit::planning_interface::PlanningSceneInterface psi;

    // Detach if still attached
    auto attached = psi.getAttachedObjects({"target_cube"});
    if (!attached.empty()) {
      moveit_msgs::msg::AttachedCollisionObject detach;
      detach.object.id = "target_cube";
      detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      psi.applyAttachedCollisionObject(detach);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Remove from world
    std::vector<std::string> to_remove;
    auto existing = psi.getObjects({"target_cube", "placed_cube"});
    for (const auto & pair : existing) {
      to_remove.push_back(pair.first);
    }
    if (!to_remove.empty()) {
      psi.removeCollisionObjects(to_remove);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  // ---------------------------------------------------------------------------
  // Gripper control
  // ---------------------------------------------------------------------------

  bool openGripper()
  {
    RCLCPP_INFO(node_->get_logger(), "Opening gripper to 0.07m...");

    auto goal = Move::Goal();
    goal.width = 0.07;
    goal.speed = 0.1;

    command_in_progress_.store(true);
    command_success_.store(false);

    auto send_goal_options = rclcpp_action::Client<Move>::SendGoalOptions();
    send_goal_options.result_callback =
      [this](const GoalHandleMove::WrappedResult & result) {
        command_in_progress_.store(false);
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(node_->get_logger(), "Gripper opening completed successfully");
          command_success_.store(true);
        } else {
          RCLCPP_WARN(node_->get_logger(), "Gripper opening failed");
          command_success_.store(false);
        }
      };

    move_client_->async_send_goal(goal, send_goal_options);

    auto start_time = std::chrono::steady_clock::now();
    while (command_in_progress_.load() && rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (std::chrono::steady_clock::now() - start_time > std::chrono::seconds(10)) {
        RCLCPP_ERROR(node_->get_logger(), "Move action timed out");
        return false;
      }
    }

    return command_success_.load();
  }

  // ---------------------------------------------------------------------------
  // MTC pipeline
  // ---------------------------------------------------------------------------

  bool executeMTCTask(mtc::Task & task, const std::string & task_name)
  {
    try {
      task.init();
    } catch (mtc::InitStageException & e) {
      RCLCPP_ERROR_STREAM(node_->get_logger(),
        "Failed to initialize " << task_name << " task: " << e);
      return false;
    }

    auto error_code = task.plan(5);
    if (error_code != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      logError(task_name + " task planning failed", error_code);
      return false;
    }

    RCLCPP_INFO_STREAM(node_->get_logger(),
      task_name << " task planning succeeded with "
      << task.solutions().size() << " solution(s)");

    task.introspection().publishSolution(*task.solutions().front());
    auto result = task.execute(*task.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      logError(task_name + " task execution failed", result);
      return false;
    }

    RCLCPP_INFO_STREAM(node_->get_logger(),
      task_name << " task completed successfully");
    return true;
  }

  void logError(
    const std::string & prefix,
    const moveit_msgs::msg::MoveItErrorCodes & error_code)
  {
    RCLCPP_ERROR_STREAM(node_->get_logger(),
      prefix << " - Code: " << std::to_string(error_code.val));
  }

  void executeRecoveryTask()
  {
    RCLCPP_INFO(node_->get_logger(),
      "Executing recovery task - returning to home position");

    mtc::Task task;
    task.stages()->setName("recovery task");
    task.loadRobotModel(node_);
    task.setProperty("group", arm_group_name_);

    auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    interpolation_planner->setMaxVelocityScalingFactor(0.1);
    interpolation_planner->setMaxAccelerationScalingFactor(0.1);

    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
    stage->properties().set("group", arm_group_name_);
    stage->setGoal("ready");
    task.add(std::move(stage));

    executeMTCTask(task, "recovery");
  }

  /**
   * @brief Transport task: move to the approach position above the target,
   *        then descend along hand +Z to the place position.
   *
   * Stages:
   *   1. CurrentState
   *   2. MoveTo "move to approach" — OMPL planner, 0.15m above target
   *   3. MoveRelative "approach place" — Cartesian, hand +Z, 0.15m
   */
  mtc::Task createTransportTask(const geometry_msgs::msg::PoseStamped & place_pose)
  {
    mtc::Task task;
    task.stages()->setName("transport to place");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);

    // Planners
    auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling_planner->setMaxVelocityScalingFactor(0.1);
    sampling_planner->setMaxAccelerationScalingFactor(0.1);
    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    // Current state
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Move to approach position (0.15m above place target)
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>(
        "move to approach", sampling_planner);
      stage->properties().set("group", arm_group_name);

      // Compute approach pose: place position + 0.15m in world Z.
      // Use goal cube orientation in world and compensate for the fixed
      // cube-in-TCP attachment (180 deg about Y).
      geometry_msgs::msg::PoseStamped approach_pose;
      approach_pose.header.frame_id = "world";
      approach_pose.pose.position.x = place_pose.pose.position.x;
      approach_pose.pose.position.y = place_pose.pose.position.y;
      approach_pose.pose.position.z = place_pose.pose.position.z + 0.15;

      const Eigen::Quaterniond q_cube_in_world(
        place_pose.pose.orientation.w,
        place_pose.pose.orientation.x,
        place_pose.pose.orientation.y,
        place_pose.pose.orientation.z);
      const Eigen::Quaterniond q_cube_in_tcp(0.0, 0.0, 1.0, 0.0);  // w, x, y, z
      Eigen::Quaterniond q_tcp_in_world = q_cube_in_world * q_cube_in_tcp.inverse();
      q_tcp_in_world.normalize();

      approach_pose.pose.orientation.x = q_tcp_in_world.x();
      approach_pose.pose.orientation.y = q_tcp_in_world.y();
      approach_pose.pose.orientation.z = q_tcp_in_world.z();
      approach_pose.pose.orientation.w = q_tcp_in_world.w();

      stage->setGoal(approach_pose);
      stage->setIKFrame(hand_frame);
      task.add(std::move(stage));
    }

    // Approach: descend along hand +Z (toward fingers → downward)
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "approach place", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->properties().set("marker_ns", "approach_place");
      stage->setIKFrame(hand_frame);
      stage->setMinMaxDistance(0.10, 0.15);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = 1.0;  // hand +Z: toward fingers (downward)
      stage->setDirection(vec);
      task.add(std::move(stage));
    }

    return task;
  }

  /**
   * @brief Retreat task: lift upward from place position and return to "ready".
   *
   * Stages:
   *   1. CurrentState
   *   2. MoveRelative "retreat from place" — Cartesian, hand -Z, 0.15m
   *   3. MoveTo "return home" — JointInterpolation, "ready"
   */
  mtc::Task createRetreatTask()
  {
    mtc::Task task;
    task.stages()->setName("retreat and return home");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);

    auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    interpolation_planner->setMaxVelocityScalingFactor(0.1);
    interpolation_planner->setMaxAccelerationScalingFactor(0.1);
    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    // Current state (gripper is now open, cube released)
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Retreat: ascend along hand -Z (away from fingers → upward)
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "retreat from place", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->properties().set("marker_ns", "retreat_from_place");
      stage->setIKFrame(hand_frame);
      stage->setMinMaxDistance(0.10, 0.15);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = -1.0;  // hand -Z: away from fingers (upward)
      stage->setDirection(vec);
      task.add(std::move(stage));
    }

    // Return to named "ready" configuration
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>(
        "return home", interpolation_planner);
      stage->properties().set("group", arm_group_name);
      stage->setGoal("ready");
      task.add(std::move(stage));
    }

    return task;
  }

  // ---------------------------------------------------------------------------
  // Members
  // ---------------------------------------------------------------------------

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<MTCPlaceCube>::SharedPtr action_server_;
  rclcpp_action::Client<Move>::SharedPtr move_client_;

  std::string arm_group_name_;
  std::string eef_group_name_;
  std::string ik_frame_;

  std::atomic<bool> goal_active_{false};
  std::atomic<bool> command_in_progress_{false};
  std::atomic<bool> command_success_{false};

  bool normalizeQuaternionInPlace(
    geometry_msgs::msg::Quaternion & quaternion,
    std::string & error) const
  {
    const Eigen::Quaterniond raw_quaternion(
      quaternion.w, quaternion.x, quaternion.y, quaternion.z);
    const double norm = raw_quaternion.norm();
    if (norm < 1e-6) {
      error = "norm is near zero";
      return false;
    }

    Eigen::Quaterniond normalized = raw_quaternion.normalized();
    quaternion.x = normalized.x();
    quaternion.y = normalized.y();
    quaternion.z = normalized.z();
    quaternion.w = normalized.w();
    return true;
  }
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto server = std::make_shared<MtcPlaceCubeServer>(options);

  // MultiThreadedExecutor is required: MTC planning/execution makes internal
  // service and action calls that need the executor spinning concurrently with
  // the execution thread.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(server->getNodeBaseInterface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
