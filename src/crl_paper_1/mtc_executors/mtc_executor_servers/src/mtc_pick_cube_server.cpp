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

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>

#include <mtc_executor_interfaces/action/pick_cube.hpp>
#include "mtc_executor_servers/static_scene_setup.hpp"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

namespace mtc = moveit::task_constructor;

/**
 * @brief ROS 2 action server that wraps an MTC pick-cube pipeline.
 *
 * Accepts PickCube goals supplying the target cube pose and side length.
 * The robot picks the cube, lifts it, and returns to the "ready" named state
 * while still holding the cube. The cube is removed from the planning scene
 * at the end of each goal (success or failure); it remains physically in the
 * gripper. The next goal opens the gripper first (dropping whatever is held).
 *
 * Approach axis convention:
 *   - Pregrasp: above cube along cube local +Z
 *   - Descent:  along cube local -Z (frame_id = "target_cube")
 *   - Lift:     along cube local +Z (frame_id = "target_cube")
 * The caller can modify target_pose.orientation to achieve alternate approach
 * directions (e.g., side pick).
 *
 * Execution model:
 *   - Only one goal active at a time; additional goals rejected.
 *   - Cancel requests are rejected.
 *   - Execution runs in a detached thread.
 */
class MtcPickCubeServer
{
public:
  using PickCube = mtc_executor_interfaces::action::PickCube;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PickCube>;
  using Move = franka_msgs::action::Move;
  using Grasp = franka_msgs::action::Grasp;
  using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;
  using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

  explicit MtcPickCubeServer(const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("mtc_pick_cube_server", options)}
  {
    // --- Gripper action clients ---
    grasp_client_ = rclcpp_action::create_client<Grasp>(node_, "/panda_gripper/grasp");
    move_client_ = rclcpp_action::create_client<Move>(node_, "/panda_gripper/move");

    RCLCPP_INFO(node_->get_logger(), "Waiting for gripper action servers...");
    if (!grasp_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(node_->get_logger(), "Grasp action server not available after 10s");
    }
    if (!move_client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(node_->get_logger(), "Move action server not available after 10s");
    }
    RCLCPP_INFO(node_->get_logger(), "Connected to gripper action servers");

    // --- MoveIt / MTC group parameters ---
    node_->get_parameter_or("arm_group", arm_group_name_, std::string("fr3_arm"));
    node_->get_parameter_or("eef_group", eef_group_name_, std::string("fr3_hand"));
    node_->get_parameter_or("ik_frame", ik_frame_, std::string("fr3_hand_tcp")); // fr3_hand_tcp (origin between fingers, z points wrist to finger gap) or fr3_hand (origin at wrist, z points wrist to finger gap).

    RCLCPP_INFO(node_->get_logger(),
      "Parameters:\n  arm_group:  %s\n  eef_group:  %s\n  ik_frame:   %s",
      arm_group_name_.c_str(), eef_group_name_.c_str(), ik_frame_.c_str());


    // --- Static planning scene obstacles (added once, persist between goals) ---
    mtc_executor_servers::setupStaticObstacles();

    // --- Action server ---
    using namespace std::placeholders;
    action_server_ = rclcpp_action::create_server<PickCube>(
      node_,
      "mtc_pick_cube",
      std::bind(&MtcPickCubeServer::handleGoal,     this, _1, _2),
      std::bind(&MtcPickCubeServer::handleCancel,   this, _1),
      std::bind(&MtcPickCubeServer::handleAccepted, this, _1)
    );

    RCLCPP_INFO(node_->get_logger(), "PickCube action server ready on /mtc_pick_cube");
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
    std::shared_ptr<const PickCube::Goal> goal)
  {
    if (goal_active_.load()) {
      RCLCPP_WARN(node_->get_logger(),
        "Goal rejected: another goal is already active");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->target_pose.header.frame_id != "world") {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: target_pose.header.frame_id must be 'world', got '%s'",
        goal->target_pose.header.frame_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_->get_logger(),
      "Goal accepted: cube at (%.3f, %.3f, %.3f), side=%.3f",
      goal->target_pose.pose.position.x,
      goal->target_pose.pose.position.y,
      goal->target_pose.pose.position.z,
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
    std::thread{std::bind(&MtcPickCubeServer::execute, this, goal_handle)}.detach();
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

    auto result = std::make_shared<PickCube::Result>();
    auto feedback = std::make_shared<PickCube::Feedback>();

    const auto & goal = goal_handle->get_goal();

    // Helper lambda: abort goal with error message
    auto abort = [&](const std::string & msg) {
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      removeTargetCube();
      result->success = false;
      result->error_message = msg;
      goal_handle->abort(result);
    };

    // --- 1. Cleanup scene from any previous goal ---
    feedback->current_stage = "setting_up_planning_scene";
    goal_handle->publish_feedback(feedback);

    removeTargetCube();  // remove/detach any cube from previous goal

    // --- 2. Open gripper (drops any physically held object) ---
    feedback->current_stage = "opening_gripper";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      abort("Failed to open gripper at startup");
      return;
    }

    // Wait for joint states to settle after gripper opens before MTC reads CurrentState
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // --- 3. Prepare task (approach and position for grasp) ---
    // IMPORTANT: create the MTC task (and its internal PlanningSceneMonitor) BEFORE
    // adding the target cube. The PSM subscribes to /monitored_planning_scene here.
    // Adding the cube AFTER the subscription ensures the PSM receives the scene diff.
    feedback->current_stage = "executing_prepare_task";
    goal_handle->publish_feedback(feedback);

    auto prepare_task = createPrepareTask();

    // Apply 2cm upward grasp offset so the gripper clears the floor on approach.
    auto adjusted_pose = goal->target_pose;
    adjusted_pose.pose.position.z += 0.04;
    addTargetCube(adjusted_pose, goal->side_length);
    // Wait for MTC's PSM to receive the scene update from move_group
    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    if (!executeMTCTask(prepare_task, "prepare")) {
      abort("Prepare task failed");
      return;
    }

    // --- 4. Close gripper ---
    feedback->current_stage = "closing_gripper";
    goal_handle->publish_feedback(feedback);

    if (!closeGripper(goal->side_length)) {
      abort("Gripper close failed");
      executeRecoveryTask();
      return;
    }

    // --- 5. Lift and return home ---
    feedback->current_stage = "executing_lift_return_task";
    goal_handle->publish_feedback(feedback);

    auto lift_return_task = createLiftReturnTask();
    if (!executeMTCTask(lift_return_task, "lift_return")) {
      openGripper();  // attempt recovery release
      abort("Lift and return task failed");
      return;
    }

    // --- 6. Cleanup planning scene; cube remains physically in gripper ---
    removeTargetCube();

    result->success = true;
    result->error_message = "";
    goal_handle->succeed(result);
    RCLCPP_INFO(node_->get_logger(),
      "PickCube action succeeded. Robot at 'ready', cube held in gripper.");
  }

  // ---------------------------------------------------------------------------
  // Planning scene helpers
  // ---------------------------------------------------------------------------

  /**
   * @brief Add the target cube from the action goal.
   */
  void addTargetCube(
    const geometry_msgs::msg::PoseStamped & pose_stamped,
    double side_length)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = "target_cube";
    object.header.frame_id = pose_stamped.header.frame_id;

    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    object.primitives[0].dimensions = {side_length, side_length, side_length};

    object.primitive_poses.resize(1);
    object.primitive_poses[0] = pose_stamped.pose;

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(object);
  }

  /**
   * @brief Remove "target_cube" from the planning scene (idempotent).
   *        Detaches it first if it is currently attached to the EEF.
   */
  void removeTargetCube()
  {
    moveit::planning_interface::PlanningSceneInterface psi;

    // Detach if attached
    auto attached = psi.getAttachedObjects({"target_cube"});
    if (!attached.empty()) {
      moveit_msgs::msg::AttachedCollisionObject detach;
      detach.object.id = "target_cube";
      detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      psi.applyAttachedCollisionObject(detach);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Remove from world
    auto existing = psi.getObjects({"target_cube"});
    if (!existing.empty()) {
      psi.removeCollisionObjects({"target_cube"});
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  void addBox(
    const std::string & id,
    double size_x, double size_y, double size_z,
    double pos_x, double pos_y, double pos_z)
  {
    moveit_msgs::msg::CollisionObject box;
    box.id = id;
    box.header.frame_id = "world";

    box.primitives.resize(1);
    box.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    box.primitives[0].dimensions = {size_x, size_y, size_z};

    geometry_msgs::msg::Pose box_pose;
    box_pose.position.x = pos_x;
    box_pose.position.y = pos_y;
    box_pose.position.z = pos_z;
    box_pose.orientation.w = 1.0;

    box.primitive_poses.resize(1);
    box.primitive_poses[0] = box_pose;
    box.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(box);
  }

  // ---------------------------------------------------------------------------
  // Gripper control
  // ---------------------------------------------------------------------------

  bool closeGripper(double grasp_width) { return executeGrasp(grasp_width); }
  bool openGripper()  { return executeOpen();  }

  bool executeGrasp(double grasp_width)
  {
    RCLCPP_INFO(node_->get_logger(), "Executing force-based grasp...");

    // grasp success if width is within [goal.width - inner, goal.width + outer]
    auto goal = Grasp::Goal();
    goal.width = grasp_width; // target grasp width (m); adjust as needed for different cube sizes
    goal.speed = 0.03;
    goal.force = 50.0;
    goal.epsilon.inner = 0.01;
    goal.epsilon.outer = 0.01;

    command_in_progress_.store(true);
    command_success_.store(false);

    auto send_goal_options = rclcpp_action::Client<Grasp>::SendGoalOptions();
    send_goal_options.result_callback =
      [this](const GoalHandleGrasp::WrappedResult & result) {
        command_in_progress_.store(false);
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(node_->get_logger(), "Force-based grasp completed successfully");
          command_success_.store(true);
        } else {
          RCLCPP_WARN(node_->get_logger(), "Force-based grasp failed or incomplete");
          command_success_.store(false);
        }
      };

    grasp_client_->async_send_goal(goal, send_goal_options);

    auto start_time = std::chrono::steady_clock::now();
    while (command_in_progress_.load() && rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (std::chrono::steady_clock::now() - start_time > std::chrono::seconds(15)) {
        RCLCPP_ERROR(node_->get_logger(), "Grasp action timed out");
        return false;
      }
    }

    return command_success_.load();
  }

  bool executeOpen()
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
   * @brief Prepare task: approach the cube from above and position the gripper
   *        at the grasp location using a deterministic fixed-orientation IK.
   *
   * Approach convention:
   *   - Approach direction: cube local -Z (frame_id = "target_cube") aligned with hand +Z (frame_id = hand_frame)
   *
   * Using GenerateGraspPose with angle_delta = 2*PI generates a single
   * deterministic pose (no rotation search), consistent with the fixed
   * grasp orientation intent.
   */
  mtc::Task createPrepareTask()
  {
    mtc::Task task;
    task.stages()->setName("prepare for pick");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_group_name = eef_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);
    task.setProperty("eef", hand_group_name);
    task.setProperty("ik_frame", hand_frame);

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
    mtc::Stage * current_state_ptr = current_state.get();
    task.add(std::move(current_state));

    // Allow hand-cube collision at task level so the Connect stage (OMPL) accepts
    // pre-approach states where the fingers are still inside the cube's bounding box.
    // At short approach distances (~4 cm), the finger bodies span the full cube height,
    // so the pre-approach state has hand-cube overlap. Without this, OMPL rejects every
    // candidate goal state as GOAL_STATE_INVALID.
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "allow collision (hand,target_cube) for connect");
      stage->allowCollisions(
        "target_cube",
        task.getRobotModel()
          ->getJointModelGroup(hand_group_name)
          ->getLinkModelNamesWithCollisionGeometry(),
        true);
      task.add(std::move(stage));
    }

    // Move to pick region
    {
      auto stage = std::make_unique<mtc::stages::Connect>(
        "move to pick",
        mtc::stages::Connect::GroupPlannerVector{{arm_group_name, sampling_planner}});
      stage->setTimeout(5.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    // Pick approach container
    {
      auto pick = std::make_unique<mtc::SerialContainer>("pick cube");
      task.properties().exposeTo(pick->properties(), {"eef", "group", "ik_frame"});
      pick->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

      // Generate deterministic grasp pose and compute IK
      // angle_delta = 2*PI → GenerateGraspPose emits exactly one pose at angle 0,
      // giving a fixed orientation derived from the cube pose and grasp_frame_transform_.
      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose("open");
        stage->setObject("target_cube");
        stage->setAngleDelta(2.0 * M_PI);  // single deterministic pose
        stage->setMonitoredStage(current_state_ptr);

        // The fixed transform from cube frame to hand frame at grasp
        Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
        grasp_frame_transform.linear() =
            Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();  // Rotation of 180 degrees about X (hand approaches from above) (NOTE: hand z axis points out of wrist towards fingers, so this rotation makes the hand z axis point down towards the cube along the cube local -Z)
        // grasp_frame_transform.translation().z() = 0.1; // No translation offset is needed if the hand frame (e.g., fr3_hand_tcp) has its origen at the center of the gripper fingers. If the hand frame is at the wrist (e.g., fr3_hand), then an additional translation along z may be needed to account for the distance from the wrist to the gripper fingers.

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>(
          "grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(8);
        wrapper->setMinSolutionDistance(1.0);
        wrapper->setIKFrame(grasp_frame_transform, hand_frame); // The fixed transform from cube frame to hand frame for the grasp.
        wrapper->properties().set("group", arm_group_name);
        wrapper->properties().set("eef", hand_group_name);
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        wrapper->properties().set("ignore_collisions", true);  // hand will overlap cube at grasp; allow_collision stage handles this for Connect/Cartesian planners
        pick->insert(std::move(wrapper));
      }

      // Allow collisions between hand and cube (required before grasp)
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow collision (hand,target_cube)");
        stage->allowCollisions(
          "target_cube",
          task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),
          true);
        pick->insert(std::move(stage));
      }

      // Approach: move along hand frame +Z toward cube.
      // Inserted AFTER ComputeIK so CartesianPath backward propagation uses the
      // solved grasp joint configuration as its IK seed, not the CurrentState config.
      // The ModifyPlanningScene above ensures hand-cube collision is allowed when
      // CartesianPath evaluates the grasp start state.
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "approach cube", cartesian_planner);
        stage->properties().set("marker_ns", "approach_cube");
        // Use panda_link8 as the IK frame — it is the KDL chain tip for panda_arm.
        // KDL cannot solve IK for panda_hand_tcp directly (kinematics_solver_ik_links with
        // multiple entries crashes, tip_link extension makes errors worse). panda_link8 and
        // panda_hand_tcp share the same Z axis (fixed joint between them is yaw+Z-offset only),
        // so approach direction semantics are preserved.
        stage->setIKFrame("panda_link8");
        stage->properties().set("group", arm_group_name);
        stage->setMinMaxDistance(0.03, 0.15);
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = -1.0;  // world -Z = downward toward cube; backward prop moves +Z = pre-grasp directly above cube
        stage->setDirection(vec);
        stage->properties().set("ignore_collisions", true);  // hand may overlap cube at grasp state used as backward CartesianPath start
        pick->insert(std::move(stage));
      }

      task.add(std::move(pick));
    }

    return task;
  }

  /**
   * @brief Lift and return home task: attach cube, lift along cube +Z, return to ready.
   *
   * After closeGripper() succeeds, this task:
   *   1. Attaches the cube collision object to the hand frame.
   *   2. Lifts along cube local +Z.
   *   3. Returns to the "ready" named configuration.
   *
   * The cube stays attached in the MTC task; it is removed from the
   * planning scene outside of MTC after this task completes.
   */
  mtc::Task createLiftReturnTask()
  {
    mtc::Task task;
    task.stages()->setName("lift and return home");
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

    // Current state (gripper is now closed, cube grasped)
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Allow target_cube to collide with arm and hand links before attachment.
    // At the grasp configuration (arm extended low), panda_link7 overlaps the cube
    // bounding box. Without this, 'attach object' gets cost=inf from the collision check.
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "allow collision (arm+hand, target_cube) for attach");
      std::vector<std::string> links;
      for (const auto & name :
           task.getRobotModel()
             ->getJointModelGroup(arm_group_name)
             ->getLinkModelNamesWithCollisionGeometry())
        links.push_back(name);
      for (const auto & name :
           task.getRobotModel()
             ->getJointModelGroup(eef_group_name_)
             ->getLinkModelNamesWithCollisionGeometry())
        links.push_back(name);
      stage->allowCollisions("target_cube", links, true);
      task.add(std::move(stage));
    }

    // Attach cube to hand frame
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject("target_cube", hand_frame);
      task.add(std::move(stage));
    }

    // Lift object: assend along cube local +Z = hand frame -Z
    // Since the cube is now attached to the EEF, its frame moves with the robot,
    // Valid directions:
    //    frame_id = "target_cube", z = 1.0
    //    frame_id = hand_frame, z = -1.0
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "lift object", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->setMinMaxDistance(0.05, 0.15); // This is the postgrasp offset range (lift distance)
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "lift_object");
      geometry_msgs::msg::Vector3Stamped vec;
      // vec.header.frame_id = "world";
      // vec.vector.z = 1.0; // Move up in world frame (not consistent with approach direction if cube is not axis-aligned with world)
      // vec.header.frame_id = "target_cube";
      // vec.vector.z = 1.0;  // ascend along cube local +Z
      vec.header.frame_id = "world";
      vec.vector.z = 1.0;  // lift straight up in world frame (same reasoning as approach: wrist is tilted at floor-level grasps)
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
  rclcpp_action::Server<PickCube>::SharedPtr action_server_;
  rclcpp_action::Client<Grasp>::SharedPtr grasp_client_;
  rclcpp_action::Client<Move>::SharedPtr move_client_;

  std::string arm_group_name_;
  std::string eef_group_name_;
  std::string ik_frame_;

  std::atomic<bool> goal_active_{false};
  std::atomic<bool> command_in_progress_{false};
  std::atomic<bool> command_success_{false};
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto server = std::make_shared<MtcPickCubeServer>(options);

  // MultiThreadedExecutor is required: MTC planning/execution makes internal
  // service and action calls that need the executor spinning concurrently with
  // the execution thread.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(server->getNodeBaseInterface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
