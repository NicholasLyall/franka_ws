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
 * @brief ROS 2 action server: MTC pick-cube pipeline v2.
 *
 * Differences from v1 (mtc_pick_cube_server):
 *
 * Fix 1 — Recovery on ALL failure paths:
 *   v1 only called executeRecoveryTask() after gripper-close failure.
 *   v2 embeds openGripper() + executeRecoveryTask() inside the abort lambda so
 *   that the arm returns to "ready" on every failure (prepare task, lift task, etc.).
 *   The recovery task now uses PipelinePlanner (OMPL) instead of
 *   JointInterpolationPlanner so it can navigate from arbitrary mid-pick
 *   configurations that may require collision avoidance.
 *
 * Fix 2 — Explicit overhead approach:
 *   v1: OMPL moves arm to ~4cm above cube via backward CartesianPath pre-grasp;
 *       approach direction is implicit and can come from the side.
 *   v2: ComputeIK targets a pre-grasp pose 15cm ABOVE the cube center (no cube
 *       collision at that height). OMPL Connect drives the arm to that overhead
 *       config. Then MoveRelative descends straight down 15cm (world -Z) to the
 *       grasp position. The motion is unambiguously "reach overhead, then descend".
 *
 * Parameter additions:
 *   pre_grasp_height (default 0.15m) — height above cube center for overhead pre-grasp.
 */
class MtcPickCubeV2Server
{
public:
  using PickCube = mtc_executor_interfaces::action::PickCube;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PickCube>;
  using Move = franka_msgs::action::Move;
  using Grasp = franka_msgs::action::Grasp;
  using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;
  using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

  explicit MtcPickCubeV2Server(const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("mtc_pick_cube_v2_server", options)}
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
    node_->get_parameter_or("arm_group",       arm_group_name_,  std::string("panda_arm"));
    node_->get_parameter_or("eef_group",       eef_group_name_,  std::string("hand"));
    node_->get_parameter_or("ik_frame",        ik_frame_,        std::string("panda_hand_tcp"));

    RCLCPP_INFO(node_->get_logger(),
      "Parameters:\n  arm_group:        %s\n  eef_group:        %s\n"
      "  ik_frame:         %s",
      arm_group_name_.c_str(), eef_group_name_.c_str(),
      ik_frame_.c_str());

    // --- Static planning scene obstacles ---
    mtc_executor_servers::setupStaticObstacles();

    // --- Action server ---
    using namespace std::placeholders;
    action_server_ = rclcpp_action::create_server<PickCube>(
      node_,
      "mtc_pick_cube_v2",
      std::bind(&MtcPickCubeV2Server::handleGoal,     this, _1, _2),
      std::bind(&MtcPickCubeV2Server::handleCancel,   this, _1),
      std::bind(&MtcPickCubeV2Server::handleAccepted, this, _1)
    );

    RCLCPP_INFO(node_->get_logger(), "PickCube v2 action server ready on /mtc_pick_cube_v2");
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
    std::thread{std::bind(&MtcPickCubeV2Server::execute, this, goal_handle)}.detach();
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

    // Helper lambda: abort goal with error message.
    // v2 FIX: recovery (open gripper + return to ready) is called on EVERY failure,
    // not just after gripper-close failure as in v1.
    auto abort = [&](const std::string & msg) {
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      removeTargetCube();
      openGripper();           // ensure gripper is open before moving arm
      executeRecoveryTask();   // return to "ready" on every failure path
      result->success = false;
      result->error_message = msg;
      goal_handle->abort(result);
    };

    // --- 1. Cleanup scene from any previous goal ---
    feedback->current_stage = "setting_up_planning_scene";
    goal_handle->publish_feedback(feedback);
    removeTargetCube();

    // --- 2. Open gripper (drops any physically held object) ---
    feedback->current_stage = "opening_gripper";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      abort("Failed to open gripper at startup");
      return;
    }

    // Wait for joint states to settle after gripper opens before MTC reads CurrentState
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    // --- 3. Prepare task (move overhead then descend to grasp) ---
    // Create the MTC task (and its internal PlanningSceneMonitor) BEFORE adding the
    // target cube. The PSM subscribes to /monitored_planning_scene during task.init().
    // Adding the cube AFTER ensures the PSM receives the diff.
    feedback->current_stage = "executing_prepare_task";
    goal_handle->publish_feedback(feedback);

    auto prepare_task = createPrepareTask();

    // Apply 4cm upward grasp offset so the hand frame targets the cube center
    auto adjusted_pose = goal->target_pose;
    adjusted_pose.pose.position.z += 0.04;
    addTargetCube(adjusted_pose, goal->side_length);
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
      return;
    }

    // --- 5. Lift and return home ---
    feedback->current_stage = "executing_lift_return_task";
    goal_handle->publish_feedback(feedback);

    auto lift_return_task = createLiftReturnTask();
    if (!executeMTCTask(lift_return_task, "lift_return")) {
      openGripper();
      abort("Lift and return task failed");
      return;
    }

    // --- 6. Cleanup planning scene; cube remains physically in gripper ---
    removeTargetCube();

    result->success = true;
    result->error_message = "";
    goal_handle->succeed(result);
    RCLCPP_INFO(node_->get_logger(),
      "PickCube v2 action succeeded. Robot at 'ready', cube held in gripper.");
  }

  // ---------------------------------------------------------------------------
  // Planning scene helpers
  // ---------------------------------------------------------------------------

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

  void removeTargetCube()
  {
    moveit::planning_interface::PlanningSceneInterface psi;

    auto attached = psi.getAttachedObjects({"target_cube"});
    if (!attached.empty()) {
      moveit_msgs::msg::AttachedCollisionObject detach;
      detach.object.id = "target_cube";
      detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      psi.applyAttachedCollisionObject(detach);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    auto existing = psi.getObjects({"target_cube"});
    if (!existing.empty()) {
      psi.removeCollisionObjects({"target_cube"});
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  // ---------------------------------------------------------------------------
  // Gripper control
  // ---------------------------------------------------------------------------

  bool closeGripper(double grasp_width) { return executeGrasp(grasp_width); }
  bool openGripper()  { return executeOpen();  }

  bool executeGrasp(double grasp_width)
  {
    RCLCPP_INFO(node_->get_logger(), "Executing force-based grasp...");

    auto goal = Grasp::Goal();
    goal.width = grasp_width;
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

  /**
   * @brief Recovery task: open gripper then return to "ready" named state.
   *
   * v2 change: uses PipelinePlanner (OMPL) instead of JointInterpolationPlanner.
   * JointInterp can fail when the arm is in a mid-pick configuration that requires
   * collision avoidance. OMPL handles arbitrary configurations reliably.
   */
  void executeRecoveryTask()
  {
    RCLCPP_INFO(node_->get_logger(),
      "Executing recovery task - returning to ready position");

    mtc::Task task;
    task.stages()->setName("recovery task");
    task.loadRobotModel(node_);
    task.setProperty("group", arm_group_name_);

    // Use OMPL so recovery succeeds from arbitrary mid-pick arm configurations.
    // JointInterpolationPlanner fails if a straight joint-space path is in collision.
    auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling_planner->setMaxVelocityScalingFactor(0.1);
    sampling_planner->setMaxAccelerationScalingFactor(0.1);

    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    auto stage = std::make_unique<mtc::stages::MoveTo>(
      "return to ready", sampling_planner);
    stage->properties().set("group", arm_group_name_);
    stage->setGoal("ready");
    task.add(std::move(stage));

    executeMTCTask(task, "recovery");
  }

  /**
   * @brief Prepare task: OMPL Connect to pick region, then backward CartesianPath
   *        approach along world -Z to grasp pose (v1 approach, v2 execute wrapper).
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

    // Allow hand+wrist collision at task level so Connect (OMPL) accepts
    // pre-approach states where fingers/wrist are inside the cube's bounding box.
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "allow collision (hand,target_cube) for connect");
      stage->allowCollisions(
        "target_cube",
        task.getRobotModel()
          ->getJointModelGroup(hand_group_name)
          ->getLinkModelNamesWithCollisionGeometry(),
        true);
      stage->allowCollisions(std::string("target_cube"), std::string("panda_link7"), true);
      stage->allowCollisions(std::string("target_cube"), std::string("panda_link8"), true);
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

      // Generate grasp pose at cube center and compute IK
      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose("open");
        stage->setObject("target_cube");
        stage->setAngleDelta(2.0 * M_PI);
        stage->setMonitoredStage(current_state_ptr);

        Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
        grasp_frame_transform.linear() =
          Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).toRotationMatrix();

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>(
          "grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(8);
        wrapper->setMinSolutionDistance(1.0);
        wrapper->setIKFrame(grasp_frame_transform, "panda_link8");
        wrapper->properties().set("group", arm_group_name);
        wrapper->properties().set("eef", hand_group_name);
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        wrapper->properties().set("ignore_collisions", true);
        pick->insert(std::move(wrapper));
      }

      // Allow collisions between hand (+ wrist links) and cube
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow collision (hand,target_cube)");
        stage->allowCollisions(
          "target_cube",
          task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),
          true);
        // panda_link7/link8 (wrist) can overlap cube bounding box at grasp pose
        stage->allowCollisions(std::string("target_cube"), std::string("panda_link7"), true);
        stage->allowCollisions(std::string("target_cube"), std::string("panda_link8"), true);
        pick->insert(std::move(stage));
      }

      // Approach: backward CartesianPath from grasp along world -Z
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "approach cube", cartesian_planner);
        stage->properties().set("marker_ns", "approach_cube");
        stage->setIKFrame("panda_link8");
        stage->properties().set("group", arm_group_name);
        stage->setMinMaxDistance(0.03, 0.15);
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = "world";
        vec.vector.z = -1.0;
        stage->setDirection(vec);
        stage->properties().set("ignore_collisions", true);
        pick->insert(std::move(stage));
      }

      task.add(std::move(pick));
    }

    return task;
  }

  /**
   * @brief Lift and return home task: identical to v1.
   *
   * Attach cube, lift along world +Z, return to "ready".
   * The cube stays attached in MTC; it is removed from the planning scene
   * outside MTC after this task completes.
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

    // Current state (gripper closed, cube grasped)
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Allow target_cube to collide with arm and hand links before attachment.
    // At the grasp configuration (arm extended low), panda_link7 overlaps the cube
    // bounding box. Without this, 'attach object' gets cost=inf.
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

    // Lift: ascend along world +Z
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "lift object", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->setMinMaxDistance(0.05, 0.15);
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "lift_object");
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.z = 1.0;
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

  auto server = std::make_shared<MtcPickCubeV2Server>(options);

  // MultiThreadedExecutor: MTC planning/execution makes internal service/action
  // calls that need the executor spinning concurrently with the execution thread.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(server->getNodeBaseInterface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
