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
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>

#include <mtc_executor_interfaces/action/pick_place_cylinder.hpp>
#include "mtc_executor_servers/static_scene_setup.hpp"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>

namespace mtc = moveit::task_constructor;

/**
 * @brief ROS 2 action server that wraps an MTC pick-and-place pipeline.
 *
 * Accepts PickPlaceCylinder goals supplying the target object pose, radius, and
 * height. All perception logic is handled externally - this node is responsible
 * only for motion planning and execution via MTC.
 *
 * Execution model:
 *  - Only one goal is active at a time; additional goals are rejected.
 *  - Cancel requests are not implemented (rejected).
 *  - Execution runs in a detached thread to avoid blocking the executor.
 *
 * Planning scene management:
 *  - Static obstacles (tables, walls) are added once at construction.
 *  - "target_cylinder" is added/removed per goal.
 */
class PickPlaceCylinderServer
{
public:
  using PickPlaceCylinder = mtc_executor_interfaces::action::PickPlaceCylinder;
  using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlaceCylinder>;
  using Move = franka_msgs::action::Move;
  using Grasp = franka_msgs::action::Grasp;
  using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;
  using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

  explicit PickPlaceCylinderServer(const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("pick_place_cylinder_server", options)}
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
    node_->get_parameter_or("ik_frame", ik_frame_, eef_group_name_);

    // --- Place pose parameters (world frame) ---
    double px, py, pz, ox, oy, oz, ow;
    node_->get_parameter_or("place_pose.position.x",    px, 0.5);
    node_->get_parameter_or("place_pose.position.y",    py, 0.25);
    node_->get_parameter_or("place_pose.position.z",    pz, 0.2);
    node_->get_parameter_or("place_pose.orientation.x", ox, 0.0);
    node_->get_parameter_or("place_pose.orientation.y", oy, 0.0);
    node_->get_parameter_or("place_pose.orientation.z", oz, 0.0);
    node_->get_parameter_or("place_pose.orientation.w", ow, 1.0);

    place_pose_.header.frame_id = "world";
    place_pose_.pose.position.x = px;
    place_pose_.pose.position.y = py;
    place_pose_.pose.position.z = pz;
    place_pose_.pose.orientation.x = ox;
    place_pose_.pose.orientation.y = oy;
    place_pose_.pose.orientation.z = oz;
    place_pose_.pose.orientation.w = ow;

    RCLCPP_INFO(node_->get_logger(),
      "Place pose: (%.3f, %.3f, %.3f)", px, py, pz);

    // --- Static planning scene obstacles (added once, persist between goals) ---
    mtc_executor_servers::setupStaticObstacles();

    // --- Action server ---
    using namespace std::placeholders;
    action_server_ = rclcpp_action::create_server<PickPlaceCylinder>(
      node_,
      "pick_place_cylinder",
      std::bind(&PickPlaceCylinderServer::handleGoal,     this, _1, _2),
      std::bind(&PickPlaceCylinderServer::handleCancel,   this, _1),
      std::bind(&PickPlaceCylinderServer::handleAccepted, this, _1)
    );

    RCLCPP_INFO(node_->get_logger(), "PickPlaceCylinder action server ready");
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
    std::shared_ptr<const PickPlaceCylinder::Goal> goal)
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
      "Goal accepted: cylinder at (%.3f, %.3f, %.3f), r=%.3f, h=%.3f",
      goal->target_pose.pose.position.x,
      goal->target_pose.pose.position.y,
      goal->target_pose.pose.position.z,
      goal->radius, goal->height);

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
    // Set flag before spawning thread so concurrent goals see it immediately
    goal_active_.store(true);
    std::thread{std::bind(&PickPlaceCylinderServer::execute, this, goal_handle)}.detach();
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

    auto result = std::make_shared<PickPlaceCylinder::Result>();
    auto feedback = std::make_shared<PickPlaceCylinder::Feedback>();

    const auto & goal = goal_handle->get_goal();

    // Helper lambda: abort goal with error message
    auto abort = [&](const std::string & msg) {
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      removeTargetCylinder();
      result->success = false;
      result->error_message = msg;
      goal_handle->abort(result);
    };

    // --- 1. Setup planning scene ---
    feedback->current_stage = "setting_up_planning_scene";
    goal_handle->publish_feedback(feedback);

    removeTargetCylinder();
    addTargetCylinder(goal->target_pose, goal->radius, goal->height);

    // --- 2. Open gripper ---
    feedback->current_stage = "opening_gripper";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      abort("Failed to open gripper at startup");
      return;
    }

    // --- 3. Prepare task (move to grasp pose) ---
    feedback->current_stage = "executing_prepare_task";
    goal_handle->publish_feedback(feedback);

    auto prepare_task = createPrepareTask();
    if (!executeMTCTask(prepare_task, "prepare")) {
      abort("Prepare task failed");
      return;
    }

    // --- 4. Close gripper ---
    feedback->current_stage = "closing_gripper";
    goal_handle->publish_feedback(feedback);

    if (!closeGripper()) {
      abort("Gripper close failed");
      executeRecoveryTask();
      return;
    }

    // --- 5. Transport task (lift and move to place) ---
    feedback->current_stage = "executing_transport_task";
    goal_handle->publish_feedback(feedback);

    auto transport_task = createTransportTask();
    if (!executeMTCTask(transport_task, "transport")) {
      openGripper();  // attempt recovery release
      abort("Transport task failed");
      return;
    }

    // --- 6. Open gripper at place ---
    feedback->current_stage = "opening_gripper_at_place";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      RCLCPP_WARN(node_->get_logger(),
        "Gripper open at place failed - continuing with finish task");
    }

    // --- 7. Finish task (retreat and return home) ---
    feedback->current_stage = "executing_finish_task";
    goal_handle->publish_feedback(feedback);

    auto finish_task = createFinishTask();
    if (!executeMTCTask(finish_task, "finish")) {
      abort("Finish task failed");
      return;
    }

    // --- 8. Cleanup and succeed ---
    removeTargetCylinder();

    result->success = true;
    result->error_message = "";
    goal_handle->succeed(result);
    RCLCPP_INFO(node_->get_logger(), "PickPlaceCylinder action succeeded");
  }

  // ---------------------------------------------------------------------------
  // Planning scene helpers
  // ---------------------------------------------------------------------------

  /**
   * @brief Add the target cylinder from the action goal.
   */
  void addTargetCylinder(
    const geometry_msgs::msg::PoseStamped & pose_stamped,
    double radius,
    double height)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = "target_cylinder";
    object.header.frame_id = pose_stamped.header.frame_id;

    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions = {height, radius};  // [height, radius]

    object.primitive_poses.resize(1);
    object.primitive_poses[0] = pose_stamped.pose;

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(object);
  }

  /**
   * @brief Remove "target_cylinder" from the planning scene (idempotent).
   */
  void removeTargetCylinder()
  {
    moveit::planning_interface::PlanningSceneInterface psi;
    auto existing = psi.getObjects({"target_cylinder"});
    if (!existing.empty()) {
      psi.removeCollisionObjects({"target_cylinder"});
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  void addCylinder(
    const std::string & id, double height, double radius,
    double pos_x, double pos_y, double pos_z)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = id;
    object.header.frame_id = "world";

    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions = {height, radius};

    geometry_msgs::msg::Pose pose;
    pose.position.x = pos_x;
    pose.position.y = pos_y;
    pose.position.z = pos_z;
    pose.orientation.w = 1.0;

    object.primitive_poses.resize(1);
    object.primitive_poses[0] = pose;
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(object);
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

  bool closeGripper() { return executeGrasp(); }
  bool openGripper()  { return executeOpen();  }

  bool executeGrasp()
  {
    RCLCPP_INFO(node_->get_logger(), "Executing force-based grasp...");

    auto goal = Grasp::Goal();
    goal.width = 0.00;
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

    auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling_planner->setMaxVelocityScalingFactor(0.1);
    sampling_planner->setMaxAccelerationScalingFactor(0.1);
    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    mtc::Stage * current_state_ptr = current_state.get();
    task.add(std::move(current_state));

    // Move to pick position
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
      auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
      task.properties().exposeTo(grasp->properties(), {"eef", "group", "ik_frame"});
      grasp->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

      // Approach object
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", hand_frame);
        stage->properties().set("group", arm_group_name);
        stage->setMinMaxDistance(0.1, 0.15);
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = hand_frame;
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }

      // Generate grasp pose and compute IK
      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose("open");
        stage->setObject("target_cylinder");
        stage->setAngleDelta(M_PI / 12);
        stage->setMonitoredStage(current_state_ptr);

        Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
        Eigen::Quaterniond q =
          Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ());
        grasp_frame_transform.linear() = q.matrix();
        grasp_frame_transform.translation().z() = 0.1;

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>(
          "grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(8);
        wrapper->setMinSolutionDistance(1.0);
        wrapper->setIKFrame(grasp_frame_transform, hand_frame);
        wrapper->properties().set("group", arm_group_name);
        wrapper->properties().set("eef", hand_group_name);
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        grasp->insert(std::move(wrapper));
      }

      // Allow collisions between hand and object (prepare for grasping)
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow collision (hand,target_cylinder)");
        stage->allowCollisions(
          "target_cylinder",
          task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),
          true);
        grasp->insert(std::move(stage));
      }

      task.add(std::move(grasp));
    }

    return task;
  }

  mtc::Task createTransportTask()
  {
    mtc::Task task;
    task.stages()->setName("transport object");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_group_name = eef_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);
    task.setProperty("eef", hand_group_name);
    task.setProperty("ik_frame", hand_frame);

    auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    sampling_planner->setMaxVelocityScalingFactor(0.1);
    sampling_planner->setMaxAccelerationScalingFactor(0.1);
    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    mtc::Stage * attach_object_stage = nullptr;

    // Current state (gripper is now closed)
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Attach object
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject("target_cylinder", hand_frame);
      attach_object_stage = stage.get();
      task.add(std::move(stage));
    }

    // Lift object
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "lift object", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->setMinMaxDistance(0.1, 0.3);
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "lift_object");
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.z = 1.0;
      stage->setDirection(vec);
      task.add(std::move(stage));
    }

    // Move to place position
    {
      auto stage = std::make_unique<mtc::stages::Connect>(
        "move to place",
        mtc::stages::Connect::GroupPlannerVector{{arm_group_name, sampling_planner}});
      stage->setTimeout(5.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    // Place container
    {
      auto place = std::make_unique<mtc::SerialContainer>("place object");
      task.properties().exposeTo(place->properties(), {"eef", "group", "ik_frame"});
      place->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

      {
        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>(
          "generate place pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "place_pose");
        stage->setObject("target_cylinder");
        // World-frame place pose, configurable via ROS 2 parameters
        stage->setPose(place_pose_);
        stage->setMonitoredStage(attach_object_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>(
          "place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(2);
        wrapper->setMinSolutionDistance(1.0);
        wrapper->setIKFrame("target_cylinder");
        wrapper->properties().set("group", arm_group_name);
        wrapper->properties().set("eef", hand_group_name);
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        place->insert(std::move(wrapper));
      }

      task.add(std::move(place));
    }

    return task;
  }

  mtc::Task createFinishTask()
  {
    mtc::Task task;
    task.stages()->setName("finish placement");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_group_name = eef_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);
    // task.setProperty("eef", hand_group_name);
    // task.setProperty("ik_frame", hand_frame);

    auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    interpolation_planner->setMaxVelocityScalingFactor(0.1);
    interpolation_planner->setMaxAccelerationScalingFactor(0.1);
    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    // Current state (gripper is now open)
    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    // Detach object
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      stage->detachObject("target_cylinder", hand_frame);
      task.add(std::move(stage));
    }

    // Forbid collisions (object is no longer attached)
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
        "forbid collision (hand,target_cylinder)");
      stage->allowCollisions(
        "target_cylinder",
        task.getRobotModel()
          ->getJointModelGroup(hand_group_name)
          ->getLinkModelNamesWithCollisionGeometry(),
        false);
      task.add(std::move(stage));
    }

    // Retreat after placing
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->setMinMaxDistance(0.1, 0.3);
      stage->setIKFrame(hand_frame);
      stage->properties().set("marker_ns", "retreat");
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = "world";
      vec.vector.z = 0.5;
      stage->setDirection(vec);
      task.add(std::move(stage));
    }

    // Return home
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
  rclcpp_action::Server<PickPlaceCylinder>::SharedPtr action_server_;
  rclcpp_action::Client<Grasp>::SharedPtr grasp_client_;
  rclcpp_action::Client<Move>::SharedPtr move_client_;

  std::string arm_group_name_;
  std::string eef_group_name_;
  std::string ik_frame_;

  geometry_msgs::msg::PoseStamped place_pose_;

  std::atomic<bool> goal_active_{false};
  std::atomic<bool> command_in_progress_{false};
  std::atomic<bool> command_success_{false};
};


int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto server = std::make_shared<PickPlaceCylinderServer>(options);

  // MultiThreadedExecutor is required: MTC planning/execution makes internal
  // service and action calls that need the executor spinning concurrently with
  // the execution thread.
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(server->getNodeBaseInterface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
