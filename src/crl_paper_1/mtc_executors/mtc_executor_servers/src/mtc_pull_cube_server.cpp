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

#include <mtc_executor_interfaces/action/mtc_pull_cube.hpp>
#include "mtc_executor_servers/static_scene_setup.hpp"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

namespace mtc = moveit::task_constructor;

class MtcPullCubeServer
{
public:
  using MTCPullCube = mtc_executor_interfaces::action::MTCPullCube;
  using GoalHandle = rclcpp_action::ServerGoalHandle<MTCPullCube>;
  using Move = franka_msgs::action::Move;
  using Grasp = franka_msgs::action::Grasp;
  using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;
  using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

  explicit MtcPullCubeServer(const rclcpp::NodeOptions & options)
  : node_{std::make_shared<rclcpp::Node>("mtc_pull_cube_server", options)}
  {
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

    node_->get_parameter_or("arm_group", arm_group_name_, std::string("fr3_arm"));
    node_->get_parameter_or("eef_group", eef_group_name_, std::string("fr3_hand"));
    node_->get_parameter_or("ik_frame", ik_frame_, std::string("fr3_hand_tcp"));

    RCLCPP_INFO(node_->get_logger(),
      "Parameters:\n  arm_group:  %s\n  eef_group:  %s\n  ik_frame:   %s",
      arm_group_name_.c_str(), eef_group_name_.c_str(), ik_frame_.c_str());

    mtc_executor_servers::setupStaticObstacles();

    using namespace std::placeholders;
    action_server_ = rclcpp_action::create_server<MTCPullCube>(
      node_,
      "mtc_pull_cube",
      std::bind(&MtcPullCubeServer::handleGoal, this, _1, _2),
      std::bind(&MtcPullCubeServer::handleCancel, this, _1),
      std::bind(&MtcPullCubeServer::handleAccepted, this, _1));

    RCLCPP_INFO(node_->get_logger(), "MTCPullCube action server ready on /mtc_pull_cube");
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface()
  {
    return node_->get_node_base_interface();
  }

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const MTCPullCube::Goal> goal)
  {
    if (goal_active_.load()) {
      RCLCPP_WARN(node_->get_logger(), "Goal rejected: another goal is already active");
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->cube_pose.header.frame_id != "world") {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: cube_pose.header.frame_id must be 'world', got '%s'",
        goal->cube_pose.header.frame_id.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    std::string orientation_error;
    geometry_msgs::msg::Quaternion normalized_orientation = goal->cube_pose.pose.orientation;
    if (!normalizeQuaternionInPlace(normalized_orientation, orientation_error)) {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: cube_pose.pose.orientation is invalid: %s",
        orientation_error.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->cube_size <= 0.0f) {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: cube_size must be > 0, got %.6f", goal->cube_size);
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->min_pull_distance <= 0.0f || goal->max_pull_distance <= 0.0f) {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: pull distances must be > 0 (min=%.6f, max=%.6f)",
        goal->min_pull_distance, goal->max_pull_distance);
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal->min_pull_distance > goal->max_pull_distance) {
      RCLCPP_ERROR(node_->get_logger(),
        "Goal rejected: min_pull_distance (%.6f) > max_pull_distance (%.6f)",
        goal->min_pull_distance, goal->max_pull_distance);
      return rclcpp_action::GoalResponse::REJECT;
    }

    RCLCPP_INFO(node_->get_logger(),
      "Goal accepted: pose=(%.3f, %.3f, %.3f), cube=%.3f, pull=[%.3f, %.3f]",
      goal->cube_pose.pose.position.x,
      goal->cube_pose.pose.position.y,
      goal->cube_pose.pose.position.z,
      goal->cube_size,
      goal->min_pull_distance,
      goal->max_pull_distance);

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_WARN(node_->get_logger(), "Cancel requested but not implemented - rejecting");
    return rclcpp_action::CancelResponse::REJECT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    goal_active_.store(true);
    std::thread{std::bind(&MtcPullCubeServer::execute, this, goal_handle)}.detach();
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    struct GoalGuard {
      std::atomic<bool> & flag;
      ~GoalGuard() { flag.store(false); }
    } guard{goal_active_};

    auto result = std::make_shared<MTCPullCube::Result>();
    auto feedback = std::make_shared<MTCPullCube::Feedback>();

    const auto & goal = goal_handle->get_goal();
    auto cube_pose = goal->cube_pose;

    auto fail = [&](const std::string & msg, bool attempt_recovery) {
      RCLCPP_ERROR(node_->get_logger(), "%s", msg.c_str());
      openGripper();
      if (attempt_recovery) {
        executeRecoveryTask();
      }
      cleanupScene();
      result->success = false;
      result->error_message = msg;
      goal_handle->abort(result);
    };

    std::string orientation_error;
    if (!normalizeQuaternionInPlace(cube_pose.pose.orientation, orientation_error)) {
      fail("Invalid goal orientation: " + orientation_error, false);
      return;
    }

    feedback->status = "setting_up_planning_scene";
    goal_handle->publish_feedback(feedback);

    cleanupScene();
    addTargetCube(cube_pose, goal->cube_size);

    feedback->status = "opening_gripper";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      fail("Failed to open gripper at startup", true);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    feedback->status = "executing_prepare_task";
    goal_handle->publish_feedback(feedback);

    auto prepare_task = createPrepareTask();
    if (!executeMTCTask(prepare_task, "prepare")) {
      fail("Prepare task failed", true);
      return;
    }

    feedback->status = "closing_gripper";
    goal_handle->publish_feedback(feedback);

    if (!closeGripper(goal->cube_size)) {
      fail("Gripper close failed", true);
      return;
    }

    feedback->status = "executing_pull_task";
    goal_handle->publish_feedback(feedback);

    auto pull_task = createPullTask(goal->min_pull_distance, goal->max_pull_distance);
    if (!executeMTCTask(pull_task, "pull")) {
      fail("Pull task failed", true);
      return;
    }

    feedback->status = "opening_gripper_release";
    goal_handle->publish_feedback(feedback);

    if (!openGripper()) {
      fail("Failed to open gripper for release", true);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    feedback->status = "detaching_cube";
    goal_handle->publish_feedback(feedback);

    detachAndAddPulledCube(cube_pose, goal->cube_size);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    feedback->status = "executing_retreat_task";
    goal_handle->publish_feedback(feedback);

    auto retreat_task = createRetreatTask();
    if (!executeMTCTask(retreat_task, "retreat")) {
      fail("Retreat task failed", true);
      return;
    }

    feedback->status = "final_cleanup";
    goal_handle->publish_feedback(feedback);

    cleanupScene();

    result->success = true;
    result->error_message = "";
    goal_handle->succeed(result);
    RCLCPP_INFO(node_->get_logger(), "MTCPullCube action succeeded. Robot at 'ready'.");
  }

  void addTargetCube(const geometry_msgs::msg::PoseStamped & pose_stamped, double cube_size)
  {
    moveit_msgs::msg::CollisionObject object;
    object.id = "target_cube";
    object.header.frame_id = pose_stamped.header.frame_id;

    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    object.primitives[0].dimensions = {cube_size, cube_size, cube_size};

    object.primitive_poses.resize(1);
    object.primitive_poses[0] = pose_stamped.pose;

    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    moveit::planning_interface::PlanningSceneInterface psi;
    psi.applyCollisionObject(object);
  }

  void detachAndAddPulledCube(const geometry_msgs::msg::PoseStamped & cube_pose, double cube_size)
  {
    moveit::planning_interface::PlanningSceneInterface psi;

    moveit_msgs::msg::AttachedCollisionObject detach_object;
    detach_object.object.id = "target_cube";
    detach_object.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObject(detach_object);

    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    moveit_msgs::msg::CollisionObject pulled_cube;
    pulled_cube.header.frame_id = "world";
    pulled_cube.id = "pulled_cube";

    shape_msgs::msg::SolidPrimitive cube;
    cube.type = shape_msgs::msg::SolidPrimitive::BOX;
    cube.dimensions = {cube_size, cube_size, cube_size};

    pulled_cube.primitives = {cube};
    pulled_cube.primitive_poses = {cube_pose.pose};
    pulled_cube.operation = moveit_msgs::msg::CollisionObject::ADD;

    psi.applyCollisionObject(pulled_cube);
  }

  void cleanupScene()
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

    std::vector<std::string> to_remove;
    auto existing = psi.getObjects({"target_cube", "pulled_cube"});
    for (const auto & pair : existing) {
      to_remove.push_back(pair.first);
    }
    if (!to_remove.empty()) {
      psi.removeCollisionObjects(to_remove);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  bool closeGripper(double grasp_width) { return executeGrasp(grasp_width); }
  bool openGripper() { return executeOpen(); }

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

    RCLCPP_INFO_STREAM(node_->get_logger(), task_name << " task completed successfully");
    return true;
  }

  void logError(const std::string & prefix, const moveit_msgs::msg::MoveItErrorCodes & error_code)
  {
    RCLCPP_ERROR_STREAM(node_->get_logger(),
      prefix << " - Code: " << std::to_string(error_code.val));
  }

  void executeRecoveryTask()
  {
    RCLCPP_INFO(node_->get_logger(), "Executing recovery task - returning to home position");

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
    task.stages()->setName("prepare for pull");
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

    {
      auto stage = std::make_unique<mtc::stages::Connect>(
        "move to pull",
        mtc::stages::Connect::GroupPlannerVector{{arm_group_name, sampling_planner}});
      stage->setTimeout(5.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    {
      auto pull = std::make_unique<mtc::SerialContainer>("grasp handle");
      task.properties().exposeTo(pull->properties(), {"eef", "group", "ik_frame"});
      pull->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group", "ik_frame"});

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "approach cube", cartesian_planner);
        stage->properties().set("marker_ns", "approach_cube");
        stage->properties().set("link", hand_frame);
        stage->properties().set("group", arm_group_name);
        stage->setMinMaxDistance(0.05, 0.15);
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = hand_frame;
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        pull->insert(std::move(stage));
      }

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
        wrapper->setIKFrame(grasp_frame_transform, hand_frame);
        wrapper->properties().set("group", arm_group_name);
        wrapper->properties().set("eef", hand_group_name);
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        pull->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow collision (hand,target_cube)");
        stage->allowCollisions(
          "target_cube",
          task.getRobotModel()
            ->getJointModelGroup(hand_group_name)
            ->getLinkModelNamesWithCollisionGeometry(),
          true);
        pull->insert(std::move(stage));
      }

      task.add(std::move(pull));
    }

    return task;
  }

  mtc::Task createPullTask(double min_pull_distance, double max_pull_distance)
  {
    mtc::Task task;
    task.stages()->setName("pull handle");
    task.loadRobotModel(node_);

    const std::string arm_group_name = arm_group_name_;
    const std::string hand_frame = ik_frame_;

    task.setProperty("group", arm_group_name);

    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner->setMaxVelocityScalingFactor(0.1);
    cartesian_planner->setMaxAccelerationScalingFactor(0.1);
    cartesian_planner->setStepSize(0.001);

    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    auto stage = std::make_unique<mtc::stages::MoveRelative>("pull object", cartesian_planner);
    stage->properties().set("group", arm_group_name);
    stage->properties().set("marker_ns", "pull_object");
    stage->setIKFrame(hand_frame);
    stage->setMinMaxDistance(min_pull_distance, max_pull_distance);

    geometry_msgs::msg::Vector3Stamped vec;
    vec.header.frame_id = hand_frame;
    vec.vector.z = -1.0;
    stage->setDirection(vec);
    task.add(std::move(stage));

    return task;
  }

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

    auto current_state = std::make_unique<mtc::stages::CurrentState>("current_state");
    task.add(std::move(current_state));

    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>(
        "retreat from handle", cartesian_planner);
      stage->properties().set("group", arm_group_name);
      stage->properties().set("marker_ns", "retreat_from_handle");
      stage->setIKFrame(hand_frame);
      stage->setMinMaxDistance(0.05, 0.15);
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = hand_frame;
      vec.vector.z = -1.0;
      stage->setDirection(vec);
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
      stage->properties().set("group", arm_group_name);
      stage->setGoal("ready");
      task.add(std::move(stage));
    }

    return task;
  }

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

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<MTCPullCube>::SharedPtr action_server_;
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

  auto server = std::make_shared<MtcPullCubeServer>(options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(server->getNodeBaseInterface());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
