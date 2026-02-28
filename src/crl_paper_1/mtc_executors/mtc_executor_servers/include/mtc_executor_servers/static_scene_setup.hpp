#ifndef MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_
#define MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_

#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

namespace mtc_executor_servers
{

/**
 * @brief Add static environment obstacles to the planning scene.
 *
 * Adds tables, walls, and other fixed obstacles that don't move during operation.
 * Call this once at server startup. Idempotent - safe to call multiple times.
 *
 * To modify static obstacles: edit this function. Changes automatically apply to all executors.
 */
inline void setupStaticObstacles()
{
  moveit::planning_interface::PlanningSceneInterface psi;

  auto addBox = [&](const std::string & id,
                    double size_x, double size_y, double size_z,
                    double pos_x, double pos_y, double pos_z)
  {
    moveit_msgs::msg::CollisionObject obj;
    obj.header.frame_id = "world";
    obj.id = id;
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;

    shape_msgs::msg::SolidPrimitive prim;
    prim.type = prim.BOX;
    prim.dimensions = {size_x, size_y, size_z};

    geometry_msgs::msg::Pose pose;
    pose.position.x = pos_x;
    pose.position.y = pos_y;
    pose.position.z = pos_z;
    pose.orientation.w = 1.0;

    obj.primitives = {prim};
    obj.primitive_poses = {pose};
    psi.applyCollisionObject(obj);
  };

  // Static obstacles - edit here to change environment geometry
  addBox("box_left",  1.0, 1.0, 0.2, -0.3, -0.6, -0.15);
  addBox("box_right", 1.0, 1.0, 0.2, -0.3,  0.6, -0.15);
  addBox("table",    1.0, 2.0, 0.2,  0.7, 0.0, -0.15);  // top at z=-0.05; 5cm below physical floor to avoid false collision with hand at grasp height
}

}  // namespace mtc_executor_servers

#endif  // MTC_EXECUTOR_SERVERS__STATIC_SCENE_SETUP_HPP_
