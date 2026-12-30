"""Vision-guided Panda pick and place in the pick_place Gazebo world.

Requires the existing Gazebo/MoveIt launch and cube_detector.py.
The detector must publish PointStamped on /cube_detector/position in "world".
Run one operation at a time, with an empty gripper and a stationary cube.
"""

import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, Pose, PoseStamped
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import ParallelGripperCommand
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningScene,
    PlanningSceneComponents,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene


class PickPlace(Node):
    def __init__(self):
        super().__init__("vision_pick_place")

        self.cube_position = None
        self.cube_subscription = self.create_subscription(
            PointStamped, "/cube_detector/position", self.cube_callback, 10
        )

        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.execute_client = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )
        self.gripper_client = ActionClient(
            self, ParallelGripperCommand, "/panda_hand_controller/gripper_cmd"
        )

        self.cartesian_client = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )
        self.scene_client = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )
        self.get_scene_client = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

        self.approach_z = 1.00
        self.grasp_z = 0.868
        self.release_z = 0.874
        self.place_x = 0.45
        self.place_y = -0.20

    # ------------------------------------------------------------------
    # Vision
    # ------------------------------------------------------------------

    def cube_callback(self, msg):
        if msg.header.frame_id != "world":
            return

        position = (msg.point.x, msg.point.y, msg.point.z)

        if all(math.isfinite(value) for value in position):
            self.cube_position = position

    def wait_for_cube(self):
        # Discard earlier observations. Collect a new one after parking.
        self.cube_position = None
        self.get_logger().info("Looking for cube...")
        deadline = time.monotonic() + 10.0

        while rclpy.ok() and self.cube_position is None:
            if time.monotonic() >= deadline:
                self.get_logger().error("Cube not detected")
                return None
            rclpy.spin_once(self, timeout_sec=0.1)

        return self.cube_position

    # ------------------------------------------------------------------
    # Action and service helpers
    # ------------------------------------------------------------------

    def send_goal(self, client, goal):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Action server unavailable")

        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()

        if handle is None or not handle.accepted:
            raise RuntimeError("Action goal rejected")

        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future)
        response = future.result()

        if response is None:
            raise RuntimeError("No action result received")

        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f"Action failed. Status: {response.status}"
            )

        return response.result

    def call_service(self, client, request):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Service unavailable")

        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()

        if response is None:
            raise RuntimeError("Service call failed")

        return response

    def require_success(self, result, operation):
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f"{operation} failed: {result.error_code.val}"
            )

    # ------------------------------------------------------------------
    # MoveIt motion planning
    # ------------------------------------------------------------------

    def make_pose(self, x, y, z):
        target = PoseStamped()
        target.header.frame_id = "world"

        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z

        # Same downward-facing flange orientation as the original project.
        target.pose.orientation.x = math.cos(math.pi / 8)
        target.pose.orientation.y = -math.sin(math.pi / 8)
        target.pose.orientation.z = 0.0
        target.pose.orientation.w = 0.0
        return target

    def make_move_goal(self, constraints):
        goal = MoveGroup.Goal()
        goal.request.group_name = "panda_arm"
        goal.request.pipeline_id = "ompl"
        goal.request.num_planning_attempts = 10
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.15
        goal.request.max_acceleration_scaling_factor = 0.15
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [constraints]

        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    def move_to_pose(self, x, y, z):
        self.get_logger().info(
            f"Moving to pose: ({x:.4f}, {y:.4f}, {z:.4f})"
        )
        target = self.make_pose(x, y, z)

        position = PositionConstraint()
        position.header = target.header
        position.link_name = "panda_link8"

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.003]

        position.constraint_region.primitives = [sphere]
        position.constraint_region.primitive_poses = [target.pose]
        position.weight = 1.0

        orientation = OrientationConstraint()
        orientation.header = target.header
        orientation.link_name = "panda_link8"
        orientation.orientation = target.pose.orientation
        orientation.absolute_x_axis_tolerance = 0.03
        orientation.absolute_y_axis_tolerance = 0.03
        orientation.absolute_z_axis_tolerance = 0.03
        orientation.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints = [position]
        constraints.orientation_constraints = [orientation]

        result = self.send_goal(
            self.move_client, self.make_move_goal(constraints)
        )
        self.require_success(result, "Pose motion")

    def move_to_observation_pose(self):
        self.get_logger().info("Returning to observation pose")

        # Standard Panda 'ready' joint configuration (radians).
        joint_positions = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
        constraints = Constraints()

        for i, position in enumerate(joint_positions):
            joint = JointConstraint()
            joint.joint_name = f"panda_joint{i + 1}"
            joint.position = position
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)

        result = self.send_goal(
            self.move_client, self.make_move_goal(constraints)
        )
        self.require_success(result, "Observation pose")
        # Give Gazebo and the camera time to settle.
        time.sleep(1.0)

    def move_cartesian(self, x, y, z):
        self.get_logger().info(
            f"Cartesian motion to: ({x:.4f}, {y:.4f}, {z:.4f})"
        )
        target = self.make_pose(x, y, z)

        request = GetCartesianPath.Request()
        request.header = target.header
        request.group_name = "panda_arm"
        request.link_name = "panda_link8"
        request.start_state.is_diff = True
        request.waypoints = [target.pose]
        request.max_step = 0.005
        request.avoid_collisions = True

        if hasattr(request, "jump_threshold"):
            request.jump_threshold = 2.0
        if hasattr(request, "max_velocity_scaling_factor"):
            request.max_velocity_scaling_factor = 0.1
        if hasattr(request, "max_acceleration_scaling_factor"):
            request.max_acceleration_scaling_factor = 0.1

        response = self.call_service(self.cartesian_client, request)
        self.require_success(response, "Cartesian planning")

        self.get_logger().info(
            f"Cartesian fraction: {response.fraction:.3f}"
        )
        if response.fraction < 0.999:
            raise RuntimeError("Incomplete Cartesian path; not executing")

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution

        result = self.send_goal(self.execute_client, goal)
        self.require_success(result, "Trajectory execution")

    # ------------------------------------------------------------------
    # Parallel gripper
    # ------------------------------------------------------------------

    def move_gripper(self, position):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = ["panda_finger_joint1"]
        goal.command.position = [position]

        result = self.send_goal(self.gripper_client, goal)
        self.get_logger().info(
            f"Gripper position: {list(result.state.position)}"
        )
        self.get_logger().info(
            f"Reached goal: {result.reached_goal}; stalled: {result.stalled}"
        )

        # A successful action/allowed stall is not proof of a physical grasp.
        time.sleep(2.0)

    def open_gripper(self):
        self.get_logger().info("Opening gripper")
        self.move_gripper(0.04)

    def close_gripper(self):
        self.get_logger().info("Closing gripper")
        self.move_gripper(0.0)

    # ------------------------------------------------------------------
    # Collision objects and planning scene
    # ------------------------------------------------------------------

    def make_box(self, name, size, x, y, z):
        obj = CollisionObject()
        obj.header.frame_id = "world"
        obj.id = name
        obj.pose.orientation.w = 1.0

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = list(size)

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0

        obj.primitives = [primitive]
        obj.primitive_poses = [pose]
        obj.operation = CollisionObject.ADD
        return obj

    def update_scene(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        request = ApplyPlanningScene.Request()
        request.scene = scene

        response = self.call_service(self.scene_client, request)
        if not response.success:
            raise RuntimeError("Planning scene update failed")

    def get_scene(self, components):
        request = GetPlanningScene.Request()
        request.components.components = components
        return self.call_service(self.get_scene_client, request).scene

    def allow_collision(self, matrix, name1, name2):
        for name in (name1, name2):
            if name not in matrix.entry_names:
                matrix.entry_names.append(name)
                for row in matrix.entry_values:
                    row.enabled.append(False)

                new_row = AllowedCollisionEntry()
                new_row.enabled = [False] * len(matrix.entry_names)
                matrix.entry_values.append(new_row)

        i = matrix.entry_names.index(name1)
        j = matrix.entry_names.index(name2)
        matrix.entry_values[i].enabled[j] = True
        matrix.entry_values[j].enabled[i] = True

    def apply_allowed_contacts(self, pairs):
        current = self.get_scene(
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )
        matrix = current.allowed_collision_matrix

        for name1, name2 in pairs:
            self.allow_collision(matrix, name1, name2)

        scene = PlanningScene()
        scene.allowed_collision_matrix = matrix
        self.update_scene(scene)

    def setup_table(self):
        # Table is added BEFORE the first motion so MoveIt can avoid it.
        table = self.make_box(
            "table", [1.0, 0.8, 0.05], 0.25, 0.0, 0.725
        )
        scene = PlanningScene()
        scene.world.collision_objects = [table]
        self.update_scene(scene)
        self.apply_allowed_contacts([("table", "panda_link0")])

    def update_cube_in_scene(self, x, y, z):
        cube = self.make_box("cube", [0.04, 0.04, 0.04], x, y, z)
        scene = PlanningScene()
        scene.world.collision_objects = [cube]
        self.update_scene(scene)

    def setup_scene(self, pick_x, pick_y, pick_z):
        # Table already exists from setup_table().
        self.update_cube_in_scene(pick_x, pick_y, pick_z)

        self.apply_allowed_contacts([
            ("table", "panda_link0"),
            ("cube", "panda_leftfinger"),
            ("cube", "panda_rightfinger"),
            ("cube", "table"),
        ])

        self.get_logger().info("Planning scene configured")

    def attach_cube(self, attach=True):
        # This is a MoveIt planning-scene attachment, NOT a Gazebo weld.
        attached = AttachedCollisionObject()
        attached.link_name = "panda_hand"
        attached.object.id = "cube"
        attached.touch_links = [
            "panda_hand", "panda_leftfinger", "panda_rightfinger"
        ]
        attached.object.operation = (
            CollisionObject.ADD if attach else CollisionObject.REMOVE
        )

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects = [attached]
        self.update_scene(scene)

    def require_empty_attachment(self):
        # Never move blindly if an interrupted earlier run left an attachment.
        scene = self.get_scene(
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        if scene.robot_state.attached_collision_objects:
            raise RuntimeError(
                "MoveIt still has an attached object. Check the physical "
                "gripper and reset the simulation before retrying."
            )

    # ------------------------------------------------------------------
    # Recovery and application
    # ------------------------------------------------------------------

    def recover_failed_grasp(self, pick_x, pick_y, pick_z):
        self.get_logger().warn("Grasp unsuccessful; recovering")

        # The operator has confirmed the cube is NOT held.
        # We are already at the lifted approach height.
        self.open_gripper()
        self.attach_cube(False)

        # Restore the last measured table position instead of leaving a
        # detached collision object floating at the gripper's lift height.
        # This is an estimate; a knocked cube must be redetected on retry.
        self.update_cube_in_scene(pick_x, pick_y, pick_z)

        self.move_to_observation_pose()
        self.get_logger().info(
            "Recovery complete. Cube will be redetected on next run."
        )

    def pick_and_place(self):
        # 1. Establish a safe observation configuration before detecting.
        self.require_empty_attachment()
        self.setup_table()
        self.move_to_observation_pose()
        self.open_gripper()

        # 2. Get a fresh object position from the camera.
        position = self.wait_for_cube()
        if position is None:
            return

        pick_x, pick_y, pick_z = position
        if not (
            -0.23 <= pick_x <= 0.73
            and -0.38 <= pick_y <= 0.38
            and abs(pick_z - 0.77) < 0.02
        ):
            raise RuntimeError("Cube position outside expected table")

        self.get_logger().info(
            f"Detected picking position: "
            f"({pick_x:.4f}, {pick_y:.4f}, {pick_z:.4f})"
        )

        # 3. Use the same vision-derived coordinates in the collision scene
        #    and in all picking motions. Do not follow detections during motion.
        self.setup_scene(pick_x, pick_y, pick_z)

        # 4. Approach, descend, close and lift.
        self.move_to_pose(pick_x, pick_y, self.approach_z)
        self.move_cartesian(pick_x, pick_y, self.grasp_z)
        self.close_gripper()
        self.attach_cube(True)
        self.move_cartesian(pick_x, pick_y, self.approach_z)

        # 5. Confirm the physical grasp in Gazebo.
        answer = input(
            "Is the cube physically held above the table? [y/n]: "
        ).strip().lower()

        while answer not in ("y", "n"):
            answer = input("Please enter y or n: ").strip().lower()

        if answer == "n":
            self.recover_failed_grasp(pick_x, pick_y, pick_z)
            return

        # 6. Carry, descend, release and retreat.
        self.move_to_pose(self.place_x, self.place_y, self.approach_z)
        self.move_cartesian(self.place_x, self.place_y, self.release_z)
        self.open_gripper()
        self.attach_cube(False)
        self.move_cartesian(self.place_x, self.place_y, self.approach_z)

        # 7. Return to the observation posture so another trial can see.
        self.move_to_observation_pose()

        self.get_logger().info("VISION-BASED PICK AND PLACE COMPLETE!")


def main():
    rclpy.init()
    node = PickPlace()

    try:
        node.pick_and_place()
    except KeyboardInterrupt:
        node.get_logger().warn("Operation interrupted")
    except Exception as error:
        node.get_logger().error(str(error))
        node.get_logger().error(
            "Check robot and planning scene before retrying. "
            "Reset simulation if the operation was interrupted during a grasp."
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
