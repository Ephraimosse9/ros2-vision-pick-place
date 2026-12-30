import math
import time
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from geometry_msgs.msg import Pose, Quaternion
from shape_msgs.msg import SolidPrimitive

from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.srv import (
    GetCartesianPath,
    ApplyPlanningScene,
    GetPlanningScene
)

from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    CollisionObject,
    AttachedCollisionObject,
    AllowedCollisionEntry,
    PlanningSceneComponents,
    PlanningScene
)

from control_msgs.action import ParallelGripperCommand


class PickPlace(Node):

    def __init__(self):
        super().__init__("pick_place")

        self.arm = ActionClient(
            self, MoveGroup, "/move_action"
        )

        self.gripper = ActionClient(
            self, ParallelGripperCommand,
            "/panda_hand_controller/gripper_cmd"
        )

        self.trajectory = ActionClient(
            self, ExecuteTrajectory, "/execute_trajectory"
        )

        self.cartesian = self.create_client(
            GetCartesianPath, "/compute_cartesian_path"
        )

        self.apply_scene = self.create_client(
            ApplyPlanningScene, "/apply_planning_scene"
        )

        self.get_scene = self.create_client(
            GetPlanningScene, "/get_planning_scene"
        )

    # General helper for sending action goals
    def send_goal(self, client, goal):

        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("Action server unavailable")

        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        handle = future.result()

        if not handle.accepted:
            raise RuntimeError("Goal rejected")

        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, future)

        response = future.result()

        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Action failed: {response.result}")

        return response.result

    # General helper for calling services
    def call_service(self, client, request):

        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Service unavailable")

        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        return future.result()

    # Create a downward-facing end-effector pose
    def make_pose(self, x, y, z):

        pose = Pose()

        pose.position.x = x
        pose.position.y = y
        pose.position.z = z

        pose.orientation = Quaternion(
            x=math.cos(math.pi / 8),
            y=-math.sin(math.pi / 8),
            z=0.0,
            w=0.0
        )

        return pose

    # Move using MoveIt's motion planner
    def move_to_pose(self, x, y, z):

        pose = self.make_pose(x, y, z)
        goal = MoveGroup.Goal()

        goal.request.group_name = "panda_arm"
        goal.request.pipeline_id = "ompl"
        goal.request.allowed_planning_time = 5.0

        goal.request.max_velocity_scaling_factor = 0.15
        goal.request.max_acceleration_scaling_factor = 0.15

        goal.request.start_state.is_diff = True

        position = PositionConstraint()
        position.header.frame_id = "world"
        position.link_name = "panda_link8"
        position.weight = 1.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.003]

        position.constraint_region.primitives.append(sphere)
        position.constraint_region.primitive_poses.append(pose)

        orientation = OrientationConstraint()
        orientation.header.frame_id = "world"
        orientation.link_name = "panda_link8"
        orientation.orientation = pose.orientation

        orientation.absolute_x_axis_tolerance = 0.03
        orientation.absolute_y_axis_tolerance = 0.03
        orientation.absolute_z_axis_tolerance = 0.03
        orientation.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(position)
        constraints.orientation_constraints.append(orientation)

        goal.request.goal_constraints.append(constraints)

        goal.planning_options.plan_only = False
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        result = self.send_goal(self.arm, goal)

        if result.error_code.val != 1:
            raise RuntimeError("Motion failed")

    # Move the end-effector in a straight line
    def move_cartesian(self, x, y, z):

        request = GetCartesianPath.Request()

        request.header.frame_id = "world"
        request.group_name = "panda_arm"
        request.link_name = "panda_link8"

        request.start_state.is_diff = True
        request.max_step = 0.005
        request.avoid_collisions = True

        if hasattr(request, "jump_threshold"):
            request.jump_threshold = 2.0

        if hasattr(request, "max_velocity_scaling_factor"):
            request.max_velocity_scaling_factor = 0.1
            request.max_acceleration_scaling_factor = 0.1

        request.waypoints.append(self.make_pose(x, y, z))

        result = self.call_service(self.cartesian, request)

        if result.error_code.val != 1 or result.fraction < 0.999:
            raise RuntimeError(
                f"Cartesian path incomplete: {result.fraction}"
            )

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = result.solution

        result = self.send_goal(self.trajectory, goal)

        if result.error_code.val != 1:
            raise RuntimeError("Trajectory execution failed")

    # Open or close gripper
    def move_gripper(self, position):

        goal = ParallelGripperCommand.Goal()

        goal.command.name = ["panda_finger_joint1"]
        goal.command.position = [position]

        result = self.send_goal(self.gripper, goal)

        print(f"Requested position: {position}")
        print(f"Actual position: {result.state.position}")
        print(f"Reached goal: {result.reached_goal}")
        print(f"Stalled: {result.stalled}")

        time.sleep(2.0)
    # Send planning scene changes
    def update_scene(self, scene):

        scene.is_diff = True
        scene.robot_state.is_diff = True

        request = ApplyPlanningScene.Request()
        request.scene = scene

        result = self.call_service(self.apply_scene, request)

        if not result.success:
            raise RuntimeError("Planning scene update failed")

    # Create a collision box
    def make_box(self, name, size, x, y, z):

        obj = CollisionObject()

        obj.header.frame_id = "world"
        obj.id = name

        obj.pose.orientation.w = 1.0

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = size

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.w = 1.0

        obj.primitives.append(box)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD

        return obj

    # Register physical objects with MoveIt
    def setup_scene(self):

        table = self.make_box(
            "table", [1.0, 0.8, 0.05],
            0.25, 0.0, 0.725
        )

        cube = self.make_box(
            "cube", [0.04, 0.04, 0.04],
            0.45, 0.15, 0.77
        )

        scene = PlanningScene()
        scene.world.collision_objects = [table, cube]

        self.update_scene(scene)

        # Allow intentional contact during grasping
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )

        response = self.call_service(self.get_scene, request)
        matrix = response.scene.allowed_collision_matrix

        def allow_contact(a, b):

            for name in (a, b):
                if name not in matrix.entry_names:
                    matrix.entry_names.append(name)

                    for row in matrix.entry_values:
                        row.enabled.append(False)

                    row = AllowedCollisionEntry()
                    row.enabled = [False] * len(matrix.entry_names)
                    matrix.entry_values.append(row)

            i = matrix.entry_names.index(a)
            j = matrix.entry_names.index(b)

            matrix.entry_values[i].enabled[j] = True
            matrix.entry_values[j].enabled[i] = True

        allow_contact("table", "panda_link0")
        allow_contact("cube", "panda_leftfinger")
        allow_contact("cube", "panda_rightfinger")
        allow_contact("cube", "table")

        scene = PlanningScene()
        scene.allowed_collision_matrix = matrix

        self.update_scene(scene)

    # Tell MoveIt that the cube is held or released
    def attach_cube(self, attach=True):

        obj = AttachedCollisionObject()

        obj.link_name = "panda_hand"
        obj.object.id = "cube"

        obj.touch_links = [
            "panda_hand",
            "panda_leftfinger",
            "panda_rightfinger"
        ]

        if attach:
            obj.object.operation = CollisionObject.ADD
        else:
            obj.object.operation = CollisionObject.REMOVE

        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(obj)

        self.update_scene(scene)

    # Complete pick-and-place task
    def pick_and_place(self):

        pick_x, pick_y = 0.45, 0.15
        place_x, place_y = 0.45, -0.20

        approach_z = 1.00
        grasp_z = 0.868
        release_z = 0.874

        self.setup_scene()

        print("Opening gripper")
        self.move_gripper(0.04)

        print("Approaching cube")
        self.move_to_pose(pick_x, pick_y, approach_z)

        print("Descending")
        self.move_cartesian(pick_x, pick_y, grasp_z)

        print("Grasping cube")
        self.move_gripper(0.0)


        input("Inspect the grasp. Press Enter to continue.")


        self.attach_cube(True)

        print("Lifting cube")
        self.move_cartesian(pick_x, pick_y, approach_z)

        confirmation = input(
            "Is the cube physically held above the table? [y/n]: "
        )

        if confirmation.strip().lower() != "y":
            raise RuntimeError("Grasp not confirmed")

        print("Moving to destination")
        self.move_to_pose(place_x, place_y, approach_z)

        print("Lowering cube")
        self.move_cartesian(place_x, place_y, release_z)

        print("Releasing cube")
        self.move_gripper(0.04)
        self.attach_cube(False)

        print("Retreating")
        self.move_cartesian(place_x, place_y, approach_z)

        print("Pick and place completed. Verify cube position.")


def main():

    rclpy.init()

    node = PickPlace()

    try:
        node.pick_and_place()

    except (RuntimeError, KeyboardInterrupt) as error:
        print(error)

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()