#!/usr/bin/env python3
"""
Inspect Romi URDF alignment in PyBullet.

Loads romi_meshes.urdf as a fixed visual model and overlays axes, wheel
axles, caster balls, and bounding boxes so the chassis, control board,
wheels, and casters can be checked against the robot frame.

Usage:
    # From pybullet_simulation directory:
    python inspect_alignment.py

    # Optional URDF path:
    python inspect_alignment.py --urdf romi_meshes.urdf

Controls:
    1  Isometric view
    2  Top view
    3  Front view
    4  Left view
    5  Right view
    6  Bottom view
    O  Toggle alignment overlays
    R  Reload URDF after editing origins
    ESC  Exit
"""

import argparse
import math
import os
import struct
import sys
import time

import numpy as np
import pybullet as p
import pybullet_data


ESC_KEY = getattr(p, "B3G_ESCAPE", 27)
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.join(SCRIPT_DIR, "romi_meshes.urdf")
_STL_AABB_CACHE = {}

# Spawn so the wheel bottoms sit on the ground plane.
BASE_POSITION = [0.0, 0.0, 0.0]


def parse_args():
    parser = argparse.ArgumentParser(description="Inspect Romi URDF mesh alignment")
    parser.add_argument(
        "--urdf",
        default=DEFAULT_URDF,
        help="Path to the URDF file (default: romi_meshes.urdf next to this script)",
    )
    parser.add_argument(
        "--direct",
        action="store_true",
        help="Load without the GUI and print the alignment report",
    )
    return parser.parse_args()


def link_index_by_name(robot_id, link_name):
    if link_name == "base_link":
        return -1
    for i in range(p.getNumJoints(robot_id)):
        info = p.getJointInfo(robot_id, i)
        if info[12].decode("utf-8") == link_name:
            return i
    raise KeyError(f"Link not found: {link_name}")


def link_world_pose(robot_id, link_index):
    if link_index < 0:
        # PyBullet reports the base inertial frame. Convert back to the URDF link frame.
        inertial_pos, inertial_orn = p.getBasePositionAndOrientation(robot_id)
        local_inertial_pos, local_inertial_orn = p.getDynamicsInfo(robot_id, -1)[3:5]
        inv_pos, inv_orn = p.invertTransform(local_inertial_pos, local_inertial_orn)
        return p.multiplyTransforms(inertial_pos, inertial_orn, inv_pos, inv_orn)
    state = p.getLinkState(robot_id, link_index, computeForwardKinematics=True)
    return state[4], state[5]


def resolve_mesh_path(mesh_path, urdf_path):
    if os.path.isabs(mesh_path) and os.path.exists(mesh_path):
        return mesh_path
    relative_to_urdf = os.path.join(os.path.dirname(os.path.abspath(urdf_path)), mesh_path)
    if os.path.exists(relative_to_urdf):
        return relative_to_urdf
    if os.path.exists(mesh_path):
        return os.path.abspath(mesh_path)
    raise FileNotFoundError(f"Mesh not found: {mesh_path}")


def draw_axes(origin, orientation, length=0.06, line_width=2):
    rot = p.getMatrixFromQuaternion(orientation)
    axes = (
        ([rot[0], rot[3], rot[6]], [1.0, 0.0, 0.0]),  # X red
        ([rot[1], rot[4], rot[7]], [0.0, 1.0, 0.0]),  # Y green
        ([rot[2], rot[5], rot[8]], [0.0, 0.0, 1.0]),  # Z blue
    )
    ids = []
    for direction, color in axes:
        end = [
            origin[0] + length * direction[0],
            origin[1] + length * direction[1],
            origin[2] + length * direction[2],
        ]
        ids.append(
            p.addUserDebugLine(origin, end, lineColorRGB=color, lineWidth=line_width)
        )
    return ids


def draw_aabb(aabb, color, line_width=1):
    mn, mx = aabb
    corners = [
        [mn[0], mn[1], mn[2]],
        [mx[0], mn[1], mn[2]],
        [mx[0], mx[1], mn[2]],
        [mn[0], mx[1], mn[2]],
        [mn[0], mn[1], mx[2]],
        [mx[0], mn[1], mx[2]],
        [mx[0], mx[1], mx[2]],
        [mn[0], mx[1], mx[2]],
    ]
    edges = (
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    )
    ids = []
    for i, j in edges:
        ids.append(
            p.addUserDebugLine(
                corners[i],
                corners[j],
                lineColorRGB=color,
                lineWidth=line_width,
            )
        )
    return ids


def draw_cross(center, size, color, line_width=2):
    ids = []
    for axis in range(3):
        a = list(center)
        b = list(center)
        a[axis] -= size
        b[axis] += size
        ids.append(p.addUserDebugLine(a, b, lineColorRGB=color, lineWidth=line_width))
    return ids


def draw_circle(center, radius, color, segments=36, line_width=2):
    ids = []
    for i in range(segments):
        a0 = 2.0 * math.pi * i / segments
        a1 = 2.0 * math.pi * (i + 1) / segments
        p0 = [
            center[0] + radius * math.cos(a0),
            center[1] + radius * math.sin(a0),
            center[2],
        ]
        p1 = [
            center[0] + radius * math.cos(a1),
            center[1] + radius * math.sin(a1),
            center[2],
        ]
        ids.append(p.addUserDebugLine(p0, p1, lineColorRGB=color, lineWidth=line_width))
    return ids


def format_vec(values, digits=4):
    return "(" + ", ".join(f"{v:.{digits}f}" for v in values) + ")"


def stl_local_aabb(path, scale):
    cache_key = (path, tuple(scale))
    if cache_key in _STL_AABB_CACHE:
        return _STL_AABB_CACHE[cache_key]

    with open(path, "rb") as handle:
        handle.read(80)
        data = handle.read()
    triangle_count = struct.unpack_from("<I", data, 0)[0]
    triangle_dtype = np.dtype(
        [
            ("normal", "<f4", (3,)),
            ("vertices", "<f4", (3, 3)),
            ("attr", "<u2"),
        ]
    )
    triangles = np.frombuffer(data, dtype=triangle_dtype, count=triangle_count, offset=4)
    vertices = triangles["vertices"].reshape(-1, 3) * np.array(scale, dtype=float)
    mins = vertices.min(axis=0)
    maxs = vertices.max(axis=0)
    _STL_AABB_CACHE[cache_key] = (mins, maxs)
    return mins, maxs


def transform_aabb(mins, maxs, position, orientation):
    corners = []
    for x in (mins[0], maxs[0]):
        for y in (mins[1], maxs[1]):
            for z in (mins[2], maxs[2]):
                corners.append([x, y, z])
    world = []
    for corner in corners:
        point, _ = p.multiplyTransforms(position, orientation, corner, [0, 0, 0, 1])
        world.append(point)
    world = np.array(world)
    return world.min(axis=0), world.max(axis=0)


def visual_aabb_for_link(robot_id, link_index, urdf_path):
    link_pos, link_orn = link_world_pose(robot_id, link_index)
    mins = np.array([np.inf, np.inf, np.inf], dtype=float)
    maxs = np.array([-np.inf, -np.inf, -np.inf], dtype=float)
    found = False

    for visual in p.getVisualShapeData(robot_id):
        if visual[1] != link_index:
            continue
        geom_type = visual[2]
        dims = visual[3]
        mesh_path = visual[4].decode("utf-8")
        local_pos = visual[5]
        local_orn = visual[6]

        if geom_type == p.GEOM_MESH:
            local_min, local_max = stl_local_aabb(resolve_mesh_path(mesh_path, urdf_path), dims)
        elif geom_type == p.GEOM_BOX:
            half = np.array(dims, dtype=float) * 0.5
            local_min, local_max = -half, half
        elif geom_type == p.GEOM_SPHERE:
            radius = float(dims[0])
            local_min = np.array([-radius, -radius, -radius])
            local_max = np.array([radius, radius, radius])
        elif geom_type == p.GEOM_CYLINDER:
            radius = float(dims[0])
            half_length = float(dims[1]) * 0.5
            local_min = np.array([-radius, -radius, -half_length])
            local_max = np.array([radius, radius, half_length])
        else:
            continue

        vis_pos, vis_orn = p.multiplyTransforms(link_pos, link_orn, local_pos, local_orn)
        world_min, world_max = transform_aabb(local_min, local_max, vis_pos, vis_orn)
        mins = np.minimum(mins, world_min)
        maxs = np.maximum(maxs, world_max)
        found = True

    if not found:
        raise RuntimeError(f"No visual shape found for link index {link_index}")
    return mins, maxs


def print_alignment_report(robot_id, urdf_path):
    base_pos, base_orn = link_world_pose(robot_id, -1)
    left_idx = link_index_by_name(robot_id, "left_wheel")
    right_idx = link_index_by_name(robot_id, "right_wheel")
    board_idx = link_index_by_name(robot_id, "imu_link")
    front_caster_idx = link_index_by_name(robot_id, "front_caster_ball")
    rear_caster_idx = link_index_by_name(robot_id, "rear_caster_ball")

    left_pos, _ = link_world_pose(robot_id, left_idx)
    right_pos, _ = link_world_pose(robot_id, right_idx)
    board_pos, board_orn = link_world_pose(robot_id, board_idx)
    front_caster_pos, _ = link_world_pose(robot_id, front_caster_idx)
    rear_caster_pos, _ = link_world_pose(robot_id, rear_caster_idx)

    chassis_aabb = visual_aabb_for_link(robot_id, -1, urdf_path)
    left_aabb = visual_aabb_for_link(robot_id, left_idx, urdf_path)
    right_aabb = visual_aabb_for_link(robot_id, right_idx, urdf_path)
    board_aabb = visual_aabb_for_link(robot_id, board_idx, urdf_path)
    front_caster_aabb = visual_aabb_for_link(robot_id, front_caster_idx, urdf_path)
    rear_caster_aabb = visual_aabb_for_link(robot_id, rear_caster_idx, urdf_path)

    wheel_span = right_pos[1] - left_pos[1]
    axle_mid = [
        0.5 * (left_pos[0] + right_pos[0]),
        0.5 * (left_pos[1] + right_pos[1]),
        0.5 * (left_pos[2] + right_pos[2]),
    ]
    chassis_center = [
        0.5 * (chassis_aabb[0][i] + chassis_aabb[1][i]) for i in range(3)
    ]
    board_center = [
        0.5 * (board_aabb[0][i] + board_aabb[1][i]) for i in range(3)
    ]

    print("\n=== URDF alignment report ===", flush=True)
    print(f"Base position:          {format_vec(base_pos)}")
    print(f"Chassis AABB min/max:   {format_vec(chassis_aabb[0])}  {format_vec(chassis_aabb[1])}")
    print(f"Chassis AABB center:    {format_vec(chassis_center)}")
    print(f"Left wheel center:      {format_vec(left_pos)}")
    print(f"Right wheel center:     {format_vec(right_pos)}")
    print(f"Wheel axle midpoint:    {format_vec(axle_mid)}")
    print(f"Wheel span (Y):         {wheel_span:.4f} m")
    print(f"Left wheel AABB:        {format_vec(left_aabb[0])}  {format_vec(left_aabb[1])}")
    print(f"Right wheel AABB:       {format_vec(right_aabb[0])}  {format_vec(right_aabb[1])}")
    print(f"Control board link:     {format_vec(board_pos)}")
    print(f"Control board AABB:     {format_vec(board_aabb[0])}  {format_vec(board_aabb[1])}")
    print(f"Control board center:   {format_vec(board_center)}")
    print(f"Board vs chassis XY:    dx={board_center[0] - chassis_center[0]:+.4f}  "
          f"dy={board_center[1] - chassis_center[1]:+.4f}")
    print(f"Axle vs chassis XY:     dx={axle_mid[0] - chassis_center[0]:+.4f}  "
          f"dy={axle_mid[1] - chassis_center[1]:+.4f}")
    print(f"Front caster center:    {format_vec(front_caster_pos)}")
    print(f"Rear caster center:     {format_vec(rear_caster_pos)}")
    print(f"Front caster AABB:      {format_vec(front_caster_aabb[0])}  {format_vec(front_caster_aabb[1])}")
    print(f"Rear caster AABB:       {format_vec(rear_caster_aabb[0])}  {format_vec(rear_caster_aabb[1])}")
    print(f"Front caster bottom Z:  {front_caster_aabb[0][2]:.4f} m")
    print(f"Rear caster bottom Z:   {rear_caster_aabb[0][2]:.4f} m")
    print(f"Left wheel bottom Z:    {left_aabb[0][2]:.4f} m")
    print(f"Right wheel bottom Z:   {right_aabb[0][2]:.4f} m")
    print(f"Chassis bottom Z:       {chassis_aabb[0][2]:.4f} m")
    print("X red = forward, Y green = left, Z blue = up")
    print("Use view 6 for the underside when aligning caster balls.")
    print("==============================\n", flush=True)


class AlignmentInspector:
    CAMERA_VIEWS = {
        ord("1"): dict(distance=0.42, yaw=40, pitch=-30, target=[0.0, 0.0, 0.06]),
        ord("2"): dict(distance=0.38, yaw=0, pitch=-89, target=[0.0, 0.0, 0.05]),
        ord("3"): dict(distance=0.38, yaw=0, pitch=-10, target=[0.0, 0.0, 0.06]),
        ord("4"): dict(distance=0.38, yaw=90, pitch=-10, target=[0.0, 0.0, 0.06]),
        ord("5"): dict(distance=0.38, yaw=-90, pitch=-10, target=[0.0, 0.0, 0.06]),
        ord("6"): dict(
            distance=0.32,
            yaw=180,
            pitch=89,
            target=[0.0, 0.0, 0.01],
            hide_plane=True,
        ),
    }

    def __init__(self, urdf_path, use_gui=True):
        self.urdf_path = os.path.abspath(urdf_path)
        if not os.path.exists(self.urdf_path):
            print(f"ERROR: URDF file not found at {self.urdf_path}")
            sys.exit(1)

        self.use_gui = use_gui
        self.overlays_enabled = True
        self.robot_id = None
        self.plane_id = None
        self.bottom_view = False

        self.client = p.connect(p.GUI if use_gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, 0)

        if use_gui:
            p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
            self.set_camera(self.CAMERA_VIEWS[ord("1")])

        self.plane_id = p.loadURDF("plane.urdf")
        self.load_robot()

    def set_plane_visible(self, visible):
        if self.plane_id is None:
            return
        alpha = 1.0 if visible else 0.0
        p.changeVisualShape(self.plane_id, -1, rgbaColor=[0.85, 0.85, 0.85, alpha])

    def set_camera(self, view):
        self.bottom_view = bool(view.get("hide_plane", False))
        self.set_plane_visible(not self.bottom_view)
        p.resetDebugVisualizerCamera(
            cameraDistance=view["distance"],
            cameraYaw=view["yaw"],
            cameraPitch=view["pitch"],
            cameraTargetPosition=view["target"],
        )
        if self.use_gui and self.robot_id is not None:
            self.draw_overlays()

    def load_robot(self):
        if self.robot_id is not None:
            p.removeBody(self.robot_id)

        self.robot_id = p.loadURDF(
            self.urdf_path,
            basePosition=BASE_POSITION,
            baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
            useFixedBase=True,
        )
        print_alignment_report(self.robot_id, self.urdf_path)
        if self.use_gui:
            self.draw_overlays()

    def draw_overlays(self):
        p.removeAllUserDebugItems()
        text_z = -0.05 if self.bottom_view else 0.18
        help_z = -0.065 if self.bottom_view else 0.165
        if not self.overlays_enabled:
            p.addUserDebugText(
                "Overlays off  |  O: toggle  R: reload  1-6: views  ESC: exit",
                [0.0, 0.0, text_z],
                textColorRGB=[0.1, 0.1, 0.1],
                textSize=1.1,
            )
            return

        base_pos, base_orn = link_world_pose(self.robot_id, -1)
        draw_axes(base_pos, base_orn, length=0.08, line_width=3)
        p.addUserDebugText("X fwd", [base_pos[0] + 0.09, base_pos[1], base_pos[2]], [1, 0, 0])
        p.addUserDebugText("Y left", [base_pos[0], base_pos[1] + 0.09, base_pos[2]], [0, 0.6, 0])
        p.addUserDebugText("Z up", [base_pos[0], base_pos[1], base_pos[2] + 0.09], [0, 0, 1])

        left_idx = link_index_by_name(self.robot_id, "left_wheel")
        right_idx = link_index_by_name(self.robot_id, "right_wheel")
        board_idx = link_index_by_name(self.robot_id, "imu_link")
        front_caster_idx = link_index_by_name(self.robot_id, "front_caster_ball")
        rear_caster_idx = link_index_by_name(self.robot_id, "rear_caster_ball")

        left_pos, left_orn = link_world_pose(self.robot_id, left_idx)
        right_pos, right_orn = link_world_pose(self.robot_id, right_idx)
        board_pos, board_orn = link_world_pose(self.robot_id, board_idx)
        front_caster_pos, _ = link_world_pose(self.robot_id, front_caster_idx)
        rear_caster_pos, _ = link_world_pose(self.robot_id, rear_caster_idx)
        front_caster_aabb = visual_aabb_for_link(self.robot_id, front_caster_idx, self.urdf_path)
        rear_caster_aabb = visual_aabb_for_link(self.robot_id, rear_caster_idx, self.urdf_path)
        front_radius = 0.5 * (front_caster_aabb[1][0] - front_caster_aabb[0][0])
        rear_radius = 0.5 * (rear_caster_aabb[1][0] - rear_caster_aabb[0][0])
        caster_draw_z = min(front_caster_aabb[0][2], rear_caster_aabb[0][2]) + 0.0005

        p.addUserDebugLine(left_pos, right_pos, lineColorRGB=[1.0, 0.85, 0.0], lineWidth=3)
        draw_cross(left_pos, 0.012, [1.0, 0.85, 0.0])
        draw_cross(right_pos, 0.012, [1.0, 0.85, 0.0])
        draw_axes(left_pos, left_orn, length=0.03, line_width=1)
        draw_axes(right_pos, right_orn, length=0.03, line_width=1)

        draw_aabb(visual_aabb_for_link(self.robot_id, -1, self.urdf_path), [0.2, 0.2, 0.9], line_width=1)
        draw_aabb(visual_aabb_for_link(self.robot_id, board_idx, self.urdf_path), [0.2, 0.2, 0.2], line_width=2)
        draw_axes(board_pos, board_orn, length=0.035, line_width=2)
        draw_cross(board_pos, 0.01, [0.1, 0.1, 0.1])

        draw_cross(front_caster_pos, 0.012, [0.9, 0.2, 0.1])
        draw_cross(rear_caster_pos, 0.012, [0.9, 0.9, 0.9])
        draw_circle(
            [front_caster_pos[0], front_caster_pos[1], caster_draw_z],
            front_radius,
            [0.9, 0.2, 0.1],
            line_width=2,
        )
        draw_circle(
            [rear_caster_pos[0], rear_caster_pos[1], caster_draw_z],
            rear_radius,
            [0.85, 0.85, 0.85],
            line_width=2,
        )
        p.addUserDebugLine(
            front_caster_pos,
            [front_caster_pos[0], front_caster_pos[1], front_caster_aabb[0][2]],
            lineColorRGB=[0.9, 0.2, 0.1],
            lineWidth=2,
        )
        p.addUserDebugLine(
            rear_caster_pos,
            [rear_caster_pos[0], rear_caster_pos[1], rear_caster_aabb[0][2]],
            lineColorRGB=[0.85, 0.85, 0.85],
            lineWidth=2,
        )
        p.addUserDebugText(
            "front caster",
            [front_caster_pos[0], front_caster_pos[1] + 0.02, caster_draw_z],
            textColorRGB=[0.9, 0.2, 0.1],
            textSize=1.0,
        )
        p.addUserDebugText(
            "rear caster",
            [rear_caster_pos[0], rear_caster_pos[1] + 0.02, caster_draw_z],
            textColorRGB=[0.3, 0.3, 0.3],
            textSize=1.0,
        )

        p.addUserDebugText(
            "Yellow: wheel axle   Blue box: chassis AABB   Gray box: board AABB   Red/white: casters",
            [0.0, 0.0, text_z],
            textColorRGB=[0.1, 0.1, 0.1],
            textSize=1.1,
        )
        p.addUserDebugText(
            "1 iso  2 top  3 front  4 left  5 right  6 bottom  O overlays  R reload  ESC exit",
            [0.0, 0.0, help_z],
            textColorRGB=[0.1, 0.1, 0.1],
            textSize=1.0,
        )

    def handle_keys(self):
        keys = p.getKeyboardEvents()
        if ESC_KEY in keys and keys[ESC_KEY] & p.KEY_WAS_TRIGGERED:
            return False

        for key, view in self.CAMERA_VIEWS.items():
            if key in keys and keys[key] & p.KEY_WAS_TRIGGERED:
                self.set_camera(view)

        if ord("o") in keys and keys[ord("o")] & p.KEY_WAS_TRIGGERED:
            self.overlays_enabled = not self.overlays_enabled
            self.draw_overlays()

        if ord("r") in keys and keys[ord("r")] & p.KEY_WAS_TRIGGERED:
            print(f"Reloading {self.urdf_path}")
            self.load_robot()

        return True

    def run(self):
        print("Romi URDF alignment inspector")
        print(f"URDF: {self.urdf_path}")
        print("1 iso | 2 top | 3 front | 4 left | 5 right | 6 bottom | O overlays | R reload | ESC exit")

        if not self.use_gui:
            p.disconnect()
            return

        try:
            while p.isConnected():
                if not self.handle_keys():
                    break
                p.stepSimulation()
                time.sleep(1.0 / 60.0)
        finally:
            if p.isConnected():
                p.disconnect()
            print("Inspector closed.")


def main():
    args = parse_args()
    inspector = AlignmentInspector(args.urdf, use_gui=not args.direct)
    inspector.run()


if __name__ == "__main__":
    main()
