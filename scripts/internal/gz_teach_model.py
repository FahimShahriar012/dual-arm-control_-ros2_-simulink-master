#!/usr/bin/env python3
"""Build the isolated Gazebo manual-teaching scene from the CAD-derived URDFs."""
import math
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ARM = [f"{side}_j{i}" for side in ("left", "right") for i in range(1, 7)]
FINGERS = [f"{side}_finger_{i}_slide" for side in ("left", "right") for i in (1, 2)]
TABLE_HEIGHT = 0.757
WHEEL_X = -0.55
WHEEL_HEIGHT = 1.010
VALVE_BENCH_HEIGHT = 0.930
BASE_Z = 0.734  # Cabinet top 0.757 m minus the URDF foot offset 0.023 m.

def read_urdf(source, meshes):
    robot = ET.fromstring(source)
    for mesh in robot.iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith("../meshes/"):
            path = meshes / filename.removeprefix("../meshes/")
            if not path.is_file():
                raise FileNotFoundError(path)
            mesh.set("filename", str(path))
    return robot

def add_control(robot, output):
    # Separate simulated hardware so finger PID never changes the arm position interface.
    for system, names in (("TeachSystem", ARM), ("TeachGripper", FINGERS)):
        control = ET.SubElement(robot, "ros2_control", name=system, type="system")
        hardware = ET.SubElement(control, "hardware")
        ET.SubElement(hardware, "plugin").text = "gazebo_ros2_control/GazeboSystem"
        for name in names:
            joint = ET.SubElement(control, "joint", name=name)
            finger = system == "TeachGripper"
            ET.SubElement(joint, "command_interface", name="position_pid" if finger else "position")
            if finger:
                # Apply force through the physics engine so a contact can oppose closing.
                for key, value in (("pos_kp", "1500"), ("pos_ki", "0"), ("pos_kd", "8")):
                    ET.SubElement(joint, "param", name=key).text = value
            state = ET.SubElement(joint, "state_interface", name="position")
            ET.SubElement(state, "param", name="initial_value").text = "0.0"
            ET.SubElement(joint, "state_interface", name="velocity")
    plugin = ET.SubElement(ET.SubElement(robot, "gazebo"), "plugin",
                           name="gazebo_ros2_control", filename="libgazebo_ros2_control.so")
    ET.SubElement(plugin, "parameters").text = str(output / "controllers.yaml")
    ET.SubElement(plugin, "position_proportional_gain").text = "28.0"

def convert_and_anchor(robot, directory, name, anchor, contact_sensors=False):
    urdf = directory / f"{name}.urdf"
    ET.ElementTree(robot).write(urdf, encoding="utf-8", xml_declaration=True)
    converted = subprocess.check_output(["gz", "sdf", "-p", str(urdf)], text=True)
    sdf = ET.fromstring(converted)
    model = sdf.find("model")
    if model is None or model.find(f"link[@name='{anchor}']") is None:
        raise ValueError(f"{name}: missing anchor link {anchor}")
    if name == "tbd6" and contact_sensors:
        for joint in FINGERS:
            link = model.find(f"link[@name='{joint.removesuffix('_slide')}']")
            for i, collision in enumerate(link.findall("collision")):
                topic = f"{joint}_{i}"
                sensor = ET.SubElement(link, "sensor", name=topic, type="contact")
                ET.SubElement(sensor, "always_on").text = "true"
                ET.SubElement(sensor, "update_rate").text = "100"
                contact = ET.SubElement(sensor, "contact")
                ET.SubElement(contact, "collision").text = collision.get("name")
                plugin = ET.SubElement(sensor, "plugin", name=topic, filename="libgazebo_ros_bumper.so")
                ET.SubElement(ET.SubElement(plugin, "ros"), "remapping").text = (
                    f"bumper_states:=/teach/gripper_contact/{topic}")
    # Tie only the support to Gazebo world. The arm and handwheel joints remain articulated.
    joint = ET.SubElement(model, "joint", name=f"{name}_ground_anchor", type="fixed")
    ET.SubElement(joint, "parent").text = "world"
    ET.SubElement(joint, "child").text = anchor
    for uri in sdf.iter("uri"):
        if uri.text and uri.text.startswith("/"):
            uri.text = Path(uri.text).as_uri()
    ET.ElementTree(sdf).write(directory / f"{name}.sdf", encoding="utf-8")
    return model

def write_cabinet(output):
    """Build a mobile cabinet from the manual and the existing footprint envelope."""
    sdf = ET.Element("sdf", version="1.6")
    cabinet = ET.SubElement(sdf, "model", name="table")
    ET.SubElement(cabinet, "static").text = "true"
    ET.SubElement(cabinet, "pose").text = "0.16 0 0 0 0 0"
    link = ET.SubElement(cabinet, "link", name="cabinet")
    frame = "0.33 0.36 0.41 1"
    panels = "0.18 0.21 0.25 1"
    trim = "0.54 0.57 0.62 1"
    rubber = "0.08 0.09 0.105 1"

    def component(name, xyz, kind, size, color, rotation=(0, 0, 0), collision=True):
        for tag in ("collision", "visual") if collision else ("visual",):
            node = ET.SubElement(link, tag, name=name)
            ET.SubElement(node, "pose").text = " ".join(map(str, (*xyz, *rotation)))
            geometry = ET.SubElement(ET.SubElement(node, "geometry"), kind)
            if kind == "box":
                ET.SubElement(geometry, "size").text = " ".join(map(str, size))
            else:
                ET.SubElement(geometry, "radius").text = str(size[0])
                ET.SubElement(geometry, "length").text = str(size[1])
            if tag == "visual":
                material = ET.SubElement(node, "material")
                ET.SubElement(material, "ambient").text = color
                ET.SubElement(material, "diffuse").text = color

    def box(name, xyz, size, color, collision=True):
        component(name, xyz, "box", size, color, collision=collision)

    box("surface", (0, 0, TABLE_HEIGHT - .025), (.70, 1.20, .05), trim)
    box("lower_deck", (0, 0, .152), (.66, 1.16, .042), frame)
    for i, x in enumerate((-.315, .315), 1):
        for j, y in enumerate((-.56, .56), 1):
            key = f"{i}_{j}"
            box(f"post_{key}", (x, y, .43), (.044, .044, .556), frame)
            box(f"caster_mount_{key}", (x, y, .114), (.076, .078, .072), trim)
            component(f"caster_tire_{key}", (x, y, .053), "cylinder", (.053, .042),
                      rubber, (math.pi / 2, 0, 0))
            component(f"caster_hub_{key}", (x, y, .053), "cylinder", (.024, .047),
                      trim, (math.pi / 2, 0, 0), collision=False)
    for i, y in enumerate((-.583, .583), 1):
        box(f"side_panel_{i}", (0, y, .431), (.594, .022, .510), panels)
        for slat in range(6):
            box(f"vent_{i}_{slat}", (.14, y * 1.022, .29 + slat * .016),
                (.13, .005, .006), rubber, False)
    box("back_panel", (.327, 0, .431), (.018, 1.11, .510), panels)
    for i, y in enumerate((-.279, .279), 1):
        box(f"front_door_{i}", (-.328, y, .435), (.025, .535, .502), panels)
        box(f"door_handle_{i}", (-.351, .06 if y > 0 else -.06, .50),
            (.023, .025, .14), trim)
    ET.ElementTree(sdf).write(output / "table.sdf", encoding="utf-8")


def fit_valve_stand(stand, output, height_shift):
    """Retain the CAD stand, keeping its feet down and moving the upper assembly."""
    nominal_bench = VALVE_BENCH_HEIGHT - height_shift

    def height(value):
        if value > nominal_bench:
            return value + height_shift
        return value * VALVE_BENCH_HEIGHT / nominal_bench

    visual = stand.find("visual/geometry/mesh")
    scale = list(map(float, visual.get("scale").split()))
    source = Path(visual.get("filename")).read_bytes()
    count, = struct.unpack_from("<I", source, 80)
    if len(source) != 84 + 50 * count:
        raise ValueError("Expected a binary STL for the CAD valve stand")
    mesh = bytearray(source)
    for index in range(count):
        offset = 84 + index * 50
        corners = []
        for vertex in range(3):
            x, y, z = struct.unpack_from("<3f", source, offset + 12 + 12 * vertex)
            z = height(z * scale[2]) / scale[2]
            corners.append((x, y, z))
            struct.pack_into("<3f", mesh, offset + 12 + 12 * vertex, x, y, z)
        u = [b - a for a, b in zip(corners[0], corners[1])]
        v = [b - a for a, b in zip(corners[0], corners[2])]
        n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2],
             u[0] * v[1] - u[1] * v[0]]
        length = math.hypot(*n)
        if length:
            struct.pack_into("<3f", mesh, offset, *(axis / length for axis in n))
    out = output / "valve_stand_teach.stl"
    out.write_bytes(mesh)
    visual.set("filename", str(out))

    # Transform each original collision envelope by its vertical edges.
    for component in stand.findall("collision"):
        origin = component.find("origin")
        box = component.find("geometry/box")
        if box is None or any(float(n) for n in origin.get("rpy", "0 0 0").split()):
            raise ValueError("Expected axis-aligned boxes in the CAD stand collision model")
        x, y, z = map(float, origin.get("xyz").split())
        dx, dy, dz = map(float, box.get("size").split())
        low, high = height(z - dz / 2), height(z + dz / 2)
        origin.set("xyz", f"{x} {y} {(low + high) / 2:.9f}")
        box.set("size", f"{dx} {dy} {high - low:.9f}")


def main(root, output, moveit=False):
    package = root / "models"
    urdf_dir = package / "urdf"
    arm_xml = subprocess.check_output(["xacro", "tbd6.urdf.xacro"], cwd=urdf_dir)
    arm = read_urdf(arm_xml, package / "meshes")
    valve = read_urdf((urdf_dir / "valve_low.urdf").read_bytes(), package / "meshes")
    config = {"controller_manager": {"ros__parameters": {"update_rate": 100,
              "joint_state_broadcaster": {"type": "joint_state_broadcaster/JointStateBroadcaster"}}}}
    controllers = {"gripper_controller": FINGERS}
    if moveit:
        controllers.update(left_teach_controller=ARM[:6], right_teach_controller=ARM[6:])
    else:
        controllers["arm_teach_controller"] = ARM
    for key, names in controllers.items():
        # moveit 模式下全部用 JointTrajectoryController，夹爪才能由 RViz/MoveIt 控制
        trajectory = moveit
        config["controller_manager"]["ros__parameters"][key] = {
            "type": ("joint_trajectory_controller/JointTrajectoryController" if trajectory else
                     "position_controllers/JointGroupPositionController")}
        params = {"joints": names}
        if trajectory:
            params.update(command_interfaces=["position"], state_interfaces=["position", "velocity"])
            if key == "gripper_controller":
                # 左右夹爪共用一个控制器，但规划组通常只含单侧 2 个关节，
                # 必须允许部分关节目标，否则 JTC 会拒绝整条轨迹。
                params.update(allow_partial_joints_goal=True)
        config[key] = {"ros__parameters": params}
    (output / "controllers.yaml").write_text(yaml.safe_dump(config), encoding="utf-8")
    add_control(arm, output)
    for name in ARM:
        arm.find(f"joint[@name='{name}']/dynamics").set("damping", "0.5")
    convert_and_anchor(arm, output, "tbd6", "base_link", contact_sensors=moveit)
    # Align the wheel center on the robot's -X axis; its local -Y face then points toward +X.
    def origin(name, field):
        return tuple(map(float, valve.find(f"joint[@name='{name}']/origin").get(field).split()))
    body = origin("valve_mount", "xyz")
    stem = origin("stem_mount", "xyz")
    wheel = origin("wheel_rotation", "xyz")
    roll, pitch, yaw = origin("stem_mount", "rpy")
    if pitch != 0 or yaw != 0 or not math.isclose(roll, math.pi / 2, abs_tol=1e-6):
        raise ValueError("The valve stem axis must point along local -Y")
    wheel_y = body[1] + stem[1] + wheel[1] * math.cos(roll) - wheel[2] * math.sin(roll)
    wheel_z = body[2] + stem[2] + wheel[1] * math.sin(roll) + wheel[2] * math.cos(roll)
    if not math.isclose(body[0] + stem[0] + wheel[0], 0.0, abs_tol=1e-6):
        raise ValueError("Handwheel center is off the valve model centerline")
    mount = valve.find("joint[@name='valve_mount']/origin")
    mount.set("xyz", f"{body[0]} {body[1]} {body[2] + WHEEL_HEIGHT - wheel_z:.9f}")
    stand = valve.find("link[@name='valve_stand']")
    fit_valve_stand(stand, output, WHEEL_HEIGHT - wheel_z)
    convert_and_anchor(valve, output, "valve", "valve_stand")
    print(f"VALVE_X={WHEEL_X + wheel_y:.8f}\nWHEEL_Z={WHEEL_HEIGHT:.8f}\nBASE_Z={BASE_Z:.8f}")
    write_cabinet(output)
    world = ET.parse("/opt/ros/humble/share/gazebo_ros/worlds/empty.world")
    scene = world.getroot().find("world")
    if moveit:
        state = ET.SubElement(scene, "plugin", name="teach_gazebo_state",
                              filename="libgazebo_ros_state.so")
        ET.SubElement(ET.SubElement(state, "ros"), "namespace").text = "/gazebo"
        ET.SubElement(state, "update_rate").text = "25.0"
    camera = ET.SubElement(ET.SubElement(scene, "gui"), "camera", name="teaching_view")
    ET.SubElement(camera, "pose").text = "1.35 -2.4 1.95 0 0.34 2.17"
    world.write(output / "teaching.world", encoding="utf-8", xml_declaration=True)
    for mesh in arm.iter("mesh"):
        filename = mesh.get("filename", "")
        if filename.startswith("/"):
            mesh.set("filename", Path(filename).as_uri())
    ET.ElementTree(arm).write(output / "tbd6_display.urdf", encoding="utf-8")

if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), "--moveit" in sys.argv[3:])