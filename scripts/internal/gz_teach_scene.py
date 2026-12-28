#!/usr/bin/env python3
"""Prepare MoveIt parameters and run the simulation-only scene/export node."""
import json
import math
import struct
import sys
import time
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET

from gz_teach_model import BASE_Z
from gravity_numpy import UrdfModel, rpy_to_R

def scene_objects(run):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import Mesh, MeshTriangle, SolidPrimitive

    def object_message(name):
        obj = CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = name
        obj.operation = CollisionObject.ADD
        return obj

    def pose(rotation, point):
        p = Pose()
        p.position = Point(x=float(point[0]), y=float(point[1]), z=float(point[2]))
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = map(
            float, Rotation.from_matrix(rotation).as_quat())
        return p

    cabinet = object_message("teach_table")
    cabinet_model = ET.parse(run / "table.sdf").getroot().find("model")
    model_pose = np.fromstring(cabinet_model.findtext("pose"), sep=" ")
    for part in cabinet_model.findall("link/collision"):
        part_pose = np.fromstring(part.findtext("pose"), sep=" ")
        center = model_pose[:3] + part_pose[:3] - [0, 0, BASE_Z]
        geom = part.find("geometry")[0]
        if geom.tag == "box":
            size = list(map(float, geom.findtext("size").split()))
            if part.get("name") == "surface":
                # Leave 2 mm for the intended base-to-cabinet support contact.
                size[2] -= .002
                center[2] -= .001
            primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)
        elif geom.tag == "cylinder":
            primitive = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                       dimensions=[float(geom.findtext(k)) for k in ("length", "radius")])
        else:
            raise ValueError(f"Unsupported cabinet collision geometry: {geom.tag}")
        cabinet.primitives.append(primitive)
        cabinet.primitive_poses.append(pose(rpy_to_R(part_pose[3:]), center))
    valve = object_message("teach_valve")
    stand = object_message("teach_valve_stand")
    wheel = object_message("teach_handwheel")
    filename = run / "valve.urdf"
    poses = UrdfModel(str(filename)).fk({}, root_link="valve_stand")
    yaw = rpy_to_R([0,0,math.pi/2])
    x = float(dict(line.split("=") for line in (run / "layout.txt").read_text().splitlines())["VALVE_X"])
    offset = np.array([x, 0, -BASE_Z])
    for link in ET.parse(filename).getroot().findall("link"):
        name = link.get("name")
        orientation, position = poses[name]
        obj = {"valve_stand": stand, "handwheel": wheel}.get(name, valve)
        for collision in link.findall("collision"):
            origin = collision.find("origin")
            xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
            rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
            p = pose(yaw @ orientation @ rpy_to_R(rpy), offset + yaw @ (position + orientation @ xyz))
            geom = collision.find("geometry")[0]
            if geom.tag == "box":
                primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float,geom.get("size").split())))
            elif geom.tag == "cylinder":
                primitive = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(geom.get(k)) for k in ("length","radius")])
            elif geom.tag == "mesh":
                raw = Path(geom.get("filename")).read_bytes()
                count, = struct.unpack_from("<I", raw, 80)
                if len(raw) != 84 + 50 * count:
                    raise ValueError("Expected a binary STL collision mesh")
                scale = list(map(float, geom.get("scale", "1 1 1").split()))
                mesh = Mesh()
                indices = {}
                for _,_,_,*coords,attr in struct.iter_unpack("<12fH",raw[84:]):
                    tri = []
                    for i in (0,3,6):
                        key = tuple(coords[i+j]*scale[j] for j in range(3))
                        if key not in indices:
                            indices[key] = len(mesh.vertices)
                            mesh.vertices.append(Point(x=key[0],y=key[1],z=key[2]))
                        tri.append(indices[key])
                    mesh.triangles.append(MeshTriangle(vertex_indices=tri))
                obj.meshes.append(mesh)
                if obj is wheel:
                    if any(xyz) or any(rpy):
                        raise ValueError("Handwheel mesh must use the Gazebo link frame")
                    obj.pose = p
                    obj.mesh_poses.append(pose(np.eye(3), np.zeros(3)))
                else:
                    obj.mesh_poses.append(p)
                continue
            else:
                raise ValueError(f"Unsupported collision geometry: {geom.tag}")
            obj.primitives.append(primitive)
            obj.primitive_poses.append(p)
    return [cabinet, stand, valve, wheel]

def serve(run, output):
    import rclpy
    from gazebo_msgs.msg import LinkStates
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, DisplayTrajectory
    from rclpy.qos import qos_profile_sensor_data
    from moveit_msgs.srv import ApplyPlanningScene
    from std_srvs.srv import Trigger
    rclpy.init(args=[])
    node = rclpy.create_node("teach_scene_export")
    client = node.create_client(ApplyPlanningScene,"/apply_planning_scene")
    if not client.wait_for_service(timeout_sec=22):
        raise RuntimeError("MoveIt planning scene service unavailable")
    diff = ApplyPlanningScene.Request()
    diff.scene.is_diff = True
    objects = scene_objects(run)
    diff.scene.world.collision_objects = objects
    result = client.call_async(diff)
    rclpy.spin_until_future_complete(node,result,timeout_sec=12)
    if not result.done() or not result.result().success:
        raise RuntimeError("MoveIt rejected the table/valve collision objects")
    wheel = objects[-1]
    wheel_pose = None
    pending = None

    def update_handwheel(msg):
        nonlocal wheel_pose, pending, pending_pose
        if "valve::handwheel" not in msg.name or (pending and not pending.done()):
            return
        if pending is not None:
            if pending.result().success:
                wheel_pose = pending_pose
            else:
                node.get_logger().warning("MoveIt rejected the handwheel pose update")
            pending = None
        actual = msg.pose[msg.name.index("valve::handwheel")]
        p = Pose(position=actual.position, orientation=actual.orientation)
        # The fixed robot base and Gazebo world have the same orientation.
        p.position.z -= BASE_Z
        if wheel_pose is not None:
            a, b = p.orientation, wheel_pose.orientation
            same_rotation = abs(a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w) > math.cos(.0025)
            delta = math.dist((p.position.x, p.position.y, p.position.z),
                              (wheel_pose.position.x, wheel_pose.position.y, wheel_pose.position.z))
            if same_rotation and delta < .0001:
                return
        move = CollisionObject(header=wheel.header, id=wheel.id, pose=p,
                               operation=CollisionObject.MOVE)
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [move]
        pending = client.call_async(request)
        pending_pose = p

    pending_pose = None
    node.create_subscription(LinkStates, "/gazebo/link_states", update_handwheel,
                             qos_profile_sensor_data)
    ready_until = time.monotonic() + 5
    while wheel_pose is None and time.monotonic() < ready_until:
        rclpy.spin_once(node, timeout_sec=.2)
    if wheel_pose is None:
        raise RuntimeError("No Gazebo handwheel pose was applied to MoveIt")
    latest = None
    def on_plan(msg):
        nonlocal latest
        if any(part.joint_trajectory.points for part in msg.trajectory):
            latest = msg
    def save(_request,response):
        if latest is None:
            response.message = "Plan in RViz before saving."
            return response
        start = latest.trajectory_start.joint_state
        segments = []
        for part in latest.trajectory:
            jt = part.joint_trajectory
            if not jt.points:
                continue
            points = [{"time_from_start_ns": p.time_from_start.sec*10**9+p.time_from_start.nanosec,
                       "positions_rad": list(p.positions), "velocities_rad_s": list(p.velocities),
                       "accelerations_rad_s2": list(p.accelerations)} for p in jt.points]
            segments.append({"joint_names": list(jt.joint_names), "points": points})
        output.mkdir(parents=True,exist_ok=True)
        path = output / f"teach-plan-{datetime.now():%Y%m%d-%H%M%S}-{time.time_ns()%10**9:09d}.json"
        try:
            with path.open("x") as file:
                json.dump({"schema_version":1, "source":"gazebo_moveit_plan",
                           "start_joint_positions_native_units":dict(zip(start.name,start.position)),
                           "segments":segments}, file, indent=2, allow_nan=False)
                file.write("\n")
        except (OSError, ValueError) as e:
            response.message = str(e)
            return response
        response.success = True
        response.message = str(path)
        return response
    node.create_subscription(DisplayTrajectory,"/display_planned_path",on_plan,10)
    node.create_service(Trigger,"/teach/save_plan",save)
    (run / "moveit-ready").touch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == "__main__":
    run, output = map(Path, sys.argv[1:])
    serve(run, output)