"""Optional gz_x500 skid contact instrumentation for Linux SITL."""
import csv
from contextlib import contextmanager
from copy import deepcopy
import os
from pathlib import Path
import shutil
import subprocess
import threading
import xml.etree.ElementTree as ET


@contextmanager
def logging_topics():
    """Use instance 0 at source rate. Do not replace an operator's topic list."""
    topics = """vehicle_attitude vehicle_attitude_setpoint vehicle_attitude_groundtruth
    vehicle_local_position vehicle_local_position_groundtruth vehicle_local_position_setpoint
    vehicle_angular_velocity vehicle_angular_velocity_groundtruth vehicle_rates_setpoint
    vehicle_acceleration vehicle_command vehicle_command_ack vehicle_status vehicle_land_detected
    vehicle_control_mode trajectory_setpoint actuator_motors vehicle_torque_setpoint
    vehicle_thrust_setpoint rate_ctrl_status debug_array control_allocator_status
    vehicle_global_position home_position vehicle_imu vehicle_imu_status vehicle_odometry
    vehicle_constraints sensor_gyro sensor_accel manual_control_setpoint input_rc"""
    data = "".join(f"{topic} 0 0\n" for topic in topics.split()).encode()
    path = Path("build/px4_sitl_default/etc/logging/logger_topics.txt")
    path.parent.mkdir(exist_ok=True)
    if path.exists():
        if path.read_bytes() != data:
            raise FileExistsError(f"Conflicting PX4 topic list at {path}")
        yield
        return
    with path.open("xb") as stream:
        stream.write(data)
    try:
        yield
    finally:
        if path.is_file() and path.read_bytes() == data:
            path.unlink()


def model(src, dest, gear):
    """Shadow only x500_base for this Gazebo partition. Leave the PX4 model intact."""
    if gear not in ("rails", "pads", "toe", "heel", "left", "right"):
        raise ValueError("Expected rails, pads, toe, heel, left or right")
    base = dest / "x500_base"
    base.mkdir(parents=True)
    shutil.copy2(src / "model.config", base / "model.config")
    for name in ("meshes", "materials"):
        (base / name).symlink_to(src / name, target_is_directory=True)
    sdf = ET.parse(src / "model.sdf")
    link = sdf.find("./model/link[@name='base_link']")
    contacts = []
    for i in (3, 4):
        rail = link.find(f"collision[@name='base_link_collision_{i}']")
        if rail.findtext("geometry/box/size").split() != ["0.25", "0.015", "0.015"]:
            raise ValueError("Unexpected X500 skid geometry")
        if gear != "pads":
            if gear in ("toe", "heel"):
                # ±2 mm end-to-end over 250 mm. A diagnostic perturbation only.
                pose = rail.find("pose")
                fields = pose.text.split()
                fields[4] = "0.008" if gear == "toe" else "-0.008"
                pose.text = " ".join(fields)
            elif gear in ("left", "right"):
                # Body FLU: positive Y is the left skid. Keep mean height unchanged.
                pose = rail.find("pose")
                fields = pose.text.split()
                lower = (float(fields[1]) > 0) == (gear == "left")
                fields[2] = str(float(fields[2]) + (-.001 if lower else .001))
                pose.text = " ".join(fields)
            contacts.append(rail)
        else:
            # Same support plane, lateral spacing and fore/aft moment arms.
            link.remove(rail)
            for label, x in (("front", .125), ("rear", -.125)):
                pad = deepcopy(rail)
                pad.set("name", rail.get("name") + "_" + label)
                pose = pad.find("pose")
                pose.text = str(x) + " " + " ".join(pose.text.split()[1:])
                geometry = pad.find("geometry")
                geometry.clear()
                ET.SubElement(ET.SubElement(geometry, "sphere"), "radius").text = "0.0075"
                link.append(pad)
                contacts.append(pad)
    for part in contacts:
        name = part.get("name")
        sensor = ET.SubElement(link, "sensor", type="contact", name="touch_" + name)
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = name
    sdf.write(base / "model.sdf", encoding="utf-8", xml_declaration=True)
    return [part.get("name") for part in contacts]


def prepare():
    if os.environ.get("PX4_SIM_SPEED_FACTOR") or os.environ.get("PX4_GZ_WORLD", "default") != "default":
        raise ValueError("Contact runs require the default world and no PX4_SIM_SPEED_FACTOR")
    folder = Path(os.environ["LOOPSYM_CONTACT_DIR"]).resolve()
    names = model(Path("Tools/simulation/gz/models/x500_base").resolve(), folder / "models",
                  os.environ.get("LOOPSYM_GEAR", "rails"))
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(filter(None, (
        str(folder / "models"), os.environ.get("GZ_SIM_RESOURCE_PATH"))))
    return folder, names


def start_server(folder):
    # Change only wall pacing in an isolated world. Keep gravity and the 4 ms step.
    gz = Path("Tools/simulation/gz").resolve()
    build = Path("build/px4_sitl_default").resolve()
    world = folder / "default.sdf"
    sdf = ET.parse(gz / "worlds/default.sdf")
    sdf.find("./world/physics/real_time_factor").text = "4.0"
    sdf.write(world, encoding="utf-8", xml_declaration=True)
    os.environ.update(PX4_GZ_STANDALONE="1", PX4_GZ_MODELS=str(gz / "models"),
                      GZ_SIM_RESOURCE_PATH=os.environ["GZ_SIM_RESOURCE_PATH"] + ":" + str(gz / "models"),
                      GZ_SIM_SYSTEM_PLUGIN_PATH=str(build / "src/modules/simulation/gz_plugins"),
                      GZ_SIM_SERVER_CONFIG_PATH=str(Path("src/modules/simulation/gz_bridge/server.config").resolve()))
    subprocess.Popen(["gz", "sim", "-r", "-s", str(world)])


class Recorder:
    def __init__(self, folder, names):
        from gz.transport13 import Node
        from gz.msgs10.contacts_pb2 import Contacts
        self.lock = threading.Lock()
        self.file = (folder / "contact.csv").open("x", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["time_us", "part", "body1", "body2", "x", "y", "z", "depth", "fx", "fy", "fz"])
        self.node = Node()
        self.topics = []
        self.first = folder / "contact.txt"
        for name in names:
            topic = f"/world/default/model/x500_0/link/base_link/sensor/touch_{name}/contact"
            self.node.subscribe(Contacts, topic, lambda msg, n=name: self.record(msg, n))
            self.topics.append(topic)

    def record(self, msg, name):
        with self.lock:
            if not self.file.closed:
                self.write(msg, name)

    def write(self, msg, name):
        stamp = msg.header.stamp
        t = stamp.sec * 10**6 + stamp.nsec // 1000
        for c in msg.contact:
            if not self.first.exists():
                self.first.write_text(str(msg))
            for i, point in enumerate(c.position):
                forces = ("", "", "")
                if i < len(c.wrench):
                    f = c.wrench[i].body_1_wrench.force
                    forces = (f.x, f.y, f.z)
                self.writer.writerow([t, name, c.collision1.name, c.collision2.name,
                                      point.x, point.y, point.z, c.depth[i] if i < len(c.depth) else "", *forces])

    def close(self):
        for topic in self.topics:
            self.node.unsubscribe(topic)
        del self.node
        with self.lock:
            self.file.close()
