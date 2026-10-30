#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_model(package):
    model = ET.parse(package / "urdf/amphibious_flight.sdf").getroot().find("model")
    require(model is not None and model.get("name") == "amphibious_flight", "Unexpected model name")
    links = model.findall("link")
    names = [link.get("name") for link in links]
    require(len(names) == len(set(names)), "Duplicate link names")
    require("base_link" in names and len(links) == 6, "Expected base, four rotors, and FCU IMU")
    total_mass = 0.0
    for link in links:
        mass = float(link.findtext("inertial/mass"))
        require(math.isfinite(mass) and mass > 0, "Invalid mass")
        total_mass += mass
        inertia = link.find("inertial/inertia")
        diagonal_x, diagonal_y, diagonal_z, cross_xy, cross_xz, cross_yz = [
            float(inertia.findtext(name)) for name in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
        determinant = (diagonal_x * diagonal_y * diagonal_z + 2 * cross_xy * cross_xz * cross_yz
                       - diagonal_x * cross_yz ** 2 - diagonal_y * cross_xz ** 2 - diagonal_z * cross_xy ** 2)
        require(all(math.isfinite(value) for value in (diagonal_x, diagonal_y, diagonal_z, cross_xy, cross_xz, cross_yz)),
                "Non-finite inertia")
        require(diagonal_x > 0 and diagonal_x * diagonal_y > cross_xy ** 2 and determinant > 0,
                "Inertia is not positive definite: " + link.get("name"))
    for joint in model.findall("joint"):
        require(joint.findtext("parent") in names and joint.findtext("child") in names, "Unknown joint endpoint")
    for uri in model.findall(".//mesh/uri"):
        prefix = "model://amphibious_flight/meshes/"
        require(uri.text.startswith(prefix), "Unexpected external mesh: " + uri.text)
        require((package / "meshes" / uri.text[len(prefix):]).is_file(), "Missing model mesh")
    plugins = model.findall("plugin")
    motor_plugins = sorted([plugin for plugin in plugins if plugin.get("filename") == "libgazebo_motor_model.so"],
                           key=lambda plugin: int(plugin.findtext("motorNumber")))
    require(len(motor_plugins) == 4, "Expected four motor plugins")
    require([plugin.findtext("turningDirection") for plugin in motor_plugins] == ["ccw", "ccw", "cw", "cw"],
            "Unexpected legacy Iris motor directions")
    maximum_thrust = 0.0
    for index, plugin in enumerate(motor_plugins):
        require(plugin.findtext("motorNumber") == str(index), "Invalid motor indexing")
        require(plugin.findtext("jointName") == "rotor_" + str(index) + "_joint", "Wrong motor joint")
        require(plugin.findtext("linkName") == "rotor_" + str(index), "Wrong motor link")
        maximum_thrust += float(plugin.findtext("motorConstant")) * float(plugin.findtext("maxRotVelocity")) ** 2
    filenames = {plugin.get("filename") for plugin in plugins}
    require({"libgazebo_mavlink_interface.so", "libgazebo_imu_plugin.so", "libgazebo_gps_plugin.so",
             "libgazebo_magnetometer_plugin.so", "libgazebo_barometer_plugin.so"} <= filenames,
            "Missing FCU simulation plugins")
    interface = next(plugin for plugin in plugins if plugin.get("filename") == "libgazebo_mavlink_interface.so")
    channels = interface.findall("control_channels/channel")
    require([channel.findtext("input_index") for channel in channels] == ["0", "1", "2", "3"],
            "Expected exactly four multirotor actuator channels")
    for channel, motor in zip(channels, motor_plugins):
        require(float(channel.findtext("zero_position_disarmed")) == 0, "Disarmed motor output must be zero")
        endpoint = float(channel.findtext("input_scaling")) + float(channel.findtext("zero_position_armed"))
        require(math.isclose(endpoint, float(motor.findtext("maxRotVelocity"))), "Motor scaling mismatch")
    imu_plugin = next(plugin for plugin in plugins if plugin.get("filename") == "libgazebo_imu_plugin.so")
    require(imu_plugin.findtext("linkName") in names, "FCU IMU link does not exist")
    mechanical = ET.parse(package / "urdf/amphibious.urdf").getroot()
    mechanical_mass = sum(float(node.get("value")) for node in mechanical.findall("link/inertial/mass"))
    imu_mass = float(model.find("link[@name='" + imu_plugin.findtext("linkName") + "']/inertial/mass").text)
    require(math.isclose(total_mass, mechanical_mass + imu_mass, rel_tol=1e-9), "Mechanical mass not preserved")
    ratio = maximum_thrust / (total_mass * 9.81)
    require(ratio >= 1.5, "Insufficient configured thrust margin")
    return {"model": model.get("name"), "total_mass_kg": total_mass,
            "maximum_configured_thrust_N": maximum_thrust, "configured_thrust_to_weight": ratio,
            "rotor_count": 4, "status": "static checks only; not a Gazebo flight test"}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Check model references, mass, inertia, and PX4 motor configuration.")
    parser.add_argument("--package", type=Path, default=Path(__file__).resolve().parents[1])
    arguments = parser.parse_args()
    try:
        print(json.dumps(check_model(arguments.package), indent=2))
    except (ValueError, OSError, ET.ParseError) as error:
        parser.exit(1, str(error) + "\n")
