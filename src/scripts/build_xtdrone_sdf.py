#!/usr/bin/env python3
import argparse
import copy
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


ROTOR_LAYOUT = (
    ("front_right_link", "front_right_joint", "ccw"),
    ("back_left_link", "back_left_joint", "ccw"),
    ("front_left_link", "front_left_joint", "cw"),
    ("back_right_link", "back_right_joint", "cw"),
)


def numbers(text, count):
    values = [float(value) for value in text.split()]
    if len(values) != count or not all(math.isfinite(value) for value in values):
        raise ValueError("Expected finite vector of length " + str(count))
    return values


def formatted(values):
    return " ".join(format(value, ".12g") for value in values)


def rotation(angles):
    roll, pitch, yaw = angles
    cosine_roll, sine_roll = math.cos(roll), math.sin(roll)
    cosine_pitch, sine_pitch = math.cos(pitch), math.sin(pitch)
    cosine_yaw, sine_yaw = math.cos(yaw), math.sin(yaw)
    return [
        [cosine_yaw * cosine_pitch, cosine_yaw * sine_pitch * sine_roll - sine_yaw * cosine_roll,
         cosine_yaw * sine_pitch * cosine_roll + sine_yaw * sine_roll],
        [sine_yaw * cosine_pitch, sine_yaw * sine_pitch * sine_roll + cosine_yaw * cosine_roll,
         sine_yaw * sine_pitch * cosine_roll - cosine_yaw * sine_roll],
        [-sine_pitch, cosine_pitch * sine_roll, cosine_pitch * cosine_roll],
    ]


def multiply(left, right):
    return [[sum(left[row][inner] * right[inner][column] for inner in range(3))
             for column in range(3)] for row in range(3)]


def transpose(matrix):
    return [list(column) for column in zip(*matrix)]


def transform(matrix, vector):
    return [sum(matrix[row][column] * vector[column] for column in range(3)) for row in range(3)]


def origin(element):
    node = element.find("origin")
    if node is None:
        return [0.0] * 3, [0.0] * 3
    return numbers(node.get("xyz", "0 0 0"), 3), numbers(node.get("rpy", "0 0 0"), 3)


def link_frames(robot):
    frames = {"base_link": ([0.0] * 3, rotation([0.0] * 3))}
    remaining = list(robot.findall("joint"))
    while remaining:
        next_remaining = []
        for joint in remaining:
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            if parent not in frames:
                next_remaining.append(joint)
                continue
            translation, angles = origin(joint)
            parent_position, parent_rotation = frames[parent]
            offset = transform(parent_rotation, translation)
            frames[child] = ([parent_position[axis] + offset[axis] for axis in range(3)],
                             multiply(parent_rotation, rotation(angles)))
        if len(next_remaining) == len(remaining):
            raise ValueError("URDF joints are disconnected from base_link")
        remaining = next_remaining
    return frames


def rpy(matrix):
    return [math.atan2(matrix[2][1], matrix[2][2]),
            math.atan2(-matrix[2][0], math.hypot(matrix[0][0], matrix[1][0])),
            math.atan2(matrix[1][0], matrix[0][0])]


def combined_inertia(links, frames):
    parts = []
    for link in links:
        inertial = link.find("inertial")
        if inertial is None:
            raise ValueError("Missing inertia for " + link.get("name"))
        mass = float(inertial.find("mass").get("value"))
        if mass <= 0 or not math.isfinite(mass):
            raise ValueError("Invalid mass")
        offset, angles = origin(inertial)
        position, orientation = frames[link.get("name")]
        offset_world = transform(orientation, offset)
        center = [position[axis] + offset_world[axis] for axis in range(3)]
        entries = inertial.find("inertia")
        tensor = [[float(entries.get("i" + first + second))
                   if first <= second else float(entries.get("i" + second + first))
                   for second in "xyz"] for first in "xyz"]
        inertial_rotation = multiply(orientation, rotation(angles))
        rotated = multiply(multiply(inertial_rotation, tensor), transpose(inertial_rotation))
        parts.append((mass, center, rotated))
    total_mass = sum(part[0] for part in parts)
    center = [sum(mass * position[axis] for mass, position, tensor in parts) / total_mass
              for axis in range(3)]
    combined = [[0.0] * 3 for axis in range(3)]
    for mass, position, tensor in parts:
        delta = [position[axis] - center[axis] for axis in range(3)]
        squared = sum(value * value for value in delta)
        for row in range(3):
            for column in range(3):
                combined[row][column] += tensor[row][column] + mass * (
                    (squared if row == column else 0.0) - delta[row] * delta[column])
    return total_mass, center, combined


def add_inertia(link, mass, center, tensor):
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "pose").text = formatted(center + [0.0] * 3)
    ET.SubElement(inertial, "mass").text = format(mass, ".12g")
    entries = ET.SubElement(inertial, "inertia")
    for row, first in enumerate("xyz"):
        for column in range(row, 3):
            ET.SubElement(entries, "i" + first + "xyz"[column]).text = format(tensor[row][column], ".12g")


def add_visual(target, source, position, orientation, model_name):
    for index, visual in enumerate(source.findall("visual")):
        result = ET.SubElement(target, "visual", name=source.get("name") + "_visual_" + str(index))
        offset, angles = origin(visual)
        translated = transform(orientation, offset)
        pose = [position[axis] + translated[axis] for axis in range(3)]
        ET.SubElement(result, "pose").text = formatted(pose + rpy(multiply(orientation, rotation(angles))))
        geometry = copy.deepcopy(visual.find("geometry"))
        for mesh in geometry.findall("mesh"):
            filename = mesh.attrib.pop("filename")
            if not filename.startswith("package://amphibious_description/meshes/"):
                raise ValueError("Unexpected mesh path: " + filename)
            scale = mesh.attrib.pop("scale", "1 1 1")
            ET.SubElement(mesh, "uri").text = "model://" + model_name + "/meshes/" + filename.rsplit("/", 1)[1]
            ET.SubElement(mesh, "scale").text = scale
        result.append(geometry)
        color = visual.find("material/color")
        if color is not None:
            material = ET.SubElement(result, "material")
            ET.SubElement(material, "ambient").text = color.get("rgba")
            ET.SubElement(material, "diffuse").text = color.get("rgba")


def set_value(parent, name, value):
    node = parent.find(name)
    if node is None:
        node = ET.SubElement(parent, name)
    node.text = str(value)


def indent_xml(element, level=0):
    children = list(element)
    if children:
        element.text = "\n" + "  " * (level + 1)
        for child in children:
            indent_xml(child, level + 1)
        children[-1].tail = "\n" + "  " * level
    element.tail = "\n" + "  " * level


def build_model(urdf_path, template_path, model_name="amphibious_flight", maximum_speed=1800.0):
    if not model_name or any(character not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_" for character in model_name):
        raise ValueError("Model name must use letters, numbers or underscores")
    if not math.isfinite(maximum_speed) or maximum_speed <= 100.0:
        raise ValueError("Maximum motor speed must exceed armed idle speed of 100 rad/s")
    robot = ET.parse(urdf_path).getroot()
    template = ET.parse(template_path).getroot().find("model")
    if template is None:
        raise ValueError("Template must contain an SDF model")
    frames = link_frames(robot)
    links = {link.get("name"): link for link in robot.findall("link")}
    rotor_names = {entry[0] for entry in ROTOR_LAYOUT}
    for link_name, joint_name, direction in ROTOR_LAYOUT:
        joint = robot.find("joint[@name='" + joint_name + "']")
        if joint is None or joint.find("child").get("link") != link_name:
            raise ValueError("Unexpected rotor joint mapping")
        if numbers(joint.find("axis").get("xyz"), 3) != [0.0, 0.0, 1.0]:
            raise ValueError("This flight-only builder requires upward rotor axes")
    sdf = ET.Element("sdf", version="1.6")
    model = ET.SubElement(sdf, "model", name=model_name)
    ET.SubElement(model, "static").text = "false"
    base = ET.SubElement(model, "link", name="base_link")
    fixed_links = [link for name, link in links.items() if name not in rotor_names]
    mass, center, tensor = combined_inertia(fixed_links, frames)
    add_inertia(base, mass, center, tensor)
    for link in fixed_links:
        position, orientation = frames[link.get("name")]
        add_visual(base, link, position, orientation, model_name)
    collision = ET.SubElement(base, "collision", name="body_collision")
    geometry = ET.SubElement(collision, "geometry")
    ET.SubElement(ET.SubElement(geometry, "box"), "size").text = "0.4 0.30 0.10"
    for name in links:
        if "wheel_link" not in name:
            continue
        collision = ET.SubElement(base, "collision", name=name + "_contact")
        position, orientation = frames[name]
        ET.SubElement(collision, "pose").text = formatted(position + [math.pi / 2, 0.0, 0.0])
        cylinder = ET.SubElement(ET.SubElement(collision, "geometry"), "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.0215"
        ET.SubElement(cylinder, "length").text = "0.02"
        friction = ET.SubElement(ET.SubElement(collision, "surface"), "friction")
        ode = ET.SubElement(friction, "ode")
        ET.SubElement(ode, "mu").text = "0.8"
        ET.SubElement(ode, "mu2").text = "0.8"
    motor_templates = [plugin for plugin in template.findall("plugin")
                       if plugin.get("filename") == "libgazebo_motor_model.so"]
    motor_templates.sort(key=lambda plugin: int(plugin.findtext("motorNumber")))
    if [plugin.findtext("motorNumber") for plugin in motor_templates] != ["0", "1", "2", "3"]:
        raise ValueError("Template must contain motors 0 through 3")
    motor_constant = float(motor_templates[0].findtext("motorConstant"))
    if any(float(plugin.findtext("motorConstant")) != motor_constant for plugin in motor_templates):
        raise ValueError("Unequal template motor constants are unsupported")
    for index, (link_name, joint_name, direction) in enumerate(ROTOR_LAYOUT):
        position, orientation = frames[link_name]
        if any(abs(value) > 1e-8 for value in rpy(orientation)):
            raise ValueError("This builder requires upright, unrotated rotor links")
        rotor = ET.SubElement(model, "link", name="rotor_" + str(index))
        ET.SubElement(rotor, "pose").text = formatted(position + [0.0] * 3)
        rotor_frames = {link_name: ([0.0] * 3, rotation([0.0] * 3))}
        rotor_mass, rotor_center, rotor_tensor = combined_inertia([links[link_name]], rotor_frames)
        add_inertia(rotor, rotor_mass, rotor_center, rotor_tensor)
        add_visual(rotor, links[link_name], [0.0] * 3, rotation([0.0] * 3), model_name)
        mass += rotor_mass
        joint = ET.SubElement(model, "joint", name="rotor_" + str(index) + "_joint", type="revolute")
        ET.SubElement(joint, "parent").text = "base_link"
        ET.SubElement(joint, "child").text = "rotor_" + str(index)
        axis = ET.SubElement(joint, "axis")
        ET.SubElement(axis, "xyz").text = "0 0 1"
        limit = ET.SubElement(axis, "limit")
        ET.SubElement(limit, "lower").text = "-1e16"
        ET.SubElement(limit, "upper").text = "1e16"
        plugin = copy.deepcopy(motor_templates[index])
        plugin.set("name", "motor_" + str(index))
        for key, value in (("jointName", "rotor_" + str(index) + "_joint"),
                           ("linkName", "rotor_" + str(index)), ("turningDirection", direction),
                           ("maxRotVelocity", maximum_speed)):
            set_value(plugin, key, value)
        model.append(plugin)
    for link in template.findall("link"):
        if "imu" in link.get("name", ""):
            model.append(copy.deepcopy(link))
            mass += float(link.findtext("inertial/mass", "0"))
    for joint in template.findall("joint"):
        if "imu" in joint.get("name", ""):
            model.append(copy.deepcopy(joint))
    filenames = {"libgazebo_multirotor_base_plugin.so", "libgazebo_gps_plugin.so",
                 "libgazebo_magnetometer_plugin.so", "libgazebo_barometer_plugin.so",
                 "libgazebo_mavlink_interface.so", "libgazebo_imu_plugin.so"}
    for plugin in template.findall("plugin"):
        if plugin.get("filename") not in filenames:
            continue
        result = copy.deepcopy(plugin)
        if result.get("filename") == "libgazebo_mavlink_interface.so":
            channels = result.find("control_channels")
            if channels is None:
                raise ValueError("Missing MAVLink control channels")
            for channel in list(channels):
                if int(channel.findtext("input_index")) >= 4:
                    channels.remove(channel)
                else:
                    set_value(channel, "input_scaling", maximum_speed - 100.0)
                    set_value(channel, "zero_position_armed", 100)
                    set_value(channel, "zero_position_disarmed", 0)
            if sorted(int(channel.findtext("input_index")) for channel in channels) != [0, 1, 2, 3]:
                raise ValueError("MAVLink channels must map exactly to motors 0 through 3")
        model.append(result)
    present = {plugin.get("filename") for plugin in model.findall("plugin")}
    if not filenames <= present:
        raise ValueError("Incomplete PX4 flight template: " + str(filenames - present))
    if 4 * motor_constant * maximum_speed ** 2 < mass * 9.81 * 1.5:
        raise ValueError("Demo motor settings provide less than 1.5 thrust-to-weight margin")
    indent_xml(sdf)
    return ET.tostring(sdf, encoding="unicode", xml_declaration=True).rstrip() + "\n"


def main():
    package = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="Build a flight-only XTDrone SDF from the mechanical URDF.")
    parser.add_argument("--urdf", type=Path, default=package / "urdf/amphibious.urdf")
    parser.add_argument("--template", type=Path, default=package / "xtdrone/iris_flight_reference.sdf")
    parser.add_argument("--max-motor-speed", type=float, default=1800.0)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args()
    result = build_model(arguments.urdf, arguments.template, maximum_speed=arguments.max_motor_speed)
    if arguments.output:
        arguments.output.write_text(result, encoding="utf-8")
    else:
        sys.stdout.write(result)


if __name__ == "__main__":
    main()
