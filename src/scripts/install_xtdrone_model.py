#!/usr/bin/env python3
import argparse
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET


def install_model(package, px4_root, models_directory=None):
    px4_root = px4_root.expanduser().resolve()
    if not (px4_root / "ROMFS/px4fmu_common").is_dir():
        raise ValueError("Not a PX4 source root: " + str(px4_root))
    if models_directory is None:
        candidates = [px4_root / "Tools/sitl_gazebo/models",
                      px4_root / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"]
        models_directory = next((path for path in candidates if path.is_dir()), None)
    else:
        models_directory = models_directory.expanduser().resolve()
    if models_directory is None or not models_directory.is_dir():
        raise ValueError("Cannot locate Gazebo Classic models directory; pass --models-dir")
    target = models_directory / "amphibious_flight"
    if target.exists():
        raise ValueError("Target already exists; no files overwritten: " + str(target))
    sdf_path = package / "urdf/amphibious_flight.sdf"
    model = ET.parse(sdf_path).getroot().find("model")
    if model is None or model.get("name") != "amphibious_flight":
        raise ValueError("Unexpected flight model")
    prefix = "model://amphibious_flight/meshes/"
    for uri in model.findall(".//mesh/uri"):
        if not uri.text.startswith(prefix) or not (package / "meshes" / uri.text[len(prefix):]).is_file():
            raise ValueError("Missing or unexpected mesh: " + str(uri.text))
    target.mkdir()
    shutil.copy2(sdf_path, target / "amphibious_flight.sdf")
    shutil.copy2(package / "xtdrone/model.config", target / "model.config")
    shutil.copytree(package / "meshes", target / "meshes")
    return target


def main():
    parser = argparse.ArgumentParser(description="Install only amphibious_flight, without replacing Iris or firmware.")
    parser.add_argument("--px4-root", required=True, type=Path)
    parser.add_argument("--models-dir", type=Path)
    arguments = parser.parse_args()
    package = Path(__file__).resolve().parents[1]
    try:
        target = install_model(package, arguments.px4_root, arguments.models_dir)
    except (ValueError, OSError) as error:
        parser.exit(1, str(error) + "\n")
    print("Installed: " + str(target))
    print("Keep vehicle:=iris and select sdf:=amphibious_flight in the XTDrone launch.")
    print("Flight-only demo: wheels and morphing joints are fixed; flight parameters are not hardware calibration.")


if __name__ == "__main__":
    main()
