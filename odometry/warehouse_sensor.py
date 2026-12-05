"""Create an isolated X500 base model with a level, 10 Hz 3D lidar."""
import argparse
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", type=Path, help="PX4 Gazebo models directory")
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    dest = args.destination / "x500_base"
    shutil.copytree(args.models / "x500_base", dest)
    sdf = dest / "model.sdf"
    tree = ET.parse(sdf)
    tree.find(".//link[@name='base_link']").append(ET.fromstring("""
    <sensor name="warehouse_lidar" type="gpu_lidar">
      <pose>0 0 0.12 0 0 0</pose><topic>/warehouse/lidar</topic>
      <always_on>true</always_on><update_rate>10</update_rate>
      <lidar><scan>
        <horizontal><samples>720</samples><resolution>1</resolution><min_angle>-3.14159265</min_angle><max_angle>3.13286601</max_angle></horizontal>
        <vertical><samples>32</samples><resolution>1</resolution><min_angle>-0.70</min_angle><max_angle>0.70</max_angle></vertical>
      </scan><range><min>0.45</min><max>25</max><resolution>0.01</resolution></range></lidar>
    </sensor>"""))
    tree.write(sdf, encoding="utf-8", xml_declaration=True)
