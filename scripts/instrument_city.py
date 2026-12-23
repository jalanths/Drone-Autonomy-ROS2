"""Add passive bumpers to a copy of the unchanged city collision geometry."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

source = Path(__file__).resolve().parents[1]/'src/drone_autonomy/worlds/drone_city_dynamic.world'
world = ET.parse(source)
for index in range(4):
    name = f'dyn_block_{index}'
    link = world.find(f"world/model[@name='{name}']/link")
    assert link.find("collision[@name='c']") is not None
    link.append(ET.fromstring(f"""
      <sensor type="contact" name="{name}_contact">
        <always_on>true</always_on><update_rate>100</update_rate>
        <contact><collision>c</collision></contact>
        <plugin name="{name}_bumper" filename="libgazebo_ros_bumper.so">
          <ros><remapping>bumper_states:=/experiment/city_contacts</remapping></ros>
          <frame_name>{name}</frame_name>
        </plugin>
      </sensor>"""))
with open(sys.argv[1], 'xb') as f:
    world.write(f)
