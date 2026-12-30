"""Render non-colliding ground cues. Fixture walls and the moving cube drive physics."""
import xml.etree.ElementTree as ET
def decorate(world,c):
    def paint(name,x,y,w,h,color):
        world.append(ET.fromstring(f"""<model name="{name}"><static>true</static>
        <pose>{x} {y} 0.009 0 0 0</pose><link name="mark"><visual name="v">
        <geometry><box><size>{w} {h} 0.008</size></box></geometry>
        <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>
        </visual></link></model>"""))
    if c['kind']=='footpath':
        for i in range(7):paint(f'paint{i}',0,i*.60-1.8,3,.28,'0.93 0.92 0.79')
    if c['kind']=='courtyard':
        for i in (-1,1):paint('strip'+str(i+1),i*1.6,0,.14,14,'0.4 0.7 0.4')
    if c['kind']=='delivery':
        for i in (-1,1):paint('pad'+str(i+1),i*.55,0,.16,1.6,'0.98 0.82 0.12')
        paint('centre',0,0,.95,.16,'0.98 0.82 0.12')
