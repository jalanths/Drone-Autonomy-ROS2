"""Reconstruct the Run 2 crossing in a translated, uncluttered Gazebo world."""
import csv
import json
import os
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from gazebo_msgs.msg import ModelStates, ContactsState
from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import Twist, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

root = Path(__file__).resolve().parents[2]
out = Path(os.environ['DRONE_RUN_DIR']).resolve()
profile = Path(os.environ['PROFILE']).resolve()
trace = np.loadtxt(Path(__file__).with_name('crossing.csv'), delimiter=',')


scenario = os.environ.get('ENCOUNTER', 'original')
# Reference speed multiplier, lateral offset, static barrier centres in Gazebo X.
speed, offset, walls = {
    'original': (1., .63, ()),
    'slow': (.8, .63, ()),
    'fast': (1.4, .63, ()),
    'mirror': (1., -.63, ()),
    'opposite': (1., .63, (1.85,)),
    'outbound': (1., 0., ()),
    'blocked': (1., .63, (-1.85,)),
    'corridor': (1., 0., (-1.85, 1.85)),
}[scenario]



if scenario == 'outbound':
    trace = np.loadtxt(Path(__file__).with_name('outbound.csv'), delimiter=',')
    offset = float(trace[0, 1])


def prepare():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '87':
        raise RuntimeError('Requires dedicated localhost domain 87')
    if subprocess.run(['pgrep', '-x', 'arducopter|gzserver|gzclient|mavros_node|mission_avoidan|safety_supervis'],
                      stdout=subprocess.DEVNULL).returncode != 1:
        raise RuntimeError('Simulator already active')
    out.mkdir(parents=True)
    package = root / 'src/drone_autonomy'
    world = ET.parse(package / 'worlds/drone_city_dynamic.world')
    w = world.find('world')
    for m in w.findall('model'):
        if m.get('name') not in ('ground_plane', 'iris_demo', 'dyn_block_1'):
            w.remove(m)
    block = w.find("model[@name='dyn_block_1']")
    block.find('pose').text = f'{offset} {trace[0,-1]} 4 0 0 0'
    for index, x in enumerate(walls):
        w.append(ET.fromstring(f"""
          <model name="barrier_{index}"><static>true</static><pose>{x} 0 4 0 0 0</pose>
            <link name="barrier">
              <collision name="solid"><geometry><box><size>0.2 16 6</size></box></geometry></collision>
              <visual name="surface"><geometry><box><size>0.2 16 6</size></box></geometry></visual>
            </link>
          </model>"""))
    block.find('link').append(ET.fromstring("""
      <sensor type="contact" name="block_contact">
        <always_on>true</always_on><update_rate>0</update_rate>
        <contact><collision>c</collision></contact>
        <plugin name="bumper" filename="libgazebo_ros_bumper.so">
          <ros><remapping>bumper_states:=/experiment/contacts</remapping></ros>
          <frame_name>world</frame_name>
        </plugin>
      </sensor>"""))
    world.write(out/'test.world')
    launch = (package/'launch/autonomy_launch.py').read_text()
    assert 'supervisor, mission,' in launch
    (out/'fixture.launch.py').write_text(launch.replace('supervisor, mission,','supervisor,'))
    runner = (root/'scripts/run_mission.sh').read_text()
    runner = runner.replace('WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"',
                            'WS="$PROFILE"')
    runner = runner.replace('sim_launch.py ', 'sim_launch.py dynamic_obstacles:=false world:="$DRONE_RUN_DIR/test.world" ')
    runner = runner.replace('drone_autonomy autonomy_launch.py', '"$DRONE_RUN_DIR/fixture.launch.py"')
    (out/'start.sh').write_text(runner)


def run(node, driver):
    now = lambda: node.get_clock().now().nanoseconds*1e-9
    info = dict(status='', state=State(), contacts=0, frames=0)
    rows = []
    outputs = []
    def output(m):
        outputs.append((now(), info['status'], m.linear.x, m.linear.y, m.linear.z))
    node.create_subscription(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped',
                             output, qos_profile_sensor_data)
    def models(m):
        if 'iris_demo' in m.name and 'dyn_block_1' in m.name:
            p,b = [m.pose[m.name.index(k)].position for k in ('iris_demo','dyn_block_1')]
            rows.append((now(),p.x,p.y,p.z,b.x,b.y,b.z))
    def contact(m):
        info['frames'] += 1
        for c in m.states:
            if 'iris' in c.collision1_name+c.collision2_name:
                if not info['contacts']:
                    print('CONTACT', now(), c.collision1_name, c.collision2_name, flush=True)
                info['contacts'] += 1
    node.create_subscription(ContactsState,'/experiment/contacts',contact,qos_profile_sensor_data)
    node.create_subscription(ModelStates,'/gazebo/model_states',models,qos_profile_sensor_data)
    node.create_subscription(String,'/safety/status',lambda m:info.update(status=m.data),1)
    node.create_subscription(State,'/mavros/state',lambda m:info.update(state=m),1)
    hb=node.create_publisher(String,'/mission/heartbeat',1)
    cmd=node.create_publisher(TwistStamped,'/mission/cmd_vel_proposed',1)
    move=node.create_client(SetEntityState,'/gazebo/set_entity_state')
    phase='SET_GUIDED'
    node.create_timer(.05,lambda:hb.publish(String(data=phase)))
    def wait(test, limit=12):
        end=time.monotonic()+limit
        while not test():
            if time.monotonic()>end or driver.poll() is not None:
                raise RuntimeError((phase,info['status'],len(rows)))
            rclpy.spin_once(node,timeout_sec=.02)
    wait(lambda:info['status']=='READY' and len(rows)>0,140)
    for phase,path,service,request in [
        ('SET_GUIDED','set_mode',SetMode,SetMode.Request(custom_mode='GUIDED')),
        ('ARM','cmd/arming',CommandBool,CommandBool.Request(value=True)),
        ('TAKEOFF','cmd/takeoff',CommandTOL,CommandTOL.Request(altitude=3.8))]:
        cli=node.create_client(service,'/safety/'+path)
        start=now()
        wait(lambda:now()-start>.25 and cli.service_is_ready())
        future=cli.call_async(request)
        wait(future.done)
        response=future.result()
        if not getattr(response,'success',getattr(response,'mode_sent',False)):
            raise RuntimeError('Denied '+phase)
        if phase=='SET_GUIDED':
            wait(lambda:info['state'].mode=='GUIDED')
        elif phase=='ARM':
            wait(lambda:info['state'].armed)
    phase='CLIMB'
    wait(lambda:rows[-1][3]>3.7)
    phase='MISSION' if scenario == 'outbound' else 'RETRACE'
    start=now()+2
    def step():
        t=now()-start
        msg=TwistStamped()
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.header.frame_id='odom'
        # Gazebo +Y is ENU -X. Approximate the recorded late 0.6 m/s backoff.
        msg.twist.linear.x=-.6 if 5.4<=t<10 else 0.
        if scenario == 'outbound':
            # Open-loop proposal approximating the outbound southbound leg.
            msg.twist.linear.x = .55 if 1. <= t < 7. else 0.
        cmd.publish(msg)
        req=SetEntityState.Request()
        req.state.name='dyn_block_1'
        req.state.reference_frame='world'
        p=req.state.pose.position
        p.x,p.y,p.z=offset,float(np.interp(t*speed,trace[:,0],trace[:,-1])),4.
        move.call_async(req)
    node.create_timer(.05,step)
    wait(lambda:now()-start>=16,35)
    with (out/'commands.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seconds', 'latest_status', 'enu_x', 'enu_y', 'enu_z'])
        writer.writerows((stamp-start, *data) for stamp, *data in outputs if stamp >= start)
    a=np.array(rows)
    a=a[a[:,0]>=start]
    a[:,0]-=start
    np.savetxt(out/'motion.csv',a,delimiter=',')
    gap=np.linalg.norm(np.maximum(np.abs(a[:,1:4]-a[:,4:])-1.5,0),axis=1)
    result=dict(scenario=scenario, speed_factor=speed, offset=offset, walls=walls, min_gap=float(min(gap)),min_z=float(min(a[:,3])),final_z=float(a[-1,3]),
                contact_messages=info['frames'],contacts=info['contacts'],
                armed=info['state'].armed,status=info['status'])
    print(result,flush=True)
    (out/'result.json').write_text(json.dumps(result,indent=2))


if __name__=='__main__':
    prepare()
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node=rclpy.create_node('crossing_fixture')
    with (out/'driver.log').open('w') as f:
        driver=subprocess.Popen(['bash',str(out/'start.sh'),'--no-rviz'],stdout=f,stderr=f)
        try:
            run(node,driver)
        finally:
            driver.terminate()
            driver.wait(timeout=35)
            node.destroy_node()
            rclpy.try_shutdown()
