"""Clock quantization model. No ROS graph, physics, or measured failure rates."""
from types import SimpleNamespace
from unittest.mock import Mock
import math,json
from drone_autonomy.safety_supervisor import SafetySupervisor

def rejected(age):
    stamp=12000000000
    scan=SimpleNamespace(header=SimpleNamespace(frame_id='laser_link',
        stamp=SimpleNamespace(sec=12,nanosec=0)),ranges=[5.]*360,
        angle_increment=math.pi/180,angle_min=0.,range_min=.3,range_max=30.)
    node=SimpleNamespace(mask=.4,radius=.9,started=True,scan_deadline=.19,
        ros_ns=lambda:stamp+age,prev_scan_stamp=0,touch=lambda *a:False,
        trip=Mock(),get_logger=Mock(),sensor_health={'lidar':{}})
    SafetySupervisor.on_scan(node,scan)
    assert node.trip.called==(age < -100000000 or age > 190000000)
    if node.trip.called:
        node.trip.assert_called_once_with('scan time')
    return node.trip.called

rows=[]
for hz in [10,100]:
    for lag in [0,5,20,90,120]:
        values=[rejected(-1000000*(phase%(1000//hz)+lag)) for phase in range(100)]
        rows.append(dict(hz=hz,clock_delivery_delay_ms=lag,phases=100,rejections=sum(values)))
for age in [-100000001,-100000000,190000000,190000001]:
    rejected(age)
print(json.dumps(rows,indent=2))
