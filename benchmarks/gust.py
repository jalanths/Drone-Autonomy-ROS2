"""Add a finite Gazebo-only lateral force to a private copy of the fixture."""
from pathlib import Path

HOOK = """
    from gazebo_msgs.srv import ApplyLinkWrench
    force = node.create_client(ApplyLinkWrench, '/apply_link_wrench')
    if not force.wait_for_service(timeout_sec=3.):
        raise RuntimeError('No Gazebo wrench service')
    applied=[]
    def gust(t):
        if t < .8 or applied:
            return
        req = ApplyLinkWrench.Request()
        req.link_name = 'iris_demo::iris::base_link'
        req.reference_frame = 'world'
        req.wrench.force.x = float(os.environ['GUST_N'])
        req.duration.nanosec = 400000000
        applied.append((t,force.call_async(req)))
"""
CONFIRM = """
    if not applied or not applied[0][1].done() or not applied[0][1].result().success:
        raise RuntimeError('Unverified Gazebo force')
    (out/'gust.json').write_text(json.dumps(dict(
        requested_at_s=applied[0][0],newtons=float(os.environ['GUST_N']),
        duration_s=.4,service_accepted=True)))
"""
def instrument(path:Path):
    text=path.read_text()
    for key,insert in [('    def step():',HOOK+'\n    def step():'),
                       ('        t=now()-start','        t=now()-start\n        gust(t)'),
                       ('    a=np.array(rows)',CONFIRM+'\n    a=np.array(rows)')]:
        if text.count(key)!=1:
            raise ValueError(key)
        text=text.replace(key,insert)
    path.write_text(text)
