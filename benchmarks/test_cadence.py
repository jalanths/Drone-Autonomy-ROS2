"""Exercise delayed or missing scan messages over DDS, not a vehicle."""
import time
from unittest.mock import patch
import pytest
import supervisor_faults as lab

@pytest.mark.parametrize('pattern',('half','quarter','burst','jitter','outage'))
@pytest.mark.parametrize('repeat',range(3))
def test_cadence(pattern,repeat,record_property):
    original=lab.Fixture.publish
    sent=[]
    count=0
    def publish(fixture):
        nonlocal count
        if fixture.fault not in ('noise','occlusion'):
            return original(fixture)
        count+=1
        publisher=fixture.pubs['/scan']
        class Relay:
            def publish(self,scan):
                if pattern in ('half','quarter') and count%(2 if pattern=='half' else 4):
                    return
                if pattern=='burst' and count%12 in (2,3,4):
                    return
                if pattern=='jitter':
                    time.sleep((count+repeat)%4*.003)
                if pattern=='outage':
                    # The fixture normally corrupts this frame. Restore it and
                    # withhold a 300 ms burst, then return healthy measurements.
                    if count<=12:
                        return
                    scan.ranges=[5.]*360
                sent.append(time.monotonic())
                publisher.publish(scan)
        with patch.dict(fixture.pubs,{'/scan':Relay()}):
            original(fixture)
    with patch.object(lab.Fixture,'publish',publish):
        lab.test_transport('occlusion' if pattern=='outage' else 'noise')
    assert len(sent)>1
    record_property('frames',len(sent))
    record_property('max_interval_ms',round(max(b-a for a,b in zip(sent,sent[1:]))*1000,3))
