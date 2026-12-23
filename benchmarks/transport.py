"""Real local DDS paths, simulated publishers and simulated service responses."""
import pytest
import supervisor_faults

@pytest.mark.parametrize('repeat',range(3))
@pytest.mark.parametrize('fault',('scan','delay','future','occlusion','invalid_pose',
                                  'pose_jump','clock_reset','freeze_all','imu','odometry'))
def test_repeated_fault(fault,repeat):
    supervisor_faults.test_transport(fault)
