import pytest

from tools.boat import Water
from tools.sitl import BINARY

needs_simulator = [
    pytest.mark.sim,
    pytest.mark.skipif(not BINARY.exists(), reason="simulator missing: ./mb setup simulator"),
]
CURRENT = Water(current_e=0.3, wind_n=-3)  # about 0.6 kt of current, 6 kt of wind
FENCE = [(-60, -60), (-60, 60), (60, 60), (60, -60)]


def loitering(sim):
    sim.load_fence(*FENCE)
    sim.arm()
    sim.handset(ch6=1500)
    sim.wait(lambda: sim.mode == 5, 10, "loiter")
    sim.watch(20, lambda: None)
    return sim.boat.n, sim.boat.e
