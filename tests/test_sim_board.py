"""The settings tool against a real ArduPilot, including its reboot."""
import pytest

from tools.board import backup, differences, fetch, load
from tools.params import ROOT, load as read_file
from tools.sitl import Sim

pytestmark = pytest.mark.sim


def test_load_survives_reboot_and_backs_up():
    wanted = {"SERVO1_REVERSED": 1.0, "RC3_TRIM": 1500.0, "LOIT_RADIUS": 3.0}
    with Sim("board", speedup=1) as sim:
        port = f"tcp:127.0.0.1:{5760 + 10 * sim.instance}"
        assert differences(fetch(sim.link), wanted)
        sim.link, wrong = load(sim.link, port, wanted)
        assert wrong == {}
        current = fetch(sim.link)
        path = backup(current)
        try:
            saved = read_file(ROOT / path)
            assert len(saved) == len(current) and saved["LOIT_RADIUS"] == 3
        finally:
            (ROOT / path).unlink()
