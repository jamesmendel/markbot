import math

import numpy as np
import pytest

from tools import report


def circle(radius=3.0, seconds=200, modes=((0, 0), (20, 5)), lat=32.78, lon=-117.24):
    t = np.arange(seconds, dtype=float)
    k = math.radians(1) * 6378137
    n, e = radius * np.cos(t / 5), radius * np.sin(t / 5)
    return report.Log(t, lat + n / k, lon + e / (k * math.cos(math.radians(lat))), list(modes))


def test_circle_has_its_own_radius():
    log = circle()
    [segment] = report.hold_segments(log)
    assert log.t[segment][0] == 50
    r = report.summarize(log, segment, (32.78, -117.24))
    assert r["median_m"] == pytest.approx(3, abs=0.01)
    assert r["max_m"] == pytest.approx(3, abs=0.01)


def test_target_exposes_hold_in_wrong_place():
    log = circle(radius=0.5)
    [segment] = report.hold_segments(log)
    assert report.summarize(log, segment, (32.7801, -117.24))["median_m"] > 10


def test_no_hold_short_hold_and_no_fix():
    assert report.hold_segments(circle(modes=[(0, 0)])) == []
    assert report.hold_segments(circle(modes=[(0, 5), (10, 0)])) == []
    empty = np.array([])
    assert report.hold_segments(report.Log(empty, empty, empty, [(0, 5)])) == []


def test_command_line(monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(report, "read_log", lambda _: circle())
    out = tmp_path / "x.png"
    assert report.main(["x.bin", "--target=32.78,-117.24", "--out", str(out)]) == 0
    assert out.stat().st_size > 1000 and "95% within 3.0 m" in capsys.readouterr().out
    monkeypatch.setattr(report, "read_log", lambda _: circle(modes=[(0, 10)]))
    assert report.main(["x.bin"]) == 1
    assert "Auto" in capsys.readouterr().out


def test_reads_ardupilot_binary_log(tmp_path):
    import struct

    def fmt(kind, name, types, labels, size):
        return struct.pack("<BBBBB4s16s64s", 0xA3, 0x95, 0x80, kind, size,
                           name.encode(), types.encode(), labels.encode())

    data = fmt(0x80, "FMT", "BBnNZ", "Type,Length,Name,Format,Columns", 89)
    data += fmt(1, "GPS", "QBBLL", "TimeUS,I,Status,Lat,Lng", 21)
    data += fmt(2, "MODE", "QMBB", "TimeUS,Mode,ModeNum,Rsn", 14)
    data += struct.pack("<BBBQBBB", 0xA3, 0x95, 2, 1_000_000, 5, 5, 1)
    for i in range(60):
        status = 1 if i < 5 else 3
        data += struct.pack("<BBBQBBii", 0xA3, 0x95, 1, i * 1_000_000, 0, status,
                            327800000, -1172400000)
    path = tmp_path / "x.BIN"
    path.write_bytes(data)
    log = report.read_log(path)
    assert len(log.t) == 55 and log.modes == [(1.0, 5)]
    assert log.lat[0] == pytest.approx(32.78) and log.lon[0] == pytest.approx(-117.24)


def test_mission_hold_counts_from_arrival():
    log = circle(radius=3, modes=[(0, 10)])
    log.lat[:60] += 0.001  # about 110 m away for the first minute
    [segment] = report.hold_segments(log, 30, (32.78, -117.24))
    assert log.t[segment][0] == 90
    assert report.hold_segments(log, 30) == []
    assert report.hold_segments(log, 30, (33.0, -117.24)) == []
