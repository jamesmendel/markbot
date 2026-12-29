"""The radio settings tool, against a pretend radio on a pretend serial port."""
import re

import pytest

from tools import radio

# Copied from our RFD900x2-US, Dec 28 2026, shortened.
LIMITS = """S0:FORMAT(N)[0..255]=63
S1:SERIAL_SPEED(L)[1..3000]=57{1200,2400,4800,9600,19200,38400,57600,115200,230400,460800,1200000,3000000,}
S2:AIR_SPEED(L)[12..224]=64{12,56,64,100,125,188,200,224,}
S3:NETID(N)[0..255]=25
S4:TXPOWER(N)[0..30]=30
S5:ECC(B)[0..0]=0{Off,On,}
S6:MAVLINK(B)[0..1]=1{Off,On,}
S7:RATE/FREQBAND(N)[0..1]=0{Unused,LoAus,HiAus,StdNZ,}""".splitlines()
OLD = ["S0:FORMAT=25", "S1:SERIAL_SPEED=57", "S2:AIR_SPEED=64", "S3:NETID=25", "S4:MANCHESTER=0",
       "S5:NODEID=2", "S6:NODEDESTINATION=65535", "S7:NODECOUNT=3"]


class Modem:
    """One radio. Changes are lost on restart unless stored."""

    def __init__(self, lines=LIMITS, limits=True):
        self.lines, self.limits, self.refuse, self.ignore = lines, limits, set(), set()
        self.stored = {int(re.match(r"S(\d+)", x)[1]): int(re.search(r"=(\d+)", x)[1]) for x in lines}
        self.stored["R0"] = 0
        self.now, self.log = dict(self.stored), []

    def answer(self, rest):
        self.log.append(rest)
        if rest == "I":
            return "RFD SiK 3.57 on RFD900X2-US"
        if rest == "I5":
            names = [re.match(r"S\d+:([^(=]+)", x)[1] for x in self.lines]
            return "\r\n".join([f"S{i}:{n}={self.now[i]}" for i, n in enumerate(names)]
                               + [f"R0:TARGET_RSSI_dBm={self.now['R0']}"])
        if rest == "I5?" and self.limits:
            return "\r\n".join(self.lines)
        if rest == "&W":
            self.stored = dict(self.now)
            return "OK"
        if rest == "Z":
            self.now = dict(self.stored)
            return ""
        if m := re.fullmatch(r"(?:S(\d+)|(R0))=(\d+)", rest):
            register = m[2] or int(m[1])
            if register in self.refuse:
                return "ERROR"
            if register not in self.ignore:
                self.now[register] = int(m[3])
            return "OK"
        return "ERROR"


class Port:
    """The serial port of the local modem, with the remote one behind it."""

    def __init__(self, local, remote=None):
        self.local, self.remote, self.baudrate = local, remote, 57600
        self.commanding, self.out, self.typed, self.leaked, self.plus = False, b"", b"", b"", 0

    def open(self, port, baud, **_):
        self.baudrate = baud
        return self

    def write(self, data):
        if self.baudrate // 1000 != self.local.stored[1]:
            return
        self.plus = self.plus + data.count(b"+") if not data.strip(b"+") else 0
        if not self.commanding and data == b"+":
            if self.plus == 3:
                self.commanding, self.out = True, self.out + b"\xfdnoise OK\r\n"
            return
        if not self.commanding:
            self.leaked += data
            return
        self.typed += data
        while b"\r\n" in self.typed:
            line, self.typed = self.typed.split(b"\r\n", 1)
            self.command(line.decode())

    def command(self, line):
        if not line:
            return
        self.out += line.encode() + b"\r\n"
        modem = self.local if line.startswith("AT") else self.remote
        if line == "ATO":
            self.commanding = False
        elif modem is None or line[:2] not in ("AT", "RT"):
            self.out += b"ERROR\r\n"
        else:
            self.out += modem.answer(line[2:]).encode() + b"\r\n"
            if line == "ATZ":
                self.commanding, self.out = False, b""

    def read(self, _):
        data, self.out = self.out, b""
        return data

    def reset_input_buffer(self):
        self.out = b""

    def flush(self):
        pass

    def close(self):
        pass


@pytest.fixture
def plug(monkeypatch):
    clock = [0.0]

    def tick():
        clock[0] += 0.05
        return clock[0]
    monkeypatch.setattr(radio.time, "sleep", lambda _: None)
    monkeypatch.setattr(radio.time, "monotonic", tick)

    def plug(local, remote=None):
        port = Port(local, remote)
        monkeypatch.setattr(radio.serial, "Serial", port.open)
        return port
    return plug


def test_show_uses_the_radios_own_limits(plug, capsys):
    port = plug(Modem())
    radio.main([])
    out = capsys.readouterr().out
    assert "RFD900X2-US" in out
    assert re.search(r"S4 +TXPOWER +30 +0 to 30", out)
    assert re.search(r"S5 +ECC +0 +both +0 only", out)
    assert "57=57600" in out and "3000=3000000" in out
    assert "LoAus" not in out  # more names than values: do not guess
    assert not port.commanding and not port.leaked


def test_set_stores_and_survives_restart(plug, capsys):
    modem = Modem()
    port = plug(modem)
    radio.main(["set", "txpower=20", "MAVLINK=off", "target_rssi_dbm=60", "--yes"])
    assert (modem.stored[4], modem.stored[6], modem.stored["R0"]) == (20, 0, 60)
    assert "checked after a restart" in capsys.readouterr().out
    assert not port.commanding and not port.leaked


@pytest.mark.parametrize("bad", ["TXPOWER=31", "AIR_SPEED=65", "ECC=1", "FORMAT=1", "NODEID=1",
                                 "TARGET_RSSI_dBm=111", "NETID", "MAVLINK=maybe", "SERIAL_SPEED=57600"])
def test_bad_values_change_nothing(plug, bad):
    modem = Modem()
    port = plug(modem)
    with pytest.raises(SystemExit):
        radio.main(["set", "NETID=26" if bad != "NETID" else "TXPOWER=1", bad, "--yes"])
    assert not [c for c in modem.log if "=" in c or c in ("&W", "Z")]
    assert not port.commanding


@pytest.mark.parametrize("fault", ["refuse", "ignore"])
def test_a_failed_write_stores_nothing(plug, fault):
    modem = Modem()
    getattr(modem, fault).add(4)
    plug(modem)
    with pytest.raises(SystemExit, match="Nothing was stored"):
        radio.main(["set", "NETID=26", "TXPOWER=20", "--yes"])
    assert modem.now == modem.stored and modem.stored[3] == 25


def test_no_answer_to_the_prompt_changes_nothing(plug, monkeypatch):
    modem = Modem()
    plug(modem)
    monkeypatch.setattr("builtins.input", lambda _: "")
    with pytest.raises(SystemExit, match="Nothing changed"):
        radio.main(["set", "NETID=26"])
    assert modem.stored[3] == 25


def test_save_then_load(plug, tmp_path, capsys):
    modem, file = Modem(), tmp_path / "a.param"
    plug(modem)
    radio.main(["save", str(file)])
    with pytest.raises(SystemExit, match="already exists"):
        radio.main(["save", str(file)])
    before = dict(modem.stored)
    radio.main(["set", "NETID=9", "TXPOWER=5", "--yes"])
    radio.main(["load", str(file), "--dry-run"])
    assert modem.stored[3] == 9
    radio.main(["load", str(file), "--yes"])
    assert modem.stored == before
    radio.main(["load", str(file)])
    assert "nothing to change" in capsys.readouterr().out


def test_load_rejects_a_file_for_another_radio(plug, tmp_path):
    modem, file = Modem(), tmp_path / "a.param"
    file.write_text("NETID,9\nNODEID,1\n")
    plug(modem)
    with pytest.raises(SystemExit, match="NODEID"):
        radio.main(["load", str(file), "--yes"])
    assert modem.stored[3] == 25


def test_remote_changes_only_the_other_radio(plug, capsys):
    here, there = Modem(), Modem()
    plug(here, there)
    radio.main(["--remote", "set", "TXPOWER=20", "--yes"])
    assert (here.stored[4], there.stored[4]) == (30, 20)
    radio.main(["set", "NETID=7", "--yes", "--remote"])
    assert (here.stored[3], there.stored[3]) == (25, 7)
    assert "cannot be checked" in capsys.readouterr().out


def test_remote_not_linked(plug):
    port = plug(Modem())
    with pytest.raises(SystemExit, match="did not answer"):
        radio.main(["--remote"])
    assert not port.commanding


def test_follows_a_new_serial_speed_and_finds_it_again(plug, capsys):
    modem = Modem()
    plug(modem)
    radio.main(["set", "SERIAL_SPEED=115", "--yes"])
    radio.main([])
    assert modem.stored[1] == 115 and "checked" in capsys.readouterr().out


def test_recovers_when_left_in_command_mode(plug, capsys):
    port = plug(Modem())
    port.commanding = True
    radio.main([])
    assert "TXPOWER" in capsys.readouterr().out


def test_old_radio_uses_datasheet_limits_and_order(plug):
    modem = Modem(OLD, limits=False)
    plug(modem)
    with pytest.raises(SystemExit, match="outside 0 to 499"):
        radio.main(["set", "NETID=500", "--yes"])
    radio.main(["set", "NODEID=5", "NODECOUNT=8", "--yes"])
    assert modem.log.index("S7=8") < modem.log.index("S5=5")


def test_incomplete_reply_is_an_error():
    with pytest.raises(radio.RadioError, match="incomplete"):
        radio.parse(["S0:FORMAT=63", "S2:AIR_SPEED=64"], [])
