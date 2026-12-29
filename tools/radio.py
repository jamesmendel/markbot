"""Read, change, save and load the settings of an RFD900 telemetry radio.

./mb radio                         show the plugged-in radio's settings
./mb radio set TXPOWER=20 NETID=42 change settings
./mb radio save [FILE]             save settings, by default to config/radio/
./mb radio load FILE               write a saved file to the radio
./mb radio load FILE --dry-run     only show what would change

Add --remote to act on the radio at the other end of the link instead.
Close QGroundControl first: only one program can use the radio. Telemetry
stops while this runs.
"""
import argparse
import re
import time
from dataclasses import dataclass
from pathlib import Path

import serial

from tools import params
from tools.board import RADIO
from tools.params import ROOT

GUARD = 1.2   # silence the radio needs either side of +++ (datasheet: 1 s)
QUIET = 0.4   # a reply is over after this much silence
BAUDS = 57600, 115200, 38400, 19200, 9600, 230400, 460800
FOLDER = ROOT / "config" / "radio"

# Settings that must be the same at both ends: RFD900 datasheet figure 8.3, and
# the RFD900x peer-to-peer manual V1.5 section 6.3 ("Link").
BOTH_ENDS = {"AIR_SPEED", "NETID", "ECC", "MIN_FREQ", "MAX_FREQ", "NUM_CHANNELS", "LBT_RSSI",
             "MANCHESTER", "NODECOUNT",
             "MAX_WINDOW", "ENCRYPTION_LEVEL", "RATE/FREQBAND", "AIR_FRAMELEN"}

# The radio does not report limits for these; from the RFD900x manual, section 6.3.
R_LIMITS = {"TARGET_RSSI_dBm": (0, 110), "HYSTERESIS_RSSI_dBm": (2, 15)}

# RFD900 datasheet limits, for old radios that cannot report their own. Newer ones differ.
DATASHEET = {
    "SERIAL_SPEED": (2, 115, (2, 4, 9, 19, 38, 57, 115)),
    "AIR_SPEED": (2, 250, (2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250)),
    "NETID": (0, 499), "TXPOWER": (0, 30), "ECC": (0, 1), "MAVLINK": (0, 1),
    "OP_RESEND": (0, 1), "OPPRESEND": (0, 1), "MIN_FREQ": (902000, 927000),
    "MAX_FREQ": (903000, 928000), "NUM_CHANNELS": (5, 50), "DUTY_CYCLE": (10, 100),
    "LBT_RSSI": (0, 1), "MANCHESTER": (0, 1), "RTSCTS": (0, 1), "NODEID": (0, 29),
    "NODEDESTINATION": (0, 65535, (*range(30), 65535)), "SYNCANY": (0, 1), "NODECOUNT": (2, 30),
}


class RadioError(Exception):
    pass


@dataclass
class Setting:
    register: str  # S4, or R0 on newer firmware
    name: str
    value: int
    low: int | None = None
    high: int | None = None
    choices: dict[int, str] | None = None  # the only allowed values, and what they mean

    @property
    def writable(self) -> bool:
        return self.name != "FORMAT"

    def problem(self, value: int) -> str | None:
        if not self.writable:
            return f"{self.name} cannot be changed"
        if self.low is not None and not self.low <= value <= self.high:
            return f"{self.name}: {value} is outside {self.allowed()}"
        if self.choices and value not in self.choices:
            return f"{self.name}: {value} is not one of {self.allowed()}"
        return None

    def allowed(self) -> str:
        if not self.writable or self.low is None:
            return ""
        if self.low == self.high:
            return f"{self.low} only"
        if self.choices:
            return ", ".join(str(v) if label in ("", str(v)) else f"{v}={label}"
                             for v, label in self.choices.items())
        return f"{self.low} to {self.high}"


def read_choices(low: int, high: int, text: str | None) -> dict[int, str] | None:
    labels = [label for label in (text or "").split(",") if label]
    if not labels:
        return None
    if all(label.isdigit() for label in labels):
        numbers = [int(label) for label in labels]
        # Serial speeds are listed in baud but stored in thousands: 57600 is 57.
        return {n // 1000 if max(numbers) > high else n: str(n) for n in numbers}
    # Some lists have more names than allowed values, so which is which is unclear.
    return dict(enumerate(labels, low)) if len(labels) == high - low + 1 else None


def parse(values: list[str], limits: list[str]) -> dict[str, Setting]:
    """Combine the replies to ATI5 (values) and ATI5? (limits; empty on old radios)."""
    settings = {}
    for line in values:
        if m := re.fullmatch(r"([SR]\d+):\s*(\S+?)\s*=\s*(-?\d+)", line.strip()):
            settings[m[2]] = Setting(m[1], m[2], int(m[3]), *R_LIMITS.get(m[2], ()))
    registers = [int(s.register[1:]) for s in settings.values() if s.register[0] == "S"]
    if not registers or registers != list(range(len(registers))):
        raise RadioError("The settings came back incomplete. Try again.")
    for line in limits:
        m = re.fullmatch(r"(S\d+):(.+)\(\w\)\[(\d+)\.\.(\d+)\]=\d+(?:\{(.*)\})?", line.strip())
        if m and m[2] in settings and settings[m[2]].register == m[1]:
            s = settings[m[2]]
            s.low, s.high = int(m[3]), int(m[4])
            s.choices = read_choices(s.low, s.high, m[5])
    if not limits and "MANCHESTER" in settings:
        for name, (low, high, *choices) in DATASHEET.items():
            if s := settings.get(name):
                s.low, s.high = low, high
                s.choices = {n: "" for n in choices[0]} if choices else None
    return settings


class Radio:
    """A radio in command mode. Leaves command mode on exit, so telemetry resumes."""

    def __init__(self, port: str, baud: int | None = None, remote: bool = False):
        self.prefix = "RT" if remote else "AT"
        self.remote = remote
        self.commanding = False
        try:
            self.serial = serial.Serial(port, baud or BAUDS[0], timeout=0.05, write_timeout=5,
                                        exclusive=True)
        except serial.SerialException as error:
            raise RadioError(f"Cannot open {port}. Is the radio plugged in, and QGroundControl "
                             f"closed?\n  {error}") from None
        try:
            self.enter([baud] if baud else BAUDS)
        except BaseException:
            self.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self) -> None:
        try:
            if self.commanding:
                self.serial.write(b"ATO\r\n")
                self.serial.flush()
        except serial.SerialException:
            pass  # unplugged
        self.serial.close()

    def listen(self, wait: float, quiet: float = QUIET, limit: float = 8) -> bytes:
        """Read until it goes quiet, or for `wait` seconds if nothing comes."""
        start = last = time.monotonic()
        data = b""
        while (now := time.monotonic()) - start < limit:
            if new := self.serial.read(4096):
                data, last = data + new, time.monotonic()
            elif now - last > (quiet if data else wait):
                break
        return data

    def enter(self, bauds) -> None:
        for baud in bauds:
            self.serial.baudrate = baud
            time.sleep(GUARD)
            self.serial.reset_input_buffer()
            for _ in range(3):  # the manual asks for gaps between them
                self.serial.write(b"+")
                time.sleep(0.05)
            self.listen(GUARD + 0.8, limit=GUARD + 2)
            self.commanding = True  # maybe: from here on, leave with ATO
            # The first line end clears the +++ if the radio was already in command mode.
            self.serial.write(b"\r\n")
            self.listen(0.2, limit=1)
            if any("SiK" in line for line in self.ask("ATI")):
                return
        self.commanding = False
        raise RadioError(f"No radio answered at {', '.join(map(str, bauds))} baud. "
                         "Check its power and cable.")

    def ask(self, command: str) -> list[str]:
        """Send a command and return the lines after its echo."""
        remote = command.startswith("RT")
        self.serial.reset_input_buffer()
        self.serial.write(command.encode() + b"\r\n")
        reply = self.listen(4 if remote else 1.5, quiet=1 if remote else QUIET)
        _, echo, rest = reply.decode("ascii", "replace").partition(command)
        return [line.strip() for line in rest.splitlines() if line.strip()] if echo else []

    def query(self, rest: str) -> list[str]:
        """An information command for the chosen radio; [] if it does not know it."""
        lines = self.ask(self.prefix + rest)
        return [] if any(line.startswith("ERROR") for line in lines) else lines

    def order(self, rest: str) -> None:
        lines = self.ask(self.prefix + rest)
        if "OK" not in lines:
            raise RadioError(f"The radio refused {self.prefix}{rest}: {' '.join(lines) or 'no answer'}")

    def version(self) -> str:
        lines = self.query("I")
        if not lines:
            raise RadioError("The other radio did not answer. Is it powered, in range and linked?"
                             if self.remote else "The radio stopped answering.")
        return lines[0]

    def settings(self) -> dict[str, Setting]:
        return parse(self.query("I5"), self.query("I5?"))

    def reboot(self) -> None:
        self.serial.write(f"{self.prefix}Z\r\n".encode())
        self.serial.flush()
        if not self.remote:
            self.commanding = False
        time.sleep(2)


def spelled(name: str, settings: dict[str, Setting]) -> str:
    """The radio's own spelling of a name typed in any case."""
    name = name.strip()
    return next((known for known in settings if known.upper() == name.upper()), name.upper())


def requested(pairs: list[str], settings: dict[str, Setting]) -> dict[str, int]:
    """Turn NAME=VALUE words into numbers. A choice's name works too: ECC=on."""
    wanted = {}
    for pair in pairs:
        name, equals, text = pair.partition("=")
        name = spelled(name, settings)
        if not equals or not text.strip():
            raise RadioError(f"{pair}: expected NAME=VALUE")
        if name in wanted:
            raise RadioError(f"{name} is given twice")
        text = text.strip()
        if re.fullmatch(r"-?\d+", text):
            wanted[name] = int(text)
            continue
        choices = settings[name].choices or {} if name in settings else {}
        match = [v for v, label in choices.items() if label.lower() == text.lower()]
        if name in settings and not match:
            raise RadioError(f"{name}: {text} is not one of {settings[name].allowed()}")
        wanted[name] = match[0] if match else 0  # unknown names are reported by changes()
    return wanted


def read_file(path: Path, settings: dict[str, Setting]) -> dict[str, int]:
    try:
        loaded = params.load(path)
    except (OSError, ValueError) as error:
        raise RadioError(str(error)) from None
    if odd := [name for name, value in loaded.items() if not value.is_integer()]:
        raise RadioError(f"{path}: not a whole number: {', '.join(odd)}")
    if not loaded:
        raise RadioError(f"{path}: no settings in it")
    return {spelled(name, settings): int(value) for name, value in loaded.items()}


def changes(settings: dict[str, Setting], wanted: dict[str, int]) -> dict[str, int]:
    """What differs, in a safe order. Raises if any of it is not allowed."""
    problems = []
    different = {}
    for name, value in wanted.items():
        if name not in settings:
            problems.append(f"{name}: this radio has no such setting")
        elif value != settings[name].value:
            different[name] = value
            if problem := settings[name].problem(value):
                problems.append(problem)
    after = {name: different.get(name, s.value) for name, s in settings.items()}
    if different and after.get("MIN_FREQ", 0) >= after.get("MAX_FREQ", 1):
        problems.append("MIN_FREQ must be below MAX_FREQ")
    if problems:
        raise RadioError("Nothing changed:\n  " + "\n  ".join(problems))
    # Datasheet: raise NODECOUNT before giving a bigger NODEID or NODEDESTINATION.
    return dict(sorted(different.items(), key=lambda item: item[0] != "NODECOUNT"))


def apply(radio: Radio, settings: dict[str, Setting], different: dict[str, int]) -> None:
    """Write, check, store and restart. If any step fails before storing, nothing is kept."""
    try:
        for name, value in different.items():
            radio.order(f"{settings[name].register}={value}")
        now = radio.settings()
        wrong = [name for name, value in different.items() if name not in now or now[name].value != value]
        if wrong:
            raise RadioError(f"The radio did not take: {', '.join(wrong)}")
    except BaseException as error:
        radio.reboot()  # unsaved changes are lost on restart
        if isinstance(error, RadioError):
            raise RadioError(f"{error}\nNothing was stored; the radio was told to restart with its "
                             "old settings.") from None
        raise
    radio.order("&W")
    radio.reboot()


def show(settings: dict[str, Setting]) -> None:
    rows = [(s.register, s.name, str(s.value), "both" if s.name in BOTH_ENDS else "", s.allowed())
            for s in settings.values()]
    rows.insert(0, ("", "Setting", "Value", "Ends", "Allowed"))
    widths = [max(len(row[i]) for row in rows) for i in range(4)]
    for a, name, value, ends, allowed in rows:
        print(f"{a:<{widths[0]}}  {name:<{widths[1]}}  {value:>{widths[2]}}  "
              f"{ends:<{widths[3]}}  {allowed}".rstrip())
    print("\nboth = must be the same on both radios")


def save(version: str, settings: dict[str, Setting], path: Path | None, remote: bool) -> Path:
    if path is None:
        FOLDER.mkdir(parents=True, exist_ok=True)
        path = FOLDER / time.strftime(f"{'remote' if remote else 'radio'}-%Y-%m-%d-%H%M%S.param")
    lines = [f"# {version}, saved {time.strftime('%Y-%m-%d %H:%M')}"]
    for s in settings.values():
        lines.append(f"{'' if s.writable else '# '}{s.name},{s.value}")
    if "ENCRYPTION_LEVEL" in settings and settings["ENCRYPTION_LEVEL"].value:
        lines.insert(1, "# Encryption is on. Its key is not in this file.")
    try:
        with open(path, "x") as file:
            file.write("\n".join(lines) + "\n")
    except FileExistsError:
        raise RadioError(f"{path} already exists. Choose another name.") from None
    except OSError as error:
        raise RadioError(str(error)) from None
    return path


def write(args, radio: Radio, settings: dict[str, Setting]) -> None:
    if args.action == "set":
        wanted = requested(args.settings, settings)
    else:
        wanted = read_file(args.file, settings)
    different = changes(settings, wanted)
    if not different:
        print("Already set; nothing to change.")
        return
    for name, value in different.items():
        print(f"  {name}: {settings[name].value} -> {value}")
    shared = [name for name in different if name in BOTH_ENDS]
    if shared:
        print(f"The radios lose each other until both have the same {', '.join(shared)}.")
        print("Now change the local one the same way." if args.remote else
              "If the other radio is not changed yet and you cannot plug it in, stop and do it "
              "first with --remote.")
    if "ENCRYPTION_LEVEL" in different:
        print("This tool does not set the encryption key; both radios need the same one (AT&E).")
    if "SERIAL_SPEED" in different:
        print("Whatever is plugged into this radio must use the new serial speed too "
              "(Pixhawk: SERIAL1_BAUD).")
    if args.dry_run:
        print("Dry run: nothing changed.")
        return
    if not args.yes:
        try:
            answer = input("Write these and restart the radio? [y/N] ")
        except EOFError:
            answer = ""
        if answer.strip().lower() not in ("y", "yes"):
            raise RadioError("Nothing changed.")
    apply(radio, settings, different)
    if args.remote and shared:
        print("Stored on the other radio. It cannot be checked until this one matches.")
        return
    if args.remote:
        time.sleep(5)  # restart and find each other again
        check = radio.settings()
    else:
        baud = radio.serial.baudrate
        if "SERIAL_SPEED" in different:
            label = (settings["SERIAL_SPEED"].choices or {}).get(different["SERIAL_SPEED"])
            baud = int(label) if label else None  # None: try them all
        radio.close()
        with Radio(args.port, baud) as again:
            check = again.settings()
    wrong = [name for name, value in different.items() if name not in check or check[name].value != value]
    if wrong:
        raise RadioError(f"After restarting, these did not hold: {', '.join(wrong)}")
    print("Stored, and checked after a restart.")


def main(argv: list[str] | None = None) -> None:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--port", default=argparse.SUPPRESS, help=f"default: {RADIO}")
    common.add_argument("--baud", type=int, default=argparse.SUPPRESS,
                        help="default: 57600, then other common speeds")
    common.add_argument("--remote", action="store_true", default=argparse.SUPPRESS,
                        help="the radio at the other end of the link")
    changing = argparse.ArgumentParser(add_help=False)
    changing.add_argument("--dry-run", action="store_true", help="only show what would change")
    changing.add_argument("--yes", action="store_true", help="do not ask before writing")
    parser = argparse.ArgumentParser(prog="./mb radio", description=__doc__, parents=[common],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    actions = parser.add_subparsers(dest="action")
    actions.add_parser("show", parents=[common], help="show all settings (the default)")
    p = actions.add_parser("set", parents=[common, changing], help="change settings")
    p.add_argument("settings", nargs="+", metavar="NAME=VALUE")
    p = actions.add_parser("save", parents=[common], help="save all settings to a file")
    p.add_argument("file", nargs="?", type=Path)
    p = actions.add_parser("load", parents=[common, changing], help="write a saved file to the radio")
    p.add_argument("file", type=Path)
    args = parser.parse_args(argv)
    for name, default in ("port", RADIO), ("baud", None), ("remote", False):
        if not hasattr(args, name):
            setattr(args, name, default)

    try:
        with Radio(args.port, args.baud, args.remote) as radio:
            version, settings = radio.version(), radio.settings()
            print(f"{version} ({'other end of the link' if args.remote else args.port})")
            if args.action in ("set", "load"):
                write(args, radio, settings)
            elif args.action == "save":
                print("saved", save(version, settings, args.file, args.remote))
            else:
                show(settings)
                if link := radio.query("I7"):
                    print("\n".join(link))
    except (RadioError, serial.SerialException) as error:
        raise SystemExit(str(error)) from None


if __name__ == "__main__":
    main()
