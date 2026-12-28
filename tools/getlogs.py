"""Copy logs off the Pixhawk over USB: ./mb logs  (list)  or  ./mb logs 12 13  (download)"""
import sys
import time

from tools.board import USB, connect
from tools.params import ROOT

FOLDER = ROOT / "logs"


def entries(link) -> dict:
    target = link.target_system, link.target_component
    link.mav.log_request_list_send(*target, 0, 0xffff)
    found = {}
    while (m := link.recv_match(type="LOG_ENTRY", blocking=True, timeout=5)):
        if m.num_logs == 0:
            break
        found[m.id] = m
        if len(found) >= m.num_logs:
            break
    return found


def download(link, entry) -> str:
    target = link.target_system, link.target_component
    data, have = bytearray(entry.size), set()
    total = (entry.size + 89) // 90

    def request(first: int, count: int) -> None:
        link.mav.log_request_data_send(*target, entry.id, first * 90, count * 90)

    request(0, total)
    stalls = 0
    while len(have) < total:
        m = link.recv_match(type="LOG_DATA", blocking=True, timeout=1)
        if m and m.id == entry.id and m.count:
            data[m.ofs:m.ofs + m.count] = bytes(m.data[:m.count])
            have.add(m.ofs // 90)
            stalls = 0
            continue
        stalls += 1
        if stalls > 30:
            raise SystemExit(f"log {entry.id}: the Pixhawk stopped sending")
        first = next(i for i in range(total) if i not in have)  # fill the first gap
        end = first
        while end < total and end not in have and end - first < 2000:
            end += 1
        request(first, end - first)
    link.mav.log_request_end_send(*target)
    FOLDER.mkdir(exist_ok=True)
    path = FOLDER / f"log{entry.id:04d}.BIN"
    path.write_bytes(data)
    return str(path.relative_to(ROOT))


def main() -> None:
    link = connect(USB)
    found = entries(link)
    if len(sys.argv) == 1:
        for n, e in sorted(found.items()):
            when = time.strftime("%b %d %H:%M", time.localtime(e.time_utc)) if e.time_utc else "?"
            print(f"log {n:4d}  {when}  {e.size / 1e6:7.1f} MB")
        return
    for n in map(int, sys.argv[1:]):
        start = time.monotonic()
        path = download(link, found[n])
        print(f"{path}  {found[n].size / 1e6:.1f} MB in {time.monotonic() - start:.0f} s", flush=True)


if __name__ == "__main__":
    main()
