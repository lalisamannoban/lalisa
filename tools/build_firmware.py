"""Build and verify both STM32 firmwares with Keil ?Vision."""

import argparse
import locale
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
ARTIFACTS = ROOT / "build" / "firmware"
PROJECTS = {
    "master": "SoftCode/FS02-00-010_V4.0/MDK-ARM/FS02-00-010_V4.0.uvprojx",
    "slave": "SoftCode/FS02-01-021_V4.0/MDK-ARM/FS02-01-021.uvprojx",
}
SUMMARY = re.compile(r"(\d+)\s+Error\(s\),\s*(\d+)\s+Warning\(s\)", re.IGNORECASE)
PROGRAM_SIZE = re.compile(
    r"Program Size:\s*Code=(\d+)\s+RO-data=(\d+)\s+RW-data=(\d+)\s+ZI-data=(\d+)\b",
    re.IGNORECASE,
)

MAP_TOTALS = re.compile(
    r"^\s*(\d+)\s+\d+\s+(\d+)\s+(\d+)\s+(\d+)\s+\d+\s+Grand Totals\s*$",
    re.MULTILINE,
)


def outputs(project):
    settings = ET.parse(project).find("./Targets/Target/TargetOption/TargetCommonOption")
    if settings is None:
        raise ValueError(f"Missing target settings in {project}")
    directory = settings.findtext("OutputDirectory")
    name = settings.findtext("OutputName")
    if not directory or not name or settings.findtext("CreateHexFile") != "1":
        raise ValueError(f"Missing output or HEX configuration in {project}")
    base = project.parent / directory.replace("\\", "/")
    return base / f"{name}.axf", base / f"{name}.hex"


def read_log(path):
    data = path.read_bytes()
    if data.startswith((b"\xff\xfe", b"\xfe\xff")):
        return data.decode("utf-16")
    try:
        return data.decode("utf-8-sig")
    except UnicodeDecodeError:
        return data.decode(locale.getpreferredencoding(False), errors="replace")


def check_hex(path):
    has_data = False
    has_eof = False
    for number, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        if not line.strip():
            continue
        if has_eof or not line.startswith(":"):
            raise ValueError(f"{path}:{number}: invalid Intel HEX record")
        record = bytes.fromhex(line[1:])
        if len(record) < 5 or len(record) != record[0] + 5 or sum(record) & 0xFF:
            raise ValueError(f"{path}:{number}: invalid Intel HEX length or checksum")
        if record[3] == 0 and record[0] != 0:
            has_data = True
        if record[3] == 1:
            has_eof = record[0:4] == b"\x00\x00\x00\x01"
            if not has_eof:
                raise ValueError(f"{path}:{number}: invalid Intel HEX EOF")
    if not has_data or not has_eof:
        raise ValueError(f"{path}: missing data or EOF record")


def check_axf(path):
    with path.open("rb") as stream:
        header = stream.read(52)
    if (
        len(header) != 52
        or header[:6] != b"\x7fELF\x01\x01"
        or header[16:20] != b"\x02\x00\x28\x00"
        or path.stat().st_size <= 52
    ):
        raise ValueError(f"{path}: expected an executable ARM ELF32 AXF")


def timestamp(path):
    return path.stat().st_mtime_ns if path.is_file() else None


def build(board, uv4, rebuild):
    project = ROOT / PROJECTS[board]
    axf, hex_file = outputs(project)
    before = {path: timestamp(path) for path in (axf, hex_file)}
    log = ARTIFACTS / (f"{board}.log" if rebuild else f"{board}-build.log")
    log.unlink(missing_ok=True)
    print(f"[{board}] {'Rebuild' if rebuild else 'Build'} {project.name}", flush=True)
    process = subprocess.run(
        [str(uv4), "-r" if rebuild else "-b", str(project), "-o", str(log)],
        cwd=project.parent,
        timeout=600,
        check=False,
    )
    if not log.is_file():
        raise ValueError(f"Keil exited with code {process.returncode} without writing {log}")
    content = read_log(log)
    summaries = SUMMARY.findall(content)
    sizes = PROGRAM_SIZE.findall(content)
    if process.returncode not in (0, 1) or not summaries or any(int(err) for err, _ in summaries):
        print(content.rstrip(), flush=True)
        raise ValueError(f"Keil build failed (exit {process.returncode}). See {log}")
    if not sizes and not rebuild and timestamp(axf) == before[axf]:
        # An up-to-date Keil target skips the linker and omits Program Size.
        # Use the existing link map for the same uncompressed size figures.
        link_map = axf.with_suffix(".map")
        if link_map.is_file():
            sizes = MAP_TOTALS.findall(read_log(link_map))
    if not sizes:
        raise ValueError(f"Keil did not report Program Size. See {log}")
    for path, previous in before.items():
        current = timestamp(path)
        if current is None or (rebuild and current == previous):
            raise ValueError(f"Keil did not generate a current {path.name}. See {log}")
    check_axf(axf)
    check_hex(hex_file)
    dest = ARTIFACTS / hex_file.name
    shutil.copy2(hex_file, dest)
    code, ro, rw, zi = map(int, sizes[-1])
    print(f"[{board}] 0 Error(s), {summaries[-1][1]} Warning(s)")
    print(f"[{board}] Flash {code + ro + rw:,} B, RAM {rw + zi:,} B "
          f"(Code={code}, RO-data={ro}, RW-data={rw}, ZI-data={zi})")
    print(f"[{board}] AXF {axf.relative_to(ROOT)}")
    print(f"[{board}] HEX {dest.relative_to(ROOT)}")
    print(f"[{board}] log {log.relative_to(ROOT)}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=("master", "slave", "all"), default="all")
    parser.add_argument("--uv4", type=Path, default=Path("D:/keil5/UV4/UV4.exe"))
    parser.add_argument("--rebuild", action="store_true")
    args = parser.parse_args()
    uv4 = args.uv4.resolve()
    if not uv4.is_file():
        parser.error(f"Keil executable was not found: {uv4}")
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    selected = PROJECTS if args.board == "all" else (args.board,)
    failed = []
    for board in selected:
        try:
            build(board, uv4, args.rebuild)
        except (OSError, ValueError, ET.ParseError, subprocess.TimeoutExpired) as exc:
            failed.append(board)
            print(f"[{board}] {exc}", flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
