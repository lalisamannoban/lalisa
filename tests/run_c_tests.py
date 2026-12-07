"""Compile and run the firmware C99 regression suites."""

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path


MINGW_FALLBACK = Path("D:/workspace/yuanma-main/build/windows-sdk/Tools/mingw810_32/bin/gcc.exe")
RPC = "Shared/protocol/rpc.c"
CLIENT = "Shared/protocol/client.c"
BOARD_STATE = "Shared/control/board_state.c"
MASTER_DRIVERS = "SoftCode/FS02-00-010_V4.0/Drivers_Ext"
SUITES = {
    "commands": [],
    "rpc": [RPC],
    "client": [RPC, CLIENT],
    "board_state": [BOARD_STATE],
    "can_link": ["-Itests/fakes", RPC, CLIENT, BOARD_STATE, "Shared/stm32/can_link.c"],
    "leadshine_x": ["-Itests/fakes", "-IShared/protocol", "-IShared/stm32",
                    f"-I{MASTER_DRIVERS}", "Shared/stm32/motion_axis.c",
                    f"{MASTER_DRIVERS}/leadshine_x.c"],
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", help="host C compiler name or path")
    args = parser.parse_args()
    if args.compiler:
        compiler = shutil.which(args.compiler)
        if not compiler and Path(args.compiler).is_file():
            compiler = args.compiler
    else:
        compiler = shutil.which("gcc")
        if not compiler and MINGW_FALLBACK.is_file():
            compiler = str(MINGW_FALLBACK)
    if not compiler:
        parser.error("C compiler not found. Specify its path with --compiler.")

    compiler = Path(compiler).absolute()
    # MinGW's cc1 and linker load DLLs from the compiler's bin directory.
    env = os.environ.copy()
    env["PATH"] = str(compiler.parent) + os.pathsep + env.get("PATH", "")
    root = Path(__file__).resolve().parent.parent
    print(f"Compiler: {compiler}", flush=True)
    with tempfile.TemporaryDirectory(prefix="fusang-c99-") as directory:
        for name, sources in SUITES.items():
            executable = Path(directory) / f"test_{name}.exe"
            command = [
                compiler, "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2",
                *sources, f"tests/test_{name}.c", "-o", str(executable),
            ]
            compiled = subprocess.run(command, cwd=root, env=env, capture_output=True,
                                      text=True, errors="replace")
            if compiled.returncode or compiled.stderr:
                if compiled.stdout:
                    print(compiled.stdout, end="")
                if compiled.stderr:
                    print(compiled.stderr, end="")
                reason = f"exit code {compiled.returncode}" if compiled.returncode else "diagnostics"
                raise SystemExit(f"test_{name}: compiler reported {reason}")
            subprocess.run([str(executable)], cwd=root, env=env, check=True)
            print(f"PASS test_{name}", flush=True)
    print(f"{len(SUITES)}/{len(SUITES)} C99 suites passed, 0 warnings, 0 errors", flush=True)


if __name__ == "__main__":
    main()
