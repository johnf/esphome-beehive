"""Run clang-tidy over bee_audio with the flags of the real ESP32-S3 build.

Adapted from ESPHome's script/clang-tidy, keeping only the Xtensa target.
"""

import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent
BIN = Path(sys.executable).parent
CONFIG = "example.yaml"
SOURCES = sorted((ROOT / "components" / "bee_audio").glob("*.cpp"))

OMIT_FLAGS = {
    "-fipa-pta",
    "-fstrict-volatile-bitfields",
    "-mlongcalls",
    "-mtext-section-literals",
    "-mdisable-hardware-atomics",
    "-fno-tree-switch-conversion",
    "-freorder-blocks",
    "-fno-jump-tables",
    "-fno-shrink-wrap",
    "-mno-target-align",
}


def load_idedata():
    if not (ROOT / "secrets.yaml").exists():
        sys.exit(
            "clang-tidy needs a secrets.yaml with wifi_ssid and wifi_password (dummy values are fine)"
        )
    result = subprocess.run(
        [BIN / "esphome", "idedata", CONFIG],
        cwd=ROOT,
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        print(result.stderr, file=sys.stderr)
        sys.exit(f"esphome idedata failed; run `esphome compile {CONFIG}` first")
    return json.loads(result.stdout)


def compiler_flags(idedata):
    # clang has no ESP32 Xtensa core config, so parse as 32-bit and pretend to be Xtensa.
    flags = [
        "-m32",
        "-U__i386__",
        "-U__x86_64__",
        "-D__XTENSA__",
        "-D__XTENSA_EL__",
        "-D_LIBC",
    ]
    flags += [
        "-nostdinc++",
        "-nostdinc",
        "-DCLANG_TIDY",
        "-D_GLIBCXX_HAVE_TLS",
        "-Ddeprecated(x)=",
    ]

    cxx_flags = iter(idedata["cxx_flags"])
    for flag in cxx_flags:
        if flag == "-include":
            next(cxx_flags)
        elif not (
            flag in OMIT_FLAGS
            or flag.startswith(("-Werror", "-std=", "-mtune=esp", "-specs="))
        ):
            flags.append(flag)
    flags.append("-std=gnu++20")
    flags += [f"-D{define}" for define in idedata["defines"]]

    toolchain_dir = str(Path(idedata["cxx_path"]).parent.parent)
    for directory in idedata["includes"]["toolchain"]:
        if directory.startswith(toolchain_dir) and "picolibc" not in directory:
            flags += ["-isystem", directory]
    for directory in idedata["includes"]["build"]:
        flags += ["-isystem", directory]
    return flags


def main():
    flags = compiler_flags(load_idedata())
    result = subprocess.run(
        [
            BIN / "clang-tidy",
            "--quiet",
            f"--header-filter=^{ROOT}/components/",
            *map(str, SOURCES),
            "--",
            *flags,
        ],
        cwd=ROOT,
        check=False,
    )
    sys.exit(result.returncode)


if __name__ == "__main__":
    main()
