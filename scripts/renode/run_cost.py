#!/usr/bin/env python3
"""Build and run the ARM bench. Fail on panic, timeout or missing completion."""
import os
from pathlib import Path
import subprocess


def main():
    root = Path(__file__).resolve().parents[2]
    here = Path(__file__).resolve().parent
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    subprocess.run([
        "cargo", "build", "--example", "cost", "--release", "--locked",
        "--target", "thumbv7em-none-eabihf",
    ], cwd=root, check=True)
    target = Path(os.environ.get("CARGO_TARGET_DIR", root / "target"))
    if not target.is_absolute():
        target = root / target
    elf = target / "thumbv7em-none-eabihf/release/examples/cost"
    command = (f'$bin=@{elf}; $dwt=@{here / "dwt.repl"}; '
               f'include @{here / "cost.resc"}; emulation RunFor "3"; quit')
    result = subprocess.run([
        renode, "--disable-gui", "--console", "--plain", "-e", command,
    ], cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
    lines = [line.split("cpu.semihosting.console:", 1)[1].split("] ", 1)[-1]
             for line in result.stdout.splitlines()
             if "cpu.semihosting.console:" in line]
    print("\n".join(lines))
    if result.returncode or "LVDT COST PASS" not in lines or any("FAIL" in line for line in lines):
        print(result.stdout)
        raise SystemExit("Renode cost bench failed")


if __name__ == "__main__":
    main()
