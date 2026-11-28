#!/usr/bin/env python3
"""Воспроизводит два отказа OLED на штатном ARM ELF в Renode."""
import os
from pathlib import Path
import subprocess

from run_dma_loss import GDB_MEMBER, build_lvdt


GDB_SCREEN = GDB_MEMBER + """
resource = gdb.parse_and_eval("'lvdt::app::__rtic_internal_shared_resource_screen_mode'")
address, ty = member((int(resource.address), resource.type), "__0", "value", "value", "value")
modes = {field.name.rsplit("::", 1)[-1]: field.enumval for field in ty.fields()}
print(address, ty.sizeof, modes["Status"], modes["Phase"])
"""


def main():
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    gdb = os.environ.get("GDB", "gdb")
    elf = build_lvdt(root, "thumbv7em-none-eabihf")
    layout = subprocess.check_output([
        gdb, "-nx", "-batch", "-iex", "set auto-load off", elf,
        "-ex", f"python exec({GDB_SCREEN!r})",
    ], cwd=root, text=True, timeout=30)
    address, size, status, phase = map(int, layout.split())
    command = (
        'logLevel 2; mach create "lvdt_oled"; '
        # Квант короче периода SysTick, чтобы при WFI тики не сливались.
        'emulation SetGlobalQuantum "0.0001"; '
        f'machine LoadPlatformDescription "{here / "lvdt.repl"}"; '
        f'machine PyDevFromFile "{here / "oled_i2c.py"}" 0x40005400 0x400 true "i2c1"; '
        f'sysbus LoadELF "{elf}"; sysbus.cpu VectorTableOffset 0x08000000; '
        f'include "{here / "dma_loss.py"}"; '
        f'include "{here / "oled_recovery.py"}"; '
        f'run_oled_recovery {address} {size} {status} {phase}; quit'
    )
    try:
        result = subprocess.run([
            renode, "--disable-gui", "--console", "--plain", "-e", command,
        ], cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=90)
    except subprocess.TimeoutExpired as error:
        print((error.stdout or b"").decode(errors="replace"))
        raise SystemExit("Сценарий OLED в Renode не завершился за 90 с") from None

    lines = result.stdout.splitlines()
    passed = [line.strip() for line in lines if line.strip().startswith("LVDT OLED RECOVERY PASS")]
    if result.returncode or len(passed) != 1:
        print(result.stdout)
        raise SystemExit("Сценарий восстановления OLED в Renode не прошёл")
    print(passed[0])


if __name__ == "__main__":
    main()
