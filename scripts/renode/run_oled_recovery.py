#!/usr/bin/env python3
"""Проверяет два NACK и зависания BUSY и TXIS на штатном ARM ELF в Renode."""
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
    setup = (
        'logLevel 2; mach create "lvdt_oled"; '
        # Квант короче периода SysTick, чтобы при WFI тики не сливались.
        'emulation SetGlobalQuantum "0.0001"; '
        f'machine LoadPlatformDescription "{here / "lvdt.repl"}"; '
        f'machine PyDevFromFile "{here / "oled_i2c.py"}" 0x40005400 0x400 true "i2c1"; '
        f'sysbus LoadELF "{elf}"; sysbus.cpu VectorTableOffset 0x08000000; '
        f'include "{here / "dma_loss.py"}"; '
        f'include "{here / "oled_recovery.py"}"; '
    )
    # Номера команд соответствуют NACK_START, HOLD_BUSY и HOLD_TXIS в модели.
    for case, fault in (("NACK", 1), ("BUSY", 10), ("TXIS", 11)):
        command = setup + f'run_oled_recovery {address} {size} {status} {phase} {fault}; quit'
        try:
            result = subprocess.run([
                renode, "--disable-gui", "--console", "--plain", "-e", command,
            ], cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=90)
        except subprocess.TimeoutExpired as error:
            print((error.stdout or b"").decode(errors="replace"))
            raise SystemExit(f"Сценарий OLED {case} в Renode не завершился за 90 с") from None

        prefix = f"LVDT OLED RECOVERY PASS {case} "
        passed = [line.strip() for line in result.stdout.splitlines() if line.strip().startswith(prefix)]
        if result.returncode or len(passed) != 1:
            print(result.stdout)
            raise SystemExit(f"Сценарий восстановления OLED {case} в Renode не прошёл")
        print(passed[0])


if __name__ == "__main__":
    main()
