#!/usr/bin/env python3
"""Проверяет пословную работу связки TIM6, DAC и ADC на штатном ELF."""
import os
from pathlib import Path
import subprocess

from run_dma_loss import build_lvdt


def main():
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    elf = build_lvdt(root, "thumbv7em-none-eabihf")
    command = (
        'logLevel 2; mach create "lvdt_tim6"; '
        f'machine LoadPlatformDescription "{here / "dma_loss.repl"}"; '
        f'sysbus LoadELF "{elf}"; sysbus.cpu VectorTableOffset 0x08000000; '
        f'include "{here / "dma_loss.py"}"; '
        f'include "{here / "tim6_sampling.py"}"; '
        'run_tim6_sampling; quit'
    )
    result = subprocess.run([
        renode, "--disable-gui", "--console", "--plain", "-e", command,
    ], cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    passed = [line.strip() for line in result.stdout.splitlines()
              if line.strip().startswith("LVDT TIM6 SAMPLING PASS ")]
    if result.returncode or len(passed) != 1:
        print(result.stdout)
        raise SystemExit("Сценарий связанного запуска в Renode не прошёл")
    print(passed[0])


if __name__ == "__main__":
    main()
