#!/usr/bin/env python3
"""Проверяет пословную работу TIM6, DAC и ADC и смену PGA на штатном ELF."""
import argparse
from math import pi, sin
import os
from pathlib import Path
import struct
import subprocess

from run_dma_loss import GDB_FRAMES, GDB_LAYOUT, build_lvdt, capture_adc, check_replay, decode_frame_dumps


def run_renode(renode, here, elf, scenario, arguments, prefix, dependencies=()):
    command = (
        f'logLevel 2; mach create "lvdt_{scenario}"; '
        f'machine LoadPlatformDescription "{here / "dma_loss.repl"}"; '
        f'sysbus LoadELF "{elf}"; '
        # Платформа без зеркала Flash по адресу 0. Восстанавливаем VTOR при сбросе.
        'macro reset "sysbus.cpu VectorTableOffset 0x08000000"; '
    )
    for script in ("dma_loss", *dependencies, scenario):
        command += f'include "{here / (script + ".py")}"; '
    command += f'run_{scenario}{arguments}; quit'
    try:
        result = subprocess.run([
            renode, "--disable-gui", "--console", "--plain", "-e", command,
        ], cwd=here.parents[1], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    except subprocess.TimeoutExpired as error:
        print((error.stdout or b"").decode(errors="replace"))
        raise SystemExit(f"Сценарий {scenario} в Renode не завершился за 60 с") from None
    lines = [line.strip() for line in result.stdout.splitlines()]
    passed = [line for line in lines if line.startswith(prefix + " PASS ")]
    if result.returncode or len(passed) != 1 or any(prefix + " FAIL" in line for line in lines):
        print("\n".join(line for line in lines if not line.startswith(prefix + " ADC BLOCK ")))
        raise SystemExit(f"Сценарий {scenario} в Renode не прошёл")
    return passed[0], lines


def project_period(data):
    words = list(struct.iter_unpack("<HH", bytes.fromhex(data)))
    length = 128
    if len(words) != length:
        raise SystemExit(f"Ожидалось {length} пар ADC, получено {len(words)}")
    sine = [round(2047 * sin(2 * pi * k / length)) for k in range(length)]
    cosine = sine[length // 4:] + sine[:length // 4]
    sample = {}
    for name, raw in zip(("a", "b"), zip(*words)):
        centered = [value - 2048 for value in raw]
        # Все 64 блока чистого окна повторяют этот период. Усреднение
        # сохраняет I/Q и суммы, а число касаний рельсов складывается.
        sample[name] = {
            "i": sum(x * s for x, s in zip(centered, sine)),
            "q": sum(x * c for x, c in zip(centered, cosine)),
        }
        sample[f"stats_{name}"] = {
            "abs_sum": sum(map(abs, centered)),
            "sq_sum": sum(x * x for x in centered),
            "sat_count": 64 * sum(x <= 2 or x >= 4093 for x in raw),
            "peak_abs": max(map(abs, centered)),
        }
    return sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path,
                        help="сохранить пословный захват PGA в формате --block-gains")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    elf = build_lvdt(root, "thumbv7em-none-eabihf")
    passed, _ = run_renode(renode, here, elf, "tim6_sampling", "", "LVDT TIM6 SAMPLING")
    print(passed)

    gdb = os.environ.get("GDB", "gdb")
    debugger = [gdb, "-nx", "-batch", "-iex", "set auto-load off", elf]
    layout = subprocess.check_output([
        *debugger, "-ex", f"python exec({GDB_LAYOUT!r})",
    ], cwd=root, text=True, timeout=30)
    layout = " ".join(str(int(value)) for value in layout.split())
    prefix = "LVDT TIM6 PGA"
    passed, lines = run_renode(renode, here, elf, "tim6_pga", f' "{layout}"', prefix,
                              dependencies=("tim6_sampling",))
    dumps = [line.removeprefix(prefix + " FRAME ").rsplit(maxsplit=1)
             for line in lines if line.startswith(prefix + " FRAME ")]
    frames = decode_frame_dumps([dump for dump, _ in dumps])
    expected_blocks = [66, 132, 196, 262, 326]
    blocks = [frame[0] for frame in frames]
    if blocks != expected_blocks:
        raise SystemExit(f"{prefix}: ожидались кадры {expected_blocks}, получены {blocks}")
    samples = {frame[0]: project_period(data) for frame, (_, data) in zip(frames, dumps)}
    check_frames = f"frames = {frames!r}\nexpected_samples = {samples!r}\n" + GDB_FRAMES
    checked = subprocess.check_output([
        *debugger, "-ex", "set language rust", "-ex", f"python exec({check_frames!r})",
    ], cwd=root, text=True, timeout=30).splitlines()
    costs = [line for line in lines if line.startswith(prefix + " IRQ INSTRUCTIONS ")]
    if len(costs) != 1:
        raise SystemExit(f"Ожидался один замер стоимости IRQ {prefix}")
    print(passed)
    print(" -> ".join(checked))
    print(costs[0])

    capture = capture_adc([line.removeprefix(prefix + " ADC BLOCK ") for line in lines
                           if line.startswith(prefix + " ADC BLOCK ")], (), frames[-1][0])
    host = build_lvdt(root, "host-tuple")
    check_replay(host, capture, (), checked)
    if args.capture is not None:
        args.capture.write_bytes(capture)
    print("LVDT TIM6 PGA REPLAY PASS (" + " -> ".join(map(str, blocks)) + ")")


if __name__ == "__main__":
    main()
