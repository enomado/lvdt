#!/usr/bin/env python3
"""Сверяет переход возбуждения Separate в Renode, хостовом тесте и adc-replay."""
import argparse
import csv
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from run_dma_loss import GDB_FRAMES, GDB_LAYOUT, build_lvdt, capture_adc, check_replay
from run_tim6_sampling import run_renode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from physical_firmware_study import INSIDE_PERIOD_STEP_OFFSETS, excitation_step_fixture


PREFIX = "LVDT DRIVE STEP"
HOST_TEST = "physical_excitation_step_inside_window_advances_state_and_drives_agc"

GDB_PGA = """
resource = gdb.parse_and_eval("'lvdt::app::__rtic_internal_local_resource_pga'")
pga = member((int(resource.address), resource.type), "__0", "value", "value", "value")
gains = [member(pga, name) for name in ("gain_a", "gain_b")]
for address, gain in gains:
    codes = {field.name.rsplit("::", 1)[-1]: field.enumval for field in gain.fields()}
    if gain.sizeof != 1 or (codes["X2"], codes["X4"]) != (0, 1):
        raise gdb.GdbError("Неожиданное представление PgaGain")
print(*(address for address, _ in gains))
"""


def host_frames(root, scenarios):
    output = subprocess.check_output([
        "cargo", "test", "--locked", "--target", "host-tuple", "--test", "physical_firmware",
        "--", HOST_TEST, "--exact", "--nocapture",
    ], cwd=root, text=True)
    expected = {(change, offset, block) for change, offset, fresh in scenarios for block in (66, fresh)}
    frames = {}
    prefix = "DRIVE STEP "
    for line in output.splitlines():
        if line.startswith(prefix):
            change, offset, block, a, b, wa, wb, ai, aq, bi, bq, reading = line.removeprefix(prefix).split(maxsplit=11)
            key = int(change), float(offset), int(block)
            if key not in expected:
                continue
            frames[key] = (
                (int(a), int(b)), (int(wa), int(wb)),
                {"a": {"i": int(ai), "q": int(aq)}, "b": {"i": int(bi), "q": int(bq)}}, reading,
            )
    if frames.keys() != expected:
        raise SystemExit(f"Кадры хостового сценария {sorted(frames)}, ожидались {sorted(expected)}")
    return frames


def check_scenario(lines, change, offset, fresh, reference, debugger, host):
    def records(kind):
        prefix = f"{PREFIX} {kind} "
        return [line.removeprefix(prefix) for line in lines if line.startswith(prefix)]

    frames, samples, expected = [], {}, []
    for record in records("FRAME"):
        block, wa, wb, dump = record.split()
        number = int(block)
        (a, b), writes, sample, reading = reference[change, offset, number]
        if (int(wa), int(wb)) != writes:
            raise SystemExit(f"Ступень №{change}, кадр №{block}: записи CSR {wa}/{wb}, ожидалось {writes}")
        ratio = float(reading.removeprefix("ratio=")) if reading.startswith("ratio=") else None
        frames.append((number, number, a, b, ratio, dump))
        samples[number] = sample
        expected.append(f"frame block={block} sequence={block} mode=Separate gain_a={a} gain_b={b} {reading}")
    if [frame[0] for frame in frames] != [66, fresh]:
        raise SystemExit(f"Ступень №{change}: ожидались снимки кадров №66 и №{fresh}")

    check_frames = f"frames = {frames!r}\nexpected_samples = {samples!r}\n" + GDB_FRAMES
    checked = subprocess.check_output([
        *debugger, "-ex", "set language rust", "-ex", f"python exec({check_frames!r})",
    ], text=True, timeout=30).splitlines()
    if checked != expected:
        raise SystemExit(f"Кадры Renode разошлись с хостовым тестом\n{checked}\n{expected}")
    capture = capture_adc(records("ADC BLOCK"), (), fresh)
    check_replay(host, capture, (), checked)
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inside-period", action="store_true",
                        help="сравнить две ступени между одними и теми же отсчётами блока №4")
    args = parser.parse_args()
    scenarios = (tuple((4, offset, 130) for offset in INSIDE_PERIOD_STEP_OFFSETS)
                 if args.inside_period else ((4, 0., 130), (29, 0., 132)))
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    gdb = os.environ.get("GDB", "gdb")
    elf = build_lvdt(root, "thumbv7em-none-eabihf")
    debugger = [gdb, "-nx", "-batch", "-iex", "set auto-load off", elf]
    layout = subprocess.check_output([
        *debugger, "-ex", f"python exec({(GDB_LAYOUT + GDB_PGA)!r})",
    ], cwd=root, text=True, timeout=30)
    layout = " ".join(str(int(value)) for value in layout.split())
    reference = host_frames(root, scenarios)
    host = build_lvdt(root, "host-tuple")

    with TemporaryDirectory(prefix="lvdt-drive-step-") as tmp:
        path = Path(tmp) / "periods.csv"
        for change, offset, fresh in scenarios:
            _, (fixed_a, fixed_b), periods = excitation_step_fixture("separate", offset)
            with path.open("w", newline="") as stream:
                # PGA и квантование зависят от CSR и выполняются в мониторе Renode.
                csv.writer(stream).writerows((a * fixed_a, b * fixed_b) for period in periods for a, b in period)
            passed, lines = run_renode(renode, here, elf, "drive_step",
                                      f' "{layout}" "{path}" {change} {fresh}', PREFIX)
            checked = check_scenario(lines, change, offset, fresh, reference, debugger, host)
            print(passed + (f", смещение {offset:g} интервала ADC" if offset else ""))
            print("\n".join(checked))


if __name__ == "__main__":
    main()
