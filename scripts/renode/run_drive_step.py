#!/usr/bin/env python3
"""Сверяет переход возбуждения Separate в Renode, хостовом тесте и adc-replay."""
import csv
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from run_dma_loss import GDB_FRAMES, GDB_LAYOUT, build_lvdt, capture_adc, check_replay
from run_tim6_sampling import run_renode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from physical_firmware_study import excitation_step_fixture


PREFIX = "LVDT DRIVE STEP"
SCENARIOS = ((4, 130), (29, 132))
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


def host_frames(root):
    output = subprocess.check_output([
        "cargo", "test", "--locked", "--target", "host-tuple", "--test", "physical_firmware",
        "--", HOST_TEST, "--exact", "--nocapture",
    ], cwd=root, text=True)
    frames = {}
    prefix = "DRIVE STEP "
    for line in output.splitlines():
        if line.startswith(prefix):
            change, block, a, b, wa, wb, ai, aq, bi, bq, reading = line.removeprefix(prefix).split(maxsplit=10)
            frames[int(change), int(block)] = (
                (int(a), int(b)), (int(wa), int(wb)),
                {"a": {"i": int(ai), "q": int(aq)}, "b": {"i": int(bi), "q": int(bq)}}, reading,
            )
    expected = {(change, block) for change, fresh in SCENARIOS for block in (66, fresh)}
    if frames.keys() != expected:
        raise SystemExit(f"Кадры хостового сценария {sorted(frames)}, ожидались {sorted(expected)}")
    return frames


def check_scenario(lines, change, fresh, reference, debugger, host):
    def records(kind):
        prefix = f"{PREFIX} {kind} "
        return [line.removeprefix(prefix) for line in lines if line.startswith(prefix)]

    frames, samples, expected = [], {}, []
    for record in records("FRAME"):
        block, wa, wb, dump = record.split()
        number = int(block)
        (a, b), writes, sample, reading = reference[change, number]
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
    reference = host_frames(root)
    host = build_lvdt(root, "host-tuple")

    _, (fixed_a, fixed_b), periods = excitation_step_fixture("separate")
    with TemporaryDirectory(prefix="lvdt-drive-step-") as tmp:
        path = Path(tmp) / "periods.csv"
        with path.open("w", newline="") as stream:
            # Применяем только постоянные коэффициенты входов. PGA и
            # квантование зависят от CSR и выполняются в мониторе Renode.
            csv.writer(stream).writerows((a * fixed_a, b * fixed_b) for period in periods for a, b in period)
        for change, fresh in SCENARIOS:
            passed, lines = run_renode(renode, here, elf, "drive_step",
                                      f' "{layout}" "{path}" {change} {fresh}', PREFIX)
            checked = check_scenario(lines, change, fresh, reference, debugger, host)
            print(passed)
            print("\n".join(checked))


if __name__ == "__main__":
    main()
