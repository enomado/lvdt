#!/usr/bin/env python3
"""Проверяет DMA и PGA штатного ARM ELF в Renode и сверяет захват с adc-replay."""
import argparse
import json
import os
from pathlib import Path
import struct
import subprocess


STOP_MESSAGE = "ADC DMA transfer error; acquisition stopped, reset required"


# GDB читает типы из DWARF того же ELF, который загрузит Renode.
GDB_MEMBER = """
def member(location, *path):
    address, ty = location
    for name in path:
        field = ty[name]
        address += field.bitpos // 8
        ty = field.type
    return address, ty
"""

GDB_LAYOUT = GDB_MEMBER + """
def discriminant(location):
    address, ty = location
    (tag,) = (field for field in ty.fields() if field.artificial)
    return address + tag.bitpos // 8, tag.type.sizeof

resource = gdb.parse_and_eval("'lvdt::app::__rtic_internal_shared_resource_latest'")
latest = member((int(resource.address), resource.type), "__0", "value", "value", "value")
frame = member(latest, "Some", "__0")
window = member(frame, "window")
sample = member(window, "sample")
print(*discriminant(latest), member(sample, "sequence")[0], member(sample, "a", "i")[0],
      member(sample, "b", "i")[0], frame[0], frame[1].sizeof)
"""

# Rust DWARF описывает упаковку Result и ElectricalReading в том же ELF.
# Имена вариантов проверяются по активному варианту в выводе GDB.
GDB_FRAMES = """
ty = gdb.lookup_type("lvdt::firmware::ReadoutFrame")
# Option может переиспользовать хвостовой padding ReadoutFrame.
fields_end = max(field.bitpos // 8 + field.type.sizeof for field in ty.fields())

def payload(value, variant):
    if not value.format_string(raw=True).startswith(f"{value.type}::{variant}("):
        raise gdb.GdbError(f"Ожидался {variant}, получено {value}")
    return value[variant]["__0"]

for block, sequence, a, b, expected_ratio, dump in frames:
    data = bytes.fromhex(dump)
    if not fields_end <= len(data) <= ty.sizeof:
        raise gdb.GdbError(f"Кадр {sequence}: неожиданный размер снимка {len(data)}")
    frame = gdb.Value(data.ljust(ty.sizeof, bytes(1)), ty)
    window = frame["window"]
    sample = window["sample"]
    actual_sequence = int(sample["sequence"])
    gains = tuple(2 << int(window[name]) for name in ("gain_a", "gain_b"))
    if (actual_sequence, gains) != (sequence, (a, b)):
        raise gdb.GdbError(f"Кадр {actual_sequence}, пара {gains}, ожидался кадр {sequence} с парой {(a, b)}")
    if str(frame["mode"]) != "lvdt::firmware::ReadoutMode::Separate":
        raise gdb.GdbError(f"Кадр {sequence}: ожидался режим Separate")
    for group, fields in expected_samples.get(block, {}).items():
        for name, expected in fields.items():
            actual = int(sample[group][name])
            if actual != expected:
                raise gdb.GdbError(f"Кадр {sequence}: {group}.{name}={actual}, ожидалось {expected}")
    if expected_ratio is None:
        measurement_error = payload(payload(frame["reading"], "Err"), "Measurement")
        variant = f"{measurement_error.type}::Input"
        if not measurement_error.format_string(raw=True).startswith((variant + "{", variant + " {")):
            raise gdb.GdbError(f"Кадр {sequence}: ожидался Input, получено {measurement_error}")
        error = measurement_error["Input"]
        channel = str(error["channel"]).rsplit("::", 1)[-1]
        fault = str(error["fault"]).rsplit("::", 1)[-1]
        outcome = f"unavailable reason=Measurement(Input {{ channel: {channel}, fault: {fault} }})"
    else:
        measurement = payload(frame["reading"], "Ok")
        ratio = float(payload(measurement["electrical"], "Separate")["difference_over_sum"]["__0"])
        if not abs(ratio - expected_ratio) < 0.001:
            raise gdb.GdbError(f"Кадр {sequence}: отношение {ratio}, ожидалось {expected_ratio}")
        outcome = f"ratio={ratio:+.6f}"
    print(f"frame block={block} sequence={actual_sequence} mode=Separate"
          f" gain_a={gains[0]} gain_b={gains[1]} {outcome}")
"""


def rtt_stop_frame(elf):
    nm = os.environ.get("ARM_NM", "arm-none-eabi-nm")
    output = subprocess.check_output([nm, "--defined-only", elf], text=True, timeout=30)
    symbols = {}
    stop_ids = []
    for line in output.splitlines():
        address, _, name = line.split(maxsplit=2)
        symbols[name] = int(address, 16)
        if name.startswith("{"):
            metadata = json.loads(name)
            if metadata["tag"] == "defmt_error" and metadata["data"] == STOP_MESSAGE:
                stop_ids.append(symbols[name])
    if len(stop_ids) != 1 or "_SEGGER_RTT" not in symbols:
        raise SystemExit("В ELF не найдены однозначный идентификатор сообщения TE и RTT")
    if ("_defmt_encoding_ = rzcobs" not in symbols
            or "_defmt_timestamp" not in symbols
            or symbols["_defmt_timestamp"] != symbols.get("__defmt_default_timestamp")):
        raise SystemExit("Стенд ожидает defmt rzcobs без отметок времени")

    # У этого сообщения нет параметров: полезная нагрузка — только u16 ID.
    # rzcobs пишет ненулевые байты, битовую маску нулей и разделитель кадра.
    payload = stop_ids[0].to_bytes(2, "little")
    zeros = sum(1 << index for index, byte in enumerate(payload) if byte == 0)
    frame = bytes(byte for byte in payload if byte) + bytes((0x7c | zeros, 0))
    return symbols["_SEGGER_RTT"], frame.hex()


def build_lvdt(root, target):
    build = subprocess.check_output([
        "cargo", "build", "--bin", "lvdt", "--locked", "--target", target,
        "--message-format=json-render-diagnostics",
    ], cwd=root, text=True)
    for artifact in map(json.loads, build.splitlines()):
        if (artifact["reason"] == "compiler-artifact"
                and artifact["target"]["kind"] == ["bin"] and artifact.get("executable")):
            return artifact["executable"]
    raise SystemExit(f"Cargo не вернул путь к lvdt для {target}")


def decode_frame_dumps(dumps):
    frames = []
    for dump in dumps:
        block, sequence, a, b, ratio, data = dump.split()
        frames.append((int(block), int(sequence), int(a), int(b), float(ratio), data))
    return frames


def capture_adc(blocks, missing_blocks, last_block):
    capture = bytearray()
    numbers = []
    for record in blocks:
        block, a, b, data = record.split()
        number = int(block)
        words = bytes.fromhex(data)
        if len(words) != 128 * 4:
            raise SystemExit(f"Блок {number}: ожидалось 128 слов ADC")
        numbers.append(number)
        capture.extend(struct.pack("<IBB", number, int(a), int(b)) + words)
    expected = [number for number in range(1, last_block + 1) if number not in missing_blocks]
    if numbers != expected:
        raise SystemExit(f"Ожидались блоки 1–{last_block} с пропусками {missing_blocks}, получены {numbers}")
    return bytes(capture)


def check_replay(host, capture, missing_blocks, frames):
    output = subprocess.check_output(
        [host, "adc-replay", "separate", "--block-gains", "-"], input=capture, timeout=30,
    ).decode()
    lines = [line.partition(" inter_period_a=")[0].partition(" excitation=")[0]
             for line in output.splitlines()]
    gaps = [f"unavailable reason=Gap first_missing={block} missing=1" for block in missing_blocks]
    expected = [frames[0], *gaps, *frames[1:]]
    if lines != expected:
        raise SystemExit("adc-replay разошёлся с latest штатного ELF\n"
                         + "\n".join(expected) + "\nФактический вывод\n" + output)
    return "; ".join(gaps)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path,
                        help="сохранить захват с двумя потерями в формате --block-gains")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    gdb = os.environ.get("GDB", "gdb")
    elf = build_lvdt(root, "thumbv7em-none-eabihf")
    debugger = [gdb, "-nx", "-batch", "-iex", "set auto-load off", elf]
    layout = subprocess.check_output([
        *debugger,
        "-ex", f"python exec({GDB_LAYOUT!r})",
    ], cwd=root, text=True, timeout=30)
    layout = " ".join(str(int(value)) for value in layout.split())
    rtt, stop_frame = rtt_stop_frame(elf)
    command = (
        'logLevel 2; mach create "lvdt_dma_loss"; '
        f'machine LoadPlatformDescription "{here / "dma_loss.repl"}"; '
        f'sysbus LoadELF "{elf}"; '
        # Boot flash is at 0x08000000. The minimal platform has no alias at 0.
        'macro reset "sysbus.cpu VectorTableOffset 0x08000000"; '
        f'include "{here / "dma_loss.py"}"; '
        f'run_dma_loss "{layout}" {rtt} "{stop_frame}"; quit'
    )
    try:
        result = subprocess.run([
            renode, "--disable-gui", "--console", "--plain", "-e", command,
        ], cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    except subprocess.TimeoutExpired as error:
        print((error.stdout or b"").decode(errors="replace"))
        raise SystemExit("Сценарий Renode не завершился за 60 с") from None
    lines = [line.strip() for line in result.stdout.splitlines()]

    def records(prefix):
        return [line.removeprefix(prefix) for line in lines if line.startswith(prefix)]

    dma_pass = "LVDT DMA LOSS PASS"
    passed = records(dma_pass)
    lap_dumps = records("LVDT DMA LAP FRAME ")
    dumps = records("LVDT PGA FRAME ")
    replay_scenarios = (
        ("LVDT PGA REPLAY", (67,), 133),
        ("LVDT PGA REPEAT", (67, 69), 135),
    )
    replay_dumps = [records(label + " FRAME ") for label, _, _ in replay_scenarios]
    if (result.returncode or len(passed) != 1 or len(lap_dumps) != 1
            or len(dumps) != 2 or any(len(group) != 2 for group in replay_dumps)
            or any("LVDT DMA LOSS FAIL" in line for line in lines)):
        print("\n".join(line for line in lines if " ADC BLOCK " not in line))
        raise SystemExit("Сценарий ADC/DMA в Renode не прошёл")
    frames = decode_frame_dumps(lap_dumps + dumps + [dump for group in replay_dumps for dump in group])
    check_frames = f"frames = {frames!r}\nexpected_samples = {{}}\n" + GDB_FRAMES
    checked = subprocess.check_output([
        *debugger, "-ex", "set language rust",
        "-ex", f"python exec({check_frames!r})",
    ], cwd=root, text=True, timeout=30).splitlines()
    print(dma_pass + passed[0])
    print(f"LVDT DMA LAP PASS (IRQ12 W1C HT -> HT|TC; {checked[0]})")
    print(f"LVDT PGA PASS ({checked[1]} -> {checked[2]})")

    host = build_lvdt(root, "host-tuple")
    for index, (label, missing_blocks, last_block) in enumerate(replay_scenarios):
        capture = capture_adc(records(label + " ADC BLOCK "), missing_blocks, last_block)
        start = 3 + 2 * index  # Перед сценариями захвата декодированы кадр LAP и два PGA.
        replay_frames = checked[start:start + 2]
        gaps = check_replay(host, capture, missing_blocks, replay_frames)
        if args.capture is not None and len(missing_blocks) == 2:
            args.capture.write_bytes(capture)
        print(f"{label} PASS ({gaps}; {replay_frames[-1]})")


if __name__ == "__main__":
    main()
