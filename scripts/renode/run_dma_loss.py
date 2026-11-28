#!/usr/bin/env python3
"""Проверяет штатный ARM ELF в Renode при запуске, потере DMA, TE и смене PGA."""
import json
import os
from pathlib import Path
import subprocess


STOP_MESSAGE = "ADC DMA transfer error; acquisition stopped, reset required"


# GDB читает типы из DWARF того же ELF, который загрузит Renode.
GDB_LAYOUT = """
resource = gdb.parse_and_eval("'lvdt::app::__rtic_internal_shared_resource_latest'")

def member(location, *path):
    address, ty = location
    for name in path:
        field = ty[name]
        address += field.bitpos // 8
        ty = field.type
    return address, ty

def discriminant(location):
    address, ty = location
    (tag,) = (field for field in ty.fields() if field.artificial)
    return address + tag.bitpos // 8, tag.type.sizeof

latest = member((int(resource.address), resource.type), "__0", "value", "value", "value")
frame = member(latest, "Some", "__0")
window = member(frame, "window")
sample = member(window, "sample")
print(*discriminant(latest), member(sample, "sequence")[0], member(sample, "a", "i")[0],
      member(sample, "b", "i")[0], frame[0], frame[1].sizeof)
"""

# Rust DWARF описывает упаковку Result и ElectricalReading в том же ELF.
# Имена вариантов проверяются по активному варианту в выводе GDB.
GDB_PGA_FRAMES = """
ty = gdb.lookup_type("lvdt::firmware::ReadoutFrame")
# Option может переиспользовать хвостовой padding ReadoutFrame.
fields_end = max(field.bitpos // 8 + field.type.sizeof for field in ty.fields())

def payload(value, variant):
    if not value.format_string(raw=True).startswith(f"{value.type}::{variant}("):
        raise gdb.GdbError(f"Ожидался {variant}, получено {value}")
    return value[variant]["__0"]

for sequence, a, b, expected_ratio, dump in frames:
    data = bytes.fromhex(dump)
    if not fields_end <= len(data) <= ty.sizeof:
        raise gdb.GdbError(f"Кадр {sequence}: неожиданный размер снимка {len(data)}")
    frame = gdb.Value(data.ljust(ty.sizeof, bytes(1)), ty)
    window = frame["window"]
    actual_sequence = int(window["sample"]["sequence"])
    gains = tuple(2 << int(window[name]) for name in ("gain_a", "gain_b"))
    if (actual_sequence, gains) != (sequence, (a, b)):
        raise gdb.GdbError(f"Кадр {actual_sequence}, пара {gains}, ожидался кадр {sequence} с парой {(a, b)}")
    if str(frame["mode"]) != "lvdt::firmware::ReadoutMode::Separate":
        raise gdb.GdbError(f"Кадр {sequence}: ожидался режим Separate")
    measurement = payload(frame["reading"], "Ok")
    ratio = float(payload(measurement["electrical"], "Separate")["difference_over_sum"]["__0"])
    if not abs(ratio - expected_ratio) < 0.001:
        raise gdb.GdbError(f"Кадр {sequence}: отношение {ratio}, ожидалось {expected_ratio}")
    print(f"#{sequence} x{a}/x{b} {ratio:.6f}")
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


def main():
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    renode = os.environ.get("RENODE", str(Path.home() / "opt/renode_1.17.0-portable/renode"))
    gdb = os.environ.get("GDB", "gdb")
    target = "thumbv7em-none-eabihf"
    build = subprocess.check_output([
        "cargo", "build", "--bin", "lvdt", "--locked", "--target", target,
        "--message-format=json-render-diagnostics",
    ], cwd=root, text=True)
    for artifact in map(json.loads, build.splitlines()):
        if (artifact["reason"] == "compiler-artifact"
                and artifact["target"]["kind"] == ["bin"] and artifact.get("executable")):
            elf = artifact["executable"]
            break
    else:
        raise SystemExit("Cargo не вернул путь к ELF lvdt")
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
    passed = [line for line in lines if line.startswith("LVDT DMA LOSS PASS")]
    dumps = [line.removeprefix("LVDT PGA FRAME ") for line in lines if line.startswith("LVDT PGA FRAME ")]
    if (result.returncode or len(passed) != 1 or len(dumps) != 2
            or any("LVDT DMA LOSS FAIL" in line for line in lines)):
        print(result.stdout)
        raise SystemExit("Сценарий ADC/DMA в Renode не прошёл")
    frames = []
    for dump in dumps:
        sequence, a, b, ratio, data = dump.split()
        frames.append((int(sequence), int(a), int(b), float(ratio), data))
    check_frames = f"frames = {frames!r}\n" + GDB_PGA_FRAMES
    checked = subprocess.check_output([
        *debugger, "-ex", "set language rust",
        "-ex", f"python exec({check_frames!r})",
    ], cwd=root, text=True, timeout=30).splitlines()
    print(passed[0])
    print(f"LVDT PGA PASS ({checked[0]} -> both CSRs x4; 2 + 64 blocks -> {checked[1]})")


if __name__ == "__main__":
    main()
