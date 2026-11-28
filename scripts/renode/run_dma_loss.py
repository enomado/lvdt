#!/usr/bin/env python3
"""Собирает штатный ARM ELF и проверяет запуск, потерю окна и остановку DMA в Renode."""
import json
import os
from pathlib import Path
import subprocess


STOP_MESSAGE = "ADC DMA transfer error; acquisition stopped, reset required"


# GDB читает типы из DWARF того же ELF, который загрузит Renode.
GDB_LAYOUT = """
resource = gdb.parse_and_eval("'lvdt::app::__rtic_internal_shared_resource_latest'")
base = int(resource.address)
ty = resource.type
for name in ("__0", "value", "value", "value"):
    field = ty[name]
    base += field.bitpos // 8
    ty = field.type
(tag,) = (field for field in ty.fields() if field.artificial)
some = ty["Some"]
payload = some.type["__0"]
window = payload.type["window"]
sample = window.type["sample"]
sample_addr = base + (some.bitpos + payload.bitpos + window.bitpos + sample.bitpos) // 8
sequence_addr = sample_addr + sample.type["sequence"].bitpos // 8
channel = sample.type["a"]
i_addr = sample_addr + (channel.bitpos + channel.type["i"].bitpos) // 8
print(base + tag.bitpos // 8, tag.type.sizeof, sequence_addr, i_addr)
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
    layout = subprocess.check_output([
        gdb, "-nx", "-batch", "-iex", "set auto-load off", elf,
        "-ex", f"python exec({GDB_LAYOUT!r})",
    ], cwd=root, text=True, timeout=30)
    tag, width, sequence, i = map(int, layout.split())
    rtt, stop_frame = rtt_stop_frame(elf)
    command = (
        'logLevel 2; mach create "lvdt_dma_loss"; '
        f'machine LoadPlatformDescription "{here / "dma_loss.repl"}"; '
        f'sysbus LoadELF "{elf}"; '
        # Boot flash is at 0x08000000. The minimal platform has no alias at 0.
        'macro reset "sysbus.cpu VectorTableOffset 0x08000000"; '
        f'include "{here / "dma_loss.py"}"; '
        f'run_dma_loss {tag} {width} {sequence} {i} {rtt} "{stop_frame}"; quit'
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
    if result.returncode or len(passed) != 1 or any("LVDT DMA LOSS FAIL" in line for line in lines):
        print(result.stdout)
        raise SystemExit("Сценарий ADC/DMA в Renode не прошёл")
    print(passed[0])


if __name__ == "__main__":
    main()
