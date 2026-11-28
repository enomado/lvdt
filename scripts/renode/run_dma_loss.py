#!/usr/bin/env python3
"""Собирает штатный ARM ELF и проверяет потерю окна DMA в Renode."""
import json
import os
from pathlib import Path
import subprocess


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
    command = (
        'logLevel 2; mach create "lvdt_dma_loss"; '
        f'machine LoadPlatformDescription "{here / "dma_loss.repl"}"; '
        f'sysbus LoadELF "{elf}"; '
        f'include "{here / "dma_loss.py"}"; '
        f'run_dma_loss {tag} {width} {sequence} {i}; quit'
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
        raise SystemExit("Сценарий потери DMA в Renode не прошёл")
    print(passed[0])


if __name__ == "__main__":
    main()
