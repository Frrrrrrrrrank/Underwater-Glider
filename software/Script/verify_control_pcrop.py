"""在导出烧录镜像前检查最终 ELF 的控制器只执行区。"""

import re
import subprocess
import sys


def check_image(elf, objdump):
    def inspect(*args):
        return subprocess.check_output([objdump, *args, elf], text=True)

    section = ".pcrop_control"
    headers = inspect("-wh")
    row = next(line for line in headers.splitlines() if f" {section} " in line)
    fields = row.split()
    size, start, load = (int(field, 16) for field in fields[2:5])
    end = start + size
    if ("PURECODE" not in row or start != load or start != 0x08000400
            or size < 512 or size % 256 or end > 0x08100000):
        raise ValueError(f"invalid PCROP section: {row}")

    symbols = inspect("-t", "--special-syms").splitlines()
    functions = set()
    for line in symbols:
        fields = line.split()
        if not fields:
            continue
        name = fields[-1]
        if section in fields and re.fullmatch(r"\$d(?:\..*)?", name):
            raise ValueError(f"data mapped inside PCROP: {line}")
        if "F" in fields and name.startswith(("ZigzagControl_", "ZigzagPid_")):
            if section not in fields:
                raise ValueError(f"unprotected control function: {line}")
            functions.add(name)
    if not {"ZigzagControl_Step", "ZigzagControl_DefaultConfig"} <= functions:
        raise ValueError("missing control functions")

    # 拒绝字面量、相对 PC 的取数及跳转表；普通分支和栈上的返回地址合法。
    listing = inspect("-d", "--no-show-raw-insn", "-j", section)
    forbidden = re.compile(r"^\s*[0-9a-f]+:\s+(?:\.|adr\b|tbb\b|tbh\b|\w[\w.]*\s+[^;]*\[pc\b)")
    for line in listing.splitlines():
        if forbidden.match(line):
            raise ValueError(f"invalid execute-only instruction: {line}")
    print(f"PCROP 0x{start:08X}..0x{end - 1:08X} ({size} bytes, {len(functions)} functions)")


if __name__ == "__main__":
    check_image(*sys.argv[1:])
