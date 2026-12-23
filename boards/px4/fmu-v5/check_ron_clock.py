"""Verify CAN1 clock enable in the linked FMUv5 image before packaging.

Match the GNU Arm read/OR/write idiom, resolving PC-relative literals from
objdump. Reject unknown code generation for review rather than accepting an
unrelated constant anywhere in the firmware.
"""
import re
import subprocess
import sys

APB1ENR = 0x40023840
CAN1EN = 1 << 25


def clock_mask(dump):
    literals = {int(a, 16): int(v, 16) for a, v in re.findall(
        r"([0-9a-f]+):\s+\.word\s+0x([0-9a-f]+)", dump)}
    lines = [line.split(":", 1)[1].strip() for line in dump.splitlines()
             if re.match(r"^\s*[0-9a-f]+:", line)]
    regs = {}
    for i, line in enumerate(lines):
        load = re.match(r"ldr(?:\.w)?\s+(r\d+), \[pc, #\d+\]\s+@ \(([0-9a-f]+)", line)
        if load:
            regs[load[1]] = literals.get(int(load[2], 16))
            continue
        read = re.match(r"ldr(?:\.w)?\s+(r\d+), \[(r\d+), #(\d+)\]", line)
        if read and i + 2 < len(lines):
            val, base, offset = read.groups()
            if regs.get(base) == APB1ENR - int(offset):
                op = re.fullmatch(r"orrs\s+(r\d+), " + val, lines[i + 1])
                if op and re.match(rf"str(?:\.w)?\s+{op[1]}, \[{base}, #{offset}\]", lines[i + 2]):
                    return regs.get(op[1])
        written = re.match(r"(?!str|cmp|tst)\S+\s+(r\d+),", line)
        if written:
            regs.pop(written[1], None)
    return None


if __name__ == "__main__":
    dump = subprocess.check_output([sys.argv[1], "-d", "--no-show-raw-insn",
                                    "--disassemble=stm32_clockconfig", sys.argv[2]], text=True)
    mask = clock_mask(dump)
    if mask is None:
        sys.exit("Cannot verify FMUv5 CAN1 clock. Review stm32_clockconfig code generation.")
    if not mask & CAN1EN:
        sys.exit(f"CAN1 clock missing from RCC_APB1ENR mask {mask:#010x}. Rebuild NuttX from clean sources.")
    print(f"Verified CAN1 clock in linked firmware (APB1 mask {mask:#010x})")
