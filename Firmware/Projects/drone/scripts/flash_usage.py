"""Shows how much internal flash each source file takes, from the largest.

Usage: python3 flash_usage.py build/main.map
"""
import collections
import re
import sys

FLASH_START = 0x08000000
FLASH_END = 0x08020000

if len(sys.argv) != 2:
    sys.exit(__doc__)

with open(sys.argv[1]) as map_file:
    text = map_file.read().split("Linker script and memory map")[1]

# The linker starts a new line after a long section name: join them
text = re.sub(r"\n (\.\S+)\n +", r"\n \1 ", text)

usage = collections.Counter()
for section, address, size, file in re.findall(
        r"^ (\.\S+) +0x([0-9a-f]+) +0x([0-9a-f]+) (\S.*)$", text, re.M):
    # .data is in RAM, but its initial values are stored in flash
    in_flash = (FLASH_START <= int(address, 16) < FLASH_END
                or section.startswith(".data"))
    # The attributes only exist in the .elf file
    if in_flash and not section.startswith(".ARM.attributes"):
        # "path/libdaisy.a(uart.o)" -> "uart.o"
        name = re.split(r"[/(]", file.rstrip(")"))[-1]
        usage[name] += int(size, 16)

for name, size in usage.most_common():
    if size > 0:
        print(f"{size:7} {name}")

# Slightly less than the size printed by the linker, which includes the padding
total = sum(usage.values())
print(f"{total:7} total ({100 * total / (FLASH_END - FLASH_START):.1f}% of the flash)")
