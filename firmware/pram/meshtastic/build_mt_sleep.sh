#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Adapted from Alex Beal's LR2021 Meshtastic build (beala/lr2021-re).
# Build the patched cross-compiler once from the pinned GCC recipe:
# docker build -t arc-gcc -f Dockerfile.gcc 'https://github.com/beala/lr2021-re.git#0e71835dbc08315523dc209915beeb303d717194:docker'
# After this script, run python3 tools/mt_sleep_header.py from the repository root.
set -eu
cd "$(dirname "$0")"
archive=$(mktemp)
trap 'rm -f "$archive"' EXIT
COPYFILE_DISABLE=1 tar --format=ustar -cf - mt_sleep_hdr.S mt_sleep.c -C .. selfspi.c pram.ld |
	docker run --rm -i --network=none -u "$(id -u):$(id -g)" -w /tmp arc-gcc sh -ec '
  tar xf -
  CF="-mcpu=em4_dmips -mrf16 -mno-sdata -Os -ffreestanding -fno-builtin -fno-tree-loop-distribute-patterns -fno-pic -fcall-saved-blink"
  arc-linux-gnu-gcc -mcpu=em4_dmips -mrf16 -c -o mt_sleep_hdr.o mt_sleep_hdr.S
  arc-linux-gnu-gcc $CF -Wall -Wextra -c mt_sleep.c -o mt_sleep.o
  arc-linux-gnu-gcc $CF -c selfspi.c -o selfspi.o
  arc-linux-gnu-ld -EL -T pram.ld -o mt_sleep.elf mt_sleep_hdr.o mt_sleep.o selfspi.o
  arc-linux-gnu-objcopy -O binary mt_sleep.elf mt_sleep.bin
  arc-linux-gnu-size -A mt_sleep.elf | awk "/^.bss/ { if (\$2 != 0) { print \".bss is not empty\"; exit 1 } }"
  bytes=$(stat -c %s mt_sleep.bin)
  echo "mt_sleep.bin: $bytes bytes" >&2
  [ "$bytes" -le 4096 ] && [ $((bytes % 4)) -eq 0 ] || { echo "PRAM size/alignment error" >&2; exit 1; }
  tar cf - mt_sleep.bin
' >"$archive"
tar xf "$archive" mt_sleep.bin
