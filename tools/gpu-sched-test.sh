#!/bin/sh
# Which queued GPU job a free slot takes with mp_gpu_sched (iokit/Kernel/arm/MappleGPUSched.h), on this machine.
set -e
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cc -O2 -Wall -Wextra -fsanitize=address,undefined tools/gpu_sched_test.c -o "$tmp/gpu_sched_test"
"$tmp/gpu_sched_test"
