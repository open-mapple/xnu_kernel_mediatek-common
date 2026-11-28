#!/bin/sh
# The SCP sensor hub (bsd/dev/mtk_scp_hub.h) on this machine; the SPU messages are xnu_kernel_mapple's tools/spu_msg_test.c.
set -e
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cc -O2 -Wall -Wextra tools/scp_hub_test.c -o "$tmp/scp_hub_test"
"$tmp/scp_hub_test"
