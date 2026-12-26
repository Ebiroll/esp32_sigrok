#!/bin/sh
# Builds a design for the FPGA of the LilyGO T-FPGA with open source tools:
#   ./build.sh blink        blink.v + blink.cst -> build/blink.fs
#   ./build.sh la_top 100.3 "la.v pll100.v"     the logic analyzer: clock in MHz, more files
# Needs yosys, nextpnr-himbaechel and gowin_pack: from OSS CAD Suite
# (https://github.com/YosysHQ/oss-cad-suite-build), or in a Python environment
#   pip install apycula yowasp-yosys yowasp-nextpnr-himbaechel-gowin
set -e
cd "$(dirname "$0")"
D=${1:-blink}
FREQ=${2:-27}
find_tool() { for t in "$@"; do command -v "$t" >/dev/null && { echo "$t"; return; }; done; echo "$1 not found" >&2; exit 1; }
YOSYS=$(find_tool yosys yowasp-yosys)
PNR=$(find_tool nextpnr-himbaechel yowasp-nextpnr-himbaechel-gowin)
PACK=$(find_tool gowin_pack)
mkdir -p build
$YOSYS -q -p "read_verilog $D.v $3; synth_gowin -top top -json build/$D.json -family gw1n"
$PNR --json build/$D.json --write build/$D.pnr.json --device "GW1NSR-LV4CQN48PC6/I5" \
     --vopt family=GW1NS-4 --vopt cst=$D.cst --freq $FREQ 2>build/$D.log || { cat build/$D.log; exit 1; }
grep "Max frequency" build/$D.log | tail -1
$PACK -d GW1NS-4 -o build/$D.fs build/$D.pnr.json
echo "fpga/build/$D.fs is ready. Load it (until power off): openFPGALoader -b lilygo-t-fpga $D.fs"
