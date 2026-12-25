#!/usr/bin/env bash
# =============================================================================
# QuickDDR3 GW2A Simulation Runner (Icarus Verilog + Gowin simlib + Micron DDR3)
# =============================================================================
# Required environment variables:
#   GOWIN_HOME  Path to Gowin EDA IDE directory (containing simlib/gw2a/prim_sim.v)
#   MICRON_DIR  Path to directory containing Micron ddr3.sv & ddr3_parameters.vh
#
# Example:
#   GOWIN_HOME=/opt/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim_gw2a.sh
#   GOWIN_HOME=/opt/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim_gw2a.sh -Ptb_ddr3_ctrl.LOOKAHEAD=1
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ -z "${GOWIN_HOME:-}" ]] || [[ ! -f "$GOWIN_HOME/simlib/gw2a/prim_sim.v" ]]; then
    echo "ERROR: Set GOWIN_HOME to your Gowin IDE directory (must contain simlib/gw2a/prim_sim.v)." >&2
    exit 1
fi
if [[ -z "${MICRON_DIR:-}" ]] || [[ ! -f "$MICRON_DIR/ddr3.sv" ]]; then
    echo "ERROR: Set MICRON_DIR to a directory containing Micron's DDR3 Verilog model (ddr3.sv)." >&2
    exit 1
fi

SIMLIB_ORIG="$GOWIN_HOME/simlib/gw2a/prim_sim.v"
SIMLIB="/tmp/gw2a_prim_sim_transport.v"
OUT="$SCRIPT_DIR/sim_gw2a.vvp"

# Work around Gowin gw2a/prim_sim.v IODELAY inertial-delay bug:
#   Gowin's GW2A prim_sim.v uses `assign #(0.025*delay_data) delay_out = DI;`
#   (with typo `wire dalay_out;`), which is an inertial delay that swallows
#   every 1-UI (<1.26 ns) DDR3-800 pulse whenever delay_data >= 51.
python3 - "$SIMLIB_ORIG" "$SIMLIB" <<'PY'
import sys
src = open(sys.argv[1]).read()
old = """wire dalay_out;"""
new = """reg delay_out;"""
assert old in src, "Expected GW2A IODELAY typo marker not found"
src = src.replace(old, new, 1)
old2 = """assign #(0.025*delay_data) delay_out = DI;"""
new2 = """always @(DI) delay_out <= #(0.025*delay_data) DI;"""
assert old2 in src, "Expected GW2A IODELAY assign marker not found"
src = src.replace(old2, new2, 1)
open(sys.argv[2], "w").write(src)
PY

iverilog -g2012 -Wno-timescale -s tb_ddr3_ctrl \
    -I"$MICRON_DIR" \
    -Dden1024Mb -Dx16 -Dsg125 \
    -Ptb_ddr3_ctrl.PHY_FAMILY=\"GW2A\" \
    -Ptb_ddr3_ctrl.ROW_BITS=13 \
    -Ptb_ddr3_ctrl.DENSITY_GB=1 \
    -Ptb_ddr3_ctrl.CS_TIED_LOW=1 \
    -Ptb_ddr3_ctrl.CK_MHZ=396 \
    "$@" \
    -o "$OUT" \
    "$SIMLIB" \
    "$ROOT/rtl/phy/gw2a/ddr3_phy_gw2a.v" \
    "$ROOT/rtl/core/ddr3_calib.v" \
    "$ROOT/rtl/core/ddr3_ctrl_core.v" \
    "$ROOT/rtl/core/ddr3_top.v" \
    "$ROOT/rtl/ddr3_async_adapter.v" \
    "$MICRON_DIR/ddr3.sv" \
    "$SCRIPT_DIR/tb_ddr3_ctrl.sv"

vvp "$OUT"
