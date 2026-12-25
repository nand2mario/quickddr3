#!/usr/bin/env bash
# =============================================================================
# QuickDDR3 GW5A Simulation Runner (Icarus Verilog + Gowin simlib + Micron DDR3)
# =============================================================================
# Required environment variables:
#   GOWIN_HOME  Path to Gowin EDA IDE directory (containing simlib/gw5a/prim_sim.v)
#   MICRON_DIR  Path to directory containing Micron ddr3.sv & ddr3_parameters.vh
#
# Example:
#   GOWIN_HOME=/opt/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim.sh
#   GOWIN_HOME=/opt/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim.sh -Ptb_ddr3_ctrl.LOOKAHEAD=1
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

if [[ -z "${GOWIN_HOME:-}" ]] || [[ ! -f "$GOWIN_HOME/simlib/gw5a/prim_sim.v" ]]; then
    echo "ERROR: Set GOWIN_HOME to your Gowin IDE directory (must contain simlib/gw5a/prim_sim.v)." >&2
    exit 1
fi
if [[ -z "${MICRON_DIR:-}" ]] || [[ ! -f "$MICRON_DIR/ddr3.sv" ]]; then
    echo "ERROR: Set MICRON_DIR to a directory containing Micron's DDR3 Verilog model (ddr3.sv)." >&2
    exit 1
fi

SIMLIB="$GOWIN_HOME/simlib/gw5a/prim_sim.v"
OUT="$SCRIPT_DIR/sim.vvp"

iverilog -g2012 -Wno-timescale -s tb_ddr3_ctrl \
    -I"$MICRON_DIR" \
    -Dden8192Mb -Dx16 -Dsg125 \
    "$@" \
    -o "$OUT" \
    "$SIMLIB" \
    "$ROOT/rtl/phy/gw5a/ddr3_phy_gw5a.v" \
    "$ROOT/rtl/core/ddr3_calib.v" \
    "$ROOT/rtl/core/ddr3_ctrl_core.v" \
    "$ROOT/rtl/core/ddr3_top.v" \
    "$ROOT/rtl/ddr3_async_adapter.v" \
    "$MICRON_DIR/ddr3.sv" \
    "$SCRIPT_DIR/tb_ddr3_ctrl.sv"

vvp "$OUT"
