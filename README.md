# QuickDDR3

Lightweight, 100% open-source DDR3 controller for Gowin GW5A (Arora V) and GW2A (Arora) FPGAs, using only **~900–1,250 LUTs** (0 BSRAM) and reaching **DDR3-800** speed.

## Highlights

- **Tiny Footprint:** **~890–1,020 LUTs** (default) or **~1,070–1,250 LUTs** (with bank lookahead) — roughly **3×–4× smaller** than Gowin's official DDR3 IP and LiteDRAM, with **0 BSRAM** in the controller core.
- **High Real-Silicon Throughput:**
  - **Streaming:** **1,526 MB/s** on Tang Primer 20K (`396 MHz`, 96.3% of peak) and **1,509 MB/s** on Tang Console 60K & 138K (`400 MHz`, 94.3% of peak) — 1 burst/cycle steady state including row switches and refresh.
  - **Random Access (`LOOKAHEAD=1`):** Opportunistic 4-deep in-order bank `PRE`/`ACT` lookahead delivers **1.65× real-silicon speedup** (**>515 MB/s** across 8-bank row misses).
- **Clean, Ergonomic Native API:** Single valid/ready request channel (`req_valid`, `req_ready`, `req_we`, `req_addr`, `req_wdata`, `req_wstrb`, `req_tag`) with strictly in-order read responses (`rd_valid`, `rd_data`, `rd_tag`) — no complex Gowin `app_cmd`/`app_wdf_wren` phase rules.
- **Single-Module Drop-In (`quickddr3.v`):** Bundles the family PLL, boot-time MPR read-eye calibration, open-page scheduler, dual-HCLK PHY, and an optional asynchronous user-clock bridge (`ASYNC_CLK=1`) behind one module.
- **Arbitrary User Clock Support (`ASYNC_CLK=1`):** Run your logic at any frequency/phase via the built-in `ddr3_async_adapter` dual-clock FIFO with read-credit overflow protection and `rd_ready` backpressure.
- **Minimal Vendor Primitives:** Uses only standard `OSER8` / `IDES8` (hardware `IDES8.CALIB`) / `IODELAY` / `CLKDIV` + `PLLA`/`PLL`/`rPLL`. Does not require `DQS`, `DDRDLL`, `IDES8_MEM`, or `pll_mDRP_intf`.

---

## Compare with Other DDR3 Controllers

| Feature | **QuickDDR3** | Gowin Official DDR3 IP | UberDDR3 | LiteDRAM |
|---|---|---|---|---|
| **Gowin GW2A (20K)** | **Yes** | Yes | No (Xilinx/Lattice) | Experimental / heavy |
| **Gowin GW5A (60K / 138K)** | **Yes** | Yes | No | No |
| **Controller LUTs** | **~890–1,250 LUTs** | ~3,500–4,500 LUTs | ~2,500–4,000 LUTs | ~3,000–6,000+ LUTs |
| **BSRAM Usage (Core)** | **0 BSRAM** | 4–8 BSRAM | 0–2 BRAM | 2–8 BRAM |
| **Max Tested Speed** | **DDR3-800** (`400 MHz` CK) | Up to DDR3-1066 / 1333+ | Up to DDR3-1066+ | Up to DDR3-1600+ |
| **Hard Primitives Used** | `OSER8`, `IDES8`, `IODELAY`, `CLKDIV`, PLL | + `DDRDLL`, `DQS`, `IDES8_MEM`, `mDRP` | Xilinx `ISERDES`/`OSERDES`/`PHASER` | Family PHY + Python gen |
| **Write Leveling** | **No** (calibrated static `+90°` PLL) | Yes | Yes | Yes |
| **Read Calibration** | Boot-time MPR eye center (`IODELAY` + `IDES8.CALIB`) | Boot-time DQS/read leveling | Boot-time MPR + write/read leveling | Boot-time write/read leveling |
| **Runtime VT Tracking** | **No** (boot-time only) | Optional / DQS tracking | Optional | No / periodic |
| **Scheduling** | In-order + optional 4-deep bank lookahead (`LOOKAHEAD=1`) | Open-page + reordering | Out-of-order / multi-bank | Multi-bank / multi-port |
| **Bus / Topology** | Native burst API, single-chip x16, 1 rank | Native / AXI4, multi-chip | Wishbone / AXI4, x8–x64 / DIMMs | Native / AXI4 / Wishbone, multi-port, ECC |
| **Arbitrary User Clock** | **Built-in (`ASYNC_CLK=1`)** | Separate FIFO wrapper | Native bus clock | LiteX clock domain |
| **License** | **Apache-2.0** | Proprietary (encrypted) | MIT | BSD-2-Clause |

---

## Design Scope & Trade-Offs

QuickDDR3 aims to be an easy-to-use, small-footprint (~1K LUTs) DDR3 controller for projects like retro gaming and video processing. It targets **point-to-point, single-chip DDR3-800** boards (such as Sipeed Tang Primer 20K and Tang Console 60K/138K). Some advanced DDR3 features necessary for high-speed or multi-chip systems are omitted:

- **No write leveling or fly-by DIMM support:** Only needed for multi-chip fly-by DIMMs or DDR3-1066+.
- **No continuous runtime PVT/VT drift tracking:** Continuous tracking adapts to changing ambient and die temperatures, and is typically only needed when your application runs across extreme temperature swings. QuickDDR3 calibrates once at boot using `IODELAY` instead of the more complex `DQS` domain.
- **No built-in AXI4/Wishbone/multi-port arbiter:** QuickDDR3 exposes a simple 128-bit in-order burst port (`BL8` only, no `BC4`), with no multi-master arbitration or bus wrappers.

---

## Quick Start

### Option A: Single-Module Synchronous Mode (`ASYNC_CLK = 0`, Default)

QuickDDR3 uses a 1:4 gear ratio, so by default your user logic runs directly on `clk_out` (`100 MHz` on 60K/138K or `99 MHz` on 20K — the ~400 MHz DDR3 clock divided by 4; or `74.25 MHz` for a 720p pixel clock with `FREQ_MODE=1`):

```verilog
quickddr3 #(
    .PHY_FAMILY ("GW5A"),   // "GW5A" (60K/138K) or "GW2A" (20K)
    .PLL_TYPE   ("PLLA"),   // GW5A only: "PLLA" (60K) or "PLL" (138K)
    .FREQ_MODE  (0),        // 0: DDR3-800 (400 MHz, default), 1: 297 MHz (720p), 2: 300/324 MHz
    .LOOKAHEAD  (0),        // 0 = no lookahead, 1 = enable lookahead (1.65x random BW)
    .ASYNC_CLK  (0),        // 0 = user runs on clk_out / rst_out
    .ROW_BITS   (15),       // 15 for 4Gb (60K/138K), 13 for 1Gb (20K)
    .DENSITY_GB (4),        // 4 for 512 MB (60K/138K), 1 for 128 MB (20K)
    .TAG_BITS   (4)
) u_ddr3 (
    .clkin       (sys_clk), // 50 MHz (GW5A FREQ_MODE 0/2) or 27 MHz (GW2A or FREQ_MODE 1)
    .rst_n       (rst_n),
    .clk_out     (ddr_clk), // 100 MHz / 99 MHz / 74.25 MHz user clock
    .rst_out     (ddr_rst), // active-high synchronous reset in ddr_clk domain
    .pll_lock    (),
    .usr_clk     (1'b0),
    .usr_rst     (1'b0),
    .init_done   (init_done),
    .calib_err   (calib_err),
    .calib_info  (calib_info),
    .req_valid   (req_valid),
    .req_ready   (req_ready),
    .req_we      (req_we),
    .req_addr    (req_addr),  // burst address: 1 address = 16 bytes (128 bits)
    .req_wdata   (req_wdata), // 128-bit write data (8 beats x 16 bits)
    .req_wstrb   (req_wstrb), // 16-bit byte write enable (active-HIGH, 16'hFFFF = all bytes)
    .req_tag     (req_tag),
    .rd_valid    (rd_valid),
    .rd_ready    (1'b1),      // ignored when ASYNC_CLK=0 (always accept rd_valid)
    .rd_data     (rd_data),
    .rd_tag      (rd_tag),
    // Physical DDR3 pins
    .ddr_ck_p(ddr_ck_p), .ddr_ck_n(ddr_ck_n), .ddr_reset_n(ddr_reset_n),
    .ddr_cke(ddr_cke), .ddr_cs_n(ddr_cs_n), .ddr_ras_n(ddr_ras_n),
    .ddr_cas_n(ddr_cas_n), .ddr_we_n(ddr_we_n), .ddr_odt(ddr_odt),
    .ddr_ba(ddr_ba), .ddr_addr(ddr_addr), .ddr_dm(ddr_dm),
    .ddr_dq(ddr_dq), .ddr_dqs_p(ddr_dqs_p), .ddr_dqs_n(ddr_dqs_n)
);
```

### Option B: Arbitrary User Clock (`ASYNC_CLK = 1`)

If you find a 100 MHz logic clock too fast or inflexible, you can enable `ASYNC_CLK` and run your CPU, DMA, or video logic on any `usr_clk` (slower or faster). Internally, this inserts an asynchronous dual-clock Gray-code FIFO (`ddr3_async_adapter`) between your logic and the controller, adding `~2–3 ddr_clk` cycles on the request path and `~2–3 usr_clk` cycles on the read-response path (roughly `~60–90 ns` round-trip at `50 MHz usr_clk` / `100 MHz ddr_clk`, with no streaming bandwidth loss). Read data is transferred when `rd_valid && rd_ready` is high; de-asserting `rd_ready` applies backpressure to the controller via internal read-credit tracking so no data is ever dropped by a slow consumer.

```verilog
quickddr3 #(
    .PHY_FAMILY ("GW2A"),
    .DEVICE     ("GW2A-18C"),
    .FREQ_MODE  (0),        // 27 MHz -> 396 MHz CK / 99 MHz internal DDR3 clock
    .LOOKAHEAD  (1),
    .ASYNC_CLK  (1),        // Enable dual-clock Gray-code FIFO bridge
    .ROW_BITS   (13),
    .DENSITY_GB (1)
) u_ddr3 (
    .clkin       (clk_27m),
    .rst_n       (rst_n),
    .clk_out     (),
    .rst_out     (),
    .pll_lock    (),
    .usr_clk     (my_cpu_clk), // Any frequency (e.g., 27 MHz, 50 MHz, 133 MHz)
    .usr_rst     (my_cpu_rst), // Active-high reset in my_cpu_clk domain
    .init_done   (init_done),  // Synchronized into my_cpu_clk
    .calib_err   (calib_err),
    .calib_info  (calib_info),
    .req_valid   (req_valid),
    .req_ready   (req_ready),
    .req_we      (req_we),
    .req_addr    (req_addr),
    .req_wdata   (req_wdata),
    .req_wstrb   (req_wstrb),
    .req_tag     (req_tag),
    .rd_valid    (rd_valid),
    .rd_ready    (rd_ready),   // Full backpressure supported (zero dropped reads)
    .rd_data     (rd_data),
    .rd_tag      (rd_tag),
    // ... physical DDR3 pins ...
);
```

### Option C: Standalone `ddr3_top` (Custom PLL)

If you supply your own `clk_x1`, `clk_x4` (`0°`), `clk_x4_90` (`+90°` lag), `phy_rst`, and `sys_rst`, instantiate [`rtl/core/ddr3_top.v`](rtl/core/ddr3_top.v) directly (and optionally [`rtl/ddr3_async_adapter.v`](rtl/ddr3_async_adapter.v)).

---

## Native API Contract

- **Addressing:** Each `req_addr` addresses one **BL8 burst = 128 bits (16 bytes)** on a x16 DRAM:
  - `ADDR_MAP = "RBC"` (default): `{row[ROW_BITS-1:0], bank[2:0], col_burst[6:0]}` (best for streaming/video).
  - `ADDR_MAP = "BRC"`: `{bank[2:0], row[ROW_BITS-1:0], col_burst[6:0]}`.
- **Request Handshake:** A request is accepted on `posedge clk` when `req_valid && req_ready`. `req_ready` is purely registered and stays low until `init_done == 1`.
- **Byte Write Enables (`req_wstrb`):** Active-HIGH per byte (`16'hFFFF` writes all 16 bytes; bit `b` controls byte `req_wdata[8*b +: 8]`).
- **Read Responses:** Strictly **in-order** with respect to accepted reads; `rd_tag` echoes the `req_tag` captured when the read was accepted.
  - When `ASYNC_CLK = 0`: `rd_valid` has no backpressure — user logic must accept `rd_data` on every cycle `rd_valid == 1`.
  - When `ASYNC_CLK = 1`: standard valid/ready handshake (`rd_valid && rd_ready`); internal read-credit tracking guarantees `ddr3_top` never overflows the async read FIFO.
- **Diagnostics (`calib_info[31:0]`):** `{lane1_center[7:0], lane0_center[7:0], lane1_eye_width[7:0], lane0_eye_width[7:0]}` in `IODELAY` taps.

---

## Required Board Constraints (`.cst` & `.sdc`)

1. **PLL Placement (`INS_LOC`):**
   - **Tang Primer 20K (`GW2A-18C`):** Pin `u_rpll` to `PLL_L[0]` for calibrated HCLK0/HCLK1 write phase (also enable `set_option -use_sspi_as_gpio 1` and tie unused PCB pin `A[13]` LOW; `DDR3_nCS` is hardwired LOW on the PCB):
     ```tcl
     INS_LOC "u_ddr3/g_pll_gw2a.u_pll/u_rpll" PLL_L[0];
     ```
   - **Tang Console 138K (`GW5AST-138B`):** Pin `u_pll` to `PLL_B[2]` so `clk_x4` and `clk_x4_90` share matched `PBR0 → BANK6_HCLK` routing (critical in multi-PLL designs; downstream PLLs fed by `clk_out` should be held in `RESET(rst_out)` until `RESET_O` finishes):
     ```tcl
     INS_LOC "u_ddr3/g_pll_gw5a.u_pll/g_pll.u_pll" PLL_B[2];
     ```
2. **SDC Timing Constraints:** Constrain `clkin`, `clk_x4`, `clk_x4_90`, and `clk_x1` (derived from `*u_pll/u_clkdiv/CLKOUT`), and declare `set_clock_groups -asynchronous` between `clkin`, `clk_x1`, and any independent `usr_clk`. See ready-to-use templates in [`boards/`](boards/).

---

## Building & Running the Included Examples

The examples serve as templates for using QuickDDR3. To build them using Gowin EDA (tested with `V1.9.12.02_SP2`) and flash using `openFPGALoader`:

```bash
# Build Tang Primer 20K (GW2A-18C) Level 2 memtest (396 MHz) or 720p60 HDMI demo (297 MHz)
gw_sh boards/tang_primer_20k/memtest/build_l2/run.tcl
gw_sh boards/tang_primer_20k/fb_demo/build/run.tcl

# Build Tang Console 60K (GW5AT-60B) Level 2 memtest (400 MHz) or 720p60 HDMI demo (297 MHz)
gw_sh boards/tang_console_60k/memtest/build_l2/run.tcl
gw_sh boards/tang_console_60k/fb_demo/build/run.tcl

# Build Tang Console 138K (GW5AST-138B) Level 2 memtest (400 MHz) or 720p60 HDMI demo (297 MHz)
gw_sh boards/tang_console_138k/memtest/build_l2/run.tcl
gw_sh boards/tang_console_138k/fb_demo/build/run.tcl
```

Flash to volatile SRAM and monitor memtest UART results (`screen /dev/ttyUSB1 115200` on Linux):

```bash
# Tang Primer 20K
openFPGALoader -b tangprimer20k boards/tang_primer_20k/memtest/build_l2/impl/pnr/memtest_20k_l2.fs

# Tang Console 60K / 138K
openFPGALoader -c ft2232 boards/tang_console_60k/memtest/build_l2/impl/pnr/memtest_60k_l2.fs
openFPGALoader -c ft2232 boards/tang_console_138k/fb_demo/build/impl/pnr/fb_demo_138k.fs
```

<p align="center">
  <img src="boards/tang_primer_20k/fb_demo/captures/fb_demo_20k_sunset.png" width="46%" alt="Tang Primer 20K 720p60 HDMI Sunset" />
  <img src="boards/tang_console_60k/fb_demo/captures/fb_demo_60k_plasma.png" width="46%" alt="Tang Console 60K 720p60 HDMI Plasma" />
</p>
<p align="center">
  <em>Live 720p60 HDMI captures running QuickDDR3 on Tang Primer 20K (GW2A-18C) and Tang Console 60K (GW5AT-60B).</em>
</p>

---

## Simulation (Icarus Verilog + Micron DDR3 Model)

The testbench [`sim/tb_ddr3_ctrl.sv`](sim/tb_ddr3_ctrl.sv) verifies full JEDEC initialization, MPR read-eye calibration, streaming, partial byte masks, 8-bank random row thrashing, RAW/WAW hazards, refresh under load, and slow/fast `ddr3_async_adapter` CDC against Gowin's official `prim_sim.v` and Micron's strict `ddr3.sv` model:

```bash
# GW5A simulation (400 MHz DDR3-800, 8Gb x16)
GOWIN_HOME=/path/to/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim.sh
GOWIN_HOME=/path/to/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim.sh -Ptb_ddr3_ctrl.LOOKAHEAD=1

# GW2A simulation (396 MHz DDR3-800, 1Gb x16, CS#=0)
GOWIN_HOME=/path/to/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim_gw2a.sh
GOWIN_HOME=/path/to/gowin/IDE MICRON_DIR=/path/to/micron_ddr3 ./sim/run_sim_gw2a.sh -Ptb_ddr3_ctrl.LOOKAHEAD=1
```

---

## Repository Layout

```text
quickddr3/
├── rtl/
│   ├── quickddr3.v             # Single-module all-in-one wrapper (PLL + core + optional async bridge)
│   ├── ddr3_async_adapter.v    # Dual-clock Gray-code FIFO bridge with read-credit throttling
│   ├── core/                   # Vendor-neutral ddr3_top, ddr3_ctrl_core, ddr3_calib
│   └── phy/                    # gw5a/ and gw2a/ dual-HCLK PHYs & PLL sequencers
├── examples/
│   ├── memtest/                # Shared full-capacity stress test & UART benchmark
│   └── fb_demo/                # Shared 720p60 HDMI framebuffer + animated plasma/sunset showcase
├── boards/                     # Ready-to-build projects for Tang Primer 20K, Console 60K, Console 138K
└── sim/                        # Icarus Verilog + Micron DDR3 testbench & runner scripts
```

---

## License

- **QuickDDR3 RTL, examples, board wrappers, and testbench:** [Apache License 2.0](LICENSE) — Copyright 2026 nand2mario.
- **Vendored HDMI transmitter (`examples/fb_demo/hdmi2/`):** MIT License (from [hdl-util/hdmi](https://github.com/hdl-util/hdmi), see [`examples/fb_demo/hdmi2/LICENSE`](examples/fb_demo/hdmi2/LICENSE)).
