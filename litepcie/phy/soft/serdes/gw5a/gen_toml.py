#!/usr/bin/env python3

#
# This file is part of LitePCIe.
#
# SPDX-License-Identifier: BSD-2-Clause

"""GW5AST-138 GTR12 soft PCIe PHY lane configuration TOML (Q0 lanes, the PCIe lanes of the device).

Usage (from this directory):

    python3 gen_toml.py base.toml --nlanes 1 > pcie_2g5_q0_x1.toml
    $GOWIN_HOME/IDE/bin/serdes_toml_to_csr.dist/serdes_toml_to_csr_138k.bin \
        $PWD/pcie_2g5_q0_x1.toml -o $PWD/pcie_2g5_q0_x1.csr --comment

(Gowin IDE 1.9.12.04: absolute paths required.)

base.toml: the SerDes TOML that the Gowin IDE 1.9.12.04 writes for a GW5AST-138 PCI Express controller
IP on the Q0 lanes (100 MHz Q0 REFCLK0, Tang Mega 138K Pro), all lanes disabled: the GTR12 defaults
of the Q0 quad in the schema of this IDE version. The soft PHY lane settings are applied on it:

- Q0 enabled, 100 MHz REFCLK0 (the slot's reference clock) through refimux0 to QPLL0.
- Lanes 0..nlanes-1 at 2.5 Gb/s, raw 20-bit PMA (8b/10b in the fabric), TX/RX buffer gears 1:2: 40-bit
  fabric words (4 Symbols) at 62.5 MHz, K28.5 comma alignment in the PCS, TX lane clock from QPLL0.
- Keys of the newer schema missing from the base (quad bias, MIPI clock, shared RX width, digital
  signal detect) at their disabled/default values, as in USB3-PIPE's gw5/gen_toml_q0.py.
"""

import re
import argparse

parser = argparse.ArgumentParser(description="GW5AST-138 soft PCIe PHY GTR12 TOML.")
parser.add_argument("base",                                                       help="Base TOML (see the docstring).")
parser.add_argument("--nlanes", default=1,      type=int, choices=[1, 2, 4],      help="Number of lanes (Q0 lane 0 first).")
parser.add_argument("--pll",    default="qpll0", choices=["qpll0", "qpll1"],      help="TX lane clock PLL.")
parser.add_argument("--rate",   default="2.5G", choices=["2.5G", "5G"],           help="Line rate.")
args = parser.parse_args()

t = open(args.base).read()

def section(t, name, f):
    m = re.search(r"(?ms)^\[" + re.escape(name) + r"\]\s*$(.*?)(?=^\[|\Z)", t)
    return t[:m.start(1)] + f(m.group(1)) + t[m.end(1):]

def setkv(body, k, v):
    if re.search(rf"(?m)^{k}\s*=", body):
        return re.sub(rf"(?m)^{k}\s*=.*$", f"{k} = {v}", body)
    return body.rstrip("\n") + f"\n{k} = {v}\n\n"

def setkvs(body, kvs):
    for k, v in kvs.items():
        body = setkv(body, k, v)
    return body

# Newer schema keys at their defaults.
quad_kvs = {
    "mclk_freq" : '"0M"',
    "gpio_freq" : '"0M"',
    "bias_tc"   : '"0"',
    "bias_res"  : '"0"',
}
lane_kvs = {
    "cpll_to_mipi_enable"     : "false",
    "cpll_to_mipi_freq"       : '"0M"',
    "rx_seperated_width_mode" : '"share"',
    "rxsd_use_dlogic"         : "false",
}
for q in ["q0", "q1"]:
    t = section(t, q, lambda b: setkvs(b, quad_kvs))
    for l in range(4):
        t = section(t, f"{q}.ln{l}", lambda b: setkvs(b, lane_kvs))

# Q0: 100 MHz REFCLK0.
t = section(t, "q0", lambda b: setkvs(b, {
    "enable"                   : "true",
    "ref_pad0_freq"            : '"100M"',
    "refimux0_sel"             : 0,
    "qpll0_ref_sel"            : 0,
    "qpll1_ref_sel"            : 0,
    "rx_quad_clk_internal_sel" : '"LN0_PMA_RX_CLK"',
}))

# Lanes.
for n in range(args.nlanes):
    t = section(t, f"q0.ln{n}", lambda b: setkvs(b, {
        "enable"            : "true",
        "tx_data_rate"      : f'"{args.rate}"',
        "rx_data_rate"      : f'"{args.rate}"',
        "width_mode"        : 20,
        "tx_gear_rate"      : '"1:2"',
        "rx_gear_rate"      : '"1:2"',
        "encode_mode"       : '"OFF"',
        "decode_mode"       : '"OFF"',
        "word_align_enable" : "true",
        "comma"             : '"K28.5"',
        "comma_mask"        : '"1111111111"',
        "loopBack"          : '"OFF"',
        "pcs_tx_clk_src"    : {"qpll0": 1, "qpll1": 2}[args.pll],
        "tx_if_cfg_mst_sel" : '"q0.ln0"',
    }))

print(f"# GW5AST-138 Q0 lanes 0-{args.nlanes - 1}: 100 MHz REFCLK0, {args.pll.upper()}, {args.rate}b/s, "
      f"raw 20-bit PMA, 40-bit fabric, K28.5 alignment.")
print(t, end="")
