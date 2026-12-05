#!/usr/bin/env python3

#
# This file is part of LitePCIe.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Soft PCIe PHY bring-up on the Sipeed Tang Mega 138K Pro (GW5AST-138, GTR12 Q0 lane 0, Gen1 x1), over
UARTBone.

Full endpoint (SoftPCIEPHY on the GW5A PCIeSerDes, 128 KB BAR0, one DMA channel with its loopback, MSI).
The debug CSRs and LTSSM tracer are always there, the LTSSM is disabled at reset and by PERST#
(--ltssm-autostart for enumeration at boot). Control and status with bench/soft/status.py; the GTR12 lane
status (``serdes_gt_status``) and its registers through UPAR (``serdes_gt_upar_*``) for the transceiver.

Clocks: sys (--sys-clk-freq) and pcie_link (--link-freq, above the 62.5 MHz word rate) from the board's
50 MHz oscillator, independent from the slot's reference clock; the lane clock (62.5 MHz) from the GTR12
QPLL0 on the slot's 100 MHz reference clock.

source ~/litex/litex-env.sh
python3 bench/soft/tang_mega.py [--with-analyzer] [--driver] --build [--load]
"""

import os
import argparse

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex_boards.platforms import sipeed_tang_mega_138k_pro

from litex.soc.cores.clock.gowin_gw5a import GW5APLL
from litex.soc.integration.soc_core import SoCMini
from litex.soc.integration.builder import Builder

from litepcie.phy.soft                   import SoftPCIEPHY
from litepcie.phy.soft.serdes.gtr12_gw5a import GW5APCIeSerDes
from litepcie.software                   import generate_litepcie_software

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    """sys and the pcie_link clock from the board's 50 MHz oscillator (debug works without the slot)."""
    def __init__(self, platform, sys_clk_freq, link_freq):
        self.rst          = Signal()
        self.cd_sys       = ClockDomain()
        self.cd_crg_link  = ClockDomain() # pcie_link clock (the serdes makes "pcie_link" on it).

        # # #

        clk50 = platform.request("clk50")
        self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="main_pll")
        self.comb += pll.reset.eq(self.rst)
        pll.register_clkin(clk50, 50e6)
        pll.create_clkout(self.cd_sys,       sys_clk_freq)
        pll.create_clkout(self.cd_crg_link,  link_freq, with_reset=False)
        pll.add_generated_clock_constraints(platform) # Clock names for the false paths.

# Soft PHY SoC -------------------------------------------------------------------------------------

class SoftPHYSoC(SoCMini):
    def __init__(self, platform, sys_clk_freq=50e6, link_freq=75e6, ltssm_autostart=False,
        rx_idle_source="~astat5", with_analyzer=False, vendor_id=0x10ee, device_id=0x7021):
        SoCMini.__init__(self, platform, sys_clk_freq,
            ident         = "LitePCIe soft PHY bring-up on Tang Mega 138K Pro",
            ident_version = True,
        )

        # CRG --------------------------------------------------------------------------------------
        self.crg = CRG(platform, sys_clk_freq, link_freq)

        # UARTBone ---------------------------------------------------------------------------------
        self.add_uartbone()

        # PHY --------------------------------------------------------------------------------------
        pads = platform.request("pcie")
        self.serdes   = serdes = GW5APCIeSerDes(platform, pads, link_cd=self.crg.cd_crg_link, link_freq=link_freq,
            rx_idle_source = rx_idle_source)
        self.pcie_phy = pcie_phy = SoftPCIEPHY(platform, pads, serdes=serdes,
            data_width = 64,
            bar0_size  = 0x20000,
            link_freq  = link_freq,
            vendor_id  = vendor_id,
            device_id  = device_id,
        )
        pcie_phy.add_timing_constraints(self.crg.cd_sys.clk)
        pcie_phy.add_debug(enable_reset=int(ltssm_autostart))
        pcie_phy.add_ltssm_tracer()
        # Buffered descriptor tables: the table to splitter path of the DMA is the critical one at 50 MHz.
        self.add_pcie(phy=pcie_phy, ndmas=1, address_width=64, with_dma_loopback=True,
            dma_table_buffered=True)

        # Leds (active low) ------------------------------------------------------------------------
        # 0 TX ready (QPLL0 locked), 1 PERST# asserted, 2 RX idle, 3 link up, 4 L0, 5 heartbeat.
        leds = [platform.request("led_n", i) for i in range(6)]
        phy  = pcie_phy.phy_layer
        lane = serdes.lanes[0]
        heartbeat = Signal(26)
        self.sync += heartbeat.eq(heartbeat + 1)
        tx_ready = Signal()
        self.specials += MultiReg(serdes.gt.tx_ready, tx_ready)
        self.comb += [
            leds[0].eq(~tx_ready),
            leds[1].eq(~serdes.perst),
            leds[2].eq(~lane.rx_elecidle),
            leds[3].eq(~phy.ltssm.link_up),
            leds[4].eq(~phy.ltssm.l0),
            leds[5].eq(~heartbeat[25]),
        ]

        # Analyzer ---------------------------------------------------------------------------------
        if with_analyzer:
            from litescope import LiteScopeAnalyzer
            ltssm_state = Signal(6)
            self.specials += MultiReg(phy.ltssm.state, ltssm_state, "pcie_pipe")
            self.analyzer = LiteScopeAnalyzer([
                    lane.source.valid, lane.source.data, lane.source.ctrl,
                    lane.sink.valid,   lane.sink.data,   lane.sink.ctrl,
                    lane.rx_elecidle,  lane.tx_elecidle, lane.rx_errors, lane.ready,
                    phy.ts_chk.detected, phy.ts_chk.error, phy.eios_det.detected,
                    ltssm_state,
                ],
                depth        = 1024,
                clock_domain = "pcie_pipe",
                csr_csv      = "analyzer.csv",
            )

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="Soft PCIe PHY bring-up on the Tang Mega 138K Pro.")
    parser.add_argument("--build",           action="store_true", help="Build bitstream.")
    parser.add_argument("--load",            action="store_true", help="Load bitstream (volatile).")
    parser.add_argument("--sys-clk-freq",    default=50e6, type=float, help="System clock (Hz).")
    parser.add_argument("--link-freq",       default=75e6, type=float, help="pcie_link clock (Hz).")
    parser.add_argument("--rx-idle-source",  default="~astat5", choices=["~astat5", "elecidle", "none"],
        help="RX Electrical Idle source at reset (rx_idle CSR).")
    parser.add_argument("--vendor-id",       default=0x10ee, type=lambda x: int(x, 0), help="PCI vendor ID.")
    parser.add_argument("--device-id",       default=0x7021, type=lambda x: int(x, 0), help="PCI device ID (LitePCIe driver x1).")
    parser.add_argument("--with-analyzer",   action="store_true", help="LiteScope analyzer on the lane.")
    parser.add_argument("--ltssm-autostart", action="store_true", help="LTSSM enabled at reset, not disabled by PERST#.")
    parser.add_argument("--driver",          action="store_true", help="Generate the PCIe driver.")
    parser.add_argument("--output-dir",      default="build/soft_tang_mega", help="Build directory.")
    args = parser.parse_args()

    platform = sipeed_tang_mega_138k_pro.Platform(toolchain="gowin")
    soc      = SoftPHYSoC(platform,
        sys_clk_freq    = args.sys_clk_freq,
        link_freq       = args.link_freq,
        ltssm_autostart = args.ltssm_autostart,
        rx_idle_source  = args.rx_idle_source,
        with_analyzer   = args.with_analyzer,
        vendor_id       = args.vendor_id,
        device_id       = args.device_id,
    )
    builder = Builder(soc, output_dir=args.output_dir, csr_csv=os.path.join(args.output_dir, "csr.csv"))
    builder.build(run=args.build)

    if args.driver:
        generate_litepcie_software(soc, os.path.join(builder.output_dir, "driver"))

    if args.load:
        prog = platform.create_programmer()
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

if __name__ == "__main__":
    main()
