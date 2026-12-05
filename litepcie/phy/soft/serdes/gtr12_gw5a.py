#
# This file is part of LitePCIe.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Soft PCIe PHY lane transceiver for the Gowin GW5AST-138 (Gen1, x1): one GTR12 lane of the Q0 quad
(LiteICLink GTR12).

The GTR12 lane runs a raw PCS (8b/10b in the fabric) at 2.5 Gb/s: 20-bit PMA, TX/RX buffer gears 1:2,
40-bit fabric words (4 Symbols) on the PCS fabric clocks (62.5 MHz), K28.5 comma alignment in the PCS. The
quad is configured by register writes (gw5a/pcie_2g5_q0_x1.csr) generated from gw5a/gen_toml.py with
Gowin's serdes_toml_to_csr and loaded by the Gowin toolchain (set_csr): QPLL0 on the 100 MHz Q0 REFCLK0
(the slot's reference clock on the Tang Mega 138K Pro, the pins of the device's PCIe lanes).

Clocks:
- "pcie_pipe": the lane's TX fabric clock (62.5 MHz, from QPLL0, so from the host's reference clock).
- "pcie_rx0": the lane's RX fabric clock (recovered); the RX words carry a valid (RX interface FIFO).
- "pcie_link": from a fabric PLL on a local clock (``link_clkin``), independent from the host's reference
  clock: the soft PHY crosses between "pcie_pipe" and "pcie_link" with asynchronous FIFOs, and
  ``link_freq`` above the 62.5 MHz word rate leaves the margin (no common clock needed at 2.5 GT/s x1).
- "sys": the GTR12 control logic, its UPAR (register access) and the quad AHB clock.

TX Electrical Idle: the lane's TX driver control register written through UPAR on each change of the
LTSSM's tx_elecidle (as Gowin's USB 3 PHY IP and USB3-PIPE's GW5 SerDes: 0x1 idle, 0x7 active). The
write takes a few "sys" cycles: an EIOS is on the line before the driver goes idle.

RX Electrical Idle: selectable at run time (``rx_idle`` CSR): the lane's analog status bit 5 inverted
(USB3-PIPE's choice on the same board), RXELECIDLE, or never idle.

Receiver detection: stubbed (always present, add-in card: the host is there).
"""

import os

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect     import stream
from litex.soc.interconnect.csr import *

from litepcie.phy.soft.datapath    import RXErrorSubstitution
from litepcie.phy.soft.serdes.base import PCIeSerDes

# Constants ----------------------------------------------------------------------------------------

# TX Electrical Idle: lane TX driver control register (Q0: 0x8003a4, Q1: 0x9003a4, 0x200 per lane), as
# written by Gowin's USB 3 PHY IP on its TxElecIdle changes (measured by USB3-PIPE on hardware).
GW5A_TX_IDLE_VALUE   = 0x1
GW5A_TX_ACTIVE_VALUE = 0x7

def gw5a_tx_idle_reg(lane, position="Q0"):
    return {"Q0": 0x8003a4, "Q1": 0x9003a4}[position] + 0x200*lane

def gw5a_pcie_csr_config(nlanes=1):
    """GTR12 register configuration of the Q0 lanes at 2.5 Gb/s (see gw5a/gen_toml.py)."""
    return open(os.path.join(os.path.dirname(__file__), "gw5a", f"pcie_2g5_q0_x{nlanes}.csr")).read()

# GW5A TX Electrical Idle --------------------------------------------------------------------------

class GW5ATXElectricalIdle(LiteXModule):
    """TX driver control register written through a GTR12UPAR user port (addr/wrdata/we, done) on each
    change of ``idle`` (asynchronous), in "sys". The register is written at start (idle at reset)."""
    def __init__(self, upar, addr, idle_value=GW5A_TX_IDLE_VALUE, active_value=GW5A_TX_ACTIVE_VALUE):
        self.idle   = Signal() # i: Asynchronous.
        self.writes = Signal(16) # o: Register writes done (bring-up).

        # # #

        idle    = Signal(reset=1)
        written = Signal()
        current = Signal()
        self.specials += MultiReg(self.idle, idle, reset=1)
        self.comb += [
            upar.addr.eq(addr),
            upar.wrdata.eq(Mux(current, idle_value, active_value)),
        ]
        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(idle != written,
                NextValue(current, idle),
                NextState("WRITE")
            )
        )
        fsm.act("WRITE",
            upar.we.eq(1),
            If(upar.done,
                NextValue(written, current),
                NextValue(self.writes, self.writes + 1),
                NextState("IDLE")
            )
        )

# GW5A PCIe Clocking -------------------------------------------------------------------------------

class GW5APCIeClocking(LiteXModule):
    """"pcie_link" from a fabric PLL on a local clock (clkin, clkin_freq), reset while not locked."""
    def __init__(self, platform, clkin, clkin_freq, link_freq):
        self.cd_pcie_link = ClockDomain()
        self.locked       = Signal()

        # # #

        from litex.soc.cores.clock.gowin_gw5a import GW5APLL
        self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="pcie_link_pll")
        pll.register_clkin(clkin, clkin_freq)
        pll.create_clkout(self.cd_pcie_link, link_freq, with_reset=False)
        self.specials += AsyncResetSynchronizer(self.cd_pcie_link, ~pll.locked)
        self.comb += self.locked.eq(pll.locked)

class GW5APCIeExternalClocking(LiteXModule):
    """"pcie_link" on the clock of a clock domain of the caller (ex: an output of the CRG's PLL): same clock
    Signal ("pcie" shares it too), reset synchronized from rst (default: the "sys" reset)."""
    def __init__(self, cd, rst=None):
        self.cd_pcie_link = ClockDomain()

        # # #

        self.cd_pcie_link.clk = cd.clk
        self.specials += AsyncResetSynchronizer(self.cd_pcie_link, ResetSignal("sys") if rst is None else rst)

# GW5A PCIe SerDes ---------------------------------------------------------------------------------

class GW5APCIeSerDes(PCIeSerDes):
    """GW5AST-138 Gen1 x1 PCIeSerDes on the Q0 lane 0 GTR12 (fixed pins: the device's PCIe lane 0).

    pads: ``rst_n`` (PERST#, as the boards' ``pcie`` resource). link_clkin/link_clkin_freq: local clock of
    the "pcie_link" PLL (link_freq), or link_cd: a clock domain of the caller (link_freq, its clock constrained by
    the caller) whose clock "pcie_link" uses. csr_config: GTR12 register configuration (default: gw5a_pcie_csr_config()).
    rx_disparity_check: running disparity check of the received Symbols (lookups in logic, off by default:
    GowinSynthesis can merge registered lookups into wrong block ROMs, see LiteICLink's GTR12Decoder).
    """
    def __init__(self, platform, pads, link_clkin=None, link_clkin_freq=None, link_cd=None, link_freq=100e6,
        csr_config=None, position="Q0", lane=0, pll="QPLL0", skp_interval=None,
        rx_disparity_check=False, rx_idle_source="~astat5"):
        assert link_freq > 62.5e6 # Above the word rate (4 Symbols per 62.5 MHz cycle).
        assert rx_idle_source in ["~astat5", "elecidle", "none"]
        from liteiclink.serdes.gtr12_gw5 import GTR12

        PCIeSerDes.__init__(self, 1)
        self.platform  = platform
        self.pads      = pads
        self.link_freq = link_freq
        self.perst     = Signal() # o ("sys"): PERST# asserted.

        # # #

        lane_if = self.lanes[0]

        # PERST# -----------------------------------------------------------------------------------
        rst_n = pads.rst_n if hasattr(pads, "rst_n") else pads.perst
        self.specials += MultiReg(~rst_n, self.perst)

        # Clocking ---------------------------------------------------------------------------------
        assert (link_clkin is None) or (link_cd is None)
        if link_clkin is not None:
            self.clocking = GW5APCIeClocking(platform, link_clkin, link_clkin_freq, link_freq)
        if link_cd is not None:
            self.clocking = GW5APCIeExternalClocking(link_cd)

        # GTR12 lane -------------------------------------------------------------------------------
        if csr_config is None:
            csr_config = gw5a_pcie_csr_config(nlanes=1)
        rx_cd = "pcie_rx0"
        gt = GTR12(platform,
            linerate    = 2.5e9,
            csr_config  = csr_config,
            data_width  = 40,
            position    = position,
            lane        = lane,
            pll         = pll,
            tx_polarity = lane_if.tx_polarity,
            rx_polarity = lane_if.rx_polarity,
            csr_name    = "gw5a_pcie.csr",
        )
        gt.add_status_csr()
        gt.upar.add_csr()
        self.gt = gt = ClockDomainsRenamer({"tx": "pcie_pipe", "rx": rx_cd})(gt)

        # Controls ---------------------------------------------------------------------------------
        rx_reset = Signal()
        self.specials += MultiReg(lane_if.rx_reset, rx_reset)
        self.comb += [
            gt.tx_enable.eq(~self.perst),
            gt.rx_enable.eq(~self.perst & ~rx_reset),
        ]
        # Ready: TX initialized (the LTSSM waits for the host's Training Sequences).
        self.specials += [
            MultiReg(gt.tx_ready, lane_if.ready, "pcie_pipe"),
            MultiReg(gt.tx_ready, self.ready,    "pcie_link"),
        ]

        # TX Electrical Idle (UPAR writes of the TX driver control register) -----------------------
        self.tx_idle = tx_idle = GW5ATXElectricalIdle(gt.upar, gw5a_tx_idle_reg(lane, position))
        self.comb += tx_idle.idle.eq(lane_if.tx_elecidle)

        # TX datapath: Symbols to the fabric 8b/10b encoder ("pcie_pipe") ---------------------------
        xcvr_sink = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.comb += xcvr_sink.ready.eq(1)
        for i in range(4):
            self.comb += [
                gt.encoder.k[i].eq(xcvr_sink.ctrl[i]),
                gt.encoder.d[i].eq(xcvr_sink.data[8*i:8*(i+1)]),
            ]

        # RX datapath: decoded Symbols with the RX words valid (rx clock domain) --------------------
        xcvr_source = stream.Endpoint([("data", 32), ("ctrl", 4)])
        rx_valid = Signal()
        self.sync.pcie_rx0 += rx_valid.eq(gt.rx_valid) # Decoders latency.
        self.comb += xcvr_source.valid.eq(rx_valid)
        for i in range(4):
            self.comb += [
                xcvr_source.ctrl[i].eq(gt.decoders[i].k),
                xcvr_source.data[8*i:8*(i+1)].eq(gt.decoders[i].d),
            ]
        err = ClockDomainsRenamer(rx_cd)(RXErrorSubstitution(gt.decoders, clock_domain=rx_cd,
            with_disparity=rx_disparity_check))
        self.submodules += err
        self.comb += xcvr_source.connect(err.sink)
        self.add_lane_datapaths(lane_if, xcvr_sink, err.source, rx_cd=rx_cd, skp_interval=skp_interval)
        self.add_rx_errors(lane_if, err.error, rx_cd)

        # RX Electrical Idle -----------------------------------------------------------------------
        self._rx_idle = CSRStorage(fields=[
            CSRField("source", size=2, offset=0, reset={"~astat5": 0, "elecidle": 1, "none": 2}[rx_idle_source],
                values=[
                    ("``0b00``", "Lane analog status bit 5 inverted."),
                    ("``0b01``", "RXELECIDLE."),
                    ("``0b10``", "Never idle."),
                ]),
        ])
        rx_elecidle = Signal()
        self.comb += Case(self._rx_idle.fields.source, {
            0         : rx_elecidle.eq(~gt.astat[5]),
            1         : rx_elecidle.eq(gt.rx_elecidle),
            "default" : rx_elecidle.eq(0),
        })
        self.add_rx_elecidle_filter(lane_if, rx_elecidle)

        # Receiver detection / rate ----------------------------------------------------------------
        self.add_receiver_detection_stub(lane_if)
        self.comb += self.rate_done.eq(1) # 2.5 GT/s only.

        # Status (bring-up) ------------------------------------------------------------------------
        self._status = CSRStatus(fields=[
            CSRField("perst",       size=1,  offset=0,  description="PERST# asserted."),
            CSRField("tx_ready",    size=1,  offset=1,  description="GTR12 TX ready (PLL locked)."),
            CSRField("rx_ready",    size=1,  offset=2,  description="GTR12 RX ready."),
            CSRField("rx_elecidle", size=1,  offset=3,  description="RX Electrical Idle (selected source, raw)."),
            CSRField("idle_writes", size=16, offset=16, description="TX driver register writes (Electrical Idle changes)."),
        ])
        self.specials += MultiReg(rx_elecidle, self._status.fields.rx_elecidle)
        self.comb += [
            self._status.fields.perst.eq(self.perst),
            self._status.fields.tx_ready.eq(gt.tx_ready),
            self._status.fields.rx_ready.eq(gt.rx_ready),
            self._status.fields.idle_writes.eq(tx_idle.writes),
        ]

    def add_timing_constraints(self, sys_clk):
        platform = self.platform
        gt       = self.gt
        platform.add_period_constraint(gt.cd_tx.clk, 1e9/gt.tx_clk_freq)
        platform.add_period_constraint(gt.cd_rx.clk, 1e9/gt.rx_clk_freq)
        clks = [gt.cd_tx.clk, gt.cd_rx.clk]
        if isinstance(getattr(self, "clocking", None), GW5APCIeClocking):
            self.clocking.pll.add_generated_clock_constraints(platform)
        if hasattr(self, "clocking"):
            clks.append(self.clocking.cd_pcie_link.clk)
        platform.add_false_path_constraints(sys_clk, *clks) # All pairs (asynchronous domains).
