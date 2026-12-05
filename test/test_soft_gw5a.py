#
# This file is part of LitePCIe.
#
# SPDX-License-Identifier: BSD-2-Clause

import re
import unittest

from migen import *
from migen.sim import passive

from litex.gen import *
from litex.build.generic_platform import *
from litex.build.gowin.platform import GowinPlatform

from litepcie.phy.soft import SoftPCIEPHY
from litepcie.phy.soft.serdes.gtr12_gw5a import (GW5APCIeSerDes, GW5ATXElectricalIdle, gw5a_pcie_csr_config,
    gw5a_tx_idle_reg, GW5A_TX_IDLE_VALUE, GW5A_TX_ACTIVE_VALUE)

_io = [
    ("clk50", 0, Pins("P16"), IOStandard("LVCMOS33")),
    ("pcie",  0, Subsignal("rst_n", Pins("L23"))),
]

class UPARPort:
    def __init__(self):
        self.addr   = Signal(24)
        self.wrdata = Signal(32)
        self.we     = Signal()
        self.done   = Signal()

class TestGW5ATXElectricalIdle(unittest.TestCase):
    def test_writes_on_changes(self):
        port = UPARPort()
        dut  = GW5ATXElectricalIdle(port, addr=0x8003a4)
        writes = []

        @passive
        def upar():
            while True:
                yield
                if (yield port.we):
                    for _ in range(3):
                        yield
                    writes.append(((yield port.addr), (yield port.wrdata)))
                    yield port.done.eq(1)
                    yield
                    yield port.done.eq(0)

        def stim():
            yield dut.idle.eq(1)
            for _ in range(30):
                yield
            yield dut.idle.eq(0)
            for _ in range(30):
                yield
            yield dut.idle.eq(1)
            for _ in range(30):
                yield

        run_simulation(dut, [stim(), upar()])
        # Written at start (idle), then on each change.
        self.assertEqual(writes, [
            (0x8003a4, GW5A_TX_IDLE_VALUE),
            (0x8003a4, GW5A_TX_ACTIVE_VALUE),
            (0x8003a4, GW5A_TX_IDLE_VALUE),
        ])

class TestGW5APCIeSerDes(unittest.TestCase):
    def elaborate(self, **kwargs):
        platform = GowinPlatform("GW5AST-LV138FPG676AES", _io, toolchain="gowin", devicename="GW5AST-138B")
        class DUT(LiteXModule):
            def __init__(self):
                self.cd_sys = ClockDomain()
                pads = platform.request("pcie")
                self.serdes = serdes = GW5APCIeSerDes(platform, pads,
                    link_clkin=platform.request("clk50"), link_clkin_freq=50e6, link_freq=75e6, **kwargs)
                self.phy = SoftPCIEPHY(platform, pads, serdes=serdes, data_width=64, link_freq=75e6)
        dut = DUT()
        return platform, str(platform.get_verilog(dut)), dut

    def test_elaborate(self):
        platform, verilog, dut = self.elaborate()
        self.assertIn("GTR12_QUAD", verilog)
        self.assertIn("GTR12_UPAR", verilog)
        for port in [r"\.LANE0_PCS_TX_O_FABRIC_CLK\s*\(", r"\.FABRIC_LN0_RXDATA_O\s*\(", r"\.FABRIC_LN0_RX_VLD_OUT\s*\("]:
            self.assertRegex(verilog, port)
        # Register configuration loaded by the toolchain.
        tcl = "\n".join(platform.toolchain.additional_tcl_commands)
        self.assertIn("set_csr gw5a_pcie.csr", tcl)
        # "pcie" shares the "pcie_link" clock of the serdes clocking.
        self.assertIs(dut.phy.cd_pcie.clk, dut.serdes.clocking.cd_pcie_link.clk)

    def test_link_cd(self):
        # "pcie_link" (and "pcie") on the clock of a clock domain of the caller.
        platform = GowinPlatform("GW5AST-LV138FPG676AES", _io, toolchain="gowin", devicename="GW5AST-138B")
        class DUT(LiteXModule):
            def __init__(self):
                self.cd_sys      = ClockDomain()
                self.cd_crg_link = ClockDomain()
                pads = platform.request("pcie")
                self.serdes = serdes = GW5APCIeSerDes(platform, pads, link_cd=self.cd_crg_link, link_freq=100e6)
                self.phy = SoftPCIEPHY(platform, pads, serdes=serdes, data_width=64, link_freq=100e6)
        dut = DUT()
        platform.get_verilog(dut)
        self.assertIs(dut.serdes.clocking.cd_pcie_link.clk, dut.cd_crg_link.clk)
        self.assertIs(dut.phy.cd_pcie.clk, dut.cd_crg_link.clk)

    def test_serdes_csrs_not_in_phy(self):
        # The caller's serdes keeps its CSRs: the PHY must not gather them again (two CSR banks
        # driving the same storages).
        platform, verilog, dut = self.elaborate()
        serdes_csrs = set(id(c) for c in dut.serdes.get_csrs())
        self.assertTrue(serdes_csrs)
        self.assertFalse(serdes_csrs & set(id(c) for c in dut.phy.get_csrs()))

    def test_csr_config(self):
        # Q0 lane 0 enabled at 2.5 Gb/s from QPLL0; the TX driver register left to the TX Electrical Idle writes.
        csr = gw5a_pcie_csr_config()
        self.assertIn("# q0.ln0.cfg_ln", csr)
        self.assertNotIn("q0.ln1.CDR", csr)
        self.assertNotIn(f"upar_write_driver({gw5a_tx_idle_reg(0):#08x},", csr)
        writes = re.findall(r"upar_write_driver\((0x[0-9a-fA-F]+),(0x[0-9a-fA-F]+)\)", csr)
        self.assertGreater(len(writes), 200)

if __name__ == "__main__":
    unittest.main()
