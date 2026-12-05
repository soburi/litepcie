#
# This file is part of LitePCIe.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen.sim import passive

from migen import *

from litepcie.phy.soft.tl.adapter      import TXAdapter, RXAdapter
from litepcie.phy.soft.tl.config_space import PCIeConfigSpace
from litepcie.phy.soft.tl.core         import SoftTransactionLayer

MSI_CTRL   = 0x48
MSI_ADR_LO = 0x4c
MSI_DATA   = 0x54

def swap(dw):
    return int.from_bytes(dw.to_bytes(4, "little"), "big")

class TestSoftTL(unittest.TestCase):
    def test_tx_adapter(self):
        # Beats to DWs: be=0 DWs dropped, last on the last valid DW, byte swap.
        for data_width, beats in [
            (64,  [(0x0000000200000001, 0xff, 0), (0x0000000000000003, 0x0f, 1)]),
            (64,  [(0x0000000200000001, 0xff, 0), (0x0000000400000003, 0xff, 1)]),
            (128, [(0x00000000000000030000000200000001, 0x0fff, 1)]),
            (128, [(0x00000004000000030000000200000001, 0xffff, 0), (0x5, 0x000f, 1)]),
        ]:
            dut = TXAdapter(data_width)
            out = []
            def generator():
                yield dut.source.ready.eq(1)
                for dat, be, last in beats:
                    yield dut.sink.dat.eq(dat)
                    yield dut.sink.be.eq(be)
                    yield dut.sink.last.eq(last)
                    yield dut.sink.valid.eq(1)
                    yield
                    while True:
                        if (yield dut.source.valid):
                            out.append(((yield dut.source.data), (yield dut.source.first), (yield dut.source.last)))
                        if (yield dut.sink.ready):
                            break
                        yield
                yield dut.sink.valid.eq(0)
                yield
            run_simulation(dut, generator())
            n = sum(bin(be).count("1")//4 for dat, be, last in beats)
            self.assertEqual([d for d, f, l in out], [swap(i + 1) for i in range(n)])
            self.assertEqual([f for d, f, l in out], [1] + [0]*(n - 1))
            self.assertEqual([l for d, f, l in out], [0]*(n - 1) + [1])

    def test_rx_adapter(self):
        # DWs to beats: be=0 past the end, a TLP starts on DW 0.
        for data_width, lengths in [(64, [3, 4, 5]), (128, [3, 4, 5, 8])]:
            dut = RXAdapter(data_width)
            ratio = data_width//32
            beats = []
            def generator():
                yield dut.source.ready.eq(1)
                for length in lengths:
                    for i in range(length):
                        yield dut.sink.data.eq(swap(i + 1))
                        yield dut.sink.first.eq(i == 0)
                        yield dut.sink.last.eq(i == length - 1)
                        yield dut.sink.valid.eq(1)
                        yield
                        if (yield dut.source.valid):
                            beats.append(((yield dut.source.dat), (yield dut.source.be), (yield dut.source.last)))
                yield dut.sink.valid.eq(0)
                yield
                if (yield dut.source.valid):
                    beats.append(((yield dut.source.dat), (yield dut.source.be), (yield dut.source.last)))
                yield
            run_simulation(dut, generator())
            expected = []
            for length in lengths:
                for b in range(0, length, ratio):
                    count = min(ratio, length - b)
                    dat = sum((b + j + 1) << 32*j for j in range(count))
                    be  = (1 << 4*count) - 1
                    expected.append((dat, be, int(b + ratio >= length)))
            self.assertEqual(beats, expected)

    def test_config_space(self):
        dut = PCIeConfigSpace(bar0_mask=0xfff00000)
        def read(adr):
            yield dut.adr.eq(adr//4)
            yield
            return (yield dut.dat_r)
        def write(adr, value, be=0xf):
            yield dut.adr.eq(adr//4)
            yield dut.dat_w.eq(value)
            yield dut.be.eq(be)
            yield dut.we.eq(1)
            yield
            yield dut.we.eq(0)
            yield
        def generator():
            self.assertEqual((yield from read(0x00)), 0x702110ee)
            self.assertEqual((yield from read(0x100)), 0) # No extended capabilities.
            # Capability list ends.
            ptr = (yield from read(0x34)) & 0xff
            caps = []
            while ptr:
                dw = yield from read(ptr)
                caps.append(dw & 0xff)
                ptr = (dw >> 8) & 0xff
            self.assertEqual(caps, [0x01, 0x05, 0x10])
            # BAR sizing.
            yield from write(0x10, 0xffffffff)
            self.assertEqual((yield from read(0x10)), 0xfff00000)
            # Command with byte enables, read-only bits kept.
            yield from write(0x04, 0xffffffff, be=0x1)
            self.assertEqual((yield from read(0x04)), 0x00100046)
            self.assertEqual((yield dut.mse), 1)
            self.assertEqual((yield dut.bme), 1)
            # Device Control: MPS/MRRS reset and write.
            self.assertEqual((yield dut.mps), 0)
            self.assertEqual((yield dut.mrrs), 2)
            yield from write(0x68, 0x00001030)
            self.assertEqual((yield dut.mps), 1)
            self.assertEqual((yield dut.mrrs), 1)
            # No power feature to enable: Aux Power PM (Device Control), ASPM Control and Clock PM (Link
            # Control) hardwired to 0, no ASPM or L0s/L1 latencies in Link Capabilities, no PME in PMC.
            yield from write(0x68, 0x00000700, be=0x2)
            self.assertEqual((yield from read(0x68)) & 0x0700, 0)
            yield from write(0x70, 0x00000103, be=0x3)
            self.assertEqual((yield from read(0x70)) & 0x0103, 0)
            self.assertEqual((yield from read(0x6c)) & 0x0003fc00, 0)
            self.assertEqual((yield from read(0x40)) >> 27, 0)
            yield from write(0x68, 0x00001030)
            # Unsupported Request Detected: set, write 1 to clear.
            yield dut.ur_detected.eq(1)
            yield
            yield dut.ur_detected.eq(0)
            yield
            self.assertEqual(((yield from read(0x68)) >> 19) & 1, 1)
            yield from write(0x68, 0x00080000, be=0x4)
            self.assertEqual(((yield from read(0x68)) >> 19) & 1, 0)
            # MSI.
            yield from write(0x4c, 0xfee00003)
            yield from write(0x50, 0x00000001)
            yield from write(0x54, 0xffff1234)
            yield from write(0x48, 0x00010000)
            self.assertEqual((yield dut.msi_enable), 1)
            self.assertEqual((yield dut.msi_address), 0x1fee00000)
            self.assertEqual((yield dut.msi_data), 0x1234)
        run_simulation(dut, generator())

    def test_config_space_gen3(self):
        # 8.0 GT/s: speeds in Link Capabilities (2), Secondary PCI Express Extended Capability at 0x100.
        dut = PCIeConfigSpace(bar0_mask=0xfff00000, nlanes=8, gen2_capable=True, gen3_capable=True)
        def read(adr):
            yield dut.adr.eq(adr//4)
            yield
            return (yield dut.dat_r)
        def generator():
            self.assertEqual((yield from read(0x6c)) & 0x3ff, 0x083) # x8, 8.0 GT/s.
            self.assertEqual((yield from read(0x8c)), 0b1110)
            self.assertEqual((yield from read(0x90)) & 0xf, 3)
            self.assertEqual((yield from read(0x100)), 0x00010019)
            lanes_eq = []
            for i in range(5):
                lanes_eq.append((yield from read(0x10c + 4*i)))
            self.assertEqual(lanes_eq, [0x7f7f7f7f]*4 + [0])
        run_simulation(dut, generator())

    def test_config_space_programmable(self):
        # Identification and Interrupt Pin from inputs, MSI-X capability, user capabilities after it.
        dut = PCIeConfigSpace(bar0_mask=0xfff00000, programmable=True, msix_vectors=4, cap_dwords=22)
        def read(adr):
            yield dut.adr.eq(adr//4)
            yield
            yield
            yield
            return (yield dut.dat_r)
        def write(adr, value, be=0xf):
            yield dut.adr.eq(adr//4)
            yield dut.dat_w.eq(value)
            yield dut.be.eq(be)
            yield dut.we.eq(1)
            yield
            yield dut.we.eq(0)
            yield
        caps_ram = [0x00140009 | (0xb8 << 8), 0, 0, 0, 0x00100009, 0, 0, 0]
        @passive
        def ram():
            while True:
                adr = (yield dut.cap_adr)
                yield dut.cap_dat.eq(caps_ram[adr] if adr < len(caps_ram) else 0)
                yield
        def generator():
            yield dut.vendor_id.eq(0x1af4)
            yield dut.device_id.eq(0x1044)
            yield dut.revision.eq(0x01)
            yield dut.class_code.eq(0x00ff00)
            yield dut.int_pin.eq(1)
            yield dut.cap_next.eq(0xa8)
            yield dut.msix_table.eq(0x800)
            yield dut.msix_pba.eq(0x840)
            yield
            self.assertEqual((yield from read(0x00)), 0x10441af4)
            self.assertEqual((yield from read(0x08)), 0x00ff0001)
            self.assertEqual((yield from read(0x3c)) >> 8 & 0xff, 1)
            # Capability list: PM, MSI, PCIe, MSI-X, then the user ones.
            ptr  = (yield from read(0x34)) & 0xff
            caps = []
            while ptr:
                dw = yield from read(ptr)
                caps.append((ptr, dw & 0xff))
                ptr = (dw >> 8) & 0xff
            self.assertEqual(caps, [(0x40, 0x01), (0x48, 0x05), (0x60, 0x10), (0x9c, 0x11), (0xa8, 0x09), (0xb8, 0x09)])
            # MSI-X: Table Size 4, Table/PBA, Enable and Function Mask.
            self.assertEqual((yield from read(0x9c)) >> 16, 3)
            self.assertEqual((yield from read(0xa0)), 0x800)
            self.assertEqual((yield from read(0xa4)), 0x840)
            yield from write(0x9c, 0xc0000000)
            self.assertEqual(((yield dut.msix_enable), (yield dut.msix_mask)), (1, 1))
            self.assertEqual((yield from read(0x9c)) >> 16, 0xc003)
            # Interrupt Status and Interrupt Disable.
            yield dut.intx.eq(1)
            yield
            self.assertEqual((yield from read(0x04)) >> 19 & 1, 1)
            yield from write(0x04, 0x00000400, be=0x2)
            self.assertEqual((yield dut.intx_disable), 1)
        run_simulation(dut, [generator(), ram()])

    def test_intx_messages(self):
        # Assert_INTA/Deassert_INTA Messages on the level changes, Deassert when the host disables INTx.
        dut = SoftTransactionLayer(bar0_mask=0xfff00000, programmable=True)
        tlps = []
        @passive
        def collect():
            yield dut.source.ready.eq(1)
            tlp = []
            while True:
                if (yield dut.source.valid):
                    tlp = [(yield dut.source.data)] if (yield dut.source.first) else tlp + [(yield dut.source.data)]
                    if (yield dut.source.last):
                        tlps.append(tlp)
                yield
        def cfg_write(reg, value):
            yield dut.sink.valid.eq(1)
            for i, dw in enumerate([0x01000044, 0x0f000000, reg << 26, value]):
                yield dut.sink.data.eq(dw)
                yield dut.sink.last.eq(i == 3)
                yield
                while not (yield dut.sink.ready):
                    yield
            yield dut.sink.valid.eq(0)
            yield dut.sink.last.eq(0)
        def generator():
            # No Interrupt Pin: nothing sent.
            yield dut.cfg.intx.eq(1)
            for i in range(16):
                yield
            self.assertEqual(tlps, [])
            yield dut.cfg.int_pin.eq(1)
            for i in range(16):
                yield
            yield dut.cfg.intx.eq(0)
            for i in range(16):
                yield
            yield dut.cfg.intx.eq(1)
            for i in range(16):
                yield
            yield from cfg_write(0x04 >> 2, 0x00000400) # Interrupt Disable.
            for i in range(16):
                yield
        run_simulation(dut, [generator(), collect()])
        msgs = [t for t in tlps if len(t) == 4 and (t[0] & 0xff) == 0x34]
        self.assertEqual([t[1] >> 24 for t in msgs], [0x20, 0x24, 0x20, 0x24])
        self.assertTrue(all(t[0] == 0x34 and t[2] == 0 and t[3] == 0 for t in msgs))

    def test_msi_not_starved(self):
        # LitePCIe transmits back to back under DMA: an MSI waits for one TLP at most, and it can't be
        # left to the gaps since DMA keeps running without the driver when it misses its interrupts.
        dut = SoftTransactionLayer(bar0_mask=0xfff00000)
        tx  = []
        def cfg_write(reg, value):
            # CfgWr0, 1 DW, First DW BE=0xf.
            yield dut.sink.valid.eq(1)
            for i, dw in enumerate([0x01000044, 0x0f000000, reg << 26, value]):
                yield dut.sink.data.eq(dw)
                yield dut.sink.last.eq(i == 3)
                yield
                while not (yield dut.sink.ready):
                    yield
            yield dut.sink.valid.eq(0)
            yield dut.sink.last.eq(0)
        @passive
        def collect():
            yield dut.source.ready.eq(1)
            while True:
                if (yield dut.source.valid):
                    tx.append(((yield dut.source.data), (yield dut.source.first), (yield dut.source.last)))
                yield
        @passive
        def ep():
            # 4 DW TLPs without gaps.
            yield dut.ep_sink.valid.eq(1)
            index = 0
            while True:
                yield dut.ep_sink.data.eq(0x40000000 | index)
                yield dut.ep_sink.first.eq(index == 0)
                yield dut.ep_sink.last.eq(index == 3)
                yield
                if (yield dut.ep_sink.ready):
                    index = (index + 1)%4
        def generator():
            yield from cfg_write(0x04 >> 2, 0x00000004) # Bus Master Enable.
            yield from cfg_write(MSI_ADR_LO >> 2, 0xfee00000)
            yield from cfg_write(MSI_DATA   >> 2, 0x00001234)
            yield from cfg_write(MSI_CTRL   >> 2, 0x00010000)
            for i in range(32):
                yield
            # Several interrupts, each one has to go through.
            for i in range(4):
                yield dut.msi.valid.eq(1)
                for wait in range(16):
                    yield
                    if (yield dut.msi.ready):
                        break
                else:
                    self.fail("MSI starved by the TLPs from LitePCIe")
                yield dut.msi.valid.eq(0)
                for j in range(64):
                    yield
            # LitePCIe isn't starved in return, and TLPs aren't mixed.
            tlps, tlp = [], []
            for data, first, last in tx:
                tlp = [data] if first else tlp + [data]
                if last:
                    tlps.append(tlp)
            msis = [t for t in tlps if t[-1] == 0x00001234]
            eps  = [t for t in tlps if t[0] >> 16 == 0x4000]
            self.assertEqual(len(msis), 4)
            self.assertTrue(all(len(t) == 4 for t in msis + eps))
            self.assertGreater(len(eps), 50)
        run_simulation(dut, [generator(), collect(), ep()])
