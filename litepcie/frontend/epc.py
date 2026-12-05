# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026 LitePCIe contributors

from migen import *
from migen.genlib.misc import WaitTimer

from litex.gen import LiteXModule
from litex.soc.interconnect import wishbone
from litex.soc.interconnect.csr import CSRStorage, CSRStatus
from litex.soc.interconnect.csr_eventmanager import EventManager, EventSourceLevel

from litepcie.core import LitePCIeEndpoint
from litepcie.frontend.wishbone import LitePCIeWishboneMaster, map_wishbone_dat

# LitePCIe EPC Outbound ----------------------------------------------------------------------------

class LitePCIeEPCOutbound(LiteXModule):
    """Wishbone window on the memory of the host.

    The window is made of ``slots`` slots of ``slot_size`` bytes. Each slot has a 64-bit bus
    address of the host, aligned on 4 KiB, with bit 0 set when the slot is mapped. An access to a
    slot is issued as a Memory Read or Write Request of one Dword at the address of the slot
    plus the offset of the access in the slot; the byte selects of a write are its Byte Enables.
    An access to a slot that is not mapped, or one the host does not complete, reads all ones.
    Each access has its own identifier: a completion that arrives after its read timed out is
    dropped instead of being taken as the data of a later read.
    """
    def __init__(self, endpoint, slots=32, slot_size=0x10000, qword_aligned=False):
        assert slot_size >= 0x1000
        self.bus      = wishbone.Interface(data_width=32, address_width=32, addressing="word")
        self.slot     = Signal(max=max(slots, 2))
        self.base     = Signal(64)
        self.base_we  = Signal()
        self.size     = slots*slot_size

        # # #

        offset_bits = log2_int(slot_size) - 2 # In Dwords.
        index_bits  = log2_int(slots)

        # Slots.
        table   = Memory(64, slots)
        wr_port = table.get_port(write_capable=True)
        rd_port = table.get_port(async_read=True)
        self.specials += table, wr_port, rd_port
        self.comb += [
            wr_port.adr.eq(self.slot),
            wr_port.dat_w.eq(self.base),
            wr_port.we.eq(self.base_we),
            rd_port.adr.eq(self.bus.adr[offset_bits:offset_bits + index_bits]),
        ]

        # Registered before the Request: keeps the translation out of the path to the packetizer.
        address = Signal(64)
        mapped  = Signal()
        self.id = access_id = Signal(8)

        # Timeout.
        self.timeout = timeout = WaitTimer(2**16)

        # Get Master port from Crossbar.
        port = endpoint.crossbar.get_master_port()
        self.comb += [
            port.source.channel.eq(port.channel),
            port.source.first.eq(1),
            port.source.last.eq(1),
            port.source.adr.eq(address),
            port.source.req_id.eq(endpoint.phy.id),
            port.source.tag.eq(0),
            port.source.user_id.eq(access_id),
            port.source.len.eq(1),
            port.source.dat.eq(self.bus.dat_w),
            port.source.first_be.eq(Mux(self.bus.we, self.bus.sel, 0xf)),
        ]

        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(self.bus.stb & self.bus.cyc,
                NextValue(address, Cat(Constant(0, 12), rd_port.dat_r[12:]) +
                    Cat(Constant(0, 2), self.bus.adr[:offset_bits])),
                NextValue(mapped, rd_port.dat_r[0] & (self.bus.sel != 0)),
                NextValue(access_id, access_id + 1),
                NextState("ISSUE")
            )
        )
        fsm.act("ISSUE",
            If(~mapped,
                self.bus.dat_r.eq(0xffffffff),
                self.bus.ack.eq(1),
                NextState("IDLE")
            ).Elif(self.bus.we,
                NextState("ISSUE-WRITE")
            ).Else(
                NextState("ISSUE-READ")
            )
        )
        fsm.act("ISSUE-WRITE",
            timeout.wait.eq(1),
            port.source.valid.eq(1),
            port.source.we.eq(1),
            If(port.source.ready | timeout.done,
                self.bus.ack.eq(1),
                NextState("IDLE")
            )
        )
        fsm.act("ISSUE-READ",
            timeout.wait.eq(1),
            port.source.valid.eq(1),
            port.source.we.eq(0),
            If(port.source.ready | timeout.done,
                NextState("RECEIVE-READ-COMPLETION")
            )
        )
        # Completions are always accepted: one that is not for the pending read is dropped.
        completion = Signal()
        read_error = Signal()
        self.comb += [
            port.sink.ready.eq(1),
            completion.eq(port.sink.valid & port.sink.first & (port.sink.user_id == access_id)),
            read_error.eq(timeout.done | (completion & port.sink.err)),
        ]
        fsm.act("RECEIVE-READ-COMPLETION",
            timeout.wait.eq(1),
            If(completion | timeout.done,
                If(read_error,
                    self.bus.dat_r.eq(0xffffffff),
                ).Else(
                    map_wishbone_dat(
                        address       = port.sink.adr,
                        data          = port.sink.dat,
                        wishbone_dat  = self.bus.dat_r,
                        qword_aligned = qword_aligned,
                    ),
                ),
                self.bus.ack.eq(1),
                NextState("IDLE")
            )
        )

# LitePCIe EPC MSI-X -------------------------------------------------------------------------------

class LitePCIeEPCMSIX(LiteXModule):
    """MSI-X Table and PBA in BAR0, and the messages.

    The Table (``nvectors`` entries of 4 Dwords, vectors masked at reset) is at ``table_offset`` in BAR0,
    the PBA right after it. Host accesses to them (``hit`` on ``adr``, the Dword offset in BAR0) are
    served here, one Dword at a time. ``raise_valid``/``raise_num`` set the Pending Bit of a vector; a
    pending vector that is not masked is sent as a Memory Write of its Message Data to its Message
    Address while MSI-X is enabled, not masked by the Function Mask and Bus Master is enabled, then
    its Pending Bit is cleared. Pending Bits are cleared while MSI-X is disabled.
    """
    def __init__(self, endpoint, nvectors):
        assert 1 <= nvectors <= 64
        self.table_offset = Signal(32) # i: byte offset in BAR0, 8-byte aligned.
        self.enable       = Signal()   # i: MSI-X Enable.
        self.mask         = Signal()   # i: Function Mask.
        self.bme          = Signal()   # i: Bus Master Enable.
        self.raise_valid  = Signal()   # i
        self.raise_num    = Signal(11) # i
        self.pending      = Signal(nvectors) # o: Pending Bits.
        # BAR0 accesses.
        self.adr          = Signal(30) # i: Dword offset in BAR0.
        self.hit          = Signal()   # o
        self.stb          = Signal()   # i
        self.we           = Signal()   # i
        self.sel          = Signal(4)  # i
        self.dat_w        = Signal(32) # i
        self.dat_r        = Signal(32) # o
        self.ack          = Signal()   # o

        # # #

        table_dws = 4*nvectors
        pba_dws   = 2*((nvectors + 63)//64)
        table    = Memory(32, table_dws, init=[0, 0, 0, 1]*nvectors) # Not a CSR memory: BAR0 only.
        bar_port = table.get_port(write_capable=True, we_granularity=8)
        msg_port = table.get_port()
        self.specials += table, bar_port, msg_port

        # Host accesses ----------------------------------------------------------------------------
        table_adr = Signal(30)
        pba_adr   = Signal(30)
        in_table  = Signal()
        in_pba    = Signal()
        vmask     = Signal(nvectors, reset=2**nvectors - 1) # Vector Control Mask Bits.
        self.comb += [
            table_adr.eq(self.adr - self.table_offset[2:]),
            pba_adr.eq(self.adr - self.table_offset[2:] - table_dws),
            in_table.eq((self.adr >= self.table_offset[2:]) & (table_adr < table_dws)),
            in_pba.eq((self.adr >= (self.table_offset[2:] + table_dws)) & (pba_adr < pba_dws)),
            self.hit.eq(in_table | in_pba),
            bar_port.adr.eq(table_adr),
            bar_port.dat_w.eq(self.dat_w),
        ]
        pending_dws = Array(Cat(self.pending, Constant(0, 32*pba_dws - nvectors))[32*i:32*(i + 1)]
            for i in range(pba_dws))
        ack       = Signal()
        ack_table = Signal()
        pba_dat   = Signal(32)
        self.comb += [
            If(self.stb & ~ack & in_table & self.we, bar_port.we.eq(self.sel)),
            self.ack.eq(ack),
            self.dat_r.eq(Mux(ack_table, bar_port.dat_r, pba_dat)),
        ]
        self.sync += [
            ack.eq(self.stb & ~ack),
            ack_table.eq(in_table),
            pba_dat.eq(pending_dws[pba_adr[:max(log2_int(pba_dws, need_pow2=False), 1)]]),
        ]
        for i in range(nvectors):
            self.sync += If(self.stb & ~ack & in_table & self.we & self.sel[0] & (table_adr == 4*i + 3),
                vmask[i].eq(self.dat_w[0])
            )

        # Messages ---------------------------------------------------------------------------------
        vector  = Signal(max=max(nvectors, 2))
        active  = Signal()
        ready   = Signal(nvectors)
        clear   = Signal(nvectors)
        msg_adr = Signal(64)
        msg_dat = Signal(32)
        self.comb += [
            active.eq(self.enable & ~self.mask & self.bme),
            ready.eq(self.pending & ~vmask),
        ]
        self.sync += [
            If(~self.enable,
                self.pending.eq(0)
            ).Else(
                self.pending.eq((self.pending & ~clear) |
                    Mux(self.raise_valid, Array(Constant(1 << i, nvectors) for i in range(nvectors))[self.raise_num[:max(bits_for(nvectors - 1), 1)]], 0) &
                    Replicate(self.raise_num < nvectors, nvectors))
            )
        ]

        port = endpoint.crossbar.get_master_port()
        self.comb += [
            port.source.channel.eq(port.channel),
            port.source.first.eq(1),
            port.source.last.eq(1),
            port.source.adr.eq(Cat(Constant(0, 2), msg_adr[2:])),
            port.source.req_id.eq(endpoint.phy.id),
            port.source.tag.eq(0),
            port.source.user_id.eq(0),
            port.source.len.eq(1),
            port.source.dat.eq(msg_dat),
            port.source.first_be.eq(0xf),
            port.source.we.eq(1),
            port.sink.ready.eq(1),
        ]

        select = None
        for i in reversed(range(nvectors)):
            stmt = NextValue(vector, i)
            select = If(ready[i], stmt) if select is None else If(ready[i], stmt).Else(select)
        self.fsm = fsm = FSM(reset_state="IDLE")
        fsm.act("IDLE",
            If(active & (ready != 0),
                select,
                NextState("READ-ADR-LO")
            )
        )
        fsm.act("READ-ADR-LO",
            msg_port.adr.eq(Cat(Constant(0, 2), vector)),
            NextState("READ-ADR-HI")
        )
        fsm.act("READ-ADR-HI",
            msg_port.adr.eq(Cat(Constant(1, 2), vector)),
            NextValue(msg_adr[:32], msg_port.dat_r),
            NextState("READ-DATA")
        )
        fsm.act("READ-DATA",
            msg_port.adr.eq(Cat(Constant(2, 2), vector)),
            NextValue(msg_adr[32:], msg_port.dat_r),
            NextState("WAIT-DATA")
        )
        fsm.act("WAIT-DATA",
            NextValue(msg_dat, msg_port.dat_r),
            NextState("SEND")
        )
        fsm.act("SEND",
            port.source.valid.eq(1),
            If(port.source.ready,
                clear.eq(Array(Constant(1 << i, nvectors) for i in range(nvectors))[vector]),
                NextState("IDLE")
            )
        )

# LitePCIe EPC -------------------------------------------------------------------------------------

class LitePCIeEPC(LiteXModule):
    """Firmware-controlled endpoint with one fixed BAR0.

    ABI v2, one 32-bit word per register (v3 adds the registers from 0x4c, with a PHY that has a
    programmable configuration space, ``phy.config``: the soft PHY with ``programmable_config``):

    ======  ================  ==================================================================
    Offset  Register          Description
    ======  ================  ==================================================================
    0x00    control           Bit 0: link enable. Bit 1: BAR0 enable. Bit 2: BAR0 serviced by
                              the firmware instead of the ``bus`` master.
    0x04    bar0_base         CPU address BAR0 is mapped at on ``bus``, taken while BAR0 is
                              disabled.
    0x08    bar0_size         Size of BAR0.
    0x0c    link_status       Bit 0: link up.
    0x10    version           2, or 3 with the v3 registers.
    0x14    access_info       Host access to service. Bit 31: pending. Bit 30: write.
                              Bits 23-8: identifier. Bits 3-0: byte selects of the Dword.
    0x18    access_offset     Offset of the Dword in BAR0.
    0x1c    access_data       Dword of a write.
    0x20    access_response   Dword returned to a read.
    0x24    access_done       Write the identifier in bits 15-0 to complete the access; bit 31
                              fails it. A write with another identifier is ignored.
    0x28    outbound_slot     Slot of the outbound window written by outbound_base_hi.
    0x2c    outbound_base_lo  Bits 31-12 of the host bus address of the slot. Bit 0: mapped.
    0x30    outbound_base_hi  Bits 63-32 of the address. Its write takes both words.
    0x34    outbound_info     Bits 15-0: number of slots. Bits 23-16: log2 of the slot size.
    0x38    msi               Write the number of the MSI to send.
    0x3c    msi_status        Bit 0: the MSI is not sent yet.
    0x40    ev_status         Bit 0: a host access is pending.
    0x44    ev_pending        Same, as an interrupt source.
    0x48    ev_enable         Bit 0: enables the interrupt.
    0x4c    cfg_id            v3. Bits 15-0: Vendor ID. Bits 31-16: Device ID.
    0x50    cfg_class         v3. Bits 7-0: Revision ID. Bits 31-8: Class Code.
    0x54    cfg_subsys        v3. Bits 15-0: Subsystem Vendor ID. Bits 31-16: Subsystem ID.
    0x58    cfg_intx          v3. Bit 0: Interrupt Pin INTA#. Bit 1: INTx level, sent while the
                              link is enabled.
    0x5c    cfg_cap_next      v3. Offset of the first user capability, 0 for none.
    0x60    cfg_cap_adr       v3. Dword of the user capability area written by cfg_cap_dat.
    0x64    cfg_cap_dat       v3. Its write stores the Dword in the area.
    0x68    cfg_status        v3. Bit 0: Interrupt Disable. Bit 1: MSI-X Enable. Bit 2: MSI-X
                              Function Mask. Bit 3: Bus Master Enable. Bit 4: MSI Enable.
                              Bits 15-8: offset of the user capability area. Bits 23-16: its
                              size in Dwords.
    0x6c    msix_table        v3. Offset of the MSI-X Table in BAR0 (8-byte aligned), the PBA
                              right after it (16 bytes per vector).
    0x70    msix              v3. Write the number of the MSI-X vector to send.
    0x74    msix_status       v3. Bit 0: a vector is pending. Bits 26-16: number of vectors.
    ======  ================  ==================================================================

    Host requests to a disabled BAR0 are terminated: writes are dropped and reads return all ones.
    A failed access is terminated the same way. v2: the configuration space is the PHY's. v3: the
    header, the Interrupt Pin and the user capabilities are written while the link is disabled;
    the MSI-X Table and PBA are served here, not by the firmware, and a pending vector is sent
    once the host unmasks it.
    """
    def __init__(self, phy, outbound_slots=32, outbound_slot_size=0x10000, msix_vectors=None):
        config = getattr(phy, "config", None) # Programmable configuration space (soft PHY).
        if msix_vectors is None:
            msix_vectors = getattr(phy, "msix_vectors", 0) if config is not None else 0
        assert (msix_vectors == 0) or (config is not None)
        self.control          = CSRStorage(3)
        self.bar0_base        = CSRStorage(32)
        self.bar0_size        = CSRStatus(32, reset=phy.bar0_size)
        self.link_status      = CSRStatus(1)
        self.version          = CSRStatus(32, reset=2 if config is None else 3)
        self.access_info      = CSRStatus(32)
        self.access_offset    = CSRStatus(32)
        self.access_data      = CSRStatus(32)
        self.access_response  = CSRStorage(32)
        self.access_done      = CSRStorage(32)
        self.outbound_slot    = CSRStorage(16)
        self.outbound_base_lo = CSRStorage(32)
        self.outbound_base_hi = CSRStorage(32)
        self.outbound_info    = CSRStatus(32,
            reset=outbound_slots | (log2_int(outbound_slot_size) << 16))
        self.msi              = CSRStorage(8)
        self.msi_status       = CSRStatus(1)
        self.ev               = EventManager()
        self.ev.access        = EventSourceLevel()
        self.ev.finalize()
        if config is not None:
            self.cfg_id       = CSRStorage(32, reset=(config.device_id.reset.value << 16) | config.vendor_id.reset.value)
            self.cfg_class    = CSRStorage(32, reset=config.class_code.reset.value << 8)
            self.cfg_subsys   = CSRStorage(32,
                reset=(config.subsys_id.reset.value << 16) | config.subsys_vendor_id.reset.value)
            self.cfg_intx     = CSRStorage(2)
            self.cfg_cap_next = CSRStorage(8)
            self.cfg_cap_adr  = CSRStorage(8)
            self.cfg_cap_dat  = CSRStorage(32)
            self.cfg_status   = CSRStatus(32)
            self.msix_table   = CSRStorage(32)
            self.msix         = CSRStorage(16)
            self.msix_status  = CSRStatus(32)

        # # #

        link_enable = self.control.storage[0]
        bar_enable  = self.control.storage[1]
        bar_trap    = self.control.storage[2]

        bar0_base = Signal(32)
        self.sync += If(~bar_enable, bar0_base.eq(self.bar0_base.storage))

        # Endpoint / Inbound -----------------------------------------------------------------------
        self.endpoint = ResetInserter()(LitePCIeEndpoint(phy,
            endianness    = phy.endianness,
            address_width = 64))
        # The firmware can take long to service a trapped access: buffer the requests behind it so
        # that they do not hold the Completions of the outbound reads it issues meanwhile.
        self.mmap = ResetInserter()(LitePCIeWishboneMaster(self.endpoint,
            base_address         = bar0_base,
            qword_aligned        = phy.qword_aligned,
            request_buffer_depth = 8))
        self.bus = wishbone.Interface()
        mmap_bus = self.mmap.bus

        # Firmware-serviced accesses: one Dword of a host request at a time.
        access_id   = Signal(16)
        access_ack  = Signal()
        access_hide = Signal() # The identifier changes in the cycle after the completion.
        pending     = Signal()
        bar_offset  = Signal(30) # Dword offset of the access in BAR0.
        msix_hit    = Signal()   # Access to the MSI-X Table/PBA, served by the gateware.
        msix_ack    = Signal()
        msix_dat_r  = Signal(32)
        self.comb += [
            bar_offset.eq((mmap_bus.adr - bar0_base[2:]) & ((phy.bar0_size - 1) >> 2)),
            pending.eq(mmap_bus.cyc & mmap_bus.stb & bar_enable & bar_trap & ~access_hide & ~msix_hit),
            access_ack.eq(pending & self.access_done.re &
                (self.access_done.storage[:16] == access_id)),
            self.access_info.status.eq(Cat(mmap_bus.sel, Constant(0, 4), access_id,
                Constant(0, 6), mmap_bus.we, pending)),
            self.access_offset.status.eq(Cat(Constant(0, 2), bar_offset)),
            self.access_data.status.eq(mmap_bus.dat_w),
            self.ev.access.trigger.eq(pending),
        ]
        self.sync += [
            access_hide.eq(access_ack),
            If(access_ack, access_id.eq(access_id + 1)),
        ]

        self.comb += [
            self.endpoint.reset.eq(~link_enable),
            self.mmap.reset.eq(~link_enable),
            phy.reset.eq(~link_enable),
            self.link_status.status.eq(phy._link_status.fields.status),
            If(~bar_enable,
                # Terminate the request instead of stalling the host.
                mmap_bus.ack.eq(mmap_bus.cyc & mmap_bus.stb),
                mmap_bus.dat_r.eq(0xffffffff),
            ).Elif(msix_hit,
                mmap_bus.ack.eq(msix_ack),
                mmap_bus.dat_r.eq(msix_dat_r),
            ).Elif(bar_trap,
                mmap_bus.ack.eq(access_ack),
                mmap_bus.dat_r.eq(Mux(self.access_done.storage[31], 0xffffffff,
                    self.access_response.storage)),
            ).Else(
                mmap_bus.connect(self.bus),
            ),
        ]

        # Outbound ---------------------------------------------------------------------------------
        self.outbound = ResetInserter()(LitePCIeEPCOutbound(self.endpoint,
            slots         = outbound_slots,
            slot_size     = outbound_slot_size,
            qword_aligned = phy.qword_aligned))
        self.outbound_bus  = self.outbound.bus
        self.outbound_size = self.outbound.size
        self.comb += [
            self.outbound.reset.eq(~link_enable),
            self.outbound.slot.eq(self.outbound_slot.storage),
            self.outbound.base.eq(Cat(self.outbound_base_lo.storage, self.outbound_base_hi.storage)),
            self.outbound.base_we.eq(self.outbound_base_hi.re),
        ]

        # MSI --------------------------------------------------------------------------------------
        msi = getattr(phy, "msi", None)
        if msi is not None:
            msi_pending = Signal()
            self.sync += [
                If(self.msi.re,
                    msi_pending.eq(1)
                ).Elif(msi.ready | ~link_enable,
                    msi_pending.eq(0)
                )
            ]
            self.comb += [
                msi.valid.eq(msi_pending),
                msi.dat.eq(self.msi.storage),
                self.msi_status.status.eq(msi_pending),
            ]

        # Configuration Space ----------------------------------------------------------------------
        if config is not None:
            self.comb += [
                config.vendor_id.eq(self.cfg_id.storage[:16]),
                config.device_id.eq(self.cfg_id.storage[16:]),
                config.revision.eq(self.cfg_class.storage[:8]),
                config.class_code.eq(self.cfg_class.storage[8:]),
                config.subsys_vendor_id.eq(self.cfg_subsys.storage[:16]),
                config.subsys_id.eq(self.cfg_subsys.storage[16:]),
                config.int_pin.eq(self.cfg_intx.storage[0]),
                config.intx.eq(self.cfg_intx.storage[1] & link_enable),
                config.cap_next.eq(self.cfg_cap_next.storage),
                config.cap_we.eq(self.cfg_cap_dat.re),
                config.cap_adr.eq(self.cfg_cap_adr.storage),
                config.cap_dat.eq(self.cfg_cap_dat.storage),
                self.cfg_status.status.eq(Cat(config.intx_disable, config.msix_enable, config.msix_mask,
                    config.bme, config.msi_enable, Constant(0, 3), Constant(config.cap_base, 8),
                    Constant(config.cap_dwords, 8))),
            ]

        # MSI-X ------------------------------------------------------------------------------------
        if config is not None:
            msix_status = Cat(Constant(0, 16), Constant(msix_vectors, 11))
            if msix_vectors:
                self.msix_engine = msix = ResetInserter()(LitePCIeEPCMSIX(self.endpoint, msix_vectors))
                table_offset = Cat(Constant(0, 3), self.msix_table.storage[3:])
                self.comb += [
                    msix.reset.eq(~link_enable),
                    msix.table_offset.eq(table_offset),
                    msix.enable.eq(config.msix_enable),
                    msix.mask.eq(config.msix_mask),
                    msix.bme.eq(config.bme),
                    msix.raise_valid.eq(self.msix.re),
                    msix.raise_num.eq(self.msix.storage),
                    config.msix_table.eq(table_offset), # BIR 0.
                    config.msix_pba.eq(table_offset + 16*msix_vectors),
                ]
                self.comb += [
                    msix.adr.eq(bar_offset),
                    msix.stb.eq(mmap_bus.cyc & mmap_bus.stb & bar_enable & msix.hit),
                    msix.we.eq(mmap_bus.we),
                    msix.sel.eq(mmap_bus.sel),
                    msix.dat_w.eq(mmap_bus.dat_w),
                    msix_hit.eq(msix.hit),
                    msix_ack.eq(msix.ack),
                    msix_dat_r.eq(msix.dat_r),
                ]
                msix_status = Cat(msix.pending != 0, Constant(0, 15), Constant(msix_vectors, 11))
            self.comb += self.msix_status.status.eq(msix_status)
