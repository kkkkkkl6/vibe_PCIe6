"""Extended capabilities of the Endpoint core read over the link, compared with what really happened on the link:
equalization results and presets (§7.7.6, §7.7.7), Flit Logging (§7.7.8), Device 3 (§7.7.9), Lane Margining (§7.7.10)."""

from __future__ import annotations

from dv.vip.link.rates import R32G, R64G

EXT_CAPS = {0x0001: 0x100, 0x0019: 0x160, 0x002A: 0x190, 0x0031: 0x1C0, 0x0032: 0x1E0, 0x002F: 0x220, 0x0027: 0x230}
WENC = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4}


class CapsCase:
    def __init__(self, test) -> None:
        self.t, self.rc = test, test.rc
        self.rd: dict[int, int] = {}

    def _read(self, *offs):
        for o in offs:
            self.rd[o] = (yield self.rc.cfg_rd(o)).dw

    async def after_enum(self) -> None:
        """Link and equalization status; then FBER measurement and the Flit Error Counter are started."""
        t, c, rc = self.t, self.t.cfg, self.rc
        assert rc.enum["ext_caps"] == EXT_CAPS, rc.enum["ext_caps"]
        nl = c["lanes"]
        await t._run_seq(self._read(0x194, 0x19C, 0x1CC, 0x224, 0x22C, 0x234, *range(0x1B0, 0x1C0, 4),
                                    *range(0x1D0, 0x1E0, 4), 0x238 + 4 * (nl - 1), 0x238 + 4 * nl), 400_000)
        rd, gt = self.rd, c.get("gt", 0)
        noeq = not gt                                       # EQ_CTRL = 10b on both ends: No Equalization Needed
        assert rd[0x194] == 1 | int(noeq) << 1 | 1 << 8, f"32.0 GT/s Capabilities {rd[0x194]:08x}"
        enh = 2 if noeq else 1
        assert rd[0x19C] == (0xF if gt >= 32 else 0) | enh << 6 | int(noeq) << 10, f"32.0 GT/s Status {rd[0x19C]:08x}"
        assert rd[0x1CC] == (0xF if gt == 64 else 0) | int(noeq) << 7, f"64.0 GT/s Status {rd[0x1CC]:08x}"
        eq = t.env.vip.partner.eq
        for rate, off, on in ((R32G, 0x1B0, gt >= 32), (R64G, 0x1D0, gt == 64)):
            for l in range(16):
                got = rd[off + (l & ~3)] >> 8 * (l & 3) & 0xFF
                if l >= nl:
                    want = 0                                # Lanes that do not exist
                elif not on:
                    want = 0xF0
                else:                                       # the last preset the VIP asked this transmitter for
                    want = eq.last_preset[(rate, t.env.channel.b_lane(l))] << 4
                assert got == want, f"Lane {l}, rate {rate}: Equalization Control {got:02x}, expected {want:02x}"
        assert rd[0x224] == 0x2E and rd[0x22C] == WENC[nl] | 3 << 3, f"Device 3: {rd[0x224]:08x} {rd[0x22C]:08x}"
        assert rd[0x234] == 0 and rd[0x238 + 4 * (nl - 1)] == 0x9C38 and (nl == 16 or rd[0x238 + 4 * nl] == 0)

        # writes: read-only and Reserved registers keep their value, the Disable bits of the 32.0 GT/s Control Register
        # change (No Equalization Needed Disable only where that is supported)
        def writes():
            for off in (0x168, 0x1C8, 0x234):
                old = (yield rc.cfg_rd(off)).dw
                yield rc.cfg_wr(off, ~old & 0xFFFFFFFF)
                new = (yield rc.cfg_rd(off)).dw
                assert new == old, f"{off:03x}h: {old:08x}, after a write {new:08x}"
            for v in (3, 0):
                yield rc.cfg_wr(0x198, v, be=0x1)
                new = (yield rc.cfg_rd(0x198)).dw
                assert new == v & (3 if noeq else 1), f"198h: wrote {v}, read {new:08x}"
        await t._run_seq(writes(), 400_000)

        def start():
            yield rc.cfg_wr(0x1E4, 1)                       # errors before L0 may be in the log: read them out
            for _ in range(5):
                yield rc.cfg_wr(0x1E4, 1)
            yield rc.cfg_wr(0x1F0, 1)
            yield rc.cfg_wr(0x1EC, 1 | 2 << 2 | 2 << 4, be=0x3)     # count invalid flits, trigger above 2
        self.inv0 = t.ev["rx_invalid"]
        await t._run_seq(start(), 100_000)
        self.inv1 = t.ev["rx_invalid"]

    async def after_traffic(self) -> None:
        t, c, rc = self.t, self.t.cfg, self.rc
        inv2 = t.ev["rx_invalid"]
        await t._run_seq(self._read(0x1E4, 0x1E8, 0x1EC, 0x1F4, 0x1F8, *range(0x1FC, 0x21C, 4)), 400_000)
        rd, inv3 = self.rd, t.ev["rx_invalid"]
        nl = c["lanes"]
        lanes = [rd[0x1FC + 4 * (l // 2)] >> 16 * (l & 1) & 0xFFFF for l in range(16)]
        t.logger.info("Flit Logging: log %08x %08x counter %08x, flits %d invalid %d, bits per Lane %s", rd[0x1E4], rd[0x1E8],
                      rd[0x1EC], rd[0x1F4], rd[0x1F8], lanes[:nl])
        assert rd[0x1F4] > 200 and not any(lanes[nl:])
        # started and read over the link: the count of the test before and after each of the two gives the limits
        assert inv2 - self.inv1 <= rd[0x1F8] <= inv3 - self.inv0, (rd[0x1F8], self.inv0, self.inv1, inv2, inv3)
        assert rd[0x1EC] >> 16 & 7 == WENC[nl]
        noisy = bool(c.get("crc") or c.get("fber"))
        assert rd[0x1E4] & 1 == int(noisy), f"Flit Error Log Valid {rd[0x1E4]:08x}"
        if c.get("fber"):
            assert all(lanes[:nl]), f"no corrected bits on some Lanes: {lanes}"
        else:
            assert not any(lanes), lanes
        # the trigger: more than 2 invalid flits (the counter leaks): an interrupt, here INTA
        gen = rd[0x1EC] >> 19 & 1
        if c.get("crc"):
            assert gen and rd[0x1E4] >> 15 & 1, f"{rd[0x1EC]:08x} {rd[0x1E4]:08x}"
        assert [m for m, _ in rc.messages] == [0x20] * gen, (rc.messages, gen)
        if gen:
            def clear():
                yield rc.cfg_wr(0x1EC, 0, be=0x3)
                yield rc.cfg_wr(0x1EC, 1 << 19, be=0x4)
                yield None
                for _ in range(200):
                    yield None
            await t._run_seq(clear(), 100_000)
            assert [m for m, _ in rc.messages] == [0x20, 0x24], rc.messages
            rc.messages.clear()
