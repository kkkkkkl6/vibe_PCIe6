"""Golden vectors for the field definitions, worked out by hand from the PCIe 6.0 spec figures.

The SV-vs-Python cross-check (test_fields.py) only proves both sides follow the YAML. These
vectors check the YAML itself against the spec, so they are written independently of it.
Pure Python, no simulator.
"""

from __future__ import annotations

import random

import pytest

from refmodel import fields
from refmodel.fields_gen import STRUCTS


def hexbytes(struct: str, value: int) -> str:
    return fields.to_bytes(struct, value).hex(" ")


# (struct, field values, expected bytes, spec reference used to derive the bytes)
GOLDEN = [
    # Figure 2-40: MWr32, Length 1, Requester ID 0100h, Tag 02Ah, Address FEDCBA98h.
    ("tlp_mem32",
     dict(tlp_type=0x40, length=1, requester_id=0x0100, tag=0x02A, addr=0xFEDCBA98 >> 2),
     "40 00 00 01 01 00 00 2a fe dc ba 98", "Fig 2-6, 2-40"),
    # Figure 2-6: TC in B1[7:5], OHC in B1[4:0], TS B2[7:5], Attr B2[4:2], Length[9:8] in B2[1:0].
    ("tlp_dw0",
     dict(tlp_type=0x03, tc=0b101, ohc=0b00001, ts=0b001, attr=0b110, length=0x3FF),
     "03 a1 3b ff", "Fig 2-6"),
    # Figure 2-76: Completion, EP=0, LA[6] in B6[6], Tag 3FFFh, LA[5:2] in B10[7:4], Byte Count ABCh.
    # Lower Address 44h -> LA[6:2] = 10001b.
    ("tlp_cpl",
     dict(tlp_type=0x4A, length=1, completer_id=0x1234, lower_addr=0x44 >> 2, tag=0x3FFF,
          dest_bdf=0x0200, byte_count=0xABC),
     "4a 00 00 01 12 34 7f ff 02 00 1a bc", "Fig 2-76"),
    # Figure 2-42: CfgRd0, Register Number 3FFh in B10[3:0] B11[7:2].
    ("tlp_cfg",
     dict(tlp_type=0x04, length=1, requester_id=0x0000, tag=0x01, dest_bdf=0x0108, reg_num=0x3FF),
     "04 00 00 01 00 00 00 01 01 08 0f fc", "Fig 2-42"),
    # Figure 2-10: OHC-A4 PASID ABCDEh -> B1 = PASID[15:8], B2[3:0] = PASID[19:16], B3 = PASID[7:0].
    ("ohc_a4", dict(dest_seg=0x5A, pasid=0xABCDE, dsv=1, pv=1),
     "5a bc ca de", "Fig 2-10"),
    # Figure 2-11: OHC-A5 LA[1:0] in B3[4:3], Cpl Status in B3[2:0] (CA = 100b).
    ("ohc_a5", dict(lower_addr_lo=0b11, cpl_status=0b100),
     "00 00 00 1c", "Fig 2-11, Table 2-37"),
    # Figure 2-12: OHC-B PH B3[7:6], HV B3[5:4], AMA B3[3:1], AV B3[0].
    ("ohc_b", dict(st=0xBEEF, ph=0b10, hv=0b11, ama=0b101, av=1),
     "00 be ef bb", "Fig 2-12"),
    # Figure 4-30 / Table 4-17: Payload flit (01b), prior payload, DLLP type 0, Ack (01b), seq 2ABh.
    ("dlp", dict(flit_usage=1, prior_flit_payload=1, dllp_payload_type=0, replay_cmd=1,
                 seq_num=0x2AB, dllp_payload=0x12345678),
     "66 ab 12 34 56 78", "Fig 4-30, Table 4-17"),
    # Figure 3-11: UpdateFC-P, dedicated, VC0, HdrScale 01b, HdrFC 5Ah, DataScale 10b, DataFC 123h.
    ("dllp_fc", dict(fc_kind=0x8, hdr_scale=1, hdr_fc=0x5A, data_scale=2, data_fc=0x123),
     "80 56 a1 23", "Fig 3-11, Table 3-4"),
    # Figure 4-31: Optimized_Update_FC, VC 1, NP Hdr 12h, P Hdr 34h, P Data 567h.
    ("opt_update_fc", dict(vc=1, shared_np_hdr_fc=0x12, shared_p_hdr_fc=0x34, shared_p_data_fc=0x567),
     "11 23 45 67", "Fig 4-31"),
    # Figure 4-32: Flit_Marker, Flit_Status Poisoned (10b), PTM 1.
    ("flit_marker", dict(flit_status=2, ptm=1), "d0 00 00 00", "Fig 4-32, Table 4-19"),
    # Figure 3-15: Link Management DLLP type 28h, L0p.Priority 1, L0p.Cmd 3, Resp 5, Width 4.
    ("dllp_link_mgmt", dict(l0p_priority=1, l0p_cmd=3, response_payload=5, link_width=4),
     "28 00 13 54", "Fig 3-15"),
    # Table 4-25 symbol 4: Flit Mode supported, link speeds 1 0111b (up to 64 GT/s).
    ("ts_common", dict(ts_id=0xBC, link_num=0xF7, lane_num=0xF7, flit_mode_supported=1,
                       link_speeds=0b10111, sym6=0x4A, sym7=0x4A, sym8=0x4A, sym9=0x4A,
                       sym10_15=0x4A4A4A4A4A4A),
     "bc f7 f7 00 2f 00 4a 4a 4a 4a 4a 4a 4a 4a 4a 4a", "Table 4-25"),
]


@pytest.mark.parametrize("struct,values,expected,ref", GOLDEN, ids=[f"{g[0]}-{g[3]}" for g in GOLDEN])
def test_golden_pack(struct, values, expected, ref):
    assert hexbytes(struct, fields.pack(struct, values)) == expected


@pytest.mark.parametrize("struct,values,expected,ref", GOLDEN, ids=[f"{g[0]}-{g[3]}" for g in GOLDEN])
def test_golden_unpack(struct, values, expected, ref):
    got = fields.unpack(struct, bytes.fromhex(expected))
    for k, v in values.items():
        assert got[k] == v, f"{struct}.{k}"


def test_tlp_type_table_spot_checks():
    # Table 2-5 rows, checked by hand.
    assert fields.tlp_type_info(0x00) == dict(defined=True, fc="NONE", has_data=False, hdr_dw=1, route="NONE", name="NOP")
    assert fields.tlp_type_info(0x4A) == dict(defined=True, fc="CPL", has_data=True, hdr_dw=3, route="ID", name="CPLD")
    assert fields.tlp_type_info(0x60)["name"] == "MWR64"
    assert fields.tlp_type_info(0x60)["hdr_dw"] == 4
    assert fields.tlp_type_info(0x8D)["name"] == "FM_PREFIX"
    # Reserved codes still carry FC type and size (receivers must handle Flow Control for them).
    assert fields.tlp_type_info(0x07) == dict(defined=False, fc="CPL", has_data=True, hdr_dw=4, route="ID", name=None)
    assert fields.tlp_type_info(0xFF) == dict(defined=False, fc="PR", has_data=True, hdr_dw=7, route="ADDR64", name=None)
    # Defined (named) types in Table 2-5: 6 reads/cfg-reads, 2 Cpl, 2 MRd64, 6 Msg, MWr32, IOWr,
    # 2 CfgWr, 2 CplD, 3 AtomicOp32, DMWr32, MWr64, 3 AtomicOp64, 6 MsgD, DMWr64, 3 prefixes = 40.
    assert sum(fields.tlp_type_info(c)["defined"] for c in range(256)) == 40


def test_pack_unpack_round_trip():
    rng = random.Random(1)
    for struct, (_nb, fdefs) in STRUCTS.items():
        for _ in range(200):
            vals = {f: rng.getrandbits(w) for f, (w, *_r) in fdefs.items()}
            assert fields.unpack(struct, fields.pack(struct, vals, use_const=False)) == vals


def test_pack_rejects_bad_input():
    with pytest.raises(KeyError):
        fields.pack("tlp_dw0", nonexistent=1)
    with pytest.raises(ValueError):
        fields.pack("tlp_dw0", tc=8)
