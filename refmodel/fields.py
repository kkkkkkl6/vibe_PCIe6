"""Pack and unpack the structures defined in defs/fields/*.yaml.

A structure is held as a Python int whose most significant byte is byte 0 (the first byte on the
wire), the same layout as the SystemVerilog packed structs in p6_fields_pkg.

    >>> from refmodel import fields
    >>> v = fields.pack("tlp_dw0", tlp_type=0x40, length=1)
    >>> fields.unpack("tlp_dw0", v)["length"]
    1
    >>> fields.to_bytes("tlp_dw0", v).hex()
    '40000001'
"""

from __future__ import annotations

from typing import Mapping

from refmodel.fields_gen import CONSTANTS, ENUMS, STRUCTS, TLP_TYPE_INFO  # noqa: F401  (re-exported)


def nbytes(struct: str) -> int:
    return STRUCTS[struct][0]


def field_names(struct: str) -> list[str]:
    return list(STRUCTS[struct][1])


def field_width(struct: str, name: str) -> int:
    return STRUCTS[struct][1][name][0]


def _as_int(struct: str, data: int | bytes | bytearray) -> int:
    n = nbytes(struct)
    if isinstance(data, (bytes, bytearray)):
        if len(data) != n:
            raise ValueError(f"{struct}: expected {n} bytes, got {len(data)}")
        return int.from_bytes(data, "big")
    if not 0 <= data < (1 << (8 * n)):
        raise ValueError(f"{struct}: value does not fit in {n} bytes")
    return data


def unpack(struct: str, data: int | bytes | bytearray) -> dict[str, int]:
    """Return {field: value} for every named field. Reserved bits are ignored."""
    v = _as_int(struct, data)
    out: dict[str, int] = {}
    for name, (_w, segs, _e, _c) in STRUCTS[struct][1].items():
        val = 0
        for hi, lo in segs:
            w = hi - lo + 1
            val = (val << w) | ((v >> lo) & ((1 << w) - 1))
        out[name] = val
    return out


def pack(struct: str, values: Mapping[str, int] | None = None, *, use_const: bool = True, **kw: int) -> int:
    """Build the structure from field values. Missing fields are 0 (or their fixed value if
    use_const). Reserved bits are 0. Raises on unknown fields or values that do not fit."""
    vals = dict(values or {}, **kw)
    fdefs = STRUCTS[struct][1]
    unknown = set(vals) - set(fdefs)
    if unknown:
        raise KeyError(f"{struct}: unknown fields {sorted(unknown)}")
    v = 0
    for name, (width, segs, _e, const) in fdefs.items():
        val = int(vals.get(name, const if (use_const and const is not None) else 0))
        if not 0 <= val < (1 << width):
            raise ValueError(f"{struct}.{name}: {val} does not fit in {width} bits")
        top = width
        for hi, lo in segs:
            w = hi - lo + 1
            top -= w
            v |= ((val >> top) & ((1 << w) - 1)) << lo
    return v


def to_bytes(struct: str, value: int) -> bytes:
    return value.to_bytes(nbytes(struct), "big")


def reserved_mask(struct: str) -> int:
    """Mask with 1s on every Reserved bit."""
    used = 0
    for _w, segs, _e, _c in STRUCTS[struct][1].values():
        for hi, lo in segs:
            used |= ((1 << (hi - lo + 1)) - 1) << lo
    return ((1 << (8 * nbytes(struct))) - 1) & ~used


def tlp_type_info(tlp_type: int) -> dict:
    defined, fc, has_data, hdr_dw, route, name = TLP_TYPE_INFO[tlp_type]
    return {"defined": defined, "fc": fc, "has_data": has_data, "hdr_dw": hdr_dw, "route": route, "name": name}
