# Field definitions (single source of truth)

Each YAML file here describes bit-field layouts from the PCIe 6.0 spec. `scripts/gen_fields.py` (`make gen`) turns them into:

| Output | Used by |
|---|---|
| `rtl/ctrl/common/p6_fields_pkg.sv` | RTL: packed structs, enums, get/set functions for split fields, TLP type table |
| `refmodel/fields_gen.py` | Python reference models and testbenches: `pack()` / `unpack()`, enums, TLP type table |
| `dv/unit/fields/p6_fields_xcheck.sv` | Cross-check test: SV and Python must agree bit for bit |
| `docs/gen/fields.md` | Field reference tables |

Generated files are committed. Never edit them by hand; CI fails if they are out of date.

## Format

```yaml
structs:
  <name>:                    # lower_snake_case, no SystemVerilog keywords
    bytes: 4                 # total size
    ref: "2.2.1.2, Fig 2-6"  # spec reference
    include: [tlp_dw0]       # optional: copy fields of other structs (same byte positions)
    fields:
      - {name: tc, loc: "B1[7:5]", desc: "Traffic Class"}
      - {name: length, loc: "B2[1:0] B3[7:0]"}          # pieces listed MSB-first
      - {name: vc, loc: "[30:28]"}                      # or bit numbers over the whole struct
      - {name: indicator, loc: "[31]", const: 1}         # fixed value (documentation + default)
      - {name: cpl_status, loc: "B3[2:0]", enum: cpl_status}
enums:
  <name>: {width: 2, ref: "...", values: {A: 0, B: 1}}
constants:
  <NAME>: {value: 0x1E, width: 8, desc: "..."}
```

**Bit order.** Byte 0 is the first byte of the structure (first on the wire). In the flat vector of an N-byte struct, byte 0 is bits `[8N-1 : 8N-8]` and bit 7 of a byte is its most significant bit, so the vector reads exactly like the spec figures from left to right. `loc: "[k]"` uses this same numbering (as in the spec's DLP and DLLP-payload figures).

Bits not covered by any field are Reserved: they are written as 0 and ignored on read.
