#!/usr/bin/env python3
"""Histogram of logic levels between registers in a Yosys-mapped 7-series
netlist (write_json of a flattened synth_xilinx run).

Fabric levels count every LUT, MUXF7 and MUXF8 on a path. CARRY4 cells are
kept as their own group, because the dedicated carry chain is fast compared
with a trip through the fabric: each endpoint is classed by the fabric levels
of its deepest path, and each class is split into paths without and with a
carry chain (with the longest CARRY4 run on such a path). --count-carry
instead counts each CARRY4 as a level, as Vivado's report does.

Paths start at flip-flop and block-RAM outputs and at top-level inputs, and
end at flip-flop and block-RAM inputs, LUT-RAM write inputs and top-level
outputs. A LUT-RAM read is asynchronous: one level from its read address. One
endpoint is one input bit of one cell. No delays: this measures structure,
not timing.

Usage: logic_levels.py <netlist.json> [--top N] [--count-carry]
"""
import argparse
import collections
import json
import sys

LEVEL_CELLS = ("LUT1", "LUT2", "LUT3", "LUT4", "LUT5", "LUT6", "MUXF7", "MUXF8")
SEQ_PREFIX = ("FD", "RAMB", "SRL")
LUTRAM_PREFIX = ("RAM32", "RAM64", "RAM128", "RAM256")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("json")
    ap.add_argument("--top", type=int, default=15, help="list the N deepest endpoints")
    ap.add_argument("--count-carry", action="store_true", help="count each CARRY4 as a fabric level")
    a = ap.parse_args()

    d = json.load(open(a.json))
    mods = [m for m in d["modules"].values() if m.get("attributes", {}).get("top")]
    if not mods:
        sys.exit("no top module in the netlist (flatten it first)")
    m = mods[0]

    names = {}
    for nn, n in m["netnames"].items():
        for b in n["bits"]:
            if isinstance(b, int):
                names.setdefault(b, nn)
    driver = {}      # net bit -> driving combinational cell
    comb = {}        # cell -> (input bits, fabric weight, carry weight)
    endpoints = []   # (cell, type, port, bit)
    for cn, c in m["cells"].items():
        t = c["type"]
        dirs = c.get("port_directions", {})
        conns = c["connections"]
        outs = [b for p, bits in conns.items() if dirs.get(p) == "output" for b in bits if isinstance(b, int)]
        if t.startswith(LUTRAM_PREFIX):   # write side: endpoints; read side: one level
            rd = []
            for p, bits in conns.items():
                if dirs.get(p) != "input":
                    continue
                for b in bits:
                    if not isinstance(b, int):
                        continue
                    if p in ("ADDRA", "ADDRB", "ADDRC") or p.startswith("DPRA"):
                        rd.append(b)
                    else:
                        endpoints.append((cn, t, p, b))
            comb[cn] = (rd, 1, 0)
        elif t.startswith(SEQ_PREFIX):
            for p, bits in conns.items():
                if dirs.get(p) == "input":
                    endpoints.extend((cn, t, p, b) for b in bits if isinstance(b, int))
            continue   # outputs start paths (level 0)
        else:
            ins = [b for p, bits in conns.items() if dirs.get(p) == "input" for b in bits if isinstance(b, int)]
            carry = t == "CARRY4"
            comb[cn] = (ins, 1 if t in LEVEL_CELLS or (carry and a.count_carry) else 0,
                        1 if carry and not a.count_carry else 0)
        for b in outs:
            driver[b] = cn
    for pn, p in m["ports"].items():
        if p["direction"] == "output":
            endpoints.extend((pn, "port", pn, b) for b in p["bits"] if isinstance(b, int))

    sys.setrecursionlimit(1 << 20)
    depth = {}   # net bit -> (fabric levels, CARRY4 cells) of its deepest path

    def level(bit):
        if bit in depth:
            return depth[bit]
        cn = driver.get(bit)
        depth[bit] = (0, 0)     # register output, top input, constant; also breaks loops
        if cn is None:
            return depth[bit]
        ins, w, cw = comb[cn]
        f, c = max((level(b) for b in ins), default=(0, 0))
        depth[bit] = (f + w, c + cw)
        return depth[bit]

    plain = collections.Counter()   # fabric level -> endpoints whose deepest path has no carry chain
    carry = collections.Counter()   # ... and with one
    carry_len = collections.Counter()
    deepest = []
    for cn, t, p, b in endpoints:
        f, c = level(b)
        if c:
            carry[f] += 1
            carry_len[f] = max(carry_len[f], c)
        else:
            plain[f] += 1
        deepest.append((f, c, t, p, names.get(b, "?")))

    total = len(endpoints)
    top = max(list(plain) + list(carry))
    peak = max((plain[v] + carry[v]) for v in range(top + 1))
    what = "LUT + MUXF7/8 + CARRY4" if a.count_carry else "LUT + MUXF7/8; carry chains counted apart"
    print(f"{total} register / port input bits; fabric levels = {what}")
    print("lvl  no carry  w/ carry (max CARRY4)    cum   (# no carry, + with carry)")
    acc = 0
    for v in range(top + 1):
        n0, n1 = plain.get(v, 0), carry.get(v, 0)
        acc += n0 + n1
        if n0 + n1 == 0:
            continue
        bar = "#" * round(50 * n0 / peak) + "+" * round(50 * n1 / peak)
        cl = f"({carry_len[v]:2d})" if n1 else "    "
        print(f"{v:3d} {n0:9d} {n1:9d} {cl}      {100*acc/total:6.2f}%  {bar or '.'}")
    if a.top:
        print(f"\ndeepest {a.top} endpoints (fabric levels, CARRY4 cells):")
        for f, c, t, p, nn in sorted(deepest, reverse=True)[: a.top]:
            print(f"  {f:3d} {c:3d}  {t:10s} {p:8s} net {nn[:70]}")


if __name__ == "__main__":
    main()
