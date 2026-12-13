#!/usr/bin/env python3
"""KiCad: ground/power/UART checks + WireViz export from a schematic.

Usage:  python um982_checks_wireviz.py project.kicad_sch [--out harness.yml] [--len 0.5]
Needs kicad-cli (KiCad 8+) on PATH, or pass an existing netlist with --netlist file.xml.

Conventions the checks rely on:
  * ground nets are named GND*, AGND, CHASSIS, PE ; supply nets +3V3, +5V, VCC...
  * external connectors (the loom) use refs J* / X*.  Board-level parts are everything else.
  * each net that touches two different J/X connectors becomes a wire; connector pairs
    become one cable each (W1, W2...).
"""
import argparse, os, re, subprocess, sys, tempfile
import xml.etree.ElementTree as ET
from collections import defaultdict

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
import wv

GND_RE = re.compile(r"^/?(A?GND\w*|CHASSIS|PE|0V)$", re.I)
SUP_RE = re.compile(r"^/?(\+?\d+V\d*|VCC\w*|VDD\w*|\+?5V|\+?3V3)$", re.I)
NET_V = {"+3V3": 3.3, "3V3": 3.3, "+5V": 5.0, "5V": 5.0}


def get_netlist(sch, netlist):
    if netlist:
        return ET.parse(netlist).getroot()
    out = os.path.join(tempfile.mkdtemp(), "n.xml")
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
                    "-o", out, sch], check=True)
    return ET.parse(out).getroot()


def load(root):
    comps = {c.get("ref"): c for c in root.iter("comp")}
    nets = {}
    for n in root.iter("net"):
        nets[n.get("name")] = [(x.get("ref"), x.get("pin"), x.get("pinfunction") or x.get("pin"),
                                x.get("pintype") or "") for x in n.iter("node")]
    return comps, nets


def checks(comps, nets):
    res = []  # (level, msg)
    add = lambda lv, m: res.append((lv, m))
    gnd_nets = [n for n in nets if GND_RE.match(n)]
    if not gnd_nets:
        add("ERROR", "No ground net found (expected a net named GND).")
    # every ground-function pin must be on a ground net
    for n, nodes in nets.items():
        for ref, pin, fn, pt in nodes:
            is_g = bool(re.search(r"(^|_)(GND|SHLD|SHIELD)$", fn, re.I))
            if is_g and not GND_RE.match(n):
                add("ERROR", f"{ref}.{fn} (pin {pin}) is on net '{n}', not ground.")
            if GND_RE.match(n) and re.search(r"(VCC|VBUS|^TX|^RX|SIG)", fn, re.I):
                add("ERROR", f"{ref}.{fn} is shorted to ground net '{n}'.")
    # floating / single-node nets
    for n, nodes in nets.items():
        if len(nodes) == 1 and not n.lower().startswith("unconnected"):
            add("WARN", f"Net '{n}' has only one pin ({nodes[0][0]}.{nodes[0][2]}).")
    for n, nodes in nets.items():
        if n.lower().startswith("unconnected"):
            r, p, fn, _ = nodes[0]
            if re.search(r"(VCC|GND|TX|RX|ANT)", fn, re.I):
                add("ERROR", f"{r}.{fn} is unconnected.")
    # multiple ground nets: flag, since a loom wants one star point
    if len(gnd_nets) > 1:
        add("WARN", "Several ground nets (" + ", ".join(gnd_nets) +
            "): confirm they join at ONE point (star) to avoid ground loops.")
    # supply range for the receiver
    for ref, c in comps.items():
        if "UM982" not in (c.findtext("value") or "") + (c.findtext("libsource/part") or ""):
            continue
        for n, nodes in nets.items():
            for r, p, fn, pt in nodes:
                if r == ref and fn == "VCC":
                    v = NET_V.get(n.lstrip("/").upper())
                    if v is None:
                        add("WARN", f"{ref}.VCC on '{n}': voltage unknown, board takes 3.3-5.0 V.")
                    elif not 3.3 <= v <= 5.0:
                        add("ERROR", f"{ref}.VCC on {v} V, board takes 3.3-5.0 V.")
                if r == ref and fn == "USB_VBUS":
                    others = [x for x in nodes if x[0] == ref and x[2] == "VCC"]
                    if others:
                        add("WARN", f"{ref}: USB_VBUS and VCC share net '{n}': back-feed risk if USB and the loom both supply it.")
        # UART pairing: TXn must meet RXn of the peer, never TX-TX
        for n, nodes in nets.items():
            outs = [x for x in nodes if x[2].startswith("TX") and not re.match(r"[JX]\d", x[0])]
            ins = [x for x in nodes if x[2].startswith("RX")]
            if len(outs) > 1:
                add("ERROR", f"Net '{n}': multiple TX outputs driven together.")
            if outs and not ins and len(nodes) < 2:
                add("WARN", f"Net '{n}': TX goes nowhere.")
    # shield drain: antenna shield should join ground at the receiver end
    for n, nodes in nets.items():
        for ref, pin, fn, _ in nodes:
            if fn.endswith("SHLD") and GND_RE.match(n) is None:
                add("ERROR", f"Antenna shield {ref}.{fn} not grounded (net '{n}').")
    return res


def wireviz(comps, nets, length, out):
    ext = {r for r in comps if re.match(r"[JX]\d", r)}
    labels = defaultdict(dict)
    for n, nodes in nets.items():
        for r, p, fn, _ in nodes:
            if r in ext:
                labels[r][p] = fn
    conns = {}
    for r in sorted(ext):
        pins = sorted(labels[r], key=lambda x: int(x) if x.isdigit() else 0)
        conns[r] = {"type": comps[r].findtext("value") or r, "pinlabels": [labels[r][p] for p in pins],
                    "_pins": pins}
    pairs = defaultdict(list)  # (a,b) -> [(pa, pb, net)]
    for n, nodes in nets.items():
        e = [(r, p) for r, p, _, _ in nodes if r in ext]
        for i in range(len(e)):
            for j in range(i + 1, len(e)):
                if e[i][0] != e[j][0]:
                    pairs[(e[i][0], e[j][0])].append((e[i][1], e[j][1], n))
    cables, connections = {}, []
    for k, ((a, b), ws) in enumerate(sorted(pairs.items()), 1):
        name = f"W{k}"
        cables[name] = {"wirecount": len(ws), "length": length, "gauge": "0.25 mm2",
                        "notes": "nets: " + ", ".join(w[2] for w in ws)}
        idx = lambda r, p: conns[r]["_pins"].index(p) + 1
        connections.append((name, (a, [idx(a, w[0]) for w in ws]), (b, [idx(b, w[1]) for w in ws])))
    for c in conns.values():
        c.pop("_pins")
    return wv.write(wv.build(conns, cables, connections, "Generated from KiCad"), out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sch", nargs="?")
    ap.add_argument("--netlist")
    ap.add_argument("--out", default="harness.yml")
    ap.add_argument("--len", type=float, default=0.5, help="default cable length, m")
    a = ap.parse_args()
    comps, nets = load(get_netlist(a.sch, a.netlist))
    res = checks(comps, nets)
    for lv, m in res:
        print(f"[{lv}] {m}")
    print(f"{sum(l=='ERROR' for l,_ in res)} errors, {sum(l=='WARN' for l,_ in res)} warnings")
    print("WireViz:", wireviz(comps, nets, a.len, a.out))
    sys.exit(1 if any(l == "ERROR" for l, _ in res) else 0)


if __name__ == "__main__":
    main()
