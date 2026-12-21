"""Bill of materials and manufacture list.  Pure Python (no FreeCAD needed).

  python bom.py            BOM from the spec for the default train -> BOM.md, BOM.csv (this folder)
  freecad_export_bom.fcmacro  the same, counted from the objects of a FreeCAD document

Quantities of modelled parts are counted (spec or FreeCAD objects).  Items not yet modelled
(status "not modelled") are counted by a rule: per wheel, per chassis or per hitch.
Everything that is not final is marked TBD; nothing here is a firm part number unless stated.
"""
import csv, io, math, os, re
import train_spec as S

ALU = 2700.0             # kg/m3, aluminium plate and brackets (placeholder masses)
STEEL = 7850.0            # kg/m3, assumed for solid steel shapes (ball, cup, rod, axle)
FRAME_KG_PER_M = 3.0      # kg per metre of 4080 rail: PLACEHOLDER, take it from the supplier datasheet
# mass rules (PLACEHOLDERS except where a density is used): kg each, or density, or kg per metre of rail
# id: name, source, supplier / part, material, per (count rule for unmodelled), operations, status, notes
ITEMS = {
 "P1": dict(mass=dict(density=STEEL), name="Ball", source="make", supplier="", material="TBD", ops=["turn sphere", "tap threaded hole"], notes="Ball of the drawbar ball joint, sphere with a threaded hole."),
 "P2": dict(mass=dict(density=STEEL), name="Cup", source="make", supplier="", material="TBD", ops=["half-sphere shell, wall just over 2 mm", "tap threaded hole"], notes="Wraps the ball."),
 "P3": dict(mass=dict(density=STEEL), name="Rod", source="buy+machine", supplier="TBD", material="TBD", ops=["cut to length", "thread both ends"], notes="5 mm rod, 75 mm, threaded ends. One length for both drawbar halves."),
 "P4": dict(mass=dict(kg_per_m=FRAME_KG_PER_M), name="Chassis long rail (4080)", source="buy+machine", supplier="4080 aluminium T-slot (supplier TBD)", material="Al 4080 profile", ops=["cut to 900", "tap/drill holes as required"], notes="80 dimension vertical."),
 "P5": dict(mass=dict(kg=3.0), name="Wheel rim", source="buy", supplier="TBD", material="", ops=[], notes="270 mm rim, hub bore 60 mm."),
 "P6": dict(mass=dict(kg=2.0), name="Tyre", source="buy", supplier="TBD", material="", ops=[], notes="300 mm OD."),
 "P7": dict(mass=dict(kg=0.5), name="Axle sprocket 36T (08B-1)", source="buy+machine", supplier="TBD", material="steel", ops=["bore/keyway check 25 mm, 8 x 7 key"], notes="36T, 25 mm bore keyed 8 x 7. 2:1 with the 18T drive sprocket (40:1 overall with the 20:1 gearbox)."),
 "P8": dict(mass=dict(density=STEEL), name="Axle, 25 mm keyed bright mild steel", source="buy+machine", supplier="Motion Australia or RS Australia, 1 m stock, standard keyway 8 x 7",
            material="bright mild steel", ops=["cut from 1 m stock to ~330", "bevel ends", "grind flat / dimple under the bearing grub screws", "cross-drill 6 mm for wheel pin"], notes="Cut from stock: see stock lines.", stock=dict(name="25 mm keyed bright mild steel shaft, 1 m length", length_mm=1000, cut_mm=330)),
 "P9": dict(mass=dict(kg=0.15), name="Bearing insert (UCF205 / UCP205)", source="buy", supplier="Bought with P10 or P24", material="", ops=[], notes="Comes with its housing: P9 + P24 = one UCF205 flange unit, P9 + P10 = one UCP205 pillow block."),
 "P10": dict(mass=dict(kg=1.05), name="Pillow block housing (inner axle bearing)", source="buy", supplier="UCP205 pillow block, bought with P9", material="", ops=[], notes="Base on the inner drop plate."),
 "P11": dict(mass=dict(kg_per_m=FRAME_KG_PER_M), name="Chassis end rail (4080)", source="buy+machine", supplier="4080 aluminium T-slot (supplier TBD)", material="Al 4080 profile", ops=["cut to 400", "drill and tap M5 drawbar hole in both faces"], notes="80 dimension vertical."),
 "P12": dict(mass=dict(kg_per_m=FRAME_KG_PER_M), name="Central cross member (4080)", source="buy+machine", supplier="4080 aluminium T-slot (supplier TBD)", material="Al 4080 profile", ops=["cut to 400"], notes="80 dimension horizontal, above the axles. Carries the jack screw brackets and the inner drop plates."),
 "P13": dict(mass=dict(density=ALU), name="Motor plate", source="make", supplier="", material="Al plate 10 mm", ops=["cut plate", "slotted T-nut holes", "chain slot", "notch for the jack bracket"], notes="Slides on T-nuts in the 4080 frame; jack screw tensions the chain."),
 "P14": dict(mass=dict(kg=4.0), name="Motor JK86BLS125-X015 (86 mm BLDC, 48 V, 3000 rpm, 2.1 N.m rated, 660 W)", source="buy", supplier="TBD", material="", ops=[], notes="Mass 4 kg, body 138.5 mm. IP30: needs an enclosure. Shaft 14 x 32 mm, 5 mm key."),
 "P15": dict(mass=dict(kg=3.81), name="Gearbox EG34-G20 (20:1, 90 x 90 x 132 mm)", source="buy", supplier="TBD", material="", ops=[], notes="Mass 3.81 kg. 20 mm x 40 mm keyed output shaft. Output flange 90 mm square, 4 x dia 6.5 on a dia 100 circle, pilot dia 80h7."),
 "P16": dict(mass=dict(density=ALU), name="Gearbox upstand", source="make", supplier="", material="Al plate 12 mm", ops=["cut plate", "bore for the gearbox pilot", "drill flange bolts"], notes="Bolted to the motor plate."),
 "P17": dict(mass=dict(kg=0.25), name="Drive sprocket 18T (08B-1), 20 mm bore keyed", source="buy+machine", supplier="TBD", material="steel", ops=["check bore and keyway"], notes="Chain pull depends on the axle sprocket radius, not this one."),
 "P18": dict(mass=dict(density=STEEL), name="Output shaft extension, 20 mm", source="buy+machine", supplier="TBD", material="steel", ops=["cut to length", "keyway"], notes="The gearbox shaft is only 40 mm, so this carries the sprocket out to the outboard bearing (or a custom shaft). 20 mm shaft rated 1000 N radial."),
 "P19": dict(mass=dict(kg=0.6), name="Outboard bearing (self-aligning pillow block, 20 mm)", source="buy", supplier="TBD", material="", ops=[], notes="Takes the chain's radial load off the gearbox bearing."),
 "P20": dict(mass=dict(density=STEEL), name="Jack screw M10", source="buy", supplier="TBD", material="steel", ops=["cut to length"], notes="Along x, in line with the chain slot, so the push does not twist the plate."),
 "P21": dict(mass=dict(density=ALU), name="Jack screw bracket", source="make", supplier="", material="Al", ops=["cut", "drill", "tap M10"], notes="Bolted to the top of the central 4080."),
 "P22": dict(mass=dict(density=ALU), name="Pressure pad", source="make", supplier="", material="Al", ops=["cut", "drill"], notes="Fixed to the motor plate."),
 "P23": dict(mass=dict(density=ALU), name="Outer drop plate", source="make", supplier="", material="Al plate 10 mm", ops=["cut plate", "bore for the axle", "drill flange and rail bolts"], notes="On the outside face of the long rail."),
 "P24": dict(mass=dict(kg=1.0), name="Flange housing (outer axle bearing)", source="buy", supplier="UCF205 flange unit, bought with P9", material="", ops=[], notes="4-bolt flange."),
 "P25": dict(mass=dict(density=ALU), name="Inner drop plate", source="make", supplier="", material="Al plate 10 mm", ops=["cut plate", "drill pillow block and rail bolts"], notes="Hung on the +x face of the central 4080."),
 "P26": dict(mass=dict(kg=0.8), name="Wheel hub, keyed 25 mm", source="buy", supplier="TBD", material="", ops=["cross-drill 6 mm through hub collar and shaft"], notes="Outer end of the axle."),
 "P27": dict(mass=dict(kg=0.8), name="Chain 08B-1", source="buy+machine", supplier="TBD", material="", ops=["cut to links, fit joiner link"], notes="Pitch 12.7. Closed at the wheel sprocket with the wheel and guard off; no idlers. Length about 92 pitches (check at the final layout), even count, set by the plate position."),
 "P28": dict(mass=dict(kg_per_m=1.4), name="Upper cable post (4040)", source="buy+machine", supplier="4040 aluminium T-slot (supplier TBD)", material="Al 4040 profile", ops=["cut to length", "bolt to the top of the long rail", "cable anchor at the tip"], notes="30 mm in from the side edge; tip 250 mm above the frame top. Four per chassis (mass per metre assumed)."),
 "P29": dict(mass=dict(kg_per_m=1.4), name="Lower cable post / descender (4040)", source="buy+machine", supplier="4040 aluminium T-slot (supplier TBD)", material="Al 4040 profile", ops=["cut to length", "bolt under the long rail", "cable anchor at the tip"], notes="Tip level with the axle, 150 mm above the ground. Four per chassis (mass per metre assumed)."),
 # not yet modelled in FreeCAD / MuJoCo
 "X2": dict(name="M6 high-tensile bolt + nyloc nut (wheel retaining pin)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Length TBD."),
 "X3": dict(name="25 mm split shaft collar (sprocket retaining)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Or a second cross-drilled M6 pin."),
 "X17": dict(name="Battery pack, one per wheel (on the powertrain plate)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Not modelled yet. Right is the left turned 180 degrees."),
 "X18": dict(name="Motor controller (VESC) box, one per wheel", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Not modelled yet."),
 # fasteners (counts are assumptions until the drawings exist)
 "X10": dict(name="Bolt, UCF205 / UCP205 housing to drop plate (size TBD, check datasheet; M12 expected)", source="buy", per=("P10", "P24"), mult=4, supplier="TBD", material="", ops=[], notes="4 per housing. Plate is drilled to the housing pattern."),
 "X11": dict(name="Nut for housing bolt (or tap the plate instead)", source="buy", per=("P10", "P24"), mult=4, supplier="TBD", material="", ops=[], notes="Drop these if the plate is tapped."),
 "X12": dict(name="Lock washer for housing bolt", source="buy", per=("P10", "P24"), mult=4, supplier="TBD", material="", ops=[], notes=""),
 "X13": dict(name="M8 bolt, drop plate to 4080", source="buy", per=("P23", "P25"), mult=4, supplier="TBD", material="", ops=[], notes="Count per plate assumed 4; length TBD."),
 "X14": dict(name="M8 T-nut for 4080 slot (drop plates)", source="buy", per=("P23", "P25"), mult=4, supplier="TBD", material="", ops=[], notes="Slot size to confirm against the chosen 4080 profile."),
 "X15": dict(name="M8 lock/spring washer (drop plates)", source="buy", per=("P23", "P25"), mult=4, supplier="TBD", material="", ops=[], notes=""),
 "X19": dict(name="M8 bolt, motor plate to T-nut", source="buy", per=("P13",), mult=6, supplier="TBD", material="", ops=[], notes="6 slotted holes per plate; length TBD."),
 "X20": dict(name="M8 T-nut for 4080 slot (motor plate)", source="buy", per=("P13",), mult=6, supplier="TBD", material="", ops=[], notes="Slides in the slot to give the chain-tension travel."),
 "X21": dict(name="M8 washer (motor plate)", source="buy", per=("P13",), mult=6, supplier="TBD", material="", ops=[], notes="Wide washer over the slot."),
}


def count_ids(ids, n_wheels, n_chassis, n_hitch):
    """ids: list of part ids (one per object). Returns rows for the BOM."""
    cnt = {}
    for i in ids:
        cnt[i] = cnt.get(i, 0) + 1
    rows = []
    for k, it in ITEMS.items():
        if "per" in it:
            pr = it["per"]
            base = sum(cnt.get(i, 0) for i in pr) if isinstance(pr, tuple) else {"wheel": n_wheels, "chassis": n_chassis, "hitch": n_hitch}[pr]
            rule = base * it.get("mult", 1)
            drawn = cnt.get(k, 0)               # objects of this item already drawn and tagged in FreeCAD
            q = max(rule, drawn)                # never order less than the rule says; drawn ones are not added on top
            status = "not modelled" if not drawn else ("modelled" if drawn >= rule else "partly modelled (%d of %d)" % (drawn, rule))
        else:
            q = cnt.get(k, 0)
            status = "modelled"
        rows.append(dict(id=k, qty=q, status=status, stock=it.get("stock"), **{f: it[f] for f in ("name", "source", "supplier", "material", "ops", "notes")}))
    unknown = {k: v for k, v in cnt.items() if k not in ITEMS}
    for k, v in unknown.items():
        rows.append(dict(id=k or "(none)", qty=v, stock=None, status="unclassified", name="object without a known part id", source="?", supplier="", material="", ops=[], notes=""))
    return rows


def rows_from_spec(n=S.N_CHASSIS):
    sp = S.build(n)
    ids = []
    for p in sp["parts"]:
        ids.append(S.part_id(p))
    nw = sum(1 for b in sp["bodies"].values() if b["joint"] == "wheel")
    return count_ids(ids, nw, n, n - 1)


def buy_qty(r):
    """(quantity to order, unit text, remark). Stock items are ordered as bars, not as cut parts."""
    st = r.get("stock")
    if st and r["qty"]:
        per = st["length_mm"] // st["cut_mm"]
        bars = math.ceil(r["qty"] / per)
        spare = bars * per - r["qty"]
        return bars, st["name"], f"{r['qty']} cuts of {st['cut_mm']} mm needed, {per} per bar, {bars * per} available, {spare} spare"
    return r["qty"], "each", ""


def to_csv(rows):
    out = io.StringIO()
    w = csv.writer(out, lineterminator="\n")
    w.writerow(["id", "name", "qty", "source", "supplier/part no", "material", "manufacture operations", "status", "notes", "order qty", "order unit", "order remark"])
    for r in rows:
        bq, bu, br = buy_qty(r)
        w.writerow([r["id"], r["name"], r["qty"], r["source"], r["supplier"], r["material"], "; ".join(r["ops"]), r["status"], r["notes"], bq if r["source"] != "make" else "", bu if r["source"] != "make" else "", br])
    return out.getvalue()


def to_markdown(rows, n_chassis=S.N_CHASSIS):
    def tbl(rs, cols):
        t = ["| " + " | ".join(c for c, _ in cols) + " |", "|" + "---|" * len(cols)]
        for r in rs:
            t.append("| " + " | ".join(str(f(r)) for _, f in cols) + " |")
        return t
    allc = [("ID", lambda r: r["id"]), ("Item", lambda r: r["name"]), ("Qty", lambda r: r["qty"]), ("Source", lambda r: r["source"]),
            ("Supplier / part", lambda r: r["supplier"] or "TBD"), ("Status", lambda r: r["status"])]
    L = [f"# BOM, {n_chassis}-chassis test train", "",
         "Source: buy, make, or buy+machine (bought stock that needs work). Quantities of modelled parts are counted; items not yet modelled are counted by rule (per wheel, chassis or hitch). Supplier and TBD entries are not final.", "",
         "## Bill of materials", ""]
    L += tbl(rows, allc)
    mk = [r for r in rows if r["source"] in ("make", "buy+machine") and r["qty"]]
    L += ["", "## Manufacture list (make, and bought stock that needs machining)", ""]
    L += tbl(mk, [("ID", lambda r: r["id"]), ("Item", lambda r: r["name"]), ("Qty", lambda r: r["qty"]), ("Operations", lambda r: "; ".join(r["ops"]) or "TBD")])
    bym = [r for r in rows if r["source"] in ("buy", "buy+machine") and r["qty"] and r["id"] != "P9"]   # P9 comes with P10 or P24
    L += ["", "## Purchase list (what is ordered)", "",
          "Stock items are ordered as stock, not as the cut parts, so the order quantity can differ from the BOM quantity.", ""]
    L += tbl(bym, [("ID", lambda r: r["id"]), ("Order", lambda r: buy_qty(r)[1]), ("Order qty", lambda r: buy_qty(r)[0]),
                   ("For BOM qty", lambda r: r["qty"]), ("Supplier / part", lambda r: r["supplier"] or "TBD"), ("Remark", lambda r: buy_qty(r)[2])])
    q = lambda i: next((r["qty"] for r in rows if r["id"] == i), 0)
    L += ["", f"Axle bearings: P9 comes with its housing, so {q('P24')} UCF205 flange units (P24) and {q('P10')} UCP205 pillow blocks (P10)."]
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    rows = rows_from_spec()
    here = os.path.dirname(os.path.abspath(__file__))
    open(os.path.join(here, "BOM.csv"), "w", encoding="utf-8", newline="").write(to_csv(rows))
    import masses
    text = to_markdown(rows) + "\n" + masses.markdown()
    open(os.path.join(here, "BOM.md"), "w", encoding="utf-8", newline="\n").write(text)
    print(text)
