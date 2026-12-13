"""Bill of materials and manufacture list.  Pure Python (no FreeCAD needed).

  python bom.py            BOM from the spec for the default train -> BOM.md, BOM.csv (this folder)
  freecad_export_bom.fcmacro  the same, counted from the objects of a FreeCAD document

Quantities of modelled parts are counted (spec or FreeCAD objects).  Items not yet modelled
(status "not modelled") are counted by a rule: per wheel, per chassis or per hitch.
Everything that is not final is marked TBD; nothing here is a firm part number unless stated.
"""
import csv, io, math, re
import train_spec as S

STEEL = 7850.0            # kg/m3, assumed for solid steel shapes (ball, cup, rod, axle)
FRAME_KG_PER_M = 3.0      # kg per metre of 4080 rail: PLACEHOLDER, take it from the supplier datasheet
# mass rules (PLACEHOLDERS except where a density is used): kg each, or density, or kg per metre of rail
# id: name, source, supplier / part, material, per (count rule for unmodelled), operations, status, notes
ITEMS = {
 "P1": dict(mass=dict(density=STEEL), name="Ball", source="make", supplier="", material="TBD", ops=["turn sphere", "tap threaded hole"], notes="Ball of the drawbar ball joint, sphere with a threaded hole."),
 "P2": dict(mass=dict(density=STEEL), name="Cup", source="make", supplier="", material="TBD", ops=["half-sphere shell, wall just over 2 mm", "tap threaded hole"], notes="Wraps the ball."),
 "P3": dict(mass=dict(density=STEEL), name="Rod", source="buy+machine", supplier="TBD", material="TBD", ops=["cut to length", "thread both ends"], notes="5 mm rod, threaded ends."),
 "P4": dict(mass=dict(kg_per_m=FRAME_KG_PER_M), name="Chassis frame", source="make", supplier="4080 aluminium T-slot (supplier TBD)", material="Al 4080 profile", ops=["cut rails", "tap/drill holes as required"], notes="Rectangular frame."),
 "P5": dict(mass=dict(kg=3.0), name="Wheel", source="buy", supplier="TBD", material="", ops=[], notes="Keyed 25 mm hub (see X1)."),
 "P6": dict(mass=dict(kg=2.0), name="Tyre", source="buy", supplier="TBD", material="", ops=[], notes=""),
 "P7": dict(mass=dict(kg=0.5), name="Axle sprocket 36T (08B-1)", source="buy+machine", supplier="TBD", material="steel", ops=["bore/keyway check 25 mm, 8 x 7 key"], notes="36T, 25 mm bore keyed 8 x 7. 3:1 with the 12T motor sprocket."),
 "P8": dict(mass=dict(density=STEEL), name="Axle (stub), 25 mm keyed bright mild steel", source="buy+machine", supplier="Motion Australia or RS Australia, 1 m stock, standard keyway 8 x 7",
            material="bright mild steel", ops=["cut from 1 m stock to ~200-250", "bevel ends", "grind flat / dimple under the bearing grub screws", "cross-drill 6 mm for wheel pin"], notes="Cut from stock: see stock lines.", stock=dict(name="25 mm keyed bright mild steel shaft, 1 m length", length_mm=1000, cut_mm=250)),
 "P9": dict(mass=dict(kg=0.15), name="Bearing (UCF205 insert)", source="buy", supplier="UCF205 4-bolt flange unit, bought with P10", material="", ops=[], notes="UCF205 is bought as one unit: P9 + P10 = one UCF205."),
 "P10": dict(mass=dict(kg=1.05), name="Bearing housing (UCF205 flange)", source="buy", supplier="UCF205 4-bolt flange unit, bought with P9", material="", ops=[], notes="Placeholder pillow block drawn; the real UCF205 is a 4-bolt flange."),
 # not yet modelled in FreeCAD / MuJoCo
 "X1": dict(name="Wheel hub, keyed 25 mm", source="buy", per="wheel", supplier="TBD", material="", ops=["cross-drill 6 mm through hub collar and shaft"], notes="Outer end of the axle."),
 "X2": dict(name="M6 high-tensile bolt + nyloc nut (wheel retaining pin)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Length TBD."),
 "X3": dict(name="25 mm split shaft collar (sprocket retaining)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Or a second cross-drilled M6 pin."),
 "X4": dict(name="Drop plate", source="make", per="wheel", supplier="", material="TBD", ops=["design and make: carries the bearing(s) below the 4080 rail"], notes="Axle passes under the chassis on drop plates. Drop height TBD."),
 "X5": dict(name="Chain 08B-1", source="buy+machine", per="wheel", supplier="TBD", material="", ops=["cut to links, fit joiner link"], notes="Number of links TBD (set by centre distance); axle:motor sprockets 3:1."),
 "X6": dict(name="Gearbox sprocket 12T (08B-1), 20 mm bore keyed", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Check a 12T is available with a 20 mm bore and keyway. May change if the chain ratio changes (see the speed conflict in design.xml)."),
 "X7": dict(mass=dict(kg=4.0), name="Motor JK86BLS125-X015 (86 mm BLDC, 48 V, 3000 rpm, 2.1 N.m rated, 660 W)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Mass 4 kg, body 138.5 mm. IP30: needs an enclosure. Shaft to check. Replaces the 86BSA108-48-01 if confirmed."),
 "X16": dict(mass=dict(kg=3.81), name="Gearbox EG34-G20 (20:1, 90 x 90 x 132 mm)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Mass 3.81 kg. 20 mm x 40 mm keyed output shaft."),
 "X8": dict(name="Motor mounting plate with slots (tensioning)", source="make", per="wheel", supplier="", material="TBD", ops=["design and make: slotted so the motor can move to tension the chain"], notes="Motor, shaft and sprocket slide on slots."),
 "X9": dict(name="Motor shaft bearing / pillow block (on the slotted plate)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="One or two, TBD."),
 "X17": dict(name="Powertrain plate, one per wheel: carries 1 battery pack, 1 motor and gearbox, sprocket, outboard bearing, controller (VESC) box", source="make", per="wheel", supplier="", material="TBD", ops=["design and make: slots for chain tensioning, gearbox output flange (90 mm square, 4 x dia 6.5 on a dia 100 circle, pilot dia 80h7), outboard bearing, battery mount and controller box"], notes="Planned rigid sub-assembly; slides as one unit to tension that wheel's chain. Right is the left turned 180 degrees."),
 "X18": dict(name="Outboard support bearing on the gearbox output shaft (self-aligning, thin: 6004-2RS or UFL004/KFL004)", source="buy", per="wheel", supplier="TBD", material="", ops=[], notes="Proposed: takes the chain's radial load. Check the room on the 40 mm shaft."),
 # fasteners (counts are assumptions until the drawings exist)
 "X10": dict(name="Bolt, UCF205 flange to drop plate (size TBD, check datasheet; M12 expected)", source="buy", per="p10", mult=4, supplier="TBD", material="", ops=[], notes="4 per UCF205. Plate is drilled to the UCF205 pattern."),
 "X11": dict(name="Nut for UCF205 bolt (or tap the plate instead)", source="buy", per="p10", mult=4, supplier="TBD", material="", ops=[], notes="Drop these if the plate is tapped."),
 "X12": dict(name="Lock washer for UCF205 bolt", source="buy", per="p10", mult=4, supplier="TBD", material="", ops=[], notes=""),
 "X13": dict(name="M8 bolt, drop plate to 4080 rail", source="buy", per="x4", mult=4, supplier="TBD", material="", ops=[], notes="Count per plate assumed 4; length TBD."),
 "X14": dict(name="M8 T-nut for 4080 slot", source="buy", per="x4", mult=4, supplier="TBD", material="", ops=[], notes="Slot size to confirm against the chosen 4080 profile."),
 "X15": dict(name="M8 lock/spring washer", source="buy", per="x4", mult=4, supplier="TBD", material="", ops=[], notes=""),
}


def count_ids(ids, n_wheels, n_chassis, n_hitch):
    """ids: list of part ids (one per object). Returns rows for the BOM."""
    cnt = {}
    for i in ids:
        cnt[i] = cnt.get(i, 0) + 1
    rows = []
    for k, it in ITEMS.items():
        if "per" in it:
            base = {"wheel": n_wheels, "chassis": n_chassis, "hitch": n_hitch,
                    "p10": cnt.get("P10", 0), "x4": n_wheels}[it["per"]]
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
        m = re.search(r"_p(\d+)", p["name"])
        ids.append("P" + m.group(1) if m else "")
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
    bym = [r for r in rows if r["source"] in ("buy", "buy+machine") and r["qty"] and r["id"] != "P9"]   # P9 comes with P10
    L += ["", "## Purchase list (what is ordered)", "",
          "Stock items are ordered as stock, not as the cut parts, so the order quantity can differ from the BOM quantity.", ""]
    L += tbl(bym, [("ID", lambda r: r["id"]), ("Order", lambda r: buy_qty(r)[1]), ("Order qty", lambda r: buy_qty(r)[0]),
                   ("For BOM qty", lambda r: r["qty"]), ("Supplier / part", lambda r: r["supplier"] or "TBD"), ("Remark", lambda r: buy_qty(r)[2])])
    L += ["", "UCF205: one unit per P10 (P9 comes with it), so " + str(next((r['qty'] for r in rows if r['id'] == 'P10'), 0)) + " units."]
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    rows = rows_from_spec()
    open("BOM.csv", "w", encoding="utf-8", newline="").write(to_csv(rows))
    import masses
    text = to_markdown(rows) + "\n" + masses.markdown()
    open("BOM.md", "w", encoding="utf-8", newline="\n").write(text)
    print(text)
