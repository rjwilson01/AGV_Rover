"""Shared WireViz emitter used by the KiCad script and the FreeCAD macro.

WireViz reads YAML; JSON is a YAML subset, so we dump JSON and avoid a PyYAML dependency
(FreeCAD's bundled Python often lacks it).
"""
import json


def build(connectors, cables, connections, title=""):
    """connectors: {name: {"type", "subtype"?, "pinlabels": [...], "notes"?}}
    cables: {name: {"wirecount", "gauge", "length", "colors"?, "shield"?, "notes"?}}
    connections: [(cable_name, (conn_a, [pins]), (conn_b, [pins]))]
    pins are 1-based ints or pin labels. Wire i of the cable joins a[i] to b[i]."""
    doc = {"connectors": {}, "cables": {}, "connections": []}
    for n, c in connectors.items():
        d = {"type": c.get("type", ""), "pinlabels": c["pinlabels"]}
        if c.get("subtype"):
            d["subtype"] = c["subtype"]
        if c.get("notes"):
            d["notes"] = c["notes"]
        doc["connectors"][n] = d
    for n, c in cables.items():
        d = {"wirecount": c["wirecount"], "gauge": c.get("gauge", "0.25 mm2"),
             "length": round(c["length"], 3), "show_equiv": False}
        if c.get("colors"):
            d["colors"] = c["colors"]
        if c.get("shield"):
            d["shield"] = True
        if c.get("notes"):
            d["notes"] = c["notes"]
        doc["cables"][n] = d
    for cab, (ca, pa), (cb, pb) in connections:
        doc["connections"].append([{ca: pa}, {cab: list(range(1, len(pa) + 1))}, {cb: pb}])
    if title:
        doc["metadata"] = {"title": title}
    return doc


def write(doc, path):
    with open(path, "w") as f:
        json.dump(doc, f, indent=2)
        f.write("\n")
    return path
