"""Make the compact ODbL district extract from an OSM API /map XML response.

Usage: python3 extract.py path/to/map.osm output-directory
"""
from pathlib import Path
import argparse
from datetime import date
import hashlib
import json
from itertools import groupby
import xml.etree.ElementTree as ET

BBOX = (44.506, 40.180, 44.521, 40.189)
SOURCE = "https://api.openstreetmap.org/api/0.6/map?bbox=44.506,40.180,44.521,40.189"
HIGHWAYS = {"primary", "secondary", "tertiary", "residential", "unclassified", "living_street",
            "trunk", "primary_link", "secondary_link", "tertiary_link", "trunk_link"}
ROAD_TAGS = {"name", "name:hy", "name:en", "ref", "highway", "oneway", "junction", "lanes",
             "lanes:forward", "lanes:backward", "maxspeed", "bridge", "tunnel", "layer",
             "access", "motor_vehicle", "motorcar", "vehicle", "surface",
             "maxspeed:forward", "maxspeed:backward", "oneway:motor_vehicle"}
NODE_TAGS = {"highway", "crossing", "traffic_signals", "traffic_signals:direction", "crossing:signals", "barrier"}


def tags(element):
    return {x.attrib["k"]: x.attrib["v"] for x in element.findall("tag")}


def within(coord):
    x, y = coord
    return BBOX[0] <= x <= BBOX[2] and BBOX[1] <= y <= BBOX[3]


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")


def extract(source, out, fetched_on):
    data = source.read_bytes()
    root = ET.fromstring(data)
    nodes = {int(n.attrib["id"]): n for n in root.findall("node")}
    points = {i: (float(n.attrib["lon"]), float(n.attrib["lat"])) for i, n in nodes.items()}
    ways, used, buildings = {}, set(), []
    for way in root.findall("way"):
        t = tags(way)
        osm_id = int(way.attrib["id"])
        ids = [int(x.attrib["ref"]) for x in way.findall("nd")]
        road = t.get("highway")
        if road in HIGHWAYS or (road == "service" and t.get("name") and t.get("service") not in {"driveway", "parking_aisle"}):
            allowed = t.get("motorcar", t.get("motor_vehicle", t.get("vehicle", t.get("access", "yes"))))
            if allowed not in {"yes", "permissive", "designated"} or t.get("area")=="yes":
                continue
            spans = [list(g) for inside, g in groupby(ids, key=lambda n: within(points[n])) if inside]
            spans = [span for span in spans if len(span) >= 2]
            if len(spans) > 1:
                # Returning to the selection can make two disjoint pieces. Never invent a connection.
                raise ValueError(f"Way {osm_id} re-enters selection; split it before reusing its ID")
            if spans:
                ways[osm_id] = {"type": "way", "id": osm_id, "nodes": spans[0],
                                "tags": {k: v for k, v in t.items() if k in ROAD_TAGS}}
                used.update(spans[0])
        elif (t.get("building") not in (None, "no") and len(ids) >= 4 and ids[0] == ids[-1]
              and all(within(points[n]) for n in ids)):
            buildings.append({"id": osm_id, "ring":[points[n] for n in ids[:-1]],
                              "tags": {k: t[k] for k in ("building", "building:levels", "height", "name", "name:hy") if k in t}})
    elements = []
    for i in sorted(used):
        x, y = points[i]
        node = {"type": "node", "id": i, "lat": y, "lon": x}
        t = {k: v for k, v in tags(nodes[i]).items() if k in NODE_TAGS}
        if t:
            node["tags"] = t
        elements.append(node)
    elements.extend(ways.values())
    for relation in root.findall("relation"):
        t = tags(relation)
        if t.get("type") != "restriction" or "restriction" not in t:
            continue
        members = [{"type": m.attrib["type"], "ref": int(m.attrib["ref"]), "role": m.attrib["role"]}
                   for m in relation.findall("member")]
        roles = {(m["role"], m["type"]) for m in members}
        if (not {("from", "way"), ("to", "way")}.issubset(roles)
                or not (("via", "node") in roles or ("via", "way") in roles)):
            continue
        if all(m["ref"] in (ways if m["type"] == "way" else used) for m in members):
            elements.append({"type": "relation","id": int(relation.attrib["id"]),
                             "members": members,"tags": t})
    meta = {"bbox": BBOX, "source": SOURCE, "sourceSha256": hashlib.sha256(data).hexdigest(),
            "attribution": "© OpenStreetMap contributors", "license": "ODbL-1.0",
            "licenseUrl": "https://opendatacommons.org/licenses/odbl/1-0/",
            "fetchedOn": fetched_on.isoformat()}
    out.mkdir(parents=True,exist_ok=True)
    write(out/"yerevan.json", {**meta, "elements": elements})
    write(out/"buildings.json", {**meta, "buildings": buildings})
    print(f"{len(used)} road nodes, {len(ways)} ways, {len(elements)-len(used)-len(ways)} restrictions, {len(buildings)} buildings")


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source",type=Path)
    cli.add_argument("out",type=Path)
    cli.add_argument("--fetched-on", type=date.fromisoformat, required=True,
                     help="Date of the source download in YYYY-MM-DD form")
    args=cli.parse_args()
    extract(args.source,args.out,args.fetched_on)
