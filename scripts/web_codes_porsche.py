"""Factory part numbers for the page, taken from the audit of the 911 against the parts catalogue.

    .venv/bin/python scripts/web_codes_porsche.py      -> scripts/porsche911/webpage_codes.py

research/porsche911_parts.csv is the factory list of this one car, research/porsche911_model.csv says which mesh of the model each line is.
One line names one mesh; its twins (left and right, six cylinders) get the same number unless the catalogue has a line of their own.
Numbers are written with dots, as Porsche prints them, so that one number stays one word for the search box."""
import collections, csv, json, os, re, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); p = lambda *x: os.path.join(ROOT, *x)
sys.path.insert(0, p("scripts"))
parts, model = (list(csv.DictReader(open(p("research", f"porsche911_{x}.csv")))) for x in ("parts", "model"))
asm = json.load(open(p("build", "porsche911_parts.json"))); keys = {x["key"]: x for x in asm}; owner = {m: x["key"] for x in asm for m in x["parts"]}


def family(name):                                             # as in part_counts.py
    s = re.sub(r"\.\d{3}$", "", name); s = re.sub(r"(?<![A-Za-z])(FL|FR|RL|RR|L|R)(?![A-Za-z])", "@", s); s = re.sub(r"(?<=[a-z])(L|R)(?![a-z])", "@", s)
    return re.sub(r"[+-]?\d+(\.\d+)?", "#", s)


SAME = {      # a word of the catalogue: what the model calls it
    "wing": "fender", "lid": "cover hood flap crest plug lid", "wishbone": "arm control", "stabiliser": "bar anti roll", "vibration damper": "shock absorber", "rear axle strut": "spring plate", "generator": "alternator", "windscreen": "windshield window glass", "clamping bow": "clamp",
    "expanding bow": "expander", "lower part": "panel", "crankcase": "engine", "transmission case": "transaxle", "flap-nozzle": "throttle", "front muffler": "catalytic", "indicator": "signal turn", "clip": "strap clamp", "clamp": "strap clamp", "auxiliary support": "crossmember", "housing": "cover",
    "bracket": "holder cross member clamp hold-down bracket", "support": "bracket clamp plate", "bearing": "mount", "piping": "seal", "pipeline": "pipe", "tank gauge": "sender", "handle": "release knob", "support for seatbelt": "reel", "strut": "strap strut", "clean": "filter", "fuel filter": "strainer", "drive link": "",
    "rubber sleeve": "grommet", "sticker": "plate label", "stud": "bolt", "cover": "plate", "screw socket": "union", "hexagon-head bolt": "plug", "piston": "valve", "set": "tube", "support bush": "adjuster", "seat": "", "cable": "wire harness lead", "wire": "harness cable", "line": "cable wire pipe lead hose",
    "harness": "cable wire", "pushrod": "rod", "panel": "trim", "trim": "panel lining", "loudspeaker": "speaker", "knob": "handle", "mirror": "mirror", "wheel": "wheel", "gasket": "seal", "sealing": "seal", "seal": "seal gasket ring", "disc": "disc plate",
}
ALIAS = {
    "lid_badge": "911.559.337.01", "sunroof": "930.564.051.01", "lamp_washer_L": "911.628.085.01", "lamp_washer_R": "911.628.085.01", "rear_reflector": "911.631.432.03", "guard_rear_L": "911.505.341.00",
    "guard_rear_R": "911.505.342.00", "jack_plug_L": "911.559.149.01", "jack_plug_R": "911.559.149.01", "dust_shield_f_L": "901.351.801.17", "dust_shield_f_R": "901.351.801.17", "dust_shield_r_L":
    "911.352.801.20", "dust_shield_r_R": "911.352.801.20", "fan_impeller": "930.106.012.01", "fan_hub_extension": "911.106.033.05", "cruise_tee": "911.110.228.00", "oil_thermostat_regulator":
    "930.107.017.00", "oil_pipe_12": "930.207.045.03", "hub34": "911.302.402.20", "hub12": "915.302.401.02", "idler_shaft": "915.302.228.03", "gauge_oil": "911.641.202.DX", "gauge_fuel": "911.641.923.X",
    "gauge_tacho": "911.641.301.CX", "gauge_cover": "911.552.549.00", "warning_lamps": "911.632.013.03", "switch_interval": "911.618.147.02", "fuel_lid_release": "901.552.822.00", "cruise_lever":
    "911.613.102.01", "rear_strap_L": "911.645.039.00", "rear_strap_R": "911.645.039.00", "roof_lining": "911.555.055.15", "door_foil_L": "911.531.889.00", "door_foil_R": "911.531.890.00",
    "door_lock_button_L": "928.555.359.02", "door_lock_button_R": "928.555.359.02", "door_pocket_L": "930.555.037.03", "door_pocket_R": "930.555.038.03", "sunroof_gear": "911.564.601.01", "sender_cover":
    "901.201.275.31", "vent_box": "911.201.381.00", "hot_air_hose_right": "911.211.275.01", "ac_evaporator": "911.573.001.10", "ac_blower_fan": "901.573.906.01", "ac_inlet": "911.573.073.01",
    "ac_impact_bar": "911.573.055.00", "ac_drier": "911.573.939.02", "battery_holddown": "911.611.209.00", "fuse_panel": "911.612.197.00", "wiper_drive": "911.628.961.00", "horn_L": "911.635.102.21",
    "brake_switch_plugs": "113.945.525", "warning_lamp_plug": "113.971.998.B", "heater_link_fresh": "911.572.114.00", "tool_sw24": "999.571.046.02", "tool_pulley_holder": "999.571.047.02", "jack_strap":
    "911.722.021.01", "floor_caps": "999.703.121.40", "floor_sleeves": "911.025.612.00", "fuel_line_clip": "999.511.093.02", "cam_lid_L": "930.105.161.00", "cam_lid_R": "930.105.161.00"
}      # assembly: the one catalogue number that is right where words do not help

dots = lambda s: ".".join(s.split())
fam = collections.defaultdict(set)
for m, k in owner.items(): fam[family(m)].add(k)
lines = collections.defaultdict(list); twin = []
for row, mod in zip(parts, model):
    assert row["номер"] == mod["номер"], (row, mod)
    if mod["статус"] != "есть" or not re.match(r"(\d{3}|N|PCG|SWF|\w{3}) ?\d", row["номер"]): continue
    names = [x for x in re.split(r"[,; ]+", mod["узел"].strip()) if x]; homes = list(dict.fromkeys(owner.get(x, x) for x in names if x in owner or x in keys))
    rec = (row["вид"], dots(row["номер"]), row["деталь"], row["раздел"] + "/" + row["позиция"], row["примечание"])
    for h in homes: lines[h].append(rec)
    q = re.match(r"\d+", row["кол-во"].strip()); n = int(q.group()) if q else 1
    if not row["сторона"].strip() and n > 1:
        for x in names:
            if x in owner: twin += [(k, rec) for k in fam[family(x)] if k not in homes]
at = {(k, r[3]) for k, l in lines.items() for r in l}
for k, r in twin:
    if (k, r[3]) not in at: lines[k].append(r); at.add((k, r[3]))

if __name__ == "__main__":
    from porsche911 import webpage as W
    WORD = lambda s: {w.rstrip("s") for w in re.findall(r"[a-z]+", s.lower().replace("caliper", "calliper"))} - {"left", "right", "the", "of", "for", "with", "front", "rear", "upper", "lower", "and"}
    out, miss = {}, []
    for k, x in keys.items():
        l = list({r[1]: r for r in lines.get(k, [])}.values())
        if not l: continue
        fits = [r for r in l if ALIAS.get(k) == r[1]] or [r for r in l if WORD(x["label"]) & (WORD(r[2]) | {w for c, m in SAME.items() if c in r[2].lower() for w in m.split()})]
        rank = lambda r: (r[0] not in ("деталь", "уплотнение"), -len(WORD(x["label"]) & WORD(r[2])) / (len(WORD(x["label"]) | WORD(r[2])) or 1), r[0] != "деталь")
        if fits: out[k] = min(fits, key=rank)[1]
        else: miss.append((k, x["label"], [(r[1], r[2]) for r in l[:4]]))      # a bolt or a bush of the part, not the part: no number is better than a wrong one
    for k, x in keys.items():                                  # the electrics carry their own number in the model
        info = x["info"] if isinstance(x["info"], dict) else {}; own = info.get("Part number") or info.get("Part")
        if own: out[k] = dots(own)
    out.update(W.CODES_OWN); out = {k: v for k, v in out.items() if v}
    with open(p("scripts", "porsche911", "webpage_codes.py"), "w") as f:
        f.write('"""Factory part numbers by assembly. Written by scripts/web_codes_porsche.py: do not edit, corrections go to CODES_OWN in webpage.py."""\nCODES = {\n')
        for k, v in out.items(): f.write(f"    {json.dumps(k)}: {json.dumps(v)},\n")
        f.write("}\n")
    print(len(out), "of", len(keys), "assemblies have a number; only smaller pieces found for", len(miss))
    for m in miss: print("  ", *m)
    print("without:", [k for k in keys if k not in out])
