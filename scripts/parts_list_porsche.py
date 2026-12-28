"""Catalogue rows -> list of parts of ONE car: 1983 Porsche 911 SC Coupe, USA, engine 930.16, gearbox 915.63.
python3 scripts/parts_list_porsche.py  ->  research/porsche911_parts.csv + per-section summary (printed, --md for a table)
Needs refs/porsche911/catalogue/parts.json (catalogue_porsche.py) and callouts.json (callout numbers read from the diagrams)."""
import argparse, csv, json, os, re

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CAT = ROOT + "/refs/porsche911/catalogue/"

# --- whole sections that are not on this car, with the reason ---------------------------------------------------------
SKIP = {}
for why, secs in {
    "аксессуары и допоборудование дилера": "002-00 002-05 002-06 003-01",
    "краски, масла, материалы": "004-00 005-00",
    "ремкомплекты и наборы прокладок (детали уже есть в своих разделах)": "002-98 198-00 298-00 398-00 698-00 898-00 998-00",
    "агрегат в сборе (детали — в своих разделах)": "101-00 801-00",
    "только Turbo": "104-01 106-05 107-05 107-20 107-25 107-30 107-35 107-40 107-45 108-05 201-10 202-10 303-00 303-05 602-05 603-05 813-02 813-20 813-25 813-35",
    "только Sportomatic": "104-10 106-10",
    "только Targa / Cabrio": "801-25 801-40 804-20 805-10 807-07 810-05 811-05",
    "правый руль": "702-05 813-50",
    "насос вторичного воздуха: на фото моторного отсека обеих машин 1983 года его нет (BaT-162 №198, BaT-165 №250)": "108-00",
    "опции, которых нет в сертификате машины": "305-05 803-10 902-17 904-05 908-00 910-00",
    "обычные сиденья и спортивные до 1980 года (на машине спортивные 1981–83)": "808-00 808-05 808-10 808-15 808-20",
    "омыватель до 1979 года": "904-15",
}.items():
    SKIP.update({s: why for s in secs.split()})

# --- photographs that show the section; numbers are gallery numbers, see research/porsche911_audit.md -----------------
A, B = "BaT-162 №", "BaT-165 №"
PHOTO = {
    "001": A + "198; " + B + "246–280", "003": B + "173, 196", "101": "JoeEng pt3-11, 14, 15", "102-00": "JoeEng pt3-12, 16", "102-05": "JoeEng pt2-18…25",
    "103-00": "JoeEng pt2-13, 17", "103-05": "JoeEng pt2-2, 3, 4", "103-10": "JoeEng pt2-5…10", "103-15": "JoeEng pt2-5…10",
    "104-00": "JoeEng pt3-1, 2, 13; SC-RS 15", "104-05": A + "250; SC-RS 29–34", "105-00": A + "200; " + B + "260", "105-05": "JoeEng pt1-7, 14, 15",
    "105-10": A + "198; JoeEng pt1-4", "106-00": A + "208; JoeEng pt1-2", "107": A + "198, 208; JoeEng pt1-2", "108-10": A + "198; " + B + "252",
    "109": "JoeEng pt1-1; SC-RS 20", "201-00": A + "220–229; " + B + "406–420", "201-05": A + "198", "201-15": A + "220–229",
    "202-00": A + "239; " + B + "301; JoeEng pt1-8, 13", "202-20": A + "198; RPM 24", "301": "JoeEng pt1-3, pt2-16", "302-05": "Pelican-915 №2, 4, 5",
    "303": "Pelican-915 №1, 3, 7–12", "304": "Pelican-915 №1; FIA-207", "305-00": "Pelican-915 №3", "306": A + "239, 243",
    "401": A + "247; FIA-207; SC-RS 8", "402": A + "234, 247; FIA-3062", "403-00": A + "247; FIA-207", "403-05": A + "113; " + B + "173",
    "501": A + "243; TuneRS 14–15; FIA-207", "502": A + "243; TuneRS 18–20", "601": A + "101–108, 223, 253–256", "602-00": A + "253–256; SC-RS 18",
    "603-00": "TuneRS 18–20; SC-RS 19", "604": A + "230–233, 247", "701-00": A + "138; FIA-207", "701-05": A + "143–144", "702": A + "145",
    "801-05": "SC-RS 10, 24; Repaint 8–10", "801-10": "SC-RS 12, 26; RPM 29", "801-15": "SC-RS 4–6, 20", "801-20": "SC-RS 12, 26", "801-30": A + "2, 4, 8; SC-RS 21",
    "801-35": A + "8, 12; " + B + "9, 28", "802-00": A + "4; " + B + "71; Repaint 8–10", "802-05": A + "12; " + B + "54, 300", "803-00": A + "4, 220; Repaint 13–14",
    "803-05": A + "12, 198; " + B + "250; Repaint 18", "804": A + "149–168; " + B + "157", "805": A + "2, 8, 12", "807-00": A + "109–148", "807-05": A + "183–192",
    "807-06": A + "193–194; " + B + "220–226", "807-10": A + "151, 163", "807-15": A + "149; SC-RS 12, 26", "808-25": A + "169–182", "808-30": A + "169–182",
    "808-35": A + "169–182", "808-40": A + "183–192", "809-00": A + "126–135; " + B + "174–207", "809-05": A + "126–135", "809-10": A + "2, 4", "809-15": A + "136–142; " + B + "198",
    "810": A + "12; " + B + "54", "811-00": A + "193", "812": A + "169–192", "813-00": A + "130; " + B + "204", "813-05": A + "130", "813-10": A + "130; " + B + "204",
    "813-15": B + "252, 255 (на BaT-162 компрессор нештатный)", "813-30": B + "252, 255", "813-45": A + "250", "813-55": B + "250",
    "901": A + "198, 200; " + B + "252", "902-00": A + "220–229; SC-RS 13", "902-05": A + "200; JoeEng pt1-16; FIA-207", "903": A + "220–229; " + B + "198", "904-00": A + "4",
    "904-10": A + "4", "904-20": A + "4; " + B + "71", "905-00": A + "2, 4, 12; " + B + "54, 71, 87", "905-05": A + "4; " + B + "71", "906": A + "120–125", "907": A + "113",
}

# --- where the dimensions of the section come from --------------------------------------------------------------------
DIM = {
    "102-00": "шейки Ø60/56, ход 70,4 (FIA B-207)", "102-05": "Ø95, палец Ø22, до оси пальца 39,1 (FIA)",
    "103-00": "клапаны 49/41,5, каналы 35 (FIA)", "103-10": "подъём 11,5, длина 110,1, шток 9 (FIA)", "103-15": "подъём 10,1, длина 108,4, шток 9 (FIA)",
    "105-00": "вентилятор Ø245, 11 лопастей (FIA 3062)", "107": "дроссель Ø63 (FIA)", "201-00": "бак 80 л (FIA)", "301": "диск 225/150 (FIA)",
    "303": "числа зубьев (FIA, каталог)", "305-00": "8:31 (FIA)", "401": "торсион 18,8; стабилизатор 20 (заводское руководство)", "402": "колея 1361/1369 (руководство)",
    "501": "торсион 24,1; колея 1367/1379 (руководство)", "502": "стабилизатор 18 (руководство)", "601": "6J×16, 7J×16, шины 205/55, 225/50 (каталог, сертификат)",
    "602-00": "диск 282,5×20,5; поршень 48 (руководство)", "603-00": "диск 290×20; поршень 38; барабан 180×25 (руководство)", "604-00": "цилиндр 20,64; усилитель 7″ (руководство)",
    "403-05": "руль Ø380 (FIA)", "801": "точки кузова (заводские контрольные размеры)", "802": "свесы 932/1087 (FIA)", "803": "по чертежу 1979 SC", "804": "по чертежу 1979 SC",
    "805": "лобовое 1320/585, заднее 935/645 (чертёж)", "808": "сиденье 270, 1380 до перегородки (чертёж, FIA)",
}

# --- numbers drawn on the diagram that have no row in the catalogue table (every one checked by eye on the drawing) -----
FIG_ONLY = {
    "101-05": {"2A": "?"}, "103-05": {"7A": "Sealing ring", "7B": "Temperature sensor"},
    "103-10": {"12-26": "Chain tensioner, inner parts (piston, ball, springs, rings, cover)"},
    "103-15": {"12-26": "Chain tensioner, inner parts (piston, ball, springs, rings, cover)"},
    "105-05": {"14": "?", "15": "?"}, "106-00": {"35": "Hose"},
    "107-10": {"11": "Hose", "11A": "Hose", "12A": "Hose", "13A": "Hose", "13B": "Hose", "13C": "Hose", "16": "Hose"},
    "108-10": {"18A": "?"}, "201-00": {"1A": "?", "31": "?"},
    "201-15": {"6": "Hose", "7": "Hose", "16": "Hose", "17": "Hose", "21": "Hose", "22": "Hose", "24": "Hose"},
    "202-00": {"6A": "Oxygen sensor", "6C": "Temperature sensor", "7": "Heat shield, catalytic converter", "8": "Plug", "8A": "Sealing ring", "9": "Cage nut",
               "10": "Bolt", "11": "Washer", "12": "Bracket", "24": "Heat shield", "25": "Heat shield bracket"},
    "303-15": {"1": "Drive shaft", "2": "Gear", "6": "Gear", "15": "Gear", "23": "Gear", "24": "Gear", "27": "Pinion shaft", "31": "Gear", "33": "Gear", "35": "Gear",
               "43": "Gear", "48": "Gear", "57": "Reverse gear"},
    "302-05": {"14A": "?"}, "304-00": {"21": "Circlip"}, "403-05": {"14": "?", "15": "Direction indicator switch", "16": "Wiper switch"},
    "604-00": {"7": "Overflow hose", "16A": "Vacuum hose", "16B": "Vacuum hose", "19": "Hose", "21": "Hose"}, "701-00": {"60": "?"}, "801-20": {"8A": "?"},
    "802-00": {"2": "Bumper bracket", "3": "Bolt", "4": "Washer"}, "803-00": {"25": "?"}, "804-05": {"1": "Door panel (see 807-10)"},
    "804-10": {"10": "Power window, complete", "11A": "Cross-arm for power window"},
    "807-15": {"2": "Damping mat", "3": "Damping mat, floor", "4": "Damping mat, floor", "5": "Damping mat, floor", "6": "Damping mat, floor", "10": "Sound absorber, wheel housing",
               "11": "Sound absorber, wheel housing", "13": "Damping mat", "14": "Damping mat"},
    "808-40": {"1A": "?"}, "812-00": {"5": "Bolt", "11": "Washer"}, "813-05": {"8": "?", "17": "?"},
    "813-15": {"17": "Cylinder head"}, "813-30": {"1": "Compressor bracket (see 109-00)", "12A": "Washer", "21": "Belt pulley", "22": "Dowel pin"},
    "901-00": {"28": "Electric line", "30": "Key", "37": "Control unit, oxygen sensor", "38": "Nut", "39": "Bolt", "40": "Washer", "41": "Washer"},
    "902-00": {"12": "Contact spring", "18": "Terminal", "21": "Terminal", "22": "Terminal", "24": "Terminal", "26": "Fuse", "28": "Instrument bulb holder"},
    "902-11": {"3": "Plug", "4": "Plug"}, "903-00": {"25": "?"}, "903-05": {"56": "Symbol, high beam"},
    "904-10": {k: "Washer hose" for k in "2 2A 2B 2C 2D 2E 2F 2G".split()}, "904-20": {"7": "Hose"},
    "905-00": {"14": "Sealed-beam headlamp insert (USA)", "15": "Dust cap (USA)", "16": "Headlamp housing (USA)", "17": "Screw (USA)", "18": "Washer (USA)",
               "19": "Retaining ring (USA)", "21": "Headlamp trim ring (USA)", "22": "Screw (USA)", "24": "Bulb"},
    "905-05": {"9A": "?", "12": "?"}, "907-00": {"15": "Vacuum hose", "40": "Vacuum hose", "41": "Vacuum hose", "42": "Vacuum hose"},
}
# --- variants decided by the certificate and the photographs: only these numbers stay ------------------------------------
CHOOSE = {
    ("906-05", "1"): [], ("906-05", "2"): ["930 641 508 X"],                                             # speedometer mph + km/h (certificate)
    ("805-00", "1"): ["911 541 011 27"], ("905-05", "15"): ["911 631 206 03"], ("905-05", "16"): ["911 631 964 00"],   # green top tint; white fog lamps
    ("801-35", "1"): ["911 503 087 09"],                                                                # roof with the sunroof opening
    ("809-10", "5"): ["911 731 927 00", "911 731 928 00"], ("901-00", "1"): ["911 602 021 09"],
    ("601-00", "1"): [], ("601-00", "2"): ["911 362 113 00", "911 362 115 00"],                       # Fuchs 6Jx16 + 7Jx16
}
DROP = {("804-10", str(k) + x) for k in range(1, 10) for x in ("", "A")} | {("804-10", str(k)) for k in range(20, 32)}   # winder handle; Targa lifts
DROP |= {("905-00", k) for k in "1 3 4 5 8 8A 9 10 11".split()}                                      # H4 headlamp: the USA car has 14-22

DROP |= {("810-00", str(k)) for k in range(18, 23)}                                                  # Martini side stripes
ENGINE = ("64", "D", 2175)                                                                           # engine 64D2175 of the reference car

FAST = re.compile(r"bolt|screw|\bnut|nut\b|washer|\bstud|rivet|circlip|retaining ring|lock ring|snap ring|cotter|split pin|clamping pin|threaded insert|tapping|dowel|\bclip|clamp|tie-wrap|cable holder|\bpin\b|\bkey\b", re.I)
SEAL = re.compile(r"seal|gasket|o-ring|grommet|round cord|intermediate layer", re.I)
SOFT = re.compile(r"adhesive|compound|grease|lacquer|paint|tape|wax|oil\b(?! (pipe|pump|tank|line|filter|cooler|hose))|repair kit|set of|^kit$|installation set|parts kit|assembly kit", re.I)
OTHER_CAR = re.compile(r"TURBO|\bTUR\b|Turbo|CABRIO|TARGA|SPM|CARRERA|CALIF|G ?930|930[./ ](?!16)\d\d")
OPT_OFF = re.compile(r"M ?(399(?!/559)|403|424|473|018|491|425|573|592|480|230)\b")
FOREIGN = {"A", "AUS", "B", "CDN", "CH", "D", "DK", "E", "F", "GB", "I", "J", "N", "S", "SA", "HK", "SF", "NL", "RSA"}
SIZE = re.compile(r"\bM ?\d{1,2}(,\d)?(?![\d,]|[A-D] ?\d)|\b\d+(,\d+)? ?X ?\d+|\bMM\b|^(?!M ?\d{3})[A-Z]{0,2} ?\d+(,\d+)?$|S ?\d+/\d+|\b\d+(,\d+)? \$|\bNW ?\d+")


BASIS = {"P": "опубликован", "F": "по заводскому чертежу/фото", "S": "измерен по схеме", "N": "по месту", "E": "оценка"}


def load_sizes():
    """research/porsche911_sizes/<group>.csv (+ <group>_px.csv measured on the diagrams) -> {(section, pos, part): (dims, basis, source)}"""
    import glob, measure_diagrams as md
    out = {}
    for f in sorted(glob.glob(ROOT + "/research/porsche911_sizes/*.csv")):
        if f.endswith("_px.csv"):
            continue
        px = f[:-4] + "_px.csv"
        seg = md.sizes(md.load(px)) if os.path.exists(px) else {}
        for r in csv.DictReader(open(f)):
            dims, basis = r["dims"].strip(), r["basis"].strip()
            src = "; ".join(x.strip() for x in (r["source"], r["note"]) if x and x.strip())
            if basis == "S":
                m = seg.get((r["section"], r["pos"]))
                if dims:                                          # read by hand on the diagram, no segment of its own
                    src = f"схема {r['section']}, вручную, ±{35 if 'WEAK SCALE' in src else 25} %; {r['note']}"
                elif m:
                    dims = " ".join(f"{w}{v:g}" for w, v, t in m)
                    weak = "WEAK SCALE" in (r["note"] or "") or "WEAK SCALE" in (r["source"] or "")
                    src = f"схема {r['section']}, ±{35 if weak else max(t for *_, t in m)} %" + (", масштаб слабый" if weak else "") + (f"; {r['note']}" if r["note"] else "")
                if not dims:
                    continue
            if basis == "M":                                      # only place or looks seen on a photo: the size stays the one found before
                k = (r["section"], r["pos"], r["part"])
                if k in out:
                    out[k] = (*out[k][:2], f"{out[k][2]}; по фото: {dims} ({src})")
                else:
                    out[k] = (dims, "F", src)
                continue
            if dims:
                k = (r["section"], r["pos"], r["part"]) + ((r["number"],) if r.get("number") else ())      # number: only where one name covers different parts
                out[k] = (dims, basis, src)
    return out


def by_key(table, s):
    return table.get(s) or table.get(s[:3], "")


def year_ok(t, y=83):
    res = []
    for a, b in re.findall(r"(?<![\d/.,])(\d\d)?\s?-\s?(\d\d)?(?![\d/.,])", t):
        if not (a or b) or (a and not 76 <= int(a) <= 90) or (b and not 76 <= int(b) <= 90):
            continue
        res.append((int(a) if a else 0) <= y <= (int(b) if b else 99))
    if not res:
        res = [int(c) == y for c in re.findall(r"(?<![\d/.,X-])\b(7[6-9]|8[0-9])\b(?![\d/.,-])", t)]
    return all(res)


NOT_OURS = {"930 103 974 00", "930 201 010 04",      # Turbo only, said in the line below the row
            "930 102 023 05",                         # second crank pulley of A/C cars with engine 930.10 (not USA); 930.16 has pos 12 only
            "923 302 905 23",                         # 5th gear 28:23 is in the 915.61 set; 915.62/63 have 28:22
            "911 361 021 00", "965 361 561 00", "911 361 511 01", "996 361 521 00", "911 722 202 00",      # winter wheel, dealer extras
            "964 652 053 00", "993 652 053 00", "996 652 053 00", "997 652 051 00", "997 652 055 00"}      # compressors of later cars


def engine_ok(t):
    """'M 64D 3717 >>' = from this engine on, 'M >> 64D 3716' = up to it; types other than 64 only when 64 is not named."""
    lim = [(a or "", typ, y, int(n), b or "") for a, typ, y, n, b in re.findall(r"M\s*(>>)?\s*(6\d)([0-9A-D])\s?(\d{4})\s*(>>)?", t)]
    lim = [x for x in lim if x[1] == ENGINE[0]] or lim
    order = "9012345678ABCD"
    me = (order.index(ENGINE[1]), ENGINE[2])
    return not lim or any(me <= (order.index(y), n) if a else me >= (order.index(y), n) for a, typ, y, n, b in lim)


def score(i):
    """Which of several versions of one position fits the car: black leather, sunroof, USA, standard size."""
    t = i["desc"] + " " + " ".join(i["notes"]) + " " + i["model"]
    return (3 * bool(re.search(r"Leather(?!ette)", t)) + bool(re.search("Black", t)) + 3 * ("(USA)" in i["remark"]) + 2 * ("M650" in t) + ("Cut pile" in t)
            - 5 * bool(re.search(r"M403|Stripe design|SPM|M399(?!/559)", t)) - 3 * bool(re.search(r"Berber|[Vv]elour|Tartan|Checker|Oversize|Braided", t))
            - 4 * ("/RL" in " ".join(i["notes"]))
            - 2 * bool(re.search(r"Heated|Yellow|KM/H|bilstein|trailer|Trailer|Convex|Single-stage", t)))


def on_car(i):
    if i["num"] in NOT_OURS:
        return False
    rem, mod, notes = i["remark"], i["model"], " ".join(i["notes"])
    if "/RL" in rem or "RHD" in rem or re.search(r"\bSPM\b", rem):
        return False
    if OPT_OFF.search(mod) or (OTHER_CAR.search(mod) and not re.search(r"(?<![/\w])COUPE(?!:SPM)", mod)):
        return False
    if "SC/SPM" in mod or re.search(r"Not for.*\(USA\)", notes):
        return False
    if re.search(r"\b930\.\d\d", notes) and not re.search(r"930\.10|930\.16", notes) and not re.search(r"\d{3}\.930|930\.\d{3}", notes):
        return False
    land = set(re.findall(r"\(([A-Z]{1,3})\)", rem + " " + mod)) & FOREIGN
    if land and "(USA)" not in rem + mod:
        return False
    if not engine_ok(notes) or "Martini" in notes:
        return False
    for note in i["notes"]:                          # a year in the remark column of a continuation line
        if any(re.fullmatch(r"-?\d\d-?(\d\d)?", x.strip()) and not year_ok(x.strip()) for x in note.split("|")[1:]):
            return False
    return year_ok(rem)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=ROOT + "/research/porsche911_parts.csv"); ap.add_argument("--md", default="")
    a = ap.parse_args()
    cat = json.load(open(CAT + "parts.json"))
    call = json.load(open(CAT + "callouts.json"))
    rows, summary = [], []
    SIZES = load_sizes(); used = set()

    def dim_cols(s, pos, d, kind, note, num=""):
        """size, basis, source, size of the whole node"""
        node = by_key(DIM, s)
        k = (s, pos, d if d != "?" else "(без названия)")
        k = k + (num,) if k + (num,) in SIZES else k
        if SIZE.search(note) and len(k) == 3:
            return [note[:60], "напечатан в каталоге", f"каталог {s}", node]
        if k in SIZES:
            used.add(k); v = SIZES[k]
            return [v[0], BASIS.get(v[1], v[1]), v[2], node]
        return ["", "", "", node]

    for s, v in cat.items():
        if s in SKIP or re.match(r"(307|308|309|310|311|312|811-(1|2|3|4|5))", s):
            continue
        merged, kit = {}, False
        for i in v["items"]:
            if i["pos"] == "":                      # colour / trim variants of the row above
                continue
            pos = i["pos"].strip("()")
            if pos != "-":
                kit = False
            if kit or not on_car(i) or (s, pos) in DROP or i["num"] not in CHOOSE.get((s, pos), [i["num"]]):
                continue
            if i["num"].startswith("PCG") and re.search(r"Kit|[Ss]et", i["desc"]):
                kit = "Comprising" in " ".join(i["notes"])
                continue
            side = " ".join(re.findall(r"/[LRVH]\b", i["remark"]))
            key = (pos, side, i["desc"], i["num"] if (s, pos) in CHOOSE else "") if pos != "-" else (pos, i["num"], " ".join(i["notes"]))
            m = merged.setdefault(key, dict(i, pos=pos, side=side, alt=[]))
            if m["num"] != i["num"] and i["notes"] != m["notes"] and i["num"][:11] == m["num"][:11] or m["num"][:11] != i["num"][:11]:
                m["pick"] = True
            if m["num"] != i["num"]:                # best fit; of equal ones the later number
                if score(i) >= score(m):
                    m["alt"].append(m["num"]); m.update(num=i["num"], notes=i["notes"] or m["notes"], qty=i["qty"], remark=i["remark"], model=i["model"])
                else:
                    m["alt"].append(i["num"])
        seen = call.get(s, {})
        n = dict(part=0, seal=0, fast=0, soft=0, fig=0, dim=0, nonum=0)
        for m in merged.values():
            d = m["desc"]
            kind = "soft" if SOFT.search(d) else "fast" if FAST.search(d) else "seal" if SEAL.search(d) else "part"
            note = " ".join(m["notes"])
            fig = "без выноски" if m["pos"] == "-" else "да" if m["pos"] in seen else "номер не прочитан"
            size = bool(SIZE.search(note))
            kr = {"part": "деталь", "seal": "уплотнение", "fast": "крепёж", "soft": "материал/набор"}[kind]
            n[kind] += 1; n["fig"] += fig == "да"; n["dim"] += size
            rows.append([s, m["pos"], m["side"], m["num"], d, m["qty"], kr,
                         fig, f"figures/{s}.png", m["page"], by_key(PHOTO, s), *dim_cols(s, m["pos"], d, kr, note, m["num"]), note[:120], " ".join(dict.fromkeys(m["alt"])), "выбрано из исполнений" if m.get("pick") else "новый номер" if m["alt"] else ""])
        for pos, d in FIG_ONLY.get(s, {}).items():
            kind = "крепёж" if FAST.search(d) else "уплотнение" if SEAL.search(d) else "деталь"
            n[{"крепёж": "fast", "уплотнение": "seal", "деталь": "part"}[kind]] += 1; n["fig"] += 1; n["nonum"] += 1
            rows.append([s, pos, "", "", d if d != "?" else "(без названия)", "", kind, "да", f"figures/{s}.png", "", by_key(PHOTO, s), *dim_cols(s, pos, d, kind, ""),
                         "на схеме есть, в таблице каталога строки нет", "", ""])
        summary.append((s, v["title"].split(", See")[0].replace(", It is necessary to rework", ""), n, by_key(PHOTO, s), by_key(DIM, s)))
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow("раздел,позиция,сторона,номер,деталь,кол-во,вид,на схеме,схема,стр. каталога,фото узла,размер,откуда,источник размера,размер узла,примечание,другие номера,вариант".split(","))
        w.writerows(rows)
    t = {k: sum(x[2][k] for x in summary) for k in summary[0][2]}
    print(len(summary), "разделов,", len(rows), "строк;", t)
    part = [r for r in rows if r[6] == "деталь"]
    import collections
    print("размеры деталей:", dict(collections.Counter(r[12] or "НЕТ" for r in part).most_common()))
    print("размеры без строки в списке:", len(set(SIZES) - used), sorted(set(SIZES) - used)[:8])
    print("без фото:", [x[0] for x in summary if not x[3]])
    print("без размеров узла:", [x[0] for x in summary if not x[4]])
    if a.md:
        with open(a.md, "w") as f:
            f.write("| Раздел | Узел | Деталей | Уплотн. | Крепежа | Фото | Размеры |\n|---|---|---|---|---|---|---|\n")
            for s, title, n, ph, dm in summary:
                f.write(f"| {s} | {title} | {n['part']} | {n['seal']} | {n['fast']} | {ph or '**нет**'} | {dm or '—'} |\n")


if __name__ == "__main__":
    main()
