"""Material palette. Use lib helpers with mat="<name>"; see PALETTE keys below."""
import bpy

# name: dict(color, metallic, roughness, + optional coat, transmission, emission,
#            bump (strength, scale), alpha, ior, sheen,
#            wave (m): painted sheet metal that is not optically flat, with an uneven gloss,
#            edge (m): radius of the rounding every sharp edge gets at render time,
#            sheet: window glass, lets the light of the hall through to what is behind it)
EDGE = 0.0        # only the painted panels get one: it costs render time on every surface that has it
PALETTE = {
    # painted surfaces
    "paint_body":    dict(color=(0.014, 0.060, 0.034), roughness=0.34, coat=1.0, coat_rough=0.035,
                          wave=0.0008, edge=0.0016),
    "paint_roof":    dict(color=(0.74, 0.72, 0.64), roughness=0.36, coat=0.9, coat_rough=0.06,
                          wave=0.0008, edge=0.0016),
    "paint_wheel":   dict(color=(0.74, 0.72, 0.64), roughness=0.40, coat=0.6, coat_rough=0.12,
                          wave=0.0002, edge=0.0012),
    "paint_chassis": dict(color=(0.012, 0.012, 0.013), roughness=0.42, coat=0.3, coat_rough=0.25,
                          wave=0.0003, edge=0.0015),
    "paint_engine":  dict(color=(0.02, 0.02, 0.022), roughness=0.50, bump=(0.25, 180)),
    "paint_red":     dict(color=(0.45, 0.02, 0.015), roughness=0.35, coat=0.6),
    "paint_blue":    dict(color=(0.02, 0.06, 0.20), roughness=0.38, coat=0.5),
    "paint_yellow":  dict(color=(0.80, 0.50, 0.02), roughness=0.38, coat=0.5),
    "paint_grey":    dict(color=(0.22, 0.23, 0.24), roughness=0.45),
    "paint_white":   dict(color=(0.85, 0.85, 0.83), roughness=0.40),
    # metals
    "chrome":        dict(color=(0.95, 0.95, 0.95), metallic=1.0, roughness=0.06),
    "steel":         dict(color=(0.62, 0.63, 0.65), metallic=1.0, roughness=0.32),
    "steel_dark":    dict(color=(0.16, 0.16, 0.17), metallic=1.0, roughness=0.45),
    "steel_brushed": dict(color=(0.70, 0.71, 0.72), metallic=1.0, roughness=0.22),
    "zinc":          dict(color=(0.72, 0.74, 0.76), metallic=1.0, roughness=0.42, bump=(0.08, 60)),
    "cast_iron":     dict(color=(0.07, 0.07, 0.075), metallic=0.85, roughness=0.62, bump=(0.35, 220)),
    "alu_cast":      dict(color=(0.50, 0.51, 0.51), metallic=1.0, roughness=0.60, bump=(0.30, 200)),
    "alu":           dict(color=(0.82, 0.83, 0.84), metallic=1.0, roughness=0.28),
    "brass":         dict(color=(0.78, 0.57, 0.20), metallic=1.0, roughness=0.30),
    "copper":        dict(color=(0.80, 0.38, 0.22), metallic=1.0, roughness=0.30),
    "exhaust":       dict(color=(0.30, 0.27, 0.24), metallic=0.9, roughness=0.55, bump=(0.15, 90)),
    "checker_plate": dict(color=(0.70, 0.71, 0.72), metallic=1.0, roughness=0.30),
    # non-metals
    "rubber":        dict(color=(0.012, 0.012, 0.012), roughness=0.82, bump=(0.10, 300)),
    "rubber_hose":   dict(color=(0.02, 0.02, 0.02), roughness=0.65),
    "plastic_black": dict(color=(0.018, 0.018, 0.019), roughness=0.55, bump=(0.05, 400)),
    "plastic_grey":  dict(color=(0.16, 0.16, 0.165), roughness=0.60, bump=(0.05, 400)),
    "plastic_white": dict(color=(0.75, 0.75, 0.70), roughness=0.45, transmission=0.25),
    "vinyl_black":   dict(color=(0.02, 0.02, 0.022), roughness=0.60, bump=(0.20, 500)),
    "fabric_grey":   dict(color=(0.11, 0.115, 0.12), roughness=0.95, sheen=0.5, bump=(0.35, 900)),
    "carpet":        dict(color=(0.03, 0.03, 0.032), roughness=1.0, sheen=0.3, bump=(0.5, 1200)),
    "rubber_mat":    dict(color=(0.02, 0.02, 0.02), roughness=0.75, bump=(0.2, 150)),
    "felt":          dict(color=(0.05, 0.05, 0.05), roughness=1.0),
    # glass / lamps
    "glass":         dict(color=(0.90, 0.965, 0.93), roughness=0.0, transmission=1.0, ior=1.52, sheet=True),
    "lamp_clear":    dict(color=(1.0, 1.0, 1.0), roughness=0.05, transmission=1.0, ior=1.45,
                          bump=(0.6, 40), sheet=True),
    "lamp_red":      dict(color=(0.75, 0.02, 0.01), roughness=0.08, transmission=0.85, ior=1.45, sheet=True),
    "lamp_amber":    dict(color=(1.0, 0.33, 0.01), roughness=0.08, transmission=0.85, ior=1.45, sheet=True),
    "reflector":     dict(color=(0.95, 0.95, 0.95), metallic=1.0, roughness=0.03),
    "dial_face":     dict(color=(0.01, 0.01, 0.01), roughness=0.3),
    "decal_white":   dict(color=(0.9, 0.9, 0.9), roughness=0.5),
}

_cache = {}


def _build(name, p):
    m = bpy.data.materials.new(name)
    try:
        m.use_nodes = True
    except Exception:
        pass
    nt = m.node_tree
    bsdf = next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")
    i = bsdf.inputs
    i["Base Color"].default_value = (*p["color"], 1.0)
    i["Metallic"].default_value = p.get("metallic", 0.0)
    i["Roughness"].default_value = p.get("roughness", 0.5)
    if "spec" in p:                                   # shine of the layer under the lacquer: 0 for enamel, else lamps wash the colour out
        i["Specular IOR Level"].default_value = p["spec"]
    if "coat" in p:
        i["Coat Weight"].default_value = p["coat"]
        i["Coat Roughness"].default_value = p.get("coat_rough", 0.05)
    if "transmission" in p:
        i["Transmission Weight"].default_value = p["transmission"]
    if "ior" in p:
        i["IOR"].default_value = p["ior"]
    if "sheen" in p:
        i["Sheen Weight"].default_value = p["sheen"]
    if "emission" in p:
        i["Emission Color"].default_value = (*p["emission"][0], 1.0)
        i["Emission Strength"].default_value = p["emission"][1]
    N, link = nt.nodes.new, nt.links.new
    normal = None                           # the normal chain: surface texture -> panel waves -> rounded edges
    tc = None
    if "bump" in p or "wave" in p:
        tc = N("ShaderNodeTexCoord")
    if "bump" in p:
        strength, scale = p["bump"]
        noise = N("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = scale
        noise.inputs["Detail"].default_value = 4.0
        bump = N("ShaderNodeBump")
        bump.inputs["Strength"].default_value = strength
        bump.inputs["Distance"].default_value = 0.002
        link(tc.outputs["Object"], noise.inputs["Vector"])
        link(noise.outputs["Fac"], bump.inputs["Height"])
        normal = bump.outputs["Normal"]
    if p.get("wave"):
        # hand-built panels are never optically flat: reflections wander a little across them
        wave = N("ShaderNodeTexNoise")
        wave.inputs["Scale"].default_value = 4.5
        wave.inputs["Detail"].default_value = 1.0
        wave.inputs["Roughness"].default_value = 0.4
        wb = N("ShaderNodeBump")
        wb.inputs["Strength"].default_value = 1.0
        wb.inputs["Distance"].default_value = p["wave"]
        link(tc.outputs["Object"], wave.inputs["Vector"])
        link(wave.outputs["Fac"], wb.inputs["Height"])
        if normal is not None:
            link(normal, wb.inputs["Normal"])
        normal = wb.outputs["Normal"]
        # ...and the gloss is not even: polished here, a film of dust there
        film = N("ShaderNodeTexNoise")
        film.inputs["Scale"].default_value = 2.6
        film.inputs["Detail"].default_value = 6.0
        film.inputs["Roughness"].default_value = 0.65
        ramp = N("ShaderNodeMapRange")
        cr = p.get("coat_rough", 0.05)
        for k, v in (("From Min", 0.38), ("From Max", 0.74), ("To Min", cr), ("To Max", cr * 2.6 + 0.02)):
            ramp.inputs[k].default_value = v
        link(tc.outputs["Object"], film.inputs["Vector"])
        link(film.outputs["Fac"], ramp.inputs["Value"])
        link(ramp.outputs["Result"], i["Coat Roughness"])
    edge = p.get("edge", EDGE)
    if edge and "transmission" not in p and "emission" not in p:
        # no real edge is razor sharp: a small rounding makes every edge catch the light
        bev = N("ShaderNodeBevel")
        bev.samples = 4
        bev.inputs["Radius"].default_value = edge
        if normal is not None:
            link(normal, bev.inputs["Normal"])
        normal = bev.outputs["Normal"]
    if normal is not None:
        link(normal, i["Normal"])
        if "coat" in p:
            link(normal, i["Coat Normal"])
    if p.get("sheet"):
        # the light of the hall goes through a pane and lights what is behind it
        outn = next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")
        lp = N("ShaderNodeLightPath")
        tr = N("ShaderNodeBsdfTransparent")
        tr.inputs["Color"].default_value = (*p["color"], 1.0)
        mix = N("ShaderNodeMixShader")
        link(lp.outputs["Is Shadow Ray"], mix.inputs[0])
        link(bsdf.outputs["BSDF"], mix.inputs[1])
        link(tr.outputs["BSDF"], mix.inputs[2])
        link(mix.outputs["Shader"], outn.inputs["Surface"])
    # viewport colour for solid-mode previews
    m.diffuse_color = (*p["color"], 1.0)
    m.metallic = p.get("metallic", 0.0)
    m.roughness = p.get("roughness", 0.5)
    return m


def make_all():
    _cache.clear()
    for name, p in PALETTE.items():
        m = bpy.data.materials.get(name)
        _cache[name] = m or _build(name, p)


def get(name):
    if name not in _cache:
        if name not in PALETTE:
            raise KeyError(f"unknown material '{name}', choose from {sorted(PALETTE)}")
        m = bpy.data.materials.get(name)
        _cache[name] = m or _build(name, PALETTE[name])
    return _cache[name]
