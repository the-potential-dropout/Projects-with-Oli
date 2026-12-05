"""Colour the assembly and save Z-up views (incl. exploded) to cad/views/ for the drawings."""
import os
import adsk.core, adsk.fusion

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'views')
COLORS = {  # component-name prefix -> RGB
    'Frame': (235, 120, 30), 'Prop Guard': (250, 190, 60), 'Flight Controller': (30, 120, 60),
    'Battery': (40, 90, 200), 'Motor': (70, 70, 75), 'Prop CCW': (200, 40, 40), 'Prop CW': (40, 160, 220), 'Wiring': (220, 30, 140),
}
EXPLODE = {'Wiring': 0, 'Prop Guard': 30, 'Prop CCW': 18, 'Prop CW': 18, 'Motor': 8, 'Flight Controller': 10, 'Battery': 32}


def appearance_for(design, lib, name, rgb):
    a = design.appearances.itemByName(name)
    if a:
        return a
    base = None
    for i in range(lib.appearances.count):
        cand = lib.appearances.item(i)
        if cand.name.startswith('Plastic - Matte'):
            base = cand
            break
    a = design.appearances.addByCopy(base, name)
    for i in range(a.appearanceProperties.count):
        p = a.appearanceProperties.item(i)
        if isinstance(p, adsk.core.ColorProperty) or p.objectType == adsk.core.ColorProperty.classType():
            adsk.core.ColorProperty.cast(p).value = adsk.core.Color.create(*rgb, 0)
            break
    return a


def shot(app, name, eye, target=(0, 0, 0.8), up=(0, 0, 1), w=1600, h=1100):
    vp = app.activeViewport
    cam = vp.camera
    cam.isFitView = False
    cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
    cam.eye = adsk.core.Point3D.create(*eye)
    cam.target = adsk.core.Point3D.create(*target)
    cam.upVector = adsk.core.Vector3D.create(*up)
    vp.camera = cam
    cam = vp.camera
    cam.isFitView = True
    vp.camera = cam
    vp.refresh()
    vp.saveAsImageFile(os.path.join(OUT, name + '.png'), w, h)


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    os.makedirs(OUT, exist_ok=True)
    # temporarily disable ground plane/shadow/reflection (restored at the end)
    gp = app.preferences.graphicsPreferences
    fx = gp.canvasEffects
    saved = (gp.graphicsPreset, fx.isGroundPlaneEnabled, fx.isGroundShadowEnabled, fx.isGroundReflectionEnabled)
    gp.graphicsPreset = adsk.core.GraphicsPresets.CustomGraphicsPreset
    fx.isGroundPlaneEnabled = fx.isGroundShadowEnabled = fx.isGroundReflectionEnabled = False
    lib = app.materialLibraries.itemByName('Fusion Appearance Library')
    for o in root.occurrences:
        for pre, rgb in COLORS.items():
            if o.component.name.startswith(pre):
                o.appearance = appearance_for(design, lib, 'Duct92 ' + pre, rgb)
                break

    d = 30.0
    shot(app, 'assembly_iso', (d, -d, d * 0.8))
    shot(app, 'assembly_top', (0, 0, d), up=(0, 1, 0))
    shot(app, 'assembly_front', (0, -d, 0.9))
    shot(app, 'assembly_bottom', (0, 0, -d), up=(0, 1, 0))

    # exploded view (temporary, restored afterwards)
    orig = {}
    for o in root.occurrences:
        for pre, dz in EXPLODE.items():
            if o.component.name.startswith(pre):
                m = o.transform2
                orig[o.name] = m.copy()
                t = m.translation
                t.z = t.z + dz * 0.1
                m.translation = t
                o.transform2 = m
                break
    shot(app, 'assembly_exploded', (d, -d, d * 0.8))
    for o in root.occurrences:
        if o.name in orig:
            o.transform2 = orig[o.name]

    # printed parts alone
    vis = {o.name: o.isLightBulbOn for o in root.occurrences}
    for keep, fname in (('Frame', 'frame_iso'), ('Prop Guard', 'guard_iso')):
        for o in root.occurrences:
            o.isLightBulbOn = o.component.name.startswith(keep)
        shot(app, fname, (d, -d, d * 0.8))
        if keep == 'Frame':
            shot(app, 'frame_top', (0, 0, d), up=(0, 1, 0))
    for o in root.occurrences:
        o.isLightBulbOn = vis[o.name]
    shot(app, 'assembly_iso', (d, -d, d * 0.8))
    for o in root.occurrences:   # wiring close-up: frame + FC + wiring + motors only
        o.isLightBulbOn = o.component.name.startswith(('Frame', 'Wiring', 'Flight', 'Motor'))
    shot(app, 'wiring_top', (0, 0, d), up=(0, 1, 0))
    shot(app, 'wiring_iso', (d, -d, d * 0.8))
    for o in root.occurrences:
        o.isLightBulbOn = vis[o.name]
    fx.isGroundPlaneEnabled, fx.isGroundShadowEnabled, fx.isGroundReflectionEnabled = saved[1:]
    gp.graphicsPreset = saved[0]
    print('pending snapshot:', design.snapshots.hasPendingSnapshot)
    print(sorted(os.listdir(OUT)))
