"""Run after build_drone.py: interference check, mass report, STL/STEP/F3D export."""
import os
import adsk.core, adsk.fusion

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'export')
PETG = 1.27  # g/cm3


def run(_context: str):
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct)
    root = design.rootComponent
    os.makedirs(OUT, exist_ok=True)

    occs = adsk.core.ObjectCollection.create()
    for o in root.occurrences:
        occs.add(o)
    res = design.analyzeInterference(design.createInterferenceInput(occs))
    hits = []
    for r in res:
        a = r.entityOne.assemblyContext.name if r.entityOne.assemblyContext else r.entityOne.name
        b = r.entityTwo.assemblyContext.name if r.entityTwo.assemblyContext else r.entityTwo.name
        hits.append((a, b, round(r.interferenceBody.volume * 1000, 3)))
    # wire ends intentionally terminate inside the motor / FC / battery / connector they attach to
    term = ('Motor', 'BetaFPV F4', 'BT2.0', 'W')
    intended = [h for h in hits if (h[0].startswith('W') or h[1].startswith('W'))
                and all(x.startswith(term) for x in h[:2])]
    real = [h for h in hits if h not in intended]
    print('interferences (mm3):', real if real else 'none',
          '| intended wire terminations:', len(intended))

    em = design.exportManager
    for o in root.occurrences:
        c = o.component
        if 'print' in c.name.lower():
            for b in c.bRepBodies:
                print('%s: %.2f cm3 -> %.1f g PETG (solid)' % (b.name, b.volume, b.volume * PETG))
                fn = os.path.join(OUT, b.name.replace(' ', '_') + '.stl')
                opt = em.createSTLExportOptions(b, fn)
                opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(opt)
    em.execute(em.createSTEPExportOptions(os.path.join(OUT, 'Duct92_assembly.step'), root))
    em.execute(em.createFusionArchiveExportOptions(os.path.join(OUT, 'Duct92_assembly.f3d'), root))
    print('exported:', sorted(os.listdir(OUT)))
