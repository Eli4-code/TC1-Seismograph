"""
TC1 Hex Seismometer Case - Fusion 360 script
GeoQuake Research Group

Builds a modular hexagonal case for a TC1 (Slinky-style) vertical seismometer:
  - Base           : wide hex foot + short stub, 3 leveling-screw holes
  - Mount section  : coil + damper centering holes, 3 per level at 120 deg, cable hole
  - Plain section  : identical stackable column sections (print N_PLAIN of them)
  - Top cap        : closed top, center eyebolt hole, captive 1/4-20 nut pocket underneath
  - Joint test     : short ring with spigot + socket to dial in fit (print 2 first)

Every section is the same height. Sections join with a hex spigot (top) that slides
into a hex socket (bottom). Optional detent bumps give a "click" like Lego.
One face of every column section has a window with a rebate for a clear panel.

HOW TO RUN (Fusion 360):
  Utilities > Add-Ins > Scripts and Add-Ins > "+" (or Create) > Script > Python,
  or put this folder in your Scripts folder, select TC1_Hex_Case, click Run.
  Edit the numbers in PARAMETERS below and run again to regenerate.

All dimensions in millimetres.
"""

import math

# ============================== PARAMETERS ==================================
P = dict(
    IN_AF=63.5,        # inside width across flats (2.5 in) - clears a Slinky Jr. (~1.5 in) by ~0.5 in/side
    WALL=5.0,          # wall thickness
    SEC_H=110.0,       # height of every column section body (Core One max Z is ~270)
    N_PLAIN=3,         # number of plain sections to lay out (they are identical)

    JOINT_H=10.0,      # spigot / socket engagement length
    CLR=0.20,          # joint clearance per side - tune with the Joint Test print
    LEAD_IN=0.6,       # spigot top step-in for easy insertion
    DETENT=0.5,        # detent bump height above spigot face (0 = no click bumps)
    DET_R=1.5,         # detent bump sphere radius

    WIN_W=24.0,        # window opening width (front face)
    WIN_MARGIN_BOT=20.0,  # window bottom above section bottom (keeps clear of socket)
    WIN_MARGIN_TOP=12.0,  # window top below section top
    RABBET=4.0,        # panel overlap around window on each side
    PANEL_T=1.8,       # rebate depth for clear panel (1/16 in sheet = 1.6 mm)

    DAMPER_Z=25.0,     # damper screw height in mount section (from section bottom)
    COIL_GAP=64.0,     # coil screws this far above damper screws (2.5 in, per TC1 guide)
    SCREW_D=6.0,       # #10-24 clearance hole with play for centering
    BOSS_D=16.0,       # flat seat boss for washer/jam nut outside
    BOSS_L=4.0,        # boss height off the wall
    CABLE_D=7.0,       # coil cable hole

    BASE_AF=150.0,     # base foot across flats (~5.9 in) for tip resistance
    BASE_T=6.0,        # base plate thickness
    BASE_STUB=20.0,    # height of hex stub on base below the first section
    LEVEL_D=8.0,       # leveling hole (heat-set insert for 1/4-20, or tap)

    CAP_H=60.0,        # top cap overall height (room for spring clamp)
    CAP_FLOOR=10.0,    # top thickness
    EYE_D=6.8,         # 1/4 in eyebolt clearance
    NUT_AF=11.5,       # 1/4-20 hex nut pocket across flats (nut is 7/16 in = 11.1)
    NUT_DEPTH=6.0,     # nut pocket depth (nut is ~5.6)

    TEST_H=16.0,       # joint test ring height
    LAYOUT_GAP=40.0,   # spacing between parts in the Fusion layout
)
# Hex orientation: a FLAT faces +X (0 deg). Flats face 0,60,120,180,240,300 deg.
# Window = 0 deg face. Centering screws = 60, 180, 300 deg faces. Cable = 120 deg face.


# ============================ GEOMETRY HELPERS ===============================
def _vadd(a, b): return (a[0] + b[0], a[1] + b[1], a[2] + b[2])
def _vmul(a, s): return (a[0] * s, a[1] * s, a[2] * s)
def _cross(a, b): return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
def _dir(deg): r = math.radians(deg); return (math.cos(r), math.sin(r), 0.0)

Z = (0.0, 0.0, 1.0)
X = (1.0, 0.0, 0.0)


def hex_prism(B, center, axis, ref, af, length):
    """Hex prism: flats perpendicular to ref, ref+60, ref+120 (about axis)."""
    other = _cross(axis, ref)
    body = None
    for i in range(3):
        a = math.radians(60 * i)
        u = _vadd(_vmul(ref, math.cos(a)), _vmul(other, math.sin(a)))
        b = B.box(center, axis, u, length, af, af * 2.5)
        body = b if body is None else B.inter(body, b)
    return body


def hexz(B, af, z0, z1):
    return hex_prism(B, (0, 0, (z0 + z1) / 2), Z, X, af, z1 - z0)


def hex_ring(B, af_out, af_in, z0, z1):
    return B.diff(hexz(B, af_out, z0, z1), hexz(B, af_in, z0 - 1, z1 + 1))


def radial_cyl(B, deg, z, r0, r1, d):
    u = _dir(deg)
    return B.cyl((u[0] * r0, u[1] * r0, z), (u[0] * r1, u[1] * r1, z), d / 2)


# =============================== FEATURES ====================================
def af_mid(p): return p['IN_AF'] + p['WALL']          # joint split at mid-wall
def af_out(p): return p['IN_AF'] + 2 * p['WALL']
def af_spig(p): return af_mid(p) - 2 * p['CLR']


def add_spigot(B, body, p, ztop):
    """Spigot ring standing on top face at ztop, with lead-in and detent bumps."""
    jh, li = p['JOINT_H'], p['LEAD_IN']
    s = hexz(B, af_spig(p), ztop - 0.01, ztop + jh - 1.0)
    s = B.union(s, hexz(B, af_spig(p) - 2 * li, ztop + jh - 1.0, ztop + jh))
    s = B.diff(s, hexz(B, p['IN_AF'], ztop - 1, ztop + jh + 1))
    if p['DETENT'] > 0:
        rc = af_spig(p) / 2 + p['DETENT'] - p['DET_R']
        for deg in (60, 180, 300):
            u = _dir(deg)
            s = B.union(s, B.sphere((u[0] * rc, u[1] * rc, ztop + jh / 2), p['DET_R']))
        s = B.diff(s, hexz(B, p['IN_AF'] - 0.001, ztop - 1, ztop + jh + 1))  # keep bore clean
    return B.union(body, s)


def cut_socket(B, body, p, zbot):
    """Socket at the bottom face zbot, with detent dimples."""
    jh = p['JOINT_H']
    body = B.diff(body, hexz(B, af_mid(p), zbot - 1, zbot + jh + 0.5))
    if p['DETENT'] > 0:
        rc = af_spig(p) / 2 + p['DETENT'] - p['DET_R']
        for deg in (60, 180, 300):
            u = _dir(deg)
            body = B.diff(body, B.sphere((u[0] * rc, u[1] * rc, zbot + jh / 2), p['DET_R'] + 0.2))
    return body


def cut_window(B, body, p, h):
    ri, ro = p['IN_AF'] / 2, af_out(p) / 2
    z0, z1 = p['WIN_MARGIN_BOT'], h - p['WIN_MARGIN_TOP']
    win = B.box(((ri + ro) / 2, 0, (z0 + z1) / 2), X, (0, 1, 0), ro - ri + 4, p['WIN_W'], z1 - z0)
    rb = p['RABBET']
    zr0, zr1 = max(z0 - rb, p['JOINT_H'] + 2), z1 + rb
    reb = B.box((ro - p['PANEL_T'] / 2 + 1, 0, (zr0 + zr1) / 2), X, (0, 1, 0),
                p['PANEL_T'] + 2, p['WIN_W'] + 2 * rb, zr1 - zr0)
    return B.diff(B.diff(body, win), reb)


# ================================ PARTS ======================================
def plain_section(B, p):
    h = p['SEC_H']
    body = hex_ring(B, af_out(p), p['IN_AF'], 0, h)
    body = add_spigot(B, body, p, h)
    body = cut_socket(B, body, p, 0)
    return cut_window(B, body, p, h)


def mount_section(B, p):
    body = plain_section(B, p)
    ri, ro = p['IN_AF'] / 2, af_out(p) / 2
    zd = p['DAMPER_Z']
    zc = zd + p['COIL_GAP']
    for z in (zd, zc):
        for deg in (60, 180, 300):
            body = B.union(body, radial_cyl(B, deg, z, ro - 1.5, ro + p['BOSS_L'], p['BOSS_D']))
        for deg in (60, 180, 300):
            body = B.diff(body, radial_cyl(B, deg, z, ri - 3, ro + p['BOSS_L'] + 2, p['SCREW_D']))
    body = B.diff(body, hexz(B, p['IN_AF'], -2, p['SEC_H'] + 2))  # trim boss stubs inside bore
    body = B.diff(body, radial_cyl(B, 120, zc, ri - 3, ro + 3, p['CABLE_D']))
    return body


def base_part(B, p):
    t, st = p['BASE_T'], p['BASE_STUB']
    body = hexz(B, p['BASE_AF'], 0, t)
    body = B.union(body, hex_ring(B, af_out(p), p['IN_AF'], t - 0.01, t + st))
    body = add_spigot(B, body, p, t + st)
    rr = p['BASE_AF'] / math.sqrt(3) * 0.75          # toward the corners
    for deg in (30, 150, 270):
        u = _dir(deg)
        body = B.diff(body, B.cyl((u[0] * rr, u[1] * rr, -1), (u[0] * rr, u[1] * rr, t + 1), p['LEVEL_D'] / 2))
    return body


def top_cap(B, p):
    h, f = p['CAP_H'], p['CAP_FLOOR']
    body = B.diff(hexz(B, af_out(p), 0, h), hexz(B, p['IN_AF'], -1, h - f))
    body = cut_socket(B, body, p, 0)
    body = B.diff(body, B.cyl((0, 0, h - f - 1), (0, 0, h + 1), p['EYE_D'] / 2))
    body = B.diff(body, hexz(B, p['NUT_AF'], h - f - 0.5, h - f + p['NUT_DEPTH']))
    return body


def joint_test(B, p):
    h = p['TEST_H']
    body = hex_ring(B, af_out(p), p['IN_AF'], 0, h)
    body = add_spigot(B, body, p, h)
    return cut_socket(B, body, p, 0)


def all_parts(p):
    parts = [('Base', base_part), ('Mount_Section', mount_section)]
    parts += [('Plain_Section_%d' % (i + 1), plain_section) for i in range(p['N_PLAIN'])]
    parts += [('Top_Cap', top_cap), ('Joint_Test', joint_test)]
    return parts


# ============================ FUSION 360 BACKEND =============================
try:
    import adsk.core
    import adsk.fusion
    import traceback
    import os
    _HAS_ADSK = True
except ImportError:
    _HAS_ADSK = False


if _HAS_ADSK:
    class FusionBackend:
        """Builds exact B-rep solids with the TemporaryBRepManager (mm in, cm internally)."""

        def __init__(self):
            self.t = adsk.fusion.TemporaryBRepManager.get()

        @staticmethod
        def _p(v): return adsk.core.Point3D.create(v[0] / 10.0, v[1] / 10.0, v[2] / 10.0)

        @staticmethod
        def _v(v): return adsk.core.Vector3D.create(v[0], v[1], v[2])

        def box(self, c, ldir, wdir, L, W, H):
            obb = adsk.core.OrientedBoundingBox3D.create(self._p(c), self._v(ldir), self._v(wdir),
                                                         L / 10.0, W / 10.0, H / 10.0)
            return self.t.createBox(obb)

        def cyl(self, p1, p2, r):
            return self.t.createCylinderOrCone(self._p(p1), r / 10.0, self._p(p2), r / 10.0)

        def sphere(self, c, r):
            return self.t.createSphere(self._p(c), r / 10.0)

        def _bool(self, a, b, kind):
            self.t.booleanOperation(a, b, kind)
            return a

        def union(self, a, b): return self._bool(a, b, adsk.fusion.BooleanTypes.UnionBooleanType)
        def diff(self, a, b): return self._bool(a, b, adsk.fusion.BooleanTypes.DifferenceBooleanType)
        def inter(self, a, b): return self._bool(a, b, adsk.fusion.BooleanTypes.IntersectionBooleanType)

    def run(context):
        ui = None
        try:
            app = adsk.core.Application.get()
            ui = app.userInterface
            doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
            design = adsk.fusion.Design.cast(app.activeProduct)
            design.designType = adsk.fusion.DesignTypes.ParametricDesignType
            design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
            root = design.rootComponent
            B = FusionBackend()

            x = 0.0
            step = (P['BASE_AF'] + P['LAYOUT_GAP']) / 10.0
            made = []
            for name, fn in all_parts(P):
                body = fn(B, P)
                m = adsk.core.Matrix3D.create()
                m.translation = adsk.core.Vector3D.create(x, 0, 0)
                occ = root.occurrences.addNewComponent(m)
                comp = occ.component
                comp.name = name
                bf = comp.features.baseFeatures.add()
                bf.startEdit()
                b = comp.bRepBodies.add(body, bf)
                b.name = name
                bf.finishEdit()
                made.append((name, occ))
                x += step
                adsk.doEvents()

            app.activeViewport.fit()

            dlg = ui.createFolderDialog()
            dlg.title = 'Folder to save STL + STEP files (Cancel to skip export)'
            if dlg.showDialog() == adsk.core.DialogResults.DialogOK:
                folder = dlg.folder
                em = design.exportManager
                for name, occ in made:
                    if name.startswith('Plain_Section_') and name != 'Plain_Section_1':
                        continue  # identical - one STL, print N_PLAIN copies
                    fname = os.path.join(folder, name.replace('_1', '') + '.stl')
                    opts = em.createSTLExportOptions(occ, fname)
                    opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                    em.execute(opts)
                em.execute(em.createSTEPExportOptions(os.path.join(folder, 'TC1_Hex_Case.step'), root))
                ui.messageBox('Done. Parts built and exported to:\n' + folder +
                              '\n\nPrint: 1 Base, 1 Mount, %d Plain, 1 Top Cap.\n'
                              'Print 2 Joint_Test rings first to check fit.' % P['N_PLAIN'])
            else:
                ui.messageBox('Parts built (export skipped).')
        except Exception:
            if ui:
                ui.messageBox('Failed:\n{}'.format(traceback.format_exc()))
