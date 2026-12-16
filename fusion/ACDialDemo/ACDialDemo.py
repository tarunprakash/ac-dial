"""AC dial demo for Autodesk Fusion: both dial drives (mode on the right, temperature on the left).

Run from Fusion: Utilities > Scripts and Add-Ins (Shift+S) > ACDialDemo > Run.

First run: uses the open document if it already holds the current model (e.g. the STEP file was
opened directly), otherwise imports the assembly named in cad/assembly_info.json into a new
document. Then, for each drive, it pins the fixed parts, adds a revolute joint to the dial and to
the servo gear and links the two with a Motion Link at the gear ratio. After that either dial can
be dragged with the mouse and its servo gear turns with it.
Then it turns the mode dial through its six positions and swings the temperature dial.
Run it again in that document: replays the motion.
"""
import json
import math
import time
import traceback

import adsk.core
import adsk.fusion

# written by make_mode_dial.py every time the model is rebuilt, so this script follows layout changes
INFO_FILE = "/Users/tarunprakash/Work/ac-dial/cad/assembly_info.json"
LOG_FILE = "/Users/tarunprakash/Work/ac-dial/fusion/last_run.txt"
with open(INFO_FILE) as _f:
    _info = json.load(_f)
STEP_FILE = _info["step_file"]
Z_SERVO, Z_DIAL = _info["z_servo"], _info["z_dial"]
RATIO = Z_SERVO / Z_DIAL                 # dial angle = servo angle x 1.5
DRIVES = _info["drives"]                 # name -> dial_axis_cm, servo_axis_cm
SWING = _info.get("temp_swing_deg", 60.0)
# where each dial goes in the demo: degrees clockwise from straight up, as you look at the panel
STOPS = {
    "mode": [("OFF", 0), ("EHX.", -35), ("OFF", 0), ("VENT", 38), ("HI-COOL", 130),
             ("LO-COOL", 187), ("HEAT", 240), ("OFF", 0)],
    "temp": [("middle", 0), ("WARMER", -SWING), ("COLDER", SWING), ("middle", 0)],   # travel is a guess
}
FIXED = ("servo_body", "bracket")                                   # per drive; the panel is fixed too
MOVING = ("dial", "servo_gear", "servo_horn", "servo_shaft", "switch_shaft")
PANEL = "panel_reference"


def find_occ(root, name):
    for occ in root.allOccurrences:
        if occ.component.name.startswith(name):
            return occ
    return None


def has_model(root):
    if root is None or find_occ(root, PANEL) is None:
        return False
    return all(find_occ(root, "%s_%s" % (d, part)) for d in DRIVES for part in MOVING + FIXED)


def axis_face(occ, x, y):
    """Largest cylindrical face of the occurrence whose axis is the vertical line through (x, y) cm."""
    best = None
    for body in occ.bRepBodies:
        for face in body.faces:
            geo = face.geometry
            if geo.surfaceType != adsk.core.SurfaceTypes.CylinderSurfaceType:
                continue
            cyl = adsk.core.Cylinder.cast(geo)
            if abs(cyl.axis.z) < 0.999 or abs(cyl.origin.x - x) > 2e-3 or abs(cyl.origin.y - y) > 2e-3:
                continue
            if best is None or face.area > best.area:
                best = face
    if best is None:
        raise RuntimeError("no round face on the axis (%.3f, %.3f) cm in %s" % (x, y, occ.name))
    return best


def z_angle(occ):
    m = occ.transform2.asArray()
    return math.atan2(m[4], m[0])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def revolute(root, occ, base, face, name):
    geo = adsk.fusion.JointGeometry.createByNonPlanarFace(face, adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
    inp = root.asBuiltJoints.createInput(occ, base, geo)
    inp.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
    joint = root.asBuiltJoints.add(inp)
    joint.name = name
    return joint


def rigid(root, occ, base, name):
    inp = root.asBuiltJoints.createInput(occ, base, None)
    inp.setAsRigidJointMotion()
    joint = root.asBuiltJoints.add(inp)
    joint.name = name
    return joint


def motion(joint):
    return adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)


def nudge(joint, *occs):
    """Turn the joint 10 degrees and back; return how far each given part turned (radians, + = anticlockwise)."""
    before = [z_angle(o) for o in occs]
    motion(joint).rotationValue = math.radians(10)
    adsk.doEvents()
    turned = [wrap(z_angle(o) - b) for o, b in zip(occs, before)]
    motion(joint).rotationValue = 0
    adsk.doEvents()
    return turned


def setup_drive(root, d, panel, notes):
    occ = {part: find_occ(root, "%s_%s" % (d, part)) for part in MOVING + FIXED}
    dx, dy = DRIVES[d]["dial_axis_cm"]
    sx, sy = DRIVES[d]["servo_axis_cm"]
    j_dial = revolute(root, occ["dial"], panel, axis_face(occ["dial"], dx, dy), d + "_dial_turns")
    j_servo = revolute(root, occ["servo_gear"], panel, axis_face(occ["servo_gear"], sx, sy), d + "_servo_turns")
    for part, base in (("switch_shaft", "dial"), ("servo_shaft", "servo_gear"), ("servo_horn", "servo_gear")):
        try:
            rigid(root, occ[part], occ[base], "%s_%s_on_%s" % (d, part, base))
        except Exception:
            notes.append("%s: could not fix %s to %s" % (d, part, base))

    ensure_link(root, d, notes)


def find_link(root, name):
    for link in root.motionLinks:
        if link.name == name:
            return link
    return None


def link_check(j_dial, j_servo, occ_d, occ_s):
    """Turn each joint in turn and see what the two parts do. Returns (ok, description).
    ok = driving either joint turns both parts, opposite ways, the dial RATIO times as far."""
    out, ok = [], True
    for label, joint in (("servo", j_servo), ("dial", j_dial)):
        for _ in range(3):
            adsk.doEvents()
        dd, ds = nudge(joint, occ_d, occ_s)
        out.append("driving the %s joint: dial %+.1f, servo gear %+.1f deg" % (label, math.degrees(dd), math.degrees(ds)))
        if abs(dd) < 1e-6 or abs(ds) < 1e-6 or dd * ds > 0 or abs(abs(dd / ds) - RATIO) > 0.02:
            ok = False
    return ok, "; ".join(out)


def ensure_link(root, d, notes):
    """Make sure the dial and servo-gear joints of drive d are linked like meshing gears.
    Tries the ways a Motion Link can be set up until one tests right."""
    name = d + "_gear_mesh"
    j_dial = root.asBuiltJoints.itemByName(d + "_dial_turns")
    j_servo = root.asBuiltJoints.itemByName(d + "_servo_turns")
    occ_d, occ_s = find_occ(root, d + "_dial"), find_occ(root, d + "_servo_gear")
    if find_link(root, name):
        ok, seen = link_check(j_dial, j_servo, occ_d, occ_s)
        if ok:
            notes.append("%s: gears linked (%s)" % (d, seen))
            return True
        notes.append("%s: existing gear link not working (%s); remaking it" % (d, seen))
        find_link(root, name).deleteMe()
        adsk.doEvents()

    wd = 1 if nudge(j_dial, occ_d)[0] > 0 else -1
    ws = 1 if nudge(j_servo, occ_s)[0] > 0 else -1
    rot = adsk.fusion.JointMotionTypes.RevoluteJointRotateMotionType
    servo_deg, dial_deg = "%d deg" % (Z_DIAL * 5), "%d deg" % (Z_SERVO * 5)     # servo 100 deg <-> dial 150 deg
    tries = [(j_servo, servo_deg, j_dial, dial_deg, wd == ws), (j_servo, servo_deg, j_dial, dial_deg, wd != ws),
             (j_dial, dial_deg, j_servo, servo_deg, wd == ws), (j_dial, dial_deg, j_servo, servo_deg, wd != ws)]
    for n, (j1, v1, j2, v2, rev) in enumerate(tries, 1):
        try:
            inp = root.motionLinks.createInput(j1, j2)
            inp.motionOne = rot
            inp.motionTwo = rot
            inp.valueOne = adsk.core.ValueInput.createByString(v1)
            inp.valueTwo = adsk.core.ValueInput.createByString(v2)
            inp.isReversed = rev
            link = root.motionLinks.add(inp)
            link.name = name
        except Exception:
            notes.append("%s: gear link try %d failed: %s" % (d, n, traceback.format_exc(limit=1).strip().splitlines()[-1]))
            continue
        ok, seen = link_check(j_dial, j_servo, occ_d, occ_s)
        notes.append("%s: gear link try %d %s (%s)" % (d, n, "works" if ok else "does not work", seen))
        if ok:
            return True
        link.deleteMe()
        adsk.doEvents()
    return False


def pin_parts(root, notes):
    """Pin every part that must stay put and unpin every part that must turn. Fusion pins the first
    part of an imported file by itself (here the mode dial), which stops its whole gear pair."""
    moving = tuple("%s_%s" % (d, part) for d in DRIVES for part in MOVING)
    for o in root.allOccurrences:
        fixed = not o.component.name.startswith(moving)
        for prop in ("isGroundToParent", "isGrounded"):
            try:
                if getattr(o, prop) != fixed:
                    setattr(o, prop, fixed)
                    notes.append("%s %s" % ("pinned" if fixed else "unpinned", o.component.name))
            except Exception:
                pass
    adsk.doEvents()


def setup(app, root, notes):
    if not has_model(root):                                       # current model not open: import it
        opts = app.importManager.createSTEPImportOptions(STEP_FILE)
        doc = app.importManager.importToNewDocument(opts)
        design = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
        root = design.rootComponent
        notes.append("imported " + STEP_FILE.rsplit("/", 1)[-1])
        if not has_model(root):
            raise RuntimeError("the imported file does not hold the parts this script expects; "
                               "run make_mode_dial.py again")

    pin_parts(root, notes)
    panel = find_occ(root, PANEL)
    for d in DRIVES:
        setup_drive(root, d, panel, notes)

    cam = app.activeViewport.camera
    cam.isSmoothTransition = False
    cam.target = adsk.core.Point3D.create(-3.5, 0.0, 1.5)
    cam.eye = adsk.core.Point3D.create(-3.5, -14.0, 20.0)       # from below the dials, looking down at the panel
    cam.upVector = adsk.core.Vector3D.create(0, 0, 1)
    cam.isFitView = True
    app.activeViewport.camera = cam
    return root


def play_drive(app, root, d, notes):
    j_dial = root.asBuiltJoints.itemByName(d + "_dial_turns")
    j_servo = root.asBuiltJoints.itemByName(d + "_servo_turns")
    occ_d, occ_s = find_occ(root, d + "_dial"), find_occ(root, d + "_servo_gear")
    md, ms = motion(j_dial), motion(j_servo)
    md.rotationValue = 0
    adsk.doEvents()
    turned_d, turned_s = nudge(j_dial, occ_d, occ_s)
    wd = 1 if turned_d > 0 else -1
    linked = abs(turned_s) > 1e-6          # does turning the dial joint also turn the servo gear?
    ws = 1
    if not linked:
        ws = 1 if nudge(j_servo, occ_s)[0] > 0 else -1

    vp = app.activeViewport
    here = 0.0
    for name, target in STOPS[d]:
        steps = max(1, int(abs(target - here) / 2.5))
        for i in range(1, steps + 1):
            a = here + (target - here) * i / steps          # dial angle, clockwise seen from above
            md.rotationValue = wd * math.radians(-a)
            if not linked:
                ms.rotationValue = -ws * math.radians(-a / RATIO)
            adsk.doEvents()
            vp.refresh()
        here = float(target)
        t0 = time.time()
        while time.time() - t0 < 0.6:
            adsk.doEvents()
    return linked


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    notes = []
    quiet = isinstance(context, dict) and context.get("quiet")       # no message box (used for automated runs)
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        root = design.rootComponent if design else None
        ready = has_model(root) and all(root.asBuiltJoints.itemByName(d + "_dial_turns") for d in DRIVES)
        if not ready:
            root = setup(app, root, notes)
        else:                                  # joints already there: check the gear links, repair if needed
            pin_parts(root, notes)
            for d in DRIVES:
                ensure_link(root, d, notes)
        linked = [play_drive(app, root, d, notes) for d in DRIVES]
        result = "OK"
        tip = ("Now drag either dial with the mouse: its orange servo gear turns with it."
               if all(linked) else "The gears were turned by the script (they are not linked for dragging).")
        text = ("The mode dial (blue, right) just went OFF > EHX. > OFF > VENT > HI-COOL > LO-COOL > HEAT > OFF,\n"
                "then the temperature dial (green, left) swung to WARMER and COLDER.\n\n" + tip +
                "\n\nRun ACDialDemo again to replay.\n\n" + "\n".join(notes))
    except Exception:
        result = "FAILED"
        text = "ACDialDemo failed:\n" + "\n".join(notes) + "\n\n" + traceback.format_exc()
    app.log("ACDialDemo %s: %s" % (result, "; ".join(notes)))
    try:
        with open(LOG_FILE, "w") as f:
            f.write("%s %s\n%s\n" % (result, time.strftime("%Y-%m-%d %H:%M:%S"), text))
    except Exception:
        pass
    if ui and not quiet:
        ui.messageBox(text, "AC dial demo")
