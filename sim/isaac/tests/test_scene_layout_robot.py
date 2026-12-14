"""Our primitive robot as a PhysX articulation (no Isaac Sim, no pxr): the spec
(scene_own.robot_articulation: the same parts on three links, masses and inertias, joint frames,
drives, colliders, materials, the numbers the physx plant depends on, and what each switch of
wire.PHYSX_ROBOT_DEFAULTS changes), its authoring by scene_own.build(..., articulated=True,
switches=...) against a recording fake of pxr whose UsdPhysics part knows only the schema and
attribute names of the OpenUSD documentation (a typo fails here as it would in Isaac Sim; the
root on the robot prim, the twin at wire.LOOK_PRIM; the kinematic robot pinned as it was
authored before the articulation), scene_isaac's wheel geometry check and PhysX tuning against
fake Isaac modules, and smoke_g1's read-back judge and articulation sub-step (its facts kept
when it fails, its judge the build's switches).

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_scene_layout_robot.py -v
"""
import contextlib
import copy
import hashlib
import io
import json
import math
import sys
import types
import unittest
from unittest import mock

import support  # noqa: F401  (sys.path)

from rgisaac import scene_isaac, scene_own, wire  # noqa: E402

smoke = support.load_entry("smoke_g1")
SPEC = scene_own.robot_articulation()
_MISSING = object()


def compose(link, part):
    """A link part's position in the robot frame (the links carry no rotation)."""
    return [o + p for o, p in zip(link["origin"], part["pos"])]


# =============================================================================== the spec
class SpecTests(unittest.TestCase):
    def test_the_links_carry_exactly_the_kinematic_robots_parts(self):
        flat = {p["name"]: p for p in scene_own.robot_parts()}
        seen = {}
        for link in SPEC["links"].values():
            for part in link["parts"]:
                self.assertNotIn(part["name"], seen)
                seen[part["name"]] = dict(part, pos=compose(link, part))
        self.assertEqual(set(seen), set(flat))
        for name, part in flat.items():
            for key, value in part.items():
                if key == "pos":
                    for a, b in zip(seen[name]["pos"], value):
                        self.assertAlmostEqual(a, b, places=12)
                else:
                    self.assertEqual(seen[name][key], value, (name, key))

    def test_three_links_side_by_side_and_the_root_is_the_chassis(self):
        self.assertEqual(set(SPEC["links"]), {"chassis_link", "left_wheel_link", "right_wheel_link"})
        self.assertEqual(SPEC["root"], "chassis_link")
        self.assertEqual(SPEC["links"]["chassis_link"]["origin"], [0.0, 0.0, 0.0])   # = robot frame

    def test_wheel_geometry_and_joint_frames(self):
        r, b = SPEC["wheel_radius_m"], SPEC["wheel_base_m"]
        self.assertAlmostEqual(r, 0.075)
        self.assertAlmostEqual(b, 0.38)
        self.assertEqual(SPEC["wheel_joints"], ["left_wheel_joint", "right_wheel_joint"])
        for name, j in SPEC["joints"].items():
            self.assertEqual((j["axis"], j["body0"]), ("Y", "chassis_link"))
            body0, body1 = SPEC["links"][j["body0"]], SPEC["links"][j["body1"]]
            for i in range(3):          # the joint frame is one point seen from both bodies
                self.assertAlmostEqual(body0["origin"][i] + j["local_pos0"][i],
                                       body1["origin"][i] + j["local_pos1"][i], places=12)
            self.assertAlmostEqual(body1["origin"][2], r)       # the axle at the wheel's radius
        left = SPEC["links"]["left_wheel_link"]["origin"]
        right = SPEC["links"]["right_wheel_link"]["origin"]
        self.assertGreater(left[1], 0.0)                         # left is +y
        self.assertAlmostEqual(left[0], 0.0)                     # the axle through the origin:
        self.assertAlmostEqual(right[0], 0.0)                    # it turns in place about it
        self.assertAlmostEqual(left[1] + right[1], 0.0)

    def test_collect_joints_on_the_authored_stage_gives_the_spec(self):
        g = scene_isaac.wheel_geometry_from(scene_own.articulation_joint_facts())
        self.assertEqual(g, {"wheel_radius_m": 0.075, "wheel_base_m": 0.38,
                             "left_dof": "left_wheel_joint", "right_dof": "right_wheel_joint"})
        self.assertEqual(scene_isaac.own_wheel_geometry(scene_own.articulation_joint_facts()), g)

    def test_masses_and_inertias_are_physical(self):
        self.assertEqual(scene_own.box_inertia(12.0, [1.0, 2.0, 3.0]), [13.0, 10.0, 5.0])
        self.assertEqual(scene_own.cylinder_inertia(2.0, 1.0, 3.0, "Y"), [2.0, 1.0, 2.0])
        for name, link in SPEC["links"].items():
            m, ii = link["mass_kg"], link["inertia_kgm2"]
            self.assertGreater(m, 0.0, name)
            for k in range(3):          # positive, and each at most the sum of the others
                self.assertGreater(ii[k], 0.0, name)
                self.assertLessEqual(ii[k], ii[(k + 1) % 3] + ii[(k + 2) % 3] + 1e-12, name)
        wheel = SPEC["links"]["left_wheel_link"]["inertia_kgm2"]
        self.assertGreater(wheel[1], wheel[0])                  # the axle (y) is the spin axis
        self.assertAlmostEqual(SPEC["total_mass_kg"], 22.0)

    def test_it_rests_on_its_wheels_and_a_caster_stops_any_pitch(self):
        com = SPEC["links"]["chassis_link"]["com_m"]
        self.assertAlmostEqual(com[0], 0.0)                     # over the axle line ...
        self.assertAlmostEqual(com[1], 0.0)
        chassis = scene_own.robot_parts()[0]
        self.assertTrue(chassis["pos"][2] - chassis["size"][2] / 2 <= com[2]
                        <= chassis["pos"][2] + chassis["size"][2] / 2)  # ... inside the body
        clear = wire.PHYSX_ROBOT_DEFAULTS["gap_mm"] / 1000.0
        casters = [c for c in SPEC["links"]["chassis_link"]["colliders"] if c["material"] == "caster"]
        self.assertEqual(len(casters), 2)
        xs = sorted(c["pos"][0] for c in casters)
        self.assertLess(xs[0], 0.0)
        self.assertGreater(xs[1], 0.0)                          # one in front, one behind
        for c in casters:
            self.assertAlmostEqual(c["pos"][2] - c["radius"], clear)      # clear of the floor
            self.assertAlmostEqual(c["pos"][1], 0.0)
            pitch = math.degrees(math.atan2(clear, abs(c["pos"][0])))
            self.assertLess(pitch, 0.5)                         # invisible rocking
        for name in ("left_wheel_link", "right_wheel_link"):
            (w,) = SPEC["links"][name]["colliders"]
            self.assertEqual((w["shape"], w["material"]), ("sphere", "wheel"))
            self.assertAlmostEqual(SPEC["links"][name]["origin"][2] - w["radius"], 0.0)  # on z = 0
            self.assertAlmostEqual(w["radius"], SPEC["wheel_radius_m"])
        (body,) = [c for c in SPEC["links"]["chassis_link"]["colliders"] if c["shape"] == "box"]
        self.assertGreater(body["pos"][2] - body["size"][2] / 2, 2 * SPEC["wheel_radius_m"])

    def test_the_drives_follow_the_legacy_shaping_without_slipping(self):
        g = scene_own.GRAVITY_MPS2
        r = SPEC["wheel_radius_m"]
        m = SPEC["total_mass_kg"]
        mu = min(scene_own.ROBOT_PHYSICS["wheel_friction"], 1.0)     # the ground's is 1.0
        for j in SPEC["joints"].values():
            d = j["drive"]
            self.assertEqual((d["type"], d["stiffness"], d["target_velocity"]), ("force", 0.0, 0.0))
            self.assertAlmostEqual(d["damping_per_deg"], d["damping_per_rad"] * math.pi / 180.0)
            need = m * max(wire.DRIVE_SHAPING_ACCEL, wire.DRIVE_SHAPING_DECEL) * r / 2.0
            grip = mu * (m * g / 2.0) * r            # the casters clear the floor: half each
            self.assertGreater(d["max_force_nm"], 2.0 * need)  # the shaped ramps, with margin
            self.assertLess(d["max_force_nm"], grip)           # never more than the tyre holds
            # the velocity loop is fast against a 10 ms step even with the robot's whole inertia
            inertia = m * r * r / 2.0 + SPEC["links"]["left_wheel_link"]["inertia_kgm2"][1]
            self.assertLess(inertia / d["damping_per_rad"], wire.PHYSICS_DT / 4.0)
        top_wheel = wire.WHEEL_MAX_LINEAR / r + wire.WHEEL_MAX_ANGULAR * SPEC["wheel_base_m"] / (2 * r)
        self.assertLess(top_wheel, 100.0)            # rad/s: under any default joint speed cap

    def test_materials(self):
        w, c = SPEC["materials"]["wheel"], SPEC["materials"]["caster"]
        self.assertEqual((w["static_friction"], w["dynamic_friction"], w["combine"]),
                         (1.0, 1.0, "average"))
        self.assertEqual((c["static_friction"], c["dynamic_friction"], c["combine"]),
                         (0.0, 0.0, "min"))
        self.assertEqual((w["restitution"], c["restitution"]), (0.0, 0.0))

    def test_the_footprint_is_the_contact_footprint(self):
        lo = [min(scene_own.part_bounds(p)[0][i] for p in scene_own.robot_parts()) for i in range(3)]
        hi = [max(scene_own.part_bounds(p)[1][i] for p in scene_own.robot_parts()) for i in range(3)]
        self.assertEqual(scene_isaac.footprint_from_bounds(lo, hi),
                         [wire.FOOTPRINT_HALF_LENGTH_M, wire.FOOTPRINT_HALF_WIDTH_M])
        self.assertAlmostEqual(lo[2], 0.0)

    def test_json_and_deterministic(self):
        self.assertEqual(json.loads(json.dumps(SPEC, allow_nan=False)), SPEC)
        self.assertEqual(scene_own.robot_articulation(), SPEC)
        spec = scene_own.robot_articulation()
        spec["links"]["chassis_link"]["parts"][0]["pos"][0] = 9.0
        self.assertNotEqual(scene_own.robot_parts()[0]["pos"][0], 9.0)       # copies


def leaves(obj, path=()):
    """(path, value) of every leaf of a nested dict / list."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            yield from leaves(v, path + (k,))
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            yield from leaves(v, path + (i,))
    else:
        yield path, obj


def changed(a, b):
    """The leaf paths at which two specs differ."""
    la, lb = dict(leaves(a)), dict(leaves(b))
    return {k for k in set(la) | set(lb) if la.get(k, _MISSING) != lb.get(k, _MISSING)}


class SwitchTests(unittest.TestCase):
    """robot_articulation(switches): wire.PHYSX_ROBOT_DEFAULTS by default; each switch changes
    its own part of the spec and nothing else."""

    def test_the_defaults_are_wire_s_and_not_robot_physics(self):
        self.assertEqual(SPEC["switches"], wire.PHYSX_ROBOT_DEFAULTS)
        self.assertEqual(wire.PHYSX_ROBOT_DEFAULTS["gap_mm"], 1.0)     # the README's 1 mm
        for given in (None, {}, [], dict(wire.PHYSX_ROBOT_DEFAULTS)):
            self.assertEqual(scene_own.robot_articulation(given), SPEC, given)
        self.assertEqual(set(scene_own.ROBOT_PHYSICS) & set(wire.PHYSX_ROBOT_DEFAULTS), set())
        for gone in ("caster_clearance_m", "caster_combine", "drive_damping_nms_per_rad"):
            self.assertNotIn(gone, scene_own.ROBOT_PHYSICS)
        self.assertEqual(SPEC["articulation_root_path"], "%s/chassis_link" % wire.ROBOT_PRIM)
        for bad in ({"gap_mm": 11}, {"look": "both"}, [("hide", "1")]):
            with self.assertRaises(ValueError):
                scene_own.robot_articulation(bad)

    def test_each_switch_changes_only_its_own_part(self):
        chassis = SPEC["links"]["chassis_link"]["colliders"]
        casters = [i for i, c in enumerate(chassis) if c["material"] == "caster"]
        cases = {
            "gap_mm": (3, {("links", "chassis_link", "colliders", i, "pos", 2) for i in casters}),
            "damping": (5730, {("joints", j, "drive", k) for j in SPEC["joints"]
                               for k in ("damping_per_deg", "damping_per_rad")}),
            "combine": ("multiply", {("materials", "caster", "combine")}),
            "root": ("robot", {("articulation_root_path",)}),
            "look": ("twin", set()),            # scene_own.build and scene_isaac act on these
            "flush": ("decor", set())}
        self.assertEqual(set(cases), set(wire.PHYSX_ROBOT_DEFAULTS))
        for name, (value, paths) in cases.items():
            spec = scene_own.robot_articulation({name: value})
            self.assertEqual(changed(spec, SPEC), paths | {("switches", name)}, name)
            self.assertEqual(json.loads(json.dumps(spec, allow_nan=False)), spec)

    def test_gap_mm_lifts_the_caster_bottoms(self):
        spec = scene_own.robot_articulation({"gap_mm": 3})
        chassis = spec["links"]["chassis_link"]
        casters = [c for c in chassis["colliders"] if c["material"] == "caster"]
        self.assertEqual(len(casters), 2)
        for c in casters:
            self.assertAlmostEqual(c["pos"][2] - c["radius"], 0.003, places=12)   # above z = 0
            self.assertLess(math.degrees(math.atan2(0.003, abs(c["pos"][0]))), 0.7)   # the pitch
        touching = scene_own.robot_articulation([("gap_mm", "0")])               # the CLI's str
        self.assertEqual(touching, scene_own.robot_articulation({"gap_mm": 0}))

    def test_damping_is_authored_per_degree(self):
        spec = scene_own.robot_articulation({"damping": 5730})
        for j in spec["joints"].values():
            self.assertEqual(j["drive"]["damping_per_rad"], 5730.0)
            self.assertAlmostEqual(j["drive"]["damping_per_deg"], 100.0, delta=0.01)
        for j in SPEC["joints"].values():
            self.assertEqual(j["drive"]["damping_per_rad"], 100.0)
            self.assertAlmostEqual(j["drive"]["damping_per_deg"], 100.0 * math.pi / 180.0)

    def test_combine_and_root(self):
        spec = scene_own.robot_articulation({"combine": "multiply"})
        self.assertEqual(spec["materials"]["caster"]["combine"], "multiply")
        self.assertEqual(spec["materials"]["wheel"]["combine"], "average")
        spec = scene_own.robot_articulation({"root": "robot"})
        self.assertEqual(spec["articulation_root_path"], wire.ROBOT_PRIM)
        self.assertEqual(spec["root"], "chassis_link")          # still the root body


# =============================================================================== fake pxr
def lower_first(s):
    return s[:1].lower() + s[1:]


class FakePrim:
    def __init__(self, stage, path, type_name):
        self.stage, self.path, self.type_name = stage, path, type_name
        self.apis, self.attrs, self.rels = [], {}, {}

    def __bool__(self):
        return True

    def IsValid(self):
        return True

    def GetPath(self):
        return self.path

    def GetPrim(self):
        return self

    def GetTypeName(self):
        return self.type_name

    def AddAppliedSchema(self, name):
        self.apis.append(name)
        return True


class NoPrim:
    def __bool__(self):
        return False

    def IsValid(self):
        return False


class FakeStage:
    def __init__(self):
        self.prims = {}

    def GetPrimAtPath(self, path):
        return self.prims.get(str(path), NoPrim())

    def define(self, path, type_name):
        path = str(path)
        prim = self.prims.get(path)
        if prim is None:
            prim = self.prims[path] = FakePrim(self, path, type_name)
        prim.type_name = type_name
        return prim

    def under(self, root):
        return {p: q for p, q in self.prims.items() if p == root or p.startswith(root + "/")}


class Attr:
    def __init__(self, prim, name):
        self.prim, self.name = prim, name

    def Set(self, value):
        self.prim.attrs[self.name] = value
        return True

    def Get(self):
        return self.prim.attrs.get(self.name)


class Rel:
    def __init__(self, prim, name):
        self.prim, self.name = prim, name

    def SetTargets(self, targets):
        self.prim.rels[self.name] = [str(t) for t in targets]
        return True


class Strict:
    """A typed UsdPhysics schema: only the Create*Attr / Create*Rel methods of ATTRS / RELS (the
    OpenUSD documentation's attribute names); anything else is an AttributeError, as a typo would
    be in Isaac Sim."""
    ATTRS, RELS, PREFIX = {}, {}, ""

    def __init__(self, prim, instance=None):
        self.prim, self.instance = prim, instance

    def GetPrim(self):
        return self.prim

    def GetPath(self):
        return self.prim.path

    def __getattr__(self, name):
        attrs, rels = type(self).ATTRS, type(self).RELS
        if name in attrs:
            usd = attrs[name]
            if self.instance is not None:
                usd = usd.replace("<i>", self.instance)

            def create(value=_MISSING, *_more):
                a = Attr(self.prim, usd)
                if value is not _MISSING:
                    a.Set(value)
                return a
            return create
        if name in rels:
            return lambda: Rel(self.prim, rels[name])
        raise AttributeError("%s has no %s (not in the OpenUSD schema)" % (type(self).__name__, name))


def api_class(schema, attrs=None, rels=None, multi=False):
    cls = type(schema, (Strict,), {"ATTRS": attrs or {}, "RELS": rels or {}})

    def apply(prim, *instance):
        if multi:
            (name,) = instance
            prim.apis.append("%s:%s" % (schema, name))
            return cls(prim, name)
        if instance:
            raise TypeError("%s is single-apply" % schema)
        prim.apis.append(schema)
        return cls(prim)
    cls.Apply = staticmethod(apply)
    return cls


def typed_class(type_name, attrs=None, rels=None):
    cls = type(type_name, (Strict,), {"ATTRS": attrs or {}, "RELS": rels or {}})
    cls.Define = staticmethod(lambda stage, path: cls(stage.define(path, type_name)))
    return cls


JOINT_ATTRS = {"CreateLocalPos0Attr": "physics:localPos0", "CreateLocalRot0Attr": "physics:localRot0",
               "CreateLocalPos1Attr": "physics:localPos1", "CreateLocalRot1Attr": "physics:localRot1",
               "CreateJointEnabledAttr": "physics:jointEnabled",
               "CreateCollisionEnabledAttr": "physics:collisionEnabled",
               "CreateExcludeFromArticulationAttr": "physics:excludeFromArticulation",
               "CreateBreakForceAttr": "physics:breakForce",
               "CreateBreakTorqueAttr": "physics:breakTorque"}
JOINT_RELS = {"CreateBody0Rel": "physics:body0", "CreateBody1Rel": "physics:body1"}


def fake_usd_physics():
    """UsdPhysics with the schemas scene_own uses, names from the OpenUSD class references."""
    return types.SimpleNamespace(
        RigidBodyAPI=api_class("PhysicsRigidBodyAPI", {
            "CreateRigidBodyEnabledAttr": "physics:rigidBodyEnabled",
            "CreateKinematicEnabledAttr": "physics:kinematicEnabled",
            "CreateStartsAsleepAttr": "physics:startsAsleep",
            "CreateVelocityAttr": "physics:velocity",
            "CreateAngularVelocityAttr": "physics:angularVelocity"}),
        MassAPI=api_class("PhysicsMassAPI", {
            "CreateMassAttr": "physics:mass", "CreateDensityAttr": "physics:density",
            "CreateCenterOfMassAttr": "physics:centerOfMass",
            "CreateDiagonalInertiaAttr": "physics:diagonalInertia",
            "CreatePrincipalAxesAttr": "physics:principalAxes"}),
        CollisionAPI=api_class("PhysicsCollisionAPI", {
            "CreateCollisionEnabledAttr": "physics:collisionEnabled"}),
        ArticulationRootAPI=api_class("PhysicsArticulationRootAPI"),
        MaterialAPI=api_class("PhysicsMaterialAPI", {
            "CreateStaticFrictionAttr": "physics:staticFriction",
            "CreateDynamicFrictionAttr": "physics:dynamicFriction",
            "CreateRestitutionAttr": "physics:restitution",
            "CreateDensityAttr": "physics:density"}),
        DriveAPI=api_class("PhysicsDriveAPI", {
            "CreateTypeAttr": "drive:<i>:physics:type",
            "CreateMaxForceAttr": "drive:<i>:physics:maxForce",
            "CreateTargetPositionAttr": "drive:<i>:physics:targetPosition",
            "CreateTargetVelocityAttr": "drive:<i>:physics:targetVelocity",
            "CreateDampingAttr": "drive:<i>:physics:damping",
            "CreateStiffnessAttr": "drive:<i>:physics:stiffness"}, multi=True),
        RevoluteJoint=typed_class("PhysicsRevoluteJoint", dict(JOINT_ATTRS, **{
            "CreateAxisAttr": "physics:axis", "CreateLowerLimitAttr": "physics:lowerLimit",
            "CreateUpperLimitAttr": "physics:upperLimit"}), JOINT_RELS))


class Loose:
    """A UsdGeom / UsdShade object: Create<Name>Attr records <name>, the xform ops record
    xformOp:<op>, everything else returns another Loose."""

    def __init__(self, prim, what=""):
        self.prim, self.what = prim, what

    def GetPrim(self):
        return self.prim

    def GetPath(self):
        return self.prim.path

    def _op(self, kind):
        def add(_precision=None, suffix=None):
            return Attr(self.prim, "xformOp:%s%s" % (kind, ":" + suffix if suffix else ""))
        return add

    def __getattr__(self, name):
        if name.startswith("Create") and name.endswith("Attr"):
            usd = lower_first(name[len("Create"):-len("Attr")])

            def create(value=_MISSING, *_more):
                a = Attr(self.prim, usd)
                if value is not _MISSING:
                    a.Set(value)
                return a
            return create
        for op, kind in (("AddTranslateOp", "translate"), ("AddOrientOp", "orient"),
                         ("AddScaleOp", "scale"), ("AddRotateZOp", "rotateZ"),
                         ("AddRotateXYZOp", "rotateXYZ")):
            if name == op:
                return self._op(kind)
        return lambda *a, **k: Loose(self.prim, name)


def loose_class(type_name):
    cls = type(type_name, (Loose,), {})
    cls.Define = staticmethod(lambda stage, path: cls(stage.define(path, type_name)))
    return cls


class Binding:
    def __init__(self, prim):
        self.prim = prim

    def Bind(self, material, strength=None, purpose=""):
        self.prim.rels["material:binding" + (":" + purpose if purpose else "")] = [material.prim.path]
        return True


def fake_pxr():
    geom = types.SimpleNamespace(
        Tokens=types.SimpleNamespace(guide="guide", invisible="invisible", inherited="inherited",
                                     none="none", vertex="vertex", z="Z", default_="default",
                                     render="render"),
        XformOp=types.SimpleNamespace(PrecisionDouble="double", PrecisionFloat="float",
                                      PrecisionHalf="half"),
        Imageable=lambda g: Loose(g.GetPrim()), Gprim=lambda g: Loose(g.GetPrim()),
        PrimvarsAPI=lambda g: Loose(g.GetPrim()))
    for t in ("Xform", "Scope", "Cube", "Sphere", "Cylinder", "Capsule", "Mesh"):
        setattr(geom, t, loose_class(t))
    shade = types.SimpleNamespace(
        Material=loose_class("Material"), Shader=loose_class("Shader"),
        MaterialBindingAPI=types.SimpleNamespace(
            Apply=lambda prim: (prim.apis.append("MaterialBindingAPI"), Binding(prim))[1]),
        Tokens=types.SimpleNamespace(weakerThanDescendants="weakerThanDescendants"))
    vec = lambda *v: tuple(float(x) for x in v)          # noqa: E731
    gf = types.SimpleNamespace(Vec3f=vec, Vec3d=vec, Vec2f=vec, Vec3h=vec, Quatf=vec, Quatd=vec,
                               Quath=vec)
    vt = types.SimpleNamespace(Vec3fArray=list, IntArray=list, Vec2fArray=list)
    sdf = types.SimpleNamespace(Path=str, AssetPath=str,
                                ValueTypeNames=types.SimpleNamespace(
                                    Color3f="color3f", Float="float", Float2="float2",
                                    Float3="float3", String="string", Token="token",
                                    Asset="asset", TexCoord2fArray="texCoord2f[]"))
    m = types.ModuleType("pxr")
    m.Gf, m.Sdf, m.UsdGeom, m.UsdPhysics, m.UsdShade, m.Vt = gf, sdf, geom, fake_usd_physics(), shade, vt
    m.Usd = types.SimpleNamespace()
    return m


@contextlib.contextmanager
def installed(**modules):
    saved = {n: sys.modules.get(n, _MISSING) for n in modules}
    try:
        sys.modules.update(modules)
        yield
    finally:
        for n, mod in saved.items():
            if mod is _MISSING:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = mod


def build_stage(articulated=True, robot="primitive", switches=None, stage=None):
    stage = stage or FakeStage()
    with installed(pxr=fake_pxr()):
        h = scene_own.build(stage, robot=robot, articulated=articulated, switches=switches)
    return stage, h


def dump(stage, root):
    """The fake stage under `root` as plain data, keyed by the path relative to root."""
    return {path[len(root):]: {"type": q.type_name, "apis": sorted(q.apis),
                               "attrs": dict(q.attrs), "rels": dict(q.rels)}
            for path, q in stage.under(root).items()}


class AuthoringTests(unittest.TestCase):
    """scene_own.build(stage, robot="primitive", articulated=True) on the fake stage."""

    @classmethod
    def setUpClass(cls):
        cls.stage, cls.h = build_stage()
        cls.robot = cls.stage.under(wire.ROBOT_PRIM)

    def prim(self, *names):
        return self.stage.prims["/".join((wire.ROBOT_PRIM,) + names)]

    def test_the_links_are_rigid_bodies_with_the_spec_mass_properties(self):
        for name, link in SPEC["links"].items():
            p = self.prim(name)
            self.assertEqual(p.type_name, "Xform")
            self.assertIn("PhysicsRigidBodyAPI", p.apis)
            self.assertIn("PhysicsMassAPI", p.apis)
            self.assertEqual(p.attrs["xformOp:translate"], tuple(link["origin"]))
            self.assertEqual(p.attrs["physics:mass"], link["mass_kg"])
            self.assertEqual(p.attrs["physics:centerOfMass"], tuple(link["com_m"]))
            self.assertEqual(p.attrs["physics:diagonalInertia"], tuple(link["inertia_kgm2"]))
            self.assertEqual(p.attrs["physics:principalAxes"], (1.0, 0.0, 0.0, 0.0))
        self.assertEqual(self.h.robot_links, {n: "%s/%s" % (wire.ROBOT_PRIM, n) for n in SPEC["links"]})
        bodies = [p for p, q in self.robot.items() if "PhysicsRigidBodyAPI" in q.apis]
        self.assertEqual(len(bodies), 3)
        for p in bodies:                    # a flat list: no body inside another
            self.assertEqual(p.rsplit("/", 1)[0], wire.ROBOT_PRIM)

    def test_one_articulation_root_on_the_chassis(self):
        roots = [p for p, q in self.robot.items() if "PhysicsArticulationRootAPI" in q.apis]
        self.assertEqual(roots, ["%s/chassis_link" % wire.ROBOT_PRIM])
        self.assertEqual(self.h.robot_root, roots[0])

    def test_the_wheel_joints(self):
        for name, j in SPEC["joints"].items():
            p = self.prim(name)
            self.assertEqual(p.type_name, "PhysicsRevoluteJoint")
            self.assertEqual(p.attrs["physics:axis"], "Y")
            self.assertEqual(p.rels["physics:body0"], ["%s/chassis_link" % wire.ROBOT_PRIM])
            self.assertEqual(p.rels["physics:body1"], ["%s/%s" % (wire.ROBOT_PRIM, j["body1"])])
            self.assertEqual(p.attrs["physics:localPos0"], tuple(j["local_pos0"]))
            self.assertEqual(p.attrs["physics:localPos1"], (0.0, 0.0, 0.0))
            for k in ("physics:localRot0", "physics:localRot1"):
                self.assertEqual(p.attrs[k], (1.0, 0.0, 0.0, 0.0))
            self.assertIn("PhysicsDriveAPI:angular", p.apis)
            d = j["drive"]
            self.assertEqual(p.attrs["drive:angular:physics:type"], "force")
            self.assertEqual(p.attrs["drive:angular:physics:stiffness"], 0.0)
            self.assertEqual(p.attrs["drive:angular:physics:damping"], d["damping_per_deg"])
            self.assertEqual(p.attrs["drive:angular:physics:maxForce"], d["max_force_nm"])
            self.assertEqual(p.attrs["drive:angular:physics:targetVelocity"], 0.0)
            self.assertNotIn("physics:lowerLimit", p.attrs)      # free to spin
            self.assertNotIn("physics:collisionEnabled", p.attrs)   # default: jointed links never collide
        self.assertEqual(set(self.h.robot_joints), set(SPEC["joints"]))

    def test_colliders_are_hidden_guides_with_their_materials(self):
        colliders = {p: q for p, q in self.robot.items() if "PhysicsCollisionAPI" in q.apis}
        want = {}
        for name, link in SPEC["links"].items():
            for c in link["colliders"]:
                want["%s/%s/%s" % (wire.ROBOT_PRIM, name, c["name"])] = c
        self.assertEqual(set(colliders), set(want))
        for path, c in want.items():
            q = colliders[path]
            self.assertEqual(q.type_name, {"box": "Cube", "sphere": "Sphere"}[c["shape"]])
            self.assertEqual((q.attrs["purpose"], q.attrs["visibility"]), ("guide", "invisible"))
            self.assertEqual(q.attrs["xformOp:translate"], tuple(c["pos"]))
            if c["shape"] == "sphere":
                self.assertEqual(q.attrs["radius"], c["radius"])
            else:
                self.assertEqual(q.attrs["xformOp:scale"], tuple(c["size"]))
            mat = (None if c["material"] is None else
                   ["%s/Looks/%s" % (wire.OWN_PRIM, SPEC["materials"][c["material"]]["name"])])
            self.assertEqual(q.rels.get("material:binding:physics"), mat)
        visible = [p for p, q in self.robot.items()
                   if q.type_name in ("Cube", "Sphere", "Cylinder", "Mesh") and p not in colliders]
        for p in visible:               # the visible parts collide with nothing
            self.assertNotIn("PhysicsCollisionAPI", self.stage.prims[p].apis)
            self.assertNotEqual(self.stage.prims[p].attrs.get("purpose"), "guide")

    def test_the_visible_parts_are_where_the_kinematic_robot_has_them(self):
        flat = {p["name"]: p for p in scene_own.robot_parts()}
        for name, link in SPEC["links"].items():
            for part in link["parts"]:
                q = self.prim(name, part["name"])
                world = [a + b for a, b in zip(link["origin"], q.attrs["xformOp:translate"])]
                for a, b in zip(world, flat[part["name"]]["pos"]):
                    self.assertAlmostEqual(a, b, places=12)

    def test_the_physics_materials(self):
        for key, m in SPEC["materials"].items():
            q = self.stage.prims["%s/Looks/%s" % (wire.OWN_PRIM, m["name"])]
            self.assertIn("PhysicsMaterialAPI", q.apis)
            self.assertEqual((q.attrs["physics:staticFriction"], q.attrs["physics:dynamicFriction"],
                              q.attrs["physics:restitution"]),
                             (m["static_friction"], m["dynamic_friction"], m["restitution"]))
            self.assertEqual(self.h.robot_materials[key], q.path)

    def test_the_robot_prim_keeps_the_op_set_scene_isaac_poses(self):
        p = self.stage.prims[wire.ROBOT_PRIM]
        self.assertEqual(set(k for k in p.attrs if k.startswith("xformOp:")),
                         {"xformOp:translate", "xformOp:orient", "xformOp:scale"})
        self.assertEqual(p.apis, [])                            # not a body: the links are

    # The kinematic robot as scene_own authored it at commit 201852a, before the articulated one:
    # sha256 of json.dumps(dump(stage, wire.ROBOT_PRIM), sort_keys=True) on this fake pxr (each
    # part's type, schemas, ops, sizes, extent, colour and look binding). A change to the fake
    # that records more must take it again from that tree.
    KINEMATIC_ROBOT_SHA256 = "869087109c91c38059ce5f4e53d4cd4b6581a6bc275b93f20f6d25e62a0d79bc"

    def test_the_kinematic_robot_is_unchanged(self):
        stage, h = build_stage(articulated=False)
        robot = stage.under(wire.ROBOT_PRIM)
        authored = json.dumps(dump(stage, wire.ROBOT_PRIM), sort_keys=True)
        self.assertEqual(hashlib.sha256(authored.encode()).hexdigest(),
                         self.KINEMATIC_ROBOT_SHA256, authored)
        self.assertEqual(sorted(p.rsplit("/", 1)[1] for p in robot if p != wire.ROBOT_PRIM),
                         sorted(p["name"] for p in scene_own.robot_parts()))
        self.assertFalse(any(q.apis for p, q in robot.items() if p != wire.ROBOT_PRIM
                             and "MaterialBindingAPI" not in q.apis))
        self.assertIsNone(h.robot_root)
        with self.assertRaises(ValueError):
            build_stage(articulated=True, robot="differential_base")
        self.assertIsNone(h.robot_look)
        self.assertNotIn(wire.LOOK_PRIM, stage.prims)
        for p in (wire.ROBOT_PRIM, wire.LOOK_PRIM):            # no articulated robot, no twin
            self.assertNotIn(p, build_stage(articulated=False, robot="differential_base")[0].prims)

    def test_the_default_switches_author_no_twin(self):
        self.assertNotIn(wire.LOOK_PRIM, self.stage.prims)
        self.assertIsNone(self.h.robot_look)
        self.assertNotIn("visibility", self.stage.prims[wire.ROBOT_PRIM].attrs)


class SwitchAuthoringTests(unittest.TestCase):
    """scene_own.build(..., articulated=True, switches=...) on the fake stage."""

    def test_root_robot_puts_the_api_on_the_robot_prim(self):
        stage, h = build_stage(switches={"root": "robot"})
        robot = stage.under(wire.ROBOT_PRIM)
        roots = [p for p, q in robot.items() if "PhysicsArticulationRootAPI" in q.apis]
        self.assertEqual(roots, [wire.ROBOT_PRIM])
        self.assertEqual(h.robot_root, wire.ROBOT_PRIM)
        bodies = sorted(p for p, q in robot.items() if "PhysicsRigidBodyAPI" in q.apis)
        self.assertEqual(bodies, sorted(h.robot_links.values()))    # the links, as with chassis
        self.assertNotIn("PhysicsRigidBodyAPI", stage.prims[wire.ROBOT_PRIM].apis)
        got, want = dump(stage, wire.ROBOT_PRIM), dump(build_stage()[0], wire.ROBOT_PRIM)
        moved = {rel: (set(want[rel]["apis"]) - set(got[rel]["apis"]),
                       set(got[rel]["apis"]) - set(want[rel]["apis"]))
                 for rel in got if got[rel]["apis"] != want[rel]["apis"]}
        self.assertEqual(moved, {"": (set(), {"PhysicsArticulationRootAPI"}),
                                 "/chassis_link": ({"PhysicsArticulationRootAPI"}, set())})
        for rel in set(got) | set(want):                        # nothing else differs
            got[rel]["apis"] = want[rel]["apis"] = None
        self.assertEqual(got, want)

    def test_the_other_switches_reach_the_stage(self):
        stage, _h = build_stage(switches={"gap_mm": 3, "damping": 5730, "combine": "multiply"})
        for name in ("CasterFCollider", "CasterBCollider"):
            q = stage.prims["%s/chassis_link/%s" % (wire.ROBOT_PRIM, name)]
            self.assertAlmostEqual(q.attrs["xformOp:translate"][2] - q.attrs["radius"], 0.003)
        for name in SPEC["joints"]:
            q = stage.prims["%s/%s" % (wire.ROBOT_PRIM, name)]
            self.assertAlmostEqual(q.attrs["drive:angular:physics:damping"], 5730 * math.pi / 180)
        caster = stage.prims["%s/Looks/%s" % (wire.OWN_PRIM, scene_own.ROBOT_MATERIALS["caster"])]
        self.assertEqual((caster.attrs["physics:staticFriction"],
                          caster.attrs["physics:dynamicFriction"]), (0.0, 0.0))  # combine: tune

    def test_twin_authors_the_kinematic_look_at_look_prim(self):
        stage, h = build_stage(switches={"look": "twin"})
        self.assertEqual(h.robot_look, wire.LOOK_PRIM)
        look = stage.prims[wire.LOOK_PRIM]
        x0, y0, _th = wire.ROBOT_START
        self.assertEqual(look.type_name, "Xform")
        self.assertEqual({k: v for k, v in look.attrs.items() if k.startswith("xformOp:")},
                         {"xformOp:translate": (x0, y0, 0.0),
                          "xformOp:orient": (1.0, 0.0, 0.0, 0.0),
                          "xformOp:scale": (1.0, 1.0, 1.0)})
        parts = [p.rsplit("/", 1)[1] for p in stage.under(wire.LOOK_PRIM) if p != wire.LOOK_PRIM]
        self.assertEqual(len(parts), 9)
        self.assertEqual(sorted(parts), sorted(p["name"] for p in scene_own.robot_parts()))
        kinematic, _h = build_stage(articulated=False)       # the same parts, prim for prim
        self.assertEqual(dump(stage, wire.LOOK_PRIM), dump(kinematic, wire.ROBOT_PRIM))
        self.assertFalse(any(a.startswith("Physics") for q in stage.under(wire.LOOK_PRIM).values()
                             for a in q.apis))
        articulated, _h = build_stage()                      # the articulated robot as before
        self.assertEqual(dump(stage, wire.ROBOT_PRIM), dump(articulated, wire.ROBOT_PRIM))

    def test_a_taken_look_prim_is_a_setup_error(self):
        stage = FakeStage()
        stage.define(wire.LOOK_PRIM, "Xform")
        with self.assertRaises(wire.ExitError) as cm:
            build_stage(switches={"look": "twin"}, stage=stage)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertIn(wire.LOOK_PRIM, str(cm.exception))
        self.assertEqual(list(stage.prims), [wire.LOOK_PRIM])  # nothing authored
        build_stage(stage=stage)                             # not ours without the twin

    def test_switches_need_the_articulated_robot(self):
        for kw in ({"switches": {}}, {"switches": {"look": "twin"}},
                   {"switches": {}, "articulated": True, "robot": "differential_base"},
                   {"switches": {"gap_mm": 11}, "articulated": True},
                   {"switches": [("look", "both")], "articulated": True}):
            stage = FakeStage()
            with self.assertRaises(ValueError, msg=kw):      # before pxr is imported: no fake
                scene_own.build(stage, **dict({"robot": "primitive"}, **kw))
            self.assertEqual(stage.prims, {})


# =============================================================================== scene_isaac
class OwnWheelGeometryTests(unittest.TestCase):
    def test_a_stage_that_is_not_the_spec_is_a_setup_error(self):
        good = scene_own.articulation_joint_facts()
        cases = []
        bigger = copy.deepcopy(good)
        for j in bigger:
            j["size"] = [v * 1.1 for v in j["size"]]
        cases.append(bigger)
        cases.append(good[:1])
        renamed = copy.deepcopy(good)
        renamed[0]["name"] = "left_drive_wheel"
        cases.append(renamed)
        swapped = copy.deepcopy(good)
        swapped[0]["center"][1], swapped[1]["center"][1] = swapped[1]["center"][1], swapped[0]["center"][1]
        cases.append(swapped)
        for joints in cases:
            with self.assertRaises(wire.ExitError) as cm:
                scene_isaac.own_wheel_geometry(joints)
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)

    def test_build_accepts_physx_for_the_primitive_robot(self):
        a = types.SimpleNamespace(env="none", robot="primitive", camera="C1", res=(1280, 720),
                                  plant_model="physx")
        self.assertEqual(scene_isaac.resolve_robot_mode(a), "physx")
        self.assertEqual(scene_isaac.validate_args(a, "physx"), ("none", "primitive", "C1", (1280, 720)))


class FakeMaterial:
    log = []
    fail = None

    def __init__(self, paths):
        FakeMaterial.log.append(("RigidBodyMaterial", paths))
        self.modes = (["average"], ["average"], ["average"])

    def set_combine_modes(self, frictions=None, restitutions=None, dampings=None, *, indices=None):
        if FakeMaterial.fail:
            raise RuntimeError(FakeMaterial.fail)
        FakeMaterial.log.append(("set_combine_modes", frictions, restitutions, dampings))
        self.modes = (list(frictions or self.modes[0]), self.modes[1], self.modes[2])

    def get_combine_modes(self, *, indices=None):
        return self.modes


class FakeArticulationPrim:
    """A prim FakeArticulation wraps (Articulation(...).prims): its applied schemas."""

    def __init__(self, path, schemas=()):
        self.path, self.schemas = path, list(schemas)

    def GetPath(self):
        return self.path

    def GetAppliedSchemas(self):
        return list(self.schemas)

    def AddAppliedSchema(self, name):
        FakeArticulation.log.append(("AddAppliedSchema", self.path, name))
        self.schemas.append(name)
        return True


class FakeArticulation:
    log = []
    schemas = ()        # the applied schemas of the prims it wraps, at wrap time

    def __init__(self, paths, **kw):
        FakeArticulation.log.append(("Articulation", paths))
        self.prims = [FakeArticulationPrim(paths, FakeArticulation.schemas)]

    def set_sleep_thresholds(self, thresholds, *, indices=None):
        # as Isaac Sim 6.2 (usd): prim.GetAttribute("physxArticulation:sleepThreshold").Set(...),
        # which raised on our robot without an applied PhysxArticulationAPI (G1b, 12-06)
        for p in self.prims:
            if "PhysxArticulationAPI" not in p.schemas:
                raise RuntimeError("ErrorException: Empty typeName for <%s.physxArticulation:"
                                   "sleepThreshold>" % p.path)
        FakeArticulation.log.append(("set_sleep_thresholds", list(thresholds)))


class TuneTests(unittest.TestCase):
    def setUp(self):
        FakeMaterial.log, FakeMaterial.fail, FakeArticulation.log = [], None, []
        FakeArticulation.schemas = ()
        _stage, own = build_stage()
        self.h = scene_isaac.SceneHandles()
        self.h.own = own
        mods = {"isaacsim": types.ModuleType("isaacsim"),
                "isaacsim.core": types.ModuleType("isaacsim.core"),
                "isaacsim.core.experimental": types.ModuleType("isaacsim.core.experimental"),
                "isaacsim.core.experimental.materials": types.ModuleType("isaacsim.core.experimental.materials"),
                "isaacsim.core.experimental.prims": types.ModuleType("isaacsim.core.experimental.prims")}
        mods["isaacsim.core.experimental.materials"].RigidBodyMaterial = FakeMaterial
        mods["isaacsim.core.experimental.prims"].Articulation = FakeArticulation
        self.mods = mods

    def test_the_caster_combine_mode_and_the_sleep_threshold(self):
        with installed(**self.mods):
            out = scene_isaac.tune_own_articulation(self.h)
        caster = "%s/Looks/%s" % (wire.OWN_PRIM, scene_own.ROBOT_MATERIALS["caster"])
        self.assertEqual(FakeMaterial.log, [("RigidBodyMaterial", caster),
                                            ("set_combine_modes", ["min"], None, None)])
        root = "%s/chassis_link" % wire.ROBOT_PRIM
        self.assertEqual(FakeArticulation.log, [("Articulation", root),
                                                ("AddAppliedSchema", root, "PhysxArticulationAPI"),
                                                ("set_sleep_thresholds", [0.0])])
        self.assertEqual(out, {"caster_combine_modes": [["min"], ["average"], ["average"]],
                               "sleep_threshold": 0.0})
        self.assertEqual(json.loads(json.dumps(out)), out)

    def test_the_articulation_api_through_physx_schema_when_pxr_has_it(self):
        """In Isaac Sim, pxr has PhysxSchema: its Apply puts the API on the wrapped prim (no
        AddAppliedSchema), then the sleep threshold is written, and the apply is noted."""
        applied = []

        def apply(prim):
            applied.append(prim.path)
            prim.schemas.append("PhysxArticulationAPI")
        pxr = types.ModuleType("pxr")
        pxr.PhysxSchema = types.SimpleNamespace(PhysxArticulationAPI=types.SimpleNamespace(Apply=apply))
        err = io.StringIO()
        with installed(pxr=pxr, **self.mods), mock.patch.object(sys, "stderr", err):
            out = scene_isaac.tune_own_articulation(self.h)
        root = "%s/chassis_link" % wire.ROBOT_PRIM
        self.assertEqual(applied, [root])
        self.assertEqual(FakeArticulation.log, [("Articulation", root), ("set_sleep_thresholds", [0.0])])
        self.assertEqual(out["sleep_threshold"], 0.0)
        self.assertNotIn("sleep_threshold_error", out)
        self.assertIn("applied PhysxArticulationAPI to %s" % root, err.getvalue())

    def test_an_applied_articulation_api_is_left_alone(self):
        FakeArticulation.schemas = ("PhysicsArticulationRootAPI", "PhysxArticulationAPI")
        err = io.StringIO()
        with installed(**self.mods), mock.patch.object(sys, "stderr", err):
            out = scene_isaac.tune_own_articulation(self.h)
        self.assertEqual(FakeArticulation.log, [("Articulation", "%s/chassis_link" % wire.ROBOT_PRIM),
                                                ("set_sleep_thresholds", [0.0])])
        self.assertEqual(out["sleep_threshold"], 0.0)
        self.assertNotIn("applied PhysxArticulationAPI", err.getvalue())

    def test_the_apply_helper_reports_what_it_did(self):
        prim = FakeArticulationPrim("/World/Robot/chassis_link")
        with installed(pxr=types.ModuleType("pxr")):          # pxr without PhysxSchema
            self.assertTrue(scene_isaac.apply_physx_articulation_api(prim))
            self.assertFalse(scene_isaac.apply_physx_articulation_api(prim))
        self.assertEqual(prim.schemas, ["PhysxArticulationAPI"])

    def test_a_failing_call_is_noted_not_raised(self):
        FakeMaterial.fail = "no such prim"
        err = io.StringIO()
        with installed(**self.mods), mock.patch.object(sys, "stderr", err):
            out = scene_isaac.tune_own_articulation(self.h)
        self.assertEqual(out["caster_combine_modes_error"], "RuntimeError: no such prim")
        self.assertEqual(out["sleep_threshold"], 0.0)
        self.assertIn("scene: the caster material's friction combine mode was not set", err.getvalue())

    def test_describe_records_the_tuning(self):
        self.h.robot_tuning = {"sleep_threshold": 0.0}
        self.assertEqual(scene_isaac.describe(self.h)["robot_tuning"], {"sleep_threshold": 0.0})
        self.assertIsNone(scene_isaac.describe(scene_isaac.SceneHandles())["robot_tuning"])

    def test_the_switches_reach_the_tuning(self):
        """combine=multiply is the mode set on the caster material; with root=robot the
        Articulation wraps wire.ROBOT_PRIM (the build's h.own.robot_root)."""
        self.h.physx_robot = wire.physx_robot_switches({"combine": "multiply", "root": "robot"})
        _stage, self.h.own = build_stage(switches=self.h.physx_robot)
        with installed(**self.mods):
            out = scene_isaac.tune_own_articulation(self.h)
        self.assertEqual(FakeMaterial.log[1:], [("set_combine_modes", ["multiply"], None, None)])
        self.assertEqual(out["caster_combine_modes"][0], ["multiply"])
        self.assertEqual(FakeArticulation.log, [("Articulation", wire.ROBOT_PRIM),
                                                ("AddAppliedSchema", wire.ROBOT_PRIM, "PhysxArticulationAPI"),
                                                ("set_sleep_thresholds", [0.0])])


# =============================================================================== smoke_g1
def perfect_facts(spec=SPEC):
    """The facts Smoke._robot_articulation reads from a stage that holds `spec`."""
    root = wire.ROBOT_PRIM
    facts = {"articulation_roots": [spec["articulation_root_path"]],
             "rigid_bodies": ["%s/%s" % (root, n) for n in spec["links"]],
             "links": {}, "colliders": {}, "drives": {},
             "wheel_geometry": scene_isaac.wheel_geometry_from(scene_own.articulation_joint_facts()),
             "articulation_dof_names": list(reversed(spec["wheel_joints"]))}
    for name, link in spec["links"].items():
        facts["links"][name] = {k: link[k] for k in ("mass_kg", "com_m", "inertia_kgm2")}
        for c in link["colliders"]:
            facts["colliders"]["%s/%s/%s" % (root, name, c["name"])] = {
                "type": "Sphere" if c["shape"] == "sphere" else "Cube", "purpose": "guide",
                "visibility": "invisible",
                "material": None if c["material"] is None else "%s/Looks/%s" % (
                    wire.OWN_PRIM, spec["materials"][c["material"]]["name"]),
                "z_m": round(link["origin"][2] + c["pos"][2], 6)}
    for name, j in spec["joints"].items():
        facts["drives"][name] = {"axis": "Y", "body0": ["%s/%s" % (root, j["body0"])],
                                 "body1": ["%s/%s" % (root, j["body1"])],
                                 "local_pos0": j["local_pos0"], "local_pos1": j["local_pos1"],
                                 "type": "force", "stiffness": 0.0,
                                 "damping": j["drive"]["damping_per_deg"],
                                 "max_force": j["drive"]["max_force_nm"]}
    return facts


class ArticulationProblemsTests(unittest.TestCase):
    def test_a_stage_with_the_spec_has_no_problems(self):
        self.assertEqual(smoke.articulation_problems(perfect_facts(), SPEC), [])

    def test_each_deviation_is_named(self):
        def bad(change):
            f = perfect_facts()
            change(f)
            return smoke.articulation_problems(f, SPEC)
        left = "left_wheel_joint"
        caster = "%s/chassis_link/CasterFCollider" % wire.ROBOT_PRIM
        cases = [
            (lambda f: f.update(articulation_roots=[wire.ROBOT_PRIM]), "articulation roots"),
            (lambda f: f["drives"][left].update(damping=SPEC["joints"][left]["drive"]["damping_per_rad"]),
             "damping"),                # per radian written where USD wants per degree
            (lambda f: f["drives"][left].update(axis="X"), "axis"),
            (lambda f: f["colliders"][caster].update(visibility="inherited"), "visibility"),
            (lambda f: f["colliders"][caster].update(material=None), "material"),
            (lambda f: f["links"]["chassis_link"].update(mass_kg=1.0), "mass_kg"),
            (lambda f: f.update(articulation_dof_names=[]), "DOFs"),
            (lambda f: f["wheel_geometry"].update(wheel_radius_m=0.08), "wheel geometry"),
            (lambda f: f["colliders"].pop(caster), "collider"),
            (lambda f: f["colliders"][caster].update(z_m=0.035), "z_m"),    # resting on the floor
            (lambda f: f["colliders"][caster].pop("z_m"), "z_m"),
        ]
        for change, word in cases:
            problems = bad(change)
            self.assertTrue(problems and any(word in p for p in problems), (word, problems))

    def test_the_spec_of_the_build_s_switches_is_the_judge(self):
        """The root path, the caster z and the damping come from the spec articulation_problems
        is given (smoke: robot_articulation(h.physx_robot)): a stage built with other switches
        is named."""
        for switches, word in (({"root": "robot"}, "articulation roots"),
                               ({"gap_mm": 3}, "CasterFCollider z_m"),
                               ({"damping": 5730}, "left_wheel_joint damping"),
                               ({"look": "twin", "flush": "decor", "combine": "multiply"}, None)):
            spec = scene_own.robot_articulation(switches)
            self.assertEqual(smoke.articulation_problems(perfect_facts(spec), spec), [], switches)
            against_default = smoke.articulation_problems(perfect_facts(spec), SPEC)
            against_switched = smoke.articulation_problems(perfect_facts(), spec)
            if word is None:            # USD holds none of these (the look, flush, tuning)
                self.assertEqual((against_default, against_switched), ([], []))
                continue
            for problems in (against_default, against_switched):
                self.assertTrue(any(word in p for p in problems), (word, problems))
        spec = scene_own.robot_articulation({"root": "robot"})
        self.assertEqual(perfect_facts(spec)["articulation_roots"], [wire.ROBOT_PRIM])

    def test_the_physx_checks_pick_our_robot_and_the_kinematic_check_an_asset(self):
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=["differential_base", "primitive",
                                                                "nova_carter"]), None, {}, {})
        self.assertEqual((s.physx_robot(), s.asset_robot()), ("primitive", "differential_base"))
        s.a.robots = ["primitive"]
        self.assertEqual((s.physx_robot(), s.asset_robot()), ("primitive", None))
        s.a.robots = ["nova_carter"]
        self.assertEqual((s.physx_robot(), s.asset_robot()), ("nova_carter", "nova_carter"))


class ArticulationCheckTests(unittest.TestCase):
    """Smoke.check_robot's articulation sub-step against fakes of the build and the stage reads
    (no prim found): what it read stays in the facts when its problems fail it, and its judge
    is robot_articulation() of the build's own switches (h.physx_robot)."""

    def run_check(self, switches=None, problems=()):
        log = []
        h = types.SimpleNamespace(
            physx_robot=wire.physx_robot_switches(switches), stage="the stage",
            wheel_geometry={"wheel_radius_m": 0.075, "wheel_base_m": 0.38,
                            "left_dof": "left_wheel_joint", "right_dof": "right_wheel_joint"},
            robot_tuning={"caster_combine_modes_error": "RuntimeError: no such prim",
                          "sleep_threshold": 0.0},
            footprint_half_m=[0.35, 0.25], robot_z=0.0,
            own=types.SimpleNamespace(robot_links={}, robot_joints={},
                                      robot_root="%s/chassis_link" % wire.ROBOT_PRIM))

        def build(a, robot_mode=None):
            log.append(("build", a.robot, a.plant_model, robot_mode, a.physx_robot))
            return h

        def judge(facts, spec):
            log.append(("judge", spec))
            return list(problems)

        pxr = types.ModuleType("pxr")
        pxr.Usd = types.SimpleNamespace(TimeCode=types.SimpleNamespace(Default=lambda: 0.0))
        pxr.UsdGeom = pxr.UsdPhysics = pxr.UsdShade = types.SimpleNamespace()
        s = smoke.Smoke(types.SimpleNamespace(envs=[], robots=["primitive"], physx_robot=switches),
                        types.SimpleNamespace(tracebacks={}, bench={}), {}, {})
        facts = {}
        with installed(pxr=pxr, isaacsim=None), \
                mock.patch.object(scene_isaac, "build", build), \
                mock.patch.object(scene_isaac, "world_translation",
                                  lambda stage, path: [1.0, 1.0, 0.0]), \
                mock.patch.object(scene_isaac, "collect_joints", lambda stage, path: []), \
                mock.patch.object(smoke, "articulation_problems", judge), \
                mock.patch.multiple(smoke.Smoke, fresh=lambda self: None,
                                    count_prims=staticmethod(lambda stage, root, want: []),
                                    _robot_build=lambda self, robot: {"still": "a still"}):
            try:
                s.check_robot(facts)
                facts["_finished"] = True
            except RuntimeError as e:
                facts["_finished"] = str(e)
        return facts, log

    def test_the_facts_stay_when_the_problems_fail_it(self):
        wrong = ["link chassis_link mass_kg 1.0, not 20.0"]
        facts, _log = self.run_check(problems=wrong)
        self.assertEqual(facts["_finished"], "sub-steps failed: primitive")
        f = facts["primitive"]
        self.assertEqual(f["_failed"], ["articulation"])
        self.assertIn("not the spec: link chassis_link mass_kg 1.0", f["articulation_error"])
        art = f["articulation"]
        self.assertEqual(art["problems"], wrong)
        self.assertEqual(art["tuning"], {"caster_combine_modes_error": "RuntimeError: no such prim",
                                         "sleep_threshold": 0.0})
        self.assertEqual(art["physx_robot"], wire.PHYSX_ROBOT_DEFAULTS)
        self.assertIn("articulation_dof_names_error", art)         # no Isaac here
        for key in ("wheel_geometry", "footprint_half_m", "robot_z", "joints",
                    "articulation_roots", "rigid_bodies", "links", "colliders", "drives"):
            self.assertIn(key, art)
        self.assertEqual(f["build"], {"still": "a still"})        # the next sub-step ran
        json.dumps(smoke.jsonable(facts), allow_nan=False)

    def test_the_judge_is_the_spec_of_the_builds_switches(self):
        switches = {"root": "robot", "gap_mm": 3, "damping": 5730, "look": "twin"}
        facts, log = self.run_check(switches)
        self.assertIs(facts["_finished"], True, facts)
        self.assertEqual(log[0], ("build", "primitive", "physx", None, switches))
        (spec,) = [e[1] for e in log if e[0] == "judge"]
        resolved = wire.physx_robot_switches(switches)
        self.assertEqual(spec, scene_own.robot_articulation(resolved))
        self.assertNotEqual(spec, SPEC)
        art = facts["primitive"]["articulation"]
        self.assertEqual((art["physx_robot"], art["problems"]), (resolved, []))


if __name__ == "__main__":
    unittest.main()
