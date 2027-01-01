"""Drake, discrete plant, default contact approximation ("lagged" in Drake 1.60).

"point": one contact point per pair of shapes.
"hydroelastic": rigid body on a compliant floor, so pressure under a level face is
    uniform, the same assumption as the exact reference. Drake shapes as they come:
    it puts one friction point on each mesh polygon, and it does not refine the mesh
    of a Box, whatever the resolution hint says.
"hydroelastic-fine": the same with boxes given as a finely divided Mesh.
"""
import logging
from itertools import product

import numpy as np
from pydrake.common import MemoryFile
from pydrake.common.value import Value
from pydrake.geometry import (
    AddCompliantHydroelasticProperties,
    AddCompliantHydroelasticPropertiesForHalfSpace,
    AddContactMaterial,
    AddRigidHydroelasticProperties,
    Box,
    CollisionFilterDeclaration,
    Cylinder,
    GeometrySet,
    HalfSpace,
    InMemoryMesh,
    Mesh,
    ProximityProperties,
    Sphere,
)
from pydrake.math import RigidTransform
from pydrake.multibody.math import SpatialForce, SpatialVelocity
from pydrake.multibody.plant import (
    AddMultibodyPlantSceneGraph,
    ContactModel,
    CoulombFriction,
    DiscreteContactApproximation,
    ExternallyAppliedSpatialForce,
)
from pydrake.multibody.tree import PrismaticJoint, SpatialInertia, UnitInertia
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder

from ..scene import JAW_HALF, JAW_MASS, Run

# Drake warns that a rigid floor is ignored by its deformable bodies; there are none here.
logging.getLogger("drake").setLevel(logging.ERROR)

SETTINGS = ("point", "hydroelastic", "hydroelastic-fine")
MODULUS = 1e7       # Pa; our choice. experiments/sensitivity.py varies it
THICKNESS = 0.05    # m, of the compliant floor
DIVISIONS = 8       # cells along each box edge in "hydroelastic-fine"


def _properties(scene, kind, modulus):
    p = ProximityProperties()
    AddContactMaterial(friction=CoulombFriction(scene.mu, scene.mu), properties=p)
    if kind == "soft-half-space":
        AddCompliantHydroelasticPropertiesForHalfSpace(THICKNESS, modulus, p)
    elif kind == "soft-jaw":
        AddCompliantHydroelasticProperties(min(JAW_HALF), modulus, p)
    elif kind == "rigid":
        AddRigidHydroelasticProperties(min(scene.size) / 8, p)
    return p


def box_obj(half, n):
    """A box surface as OBJ text, each face divided into n x n cells."""
    index, faces = {}, []

    def vertex(axis, sign, i, j):
        point = [0.0, 0.0, 0.0]
        u, v = (axis + 1) % 3, (axis + 2) % 3
        point[axis] = sign * half[axis]
        point[u], point[v] = (2 * i / n - 1) * half[u], (2 * j / n - 1) * half[v]
        return index.setdefault(tuple(round(c, 12) for c in point), len(index) + 1)

    for axis, sign, i, j in product(range(3), (-1, 1), range(n), range(n)):
        a, b, c, d = (vertex(axis, sign, i + di, j + dj)
                      for di, dj in ((0, 0), (1, 0), (1, 1), (0, 1)))
        # wind each triangle so its normal points out of the box
        for tri in ((a, b, c), (a, c, d)):
            faces.append(tri if sign > 0 else tri[::-1])
    return ("".join(f"v {x} {y} {z}\n" for x, y, z in index)
            + "".join(f"f {a} {b} {c}\n" for a, b, c in faces))


def _shape(scene, fine):
    if scene.shape == "box" and fine:
        obj = MemoryFile(box_obj(scene.size, DIVISIONS), ".obj", "box.obj")
        return Mesh(InMemoryMesh(mesh_file=obj), 1.0)
    if scene.shape == "box":
        return Box(*(2 * s for s in scene.size))
    if scene.shape == "cylinder":
        return Cylinder(scene.size[0], 2 * scene.size[1])
    return Sphere(scene.size[0])


def simulate(scene, setting="point", step=0.001, modulus=MODULUS, approximation=None,
             stiction_tolerance=None, watch=None):
    """approximation: a DiscreteContactApproximation name; None keeps Drake's default.
    stiction_tolerance: m/s, Drake's allowed slip in static friction; None keeps its default.
    watch: called as watch(time, plant, plant_context) after each step."""
    if setting not in SETTINGS:
        raise ValueError(f"unknown setting {setting!r}")
    point = setting == "point"
    floor_kind, body_kind = ("point", "point") if point else ("soft-half-space", "rigid")
    builder = DiagramBuilder()
    plant, scene_graph = AddMultibodyPlantSceneGraph(builder, step)
    if approximation:
        plant.set_discrete_contact_approximation(
            getattr(DiscreteContactApproximation, approximation))
    if stiction_tolerance:
        plant.set_stiction_tolerance(stiction_tolerance)
    plant.set_contact_model(ContactModel.kPoint if point else ContactModel.kHydroelastic)
    ix, iy, iz = (i / scene.mass for i in scene.inertia)
    body = plant.AddRigidBody("body", SpatialInertia(
        scene.mass, [0, 0, 0], UnitInertia(ix, iy, iz)))
    floor = plant.RegisterCollisionGeometry(
        plant.world_body(), HalfSpace.MakePose([0, 0, 1], [0, 0, 0]), HalfSpace(), "floor",
        _properties(scene, floor_kind, modulus))
    plant.RegisterCollisionGeometry(
        body, RigidTransform(), _shape(scene, setting.endswith("fine")), "body", _properties(scene, body_kind, modulus))
    jaw = None
    if scene.squeeze:
        jaw = plant.AddRigidBody("jaw", SpatialInertia.SolidBoxWithMass(
            JAW_MASS, *(2 * s for s in JAW_HALF)))
        joint = plant.AddJoint(PrismaticJoint(
            "slide", plant.world_frame(), jaw.body_frame(), [0, 0, 1]))
        # touching the body; 2 um in, as for the floor
        joint.set_default_translation(2 * scene.half_height + JAW_HALF[2] - 2e-6)
        top = plant.RegisterCollisionGeometry(
            jaw, RigidTransform(), Box(*(2 * s for s in JAW_HALF)), "jaw",
            _properties(scene, "point" if point else "soft-jaw", modulus))
        # the two jaws never touch; Drake rejects a soft box near a soft half space
        scene_graph.collision_filter_manager().Apply(CollisionFilterDeclaration().ExcludeBetween(
            GeometrySet([floor]), GeometrySet([top])))
    plant.mutable_gravity_field().set_gravity_vector([0, 0, -scene.gravity])
    plant.Finalize()
    diagram = builder.Build()

    # 1 um into the floor: Drake 1.60's hydroelastic half space cut aborts on a face
    # that lies exactly on it.
    simulator = Simulator(diagram)
    context = plant.GetMyMutableContextFromRoot(simulator.get_mutable_context())
    plant.SetFreeBodyPose(context, body, RigidTransform([0, 0, scene.half_height - 1e-6]))
    plant.SetFreeBodySpatialVelocity(
        context, body, SpatialVelocity([0, 0, 0], list(scene.velocity)))
    load = ExternallyAppliedSpatialForce()
    load.body_index = body.index()
    load.p_BoBq_B = [0, 0, 0]   # not zero by default
    port = plant.get_applied_spatial_force_input_port()

    def apply(time):
        force, torque = scene.load_at(time)
        load.F_Bq_W = SpatialForce(torque, force)
        loads = [load]
        if jaw:
            press = ExternallyAppliedSpatialForce()
            press.body_index = jaw.index()
            press.p_BoBq_B = [0, 0, 0]
            press.F_Bq_W = SpatialForce([0, 0, 0], [0, 0, -scene.squeeze_at(time)])
            loads.append(press)
        port.FixValue(context, Value(loads))
    apply(0.0)
    simulator.Initialize()

    n = round(scene.duration / step)
    t, v, w, tilt = np.empty(n), np.empty((n, 3)), np.empty((n, 3)), np.empty(n)
    for i in range(n):
        apply((i + 1) * step)
        simulator.AdvanceTo((i + 1) * step)
        if watch:
            watch((i + 1) * step, plant, context)
        velocity = plant.EvalBodySpatialVelocityInWorld(context, body)
        rotation = plant.EvalBodyPoseInWorld(context, body).rotation().matrix()
        t[i], v[i], w[i] = (i + 1) * step, velocity.translational(), velocity.rotational()
        tilt[i] = np.arccos(np.clip(rotation[2, 2], -1, 1))
    return Run(t, v, w, tilt)
