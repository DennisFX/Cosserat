from dataclasses import dataclass
import string

# Units are cm, kg, s


@dataclass
class GeometryParams:
    radius: float = 0.1
    nbSections: int = 16
    nbFrames: int = 15
    totalLength: float = 15.0


@dataclass
class PhysicsParams:
    youngModulus: float = 1.20e9
    poissonRatio: float = 0.4
    mass: float = 0.005  # kg; light so SOFA's needle inertia doesn't add to the wrench Gazebo gets
    rayleighStiffness: float = 0.1


@dataclass
class FemParams:
    # Two layers, meeting hardDepth below the top surface (x = minVol[0]): a soft one on top
    # (subcutaneous tissue) and a hard one down to the bottom, or the other way round with
    # hardOnTop. NEEDLE_LAYERS=hard-on-top or soft-on-top in the environment sets hardOnTop
    # without editing this (see NeedleInsertion.py). Moduli in scene units, 100 Pa: 100 is
    # 10 kPa. hardYoungModulus = youngModulus gives one uniform gel.
    youngModulus: float = 100  # soft layer
    hardYoungModulus: float = 1000  # hard layer, 10 times stiffer
    hardDepth: float = 2.4  # cm deep, where the layers meet: on a node plane, mid-insertion
    hardOnTop: bool = False  # True: the hard layer on top, the soft one below
    softColor: string = "0.0 0.1 0.9 0.40"  # blue, see-through: the soft layer, wherever it is
    hardColor: string = "0.85 0.25 0.2 0.55"  # red: the hard layer
    poissonRatio: float = 0.48
    mass: float = 0.3
    rayleigh: float = 0.1
    minVol: string = "16. -8. -5."
    maxVol: string = "40. 8. 5."
    mesh: string = "21 6 6"  # nodes along x (depth), y, z: 1.2 cm cells in depth, a plane at 2.4 cm
    box: string = "39 -10 -10 41 10 10"  # held: the bottom face, x = 40
    # False: the bottom only, and a sideways push bends the whole block. True: the four side
    # faces are held too (createFemRegularGrid.sideBoxes), as a gel in a container; at c = 0
    # the 15 mm sweep then went past SOFA's 50 N cutoff (the gel stiffer sideways than the
    # arm). NEEDLE_GEL_SIDES=held or free in the environment sets it (see NeedleInsertion.py).
    holdSides: bool = False


@dataclass
class ContactParams:
    contactDistance: float = 0.01
    alarmDistance: float = 0.1
    dataMu: string = "mu=0.1"
    angleCone: float = "0.01"
    coneFactor: float = "0"


def display():
    print(f"""
          # Geometry
          {string.ascii_uppercase[:4]}
          {string.ascii_uppercase[4:6]}
          {string.ascii_uppercase[6:8]}
          {string.ascii_uppercase[8:10]}
          """)


@dataclass
class NeedleParameters:
    # Geometry: GeometryParams = GeometryParams()
    # Physics: PhysicsParams = PhysicsParams()
    # Fem: FemParams = FemParams()
    # contact: ContactParams = ContactParams()
    pass


@dataclass
class ConstraintsParams:
    constraintDistance: float = 1.3  # distance between two constraint points
    entryForce: float = 0.3  # The required force to penetrate the volume
    # Friction along the shaft (see examples/needle/shaftFriction.py), in scene units, 0.01 N
    # per cm of shaft in the gel: frictionPerLength in the soft layer (20 is 0.2 N/cm),
    # hardFrictionPerLength in the hard layer (60 is 0.6 N/cm), wherever each layer is. At the
    # 5 cm insertion with the soft layer on top, 2.4 cm soft and 2.6 cm hard, that is about
    # 2 N. Placeholders, chosen to show the layer boundary; calibrate before quoting. A uniform
    # gel (FemParams.hardYoungModulus = youngModulus) has no hard layer, so frictionPerLength
    # throughout.
    # frictionCoefficient adds mu * |sideways force| at each gel point. All 0: no friction.
    frictionPerLength: float = 20.0
    hardFrictionPerLength: float = 60.0
    frictionCoefficient: float = 0.0
    # Puncture, per layer, in scene units (0.01 N): the needle punctures the gel surface when
    # its contacts push the top layer's punctureForce, and with layerPuncture the tip is held
    # at the layer boundary until it pushes the lower layer's (needleController.py). 70 is
    # 0.7 N, a 2 mm needle in PVA (Jiang et al., J Biomech 2014); the hard layer's 2 N is three
    # times that, as muscle against fat in the same paper. Placeholders.
    punctureForce: float = 70.0
    hardPunctureForce: float = 200.0
    layerPuncture: bool = True
    # Cutting at the tip, per layer, in scene units (0.01 N): added to the deepest gel point's
    # friction while the tip is at the front of the gel it has cut in this insertion
    # (shaftFriction.py). Placeholders, in the same 1 : 3 ratio as the friction; 0 turns it
    # off. The model before 2026-11-23: punctureForce = hardPunctureForce = 300, cutting 0,
    # layerPuncture False.
    cuttingForce: float = 20.0
    hardCuttingForce: float = 60.0
