# -*- coding: utf-8 -*-
# -*- coding: utf-8 -*-
"""Basic scene using Cosserat in SofaPython3.

Based on the work done with SofaPython. See POEMapping.py
"""

__authors__ = "younesssss"
__contact__ = "adagolodjo@protonmail.com, yinoussa.adagolodjo@inria.fr"
__version__ = "1.0.0"
__copyright__ = "(c) 2021,Inria"
__date__ = "March 16 2021"

import math


def createFemCube(parentNode):
    FemNode = parentNode.addChild("FemNode")
    FemNode.addObject('VisualStyle', displayFlags='showBehaviorModels hideCollisionModels hideBoundingCollisionModels '
                                                  'showForceFields hideInteractionForceFields showWireframe')
    gelVolume = FemNode.addChild("gelVolume")
    gelVolume.addObject("RegularGridTopology", name="HexaTop", n="6 6 6", min="40 -16 -10", max="100 20 10")
    gelVolume.addObject("TetrahedronSetTopologyContainer", name="Container", position="@HexaTop.position")
    gelVolume.addObject("TetrahedronSetTopologyModifier", name="Modifier")
    gelVolume.addObject("Hexa2TetraTopologicalMapping", input="@HexaTop", output="@Container", swapping="false")

    GelSurface = FemNode.addChild("GelSurface")
    GelSurface.addObject("TriangleSetTopologyContainer", name="Container", position="@../GelVolume/HexaTop.position")

    gelNode = FemNode.addChild("gelNode")
    gelNode.addObject("EulerImplicitSolver", rayleighMass="0.1", rayleighStiffness="0.1")
    gelNode.addObject('SparseLDLSolver', name='preconditioner', template="CompressedRowSparseMatrixMat3x3d")
    gelNode.addObject('TetrahedronSetTopologyContainer', src="@../gelVolume/Container", name='container')
    gelNode.addObject('MechanicalObject', name='tetras', template='Vec3d')
    gelNode.addObject('TetrahedronFEMForceField', template='Vec3d', name='FEM', method='large',
                      poissonRatio='0.45', youngModulus='100')
    gelNode.addObject('BoxROI', name='ROI1', box='40 -17 -10 100 -14 10', drawBoxes='true')
    gelNode.addObject('RestShapeSpringsForceField', points='@ROI1.indices', stiffness='1e12')

    surfaceNode = gelNode.addChild("surfaceNode")
    surfaceNode.addObject('TriangleSetTopologyContainer', name="surfContainer", src="@../../GelSurface/Container")
    surfaceNode.addObject('MechanicalObject', name='msSurface')
    surfaceNode.addObject('TriangleCollisionModel', name='surface')
    surfaceNode.addObject('LineCollisionModel', name='line')
    surfaceNode.addObject('BarycentricMapping')

    gelNode.addObject('LinearSolverConstraintCorrection')

    return FemNode


def layerBoundary(geometry):
    """Scene x of the boundary between the two gel layers, or None for one uniform gel.

    The upper layer runs from the top surface (x = minVol[0]) down to geometry.hardDepth, the
    lower one from there to the bottom; geometry.hardOnTop says which of them is the hard one.
    Elements count as in the lower layer when all their nodes are (see lowerLayerBox), so the
    boundary is the first node plane at or below hardDepth. Shaft friction (shaftFriction.py)
    uses this too, to tell which part of the needle is in which layer.
    """
    hardModulus = getattr(geometry, 'hardYoungModulus', geometry.youngModulus)
    depth = getattr(geometry, 'hardDepth', 0.0)
    lo = float(geometry.minVol.split()[0])
    hi = float(geometry.maxVol.split()[0])
    if hardModulus == geometry.youngModulus or not 0.0 < depth < hi - lo:
        return None
    nx = int(geometry.mesh.split()[0])
    dx = (hi - lo) / (nx - 1)
    planes = depth / dx
    first = round(planes) if abs(planes - round(planes)) < 1e-6 else math.ceil(planes)
    if first >= nx - 1:
        return None
    return lo + first * dx


def lowerLayerBox(geometry):
    """BoxROI box of the lower gel layer (scene coordinates, as a string), or None for one gel.

    From layerBoundary down to the bottom, a little wider than the gel. With BoxROI strict, the
    elements in it are those with all their nodes at or below the boundary.
    """
    top = layerBoundary(geometry)
    if top is None:
        return None
    lo = [float(v) for v in geometry.minVol.split()]
    hi = [float(v) for v in geometry.maxVol.split()]
    dx = (hi[0] - lo[0]) / (int(geometry.mesh.split()[0]) - 1)
    depth = geometry.hardDepth
    if abs(top - (lo[0] + depth)) > 1e-6 * dx:
        print(f'[gel] no node plane {depth} cm deep (cells {dx:.3g} cm deep): the layers '
              f'meet at {top - lo[0]:.3g} cm')
    margin = 1e-3 * dx
    box = [top - margin, lo[1] - 1.0, lo[2] - 1.0, hi[0] + 1.0, hi[1] + 1.0, hi[2] + 1.0]
    return ' '.join(f'{v:.9g}' for v in box)


def sideBoxes(geometry):
    """BoxROI boxes of the gel's four side faces (scene coordinates, as a string).

    One box per face, from above the top surface to below the bottom, reaching half a cell
    into the gel so that each takes that face's node plane only. Empty unless
    geometry.holdSides.
    """
    if not getattr(geometry, 'holdSides', False):
        return ''
    lo = [float(v) for v in geometry.minVol.split()]
    hi = [float(v) for v in geometry.maxVol.split()]
    n = [int(v) for v in geometry.mesh.split()]
    boxes = []
    for axis in (1, 2):  # the y and the z faces
        half = 0.5 * (hi[axis] - lo[axis]) / (n[axis] - 1)
        for face, inner in ((lo[axis], lo[axis] + half), (hi[axis], hi[axis] - half)):
            low = [lo[0] - 1.0, lo[1] - 1.0, lo[2] - 1.0]
            high = [hi[0] + 1.0, hi[1] + 1.0, hi[2] + 1.0]
            if face == lo[axis]:
                high[axis] = inner
            else:
                low[axis] = inner
            boxes.append(low + high)
    return '  '.join(' '.join(f'{v:.9g}' for v in box) for box in boxes)


def createFemCubeWithParams(parentNode, geometry):
    FemNode = parentNode.addChild("FemNode")

    gelVolume = FemNode.addChild("gelVolume")
    gelVolume.addObject("RegularGridTopology", name="HexaTop", n=geometry.mesh, min=geometry.minVol,
                        max=geometry.maxVol)
    cont = gelVolume.addObject("TetrahedronSetTopologyContainer", name="TetraContainer", position="@HexaTop.position")
    gelVolume.addObject("TetrahedronSetTopologyModifier", name="Modifier")
    gelVolume.addObject("Hexa2TetraTopologicalMapping", input="@HexaTop", output="@TetraContainer", swapping="false")

    GelSurface = FemNode.addChild("GelSurface")
    GelSurface.addObject("TriangleSetTopologyContainer", name="triangleContainer",
                         position="@../gelVolume/HexaTop.position")
    GelSurface.addObject("TriangleSetTopologyModifier", name="Modifier")
    GelSurface.addObject("Tetra2TriangleTopologicalMapping", input="@../gelVolume/TetraContainer",
                         output="@triangleContainer", flipNormals="false")

    gelNode = FemNode.addChild("gelNode")
    gelNode.addObject("EulerImplicitSolver", rayleighMass=geometry.rayleigh, rayleighStiffness=geometry.rayleigh)
    gelNode.addObject('SparseLDLSolver', name='precond', template="CompressedRowSparseMatrixMat3x3d")
    gelNode.addObject('TetrahedronSetTopologyContainer', src="@../gelVolume/TetraContainer", name='container')
    gelNode.addObject('MechanicalObject', name='tetras', template='Vec3d')
    lowerBox = lowerLayerBox(geometry)
    # The upper and the lower layer's modulus and colour: soft on top unless hardOnTop
    soft = (geometry.youngModulus, getattr(geometry, 'softColor', "0.0 0.1 0.9 0.40"))
    hard = (getattr(geometry, 'hardYoungModulus', geometry.youngModulus),
            getattr(geometry, 'hardColor', "0.85 0.25 0.2 0.55"))
    upper, lower = (hard, soft) if getattr(geometry, 'hardOnTop', False) else (soft, hard)
    youngModulus = geometry.youngModulus
    if lowerBox is not None:
        # One modulus per tetrahedron: the lower layer's inside the lower layer (at rest), the
        # upper one's elsewhere. Before the FEM, so the moduli are there for its init.
        gelNode.addObject('BoxROI', name='lowerLayer', box=lowerBox, strict=True, doUpdate=False,
                          computeEdges=False, computeTriangles=False, computeQuads=False,
                          computeHexahedra=False)
        gelNode.addObject('IndexValueMapper', name='youngModuli',
                          indices='@lowerLayer.tetrahedronIndices', value=lower[0],
                          defaultValue=upper[0], inputValues=[float(upper[0])])
        youngModulus = '@youngModuli.outputValues'
    gelNode.addObject('TetrahedronFEMForceField', template='Vec3d', name='FEM', method='large',
                      poissonRatio=geometry.poissonRatio, youngModulus=youngModulus)
    # Held: the bottom face (geometry.box), and the side faces with geometry.holdSides
    held = ' '.join(b for b in (geometry.box, sideBoxes(geometry)) if b)
    gelNode.addObject('BoxROI', name='ROI1', box=held, drawBoxes='true')
    gelNode.addObject('RestShapeSpringsForceField', points='@ROI1.indices', stiffness='1e12')

    surfaceNode = gelNode.addChild("surfaceNode")
    surfaceNode.addObject('TriangleSetTopologyContainer', name="surfContainer",
                          src="@../../GelSurface/triangleContainer")
    surfaceNode.addObject('MechanicalObject', name='msSurface')
    surfaceNode.addObject('TriangleCollisionModel', name='surface')
    surfaceNode.addObject('LineCollisionModel', name='line')
    surfaceNode.addObject('BarycentricMapping')
    if lowerBox is None:
        visu = surfaceNode.addChild("visu")
        visu.addObject("OglModel", name="Visual", src="@../surfContainer", color=soft[1])
        visu.addObject("BarycentricMapping", input="@..", output="@Visual")
    else:
        # The outer surface in two colours, each layer's triangles in its material's colour
        surfaceNode.addObject('BoxROI', name='lowerSurface', box=lowerBox, strict=True,
                              doUpdate=False, computeEdges=False, computeQuads=False,
                              computeTetrahedra=False, computeHexahedra=False)
        for name, triangles, color in (("visu", "trianglesOutROI", upper[1]),
                                       ("visuLower", "trianglesInROI", lower[1])):
            visu = surfaceNode.addChild(name)
            visu.addObject("OglModel", name="Visual", position="@../surfContainer.position",
                           triangles="@../lowerSurface." + triangles, color=color)
            visu.addObject("BarycentricMapping", input="@..", output="@Visual")

    gelNode.addObject('LinearSolverConstraintCorrection')

    return FemNode
