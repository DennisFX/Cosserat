# -*- coding: utf-8 -*-
"""
Friction along the needle shaft (examples/python3/NeedleInsertion.py).

Once the needle is in the gel, CosseratNeedleSlidingConstraint holds each gel point (the
constraint points the needle controller adds every ConstraintsParams.constraintDistance) on
the needle axis. With its `friction` data set it also holds them along the axis, with
Coulomb stick-slip: a point moves with the shaft until that takes more than

    friction[i] + frictionCoefficient * |sideways force at point i|

and then slides, with that force opposing the slip. The needle feels the opposite force, so
it reaches the base wrench and Gazebo.

This controller sets friction[i] before every step from a friction per unit length of shaft
in the gel (scene units: 0.01 N per cm). The shaft in the gel, from the entry point to the
tip, is split between the points at the midpoints between them, and each point gets the
friction of its share. In total that is the friction per length times the inserted length,
so the friction grows smoothly with depth instead of in a step at every new point. Points
ahead of the tip get none: while retracting, the deepest point stays until the tip is
constraintDistance above it.

Two layers: shaft at or past scene x = boundary (where the gel's layers meet,
createFemRegularGrid.layerBoundary) gets lowerPerLength per cm, the rest perLength. A share
that straddles the boundary is split there, so the friction's slope with depth changes when
the tip crosses into the lower layer, not when the next point is added. The boundary is its
rest position: the gel near the needle moves a mm or two along it, which this ignores.

Depth is measured along the straight line from the needle base to its tip, which is exact
for the rigid needle and close for the flexible one.

Add it after the CosseratNeedleSlidingConstraint:

    from shaftFriction import ShaftFriction
    rootNode.addObject(ShaftFriction(
        name="shaftFriction", constraint=distanceStatsNode.computeDistanceComponent,
        needlePoints=slidingPoint.slidingPointMO,
        gelPoints=constraintPointNode.constraintPointsMo,
        perLength=upper, lowerPerLength=lower, boundary=layerBoundary(FemParams)))

with upper and lower the friction per cm of the layer on top and of the one below (see
NeedleInsertion.layerFriction). lowerPerLength defaults to perLength, and boundary to None
(one gel, perLength throughout). perLength and lowerPerLength both 0 leave `friction` alone
(empty: no friction, unless frictionCoefficient is set). The limits used in the last step are
in `limits` (scene units, one per gel point).

Two forces at the tip go on top of the shaft's (Duriez et al., MICCAI 2009):

- Cutting: cutting (lowerCutting in the lower layer, scene units, 0.01 N) is added to the
  deepest gel point's limit while the tip is at the cutting front: within band (cm) of the
  deepest it has reached in this insertion. So it resists the tip going into uncut gel, also
  while the needle stands still there (the sweep), and is gone once the tip has backed off
  more than band (the retraction). Switching it with the tip's speed instead made the force
  chatter when the insertion stopped: the arm, at c = 0, pushed the tip on into uncut gel,
  which switched it back on. The deepest point is up to constraintDistance behind the tip;
  along the needle that gives the base the same force. A point added since the last step is
  skipped for that step: it carries no force yet.
- Puncture at the layer boundary: hold, a callable returning (gel point index, limit) or
  None (needleController.Animation.boundaryHold), raises that point's limit to the puncture
  force until the tip has pushed through.
"""
import numpy as np
import Sofa


class ShaftFriction(Sofa.Core.Controller):

    def __init__(self, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.constraint = kwargs['constraint']
        self.needlePoints = kwargs['needlePoints']  # along the needle, base first, tip last
        self.gelPoints = kwargs['gelPoints']  # gel constraint points, entry point first
        self.perLength = float(kwargs.get('perLength', 0.0))
        self.lowerPerLength = float(kwargs.get('lowerPerLength', self.perLength))
        boundary = kwargs.get('boundary')
        self.boundary = None if boundary is None else float(boundary)
        self.cutting = float(kwargs.get('cutting', 0.0))
        self.lowerCutting = float(kwargs.get('lowerCutting', self.cutting))
        self.band = float(kwargs.get('band', 0.03))  # cm: 0.3 mm
        self.hold = kwargs.get('hold')
        self.limits = np.zeros(0)
        self.cutTo = None  # deepest scene x the tip has reached in this insertion
        self.count = 0  # gel points a step ago

    def onAnimateBeginEvent(self, event):
        if (self.perLength <= 0.0 and self.lowerPerLength <= 0.0 and self.cutting <= 0.0
                and self.lowerCutting <= 0.0 and self.hold is None):
            return
        upper, lower = self.shaftShares()
        self.limits = self.perLength * upper + self.lowerPerLength * lower
        if self.limits.size:
            self.addTipForces()
        else:
            self.cutTo = None  # out of the gel: the next insertion cuts afresh
        self.count = self.limits.size
        # [0.0] rather than [] outside the gel: one value for all of no points
        self.constraint.friction.value = self.limits.tolist() if self.limits.size else [0.0]

    def addTipForces(self):
        """Add cutting to the deepest gel point and the boundary puncture to its holding one."""
        needle = np.asarray(self.needlePoints.position.value, dtype=float).reshape(-1, 3)
        gel = np.asarray(self.gelPoints.position.value, dtype=float).reshape(-1, 3)
        tip = float(needle[-1][0])
        self.cutTo = tip if self.cutTo is None else max(self.cutTo, tip)
        atFront = tip >= self.cutTo - self.band
        cutting = self.lowerCutting if self.inLower(tip) else self.cutting
        if atFront and cutting > 0.0 and len(gel) == self.limits.size:
            axis = needle[-1] - needle[0]
            depth = (gel - needle[-1]) @ (axis / max(np.linalg.norm(axis), 1e-9))
            onShaft = np.flatnonzero(depth <= 0.0)
            # A point added since the last step carries no force yet: one more step on the one
            # before it, or the force dips for a step every time a point is added
            older = onShaft[onShaft < self.count]
            onShaft = older if older.size and self.count < len(gel) else onShaft
            if onShaft.size:
                self.limits[onShaft[np.argmax(depth[onShaft])]] += cutting
        held = self.hold() if self.hold is not None else None
        if held is not None and 0 <= held[0] < self.limits.size:
            self.limits[held[0]] = max(self.limits[held[0]], float(held[1]))

    def inLower(self, x):
        """Whether scene x is in the lower gel layer."""
        return self.boundary is not None and x >= self.boundary

    def shaftShares(self):
        """Length of shaft in the gel each gel point stands for, in cm: (upper, lower layer)."""
        gel = np.asarray(self.gelPoints.position.value, dtype=float).reshape(-1, 3)
        upper, lower = np.zeros(len(gel)), np.zeros(len(gel))
        needle = np.asarray(self.needlePoints.position.value, dtype=float).reshape(-1, 3)
        if len(gel) == 0 or len(needle) < 2:
            return upper, lower
        tip = needle[-1]
        axis = tip - needle[0]
        norm = np.linalg.norm(axis)
        if norm < 1e-9:
            return upper, lower
        axis = axis / norm
        depth = (gel - tip) @ axis  # along the needle, tip at 0, shaft below 0
        onShaft = np.flatnonzero(depth <= 0.0)
        if onShaft.size == 0:
            return upper, lower
        order = onShaft[np.argsort(depth[onShaft])]
        d = depth[order]
        edges = np.concatenate(([d[0]], 0.5 * (d[1:] + d[:-1]), [0.0]))
        length = np.diff(edges)
        # Scene x at both ends of each share; the layers are planes of constant x
        inLower = length * self.lowerFraction(tip[0] + edges[:-1] * axis[0],
                                              tip[0] + edges[1:] * axis[0])
        lower[order] = inLower
        upper[order] = length - inLower
        return upper, lower

    def lowerFraction(self, xa, xb):
        """Fraction of each straight piece of shaft, from scene x xa to xb, in the lower layer."""
        if self.boundary is None:
            return np.zeros_like(xa)
        deeper = np.maximum(xa, xb)
        span = np.abs(xb - xa)
        flat = span < 1e-12  # across the needle: all in one layer
        fraction = np.where(flat, (deeper >= self.boundary).astype(float),
                            (deeper - self.boundary) / np.where(flat, 1.0, span))
        return np.clip(fraction, 0.0, 1.0)
