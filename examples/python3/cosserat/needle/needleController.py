__authors__ = "younesssss"
__contact__ = "adagolodjo@protonmail.com, yinoussa.adagolodjo@inria.fr"
__version__ = "1.0.0"
__copyright__ = "(c) 2021,Inria"
__date__ = "March 8 2021"

import Sofa

import numpy as np
from Sofa import Cosserat
import Sofa
from cosserat.needle.params import ConstraintsParams


class Animation(Sofa.Core.Controller):
    def __init__(self, *args, **kwargs):
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.rigidBaseMO = args[0].rigidBaseNode.RigidBaseMO
        self.rateAngularDeformMO = args[
            0
        ].cosseratCoordinateNode.cosseratCoordinateMO  # unused

        self.needleSlidingState = args[0].cosseratFrame.slidingPoint.slidingPointMO
        self.needleCollisionModel = args[0].cosseratFrame.needleCollision

        self.contactListener = args[1]
        self.generic = args[2]
        self.entryPoint = []
        # Puncture of the gel surface when the needle-gel contacts together push
        # surfacePuncture, in scene units (0.01 N): 300 is 3 N. The solver's forces are
        # force * dt, so the threshold below is that times dt.
        self.surfacePuncture = float(kwargs.get('surfacePuncture', 300.0))
        # Puncture at the layer boundary: once the tip reaches scene x = boundary, a gel point
        # added at the tip holds it (its friction limit is lowerPuncture, see boundaryHold and
        # shaftFriction.py) until the tip pushes that hard and slips past it. None or
        # lowerPuncture 0: no puncture there.
        boundary = kwargs.get('boundary')
        self.boundary = None if boundary is None else float(boundary)
        self.lowerPuncture = float(kwargs.get('lowerPuncture', 0.0))
        self.holdIndex = None  # the gel point holding the tip at the boundary, if any
        self.holdBehind = 0.0  # how far it was behind the tip when added, cm
        self.lowerPunctured = False
        self.slip = 0.02  # cm the tip moves past the holding point: punctured
        # Constraint lines per contact: FrictionContactConstraint with mu > 0 (as in
        # NeedleInsertion.py) gives the normal, then two tangential lines; 1 without friction
        self.linesPerContact = 3

        self.constraintPointsNode = args[3]
        self.pointManager = self.constraintPointsNode.pointsManager

        self.constraintPts = self.constraintPointsNode.constraintPointsMo
        self.constraintPtsContainer = self.constraintPointsNode.constraintPtsContainer
        self.constraintPtsModifier = self.constraintPointsNode.constraintPtsModifier
        self.inside = False
        self.addNewPoint = False
        self.rootNode = args[4]

        self.rate = 0.2
        self.angularRate = 0.02
        self.tipForce = [0.0, 0.0, 0]
        # Scene x of the needle tip when each constraint point was added, deepest last. Points
        # are added and removed by comparing the tip with these, not with the points
        # themselves: the points belong to the gel and move when it deforms (e.g. when the
        # needle is moved sideways), which used to add points in deformed gel mid-sweep.
        self.pointDepths = []
        return

    def threshold(self):
        """Surface puncture threshold in the solver's units, force * dt in 0.01 N."""
        return self.surfacePuncture * self.rootNode.dt.value

    def tipX(self):
        """Scene x of the needle tip: how far it has gone along the insertion axis."""
        return float(self.needleSlidingState.position.array()[-1][0])

    def behindTip(self, index):
        """How far gel point index is behind the needle tip, along the needle, in cm."""
        needle = np.asarray(self.needleSlidingState.position.array(), dtype=float)
        axis = needle[-1] - needle[0]
        axis = axis / max(np.linalg.norm(axis), 1e-9)
        point = np.asarray(self.constraintPts.position.array()[index], dtype=float)
        return float((needle[-1] - point) @ axis)

    def boundaryHold(self):
        """(gel point index, friction limit in scene units) holding the tip at the layer
        boundary until it punctures the lower layer, or None. For shaftFriction.py."""
        if self.holdIndex is None or self.lowerPunctured:
            return None
        return self.holdIndex, self.lowerPuncture

    def checkBoundary(self, tip):
        """Hold the tip where it reaches the layer boundary; puncture once it slips past.

        Returns True when it added the holding point (the caller then adds no other this step).
        """
        if self.boundary is None or self.lowerPuncture <= 0.0:
            return False
        if self.holdIndex is not None and self.holdIndex >= len(self.pointDepths):
            self.holdIndex = None  # removed on the way out
        if self.holdIndex is None:
            if not self.lowerPunctured and tip >= self.boundary:
                self.pointManager.addNewPointToState()
                self.pointDepths.append(tip)
                self.holdIndex = len(self.pointDepths) - 1
                # Added at the tip, so about 0; measured, so that only slipping counts
                added = self.holdIndex < len(self.constraintPts.position.array())
                self.holdBehind = self.behindTip(self.holdIndex) if added else 0.0
                print(f"[needle] at the layer boundary, x = {tip:.2f}: held until "
                      f"{0.01 * self.lowerPuncture:.2g} N", flush=True)
                return True
        elif (not self.lowerPunctured
              and self.behindTip(self.holdIndex) - self.holdBehind > self.slip):
            self.lowerPunctured = True
            print(f"[needle] punctured the lower layer at x = {tip:.2f}", flush=True)
        return False

    def contactNormals(self):
        """Normal force of each needle-gel contact, in the solver's units (force * dt).

        Outside the gel the contacts are the only constraints, so their lines are all of
        constraintForces, linesPerContact per contact, the normal first.
        """
        forces = np.asarray(self.generic.constraintForces.value, dtype=float)
        return forces[::self.linesPerContact]

    def leaveGel(self):
        self.inside = False
        self.needleCollisionModel.findData("activated").value = True
        self.generic.computeConstraintForces.value = True
        self.tipForce = [0.0, 0.0, 0]
        self.pointDepths = []
        self.holdIndex = None
        self.lowerPunctured = False

    def onAnimateEndEvent(self, event):
        if self.contactListener.getContactPoints() and not self.inside:
            # @Info: check if the contact force is large enough to go through the tissue. All
            # contacts together: the tip often touches more than one triangle (e.g. on the edge
            # between two), and the first contact alone then reaches the threshold only once
            # the needle pushes several times as hard.
            normals = self.contactNormals()
            if normals.sum() > self.threshold():
                # 1. @Info: Save the entryPoint and contact force
                vec = self.contactListener.getContactPoints()[0][1]
                self.entryPoint = [vec[0], vec[1], vec[2]]
                self.tipForce = [
                    self.generic.constraintForces[0],
                    self.generic.constraintForces[1],
                    self.generic.constraintForces[2],
                ]

                # 2. @Info: deactivate the contact constraint
                self.needleCollisionModel.findData("activated").value = 0

                # @Info 3. Add entryPoint point as the first constraint point in FEM
                self.pointManager.addNewPointToState()
                self.inside = True
                self.pointDepths = [self.tipX()]
                force = 0.01 * normals.sum() / self.rootNode.dt.value  # N
                print(f"[needle] punctured at x = {self.pointDepths[0]:.2f}, {force:.2f} N on "
                      f"{np.count_nonzero(normals > 0)} contact(s)", flush=True)

            elif self.tipForce[0] > self.threshold():
                pass
                print(
                    "Please activate computeConstraintForces data field inside the GenericConstraint component"
                )

        else:
            if self.inside:
                # @info 1. check if the tip went far enough along the needle axis to add or
                # remove a constraint point
                points = self.constraintPts.position.array()
                if len(points) != len(self.pointDepths):
                    # Points added or removed elsewhere (M/D keys here, S/L in PointsManager)
                    self.pointDepths = [float(p[0]) for p in points]
                if not self.pointDepths:
                    self.leaveGel()
                    return
                tip, last = self.tipX(), self.pointDepths[-1]
                step = ConstraintsParams.constraintDistance
                if self.checkBoundary(tip):
                    return

                # Add constraint point when going forwards
                if tip - last > step:
                    self.pointManager.addNewPointToState()
                    self.pointDepths.append(tip)
                    print(f"[needle] gel point {len(self.pointDepths)} added at x = {tip:.2f}",
                          flush=True)

                # Only the entry point left: out of the gel once the tip is back above it
                elif len(self.pointDepths) == 1:
                    if tip < points[0][0]:
                        self.pointManager.removeLastPointfromState()
                        self.leaveGel()
                        print("[needle] out of the gel", flush=True)

                # Remove previous constraint point when going backwards
                elif last - tip > step:
                    self.pointManager.removeLastPointfromState()
                    self.pointDepths.pop()
                    print(f"[needle] gel point {len(self.pointDepths) + 1} removed at x = {tip:.2f}",
                          flush=True)

    def onKeypressedEvent(self, event):
        key = event["key"]
        if key == "M":
            self.pointManager.addNewPointToState()
        if key == "D":
            self.pointManager.removeLastPointfromState()
        if key == "B":
            self.rootNode.findData("animate").value = 1

        if ord(key) == 18:  # left
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][0] -= self.rate
        elif ord(key) == 20:  # right
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][0] += self.rate

        elif ord(key) == 21:  # down
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][1] -= self.rate

        elif ord(key) == 19:  # up
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][1] += self.rate

        if key == "I":  #
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][2] -= self.rate
        elif key == "K":  #
            with self.rigidBaseMO.rest_position.writeable() as posA:
                posA[0][2] += self.rate

    # def onAnimateBeginEvent(self, event):
    #     if self.inside & self.addNewPoint:
    #         print("Inside the volume")
    #         self.addConstraintPointToFem(self.entryPoint)
    #
    #         # 4. todo: add new constraint points inside the volume if needed.
    #         # todo: This depends on the choice of the algorithm
    #         #  expl1: one can compare tip position related to the last constraint position inside the volume and
    #         #  when this > than the constraintDistance we add new constraint point
    #         # self.addPointToFem()
    #         # expl2: one can compare the tip position related to the entry point and when
    #         # this > than the constraintDistance
    #
    #