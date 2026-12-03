"""Eulerian stock slices with material azimuths and a swept turning insert."""

from dataclasses import dataclass

import numpy as np
from numba import njit

from geometry import DENSITY, LENGTH, RADIUS, shapes

TAU = 2.*np.pi
CUT_COEFFICIENT = 390_000.
EDGE_COEFFICIENT = 105.
STOCK_MODULUS = 19e6


@dataclass
class Grid:
    nx: int = 113
    na: int = 40

    def __post_init__(self):
        self.dx = LENGTH / self.nx
        self.da = TAU / self.na
        self.x = (np.arange(self.nx) + .5)*self.dx - LENGTH/2
        self.angles = (np.arange(self.na) + .5)*self.da
        lo, hi = self.angles - self.da/2, self.angles + self.da/2
        self.integrals = np.stack([
            hi-lo, np.sin(hi)-np.sin(lo), np.cos(lo)-np.cos(hi),
            (hi-lo)/2 + (np.sin(2*hi)-np.sin(2*lo))/4,
            (np.cos(2*lo)-np.cos(2*hi))/4,
            (hi-lo)/2 - (np.sin(2*hi)-np.sin(2*lo))/4,
        ], axis=1)
        # Three-point Gauss quadrature integrates the smooth axial basis within each slice.
        self.axial = np.empty((self.nx, 4, 4))
        for i, center in enumerate(self.x):
            gram = np.zeros((4, 4))
            for s, weight in zip((-np.sqrt(.6), 0., np.sqrt(.6)), (5/18, 4/9, 5/18)):
                x = center + s*self.dx/2
                basis = np.r_[1., x, shapes(x)]
                gram += weight*np.outer(basis, basis)
            self.axial[i] = gram

    def blank(self):
        waviness = .00058*np.cos(3*self.angles + .4) + .00029*np.sin(self.angles)
        return RADIUS + waviness[None, :] + .00031*np.cos(17*self.x[:, None] + self.angles)

    def properties(self, radii, modulus=STOCK_MODULUS, density=DENSITY):
        return stock_properties(radii, self.integrals, self.axial, self.dx, modulus, density)


@njit(cache=True)
def stock_properties(radii, angular, axial, dx, modulus, density):
    gram = np.zeros((6, 6))
    bending = np.zeros((4, 4))
    for i in range(radii.shape[0]):
        area, y, z, yy, yz, zz = 0., 0., 0., 0., 0., 0.
        for j in range(radii.shape[1]):
            r = radii[i, j]
            r2, r3, r4 = r*r/2, r*r*r/3, r*r*r*r/4
            area += r2*angular[j, 0]
            y += r3*angular[j, 1]
            z += r3*angular[j, 2]
            yy += r4*angular[j, 3]
            yz += r4*angular[j, 4]
            zz += r4*angular[j, 5]
        for a in range(4):
            for b in range(4):
                gram[a, b] += area*axial[i, a, b]
            gram[a, 4] += y*axial[i, 0, a]
            gram[a, 5] += z*axial[i, 0, a]
        gram[4, 4] += yy
        gram[4, 5] += yz
        gram[5, 5] += zz
        # Circumferentially averaged bending: stock sections spin inside the bending frame.
        inertia = .5*(yy + zz - (y*y+z*z)/area)
        for a in range(2):
            for b in range(2):
                factor = ((a+1)*(b+1)*(np.pi/LENGTH)**2)**2
                entry = modulus*inertia*axial[i, 2+a, 2+b]*dx*factor
                bending[2*a, 2*b] += entry
                bending[2*a+1, 2*b+1] += entry
    gram[4, :4] = gram[:4, 4]
    gram[5, :4] = gram[:4, 5]
    gram[5, 4] = gram[4, 5]
    return gram*(dx*density), bending


@njit(cache=True)
def surface(radii, x, phase, dx, da):
    axial = (x+LENGTH/2)/dx - .5
    i = min(radii.shape[0]-1, max(0, round(axial)))
    angular = phase/da - .5
    j = int(np.floor(angular))
    f = angular-j
    return (1.-f)*radii[i, j % radii.shape[1]] + f*radii[i, (j+1) % radii.shape[1]]


@njit(cache=True)
def swept_edge(radii, xgrid, dx, da, old, new, noses):
    """Update sectors crossed by the time-interpolated edge, including reverse rotation."""
    volume = np.zeros(len(new))
    for tool in range(len(new)):
        x0, phase0, radial0, enabled0 = old[tool]
        x1, phase1, radial1, enabled1 = new[tool]
        if enabled0 < .5 or enabled1 < .5:
            continue
        dphase = (phase1-phase0+np.pi) % TAU-np.pi
        phase1 = phase0+dphase
        if abs(dphase) < 1e-12:
            continue
        low, high = min(phase0, phase1), max(phase0, phase1)
        first = int(np.ceil(low/da - .5))
        last = int(np.floor(high/da - .5))
        nose = noses[tool]
        for j in range(first, last+1):
            theta = (j+.5)*da
            a = (theta-phase0)/dphase
            x = x0 + a*(x1-x0)
            radius = radial0 + a*(radial1-radial0)
            # The insert overhang is a locally parabolic cutting edge with finite width.
            width = min(.023, np.sqrt(max(0., 2*nose*(RADIUS+.0014-radius))))
            start = max(0, int(np.ceil((x-width+LENGTH/2)/dx - .5)))
            stop = min(len(xgrid), int(np.floor((x+width+LENGTH/2)/dx - .5))+1)
            column = j % radii.shape[1]
            for k in range(start, stop):
                if abs(xgrid[k]) >= .282:
                    continue
                edge = radius + (xgrid[k]-x)**2/(2*nose)
                previous = radii[k, column]
                if .024 <= edge < previous:
                    volume[tool] += .5*(previous**2-edge**2)*dx*da
                    radii[k, column] = edge
    return volume


@njit(cache=True)
def cutting_force(depth, axial_speed, spin, normal_speed, gain, finish):
    """Specific cutting pressure times uncut chip area, plus an edge-force term."""
    chip_feed = min(.012, max(.0014, abs(axial_speed)*TAU/max(12., abs(spin))))
    chip = min(.043, max(0., depth))
    tangential = gain*(CUT_COEFFICIENT*(.82 if finish else 1.)*chip_feed + EDGE_COEFFICIENT)*chip
    radial = .47*tangential + min(20., max(0., -195.*normal_speed))*min(1., chip/.0015)
    axial = .24*tangential*np.tanh(axial_speed/.008)
    return radial, axial, tangential
