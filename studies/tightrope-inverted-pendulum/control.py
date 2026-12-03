"""Tracking in material arc coordinates with optional active anchors and wave feedback."""
import numpy as np

from model import ARM, BOB

FORCE_LIMIT = 4.0
TORQUE_LIMIT = 2.0


def anchors(t, policy):
    if policy == "fixed":
        return 0., 0., 0.
    # A small outward motion from two opposed electrically driven lead screws.
    w = 1.15
    return .022*(1-np.cos(w*t)), .022*w*np.sin(w*t), .022*w*w*np.cos(w*t)


def servo(t, q, v, model, policy):
    phase = np.clip(t/5.5, 0., 1.)
    target = 1.15+2.75*phase**3*(10-15*phase+6*phase**2)
    speed = (2.75/5.5)*30*phase**2*(1-phase)**2
    phi, rate = q[-2:], v[-2:]
    cart = 11*(target-q[-3])+4.5*(speed-v[-3])
    if policy == "wave aware":
        nodes, velocity, _ = model.nodes(q, v, anchors(t, policy))
        index = int(np.clip(q[-3]/model.h, 1, model.elements-1))
        slope = (nodes[index+1]-nodes[index-1])/(2*model.h)
        cart += .82*9.81*slope[2] - 1.25*velocity[index, 0]
    angular = -(7.5+9.81*BOB*ARM)*phi-.94*rate
    return np.r_[np.clip(cart, -FORCE_LIMIT, FORCE_LIMIT),
                 np.clip(angular, -TORQUE_LIMIT, TORQUE_LIMIT)]
