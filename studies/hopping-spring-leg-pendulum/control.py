"""Apex feedback, stance work regulation and wheel-stabilized torso pitch."""
import numpy as np

from model import FLYWHEEL, MASS


def foot_offset(state, target_speed):
    proportional, correction = (.11, .025) if target_speed == 0. else (.095, .035)
    return np.clip(proportional*state[3]+correction*(state[3]-target_speed), -.23, .23)


def rebound(apex_height, target, nominal=24.):
    return np.clip(nominal + 76.*(target-apex_height), 0., 58.)


def wheel(state, momentum_gain):
    _, _, angle, _, _, angular, momentum = state[:7]
    command = np.clip(8.1*angle+1.5*angular+momentum_gain*momentum, -5., 5.)
    return float(np.clip(command, -95./max(abs(momentum/FLYWHEEL-angular), .05),
                         95./max(abs(momentum/FLYWHEEL-angular), .05)))
