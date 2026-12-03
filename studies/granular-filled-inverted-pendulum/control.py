"""Lumped inertia reference tracking with a load-disturbance observer."""
import numpy as np

from model import SHELL_CENTER, SHELL_INERTIA, SHELL_MASS

TORQUE_LIMIT = 7.5


def reference(t, horizon, shaped):
    phase = np.clip((t-.42)/horizon, 0., 1.)
    ramp = phase**3*(10-15*phase+6*phase**2)
    speed = 30*phase**2*(1-phase)**2/horizon
    acceleration = 60*phase*(1-phase)*(1-2*phase)/horizon**2
    # Optional mid-stroke reversal of shell acceleration agitates the bed.
    amplitude = .12 if shaped else 0.
    wave = 4*np.pi*phase
    envelope = ramp*(1-ramp)
    envelope_rate = speed*(1-2*ramp)
    envelope_accel = acceleration*(1-2*ramp)-2*speed**2
    w = 4*np.pi/horizon
    sine, cosine = np.sin(wave), np.cos(wave)
    return (np.pi*(1-ramp)+amplitude*sine*envelope,
            -np.pi*speed+amplitude*(w*cosine*envelope+sine*envelope_rate),
            -np.pi*acceleration+amplitude*(-w*w*sine*envelope+2*w*cosine*envelope_rate
                                           +sine*envelope_accel))


def servo(t, s, payload, horizon, shaped):
    angle, rate = s[:2]
    position, speed, accel = reference(t, horizon, shaped)
    first = SHELL_MASS*SHELL_CENTER+.50*payload
    inertia = SHELL_INERTIA+.30*payload
    torque = inertia*accel - 9.81*first*np.sin(angle) + 8.2*(position-angle) + 2.9*(speed-rate)
    return float(np.clip(torque, -TORQUE_LIMIT, TORQUE_LIMIT))
