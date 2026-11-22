"""gait_model.py - small kinematic stand-in for cmd_vel_fixed_heading.py + the Gazebo hexapod (tests / offline demo).

Mimics what matters for the controller: command timeout, vx/vy/wz limits with direction-preserving scaling, slew
limits, the 'body' / 'world' command frame, yaw hold, plus walking inefficiency, drift noise and command latency.
It is NOT a physics model of the legs."""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from .coords import wrap_pi, rot2


class GaitModel:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, frame='body', max_vx=0.15, max_vy=0.10, max_wz=0.8,
                 lin_acc=0.3, ang_acc=1.5, efficiency=0.92, drift=0.01, yaw_noise=0.01, latency=0.08, dt=0.01, seed=0):
        self.x, self.y, self.yaw, self.frame = x, y, yaw, frame
        self.yaw_ref = yaw                    # gait node: 'world' x axis = heading at start-up
        self.lim = (max_vx, max_vy, max_wz)
        self.acc = (lin_acc, ang_acc)
        self.eff, self.drift, self.yaw_noise, self.dt = efficiency, drift, yaw_noise, dt
        self.v = np.zeros(3)                   # body vx, vy, wz actually walked
        self.rng = np.random.default_rng(seed)
        self.buf = deque([(0.0, 0.0, 0.0)] * max(1, int(round(latency / dt))), maxlen=max(1, int(round(latency / dt))))
        self.cmd = (0.0, 0.0, 0.0)
        self.age = 0.0
        self.yaw_target = yaw
        self.t = 0.0

    def command(self, vx, vy, wz):
        self.cmd, self.age = (vx, vy, wz), 0.0

    def step(self):
        dt = self.dt
        self.age += dt
        cvx, cvy, cwz = self.cmd if self.age <= 0.5 else (0.0, 0.0, 0.0)          # watchdog
        self.buf.append((cvx, cvy, cwz))
        cvx, cvy, cwz = self.buf[0]                                                # latency
        if self.frame == 'world':                                                  # gait world -> body
            a = wrap_pi(self.yaw - self.yaw_ref)
            c, s = math.cos(a), math.sin(a)
            cvx, cvy = c * cvx + s * cvy, -s * cvx + c * cvy
        k = max(1.0, abs(cvx) / self.lim[0], abs(cvy) / self.lim[1])
        tgt = np.array([cvx / k, cvy / k, float(np.clip(cwz, -self.lim[2], self.lim[2]))])
        la, aa = self.acc[0] * dt, self.acc[1] * dt
        self.v[:2] += np.clip(tgt[:2] - self.v[:2], -la, la)
        self.v[2] += float(np.clip(tgt[2] - self.v[2], -aa, aa))
        wz = self.v[2]
        if abs(cwz) > 1e-3:
            self.yaw_target = self.yaw
        else:                                                                      # yaw hold
            wz += float(np.clip(1.5 * wrap_pi(self.yaw_target - self.yaw), -0.5, 0.5))
        vw = rot2(self.yaw) @ (self.v[:2] * self.eff) + self.rng.normal(0, self.drift, 2)
        self.x += vw[0] * dt
        self.y += vw[1] * dt
        self.yaw = wrap_pi(self.yaw + (wz + self.rng.normal(0, self.yaw_noise)) * dt)
        self.t += dt

    @property
    def pose(self):
        return self.x, self.y, self.yaw
