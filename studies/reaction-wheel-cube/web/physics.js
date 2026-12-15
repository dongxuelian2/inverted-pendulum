(function (root, factory) {
  if (typeof module === "object" && module.exports) {
    module.exports = factory();
  } else {
    root.CubePhysicsModule = factory();
  }
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  const UP = [0, 0, 1];
  const G = 9.81;
  const MOTOR_TORQUE = 0.67;
  const MOTOR_POWER = 85.0;
  const BRAKE_TORQUE = 0.85;
  const BRAKE_POWER = 150.0;
  const MAX_SPEED = 330.0;
  const ENGINEERING_RADIUS = 0.13;

  const vAdd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const vSub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const vScale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const vDot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const vNorm = (a) => Math.hypot(a[0], a[1], a[2]);
  const vCross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
  const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));

  // Quaternions stored as [qx, qy, qz, qw] (matches scipy.spatial.transform.Rotation)
  function qNormalize(q) {
    const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
  }

  function qConj(q) {
    return [-q[0], -q[1], -q[2], q[3]];
  }

  function qMul(a, b) {
    return [
      a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
      a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
      a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
      a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ];
  }

  function qRotate(q, v) {
    const b = [q[0], q[1], q[2]];
    const bcv = vCross(b, v);
    const t = vAdd(vScale(bcv, q[3]), vCross(b, bcv));
    return vAdd(v, vScale(t, 2));
  }

  function qInvRotate(q, v) {
    return qRotate(qConj(q), v);
  }

  function qFromRotvec(rv) {
    const ang = vNorm(rv);
    if (ang < 1e-12) {
      return qNormalize([0.5 * rv[0], 0.5 * rv[1], 0.5 * rv[2], 1]);
    }
    const s = Math.sin(0.5 * ang) / ang;
    return [s * rv[0], s * rv[1], s * rv[2], Math.cos(0.5 * ang)];
  }

  function qToRotvec(q) {
    const sign = q[3] < 0 ? -1 : 1;
    const qx = q[0] * sign;
    const qy = q[1] * sign;
    const qz = q[2] * sign;
    const qw = q[3] * sign;
    const n = Math.hypot(qx, qy, qz);
    if (n < 1e-12) return [2 * qx, 2 * qy, 2 * qz];
    const ang = 2 * Math.atan2(n, qw);
    const s = ang / n;
    return [qx * s, qy * s, qz * s];
  }

  function quatRate(q, w) {
    const b = [q[0], q[1], q[2]];
    const bw = vCross(b, w);
    return [
      0.5 * (q[3] * w[0] + bw[0]),
      0.5 * (q[3] * w[1] + bw[1]),
      0.5 * (q[3] * w[2] + bw[2]),
      -0.5 * vDot(b, w),
    ];
  }

  function matVec3(M, v) {
    return [
      M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
      M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
      M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
    ];
  }

  function matTVec3(M, v) {
    return [
      M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2],
      M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2],
      M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2],
    ];
  }

  function solve3(A, b) {
    const M = [
      [A[0][0], A[0][1], A[0][2], b[0]],
      [A[1][0], A[1][1], A[1][2], b[1]],
      [A[2][0], A[2][1], A[2][2], b[2]],
    ];
    for (let col = 0; col < 3; col++) {
      let piv = col;
      let maxVal = Math.abs(M[col][col]);
      for (let r = col + 1; r < 3; r++) {
        if (Math.abs(M[r][col]) > maxVal) {
          maxVal = Math.abs(M[r][col]);
          piv = r;
        }
      }
      if (piv !== col) {
        const tmp = M[col];
        M[col] = M[piv];
        M[piv] = tmp;
      }
      const diag = M[col][col] || 1e-12;
      for (let r = col + 1; r < 3; r++) {
        const f = M[r][col] / diag;
        for (let k = col; k < 4; k++) M[r][k] -= f * M[col][k];
      }
    }
    const x = [0, 0, 0];
    for (let r = 2; r >= 0; r--) {
      let s = M[r][3];
      for (let k = r + 1; k < 3; k++) s -= M[r][k] * x[k];
      x[r] = s / (M[r][r] || 1e-12);
    }
    return x;
  }

  function smoothstep(t, duration) {
    const s = clamp(t / duration, 0, 1);
    const val = s * s * s * (10 + s * (-15 + 6 * s));
    const vel = (30 * s * s * (1 - s) * (1 - s)) / duration;
    const acc = (60 * s * (1 - s) * (1 - 2 * s)) / (duration * duration);
    return [val, vel, acc];
  }

  const EDGE_AXIS = [0, 1, 0];
  const EDGE_ATTITUDE = qFromRotvec([0, Math.PI / 4, 0]);
  const TIP_AXIS = [-1, 0, 0];
  const TIP_ANGLE = Math.atan(1 / Math.SQRT2);
  const CORNER_ATTITUDE = qMul(qFromRotvec([-TIP_ANGLE, 0, 0]), EDGE_ATTITUDE);
  const DIAG_UP_BODY = [-1 / Math.sqrt(3), -1 / Math.sqrt(3), 1 / Math.sqrt(3)];

  class CubePhysics {
    constructor(opts = {}) {
      this.side = opts.side ?? 0.15;
      this.a = this.side / 2;
      this.mass = opts.mass ?? 0.61;
      this.wheelInertia = opts.wheelInertia ?? [0.0011, 0.0011, 0.0011];
      this.transverseInertia = opts.transverseInertia ?? 0.0003;
      this.carrierInertia = opts.carrierInertia ?? 0.0017;
      this.rotorDrag = opts.rotorDrag ?? 2e-5;
      this.friction = opts.friction ?? 0.7;

      this.stabilizer = opts.stabilizer ?? true;
      this.unload = opts.unload ?? true;
      this.tilted = opts.tilted ?? false;
      this.allocationMethod = "bounded";

      this.faceDuration = 1.05;
      this.edgeDuration = 0.67;
      this.edgeHold = 0.35;
      this.tipDuration = 0.82;

      this.edgePivot = [this.a, 0, -this.a];
      this.cornerPivot = [this.a, this.a, -this.a];
      this.edgeAnchor = [0, -this.a, 0];
      this.tipAnchor = [0, 0, 0];

      this.verticesLocal = [];
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          for (const sz of [-1, 1]) {
            this.verticesLocal.push([sx * this.a, sy * this.a, sz * this.a]);
          }
        }
      }

      this.updateGeometry();
      this.resetUpright();
    }

    updateGeometry() {
      const raw = this.tilted
        ? [
            [1.0, 0.23, 0.14],
            [-0.12, 1.0, 0.25],
            [0.18, -0.22, 1.0],
          ]
        : [
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
          ];
      // Normalize columns (axes[:, j] is column j)
      this.axes = [
        [0, 0, 0],
        [0, 0, 0],
        [0, 0, 0],
      ];
      for (let j = 0; j < 3; j++) {
        const n = Math.hypot(raw[0][j], raw[1][j], raw[2][j]);
        for (let r = 0; r < 3; r++) this.axes[r][j] = raw[r][j] / n;
      }

      // shell = carrier * I + transverse * (3*I - axes @ axes^T)
      this.shell = [
        [0, 0, 0],
        [0, 0, 0],
        [0, 0, 0],
      ];
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          let aat = 0;
          for (let k = 0; k < 3; k++) aat += this.axes[r][k] * this.axes[c][k];
          const diag = r === c ? 1 : 0;
          this.shell[r][c] =
            this.carrierInertia * diag +
            this.transverseInertia * (3 * diag - aat);
        }
      }

      this.shellInv = this.invert3(this.shell);
      this.inertiaCorner = this.computeInertia(this.cornerPivot);
      this.inertiaEdge = this.computeInertia(this.edgePivot);
      this.lockedCorner = this.computeLocked(this.cornerPivot);
      this.lockedEdge = this.computeLocked(this.edgePivot);
    }

    invert3(M) {
      return [
        solve3(M, [1, 0, 0]),
        solve3(M, [0, 1, 0]),
        solve3(M, [0, 0, 1]),
      ].reduce(
        (acc, col, j) => {
          acc[0][j] = col[0];
          acc[1][j] = col[1];
          acc[2][j] = col[2];
          return acc;
        },
        [
          [0, 0, 0],
          [0, 0, 0],
          [0, 0, 0],
        ]
      );
    }

    setTilted(val) {
      if (this.tilted === !!val) return;
      this.tilted = !!val;
      this.updateGeometry();
    }

    computeInertia(pivot) {
      if (!pivot) return this.shell.map((r) => r.slice());
      const pp = vDot(pivot, pivot);
      return this.shell.map((row, r) =>
        row.map(
          (val, c) =>
            val + this.mass * ((r === c ? pp : 0) - pivot[r] * pivot[c])
        )
      );
    }

    computeLocked(pivot) {
      const inert = this.computeInertia(pivot);
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 3; c++) {
          let s = 0;
          for (let k = 0; k < 3; k++) {
            s += this.axes[r][k] * this.wheelInertia[k] * this.axes[c][k];
          }
          inert[r][c] += s;
        }
      }
      return inert;
    }

    momentum(q, w, h, pivot) {
      const locked =
        pivot === this.cornerPivot
          ? this.lockedCorner
          : pivot === this.edgePivot
          ? this.lockedEdge
          : this.computeLocked(pivot);
      return vAdd(matVec3(locked, w), matVec3(this.axes, h));
    }

    gravityTorque(q, pivot) {
      if (!pivot) return [0, 0, 0];
      const invG = qInvRotate(q, [0, 0, -this.mass * G]);
      return vCross([-pivot[0], -pivot[1], -pivot[2]], invG);
    }

    allocation(goal, h, brake) {
      const J = this.wheelInertia;
      const speed = [h[0] / J[0], h[1] / J[1], h[2] / J[2]];
      const lower = [0, 0, 0];
      const upper = [0, 0, 0];
      for (let j = 0; j < 3; j++) {
        const sp = Math.abs(speed[j]);
        const b = Math.min(MOTOR_TORQUE, MOTOR_POWER / Math.max(sp, 1.0));
        lower[j] = -b;
        upper[j] = b;
        if (brake) {
          const dyn = Math.min(BRAKE_TORQUE, BRAKE_POWER / Math.max(sp, 1.0));
          if (speed[j] > 20) lower[j] = Math.min(lower[j], -dyn);
          if (speed[j] < -20) upper[j] = Math.max(upper[j], dyn);
        }
        if (speed[j] < -0.95 * MAX_SPEED) lower[j] = Math.max(lower[j], -b / 16);
        if (speed[j] > 0.95 * MAX_SPEED) upper[j] = Math.min(upper[j], b / 16);
      }

      const direct = solve3(this.axes, goal);
      const inBounds = direct.every(
        (v, j) => v >= lower[j] - 1e-12 && v <= upper[j] + 1e-12
      );
      if (this.allocationMethod === "component" || inBounds) {
        return direct.map((v, j) => clamp(v, lower[j], upper[j]));
      }

      // Bounded weighted least squares via projected coordinate descent
      // Minimize 0.5*||A*u - goal||^2 + 0.5*sum(wt_j^2 * u_j^2)
      const A = this.axes;
      const H = [
        [0, 0, 0],
        [0, 0, 0],
        [0, 0, 0],
      ];
      const g = [0, 0, 0];
      for (let i = 0; i < 3; i++) {
        const wt = 1e-4 + 0.003 * Math.pow(speed[i] / MAX_SPEED, 6);
        for (let j = 0; j < 3; j++) {
          let s = 0;
          for (let k = 0; k < 3; k++) s += A[k][i] * A[k][j];
          H[i][j] = s + (i === j ? wt * wt : 0);
        }
        let sg = 0;
        for (let k = 0; k < 3; k++) sg += A[k][i] * goal[k];
        g[i] = sg;
      }
      const u = direct.map((v, j) => clamp(v, lower[j], upper[j]));
      for (let iter = 0; iter < 30; iter++) {
        for (let i = 0; i < 3; i++) {
          let rhs = g[i];
          for (let j = 0; j < 3; j++) {
            if (j !== i) rhs -= H[i][j] * u[j];
          }
          u[i] = clamp(rhs / H[i][i], lower[i], upper[i]);
        }
      }
      return u;
    }

    faceCommand(t) {
      const s = Math.sin((Math.PI * t) / this.faceDuration);
      const bodyTorque = vScale(EDGE_AXIS, 0.178 * s * s);
      return solve3(this.axes, bodyTorque);
    }

    edgeCommand(q, w, h, localT) {
      const [s, v, a] = smoothstep(localT, this.edgeDuration);
      const targetRot = qFromRotvec(vScale(EDGE_AXIS, (s * Math.PI) / 4));
      const errVec = qToRotvec(qMul(qConj(q), targetRot));
      const error = vDot(errVec, EDGE_AXIS);
      const omega = vDot(w, EDGE_AXIS);
      const desired =
        (a * Math.PI) / 4 + 95 * error + 18 * ((v * Math.PI) / 4 - omega);
      const inert = this.inertiaEdge;
      const inertAxis = vDot(EDGE_AXIS, matVec3(inert, EDGE_AXIS));
      const grav = vDot(EDGE_AXIS, this.gravityTorque(q, this.edgePivot));
      const dragTerm = vDot(
        EDGE_AXIS,
        matVec3(this.axes, [
          (this.rotorDrag * h[0]) / this.wheelInertia[0],
          (this.rotorDrag * h[1]) / this.wheelInertia[1],
          (this.rotorDrag * h[2]) / this.wheelInertia[2],
        ])
      );
      const target = grav - inertAxis * desired + dragTerm;
      return this.allocation(vScale(EDGE_AXIS, target), h, true);
    }

    cornerCommand(q, w, h, localT, isLaunch) {
      if (!this.stabilizer) return [0, 0, 0];
      let reference = CORNER_ATTITUDE;
      let refW = [0, 0, 0];
      let refA = [0, 0, 0];
      let leanDeg = 0;

      if (isLaunch && localT < this.tipDuration) {
        const [s, v, a] = smoothstep(localT, this.tipDuration);
        reference = qMul(
          qFromRotvec(vScale(TIP_AXIS, s * TIP_ANGLE)),
          EDGE_ATTITUDE
        );
        refW = qInvRotate(q, vScale(TIP_AXIS, v * TIP_ANGLE));
        refA = qInvRotate(q, vScale(TIP_AXIS, a * TIP_ANGLE));
      } else if (this.unload) {
        const H = qRotate(q, this.momentum(q, w, h, this.cornerPivot));
        const horiz = [H[0], H[1], 0];
        let lean = vScale(
          horiz,
          -1.25 / (this.mass * G * ENGINEERING_RADIUS)
        );
        const ln = vNorm(lean);
        if (ln > 0.19) lean = vScale(lean, 0.19 / ln);
        leanDeg = (vNorm(lean) * 180) / Math.PI;
        let turnOn = 1.0;
        if (isLaunch) {
          turnOn = smoothstep(localT - this.tipDuration - 0.2, 0.6)[0];
        }
        reference = qMul(qFromRotvec(vScale(lean, turnOn)), CORNER_ATTITUDE);
      }

      const error = qToRotvec(qMul(qConj(q), reference));
      const desired = [
        refA[0] + 68 * error[0] + 15 * (refW[0] - w[0]),
        refA[1] + 68 * error[1] + 15 * (refW[1] - w[1]),
        refA[2] + 68 * error[2] + 15 * (refW[2] - w[2]),
      ];

      const inert = this.inertiaCorner;
      const mom = this.momentum(q, w, h, this.cornerPivot);
      const grav = this.gravityTorque(q, this.cornerPivot);
      const coriolis = vCross(w, mom);
      const iDes = matVec3(inert, desired);
      const dragTerm = matVec3(this.axes, [
        (this.rotorDrag * h[0]) / this.wheelInertia[0],
        (this.rotorDrag * h[1]) / this.wheelInertia[1],
        (this.rotorDrag * h[2]) / this.wheelInertia[2],
      ]);
      const target = [
        grav[0] - coriolis[0] - iDes[0] + dragTerm[0],
        grav[1] - coriolis[1] - iDes[1] + dragTerm[1],
        grav[2] - coriolis[2] - iDes[2] + dragTerm[2],
      ];
      const brake = isLaunch && localT < this.tipDuration;
      const drive = this.allocation(target, h, brake);
      drive._leanDeg = leanDeg;
      return drive;
    }

    pivotDynamics(q, w, h, drive, pivot, axis, extWorldTorque) {
      const J = this.wheelInertia;
      const inert =
        pivot === this.cornerPivot
          ? this.inertiaCorner
          : pivot === this.edgePivot
          ? this.inertiaEdge
          : this.computeInertia(pivot);
      const net = [
        drive[0] - (this.rotorDrag * h[0]) / J[0],
        drive[1] - (this.rotorDrag * h[1]) / J[1],
        drive[2] - (this.rotorDrag * h[2]) / J[2],
      ];
      const grav = this.gravityTorque(q, pivot);
      const cor = vCross(w, this.momentum(q, w, h, pivot));
      const axNet = matVec3(this.axes, net);
      const extBody = extWorldTorque
        ? qInvRotate(q, extWorldTorque)
        : [0, 0, 0];
      const gen = [
        grav[0] - cor[0] - axNet[0] + extBody[0],
        grav[1] - cor[1] - axNet[1] + extBody[1],
        grav[2] - cor[2] - axNet[2] + extBody[2],
      ];
      let acc;
      if (axis) {
        const denom = vDot(axis, matVec3(inert, axis));
        acc = vScale(axis, vDot(axis, gen) / denom);
      } else {
        acc = solve3(inert, gen);
      }
      const axTAcc = matTVec3(this.axes, acc);
      const hRate = [
        net[0] - J[0] * axTAcc[0],
        net[1] - J[1] * axTAcc[1],
        net[2] - J[2] * axTAcc[2],
      ];
      const thRate = [h[0] / J[0], h[1] / J[1], h[2] / J[2]];
      return { dq: quatRate(q, w), dw: acc, dh: hRate, dth: thRate };
    }

    resetUpright() {
      this.phase = "vertex";
      this.isLaunch = false;
      this.phaseTime = 0;
      this.time = 0;
      this.q = CORNER_ATTITUDE.slice();
      this.w = [0, 0, 0];
      this.h = [0, 0, 0];
      this.th = [0, 0, 0];
      this.center = qRotate(this.q, [
        -this.cornerPivot[0],
        -this.cornerPivot[1],
        -this.cornerPivot[2],
      ]);
      this.linVel = [0, 0, 0];
      this.toppleReason = "";
      this.lastDrive = [0, 0, 0];
      this.lastLeanDeg = 0;
      this.lastNormalForce = this.mass * G;
      this.lastFrictionMargin = this.friction * this.mass * G;
      this.impulseVisual = null;
    }

    startLaunch() {
      this.phase = "face";
      this.isLaunch = true;
      this.phaseTime = 0;
      this.time = 0;
      this.q = [0, 0, 0, 1];
      this.w = [0, 0, 0];
      this.h = [0, 0, 0];
      this.th = [0, 0, 0];
      this.center = [-this.a, -this.a, this.a];
      this.linVel = [0, 0, 0];
      this.toppleReason = "";
      this.lastDrive = [0, 0, 0];
      this.lastLeanDeg = 0;
      this.lastNormalForce = this.mass * G;
      this.lastFrictionMargin = this.friction * this.mass * G;
      this.impulseVisual = null;
    }

    applyImpulse(worldKick) {
      if (this.phase === "toppled") {
        // Apply linear + angular bounce impulse when already on ground
        const bodyKick = qInvRotate(this.q, worldKick);
        this.w = vAdd(this.w, bodyKick);
        this.linVel[2] += 0.08 * vNorm(worldKick);
        this.impulseVisual = {
          vec: worldKick.slice(),
          age: 0,
          ttl: 0.75,
        };
        return;
      }
      if (this.phase === "face") return;
      const bodyPert = qInvRotate(this.q, worldKick);
      this.w = vAdd(this.w, bodyPert);
      const axTPert = matTVec3(this.axes, bodyPert);
      for (let j = 0; j < 3; j++) {
        this.h[j] -= this.wheelInertia[j] * axTPert[j];
      }
      this.impulseVisual = {
        vec: worldKick.slice(),
        age: 0,
        ttl: 0.85,
      };
    }

    enterToppled(reason) {
      const anchor =
        this.phase === "edge" ? this.edgeAnchor : this.tipAnchor;
      const pivot =
        this.phase === "edge" ? this.edgePivot : this.cornerPivot;
      const rVec = qRotate(this.q, [
        -pivot[0],
        -pivot[1],
        -pivot[2],
      ]);
      this.center = vAdd(anchor, rVec);
      this.linVel = vCross(qRotate(this.q, this.w), rVec);
      this.phase = "toppled";
      this.toppleReason = reason;
      this.lastDrive = [0, 0, 0];
    }

    stepFreeToppled(dt) {
      // Semi-implicit Euler with ground contact penalty + Coulomb sliding damping
      this.linVel[2] -= G * dt;
      this.center = vAdd(this.center, vScale(this.linVel, dt));
      const dq = quatRate(this.q, this.w);
      this.q = qNormalize([
        this.q[0] + dq[0] * dt,
        this.q[1] + dq[1] * dt,
        this.q[2] + dq[2] * dt,
        this.q[3] + dq[3] * dt,
      ]);

      // Contact forces across vertices below z = 0
      let netForce = [0, 0, 0];
      let netBodyTorque = [0, 0, 0];
      const wWorld = qRotate(this.q, this.w);
      let maxNormal = 0;
      for (const lv of this.verticesLocal) {
        const rv = qRotate(this.q, lv);
        const wz = this.center[2] + rv[2];
        if (wz < 0) {
          const pen = -wz;
          const vPt = vAdd(this.linVel, vCross(wWorld, rv));
          const fn = Math.max(0, 4200 * pen - 65 * vPt[2]);
          maxNormal += fn;
          const vt = [vPt[0], vPt[1], 0];
          const vtMag = Math.hypot(vt[0], vt[1]);
          let fx = 0;
          let fy = 0;
          if (vtMag > 1e-4) {
            const fMax = this.friction * fn;
            const fStick = Math.min(fMax, 35 * vtMag);
            fx = (-fStick * vt[0]) / vtMag;
            fy = (-fStick * vt[1]) / vtMag;
          }
          const fWorld = [fx, fy, fn];
          netForce = vAdd(netForce, fWorld);
          const fBody = qInvRotate(this.q, fWorld);
          netBodyTorque = vAdd(netBodyTorque, vCross(lv, fBody));
        }
      }

      this.linVel = vAdd(
        vScale(this.linVel, Math.exp(-0.8 * dt)),
        vScale(netForce, dt / this.mass)
      );
      const J = this.wheelInertia;
      const dragTerm = matVec3(this.axes, [
        (this.rotorDrag * this.h[0]) / J[0],
        (this.rotorDrag * this.h[1]) / J[1],
        (this.rotorDrag * this.h[2]) / J[2],
      ]);
      const cor = vCross(this.w, this.momentum(this.q, this.w, this.h, null));
      const rhs = [
        netBodyTorque[0] - cor[0] + dragTerm[0],
        netBodyTorque[1] - cor[1] + dragTerm[1],
        netBodyTorque[2] - cor[2] + dragTerm[2],
      ];
      const dw = matVec3(this.shellInv, rhs);
      this.w = vScale(
        vAdd(this.w, vScale(dw, dt)),
        Math.exp((maxNormal > 0 ? -3.2 : -0.25) * dt)
      );
      const axTDw = matTVec3(this.axes, dw);
      for (let j = 0; j < 3; j++) {
        const net = (-this.rotorDrag * this.h[j]) / J[j];
        this.h[j] += (net - J[j] * axTDw[j]) * dt;
        this.th[j] += (this.h[j] / J[j]) * dt;
      }
      if (this.center[2] < this.a * 0.6) {
        this.center[2] = this.a * 0.6;
        if (this.linVel[2] < 0) this.linVel[2] = 0;
      }
      this.lastNormalForce = maxNormal;
      this.lastFrictionMargin = this.friction * maxNormal;
    }

    step(totalDt, extWorldTorque = [0, 0, 0]) {
      const subStep = 0.002;
      const nSteps = Math.max(1, Math.round(totalDt / subStep));
      const dt = totalDt / nSteps;

      for (let s = 0; s < nSteps; s++) {
        this.time += dt;
        if (this.impulseVisual) {
          this.impulseVisual.age += dt;
          if (this.impulseVisual.age >= this.impulseVisual.ttl) {
            this.impulseVisual = null;
          }
        }

        if (this.phase === "toppled") {
          this.stepFreeToppled(dt);
          continue;
        }

        if (this.phase === "face") {
          const drive = this.faceCommand(this.phaseTime);
          this.lastDrive = drive;
          const J = this.wheelInertia;
          for (let j = 0; j < 3; j++) {
            const sp = this.h[j] / J[j];
            const hRate = drive[j] - this.rotorDrag * sp;
            this.h[j] += hRate * dt;
            this.th[j] += sp * dt;
          }
          this.phaseTime += dt;
          if (this.phaseTime >= this.faceDuration) {
            this.phase = "edge";
            this.phaseTime = 0;
          }
          continue;
        }

        const isEdge = this.phase === "edge";
        const pivot = isEdge ? this.edgePivot : this.cornerPivot;
        const axis = isEdge ? EDGE_AXIS : null;
        const anchor = isEdge ? this.edgeAnchor : this.tipAnchor;

        const cmd = (q, w, h, lt) =>
          isEdge
            ? this.edgeCommand(q, w, h, lt)
            : this.cornerCommand(q, w, h, lt, this.isLaunch);

        // RK4 step
        const q0 = this.q;
        const w0 = this.w;
        const h0 = this.h;
        const th0 = this.th;
        const lt0 = this.phaseTime;

        const d0 = cmd(q0, w0, h0, lt0);
        const k1 = this.pivotDynamics(q0, w0, h0, d0, pivot, axis, extWorldTorque);

        const q1 = qNormalize([
          q0[0] + 0.5 * dt * k1.dq[0],
          q0[1] + 0.5 * dt * k1.dq[1],
          q0[2] + 0.5 * dt * k1.dq[2],
          q0[3] + 0.5 * dt * k1.dq[3],
        ]);
        const w1 = vAdd(w0, vScale(k1.dw, 0.5 * dt));
        const h1 = vAdd(h0, vScale(k1.dh, 0.5 * dt));
        const d1 = cmd(q1, w1, h1, lt0 + 0.5 * dt);
        const k2 = this.pivotDynamics(q1, w1, h1, d1, pivot, axis, extWorldTorque);

        const q2 = qNormalize([
          q0[0] + 0.5 * dt * k2.dq[0],
          q0[1] + 0.5 * dt * k2.dq[1],
          q0[2] + 0.5 * dt * k2.dq[2],
          q0[3] + 0.5 * dt * k2.dq[3],
        ]);
        const w2 = vAdd(w0, vScale(k2.dw, 0.5 * dt));
        const h2 = vAdd(h0, vScale(k2.dh, 0.5 * dt));
        const d2 = cmd(q2, w2, h2, lt0 + 0.5 * dt);
        const k3 = this.pivotDynamics(q2, w2, h2, d2, pivot, axis, extWorldTorque);

        const q3 = qNormalize([
          q0[0] + dt * k3.dq[0],
          q0[1] + dt * k3.dq[1],
          q0[2] + dt * k3.dq[2],
          q0[3] + dt * k3.dq[3],
        ]);
        const w3 = vAdd(w0, vScale(k3.dw, dt));
        const h3 = vAdd(h0, vScale(k3.dh, dt));
        const d3 = cmd(q3, w3, h3, lt0 + dt);
        const k4 = this.pivotDynamics(q3, w3, h3, d3, pivot, axis, extWorldTorque);

        this.q = qNormalize([
          q0[0] + (dt / 6) * (k1.dq[0] + 2 * k2.dq[0] + 2 * k3.dq[0] + k4.dq[0]),
          q0[1] + (dt / 6) * (k1.dq[1] + 2 * k2.dq[1] + 2 * k3.dq[1] + k4.dq[1]),
          q0[2] + (dt / 6) * (k1.dq[2] + 2 * k2.dq[2] + 2 * k3.dq[2] + k4.dq[2]),
          q0[3] + (dt / 6) * (k1.dq[3] + 2 * k2.dq[3] + 2 * k3.dq[3] + k4.dq[3]),
        ]);
        this.w = [
          w0[0] + (dt / 6) * (k1.dw[0] + 2 * k2.dw[0] + 2 * k3.dw[0] + k4.dw[0]),
          w0[1] + (dt / 6) * (k1.dw[1] + 2 * k2.dw[1] + 2 * k3.dw[1] + k4.dw[1]),
          w0[2] + (dt / 6) * (k1.dw[2] + 2 * k2.dw[2] + 2 * k3.dw[2] + k4.dw[2]),
        ];
        this.h = [
          h0[0] + (dt / 6) * (k1.dh[0] + 2 * k2.dh[0] + 2 * k3.dh[0] + k4.dh[0]),
          h0[1] + (dt / 6) * (k1.dh[1] + 2 * k2.dh[1] + 2 * k3.dh[1] + k4.dh[1]),
          h0[2] + (dt / 6) * (k1.dh[2] + 2 * k2.dh[2] + 2 * k3.dh[2] + k4.dh[2]),
        ];
        this.th = [
          th0[0] + (dt / 6) * (k1.dth[0] + 2 * k2.dth[0] + 2 * k3.dth[0] + k4.dth[0]),
          th0[1] + (dt / 6) * (k1.dth[1] + 2 * k2.dth[1] + 2 * k3.dth[1] + k4.dth[1]),
          th0[2] + (dt / 6) * (k1.dth[2] + 2 * k2.dth[2] + 2 * k3.dth[2] + k4.dth[2]),
        ];

        this.lastDrive = [d0[0], d0[1], d0[2]];
        this.lastLeanDeg = d0._leanDeg || 0;
        this.center = vAdd(
          anchor,
          qRotate(this.q, [-pivot[0], -pivot[1], -pivot[2]])
        );

        // Ground contact reaction force check
        const acc = k1.dw;
        const rCenter = [-pivot[0], -pivot[1], -pivot[2]];
        const cAcc = vAdd(vCross(acc, rCenter), vCross(w0, vCross(w0, rCenter)));
        const worldAcc = qRotate(this.q, cAcc);
        const force = [
          this.mass * worldAcc[0],
          this.mass * worldAcc[1],
          this.mass * (G + worldAcc[2]),
        ];
        this.lastNormalForce = force[2];
        this.lastFrictionMargin =
          this.friction * force[2] - Math.hypot(force[0], force[1]);

        this.phaseTime += dt;

        if (isEdge) {
          if (this.phaseTime >= this.edgeDuration + this.edgeHold) {
            this.phase = "vertex";
            this.phaseTime = 0;
          }
        } else {
          // Check vertex topple conditions
          const upWorld = qRotate(this.q, DIAG_UP_BODY);
          const tiltDeg =
            (Math.acos(clamp(upWorld[2], -1, 1)) * 180) / Math.PI;
          const verts = this.verticesLocal.map((lv) =>
            vAdd(this.center, qRotate(this.q, lv))
          );
          const minOtherZ = Math.min(...verts.map((v) => v[2]));
          if (tiltDeg > 48 || minOtherZ < -0.004 || this.lastNormalForce < -0.25) {
            this.enterToppled(
              this.stabilizer ? "Wheel saturation / toppled" : "Stabilizer disabled"
            );
          }
        }
      }
    }

    snapshot() {
      const upWorld = qRotate(this.q, DIAG_UP_BODY);
      const tiltDeg = (Math.acos(clamp(upWorld[2], -1, 1)) * 180) / Math.PI;
      const J = this.wheelInertia;
      const wheelSpeeds = [
        this.h[0] / J[0],
        this.h[1] / J[1],
        this.h[2] / J[2],
      ];
      const vertices = this.verticesLocal.map((lv) =>
        vAdd(this.center, qRotate(this.q, lv))
      );
      const saturated = wheelSpeeds.some((s) => Math.abs(s) > 0.92 * MAX_SPEED);
      const horizontalMom =
        this.phase === "vertex"
          ? qRotate(this.q, this.momentum(this.q, this.w, this.h, this.cornerPivot))
          : [0, 0, 0];
      return {
        time: this.time,
        phase: this.phase,
        toppleReason: this.toppleReason,
        q: this.q,
        w: this.w,
        th: this.th,
        center: this.center,
        vertices,
        tiltDeg,
        wheelSpeeds,
        drives: this.lastDrive,
        normalForce: this.lastNormalForce,
        frictionMargin: this.lastFrictionMargin,
        leanDeg: this.lastLeanDeg,
        horizMomentum: [horizontalMom[0], horizontalMom[1]],
        saturated,
        axes: this.axes,
        maxSpeed: MAX_SPEED,
        impulseVisual: this.impulseVisual,
      };
    }
  }

  return {
    CubePhysics,
    G,
    MAX_SPEED,
    CORNER_ATTITUDE,
    EDGE_ATTITUDE,
    qRotate,
    qInvRotate,
    qFromRotvec,
  };
});
