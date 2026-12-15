"use strict";

(function () {
  const { CubePhysics, MAX_SPEED, qRotate } = window.CubePhysicsModule;

  const stage = document.getElementById("stage");
  const scope = document.getElementById("scope");
  const ctx = stage.getContext("2d");
  const sctx = scope.getContext("2d");

  const sim = new CubePhysics({ tilted: false, stabilizer: true, unload: true });

  const defaultCam = { yaw: -0.78, pitch: 0.42, radius: 0.62 };
  const cam = { ...defaultCam };
  let paused = false;
  let simSpeed = 1.0;

  // Rolling telemetry history (~6.5s @ 60Hz)
  const history = [];
  const kickMarks = [];
  const maxHistSeconds = 6.5;

  // Input state: orbit, slingshot drag on cube, or continuous WASD/Arrow/button push
  let dragMode = null; // "orbit" | "slingshot"
  let slingshotStart = null;
  let slingshotCurr = null;
  let cubeScreenCenter = [0, 0];
  let cubeHitRadius = 70;
  let hoverCube = false;

  const keysHeld = new Set();
  const pushBtnsHeld = new Set();

  const WHEEL_COLORS = ["#45e6d3", "#f4b866", "#8ea4ff"];
  const FACE_IDX = [
    [0, 1, 3, 2],
    [4, 6, 7, 5],
    [0, 4, 5, 1],
    [2, 3, 7, 6],
    [0, 2, 6, 4],
    [1, 5, 7, 3],
  ];

  const vSub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const vAdd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const vScale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const vDot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const vCross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
  const vUnit = (a) => {
    const n = Math.hypot(a[0], a[1], a[2]) || 1;
    return [a[0] / n, a[1] / n, a[2] / n];
  };

  function fitCanvas(canvas, context) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (w < 10 || h < 10) return [w, h];
    const pw = Math.round(w * dpr);
    const ph = Math.round(h * dpr);
    if (canvas.width !== pw || canvas.height !== ph) {
      canvas.width = pw;
      canvas.height = ph;
    }
    context.setTransform(dpr, 0, 0, dpr, 0, 0);
    return [w, h];
  }

  function cameraBasis() {
    const target = [0.0, 0.0, 0.095];
    const eye = [
      target[0] + cam.radius * Math.cos(cam.pitch) * Math.cos(cam.yaw),
      target[1] + cam.radius * Math.cos(cam.pitch) * Math.sin(cam.yaw),
      target[2] + cam.radius * Math.sin(cam.pitch),
    ];
    const forward = vUnit(vSub(target, eye));
    const right = vUnit(vCross(forward, [0, 0, 1]));
    const up = vCross(right, forward);
    return { target, eye, forward, right, up };
  }

  function projectPoint(p, w, h, basis) {
    const d = vSub(p, basis.eye);
    const z = vDot(d, basis.forward);
    if (z <= 0.05) return null;
    const scale = Math.min(w, h) * 1.15;
    return [
      w * 0.5 + (scale * vDot(d, basis.right)) / z,
      h * 0.52 - (scale * vDot(d, basis.up)) / z,
      z,
    ];
  }

  function screenDeltaToFloorPush(dx, dy, basis) {
    const fwdFloor = vUnit([basis.forward[0], basis.forward[1], 0]);
    const rightFloor = vUnit([basis.right[0], basis.right[1], 0]);
    // Dragging right pushes toward +rightFloor; dragging up pushes away (+fwdFloor)
    return vAdd(vScale(rightFloor, dx), vScale(fwdFloor, -dy));
  }

  function getContinuousPush() {
    const basis = cameraBasis();
    const fwd = vUnit([basis.forward[0], basis.forward[1], 0]);
    const rgt = vUnit([basis.right[0], basis.right[1], 0]);
    let dir = [0, 0, 0];
    if (keysHeld.has("ArrowRight") || keysHeld.has("KeyD") || pushBtnsHeld.has("right")) {
      dir = vAdd(dir, rgt);
    }
    if (keysHeld.has("ArrowLeft") || keysHeld.has("KeyA") || pushBtnsHeld.has("left")) {
      dir = vSub(dir, rgt);
    }
    if (keysHeld.has("ArrowUp") || keysHeld.has("KeyW") || pushBtnsHeld.has("up")) {
      dir = vAdd(dir, fwd);
    }
    if (keysHeld.has("ArrowDown") || keysHeld.has("KeyS") || pushBtnsHeld.has("down")) {
      dir = vSub(dir, fwd);
    }
    const mag = Math.hypot(dir[0], dir[1]);
    if (mag < 1e-6) return { torque: [0, 0, 0], dir: null };
    const pushDir = [dir[0] / mag, dir[1] / mag, 0];
    // Torque cross([0,0,1], pushDir) tips top of cube along pushDir
    const torque = vScale(vCross([0, 0, 1], pushDir), 1.65);
    return { torque, dir: pushDir };
  }

  function injectKick(worldKick) {
    sim.applyImpulse(worldKick);
    kickMarks.push(sim.time);
    while (kickMarks.length > 0 && sim.time - kickMarks[0] > maxHistSeconds) {
      kickMarks.shift();
    }
  }

  function fireAngleKick(mag) {
    const angle = Math.random() * Math.PI * 2;
    const kick = [
      mag * Math.cos(angle),
      mag * Math.sin(angle),
      mag * (Math.random() - 0.5) * 0.45,
    ];
    injectKick(kick);
  }

  function drawArrow3D(p0, p1, color, lineW, w, h, basis) {
    const a = projectPoint(p0, w, h, basis);
    const b = projectPoint(p1, w, h, basis);
    if (!a || !b) return;
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const len = Math.hypot(dx, dy);
    if (len < 3) return;
    const ux = dx / len;
    const uy = dy / len;
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = lineW;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(a[0], a[1]);
    ctx.lineTo(b[0], b[1]);
    ctx.stroke();
    const head = Math.min(11, Math.max(6, len * 0.25));
    ctx.beginPath();
    ctx.moveTo(b[0], b[1]);
    ctx.lineTo(b[0] - ux * head - uy * head * 0.48, b[1] - uy * head + ux * head * 0.48);
    ctx.lineTo(b[0] - ux * head + uy * head * 0.48, b[1] - uy * head - ux * head * 0.48);
    ctx.closePath();
    ctx.fill();
  }

  function drawStage(snap, pushInfo) {
    const [w, h] = fitCanvas(stage, ctx);
    if (w < 10 || h < 10) return;

    const bg = ctx.createRadialGradient(w * 0.5, h * 0.46, 16, w * 0.5, h * 0.5, Math.max(w, h) * 0.72);
    bg.addColorStop(0, "#142130");
    bg.addColorStop(1, "#080c12");
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    const basis = cameraBasis();

    // Floor perspective grid at z = 0
    ctx.lineWidth = 1;
    ctx.strokeStyle = "#1b2c3d";
    for (let k = -6; k <= 6; k++) {
      const c = k * 0.055;
      const p1 = projectPoint([c, -0.33, 0], w, h, basis);
      const p2 = projectPoint([c, 0.33, 0], w, h, basis);
      if (p1 && p2) {
        ctx.beginPath(); ctx.moveTo(p1[0], p1[1]); ctx.lineTo(p2[0], p2[1]); ctx.stroke();
      }
      const p3 = projectPoint([-0.33, c, 0], w, h, basis);
      const p4 = projectPoint([0.33, c, 0], w, h, basis);
      if (p3 && p4) {
        ctx.beginPath(); ctx.moveTo(p3[0], p3[1]); ctx.lineTo(p4[0], p4[1]); ctx.stroke();
      }
    }

    // Concentric upright balance target rings around vertex anchor (0,0,0)
    for (const [r, alpha] of [[0.035, 0.42], [0.09, 0.22]]) {
      ctx.beginPath();
      let started = false;
      for (let i = 0; i <= 48; i++) {
        const ang = (i / 48) * Math.PI * 2;
        const pt = projectPoint([r * Math.cos(ang), r * Math.sin(ang), 0.0005], w, h, basis);
        if (pt) {
          if (!started) { ctx.moveTo(pt[0], pt[1]); started = true; }
          else ctx.lineTo(pt[0], pt[1]);
        }
      }
      ctx.strokeStyle = `rgba(69, 230, 211, ${alpha})`;
      ctx.lineWidth = 1.1;
      ctx.stroke();
    }

    // Downward gravity vector cue in upper-right chamber
    const gx = w - 42;
    const gy = 68;
    ctx.strokeStyle = "#6c8299";
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(gx, gy);
    ctx.lineTo(gx, gy + 20);
    ctx.moveTo(gx - 3.5, gy + 15);
    ctx.lineTo(gx, gy + 20);
    ctx.lineTo(gx + 3.5, gy + 15);
    ctx.stroke();
    ctx.fillStyle = "#8ca2b8";
    ctx.font = "italic 12px system-ui, sans-serif";
    ctx.fillText("g", gx + 7, gy + 14);

    // Projected ground contact shadow beneath cube
    const shadowRaw = snap.vertices.map((v) => [
      v[0] + 0.22 * v[2],
      v[1] + 0.14 * v[2],
      0.0004,
    ]);
    const sxMean = shadowRaw.reduce((s, v) => s + v[0], 0) / 8;
    const syMean = shadowRaw.reduce((s, v) => s + v[1], 0) / 8;
    shadowRaw.sort(
      (a, b) =>
        Math.atan2(a[1] - syMean, a[0] - sxMean) -
        Math.atan2(b[1] - syMean, b[0] - sxMean)
    );
    const shadow2D = shadowRaw.map((p) => projectPoint(p, w, h, basis)).filter(Boolean);
    if (shadow2D.length >= 3) {
      ctx.fillStyle = "rgba(3, 5, 9, 0.56)";
      ctx.beginPath();
      ctx.moveTo(shadow2D[0][0], shadow2D[0][1]);
      for (let i = 1; i < shadow2D.length; i++) ctx.lineTo(shadow2D[i][0], shadow2D[i][1]);
      ctx.closePath();
      ctx.fill();
    }

    // Vertical CoM plumb line to ground
    const com2 = projectPoint(snap.center, w, h, basis);
    const floorCom2 = projectPoint([snap.center[0], snap.center[1], 0], w, h, basis);
    if (com2 && floorCom2) {
      ctx.save();
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = "rgba(244, 184, 102, 0.45)";
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.moveTo(com2[0], com2[1]);
      ctx.lineTo(floorCom2[0], floorCom2[1]);
      ctx.stroke();
      ctx.restore();
      ctx.fillStyle = "#45e6d3";
      ctx.beginPath();
      ctx.arc(floorCom2[0], floorCom2[1], 3.2, 0, Math.PI * 2);
      ctx.fill();
    }

    // Update screen hit-test circle for direct cube drag
    const verts2D = snap.vertices.map((v) => projectPoint(v, w, h, basis));
    if (com2) {
      cubeScreenCenter = [com2[0], com2[1]];
      let maxR = 45;
      for (const vp of verts2D) {
        if (vp) maxR = Math.max(maxR, Math.hypot(vp[0] - com2[0], vp[1] - com2[1]));
      }
      cubeHitRadius = maxR * 1.08;
    }

    // Back-to-front translucent cube faces + wireframe edges
    const facesSorted = FACE_IDX.map((face) => {
      const pts = face.map((idx) => verts2D[idx]);
      const valid = pts.every(Boolean);
      const avgZ = valid ? pts.reduce((s, p) => s + p[2], 0) / 4 : 99;
      return { pts, valid, avgZ };
    }).sort((a, b) => b.avgZ - a.avgZ);

    // Draw back faces first, then internal flywheels, then front wireframe!
    for (const f of facesSorted) {
      if (!f.valid) continue;
      ctx.fillStyle = snap.phase === "toppled"
        ? "rgba(95, 58, 52, 0.14)"
        : hoverCube || dragMode === "slingshot"
        ? "rgba(69, 230, 211, 0.13)"
        : "rgba(44, 88, 120, 0.12)";
      ctx.beginPath();
      ctx.moveTo(f.pts[0][0], f.pts[0][1]);
      for (let i = 1; i < 4; i++) ctx.lineTo(f.pts[i][0], f.pts[i][1]);
      ctx.closePath();
      ctx.fill();
    }

    // Internal 3 reaction wheels + rotating spokes + drive torque arcs
    for (let j = 0; j < 3; j++) {
      const axisLocal = [snap.axes[0][j], snap.axes[1][j], snap.axes[2][j]];
      const ref = Math.abs(axisLocal[2]) < 0.8 ? [0, 0, 1] : [1, 0, 0];
      const t1 = vUnit(vCross(axisLocal, ref));
      const t2 = vCross(axisLocal, t1);
      const rad = 0.052 - 0.006 * j;
      const color = WHEEL_COLORS[j];

      // Outer & inner wheel rings
      for (const scaleR of [1.0, 0.78]) {
        ctx.beginPath();
        let started = false;
        for (let k = 0; k <= 36; k++) {
          const ang = (k / 36) * Math.PI * 2;
          const local = vScale(
            vAdd(vScale(t1, Math.cos(ang)), vScale(t2, Math.sin(ang))),
            rad * scaleR
          );
          const world = vAdd(snap.center, qRotate(snap.q, local));
          const pt = projectPoint(world, w, h, basis);
          if (pt) {
            if (!started) { ctx.moveTo(pt[0], pt[1]); started = true; }
            else ctx.lineTo(pt[0], pt[1]);
          }
        }
        ctx.strokeStyle = color;
        ctx.globalAlpha = scaleR === 1.0 ? 0.92 : 0.42;
        ctx.lineWidth = scaleR === 1.0 ? 2.4 : 1.3;
        ctx.stroke();
      }
      ctx.globalAlpha = 1;

      // Rotating spokes
      const rot = snap.th[j];
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      for (let sp = 0; sp < 4; sp++) {
        const ang = rot + (sp * Math.PI) / 2;
        const local = vScale(
          vAdd(vScale(t1, Math.cos(ang)), vScale(t2, Math.sin(ang))),
          rad
        );
        const pTip = projectPoint(vAdd(snap.center, qRotate(snap.q, local)), w, h, basis);
        if (com2 && pTip) {
          ctx.beginPath();
          ctx.moveTo(com2[0], com2[1]);
          ctx.lineTo(pTip[0], pTip[1]);
          ctx.stroke();
        }
      }

      // Live motor torque glow arc outside wheel when controller applies torque
      const drv = snap.drives[j];
      if (Math.abs(drv) > 0.025) {
        const arcSpan = Math.min(Math.PI * 0.9, Math.abs(drv) * 2.1) * Math.sign(drv);
        const startAng = rot;
        ctx.beginPath();
        let started = false;
        for (let k = 0; k <= 14; k++) {
          const ang = startAng + (arcSpan * k) / 14;
          const local = vScale(
            vAdd(vScale(t1, Math.cos(ang)), vScale(t2, Math.sin(ang))),
            rad * 1.15
          );
          const pt = projectPoint(vAdd(snap.center, qRotate(snap.q, local)), w, h, basis);
          if (pt) {
            if (!started) { ctx.moveTo(pt[0], pt[1]); started = true; }
            else ctx.lineTo(pt[0], pt[1]);
          }
        }
        ctx.strokeStyle = "#ffffff";
        ctx.globalAlpha = 0.72;
        ctx.lineWidth = 2.2;
        ctx.stroke();
        ctx.globalAlpha = 1;
      }
    }

    // Crisp outer cube wireframe
    const cubeEdgeStroke = hoverCube || dragMode === "slingshot"
      ? "rgba(155, 245, 232, 0.95)"
      : "rgba(186, 211, 235, 0.85)";
    for (const f of facesSorted) {
      if (!f.valid) continue;
      ctx.strokeStyle = "#080c12";
      ctx.lineWidth = 3.6;
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(f.pts[0][0], f.pts[0][1]);
      for (let i = 1; i < 4; i++) ctx.lineTo(f.pts[i][0], f.pts[i][1]);
      ctx.closePath();
      ctx.stroke();

      ctx.strokeStyle = cubeEdgeStroke;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    // Ground contact vertices highlighted in coral
    for (let i = 0; i < snap.vertices.length; i++) {
      if (snap.vertices[i][2] < 0.004 && verts2D[i]) {
        const [vx, vy] = verts2D[i];
        ctx.fillStyle = "#ff6b4a";
        ctx.strokeStyle = "#080c12";
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(vx, vy, 5.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }
    }

    // Expanding coral shockwave + impulse vector after user kick
    if (snap.impulseVisual && com2) {
      const iv = snap.impulseVisual;
      const frac = Math.min(1, iv.age / iv.ttl);
      const alpha = Math.max(0, 1 - frac);
      ctx.strokeStyle = `rgba(255, 107, 74, ${alpha.toFixed(2)})`;
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.arc(com2[0], com2[1], 14 + 62 * frac, 0, Math.PI * 2);
      ctx.stroke();

      // Arrow showing disturbance push direction: kick = axis -> pushDir = cross(kick, [0,0,1])
      const pushVec = vCross(iv.vec, [0, 0, 1]);
      const pNorm = Math.hypot(pushVec[0], pushVec[1], pushVec[2]);
      if (pNorm > 1e-4) {
        const tip = vAdd(snap.center, vScale(pushVec, (0.04 + 0.015 * pNorm) / pNorm));
        drawArrow3D(snap.center, tip, `rgba(255, 107, 74, ${alpha.toFixed(2)})`, 3.2, w, h, basis);
      }
    }

    // Continuous WASD / button push vector overlay
    if (pushInfo.dir) {
      const pTip = vAdd(snap.center, vScale(pushInfo.dir, 0.14));
      drawArrow3D(snap.center, pTip, "#ff6b4a", 3.4, w, h, basis);
    }

    // Slingshot drag cue when user pulls directly on the cube
    if (dragMode === "slingshot" && slingshotStart && slingshotCurr) {
      const dx = slingshotCurr[0] - slingshotStart[0];
      const dy = slingshotCurr[1] - slingshotStart[1];
      const pxLen = Math.hypot(dx, dy);
      const mag = Math.min(11.0, pxLen * 0.042);

      ctx.save();
      ctx.setLineDash([5, 5]);
      ctx.strokeStyle = "#ff6b4a";
      ctx.lineWidth = 2.8;
      ctx.beginPath();
      ctx.moveTo(cubeScreenCenter[0], cubeScreenCenter[1]);
      ctx.lineTo(cubeScreenCenter[0] + dx, cubeScreenCenter[1] + dy);
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = "#ff6b4a";
      ctx.beginPath();
      ctx.arc(cubeScreenCenter[0] + dx, cubeScreenCenter[1] + dy, 6, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = "#080c12";
      ctx.fillRect(cubeScreenCenter[0] + dx + 10, cubeScreenCenter[1] + dy - 14, 92, 22);
      ctx.strokeStyle = "#ff6b4a";
      ctx.lineWidth = 1;
      ctx.strokeRect(cubeScreenCenter[0] + dx + 10, cubeScreenCenter[1] + dy - 14, 92, 22);
      ctx.fillStyle = "#ffb5a3";
      ctx.font = "600 12px ui-monospace, monospace";
      ctx.fillText(`${mag.toFixed(2)} rad/s`, cubeScreenCenter[0] + dx + 16, cubeScreenCenter[1] + dy + 1);
    }
  }

  function drawScope() {
    const [w, h] = fitCanvas(scope, sctx);
    if (w < 20 || h < 20) return;

    sctx.fillStyle = "#0b1119";
    sctx.fillRect(0, 0, w, h);

    const padL = 44;
    const padR = 14;
    const padT = 12;
    const padB = 22;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const tMax = history.length ? history[history.length - 1].t : 0;
    const tMin = tMax - maxHistSeconds;
    const xOf = (t) => padL + ((t - tMin) / maxHistSeconds) * plotW;

    // Horizontal reference grid
    sctx.strokeStyle = "#1c2a3a";
    sctx.lineWidth = 1;
    sctx.font = "11px ui-monospace, monospace";
    sctx.fillStyle = "#8aa0b5";
    for (const frac of [0, 0.5, 1]) {
      const y = padT + plotH * (1 - frac);
      sctx.beginPath();
      sctx.moveTo(padL, y);
      sctx.lineTo(w - padR, y);
      sctx.stroke();
      sctx.fillText(`${Math.round(frac * 45)}°`, 6, y + 4);
    }

    // Zero baseline for signed wheel speeds (center dashed)
    const yMid = padT + plotH * 0.5;
    sctx.save();
    sctx.setLineDash([3, 4]);
    sctx.strokeStyle = "#2b4056";
    sctx.beginPath();
    sctx.moveTo(padL, yMid);
    sctx.lineTo(w - padR, yMid);
    sctx.stroke();
    sctx.restore();

    // User disturbance vertical coral markers
    for (const kt of kickMarks) {
      if (kt < tMin) continue;
      const x = xOf(kt);
      sctx.strokeStyle = "rgba(255, 107, 74, 0.75)";
      sctx.lineWidth = 1.4;
      sctx.beginPath();
      sctx.moveTo(x, padT);
      sctx.lineTo(x, padT + plotH);
      sctx.stroke();
    }

    if (history.length < 2) return;

    // Plot normalized wheel speeds (-330..330 centered at yMid)
    for (let j = 0; j < 3; j++) {
      sctx.strokeStyle = WHEEL_COLORS[j];
      sctx.globalAlpha = j === 0 ? 0.85 : 0.65;
      sctx.lineWidth = 1.4;
      sctx.beginPath();
      for (let i = 0; i < history.length; i++) {
        const pt = history[i];
        const x = xOf(pt.t);
        const norm = Math.max(-1, Math.min(1, pt.wheels[j] / MAX_SPEED));
        const y = yMid - norm * (plotH * 0.46);
        if (i === 0) sctx.moveTo(x, y);
        else sctx.lineTo(x, y);
      }
      sctx.stroke();
    }
    sctx.globalAlpha = 1;

    // Plot tilt angle (0..45° across full plotH) in bright cyan
    sctx.strokeStyle = "#45e6d3";
    sctx.lineWidth = 2.0;
    sctx.beginPath();
    for (let i = 0; i < history.length; i++) {
      const pt = history[i];
      const x = xOf(pt.t);
      const norm = Math.max(0, Math.min(1, pt.tilt / 45));
      const y = padT + plotH * (1 - norm);
      if (i === 0) sctx.moveTo(x, y);
      else sctx.lineTo(x, y);
    }
    sctx.stroke();

    // Bottom axis labels
    sctx.fillStyle = "#7b92a8";
    sctx.fillText("-6 s", padL, h - 5);
    sctx.fillText("now", w - padR - 22, h - 5);
  }

  function updateHUD(snap) {
    document.getElementById("hudTilt").textContent = `${snap.tiltDeg.toFixed(2)}°`;
    document.getElementById("hudForce").textContent = `${snap.normalForce.toFixed(2)} N`;
    document.getElementById("hudLean").textContent = `${snap.leanDeg.toFixed(2)}°`;
    document.getElementById("hudTime").textContent = `${snap.time.toFixed(2)} s`;

    const badge = document.getElementById("phaseBadge");
    badge.className = "badge";
    if (snap.phase === "toppled") {
      badge.textContent = snap.toppleReason || "TOPPLED";
      badge.classList.add("toppled");
    } else if (snap.phase === "face" || snap.phase === "edge") {
      badge.textContent = `LAUNCH · ${snap.phase.toUpperCase()}`;
      badge.classList.add("launching");
    } else {
      badge.textContent = snap.saturated ? "HIGH LOAD · RECOVERING" : "VERTEX BALANCE";
    }

    for (let j = 0; j < 3; j++) {
      const sp = snap.wheelSpeeds[j];
      const drv = snap.drives[j];
      document.getElementById(`w${j + 1}Val`).textContent = `${sp.toFixed(1)} rad/s · ${drv.toFixed(2)} N·m`;
      const pct = Math.min(50, (Math.abs(sp) / MAX_SPEED) * 50);
      const bar = document.getElementById(`w${j + 1}Bar`);
      if (sp >= 0) {
        bar.style.left = "50%";
        bar.style.width = `${pct.toFixed(1)}%`;
      } else {
        bar.style.left = `${(50 - pct).toFixed(1)}%`;
        bar.style.width = `${pct.toFixed(1)}%`;
      }
    }
  }

  // Pointer interactions: direct slingshot on cube vs camera orbit
  stage.addEventListener("pointerdown", (e) => {
    stage.focus();
    const rect = stage.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    const dist = Math.hypot(x - cubeScreenCenter[0], y - cubeScreenCenter[1]);
    stage.setPointerCapture(e.pointerId);
    if (e.button === 0 && !e.altKey && !e.shiftKey && dist <= cubeHitRadius) {
      dragMode = "slingshot";
      slingshotStart = [x, y];
      slingshotCurr = [x, y];
    } else {
      dragMode = "orbit";
    }
    stage.classList.add("dragging");
  });

  stage.addEventListener("pointermove", (e) => {
    const rect = stage.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    if (dragMode === "slingshot") {
      slingshotCurr = [x, y];
    } else if (dragMode === "orbit") {
      cam.yaw -= e.movementX * 0.008;
      cam.pitch = Math.max(0.06, Math.min(1.45, cam.pitch + e.movementY * 0.008));
    } else {
      const dist = Math.hypot(x - cubeScreenCenter[0], y - cubeScreenCenter[1]);
      hoverCube = dist <= cubeHitRadius;
      stage.classList.toggle("cube-hover", hoverCube);
    }
  });

  function finishPointer() {
    if (dragMode === "slingshot" && slingshotStart && slingshotCurr) {
      const dx = slingshotCurr[0] - slingshotStart[0];
      const dy = slingshotCurr[1] - slingshotStart[1];
      const pxLen = Math.hypot(dx, dy);
      if (pxLen > 8) {
        const mag = Math.min(11.0, pxLen * 0.042);
        const basis = cameraBasis();
        const pushDir = screenDeltaToFloorPush(dx, dy, basis);
        const pNorm = Math.hypot(pushDir[0], pushDir[1]) || 1;
        const unitPush = [pushDir[0] / pNorm, pushDir[1] / pNorm, 0];
        const kick = vScale(vCross([0, 0, 1], unitPush), mag);
        injectKick(kick);
      }
    }
    dragMode = null;
    slingshotStart = null;
    slingshotCurr = null;
    stage.classList.remove("dragging");
  }

  stage.addEventListener("pointerup", finishPointer);
  stage.addEventListener("pointercancel", finishPointer);
  stage.addEventListener("wheel", (e) => {
    e.preventDefault();
    cam.radius = Math.max(0.38, Math.min(1.15, cam.radius * Math.exp(e.deltaY * 0.0008)));
  }, { passive: false });

  window.addEventListener("keydown", (e) => {
    if (e.key === "r" || e.key === "R") {
      Object.assign(cam, defaultCam);
      return;
    }
    if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "KeyW", "KeyA", "KeyS", "KeyD"].includes(e.code)) {
      if (document.activeElement?.tagName !== "INPUT") e.preventDefault();
      keysHeld.add(e.code);
    }
  });
  window.addEventListener("keyup", (e) => keysHeld.delete(e.code));
  window.addEventListener("blur", () => {
    keysHeld.clear();
    pushBtnsHeld.clear();
  });

  // UI bindings
  document.getElementById("btnCamReset").onclick = () => Object.assign(cam, defaultCam);
  document.querySelectorAll("[data-kick]").forEach((btn) => {
    btn.onclick = () => fireAngleKick(Number(btn.dataset.kick));
  });

  const kickSlider = document.getElementById("kickSlider");
  const kickLabel = document.getElementById("kickLabel");
  kickSlider.oninput = () => {
    kickLabel.textContent = `${Number(kickSlider.value).toFixed(2)} rad/s`;
  };
  document.getElementById("btnCustomKick").onclick = () => fireAngleKick(Number(kickSlider.value));
  document.getElementById("btnRandomGust").onclick = () => {
    fireAngleKick(1.5 + Math.random() * 5.0);
  };

  document.querySelectorAll("[data-push]").forEach((btn) => {
    const dir = btn.dataset.push;
    const stop = () => pushBtnsHeld.delete(dir);
    btn.addEventListener("pointerdown", (e) => { e.preventDefault(); pushBtnsHeld.add(dir); });
    btn.addEventListener("pointerup", stop);
    btn.addEventListener("pointerleave", stop);
    btn.addEventListener("pointercancel", stop);
  });

  document.getElementById("btnReset").onclick = () => {
    sim.resetUpright();
    history.length = 0;
    kickMarks.length = 0;
  };
  document.getElementById("btnLaunch").onclick = () => {
    sim.startLaunch();
    history.length = 0;
    kickMarks.length = 0;
  };
  document.getElementById("btnPause").onclick = (e) => {
    paused = !paused;
    e.target.textContent = paused ? "Resume" : "Pause";
  };
  document.getElementById("btnClearTrace").onclick = () => {
    history.length = 0;
    kickMarks.length = 0;
  };
  document.querySelectorAll("[data-speed]").forEach((btn) => {
    btn.onclick = () => {
      simSpeed = Number(btn.dataset.speed);
      document.querySelectorAll("[data-speed]").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
    };
  });

  document.getElementById("chkStabilizer").onchange = (e) => {
    sim.stabilizer = e.target.checked;
  };
  document.getElementById("chkUnload").onchange = (e) => {
    sim.unload = e.target.checked;
  };
  document.getElementById("chkTilted").onchange = (e) => {
    sim.setTilted(e.target.checked);
  };

  // Main 60 FPS animation loop
  let lastTs = null;
  function loop(ts) {
    if (lastTs === null) lastTs = ts;
    const realDt = Math.min(0.035, (ts - lastTs) / 1000);
    lastTs = ts;

    const pushInfo = getContinuousPush();
    if (!paused) {
      sim.step(realDt * simSpeed, pushInfo.torque);
      const snap = sim.snapshot();
      history.push({
        t: snap.time,
        tilt: snap.tiltDeg,
        wheels: snap.wheelSpeeds,
      });
      while (history.length > 1 && snap.time - history[0].t > maxHistSeconds) {
        history.shift();
      }
      drawStage(snap, pushInfo);
      drawScope();
      updateHUD(snap);
    } else {
      const snap = sim.snapshot();
      drawStage(snap, pushInfo);
      drawScope();
      updateHUD(snap);
    }
    requestAnimationFrame(loop);
  }

  requestAnimationFrame(loop);
})();
