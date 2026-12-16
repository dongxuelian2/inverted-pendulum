"use strict";
const fs = require("node:fs");

function makePreview(cases) {
  const order = cases[0].length.length;
  if (cases.length !== 2 || cases[0].base !== "fixed" || cases[1].base !== "cart" ||
      cases.some(c => c.length.length !== order || c.duration !== 4 || c.t.length !== c.z.length))
    throw new Error("Expected matched fixed/cart four-second experiments");

  const duration = 5.2;
  const scale = order === 3 ? 68 : 77;
  const colors = ["#60a5fa", "#34d399", "#fbbf24"];
  const fmt = (x, d = 5) => String(+x.toFixed(d));

  // Shape-preserving cubic Hermite interpolation, expressed as SMIL Bezier splines.
  function channel(t, v, type) {
    const h = t.slice(1).map((x, i) => x - t[i]);
    if (h.some(x => x <= 0) || t[0] !== 0 || t.at(-1) !== 4) throw new Error("Invalid sample times");
    const s = h.map((x, i) => (v[i + 1] - v[i]) / x), m = Array(v.length).fill(0);
    for (let i = 1; i < v.length - 1; i++) {
      if (s[i - 1] * s[i] > 0) {
        const w1 = 2 * h[i] + h[i - 1], w2 = h[i] + 2 * h[i - 1];
        m[i] = (w1 + w2) / (w1 / s[i - 1] + w2 / s[i]);
      }
    }
    const clamp = x => Math.max(0, Math.min(1, x));
    const splines = s.map((x, i) => x === 0 ? "0.33333 0.33333 0.66667 0.66667" :
      `0.33333 ${fmt(clamp(m[i] / (3 * x)))} 0.66667 ${fmt(clamp(1 - m[i + 1] / (3 * x)))}`);
    splines.push("0.33333 0.33333 0.66667 0.66667");
    const values = [...v, v.at(-1)].map(x => type === "translate" ? `${fmt(x, 4)} 0` : fmt(x, 4)).join(";");
    return `<animateTransform attributeName="transform" type="${type}" values="${values}" keyTimes="${[...t.map(x => fmt(x / duration, 8)), "1"].join(";")}" keySplines="${splines.join(";")}" calcMode="spline" dur="${duration}s" repeatCount="indefinite"/>`;
  }

  function takeSamples(c) {
    // Keep the original sparse samples. Dense solver exports are sampled at 60 Hz.
    if (c.t.length <= 241 && c.t.at(-1) === 4) return { t: c.t, z: c.z };
    if (c.t[0] !== 0 || c.t.at(-1) < 4) throw new Error("Missing swing trajectory");
    let i = 0;
    const t = Array.from({ length: 241 }, (_, j) => j / 60);
    const z = t.map(x => {
      while (i + 1 < c.t.length - 1 && c.t[i + 1] < x) i++;
      const a = (x - c.t[i]) / (c.t[i + 1] - c.t[i]);
      return c.z[i].map((v, j) => v + a * (c.z[i + 1][j] - v));
    });
    return { t, z };
  }

  function chain(c, center, cy) {
    const { t, z } = takeSamples(c), cart = c.base === "cart", off = +cart;
    const totalLen = c.length.reduce((a, b) => a + b, 0) * scale;
    const refTop = Math.max(54, cy - totalLen - 10);
    const refBot = Math.min(284, cy + totalLen + 6);
    const kt = [...t.map(x => fmt(x / duration, 5)), "1"].join(";");

    let support = `<path d="M${center} ${fmt(refTop, 1)}V${fmt(refBot, 1)}" stroke="#334155" stroke-width="1" stroke-dasharray="3 5"/>`;
    if (cart) {
      const xs = z.map(q => center + q[0] * scale);
      const rL = Math.min(center - 90, Math.min(...xs) - 30);
      const rR = Math.max(center + 90, Math.max(...xs) + 30);
      support += `<path d="M${fmt(rL, 1)} ${cy}H${fmt(rR, 1)}M${fmt(rL, 1)} ${cy - 5}v10M${fmt(rR, 1)} ${cy - 5}v10" stroke="#475569" stroke-width="1.4" fill="none"/>`;
    } else {
      support += `<path d="M${center - 16} ${cy + 16}L${center - 7} ${cy}H${center + 7}L${center + 16} ${cy + 16}Z" fill="#1e293b" stroke="#64748b" stroke-width="1.3"/>` +
        `<path d="M${center - 22} ${cy + 16}H${center + 22}" stroke="#64748b" stroke-width="1.6" stroke-linecap="round"/>`;
    }

    let out = `${support}<g transform="translate(${center} ${cy})"><g>`;
    if (cart) {
      const xs = z.map(q => q[0]);
      const vx = xs.map((_, idx) => {
        const im = Math.max(0, idx - 1), ip = Math.min(xs.length - 1, idx + 1);
        return (xs[ip] - xs[im]) / ((t[ip] - t[im]) || 1);
      });
      const ax = vx.map((_, idx) => {
        const im = Math.max(0, idx - 1), ip = Math.min(vx.length - 1, idx + 1);
        return (vx[ip] - vx[im]) / ((t[ip] - t[im]) || 1);
      });
      const tips = ax.map(a => Math.max(-36, Math.min(36, a * 4.5)));
      tips.push(tips.at(-1));
      const headPaths = tips.map(tip => {
        if (Math.abs(tip) < 3) return `M${fmt(tip, 1)} 16h0`;
        const s = tip > 0 ? 1 : -1;
        return `M${fmt(tip - 4.5 * s, 1)} 12.8L${fmt(tip, 1)} 16L${fmt(tip - 4.5 * s, 1)} 19.2`;
      });
      out += channel(t, z.map(q => q[0] * scale), "translate") +
        `<rect x="-15" y="-7.5" width="30" height="15" rx="3.5" fill="#94a3b8"/>` +
        `<line x1="0" y1="16" x2="${fmt(tips[0], 1)}" y2="16" stroke="#38bdf8" stroke-width="2" stroke-linecap="round">` +
        `<animate attributeName="x2" values="${tips.map(v => fmt(v, 1)).join(";")}" keyTimes="${kt}" dur="${duration}s" repeatCount="indefinite"/></line>` +
        `<path d="${headPaths[0]}" fill="none" stroke="#38bdf8" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">` +
        `<animate attributeName="d" values="${headPaths.join(";")}" keyTimes="${kt}" dur="${duration}s" repeatCount="indefinite"/></path>`;
    }

    for (let j = 0; j < order; j++) {
      const l = fmt(c.length[j] * scale, 4);
      const angles = z.map(q => -(q[off + j] - (j ? q[off + j - 1] : 0)) * 180 / Math.PI);
      const isMotorHub = j === 0 && !cart;
      const joint = isMotorHub
        ? `<circle r="5" fill="#0b1220" stroke="#38bdf8" stroke-width="2"/><circle r="2" fill="#38bdf8"/>`
        : `<circle r="4.2" fill="#0b1220" stroke="#e5e7eb" stroke-width="1.8"/>`;
      out += `<g>${channel(t, angles, "rotate")}` +
        `<line x1="0" y1="0" x2="0" y2="${l}" stroke="${colors[j]}" stroke-width="6" stroke-linecap="round"/>` +
        `${joint}<g transform="translate(0 ${l})">`;
    }
    return out + `<circle r="4" fill="#e5e7eb"/>` + "</g></g>".repeat(order) + "</g></g>";
  }

  const fixedSub = order === 1 ? "Base motor" : "Base motor · passive pins";
  const cartSub = `Sliding cart · passive joint${order > 1 ? "s" : ""}`;
  const activeEnd = fmt(4 / duration, 6);

  return `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 330" role="img" aria-label="Synchronized interpolated ${order}-link swing-up">` +
    `<rect width="800" height="330" rx="12" fill="#0b1220"/>` +
    `<g fill="#e5e7eb" font-family="system-ui,sans-serif">` +
    `<text x="185" y="25" text-anchor="middle" font-size="16" font-weight="600">Fixed base</text>` +
    `<text x="185" y="42" text-anchor="middle" font-size="11.5" fill="#94a3b8">${fixedSub}</text>` +
    `<text x="545" y="25" text-anchor="middle" font-size="16" font-weight="600">Cart base</text>` +
    `<text x="545" y="42" text-anchor="middle" font-size="11.5" fill="#94a3b8">${cartSub}</text>` +
    `</g>` +
    `<line x1="370" y1="54" x2="370" y2="286" stroke="#1e293b" stroke-width="1"/>` +
    `<g><animate attributeName="opacity" values="0;1;1;0" keyTimes="0;0.025;0.966;1" dur="${duration}s" repeatCount="indefinite"/>` +
    `${chain(cases[0], 185, 170)}${chain(cases[1], 545, 170)}</g>` +
    `<g font-family="system-ui,sans-serif" font-size="10.5">` +
    `<rect x="40" y="302" width="720" height="3" rx="1.5" fill="#1e293b"/>` +
    `<rect x="40" y="302" width="0" height="3" rx="1.5" fill="#38bdf8">` +
    `<animate attributeName="width" values="0;720;720" keyTimes="0;${activeEnd};1" dur="${duration}s" repeatCount="indefinite"/></rect>` +
    `<line x1="400" y1="298" x2="400" y2="309" stroke="#64748b" stroke-width="1.2"/>` +
    `<text x="40" y="321" fill="#64748b">0 s</text>` +
    `<text x="400" y="321" text-anchor="middle" fill="#94a3b8">2.0 s impulse</text>` +
    `<text x="760" y="321" text-anchor="end" fill="#64748b">4 s · common scale</text>` +
    `</g></svg>\n`;
}

module.exports = { makePreview };
if (require.main === module) {
  const [, , input, output] = process.argv;
  if (!input || !output) throw new Error("Usage: node make_preview.js INPUT.json OUTPUT.svg");
  fs.writeFileSync(output, makePreview(JSON.parse(fs.readFileSync(input, "utf8"))));
}
