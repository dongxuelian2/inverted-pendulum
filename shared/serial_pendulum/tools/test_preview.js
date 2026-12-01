"use strict";
const { test } = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { makePreview } = require("./make_preview.js");
const samples = require("./preview-samples.json");
const root = path.resolve(__dirname, "../../..");
const names = ["", "single-cart-pole", "double-serial-pendulum", "triple-serial-pendulum"];

for (const n of [1, 2, 3]) {
  test(`order ${n}: reproducible rigid-link spline animation`, () => {
    const svg = makePreview(samples[n]);
    assert.equal(svg, fs.readFileSync(path.join(root, "studies", names[n], "serial-animation.svg"), "utf8"));
    assert.doesNotMatch(svg, /calcMode="discrete"/);
    const transforms = [...svg.matchAll(/<animateTransform ([^>]+)\/>/g)];
    assert.equal(transforms.length, 2*n+1);
    assert.equal(transforms.filter(m => m[1].includes('type="rotate"')).length, 2*n);
    for (const [, attrs] of transforms) {
      const read = key => attrs.match(new RegExp(key + '="([^"]+)"'))[1].split(";");
      const times = read("keyTimes").map(Number);
      assert.equal(times[0], 0);
      assert.equal(times.at(-1), 1);
      assert.ok(times.every((v, i) => i === 0 || v > times[i-1]));
      assert.equal(read("values").length, times.length);
      assert.equal(read("keySplines").length, times.length-1);
      for (const spline of read("keySplines")) {
        assert.ok(spline.split(" ").map(Number).every(v => v >= 0 && v <= 1));
      }
    }
  });
}
