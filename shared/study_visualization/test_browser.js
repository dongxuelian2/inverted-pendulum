/* Exercise a study's local playback and authenticated-free simulation endpoint. */
"use strict";

const assert = require("node:assert/strict");
const {spawn} = require("node:child_process");
const {createServer} = require("node:net");
const {once} = require("node:events");
const {resolve} = require("node:path");
const {pathToFileURL} = require("node:url");
const {chromium} = require("playwright");

async function unusedPort() {
  const socket = createServer();
  socket.listen(0, "127.0.0.1");
  await once(socket, "listening");
  const port = socket.address().port;
  await new Promise((done) => socket.close(done));
  return port;
}

async function exercise() {
  const browser = await chromium.launch({
    headless: true, executablePath: process.env.PENDULUM_BROWSER_BINARY
  });
  const port = await unusedPort();
  const server = spawn("python", ["server.py", "--port", String(port)], {
    stdio: ["ignore", "pipe", "inherit"],
    env: {...process.env, OPENBLAS_NUM_THREADS:"1"}
  });
  try {
    const [output] = await once(server.stdout, "data");
    const local = output.toString().trim();
    assert.match(local, /^http:\/\/127\.0\.0\.1:\d+\/studies\//);
    const page = await browser.newPage({viewport:{width:414,height:890},reducedMotion:"reduce"});
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    await page.goto(pathToFileURL(resolve("web/index.html")).href);
    await page.locator(".metric").first().waitFor();
    const scenario = page.locator("#scenario");
    assert.ok(await scenario.locator("option").count() >= 4);
    const initial = await scenario.inputValue();
    const different = await scenario.locator("option").evaluateAll(
      options => options.find(o => !o.selected).value);
    await scenario.selectOption(different);
    await page.getByText("Loaded computed replay.").waitFor();
    const scene = page.locator("#scene");
    const original = await scene.evaluate(canvas => canvas.toDataURL());
    await scene.press("ArrowRight");
    await page.waitForFunction(initial => document.getElementById("scene").toDataURL() !== initial, original);
    await page.locator("#timeline").evaluate(input => {
      input.value = "500";
      input.dispatchEvent(new Event("input"));
    });
    await page.waitForFunction(() => parseFloat(document.getElementById("current").textContent) > 1.);
    const width = await page.locator("body").evaluate(body => body.scrollWidth);
    assert.ok(width <= 414, "The narrow layout must fit the viewport.");
    await page.goto(local);
    await page.locator(".metric").first().waitFor();
    await page.locator("#scenario").selectOption(initial);
    await page.locator("#disturbance").evaluate(input => {
      input.value = "-0.10";
      input.dispatchEvent(new Event("input"));
    });
    await page.locator("#run").click();
    await page.getByText("Integration complete.", {exact:true}).waitFor({timeout:120_000});
    assert.deepEqual(errors, []);
  } finally {
    server.kill();
    await browser.close();
  }
}

exercise().catch(error => {
  console.error(error);
  process.exitCode = 1;
});
