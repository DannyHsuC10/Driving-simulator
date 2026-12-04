import { loadPyodide } from 'https://cdn.jsdelivr.net/pyodide/v0.28.3/full/pyodide.mjs';

let physics;
let timer;
let period;
let deadline;

function publish(state) {
  self.postMessage({ state });
  if (!state.running) {
    clearTimeout(timer);
    timer = undefined;
  }
}

function tick() {
  try {
    publish(JSON.parse(physics.advance()));
    if (timer !== undefined) {
      const now = performance.now();
      deadline = Math.max(deadline + period, now - 120);
      timer = setTimeout(tick, Math.max(0, deadline - now));
    }
  } catch (error) {
    fail(error);
  }
}

function fail(error) {
  clearTimeout(timer);
  timer = undefined;
  physics?.destroy();
  physics = undefined;
  console.error(error);
  self.postMessage({ connectionError: String(error.message).trim().split('\n').at(-1) });
}

self.onmessage = ({ data }) => {
  if (!physics) return;
  try {
    const { state, setup } = JSON.parse(physics.exchange(JSON.stringify(data)));
    if (setup) self.postMessage({ setup: { command: data.action, result: setup } });
    if (data.action) publish(state);
    if (state.running && timer === undefined) {
      deadline = performance.now() + period;
      timer = setTimeout(tick, period);
    }
  } catch (error) {
    fail(error);
  }
};

async function initialize() {
  const [pyodide, archive] = await Promise.all([
    loadPyodide(),
    fetch('./physics.zip').then((response) => {
      if (!response.ok) throw new Error(`physics.zip — HTTP ${response.status}`);
      return response.arrayBuffer();
    }),
  ]);
  const wheel = (name) => new URL(`./wheels/${name}`, import.meta.url).href;
  await pyodide.loadPackage([
    'numpy',
    wheel('et_xmlfile-2.0.0-py3-none-any.whl'),
    wheel('openpyxl-3.1.5-py2.py3-none-any.whl'),
  ]);
  pyodide.unpackArchive(archive, 'zip', { extractDir: '/lp03' });
  physics = pyodide.runPython(`
import sys
sys.path[:0] = ["/lp03", "/lp03/LP03LibreCorsa"]
from pages_physics import BrowserPhysics
BrowserPhysics()
`);
  period = physics.period_ms;
  publish(JSON.parse(physics.advance()));
}

initialize().catch(fail);
