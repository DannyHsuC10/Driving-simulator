// Keep input updates and snapshots flowing while the main thread draws WebGL.
const client = crypto.randomUUID();
const neutralGamepad = [0, 0, 0];
let keys = [];
let gamepad = neutralGamepad;
const commands = [];
let running = false;
let timer;
let inFlight = false;
let urgent = false;
const snapshots = new EventSource(`./live-stream?client=${encodeURIComponent(client)}`);

snapshots.onmessage = ({ data }) => {
  const state = JSON.parse(data);
  running = state.running && !state.occupied;
  self.postMessage({ state });
};
snapshots.onerror = () => {
  keys = [];
  gamepad = neutralGamepad;
  commands.push({ name: 'pause' });
  self.postMessage({ connectionError: 'Waiting for physics updates' });
};

self.onmessage = ({ data }) => {
  keys = data.keys;
  gamepad = data.gamepad;
  if (data.action) commands.push({ name: data.action, values: data.values });
  urgent = true;
  if (!inFlight) {
    clearTimeout(timer);
    poll();
  }
};

async function poll() {
  const start = performance.now();
  inFlight = true;
  urgent = false;
  const command = commands.shift();
  const setup = command?.name === 'open_setup' || command?.name === 'apply_setup';
  let failed = false;
  try {
    const response = await fetch('./live', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json', 'X-LP03-Control': '1' },
      body: JSON.stringify({ client, action: command?.name ?? null, keys, gamepad, values: command?.values }),
      signal: AbortSignal.timeout(setup ? 6000 : 1700),
    });
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const result = await response.json();
    if (setup) self.postMessage({ setup: { command: command.name, result: result.setup } });
  } catch (error) {
    failed = true;
    keys = [];
    gamepad = neutralGamepad;
    for (const pending of [command, ...commands]) {
      if (pending?.name === 'open_setup' || pending?.name === 'apply_setup') {
        self.postMessage({ setup: { command: pending.name, result: { error: 'Connection lost. Reopen Vehicle Setup to try again.' } } });
      }
    }
    commands.splice(0, commands.length, { name: 'pause' });
    running = false;
    self.postMessage({ connectionError: error.message });
  }
  inFlight = false;
  const interval = running ? 100 : 180;
  const delay = urgent || commands.length ? 0 : Math.max(0, interval - (performance.now() - start));
  timer = setTimeout(poll, failed ? 180 : delay);
}

poll();
