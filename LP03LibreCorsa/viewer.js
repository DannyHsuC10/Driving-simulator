import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { configureRenderer, createGoldenHourEnvironment } from './golden-hour.js';
import { englishError, vehicleSetupPanel } from './vehicle-settings.js';

const element = (id) => document.getElementById(id);
const degrees = THREE.MathUtils.degToRad;
const axisX = new THREE.Vector3(1, 0, 0);
const axisY = new THREE.Vector3(0, 1, 0);
const axisZ = new THREE.Vector3(0, 0, 1);
const cadToWorld = new THREE.Matrix4().set(0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1);

async function getJson(path) {
  const response = await fetch(path);
  if (!response.ok) throw new Error(`${path} — HTTP ${response.status}`);
  return response.json();
}

function surface(color, roughness, metalness = 0) {
  return new THREE.MeshStandardMaterial({ color, roughness, metalness });
}

function grainTexture() {
  const size = 128;
  const data = new Uint8Array(size * size * 4);
  let seed = 73;
  for (let i = 0; i < data.length; i += 4) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const value = 164 + (seed >>> 26);
    data.set([value, value, value, 255], i);
  }
  const map = new THREE.DataTexture(data, size, size);
  map.wrapS = map.wrapT = THREE.RepeatWrapping;
  map.magFilter = THREE.LinearFilter;
  map.minFilter = THREE.LinearMipmapLinearFilter;
  map.generateMipmaps = true;
  map.needsUpdate = true;
  return map;
}

function strip(track, leftFraction, rightFraction, height, material) {
  const vertices = [];
  const uv = [];
  const indices = [];
  for (let i = 0; i < track.left.length; i++) {
    const [lx, ly] = track.left[i];
    const [rx, ry] = track.right[i];
    for (const fraction of [leftFraction, rightFraction]) {
      const x = THREE.MathUtils.lerp(lx, rx, fraction);
      const y = THREE.MathUtils.lerp(ly, ry, fraction);
      vertices.push(y, height, x);
      uv.push(y / 3, x / 3);
    }
    if (i > 0) {
      const b = 2 * i;
      indices.push(b - 2, b - 1, b, b, b - 1, b + 1);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(vertices, 3));
  geometry.setAttribute('uv', new THREE.Float32BufferAttribute(uv, 2));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  const mesh = new THREE.Mesh(geometry, material);
  mesh.receiveShadow = true;
  return mesh;
}

function addCourse(scene, track) {
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(3000, 3000), surface(0x7d8751, 1));
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = -0.024;
  ground.receiveShadow = true;
  scene.add(ground);

  const asphalt = surface(0x555458, 0.96);
  asphalt.map = grainTexture();
  const paint = surface(0xece8d7, 0.87);
  scene.add(strip(track, 0, 1, 0, asphalt),
    strip(track, 0.015, 0.033, 0.003, paint),
    strip(track, 0.967, 0.985, 0.003, paint));

  const stations = [];
  let distance = 3;
  for (let i = 1; i < track.center.length; i++) {
    distance += Math.hypot(track.center[i][0] - track.center[i - 1][0],
      track.center[i][1] - track.center[i - 1][1]);
    if (distance < 3) continue;
    distance -= 3;
    for (const side of [track.left, track.right]) stations.push(side[i]);
  }
  for (const [top, bottom, height, y, color] of [
    [0.016, 0.122, 0.28, 0.15, 0xef601a],
    [0.053, 0.077, 0.062, 0.17, 0xf2eee2],
  ]) {
    const cones = new THREE.InstancedMesh(
      new THREE.CylinderGeometry(top, bottom, height, 9), surface(color, 0.72), stations.length,
    );
    stations.forEach(([x, z], i) => cones.setMatrixAt(i, new THREE.Matrix4().makeTranslation(z, y, x)));
    cones.castShadow = true;
    cones.receiveShadow = true;
    scene.add(cones);
  }
  const [lx, ly] = track.left[0];
  const [rx, ry] = track.right[0];
  const line = new THREE.Mesh(new THREE.PlaneGeometry(Math.hypot(rx - lx, ry - ly), 0.21), paint);
  line.rotation.set(-Math.PI / 2, 0, Math.atan2(rx - lx, ry - ly));
  line.position.set((ly + ry) / 2, 0.005, (lx + rx) / 2);
  line.receiveShadow = true;
  scene.add(line);
}

function carMesh(geometry, material) {
  const mesh = new THREE.Mesh(geometry, material);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

async function loadPart(loader, name, pivot, material) {
  const geometry = await loader.loadAsync(`./mesh/${name}.stl`);
  geometry.scale(0.001, 0.001, 0.001);
  geometry.translate(-pivot[0], -pivot[1], -pivot[2]);
  geometry.applyMatrix4(cadToWorld);
  geometry.computeVertexNormals();
  return carMesh(geometry, material);
}

function demoCar(settings, paint, rubber) {
  const body = new THREE.Group();
  const [front, side] = settings.axles[0];
  const [rear] = settings.axles[2];
  const chassis = carMesh(new THREE.BoxGeometry(side * 1.6, 0.22, front - rear + 0.65), paint);
  chassis.position.z = (front + rear) / 2;
  const cockpit = carMesh(new THREE.BoxGeometry(side * 0.95, 0.24, 0.72), surface(0x283746, 0.35));
  cockpit.position.set(0, 0.21, -0.18);
  body.add(chassis, cockpit);

  const rim = surface(0xaab0b5, 0.38, 0.65);
  const wheels = settings.radii.map((radius) => {
    const wheel = new THREE.Group();
    const tire = new THREE.CylinderGeometry(radius, radius, 0.16, 32);
    tire.rotateZ(Math.PI / 2);
    wheel.add(carMesh(tire, rubber));
    wheel.add(carMesh(new THREE.BoxGeometry(0.17, radius * 1.05, 0.05), rim));
    wheel.add(carMesh(new THREE.BoxGeometry(0.17, 0.05, radius * 1.05), rim));
    return wheel;
  });
  return [body, ...wheels];
}

async function addCar(scene, settings) {
  const paint = surface(0xb81c27, 0.38, 0.35);
  const rubber = surface(0x23252a, 0.87);
  const mesh = settings.mesh;
  const loader = mesh && new STLLoader();
  const [body, ...wheels] = mesh ? await Promise.all([
    loadPart(loader, 'body', mesh.reference, paint),
    ...settings.corners.map((corner, i) =>
      loadPart(loader, `wheel_${corner.toLowerCase()}`, mesh.stlHubs[i], rubber)),
  ]) : demoCar(settings, paint, rubber);
  scene.add(body, ...wheels);
  return { body, wheels };
}

function interpolate(frames, time, yawColumn) {
  if (frames.length === 1) return frames[0];
  let low = 0;
  let high = frames.length - 1;
  while (high - low > 1) {
    const middle = Math.floor((low + high) / 2);
    if (frames[middle][0] <= time) low = middle;
    else high = middle;
  }
  const a = frames[low];
  const b = frames[high];
  const fraction = THREE.MathUtils.clamp((time - a[0]) / (b[0] - a[0]), 0, 1);
  return a.map((value, i) => {
    const delta = i === yawColumn ? THREE.MathUtils.euclideanModulo(b[i] - value + 180, 360) - 180 : b[i] - value;
    return value + fraction * delta;
  });
}

function liveControls(settings, onState) {
  const button = element('drive');
  const reset = element('reset');
  const status = element('live-status');
  const gamepadStatus = element('gamepad-status');
  const browserPhysics = settings.physics === 'browser';
  const worker = new Worker(browserPhysics ? './pages-worker.js' : './live-transport.js', { type: 'module' });
  if (browserPhysics) status.textContent = 'Loading the physics engine…';
  const keys = new Set();
  const bindings = {
    KeyW: 'w', KeyA: 'a', KeyS: 's', KeyD: 'd',
    ArrowUp: 'up', ArrowLeft: 'left', ArrowDown: 'down', ArrowRight: 'right',
  };
  const neutralGamepad = [0, 0, 0];
  let gamepad = neutralGamepad;
  let lastGamepadRead = -Infinity;
  let running = false;
  const send = (action = null, values) => worker.postMessage({ action, values, keys: [...keys], gamepad });
  const clearInput = (action, values) => {
    keys.clear();
    gamepad = neutralGamepad;
    send(action, values);
  };
  const panel = vehicleSetupPanel(settings.setup, settings.corners, clearInput);
  const release = () => clearInput('pause');
  window.addEventListener('keydown', (event) => {
    const key = bindings[event.code];
    if (!running || panel.isOpen() || event.altKey || event.ctrlKey || event.metaKey
      || event.target instanceof HTMLSelectElement || !key) return;
    event.preventDefault();
    if (!keys.has(key) && !event.repeat) {
      keys.add(key);
      send();
    }
  });
  window.addEventListener('keyup', (event) => { if (keys.delete(bindings[event.code])) send(); });
  window.addEventListener('blur', release);
  document.addEventListener('visibilitychange', () => { if (document.hidden) release(); });
  element('scene').addEventListener('webglcontextlost', release);
  window.addEventListener('pagehide', () => worker.terminate());
  window.addEventListener('pageshow', (event) => { if (event.persisted) window.location.reload(); });
  button.onclick = () => clearInput(running ? 'pause' : 'start');
  reset.onclick = () => clearInput('reset');
  const showError = (message) => {
    keys.clear();
    gamepad = neutralGamepad;
    running = false;
    button.disabled = reset.disabled = true;
    panel.setAvailable(false);
    const detail = englishError(message, 'Reload the page to try again.');
    status.textContent = `${browserPhysics ? 'Physics engine error' : 'Connection lost'} · ${detail}`;
  };
  worker.onerror = (event) => showError(event.message);
  worker.onmessage = ({ data: { state, connectionError, setup } }) => {
    if (setup) {
      panel.finish(setup.command, setup.result);
      return;
    }
    if (state) {
      running = state.running && !state.occupied;
      button.disabled = state.occupied || Boolean(state.error);
      reset.disabled = state.occupied;
      panel.setAvailable(!state.occupied);
      button.textContent = running ? 'Pause Driving' : 'Start Driving';
      let message = `${running ? 'Driving' : 'Paused'} · ${state.frames.at(-1)[0].toFixed(1)} s`;
      if (state.occupied) message = 'Another tab is controlling the car';
      else if (state.error) message = englishError(state.error, 'The simulation stopped. Reset the car to try again.');
      if (status.textContent !== message) status.textContent = message;
      onState(state);
    } else {
      showError(connectionError);
    }
  };

  return (now) => {
    if (now - lastGamepadRead < 1000 / 30) return;
    lastGamepadRead = now;
    const pads = Array.from(navigator.getGamepads?.() ?? []).filter((pad) => pad?.connected);
    const standardPads = pads.filter((pad) => pad.mapping === 'standard');
    const pad = standardPads.find(({ id }) => /F310|046d.*c21d/i.test(id)) ?? standardPads[0];
    const label = pad ? `Controller connected · ${/F310|046d.*c21d/i.test(pad.id) ? 'Logitech F310' : pad.id}`
      : pads.length ? 'Unsupported controller. Use X mode for the F310.' : 'Press any controller button to connect';
    if (gamepadStatus.textContent !== label) gamepadStatus.textContent = label;

    let next = neutralGamepad;
    if (pad && running && !panel.isOpen() && document.hasFocus() && !document.hidden) {
      // Standard Gamepad layout: left X, left trigger 6, right trigger 7.
      const x = pad.axes[0] ?? 0;
      const steer = -Math.sign(x) * Math.max(0, Math.abs(x) - 0.12) / (1 - 0.12);
      const throttle = pad.buttons[7]?.value ?? 0;
      const brake = pad.buttons[6]?.value ?? 0;
      next = [steer, throttle, brake].map((value) => Math.round(value * 100) / 100);
    }
    if (next.some((value, i) => value !== gamepad[i])) {
      gamepad = next;
      send();
    }
  };
}

async function main() {
  const settings = await getJson('./scene.json');
  const selector = element('vehicle-profile');
  for (const {label, path} of settings.profiles) selector.add(new Option(label, path));
  selector.value = settings.profile;
  selector.hidden = false;
  selector.disabled = settings.profiles.length === 1;
  selector.addEventListener('change', () => window.location.assign(selector.value));
  const live = settings.mode === 'live';
  const frames = live ? null : await getJson('./replay.json');
  const column = Object.fromEntries(settings.channels.map((name, i) => [name, i]));
  const canvas = element('scene');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  configureRenderer(renderer);
  const gl = renderer.getContext();
  const graphicsInfo = gl.getExtension('WEBGL_debug_renderer_info');
  const software = graphicsInfo && /swiftshader|llvmpipe|software/i.test(
    gl.getParameter(graphicsInfo.UNMASKED_RENDERER_WEBGL),
  );
  if (live && software) {
    renderer.shadowMap.enabled = false;
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 0.8));
  }
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(61, 1, 0.1, 1800);
  const environment = createGoldenHourEnvironment(scene, renderer);
  addCourse(scene, settings.track);
  const { body, wheels } = await addCar(scene, settings);
  const wheelOffsets = settings.mesh
    ? settings.mesh.stlHubs.map(([x, y, z]) => {
        const [refX, refY, refZ] = settings.mesh.reference;
        return new THREE.Vector3(y - refY, z - refZ, x - refX);
      })
    : settings.axles.map(([x, y], i) => new THREE.Vector3(y, settings.radii[i] - settings.cgHeight, x));

  element('course').textContent = settings.label;
  const loads = settings.corners.map((corner) => {
    const load = document.createElement('output');
    load.setAttribute('aria-label', `${corner} wheel load`);
    element('loads').append(load);
    return load;
  });
  const seek = element('seek');
  const play = element('play');
  const start = frames?.[0][0] ?? 0;
  const duration = frames ? frames.at(-1)[0] - start : 0;
  const rotation = new THREE.Quaternion();
  const forward = new THREE.Vector3();
  const target = new THREE.Vector3();
  let position = 0;
  let playing = false;
  let dirty = true;
  let last = performance.now();
  let liveState = settings.initialFrame ? { frames: [settings.initialFrame], running: false } : null;
  let received = last;
  let lastDraw = -Infinity;
  let drawnTime = -Infinity;
  let pollGamepad;

  function render(row) {
    const read = (channel) => row[column[channel]];
    const yaw = degrees(read('yaw_deg'));
    body.position.set(read('y_m'), settings.cgHeight + read('heave_mm') / 1000, read('x_m'));
    body.quaternion.setFromAxisAngle(axisY, yaw)
      .multiply(rotation.setFromAxisAngle(axisX, -degrees(read('pitch_deg'))))
      .multiply(rotation.setFromAxisAngle(axisZ, degrees(read('roll_deg'))));
    wheels.forEach((wheel, i) => {
      const corner = settings.corners[i];
      wheel.position.copy(wheelOffsets[i])
        .applyQuaternion(body.quaternion).add(body.position);
      wheel.position.y += read(`${corner}_wheel_travel_mm`) / 1000;
      wheel.quaternion.setFromAxisAngle(axisY, yaw + degrees(read(`${corner}_steer_deg`)))
        .multiply(rotation.setFromAxisAngle(axisX, -read(`${corner}_wheel_spin_rad`)));
      loads[i].textContent = `${corner} ${Math.round(read(`${corner}_fz_n`))} N`;
    });
    element('speed').textContent = (3.6 * read('speed_mps')).toFixed(1);
    element('throttle').value = read('throttle');
    element('brake').value = read('brake');

    forward.set(Math.sin(yaw), 0, Math.cos(yaw));
    const view = element('camera').value;
    const [distance, height, aim] = { chase: [5.2, 2.25, 7], high: [9, 7, 10], top: [0.01, 23, 0] }[view];
    camera.position.copy(body.position).addScaledVector(forward, -distance);
    camera.position.y += height;
    target.copy(body.position).addScaledVector(forward, aim);
    target.y = 0.25;
    camera.lookAt(target);
    environment.update(camera);
    renderer.render(scene, camera);
  }

  function setPlaying(value) {
    playing = value;
    play.textContent = playing ? 'Pause' : 'Play';
    last = performance.now();
    dirty = true;
  }
  if (live) {
    element('replay-controls').hidden = true;
    element('live-controls').hidden = false;
    pollGamepad = liveControls(settings, (state) => {
      if (state.frames.at(-1)[0] !== liveState?.frames.at(-1)[0]) received = performance.now();
      dirty ||= !liveState || state.running !== liveState.running
        || state.revision !== liveState.revision
        || state.frames.at(-1)[0] !== liveState.frames.at(-1)[0];
      liveState = state;
    });
  } else {
    seek.max = duration;
    play.onclick = () => {
      if (position >= duration) position = 0;
      setPlaying(!playing);
    };
    seek.oninput = () => { position = Number(seek.value); dirty = true; };
  }
  element('camera').onchange = () => { dirty = true; };
  new ResizeObserver(() => {
    const { clientWidth: width, clientHeight: height } = canvas;
    if (!width || !height) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    dirty = true;
  }).observe(canvas);
  canvas.addEventListener('webglcontextlost', () => {
    renderer.setAnimationLoop(null);
    element('status').hidden = false;
    element('status').textContent = 'Graphics context lost. Reload the page.';
  });
  renderer.setAnimationLoop((now) => {
    if (live) {
      pollGamepad(now);
      if (!liveState || (software && now - lastDraw < 1000 / 24)) return;
      const pair = liveState.frames;
      const finalTime = pair.at(-1)[0];
      const time = liveState.running ? Math.min(finalTime, pair[0][0] + Math.max(0, now - received) / 1000) : finalTime;
      if (!dirty && time <= drawnTime) return;
      dirty = false;
      lastDraw = now;
      drawnTime = time;
      render(interpolate(pair, time, column.yaw_deg));
      element('status').hidden = true;
      return;
    }
    if (playing) {
      position = Math.min(duration, position + Math.max(0, now - last) / 1000);
      dirty = true;
      if (position >= duration) setPlaying(false);
    }
    last = now;
    if (!dirty) return;
    dirty = false;
    render(interpolate(frames, start + position, column.yaw_deg));
    seek.value = position;
    element('time').textContent = `${position.toFixed(1)} / ${duration.toFixed(1)} s`;
    element('status').hidden = true;
  });
}

main().catch((error) => {
  element('status').textContent = `Could not load the scene. ${englishError(error.message, 'Reload the page to try again.')}`;
  console.error(error);
});
