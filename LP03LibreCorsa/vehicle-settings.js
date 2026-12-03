const element = (id) => document.getElementById(id);
const NOTE = 'Applying changes returns the car to the start.';

export function englishError(message, fallback) {
  if (message && !/\p{Script=Han}/u.test(message)) return message;
  if (message) console.error(message);
  return fallback;
}

export function vehicleSetupPanel(groups, corners, send) {
  const toggle = element('vehicle-settings');
  const dialog = element('setup-panel');
  const close = element('setup-close');
  const form = element('setup-form');
  const apply = element('setup-apply');
  const status = element('setup-status');
  const fields = new Map();
  let loading = false;
  let applying = false;
  let resume = false;
  let available = false;
  let ready = false;

  function addInput(container, spec, title) {
    const label = document.createElement('label');
    label.className = 'setup-field';
    const caption = document.createElement('span');
    caption.textContent = title;
    if (spec.count === 4) caption.className = 'setup-wheel-label';
    const input = document.createElement('input');
    input.type = spec.count ? 'number' : 'checkbox';
    if (spec.count) {
      input.required = true;
      input.step = 'any';
      if (spec.min !== null) input.min = spec.min;
      if (spec.max !== null) input.max = spec.max;
    }
    label.append(caption, input);
    container.append(label);
    return input;
  }

  for (const group of groups) {
    const section = document.createElement('fieldset');
    const legend = document.createElement('legend');
    legend.textContent = group.title;
    section.append(legend);
    for (const spec of group.fields) {
      if (spec.count === 4) {
        const wheelGroup = document.createElement('fieldset');
        const name = document.createElement('legend');
        name.textContent = spec.label;
        wheelGroup.append(name);
        fields.set(spec.id, corners.map((corner) => addInput(wheelGroup, spec, corner)));
        section.append(wheelGroup);
      } else {
        fields.set(spec.id, [addInput(section, spec, spec.label)]);
      }
    }
    element('setup-fields').append(section);
  }

  function updateButtons() {
    toggle.disabled = !available || loading || applying;
    close.disabled = applying;
    apply.disabled = !available || !ready || applying;
    for (const inputs of fields.values()) {
      for (const input of inputs) input.disabled = apply.disabled;
    }
  }

  toggle.hidden = false;
  toggle.onclick = () => {
    loading = true;
    ready = false;
    resume = false;
    status.textContent = 'Loading vehicle settings…';
    toggle.setAttribute('aria-expanded', 'true');
    dialog.showModal();
    updateButtons();
    send('open_setup');
  };
  close.onclick = () => dialog.close();
  dialog.addEventListener('cancel', (event) => { if (applying) event.preventDefault(); });
  dialog.addEventListener('close', () => {
    toggle.setAttribute('aria-expanded', 'false');
    if (resume) {
      resume = false;
      if (document.hasFocus() && !document.hidden) send('start');
    }
    if (!toggle.disabled) toggle.focus();
  });
  form.onsubmit = (event) => {
    event.preventDefault();
    if (apply.disabled) return;
    const values = Object.fromEntries([...fields.entries()].map(([name, inputs]) => {
      const read = (input) => input.type === 'checkbox' ? input.checked : input.valueAsNumber;
      return [name, inputs.length === 1 ? read(inputs[0]) : inputs.map(read)];
    }));
    applying = true;
    status.textContent = 'Applying changes…';
    updateButtons();
    send('apply_setup', values);
  };

  return {
    isOpen: () => dialog.open,
    setAvailable(value) {
      if (value === available) return;
      available = value;
      updateButtons();
    },
    finish(command, result) {
      loading = applying = false;
      if (command === 'open_setup') ready = !result.error;
      updateButtons();
      if (result.error) {
        status.textContent = englishError(result.error, 'Could not apply vehicle settings. Check the values and try again.');
        return;
      }
      for (const [name, inputs] of fields) {
        const value = result.values[name];
        inputs.forEach((input, i) => {
          if (input.type === 'checkbox') input.checked = value;
          else input.value = Array.isArray(value) ? value[i] : value;
        });
      }
      if (command === 'open_setup') {
        resume = result.wasRunning && dialog.open;
        if (!dialog.open) {
          toggle.focus();
          if (result.wasRunning && document.hasFocus() && !document.hidden) send('start');
        }
        status.textContent = NOTE;
      } else {
        resume = false;
        status.textContent = 'Settings applied. The car is back at the start.';
      }
    },
  };
}
