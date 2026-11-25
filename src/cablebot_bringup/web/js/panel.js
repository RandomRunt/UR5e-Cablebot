// Layout building blocks: a Group holds related Panels; each Panel can be collapsed
// or maximised, and remembers its collapsed state in localStorage.
const STORE = 'cablebot.dashboard.';

const stored = (key, fallback) => {
  const value = localStorage.getItem(STORE + key);
  return value === null ? fallback : value === 'true';
};

export class Group {
  constructor(parent, { id, title }) {
    this.id = id;
    this.panels = [];
    this.element = document.createElement('section');
    this.element.className = 'group';
    this.element.innerHTML = `
      <header class="group-header">
        <button class="icon toggle" title="Collapse or expand group" aria-expanded="true"></button>
        <h2></h2>
      </header>
      <div class="group-body"></div>`;
    this.element.querySelector('h2').textContent = title;
    this.body = this.element.querySelector('.group-body');
    this.toggleButton = this.element.querySelector('.toggle');
    this.toggleButton.addEventListener('click', () => this.setCollapsed(!this.collapsed));
    parent.appendChild(this.element);
    this.setCollapsed(stored(`group.${id}.collapsed`, false));
  }

  add(panel) {
    this.panels.push(panel);
    this.body.appendChild(panel.element);
    panel.group = this;
    panel.notify();
    return panel;
  }

  setCollapsed(collapsed) {
    this.collapsed = collapsed;
    this.element.classList.toggle('collapsed', collapsed);
    this.toggleButton.setAttribute('aria-expanded', String(!collapsed));
    localStorage.setItem(STORE + `group.${this.id}.collapsed`, collapsed);
    for (const panel of this.panels) panel.notify();
  }
}

export class Panel {
  // size: 'normal' (one grid column) or 'wide' (full group width).
  constructor({ id, title, size = 'normal' }) {
    this.id = id;
    this.group = null;
    this.visibilityListeners = [];
    this.lastVisible = null;
    this.element = document.createElement('article');
    this.element.className = `panel ${size}`;
    this.element.dataset.panel = id;
    this.element.innerHTML = `
      <header class="panel-header">
        <button class="icon toggle" title="Collapse or expand" aria-expanded="true"></button>
        <h3></h3>
        <span class="panel-status"></span>
        <button class="icon maximise" title="Maximise (Esc to restore)">&#x2922;</button>
      </header>
      <div class="panel-body"></div>`;
    this.element.querySelector('h3').textContent = title;
    this.body = this.element.querySelector('.panel-body');
    this.statusElement = this.element.querySelector('.panel-status');
    this.toggleButton = this.element.querySelector('.toggle');
    this.toggleButton.addEventListener('click', () => this.setCollapsed(!this.collapsed));
    this.element.querySelector('.maximise').addEventListener('click', () => this.setMaximised(!this.maximised));
    this.element.addEventListener('restore', () => this.setMaximised(false));
    this.collapsed = stored(`panel.${id}.collapsed`, false);
    this.maximised = false;
    this.applyState();
  }

  setCollapsed(collapsed) {
    this.collapsed = collapsed;
    if (collapsed) this.maximised = false;
    localStorage.setItem(STORE + `panel.${this.id}.collapsed`, collapsed);
    this.applyState();
  }

  setMaximised(maximised) {
    if (maximised) {
      document.querySelectorAll('.panel.maximised').forEach((el) => el !== this.element && el.dispatchEvent(new Event('restore')));
      this.collapsed = false;
    }
    this.maximised = maximised;
    this.applyState();
  }

  applyState() {
    this.element.classList.toggle('collapsed', this.collapsed);
    this.element.classList.toggle('maximised', this.maximised);
    document.body.classList.toggle('has-maximised', !!document.querySelector('.panel.maximised'));
    this.toggleButton.setAttribute('aria-expanded', String(!this.collapsed));
    this.notify();
  }

  get visible() {
    return !this.collapsed && !(this.group && this.group.collapsed);
  }

  // callback(visible) runs whenever the panel is shown or hidden, so expensive
  // views (camera streams, RViz) can stop while hidden.
  onVisibility(callback) {
    this.visibilityListeners.push(callback);
    callback(this.visible);
  }

  notify() {
    const visible = this.visible;
    if (visible === this.lastVisible) return;
    this.lastVisible = visible;
    for (const callback of this.visibilityListeners) callback(visible);
  }

  setStatus(text, tone = '') {
    this.statusElement.textContent = text;
    this.statusElement.dataset.tone = tone;
  }
}

// Escape restores a maximised panel.
document.addEventListener('keydown', (event) => {
  if (event.key === 'Escape') document.querySelectorAll('.panel.maximised').forEach((el) => el.dispatchEvent(new Event('restore')));
});

// Small DOM helpers shared by panels.
export function el(tag, attributes = {}, ...children) {
  const node = document.createElement(tag);
  for (const [key, value] of Object.entries(attributes)) {
    if (key === 'class') node.className = value;
    else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
    else node.setAttribute(key, value);
  }
  for (const child of children) node.append(child);
  return node;
}

export function button(label, onClick, tone = '') {
  return el('button', { class: `btn ${tone}`, onclick: onClick, type: 'button' }, label);
}

// Runs an async action with the button disabled, reporting the outcome to `output`.
export async function run(btn, output, action) {
  btn.disabled = true;
  try {
    const text = await action();
    if (output) output.show(text, 'ok');
  } catch (error) {
    if (output) output.show(error.message, 'bad');
  } finally {
    btn.disabled = false;
  }
}

export class Output {
  constructor() {
    this.element = el('div', { class: 'output' });
  }

  show(text, tone = '') {
    this.element.textContent = text;
    this.element.dataset.tone = tone;
  }
}

export const fmt = (value, digits = 3) => (Number.isFinite(value) ? value.toFixed(digits) : '–');

export function yawDeg(q) {
  return (Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) * 180) / Math.PI;
}

export function stampSeconds(header) {
  return header.stamp.sec + header.stamp.nanosec * 1e-9;
}
