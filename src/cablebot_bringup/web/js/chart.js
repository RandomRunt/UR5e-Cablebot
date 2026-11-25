// Minimal scrolling line chart on a canvas: no dependencies, redraws only while visible.
export class LineChart {
  // series: [{ name, colour }]; windowSeconds: time span shown.
  constructor({ series, windowSeconds = 20, unit = '' }) {
    this.series = series;
    this.windowSeconds = windowSeconds;
    this.unit = unit;
    this.points = [];  // [time s, [values]]
    this.visible = true;
    this.canvas = document.createElement('canvas');
    this.canvas.className = 'chart';
    this.legend = document.createElement('div');
    this.legend.className = 'legend';
    this.legend.innerHTML = series.map((s) =>
      `<span><i style="background:${s.colour}"></i>${s.name} <b data-series="${s.name}">–</b></span>`).join('');
    this.element = document.createElement('div');
    this.element.className = 'chart-wrap';
    this.element.append(this.canvas, this.legend);
    this.frame = this.frame.bind(this);
    requestAnimationFrame(this.frame);
  }

  push(values, time = performance.now() / 1000) {
    this.points.push([time, values]);
    const oldest = time - this.windowSeconds;
    while (this.points.length && this.points[0][0] < oldest) this.points.shift();
    this.series.forEach((s, i) => {
      const label = this.legend.querySelector(`[data-series="${s.name}"]`);
      label.textContent = Number.isFinite(values[i]) ? `${values[i].toFixed(2)}${this.unit}` : '–';
    });
  }

  clear() {
    this.points = [];
  }

  frame() {
    if (this.visible && this.canvas.isConnected) this.draw();
    requestAnimationFrame(this.frame);
  }

  draw() {
    const ratio = window.devicePixelRatio || 1;
    const width = this.canvas.clientWidth;
    const height = this.canvas.clientHeight;
    if (!width || !height) return;
    if (this.canvas.width !== width * ratio || this.canvas.height !== height * ratio) {
      this.canvas.width = width * ratio;
      this.canvas.height = height * ratio;
    }
    const ctx = this.canvas.getContext('2d');
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const style = getComputedStyle(this.canvas);
    const now = performance.now() / 1000;
    let low = Infinity;
    let high = -Infinity;
    for (const [, values] of this.points) {
      for (const v of values) if (Number.isFinite(v)) { low = Math.min(low, v); high = Math.max(high, v); }
    }
    if (!Number.isFinite(low)) { low = -1; high = 1; }
    if (high - low < 1e-6) { low -= 1; high += 1; }
    const pad = (high - low) * 0.1;
    low -= pad; high += pad;
    const x = (t) => ((t - (now - this.windowSeconds)) / this.windowSeconds) * width;
    const y = (v) => height - ((v - low) / (high - low)) * height;
    // Zero line and range labels.
    ctx.strokeStyle = style.getPropertyValue('--grid').trim() || '#8884';
    ctx.lineWidth = 1;
    if (low < 0 && high > 0) {
      ctx.beginPath(); ctx.moveTo(0, y(0)); ctx.lineTo(width, y(0)); ctx.stroke();
    }
    ctx.fillStyle = style.getPropertyValue('--muted').trim() || '#888';
    ctx.font = '11px system-ui, sans-serif';
    ctx.fillText(high.toFixed(1), 4, 12);
    ctx.fillText(low.toFixed(1), 4, height - 4);
    this.series.forEach((s, i) => {
      ctx.strokeStyle = s.colour;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      let started = false;
      for (const [t, values] of this.points) {
        const v = values[i];
        if (!Number.isFinite(v)) { started = false; continue; }
        if (started) ctx.lineTo(x(t), y(v)); else { ctx.moveTo(x(t), y(v)); started = true; }
      }
      ctx.stroke();
    });
  }
}
