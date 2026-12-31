// Simulate the prediction panel independently of the 3D rendering loop.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const test = require('node:test');
const vm = require('node:vm');

test('playback stays local while the live history advances and resets', async () => {
  const elements = new Map();
  const el = id => {
    if (!elements.has(id)) elements.set(id, {
      addEventListener(name, fn) { this[name] = fn; },
      classList: {toggle() {}}, closest() { return this; },
      setAttribute() {}, getContext() { return {}; }, clientWidth: 0,
    });
    return elements.get(id);
  };
  const frame = (stamp, distance) => ({stamp, distance, paths: [], plan: []});
  const replies = [
    {start: 10, frames: [frame(10, 1), frame(10.2, 2)]},
    {start: 10, frames: [frame(10.4, 3)]},
    {start: null, frames: []},
    {start: 12.5, frames: [frame(12.5, 4)]},
  ];
  const reads = [], timers = new Map();
  const panel = path.join(__dirname, '../../../a1_visualization/a1_visualization');
  const root = process.env.A1_VISUALIZATION_DIR || (fs.existsSync(panel) ?
    panel : path.join(__dirname, '../../a1_visualization'));
  const script = fs.readFileSync(path.join(root, 'mission_board/prediction.js'), 'utf8');
  const prediction = vm.runInNewContext(script + '\nprediction', {
    document: {getElementById: el}, ResizeObserver: class { observe() {} }, AbortSignal,
    setTimeout(fn, ms) { timers.set(fn, ms); return fn; },
    clearTimeout(fn) { timers.delete(fn); },
    async fetch(url, options) {
      reads.push([url, options.method || 'GET']);
      return {ok: true, json: async () => ({batch: 1800, live: true, ...replies.shift()})};
    },
  });
  const tick = async ms => {
    const [fn] = [...timers].find(([, delay]) => Math.round(delay) === ms);
    timers.delete(fn);
    await fn();
  };
  const distance = () => el('pred-dist').textContent;
  prediction.toggle(true);
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(distance(), '2.00 m');
  el('play-history').onclick();
  assert.equal(distance(), '1.00 m');
  await tick(145);
  assert.equal(distance(), '1.00 m');
  await tick(200);
  assert.equal(distance(), '2.00 m');
  el('follow-live').onclick();
  assert.equal(distance(), '3.00 m');
  el('frame-slider').value = 1;
  el('frame-slider').input();
  await tick(145);
  await tick(145);
  assert.equal(distance(), '2.00 m');
  el('follow-live').onclick();
  assert.equal(distance(), '4.00 m');
  assert.deepEqual(reads, [0, 10.2, 10.4, 0].map(t => ['/api/mppi?since=' + t, 'GET']));
  prediction.toggle(false);
  assert.equal(timers.size, 0);
});
