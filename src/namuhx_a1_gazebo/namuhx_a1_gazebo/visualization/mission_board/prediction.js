// Display only. The server returns base_link millimetres with x forward and y left.
const prediction = (() => {
  const byId = id => document.getElementById(id);
  const panel = byId('prediction');
  const workspace = panel.closest('.workspace');
  const canvas = byId('rollouts');
  const ctx = canvas.getContext('2d');
  const slider = byId('frame-slider');
  const follow = byId('follow-live');
  const play = byId('play-history');
  const expand = byId('expand-plot');
  const status = byId('sample-status');
  let active = false, generation = 0, error = '', feed = null;
  let history = [], held = null, shown = null, playing = false;
  let timer, playback, cursor;
  const text = (id, value) => { byId(id).textContent = value; };
  const latest = list => list[list.length - 1];

  function draw() {
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (width <= 72 || height <= 80) return;
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
      canvas.width = Math.round(width * ratio);
      canvas.height = Math.round(height * ratio);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.lineCap = ctx.lineJoin = 'round';
    const best = shown?.optimal || [];
    const points = best.concat(...(shown?.paths || []));
    const front = Math.max(200, ...points.map(p => p[0]));
    const rear = Math.max(65, ...points.map(p => -p[0]));
    const side = Math.max(180, ...points.map(p => Math.abs(p[1])));
    // Discrete ranges avoid rescaling on every small steering correction.
    const range = Math.ceil(front/250)*250;
    const scale = Math.min((height-80)/(range+rear), (width-72)/(2*side));
    const x = width/2, y = height-34-rear*scale;
    const xy = ([f,l]) => [x-l*scale, y-f*scale];
    const line = (ps, color, weight, dash = []) => {
      if (ps.length < 2) return;
      ctx.strokeStyle = color; ctx.lineWidth = weight; ctx.setLineDash(dash);
      ctx.beginPath(); ctx.moveTo(...ps[0]);
      for (let i=1; i<ps.length; ++i) ctx.lineTo(...ps[i]);
      ctx.stroke(); ctx.setLineDash([]);
    };
    const dot = ([cx,cy], r, color) => {
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(cx,cy,r,0,Math.PI*2); ctx.fill();
    };
    const label = (str, cx, cy, color, align='center') => {
      ctx.font = '500 11px ui-monospace, Menlo, monospace';
      ctx.textAlign = align; ctx.fillStyle = color; ctx.fillText(str,cx,cy);
    };

    ctx.save();
    ctx.beginPath(); ctx.rect(0,32,width,height-32); ctx.clip();
    const pitch = range <= 500 ? 100 : 250;
    for (let dx=x%(pitch*scale);dx<width;dx+=pitch*scale) {
      line([[dx,32],[dx,height]],'#8bb5cd14',1);
    }
    for (let dy=y;dy>=32;dy-=pitch*scale) {
      line([[0,dy],[width,dy]],'#8bb5cd14',1);
    }
    for (let r=pitch;r<=range;r+=pitch) {
      ctx.beginPath(); ctx.arc(x,y,r*scale,Math.PI,2*Math.PI);
      ctx.strokeStyle='#5c84984a'; ctx.lineWidth=1; ctx.stroke();
      label((r/1000).toFixed(2)+' m',10,y-r*scale+4,'#9bb6c6','left');
    }
    line([[x,32],[x,height]],'#8babbd7d',1,[3,5]);
    line([[8,y],[width-8,y]],'#8babbd66',1,[3,5]);
    if (shown) {
      const plan = shown.plan.map(xy);
      line(plan, '#519dff', 2.6,[8,6]);
      const paths = shown.paths.map(path => path.map(xy));
      let chosen = -1, nearest = 15;
      if (cursor) paths.forEach((path,i) => {
        const end = latest(path);
        const d = Math.hypot(cursor[0]-end[0],cursor[1]-end[1]);
        if (d < nearest) { chosen=i; nearest=d; }
      });
      // Color follows sample time even on paths which turn back on themselves.
      const ramp = paths[0].slice(1).map((_,j) => {
        const t = (j+.5)/(paths[0].length-1);
        return 'rgb('+(177-100*t)+','+(146+74*t)+',255)';
      });
      paths.forEach((path,i) => {
        ctx.globalAlpha = chosen < 0 ? .68 : (i===chosen ? 1 : .24);
        ramp.forEach((color,j) => line([path[j],path[j+1]],color,i===chosen ? 3 : 1.45));
        dot(latest(path),i===chosen ? 4.5 : 2.5,'#78e6ff');
      });
      ctx.globalAlpha=1;
      const optimal = best.map(xy);
      line(optimal,'#092532',8);
      ctx.shadowColor='#38e8b592';ctx.shadowBlur=8;
      line(optimal,'#4ff4b5',3.8); ctx.shadowBlur=0;
      for (let t=1;t<=best.length*feed.dt+1e-6;t++) {
        const p=optimal[Math.round(t/feed.dt)-1];
        if (p) { dot(p,4,'#0b302c'); dot(p,2.65,'#dffff5'); }
      }
      const end=latest(optimal);
      dot(end,7,'#051c24'); dot(end,5,'#52ffbc'); dot(end,2.3,'#0c473c');
      const [ex,ey] = chosen < 0 ? end : latest(paths[chosen]);
      const tx = ex > width*.63 ? ex-12 : ex+12;
      const ty = Math.max(48,Math.min(height-12,ey-9));
      const time = chosen < 0 ? best.length*feed.dt : (1+(paths[chosen].length-1)*feed.every)*feed.dt;
      const title = (chosen < 0 ? '+' : '#'+(chosen+1)+'  +')+Number(time.toFixed(2))+' s';
      const right = tx < ex;
      const len = ctx.measureText(title).width+10;
      ctx.fillStyle='#08161fe8';ctx.fillRect(right?tx-len+5:tx-5,ty-12,len,16);
      label(title,tx,ty,chosen < 0 ? '#6bffc1' : '#8deaff',right?'right':'left');
    }
    dot([x,y],15,'#0c1928');dot([x,y],12,'#e7f6ff');dot([x,y],10,'#162e42');
    ctx.fillStyle='#edfbff';ctx.beginPath();
    ctx.moveTo(x,y-7);ctx.lineTo(x+5,y+5);ctx.lineTo(x,y+2);ctx.lineTo(x-5,y+5);ctx.fill();
    label('A1',x,y+28,'#cde0ec');
    ctx.restore();
  }

  function paint() {
    const frames = held || history;
    const live = !held && feed?.live && !error;
    let i = frames.length-1;
    if (held) i = Math.min(i, Number(slider.value));
    else if (!live && frames.length) {
      // At rest the final prediction is often a point. Pick a long, legible recorded frame.
      i = frames.reduce((k,f,j) => f.distance > frames[k].distance ? j : k, 0);
    }
    shown = frames[i];
    slider.max = Math.max(0,frames.length-1);
    if (!held) slider.value = Math.max(0,i);
    slider.disabled = play.disabled = frames.length<2;
    follow.disabled = !held;
    follow.setAttribute('aria-pressed', String(!held));
    play.textContent = playing ? '일시정지' : '재생';
    const age = shown ? latest(frames).stamp - shown.stamp : 0;
    text('frame-age', shown ? (age < .05 ? '0.0 s' : '−'+age.toFixed(1)+' s') : '—');
    status.classList.toggle('live', Boolean(live));
    status.textContent = error ? '수신 오류' : playing ? '기록 재생' : held ? '기록 고정' :
      live ? '실시간' : shown ? '주행 기록' : '대기';
    text('history-note', error || (held ? '기록 재생 중에도 주행은 계속됩니다. 자동을 누르면 최신 상태로 돌아갑니다.' :
      shown && !live ? '기록에서 예측 거리가 가장 긴 순간입니다. 슬라이더로 다른 순간을 확인하세요.' :
      '슬라이더로 이전 예측을 확인하세요. 기록을 보는 동안에도 주행은 계속됩니다.'));
    text('plot-notice', shown ? '' : error || '3D 화면에서 목표를 선택하면 궤적이 나타납니다.');
    text('sample-count', feed?.batch ? '표시 후보  '+(shown ? shown.paths.length : '—')+' / '+feed.batch.toLocaleString('ko-KR') : '');
    text('horizon', feed?.steps ? '예측 '+(feed.steps * feed.dt).toFixed(1)+' s' : '');
    text('pred-dist', shown ? shown.distance.toFixed(2)+' m' : '—');
    const signed = v => (v>=0?'+':'')+v.toFixed(2);
    text('pred-v', shown?.cmd ? signed(shown.cmd[0])+' m/s' : '—');
    text('pred-w', shown?.cmd ? signed(shown.cmd[1])+' rad/s' : '—');
    byId('ref-key').hidden = !shown?.plan.length;
    draw();
  }

  function pause() { clearTimeout(playback); playing = false; }
  function hold() { if (!held && history.length) held = history.slice(); }
  function advance() {
    if (!playing || !held) return;
    const i = Number(slider.value);
    if (i >= held.length-1) { pause(); paint(); return; }
    const dt = (held[i+1].stamp-held[i].stamp)*1000;
    playback = setTimeout(() => { slider.value = i+1; paint(); advance(); }, Math.min(750,dt));
  }
  slider.addEventListener('pointerdown', () => { pause(); hold(); paint(); });
  slider.addEventListener('input', () => { pause(); hold(); paint(); });
  play.onclick = () => {
    if (playing) pause();
    else {
      if (!held || Number(slider.value) >= held.length-1) slider.value = 0;
      hold();
      playing=true; advance();
    }
    paint();
  };
  follow.onclick = () => { pause(); held=null; paint(); };
  expand.onclick = () => {
    const zoom=workspace.classList.toggle('zoom');
    expand.setAttribute('aria-pressed',String(zoom));
    expand.textContent=zoom?'축소':'확대';
  };
  canvas.onpointermove = e => { cursor=[e.offsetX,e.offsetY]; draw(); };
  canvas.onpointerleave = () => { cursor=null; draw(); };
  new ResizeObserver(draw).observe(canvas);

  async function poll(token) {
    const since = latest(history)?.stamp || 0;
    try {
      const r = await fetch('/api/mppi?since='+since,{cache:'no-store',signal:AbortSignal.timeout(3500)});
      if (!r.ok) throw Error('MPPI');
      const data=await r.json();
      if (token!==generation) return;
      if (!data.start || (data.frames.length && data.frames[0].stamp<=since)) history=[];
      else history=history.filter(f => f.stamp >= data.start);
      history=history.concat(data.frames).slice(-80);
      feed=data;
      error=data.batch ? '' : '제어기 예측 설정을 확인할 수 없습니다.';
    } catch {
      if (token!==generation) return;
      error='MPPI 연결을 확인하고 있습니다.';
    }
    paint();
    timer=setTimeout(() => poll(token), !document.hidden && dataLive() ? 145 : 500);
  }
  function dataLive() { return feed?.live && !error; }
  return {
    toggle(on, warning) {
      if (active===on) return;
      active=on;
      generation++;
      clearTimeout(timer); pause();
      panel.hidden=!on;
      workspace.classList.toggle('inspecting',on);
      held=null; history=[]; feed=null; error=warning||'';
      if (on) { paint(); poll(generation); }
    }
  };
})();
