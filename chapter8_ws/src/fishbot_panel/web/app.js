/* FishBot 参数调优面板 —— 前端逻辑（零依赖，纯浏览器 API） */
'use strict';

const $ = (selector, root = document) => root.querySelector(selector);
const $$ = (selector, root = document) => Array.from(root.querySelectorAll(selector));

const STATE = {
  schema: null,
  specs: {},
  values: { planner: {}, speed: {} },
  dirty: { planner: false, speed: false },
  applying: { planner: false, speed: false },
  autoApply: true,
  map: null,
  mapVersion: -1,
  mapLoading: false,
  path: [],
  pathVersion: -1,
  goal: null,
  pose: null,
  mode: 'auto',
  estop: false,
  jogSpeed: 0.15,
  logsSeen: new Set(),
  failCount: 0,
  lastErrorAt: 0,
  pollTimer: null,
  pathTimer: null,
  drawQueued: false,
  initialised: false,
};

const applyTimers = { planner: null, speed: null };
const pressedKeys = new Set();
let jogInterval = null;
let activeJogButton = null;

/* ------------------------------------------------------------------ utils */
function esc(text) {
  return String(text ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function clamp(value, low, high) {
  return Math.max(low, Math.min(high, value));
}

function formatNumber(spec, value) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) return '';
  if (spec.percent) return String(Math.round(Number(value) * 100));
  if (spec.type === 'int') return String(Math.round(Number(value)));
  const decimals = Number.isInteger(spec.decimals) ? spec.decimals : 2;
  return Number(value).toFixed(decimals);
}

function shortTime(epochSeconds) {
  const date = new Date(epochSeconds * 1000);
  return date.toLocaleTimeString('zh-CN', { hour12: false });
}

function toast(message, type = 'info', ttl = 3600) {
  const box = $('#toasts');
  if (!box) return;
  const node = document.createElement('div');
  node.className = `toast ${type}`;
  node.textContent = message;
  box.appendChild(node);
  setTimeout(() => {
    node.classList.add('leaving');
    setTimeout(() => node.remove(), 240);
  }, ttl);
}

async function api(path, options = {}) {
  const response = await fetch(path, {
    cache: 'no-store',
    headers: { 'Content-Type': 'application/json' },
    ...options,
  });
  let data = null;
  try {
    data = await response.json();
  } catch (error) {
    throw new Error(`HTTP ${response.status}`);
  }
  if (!response.ok || (data && data.ok === false)) {
    throw new Error((data && data.error) || `HTTP ${response.status}`);
  }
  return data;
}

/* ------------------------------------------------------------------ schema */
function getSpec(group, key) {
  return STATE.specs[`${group}:${key}`];
}

function renderSchema(schema) {
  STATE.schema = schema;
  for (const group of schema.groups) {
    for (const spec of group.params) {
      STATE.specs[`${group.id}:${spec.key}`] = spec;
      STATE.values[group.id][spec.key] = spec.default;
    }
    const list = $(`#${group.id}-params`);
    if (list) list.innerHTML = '';
    for (const spec of group.params) {
      list?.appendChild(renderParam(group.id, spec));
    }
    const presets = $(`#${group.id}-presets`);
    if (presets) {
      presets.innerHTML = '';
      for (const preset of group.presets || []) {
        const button = document.createElement('button');
        button.type = 'button';
        button.className = 'preset';
        button.textContent = preset.label;
        button.title = preset.title || '';
        button.addEventListener('click', () => applyPreset(group.id, preset));
        presets.appendChild(button);
      }
    }
  }
}

function renderParam(group, spec) {
  const row = document.createElement('div');
  row.className = `param${spec.type === 'bool' ? ' bool' : ''}`;
  row.dataset.group = group;
  row.dataset.key = spec.key;

  if (spec.type === 'bool') {
    row.innerHTML = `
      <div class="param-head">
        <div class="param-label">
          <span>${esc(spec.label)}</span>
          <span class="param-key">${esc(spec.key)}</span>
        </div>
        <label class="param-toggle">
          <input type="checkbox" data-role="bool" ${spec.default ? 'checked' : ''}>
          <span class="switch"></span>
        </label>
      </div>
      <div class="param-hint">${esc(spec.hint || '')}</div>`;
    const checkbox = $('input[data-role="bool"]', row);
    checkbox.addEventListener('change', () => {
      markDirty(group);
      if (STATE.autoApply) scheduleApply(group);
    });
    return row;
  }

  const isPercent = Boolean(spec.percent);
  const min = isPercent ? spec.min * 100 : spec.min;
  const max = isPercent ? spec.max * 100 : spec.max;
  const step = isPercent ? 1 : spec.step;
  const value = isPercent ? spec.default * 100 : spec.default;

  row.innerHTML = `
    <div class="param-head">
      <div class="param-label">
        <span>${esc(spec.label)}</span>
        <span class="param-key">${esc(spec.key)}</span>
      </div>
      <div class="param-value">
        <input type="number" data-role="num" min="${min}" max="${max}" step="${step}"
               value="${formatNumber(spec, isPercent ? value / 100 : value)}">
        <span class="param-unit">${esc(spec.unit || '')}</span>
      </div>
    </div>
    <input type="range" class="param-range" data-role="range"
           min="${min}" max="${max}" step="${step}" value="${value}">
    <div class="param-hint">${esc(spec.hint || '')}</div>`;

  const num = $('input[data-role="num"]', row);
  const range = $('input[data-role="range"]', row);

  range.addEventListener('input', () => {
    const display = Number(range.value);
    num.value = formatNumber(spec, isPercent ? display / 100 : display);
    updateFill(range, display, min, max);
    markDirty(group);
    if (STATE.autoApply) scheduleApply(group);
  });

  num.addEventListener('input', () => {
    const parsed = Number(num.value);
    if (num.value === '' || !Number.isFinite(parsed)) return;
    const display = clamp(parsed, min, max);
    range.value = String(display);
    updateFill(range, display, min, max);
    markDirty(group);
    if (STATE.autoApply) scheduleApply(group);
  });

  num.addEventListener('change', () => {
    const parsed = Number(num.value);
    const display = clamp(Number.isFinite(parsed) ? parsed : min, min, max);
    num.value = formatNumber(spec, isPercent ? display / 100 : display);
    range.value = String(display);
    updateFill(range, display, min, max);
    markDirty(group);
    if (STATE.autoApply) scheduleApply(group);
  });

  updateFill(range, value, min, max);
  return row;
}

function updateFill(range, value, min, max) {
  const pct = max > min ? ((value - min) / (max - min)) * 100 : 0;
  range.style.setProperty('--fill', `${clamp(pct, 0, 100)}%`);
}

function setParamUI(group, key, value) {
  const spec = getSpec(group, key);
  const row = $(`.param[data-group="${group}"][data-key="${key}"]`);
  if (!spec || !row) return;
  if (spec.type === 'bool') {
    const checkbox = $('input[data-role="bool"]', row);
    if (checkbox) checkbox.checked = Boolean(value);
    return;
  }
  const isPercent = Boolean(spec.percent);
  const display = isPercent ? Number(value) * 100 : Number(value);
  const min = isPercent ? spec.min * 100 : spec.min;
  const max = isPercent ? spec.max * 100 : spec.max;
  const num = $('input[data-role="num"]', row);
  const range = $('input[data-role="range"]', row);
  if (num) num.value = formatNumber(spec, isPercent ? display / 100 : display);
  if (range) {
    range.value = String(display);
    updateFill(range, display, min, max);
  }
}

function readGroupValues(group) {
  const values = {};
  for (const row of $$(`.param[data-group="${group}"]`)) {
    const key = row.dataset.key;
    const spec = getSpec(group, key);
    if (!spec) continue;
    if (spec.type === 'bool') {
      values[key] = $('input[data-role="bool"]', row).checked;
      continue;
    }
    const num = $('input[data-role="num"]', row);
    let parsed = Number(num.value);
    if (!Number.isFinite(parsed)) parsed = STATE.values[group][key];
    const isPercent = Boolean(spec.percent);
    let value = isPercent ? parsed / 100 : parsed;
    value = clamp(value, spec.min, spec.max);
    values[key] = value;
  }
  return values;
}

function markDirty(group) {
  STATE.dirty[group] = true;
  updateSyncText(group, null);
}

function scheduleApply(group) {
  clearTimeout(applyTimers[group]);
  applyTimers[group] = setTimeout(() => {
    if (STATE.dirty[group] && !STATE.applying[group]) {
      applyGroup(group, { auto: true });
    }
  }, 240);
}

function applyPreset(group, preset) {
  const values = readGroupValues(group);
  Object.assign(values, preset.values || {});
  for (const key of Object.keys(preset.values || {})) {
    STATE.values[group][key] = preset.values[key];
    setParamUI(group, key, preset.values[key]);
  }
  STATE.dirty[group] = true;
  clearTimeout(applyTimers[group]);
  applyGroup(group, { auto: false, toastText: `已套用预设：${preset.label}` });
}

async function applyGroup(group, opts = {}) {
  if (STATE.applying[group]) return;
  const values = readGroupValues(group);
  STATE.applying[group] = true;
  setGroupBusy(group, true);
  try {
    const result = await api(`/api/params/${group}`, {
      method: 'POST',
      body: JSON.stringify({ values }),
    });
    STATE.dirty[group] = false;
    const merged = { ...STATE.values[group], ...(result.values || values) };
    STATE.values[group] = merged;
    for (const key of Object.keys(merged)) setParamUI(group, key, merged[key]);
    if (result.warnings && result.warnings.length) {
      toast(result.warnings[0], 'warn', 4600);
    } else if (!opts.auto) {
      toast(opts.toastText || (group === 'planner' ? '规划器参数已生效' : '速度参数已生效'), 'success', 2600);
    }
    if (opts.auto) flashSync(group);
  } catch (error) {
    toast(`应用失败：${error.message}`, 'error', 4200);
  } finally {
    STATE.applying[group] = false;
    setGroupBusy(group, false);
    updateSyncText(group, STATE.lastState);
  }
}

function setGroupBusy(group, busy) {
  const applyBtn = $(`#${group}-apply`);
  const resetBtn = $(`#${group}-reset`);
  if (applyBtn) {
    applyBtn.disabled = busy;
    applyBtn.textContent = busy ? '写入中…' : (group === 'planner' ? '应用参数' : '应用速度');
  }
  if (resetBtn) resetBtn.disabled = busy;
}

function flashSync(group) {
  const dot = $(`#${group}-sync-dot`);
  if (!dot) return;
  dot.classList.add('ok');
  setTimeout(() => updateSyncText(group, STATE.lastState), 900);
}

/* ------------------------------------------------------------------ state */
function updateSyncText(group, state) {
  const dot = $(`#${group}-sync-dot`);
  const text = $(`#${group}-sync-text`);
  if (!dot || !text) return;
  dot.className = 'sync-dot';
  if (STATE.dirty[group] || STATE.applying[group]) {
    dot.classList.add('warn');
    text.textContent = STATE.applying[group] ? '正在写入参数服务器…' : '有未应用的改动';
    return;
  }
  if (!state) {
    dot.classList.add('off');
    text.textContent = '等待状态…';
    return;
  }
  if (group === 'planner') {
    if (state.synced.planner_pending) {
      dot.classList.add('warn');
      text.textContent = '参数已缓存，等待 planner_server 启动…';
    } else if (state.synced.planner) {
      dot.classList.add('ok');
      text.textContent = '已与 planner_server 同步 · 下一次规划立即生效';
    } else {
      dot.classList.add('off');
      text.textContent = '等待 planner_server…';
    }
  } else if (state.synced.speed_pending) {
    dot.classList.add('warn');
    text.textContent = '限速器已生效；等待 controller_server 同步…';
  } else if (state.synced.speed) {
    dot.classList.add('ok');
    text.textContent = '限速器已生效 · DWB 参数已同步';
  } else {
    dot.classList.add('off');
    text.textContent = '等待 controller_server…';
  }
}

function applyServerState(state) {
  STATE.lastState = state;
  if (!STATE.initialised) {
    STATE.initialised = true;
  }
  for (const group of ['planner', 'speed']) {
    if (STATE.dirty[group] || STATE.applying[group]) continue;
    const remote = state.values?.[group] || {};
    for (const key of Object.keys(remote)) {
      const spec = getSpec(group, key);
      if (!spec) continue;
      if (isEditing(group, key)) continue;
      if (STATE.values[group][key] !== remote[key]) {
        STATE.values[group][key] = remote[key];
        setParamUI(group, key, remote[key]);
      }
    }
  }
  STATE.estop = Boolean(state.estop);
  STATE.mode = state.mode;
  STATE.pose = state.robot;
  if (!STATE.goal && state.nav?.goal) {
    STATE.goal = state.nav.goal;
    setGoalInputs(state.nav.goal.x, state.nav.goal.y, state.nav.goal.yaw, false);
  }
}

function isEditing(group, key) {
  const active = document.activeElement;
  if (!active) return false;
  const row = active.closest?.('.param');
  return Boolean(row && row.dataset.group === group && row.dataset.key === key);
}

function updateStatus(state) {
  const nodes = state.nodes || {};
  setPill('pill-clock', Boolean(state.sim?.ready),
    state.sim?.ready ? `${Number(state.sim.clock).toFixed(1)} s` : '未就绪');
  const nav2State = nodes.planner_server && nodes.controller_server
    ? 'ok' : (nodes.planner_server ? 'warn' : 'off');
  setPill('pill-nav2', nav2State === 'ok',
    nav2State === 'ok' ? '在线' : (nav2State === 'warn' ? '部分' : '离线'));
  setPill('pill-gazebo', Boolean(nodes.gazebo), nodes.gazebo ? '运行' : '离线');
  setPill('pill-governed', Boolean(nodes.governed_connected),
    nodes.governed_connected ? `${nodes.governed_subscribers} 订阅` : '未连接');

  $$('#mode-switch button').forEach((button) => {
    button.classList.toggle('active', button.dataset.mode === STATE.mode);
  });
  const estop = $('#estop');
  estop.classList.toggle('active', STATE.estop);
  estop.setAttribute('aria-pressed', String(STATE.estop));
  $('#estop-note').classList.toggle('show', STATE.estop);
  $$('.jog').forEach((button) => { button.disabled = STATE.estop; });

  const robot = state.robot || {};
  const frame = robot.frame || '--';
  $('#pose-frame').textContent = frame;
  const yawDeg = ((robot.yaw || 0) * 180) / Math.PI;
  $('#pose-value').textContent = `x ${fmt(robot.x)}  y ${fmt(robot.y)}  yaw ${yawDeg.toFixed(1)}°`;
  const velocity = robot.velocity || {};
  $('#vel-vx').textContent = fmt(velocity.vx);
  $('#vel-wz').textContent = fmt(velocity.wz);
  const cmd = robot.cmd || {};
  $('#gov-cmd').textContent = `${fmt(cmd.vx)} / ${fmt(cmd.wz)}`;

  const nav = state.nav || {};
  const remaining = nav.distance_remaining;
  $('#nav-distance').textContent = remaining === null || remaining === undefined
    ? '--' : Number(remaining).toFixed(2);
  const badge = $('#nav-badge');
  const labels = {
    idle: 'IDLE', planning: 'PLANNING', navigating: 'NAVIGATING',
    succeeded: 'DONE', failed: 'FAILED', canceled: 'CANCELED',
  };
  badge.textContent = labels[nav.state] || String(nav.state || '--').toUpperCase();
  badge.dataset.state = nav.state || 'idle';
  badge.title = nav.message || '';

  if (nav.path_poses > 0) {
    const time = nav.planning_time == null ? '' : ` · 规划 ${Number(nav.planning_time).toFixed(1)} ms`;
    $('#path-stat').textContent = `${nav.path_poses} 点${time}`;
  } else {
    $('#path-stat').textContent = '尚未规划';
  }

  const limits = state.limits || {};
  $('#speed-effective').textContent =
    `${fmt(limits.max_vel_x)} m/s · ${fmt(limits.max_vel_theta)} rad/s · ${Math.round((limits.scale || 1) * 100)}%`;

  const map = state.map;
  if (map) {
    $('#map-stat').textContent = `${map.width}×${map.height} · ${Number(map.resolution).toFixed(2)} m`;
    $('#map-subtitle').textContent =
      `map 坐标系 · ${map.width}×${map.height} 栅格 · 点击地图设置目标，路径同步显示在 RViz 的 /plan`;
  }
  if (map && map.version !== STATE.mapVersion) loadMap();

  updateSyncText('planner', state);
  updateSyncText('speed', state);
  updateGoalHint(state);
  updateBanner(state);
  $('#state-path').textContent = prettyPath(state.state_file || '');
}

function setPill(id, isOk, text) {
  const pill = $(`#${id}`);
  if (!pill) return;
  pill.classList.remove('ok', 'warn', 'off');
  pill.classList.add(isOk ? 'ok' : (id === 'pill-nav2' && text === '部分' ? 'warn' : 'off'));
  const value = $('.pill-value', pill);
  if (value) value.textContent = text;
}

function updateBanner(state) {
  const nodes = state.nodes || {};
  let text = '';
  let type = 'warn';
  if (!nodes.gazebo) {
    text = '等待 Gazebo / 雷达：/scan 暂无发布者，仿真未启动或尚未完成加载。';
  } else if (!nodes.governed_connected) {
    text = `Gazebo 尚未订阅 ${state.topics?.output || '/cmd_vel_governed'}：` +
      '速度限幅不会作用到仿真。请用 panel_demo.launch.py，或用 ' +
      'gazebo_sim.launch.py cmd_vel_topic:=/cmd_vel_governed 启动。';
  } else if (!nodes.nav2) {
    text = 'Nav2 未启动：规划器参数会先缓存，待 planner_server 出现后自动写入。';
  } else if (state.robot?.frame && state.robot.frame !== 'map') {
    text = '等待 AMCL 定位：map → base_footprint 变换尚不可用。';
  }
  const banner = $('#banner');
  if (!banner) return;
  if (!text) {
    banner.classList.add('hidden');
    return;
  }
  banner.classList.remove('hidden');
  banner.classList.toggle('error', type === 'error');
  $('#banner-text').textContent = text;
}

function updateGoalHint(state) {
  const subtitle = $('#map-subtitle');
  if (!subtitle) return;
  if (!state.robot?.frame || state.robot.frame !== 'map') return;
  if (state.map) return;
  subtitle.textContent = '已定位，等待 /map …';
}

function prettyPath(path) {
  if (!path) return '';
  return path.replace(/^\/home\/[^/]+/, '~');
}

function fmt(value) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) return '--';
  return Number(value).toFixed(2);
}

/* ------------------------------------------------------------------ map */
async function loadMap() {
  if (STATE.mapLoading) return;
  STATE.mapLoading = true;
  try {
    const payload = await api('/api/map');
    const binary = atob(payload.data);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i);
    const image = buildMapImage(payload.width, payload.height, bytes);
    STATE.map = { ...payload, bytes, image };
    STATE.mapVersion = payload.version;
    $('#map-placeholder')?.classList.add('hidden');
    drawMap();
  } catch (error) {
    // 地图还没准备好时静默等待，不打扰用户
  } finally {
    STATE.mapLoading = false;
  }
}

function buildMapImage(width, height, bytes) {
  const canvas = document.createElement('canvas');
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext('2d');
  const image = ctx.createImageData(width, height);
  const data = image.data;
  for (let y = 0; y < height; y += 1) {
    for (let x = 0; x < width; x += 1) {
      const occupancy = bytes[y * width + x];
      const targetRow = height - 1 - y;
      const offset = (targetRow * width + x) * 4;
      let r;
      let g;
      let b;
      if (occupancy === 255) {
        r = 12; g = 18; b = 26;
      } else if (occupancy >= 65) {
        r = 197; g = 209; b = 224;
      } else if (occupancy <= 5) {
        r = 33; g = 47; b = 63;
      } else {
        const blend = occupancy / 100;
        r = Math.round(33 + (197 - 33) * blend);
        g = Math.round(47 + (209 - 47) * blend);
        b = Math.round(63 + (224 - 63) * blend);
      }
      data[offset] = r;
      data[offset + 1] = g;
      data[offset + 2] = b;
      data[offset + 3] = 255;
    }
  }
  ctx.putImageData(image, 0, 0);
  return canvas;
}

function computeView() {
  const canvas = $('#map');
  const map = STATE.map;
  if (!canvas || !map) return null;
  const width = canvas.clientWidth || 640;
  const height = canvas.clientHeight || 360;
  const pad = 26;
  const resolution = Number(map.resolution);
  const yaw = Number(map.origin_yaw || 0);
  const cos = Math.cos(yaw);
  const sin = Math.sin(yaw);
  const ox = Number(map.origin.x);
  const oy = Number(map.origin.y);
  const corners = [
    [0, 0],
    [map.width * resolution, 0],
    [0, map.height * resolution],
    [map.width * resolution, map.height * resolution],
  ].map(([mx, my]) => [ox + cos * mx - sin * my, oy + sin * mx + cos * my]);
  const xs = corners.map((p) => p[0]);
  const ys = corners.map((p) => p[1]);
  const minX = Math.min(...xs);
  const maxX = Math.max(...xs);
  const minY = Math.min(...ys);
  const maxY = Math.max(...ys);
  const spanX = Math.max(1e-6, maxX - minX);
  const spanY = Math.max(1e-6, maxY - minY);
  const scale = Math.min((width - pad * 2) / spanX, (height - pad * 2) / spanY);
  return { width, height, pad, scale, minX, minY, cos, sin, resolution, map };
}

function worldToScreen(wx, wy, view) {
  return [
    view.pad + (wx - view.minX) * view.scale,
    view.height - view.pad - (wy - view.minY) * view.scale,
  ];
}

function screenToWorld(sx, sy, view) {
  return {
    x: view.minX + (sx - view.pad) / view.scale,
    y: view.minY + (view.height - view.pad - sy) / view.scale,
  };
}

function drawMap() {
  if (STATE.drawQueued) return;
  STATE.drawQueued = true;
  requestAnimationFrame(() => {
    STATE.drawQueued = false;
    renderMap();
  });
}

function renderMap() {
  const canvas = $('#map');
  if (!canvas) return;
  const cssWidth = canvas.clientWidth || 640;
  const cssHeight = canvas.clientHeight || 360;
  const dpr = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(cssWidth * dpr) || canvas.height !== Math.round(cssHeight * dpr)) {
    canvas.width = Math.round(cssWidth * dpr);
    canvas.height = Math.round(cssHeight * dpr);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, cssWidth, cssHeight);

  const view = computeView();
  if (!view || !STATE.map) return;

  const { map } = view;
  const topLeftWorld = [
    map.origin.x + view.cos * 0 - view.sin * (map.height * view.resolution),
    map.origin.y + view.sin * 0 + view.cos * (map.height * view.resolution),
  ];
  const [ex, ey] = worldToScreen(topLeftWorld[0], topLeftWorld[1], view);
  const k = view.resolution * view.scale;

  ctx.save();
  ctx.imageSmoothingEnabled = false;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.transform(
    view.cos * k, -view.sin * k,
    view.sin * k, view.cos * k,
    ex, ey,
  );
  ctx.drawImage(map.image, 0, 0);
  // 地图外框（与栅格同一变换，兼容 origin yaw 非 0 的地图）
  ctx.strokeStyle = 'rgba(132, 166, 205, 0.2)';
  ctx.lineWidth = 1 / Math.max(k, 1e-6);
  ctx.strokeRect(0, 0, map.width, map.height);
  ctx.restore();

  drawPath(ctx, view, dpr);
  drawGoal(ctx, view, dpr);
  drawRobot(ctx, view, dpr);
}

function drawPath(ctx, view, dpr) {
  const points = STATE.path || [];
  if (points.length < 2) return;
  ctx.save();
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  ctx.beginPath();
  points.forEach(([x, y], index) => {
    const [sx, sy] = worldToScreen(x, y, view);
    if (index === 0) ctx.moveTo(sx, sy);
    else ctx.lineTo(sx, sy);
  });
  ctx.strokeStyle = 'rgba(88, 166, 255, 0.22)';
  ctx.lineWidth = 7;
  ctx.stroke();
  ctx.strokeStyle = '#58a6ff';
  ctx.lineWidth = 2.2;
  ctx.shadowColor = 'rgba(88, 166, 255, 0.75)';
  ctx.shadowBlur = 7;
  ctx.stroke();
  ctx.shadowBlur = 0;

  const [sx, sy] = worldToScreen(points[0][0], points[0][1], view);
  ctx.beginPath();
  ctx.arc(sx, sy, 3, 0, Math.PI * 2);
  ctx.fillStyle = '#9fd0ff';
  ctx.fill();
  ctx.restore();
}

function drawGoal(ctx, view, dpr) {
  const goal = STATE.goal;
  if (!goal) return;
  const [sx, sy] = worldToScreen(goal.x, goal.y, view);
  ctx.save();
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.strokeStyle = 'rgba(255, 92, 92, 0.9)';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.arc(sx, sy, 8, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(sx - 12, sy); ctx.lineTo(sx - 5, sy);
  ctx.moveTo(sx + 5, sy); ctx.lineTo(sx + 12, sy);
  ctx.moveTo(sx, sy - 12); ctx.lineTo(sx, sy - 5);
  ctx.moveTo(sx, sy + 5); ctx.lineTo(sx, sy + 12);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(sx, sy, 2.2, 0, Math.PI * 2);
  ctx.fillStyle = '#ff5c5c';
  ctx.shadowColor = 'rgba(255, 92, 92, 0.8)';
  ctx.shadowBlur = 10;
  ctx.fill();
  ctx.restore();
}

function drawRobot(ctx, view, dpr) {
  const pose = STATE.pose;
  if (!pose || pose.frame !== 'map') return;
  const [sx, sy] = worldToScreen(pose.x, pose.y, view);
  ctx.save();
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.translate(sx, sy);
  ctx.rotate(-(pose.yaw || 0));

  ctx.beginPath();
  ctx.moveTo(13, 0);
  ctx.lineTo(-8, -7.5);
  ctx.lineTo(-4.5, 0);
  ctx.lineTo(-8, 7.5);
  ctx.closePath();
  ctx.fillStyle = '#3ddc97';
  ctx.shadowColor = 'rgba(61, 220, 151, 0.85)';
  ctx.shadowBlur = 12;
  ctx.fill();
  ctx.shadowBlur = 0;
  ctx.strokeStyle = '#0b2a1e';
  ctx.lineWidth = 1.2;
  ctx.stroke();
  ctx.restore();
}

function bindMap() {
  const canvas = $('#map');
  const wrap = $('#map-wrap');
  if (!canvas || !wrap) return;

  canvas.addEventListener('click', (event) => {
    const view = computeView();
    if (!view) return;
    const rect = canvas.getBoundingClientRect();
    const point = screenToWorld(event.clientX - rect.left, event.clientY - rect.top, view);
    setGoal(point.x, point.y, null, true);
  });

  let moveQueued = false;
  canvas.addEventListener('mousemove', (event) => {
    if (moveQueued) return;
    moveQueued = true;
    requestAnimationFrame(() => {
      moveQueued = false;
      const view = computeView();
      if (!view) return;
      const rect = canvas.getBoundingClientRect();
      const point = screenToWorld(event.clientX - rect.left, event.clientY - rect.top, view);
      $('#map-coords').textContent = `x ${point.x.toFixed(2)} · y ${point.y.toFixed(2)}`;
    });
  });

  if (window.ResizeObserver) {
    new ResizeObserver(() => drawMap()).observe(wrap);
  } else {
    window.addEventListener('resize', () => drawMap());
  }
  $('#fit-map')?.addEventListener('click', () => drawMap());
}

function setGoal(x, y, yaw, fromClick = false) {
  if (!Number.isFinite(Number(x)) || !Number.isFinite(Number(y))) return;
  const goal = {
    x: Math.round(Number(x) * 100) / 100,
    y: Math.round(Number(y) * 100) / 100,
    yaw: yaw === null || yaw === undefined ? (STATE.goal?.yaw || 0) : Number(yaw),
  };
  STATE.goal = goal;
  setGoalInputs(goal.x, goal.y, goal.yaw, fromClick);
  drawMap();
}

function setGoalInputs(x, y, yaw, fromClick) {
  const gx = $('#goal-x');
  const gy = $('#goal-y');
  const gyaw = $('#goal-yaw');
  if (gx && document.activeElement !== gx) gx.value = Number(x).toFixed(2);
  if (gy && document.activeElement !== gy) gy.value = Number(y).toFixed(2);
  if (gyaw && document.activeElement !== gyaw) gyaw.value = String(Math.round((Number(yaw) * 180) / Math.PI));
  if (fromClick) {
    $('#map-coords').textContent = `已选目标 x ${Number(x).toFixed(2)} · y ${Number(y).toFixed(2)}`;
  }
}

function readGoal() {
  const x = Number($('#goal-x').value);
  const y = Number($('#goal-y').value);
  const yawDeg = Number($('#goal-yaw').value || 0);
  if (!Number.isFinite(x) || !Number.isFinite(y) || $('#goal-x').value === '' || $('#goal-y').value === '') {
    toast('请先填写目标 X / Y，或直接点击地图选点', 'warn', 3200);
    return null;
  }
  return { x, y, yaw: (yawDeg * Math.PI) / 180 };
}

/* ------------------------------------------------------------------ logs */
function updateLogs(logs) {
  if (!Array.isArray(logs)) return;
  const list = $('#log-list');
  if (!list) return;
  const nearBottom = list.scrollHeight - list.scrollTop - list.clientHeight < 36;
  let added = false;
  for (const entry of logs) {
    if (STATE.logsSeen.has(entry.id)) continue;
    STATE.logsSeen.add(entry.id);
    const item = document.createElement('li');
    item.className = `log-item ${entry.level || 'info'}`;
    item.innerHTML = `
      <span class="log-time">${shortTime(entry.t)}</span>
      <span class="log-dot"></span>
      <span class="log-msg">${esc(entry.msg)}</span>`;
    list.appendChild(item);
    added = true;
  }
  while (list.children.length > 120) list.removeChild(list.firstChild);
  if (added && nearBottom) list.scrollTop = list.scrollHeight;
}

/* ------------------------------------------------------------------ poll */
async function pollState() {
  try {
    const state = await api('/api/state');
    if (STATE.failCount >= 2) toast('已恢复与面板后端的连接', 'success', 2200);
    STATE.failCount = 0;
    applyServerState(state);
    updateStatus(state);
    updateLogs(state.logs);
    drawMap();
    if (STATE.pathVersion !== state.path?.version) {
      loadPath();
    }
  } catch (error) {
    STATE.failCount += 1;
    if (STATE.failCount === 2) {
      setDisconnected();
    }
  }
}

async function loadPath() {
  try {
    const payload = await api('/api/path');
    STATE.path = payload.poses || [];
    STATE.pathVersion = payload.version;
    drawMap();
  } catch (error) {
    /* 忽略：Nav2 未启动时没有路径 */
  }
}

function setDisconnected() {
  for (const id of ['pill-clock', 'pill-nav2', 'pill-gazebo', 'pill-governed']) {
    const pill = $(`#${id}`);
    if (!pill) continue;
    pill.classList.remove('ok', 'warn');
    pill.classList.add('off');
    const value = $('.pill-value', pill);
    if (value) value.textContent = '离线';
  }
  const banner = $('#banner');
  if (banner) {
    banner.classList.remove('hidden', 'error');
    banner.classList.add('error');
    $('#banner-text').textContent = '与面板后端断开连接，正在自动重试…（检查 fishbot_panel 节点是否仍在运行）';
  }
}

/* ------------------------------------------------------------------ controls */
async function postControl(path, body, successMessage, type = 'success') {
  try {
    const result = await api(path, { method: 'POST', body: JSON.stringify(body || {}) });
    if (successMessage) toast(successMessage, type, 2400);
    return result;
  } catch (error) {
    toast(error.message, 'error', 4200);
    return null;
  }
}

function jogVector(direction) {
  const speed = STATE.jogSpeed;
  const turn = Math.min(1.6, speed * 5.0);
  switch (direction) {
    case 'forward': return { vx: speed, wz: 0 };
    case 'back': return { vx: -speed * 0.6, wz: 0 };
    case 'left': return { vx: 0, wz: turn };
    case 'right': return { vx: 0, wz: -turn };
    default: return { vx: 0, wz: 0 };
  }
}

function startJog(direction, button) {
  if (STATE.estop) return;
  stopJog(false);
  activeJogButton = button || null;
  button?.classList.add('active');
  STATE.mode = 'manual';
  $$('#mode-switch button').forEach((item) => item.classList.toggle('active', item.dataset.mode === 'manual'));
  const send = () => {
    const vector = jogVector(direction);
    api('/api/teleop', { method: 'POST', body: JSON.stringify(vector) }).catch((error) => {
      if (Date.now() - STATE.lastErrorAt > 2500) {
        STATE.lastErrorAt = Date.now();
        toast(error.message, 'warn', 3000);
      }
    });
  };
  send();
  jogInterval = setInterval(send, 120);
}

function stopJog(notify = true) {
  if (jogInterval) {
    clearInterval(jogInterval);
    jogInterval = null;
  }
  activeJogButton?.classList.remove('active');
  activeJogButton = null;
  if (notify) {
    api('/api/teleop', { method: 'POST', body: JSON.stringify({ vx: 0, wz: 0 }) }).catch(() => {});
  }
}

function bindTeleop() {
  $$('.jog').forEach((button) => {
    const direction = button.dataset.jog;
    if (direction === 'stop') {
      button.addEventListener('pointerdown', (event) => {
        event.preventDefault();
        stopJog();
      });
      return;
    }
    button.addEventListener('pointerdown', (event) => {
      event.preventDefault();
      if (STATE.estop) return;
      startJog(direction, button);
    });
    button.addEventListener('pointerup', () => stopJog());
    button.addEventListener('pointerleave', () => { if (activeJogButton === button) stopJog(); });
    button.addEventListener('pointercancel', () => stopJog());
  });
  window.addEventListener('pointerup', () => { if (jogInterval) stopJog(); });

  const slider = $('#jog-speed');
  const label = $('#jog-speed-val');
  const sync = () => {
    STATE.jogSpeed = Number(slider.value);
    label.textContent = `${STATE.jogSpeed.toFixed(2)} m/s`;
    const pct = ((STATE.jogSpeed - 0.05) / 0.45) * 100;
    slider.style.setProperty('--fill', `${clamp(pct, 0, 100)}%`);
  };
  slider.addEventListener('input', sync);
  sync();

  const keyDirs = {
    KeyW: 'forward', ArrowUp: 'forward',
    KeyS: 'back', ArrowDown: 'back',
    KeyA: 'left', ArrowLeft: 'left',
    KeyD: 'right', ArrowRight: 'right',
  };
  const typing = () => {
    const element = document.activeElement;
    if (!element) return false;
    return ['INPUT', 'TEXTAREA', 'SELECT'].includes(element.tagName) || element.isContentEditable;
  };
  window.addEventListener('keydown', (event) => {
    if (typing() || event.ctrlKey || event.metaKey || event.altKey) return;
    const direction = keyDirs[event.code];
    if (!direction) return;
    event.preventDefault();
    if (pressedKeys.has(event.code)) return;
    pressedKeys.add(event.code);
    startJog(direction, null);
  });
  window.addEventListener('keyup', (event) => {
    if (!pressedKeys.has(event.code)) return;
    pressedKeys.delete(event.code);
    stopJog();
  });
  window.addEventListener('blur', () => { pressedKeys.clear(); stopJog(); });
}

function bindButtons() {
  $('#auto-apply').addEventListener('change', (event) => {
    STATE.autoApply = event.target.checked;
    try { localStorage.setItem('fishbot.autoApply', String(STATE.autoApply)); } catch (error) { /* ignore */ }
    toast(STATE.autoApply ? '已开启：改动即应用' : '已关闭自动应用，请手动点击应用', 'info', 2200);
  });

  for (const group of ['planner', 'speed']) {
    $(`#${group}-apply`)?.addEventListener('click', () => applyGroup(group, { auto: false }));
    $(`#${group}-reset`)?.addEventListener('click', async () => {
      const result = await postControl('/api/params/reset', { group }, null);
      if (!result) return;
      STATE.dirty[group] = false;
      const merged = { ...STATE.values[group], ...(result.values || {}) };
      STATE.values[group] = merged;
      for (const key of Object.keys(merged)) setParamUI(group, key, merged[key]);
      toast(group === 'planner' ? '规划器参数已恢复默认' : '速度参数已恢复默认', 'success', 2400);
    });
  }

  $('#mode-switch').addEventListener('click', async (event) => {
    const button = event.target.closest('button[data-mode]');
    if (!button) return;
    const mode = button.dataset.mode;
    const result = await postControl('/api/mode', { mode }, null);
    if (!result) return;
    STATE.mode = mode;
    if (mode === 'manual') stopJog();
    $$('#mode-switch button').forEach((item) => item.classList.toggle('active', item.dataset.mode === mode));
    toast(mode === 'manual' ? '已切换手动模式（Nav2 导航已取消）' : '已切换自动模式（Nav2 控制）', 'info', 2200);
  });

  $('#estop').addEventListener('click', async () => {
    const active = !STATE.estop;
    const result = await postControl('/api/estop', { active }, active ? '急停已触发！' : '急停已解除', active ? 'error' : 'success');
    if (!result) return;
    STATE.estop = Boolean(result.estop);
    if (STATE.estop) stopJog(false);
    $('#estop').classList.toggle('active', STATE.estop);
    $('#estop').setAttribute('aria-pressed', String(STATE.estop));
    $('#estop-note').classList.toggle('show', STATE.estop);
  });

  $('#preview-btn').addEventListener('click', async () => {
    const goal = readGoal();
    if (!goal) return;
    const button = $('#preview-btn');
    button.disabled = true;
    const previous = button.textContent;
    button.textContent = '规划中…';
    try {
      const result = await api('/api/preview', { method: 'POST', body: JSON.stringify(goal) });
      STATE.goal = goal;
      drawMap();
      toast(`预览路径已生成：${result.poses} 个点 · ${Number(result.planning_time_ms).toFixed(1)} ms`, 'success', 3200);
      loadPath();
    } catch (error) {
      toast(error.message, 'error', 4600);
    } finally {
      button.disabled = false;
      button.textContent = previous;
    }
  });

  $('#navigate-btn').addEventListener('click', async () => {
    const goal = readGoal();
    if (!goal) return;
    const button = $('#navigate-btn');
    button.disabled = true;
    const previous = button.textContent;
    button.textContent = '发送中…';
    try {
      const result = await api('/api/navigate', { method: 'POST', body: JSON.stringify(goal) });
      STATE.goal = goal;
      STATE.mode = 'auto';
      drawMap();
      toast(result.message || '导航已启动', 'success', 2600);
    } catch (error) {
      toast(error.message, 'error', 4600);
    } finally {
      button.disabled = false;
      button.textContent = previous;
    }
  });

  $('#cancel-btn').addEventListener('click', () => postControl('/api/cancel', {}, '取消请求已发送', 'warn'));

  $('#save-btn').addEventListener('click', async () => {
    const result = await postControl('/api/save', {}, null);
    if (result) toast(`参数已保存：${prettyPath(result.path)}`, 'success', 3600);
  });

  $('#load-btn').addEventListener('click', async () => {
    const result = await postControl('/api/load', {}, null);
    if (!result) return;
    STATE.dirty.planner = false;
    STATE.dirty.speed = false;
    toast('已读取存档并应用到 Nav2', 'success', 2800);
    setTimeout(pollState, 120);
  });

  $('#sync-btn').addEventListener('click', async () => {
    const result = await postControl('/api/sync', {}, null);
    if (!result) return;
    for (const group of ['planner', 'speed']) {
      const values = result.values?.[group];
      if (!values) continue;
      STATE.values[group] = { ...STATE.values[group], ...values };
      for (const key of Object.keys(values)) setParamUI(group, key, values[key]);
      STATE.dirty[group] = false;
    }
    toast('已从运行中的 Nav2 节点读取参数', 'success', 2600);
  });

  $('#clear-log').addEventListener('click', () => {
    $('#log-list').innerHTML = '';
  });

  const goalInputs = ['#goal-x', '#goal-y', '#goal-yaw'];
  for (const selector of goalInputs) {
    $(selector)?.addEventListener('change', () => {
      if ($('#goal-x').value === '' || $('#goal-y').value === '') return;
      const goal = readGoal();
      if (!goal) return;
      STATE.goal = goal;
      drawMap();
    });
  }
}

/* ------------------------------------------------------------------ boot */
async function boot() {
  try {
    const auto = localStorage.getItem('fishbot.autoApply');
    if (auto !== null) STATE.autoApply = auto === 'true';
    $('#auto-apply').checked = STATE.autoApply;
  } catch (error) { /* ignore */ }

  bindMap();
  bindTeleop();
  bindButtons();

  try {
    const schema = await api('/api/schema');
    renderSchema(schema);
  } catch (error) {
    toast(`加载参数定义失败：${error.message}`, 'error', 6000);
    return;
  }

  await pollState();
  await loadMap();
  await loadPath();

  STATE.pollTimer = setInterval(pollState, 450);
  STATE.pathTimer = setInterval(() => {
    if (STATE.lastState) loadPath();
  }, 900);
}

document.addEventListener('DOMContentLoaded', boot);
