/**
 * 26NUEDC-H Digital Twin Interactive UI & Canvas Renderers
 * Shared between standalone index.html and Antigravity generative_ui artifact.
 */

import {
  BEAM_HALF_CM,
  BALL_RADIUS_CM,
  TASK_POS_CM,
  TASK_NEG_CM,
  TASK_LIMIT_S,
  LAP_LENGTH_MM,
  TRACK_STRAIGHT_MM,
  TRACK_RADIUS_MM,
  WD40_PRESETS,
  MAIN_DEFAULTS,
  TASK3_DEFAULTS,
  PLANT_DEFAULTS,
  CHASSIS_DEFAULTS,
  computeBandwidthGains,
  trackPoseFromDistance,
  OpenLoopPlan,
  Task3FSM,
  DigitalTwinSim,
  BenchmarkRunner,
  clamp,
} from "./engine.js";

// ==================== THEME PALETTE ====================

function parseColorRgb(str, fallback = [128, 128, 128]) {
  if (!str) return fallback;
  const s = str.trim();
  const hex = s.match(/^#([0-9a-f]{3}|[0-9a-f]{6})$/i);
  if (hex) {
    let h = hex[1];
    if (h.length === 3) h = h[0] + h[0] + h[1] + h[1] + h[2] + h[2];
    return [parseInt(h.slice(0, 2), 16), parseInt(h.slice(2, 4), 16), parseInt(h.slice(4, 6), 16)];
  }
  const rgb = s.match(/rgba?\(\s*([0-9.]+)[,\s]+([0-9.]+)[,\s]+([0-9.]+)/i);
  if (rgb) return [Number(rgb[1]), Number(rgb[2]), Number(rgb[3])];
  return fallback;
}

function isDarkColor(str) {
  const [r, g, b] = parseColorRgb(str, [245, 245, 245]);
  const lum = (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255;
  return lum < 0.5;
}

function readCanvasTheme() {
  const cs = getComputedStyle(document.documentElement);
  const v = (name, fb) => cs.getPropertyValue(name).trim() || fb;
  const bg = v("--card", v("--background", "#ffffff"));
  const pageBg = v("--background", "#f4f6f9");
  const dark =
    document.documentElement.dataset.theme === "dark" ||
    document.documentElement.classList.contains("dark") ||
    (!document.documentElement.dataset.theme &&
      !document.documentElement.classList.contains("light") &&
      isDarkColor(pageBg));

  return {
    dark,
    bg,
    pageBg,
    border: v("--border", dark ? "#2a3340" : "#d8dfe8"),
    cardBorder: v("--card-border", dark ? "#26303d" : "#e2e7ef"),
    fg: v("--foreground", dark ? "#e6edf3" : "#17212b"),
    muted: v("--muted-foreground", dark ? "#96a3b3" : "#596778"),
    primary: v("--primary", dark ? "#4aa8f0" : "#0b67b2"),
    accent: v("--accent", dark ? "#f0b429" : "#b45309"),
    success: v("--success", dark ? "#34d399" : "#0f766e"),
    warning: v("--warning", dark ? "#f0b429" : "#b45309"),
    error: v("--error", dark ? "#f87171" : "#dc2626"),
    chart1: v("--chart-1", dark ? "#4aa8f0" : "#0b67b2"),
    chart2: v("--chart-2", dark ? "#f0b429" : "#b45309"),
    chart3: v("--chart-3", dark ? "#34d399" : "#0f766e"),
    chart4: v("--chart-4", dark ? "#f87171" : "#dc2626"),
    chart5: v("--chart-5", dark ? "#94a3b8" : "#475569"),
    surfaceSubtle: dark ? "rgba(255,255,255,0.035)" : "rgba(15,23,42,0.03)",
    metalLight: dark ? "#8da0b5" : "#cfd7e1",
    metalDark: dark ? "#334155" : "#64748b",
    gridLine: dark ? "rgba(255,255,255,0.08)" : "rgba(15,23,42,0.08)",
    camBg: "#0d131a",
    oledBg: "#071117",
    oledFg: "#6ee7f2",
    oledDim: "#265763",
  };
}

// ==================== DPI-AWARE CANVAS HELPER ====================

function setupHiDpiCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(100, Math.round(rect.width));
  const h = Math.max(60, Math.round(rect.height));
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w, h };
}

function fmtSigned(n, digits = 2) {
  const s = Number.isFinite(n) ? n.toFixed(digits) : "0.00";
  return (n >= 0 ? "+" : "") + s;
}

// ==================== TABLIST CONTROLLER (modern-web-guidance) ====================

function bindTablist(tablistEl, onSelect) {
  const tabs = Array.from(tablistEl.querySelectorAll('[role="tab"]'));
  const panels = tabs.map((t) => document.getElementById(t.dataset.panel));

  function activate(targetTab, focusTab = false) {
    const activePanelId = targetTab.dataset.panel;
    tabs.forEach((tab, idx) => {
      const selected = tab === targetTab;
      tab.setAttribute("aria-selected", String(selected));
      tab.toggleAttribute("focusgroupstart", selected);
      if (tab.tabIndex !== undefined && !("focusGroup" in HTMLElement.prototype)) {
        tab.tabIndex = selected ? 0 : -1;
      }
      const panel = panels[idx];
      if (!panel) return;
      if (panel.id === activePanelId) {
        panel.removeAttribute("hidden");
        if (panel.querySelector("button,input,select,textarea,canvas") === null) {
          panel.tabIndex = 0;
        }
      } else {
        panel.hidden = "until-found";
        panel.removeAttribute("tabindex");
      }
    });
    targetTab.scrollIntoView?.({ block: "nearest", inline: "nearest", container: "nearest" });
    if (focusTab) targetTab.focus();
    if (onSelect) onSelect(targetTab.dataset.key, targetTab);
  }

  tabs.forEach((tab, idx) => {
    tab.addEventListener("click", () => activate(tab, false));
    tab.addEventListener("keydown", (e) => {
      // Fallback arrow navigation when native focusgroup is unsupported
      if (e.key === "ArrowRight") {
        e.preventDefault();
        activate(tabs[(idx + 1) % tabs.length], true);
      } else if (e.key === "ArrowLeft") {
        e.preventDefault();
        activate(tabs[(idx - 1 + tabs.length) % tabs.length], true);
      } else if (e.key === "Home") {
        e.preventDefault();
        activate(tabs[0], true);
      } else if (e.key === "End") {
        e.preventDefault();
        activate(tabs[tabs.length - 1], true);
      }
    });
  });

  // Sync tab selection when find-in-page reveals a hidden="until-found" panel
  panels.forEach((panel, idx) => {
    if (!panel) return;
    panel.addEventListener("beforematch", () => activate(tabs[idx], false));
  });

  // Initialize keyboard roving tabindex fallback
  if (!("focusGroup" in HTMLElement.prototype)) {
    tabs.forEach((t) => {
      t.tabIndex = t.getAttribute("aria-selected") === "true" ? 0 : -1;
    });
  }

  return { activateByKey: (key) => { const found = tabs.find((t) => t.dataset.key === key); if (found) activate(found, false); } };
}

// ==================== SHARED HTML TEMPLATE ====================

export function buildWorkbenchMarkup({ includeThemeToggle = false } = {}) {
  const themeBtn = includeThemeToggle
    ? `<button type="button" id="btn-theme" class="dt-btn" aria-label="切换明暗主题">主题</button>`
    : "";

  return `
<div class="dt-shell">
  <!-- Compact Header -->
  <header class="dt-header">
    <div class="dt-brand">
      <div class="dt-logo-badge" aria-hidden="true">H</div>
      <div class="min-w-0">
        <h1 class="dt-title">26NUEDC-H 车载平衡滚球数字孪生台</h1>
        <p class="dt-subtitle">MSPM0G3507 底盘 + MaixCAM2 视觉级联 + ZDT Y42 闭环步进 · 50Hz 惯性前馈复刻</p>
      </div>
    </div>
    <div class="dt-header-actions">
      <button type="button" id="btn-pause" class="dt-btn dt-btn-primary">暂停</button>
      <div class="dt-seg" role="group" aria-label="仿真倍速">
        <button type="button" class="dt-seg-btn" data-speed="0.25">0.25x</button>
        <button type="button" class="dt-seg-btn" data-speed="0.5">0.5x</button>
        <button type="button" class="dt-seg-btn is-active" data-speed="1">1x</button>
      </div>
      <button type="button" id="btn-reset" class="dt-btn">重置</button>
      ${themeBtn}
    </div>
  </header>

  <!-- Mission Tabs -->
  <nav class="dt-tablist-wrap" aria-label="赛题任务切换">
    <div id="mission-tabs" class="dt-tablist" focusgroup="tablist nomemory" role="tablist" aria-label="赛题任务">
      <button type="button" role="tab" id="mt-hold" data-key="hold" data-panel="mp-shared" aria-selected="true" focusgroupstart>HOLD / Q6 稳球</button>
      <button type="button" role="tab" id="mt-task3" data-key="task3" data-panel="mp-shared" aria-selected="false">TASK3 ±5cm 走位</button>
      <button type="button" role="tab" id="mt-task4" data-key="task4" data-panel="mp-shared" aria-selected="false">T4 A→B 惯性前馈</button>
      <button type="button" role="tab" id="mt-task56" data-key="task56" data-panel="mp-shared" aria-selected="false">T5/6 稳球循迹一圈</button>
    </div>
  </nav>

  <!-- Main Workspace -->
  <main id="mp-shared" class="dt-workspace">
    <!-- Left Primary Visual Stage -->
    <section class="dt-stage" aria-label="实时仿真台">
      <!-- 1. Mechanical Physics Rig -->
      <div class="dt-card dt-rig-card">
        <div class="dt-hud-bar">
          <div class="dt-hud-left">
            <span id="hud-mode-badge" class="dt-status-chip">HOLD</span>
            <span id="hud-phase-text" class="dt-hud-phase">拖动钢球拨动，或点击标尺设定 Q6 目标位</span>
          </div>
          <div class="dt-hud-metrics">
            <span>x <strong id="kpi-x" class="dt-num">+0.00</strong> cm</span>
            <span>θ <strong id="kpi-theta" class="dt-num">+0.0°</strong></span>
            <span>t <strong id="kpi-time" class="dt-num">0.00</strong> s</span>
            <span id="kpi-extra-wrap">RMS <strong id="kpi-extra" class="dt-num">0.00</strong> cm</span>
          </div>
        </div>
        <div class="dt-canvas-rig-wrap">
          <canvas id="canvas-rig" aria-label="车载平衡滚球 2D 物理力学仿真画布"></canvas>
        </div>
        <!-- Quick Disturbance & Action Bar -->
        <div class="dt-action-bar">
          <div class="dt-action-group">
            <button type="button" id="btn-mission-cta" class="dt-btn dt-btn-primary">Q6 锁当前球位</button>
            <button type="button" id="btn-task3-confirm" class="dt-btn dt-btn-warn" hidden>确认发车 START</button>
            <button type="button" id="btn-poke-left" class="dt-btn">左推一脚</button>
            <button type="button" id="btn-poke-right" class="dt-btn">右推一脚</button>
            <button type="button" id="btn-chassis-kick" class="dt-btn">底盘急加速</button>
            <button type="button" id="btn-occlude" class="dt-btn">遮挡丢球 0.8s</button>
          </div>
          <div class="dt-seg" role="group" aria-label="WD-40 摩擦状态预设">
            <button type="button" class="dt-seg-btn" data-wd40="rusty">生锈</button>
            <button type="button" class="dt-seg-btn is-active" data-wd40="nominal">标称</button>
            <button type="button" class="dt-seg-btn" data-wd40="wd40">WD-40</button>
          </div>
        </div>
      </div>

      <!-- 2. Dual Hardware Twins Row -->
      <div class="dt-twins-row">
        <!-- MaixCAM2 640x180 Synthetic View + Touch Strip -->
        <div class="dt-card">
          <div class="dt-card-head">
            <h2 class="dt-card-title">MaixCAM2 视觉与触控屏</h2>
            <span id="cam-status-tag" class="dt-mini-meta dt-num">25 FPS · YOLO26n</span>
          </div>
          <div class="dt-canvas-cam-wrap">
            <canvas id="canvas-cam" aria-label="MaixCAM2 模拟摄像头画面与可点击触摸按键"></canvas>
          </div>
          <div class="dt-cam-touch-hint">点击屏幕底部触控条可切换 HOLD / Q6 / TASK3 / 急停 / 归零 / 前馈</div>
        </div>

        <!-- MSPM0G3507 OLED + Track/Signal Flow + UART1 -->
        <div class="dt-card">
          <div class="dt-card-head">
            <h2 class="dt-card-title">MSPM0G3507 底盘与 50Hz 惯性前馈</h2>
            <span id="uart-status-tag" class="dt-mini-meta dt-num">UART1 OK · 0 丢帧</span>
          </div>
          <div class="dt-canvas-chassis-wrap">
            <canvas id="canvas-chassis" aria-label="底盘 OLED、8 路灰度、5832mm 赛道与级联信号流"></canvas>
          </div>
          <div id="uart-hex-line" class="dt-hex-bar dt-num" title="32 字节小端序 CRC16-Modbus 惯性帧">A5 5A 01 1A ...</div>
        </div>
      </div>

      <!-- 3. 4-Channel Oscilloscope -->
      <div class="dt-card">
        <div class="dt-card-head dt-scope-head">
          <h2 class="dt-card-title">4 通道实时示波器（10s 滚动窗口）</h2>
          <div class="dt-scope-toggles" role="group" aria-label="示波器通道开关">
            <label class="dt-chip-check"><input type="checkbox" data-ch="pos" checked><span>位置 x/ref</span></label>
            <label class="dt-chip-check"><input type="checkbox" data-ch="vel" checked><span>球速 v/ref</span></label>
            <label class="dt-chip-check"><input type="checkbox" data-ch="theta" checked><span>电机角 θ/ff</span></label>
            <label class="dt-chip-check"><input type="checkbox" data-ch="accel"><span>ω / 底盘a</span></label>
          </div>
        </div>
        <div class="dt-canvas-scope-wrap">
          <canvas id="canvas-scope" aria-label="实时四通道控制波形示波器"></canvas>
          <div id="scope-tooltip" class="dt-scope-tooltip dt-num" hidden></div>
        </div>
      </div>
    </section>

    <!-- Right Control & Lab Drawer -->
    <aside class="dt-panel dt-card" aria-label="参数调优与对比实验面板">
      <div id="panel-tabs" class="dt-tablist dt-panel-tablist" focusgroup="tablist nomemory" role="tablist" aria-label="调参面板标签">
        <button type="button" role="tab" id="pt-main" data-key="main" data-panel="pp-main" aria-selected="true" focusgroupstart>调参</button>
        <button type="button" role="tab" id="pt-task3" data-key="task3" data-panel="pp-task3" aria-selected="false">TASK3</button>
        <button type="button" role="tab" id="pt-ff" data-key="ff" data-panel="pp-ff" aria-selected="false">前馈/物理</button>
        <button type="button" role="tab" id="pt-bench" data-key="bench" data-panel="pp-bench" aria-selected="false">对比实验</button>
      </div>

      <!-- Tab Panel 1: Main Cascade PID -->
      <div id="pp-main" role="tabpanel" aria-labelledby="pt-main">
        <div class="dt-panel-body">
          <div class="dt-field-block">
            <div class="dt-row-between">
              <span class="dt-label">控制架构</span>
              <div class="dt-seg" role="group" aria-label="控制架构">
                <button type="button" class="dt-seg-btn is-active" data-arch="cascade">三级级联</button>
                <button type="button" class="dt-seg-btn" data-arch="flat_pid">单环 PD</button>
              </div>
            </div>
            <p class="dt-helper">把“前馈/物理”里的机械零偏拉到 +2.5° 再切换架构，即可直观看到级联积分结构如何消除静差。</p>
          </div>

          <div class="dt-switch-row">
            <label for="sw-wn-link">ωn 极点联动调参（§4.3 公式）</label>
            <input id="sw-wn-link" type="checkbox" switch>
          </div>
          <div id="row-wn" class="dt-slider-row">
            <div class="dt-slider-head"><label for="sl-wn">带宽 ωn</label><span id="val-wn" class="dt-num">3.00 rad/s</span></div>
            <input id="sl-wn" type="range" min="1.2" max="4.8" step="0.1" value="3.0">
          </div>

          <div class="dt-switch-row">
            <label for="sw-v-from-pos">高速差分球速 v_from_pos</label>
            <input id="sw-v-from-pos" type="checkbox" switch checked>
          </div>
          <div class="dt-switch-row">
            <label for="sw-dir-invert">电机方向翻转 dir_invert</label>
            <input id="sw-dir-invert" type="checkbox" switch>
          </div>

          <div class="dt-section-divider">位置外环（cm → cm/s）</div>
          <div id="sliders-main-pos"></div>

          <div class="dt-section-divider">速度内环与加速度阻尼（cm/s → °/s）</div>
          <div id="sliders-main-vel"></div>

          <div class="dt-section-divider">单环 PD 对比参数</div>
          <div id="sliders-flat-pid"></div>

          <div class="dt-export-row">
            <button type="button" id="btn-export-main-copy" class="dt-btn">复制 ctrl_config.json</button>
            <button type="button" id="btn-export-main-dl" class="dt-btn dt-btn-primary">下载 JSON</button>
          </div>
          <div id="export-toast-main" class="dt-toast" role="status" aria-live="polite"></div>
        </div>
      </div>

      <!-- Tab Panel 2: TASK3 Open-Loop + Calibration -->
      <div id="pp-task3" role="tabpanel" aria-labelledby="pt-task3" hidden="until-found">
        <div class="dt-panel-body">
          <div class="dt-switch-row">
            <label for="sw-ol-enable">启用双段开环走位 ol_enable</label>
            <input id="sw-ol-enable" type="checkbox" switch checked>
          </div>
          <div class="dt-switch-row">
            <label for="sw-arm-skip">免回正直接发车 arm_skip</label>
            <input id="sw-arm-skip" type="checkbox" switch>
          </div>
          <div class="dt-switch-row">
            <label for="sw-arm-confirm">配平完等待手动 START</label>
            <input id="sw-arm-confirm" type="checkbox" switch>
          </div>

          <div class="dt-mini-canvas-box">
            <div class="dt-row-between">
              <span class="dt-label">反对称梯形倾角预览</span>
              <span id="ol-plan-summary" class="dt-mini-meta dt-num">T1/T2</span>
            </div>
            <canvas id="canvas-ol-wave" aria-label="TASK3 开环倾角时间表预览"></canvas>
          </div>

          <div id="sliders-task3"></div>

          <div class="dt-cal-box">
            <div class="dt-row-between">
              <span class="dt-label">闭式反解标定建议（§4.1）</span>
              <button type="button" id="btn-adopt-cal" class="dt-btn dt-btn-primary" disabled>一键采纳</button>
            </div>
            <pre id="cal-report-log" class="dt-cal-pre dt-num">点击“重跑 TASK3”完成一趟走位后，此处将给出实测反解的 ol_a1 / ol_a2 标定建议。</pre>
          </div>

          <div class="dt-export-row">
            <button type="button" id="btn-export-t3-copy" class="dt-btn">复制 task3_config.json</button>
            <button type="button" id="btn-export-t3-dl" class="dt-btn dt-btn-primary">下载 JSON</button>
          </div>
          <div id="export-toast-t3" class="dt-toast" role="status" aria-live="polite"></div>
        </div>
      </div>

      <!-- Tab Panel 3: Feedforward & Plant Physics -->
      <div id="pp-ff" role="tabpanel" aria-labelledby="pt-ff" hidden="until-found">
        <div class="dt-panel-body">
          <div class="dt-switch-row">
            <label for="sw-ff-enable">启用底盘惯性前馈 ff_enabled</label>
            <input id="sw-ff-enable" type="checkbox" switch>
          </div>
          <div class="dt-switch-row">
            <label for="sw-scurve">底盘五次 S 曲线加减速</label>
            <input id="sw-scurve" type="checkbox" switch checked>
          </div>
          <div class="dt-switch-row">
            <label for="sw-uart-cut">模拟断开 UART1（测试超时释出）</label>
            <input id="sw-uart-cut" type="checkbox" switch>
          </div>

          <div class="dt-ff-diag">
            <div class="dt-row-between">
              <span class="dt-label">前馈门控与三路分量</span>
              <span id="ff-gate-badge" class="dt-status-chip">disabled</span>
            </div>
            <div class="dt-ff-bars">
              <div class="dt-ff-bar-row"><span>PWM率</span><div class="dt-bar-track"><div id="bar-ff-pwm" class="dt-bar-fill"></div></div><span id="val-ff-pwm" class="dt-num">+0.00°</span></div>
              <div class="dt-ff-bar-row"><span>编码器</span><div class="dt-bar-track"><div id="bar-ff-enc" class="dt-bar-fill"></div></div><span id="val-ff-enc" class="dt-num">+0.00°</span></div>
              <div class="dt-ff-bar-row"><span>IMU轴</span><div class="dt-bar-track"><div id="bar-ff-imu" class="dt-bar-fill"></div></div><span id="val-ff-imu" class="dt-num">+0.00°</span></div>
            </div>
            <div id="ff-bias-info" class="dt-helper dt-num">IMU 零偏学习: 待收敛 · 目标角: +0.00°</div>
          </div>

          <div class="dt-section-divider">前馈增益（ff_*）</div>
          <div id="sliders-ff"></div>

          <div class="dt-section-divider">机械与视觉干扰参数（Plant）</div>
          <div id="sliders-plant"></div>
          <div class="dt-row-between dt-field-block">
            <span class="dt-label">执行器滞后模型</span>
            <div class="dt-seg" role="group" aria-label="执行器滞后模型">
              <button type="button" class="dt-seg-btn" data-motor="instant">instant</button>
              <button type="button" class="dt-seg-btn is-active" data-motor="slew">slew</button>
              <button type="button" class="dt-seg-btn" data-motor="hold">hold</button>
            </div>
          </div>
        </div>
      </div>

      <!-- Tab Panel 4: Headless A/B Benchmarks -->
      <div id="pp-bench" role="tabpanel" aria-labelledby="pt-bench" hidden="until-found">
        <div class="dt-panel-body">
          <div class="dt-row-between">
            <span class="dt-label">一键确定性 A/B 基准实验</span>
            <button type="button" id="btn-run-bench" class="dt-btn dt-btn-primary">运行 4 组对比</button>
          </div>
          <p id="bench-status" class="dt-helper">在浏览器内离线运行仓库同款物理模型，验证每项设计决策的定量收益。</p>
          <div id="bench-results" class="dt-bench-list"></div>
        </div>
      </div>
    </aside>
  </main>
</div>`;
}

// ==================== SHARED CSS ====================

export function buildBaseStyles({ artifactMode = false } = {}) {
  const tokenBlock = artifactMode
    ? `
/* Host provides semantic tokens: --background, --card, --card-border, --border, --foreground, --muted-foreground, --primary, --accent, --success, --warning, --error, --chart-1..6 */
:root {
  color-scheme: light dark;
}
`
    : `
:root {
  --background: #f3f5f8;
  --card: #ffffff;
  --card-border: #e1e6ee;
  --border: #cfd7e2;
  --foreground: #141e29;
  --muted-foreground: #536172;
  --primary: #0b67b2;
  --primary-foreground: #ffffff;
  --accent: #b45309;
  --success: #0f766e;
  --warning: #b45309;
  --error: #dc2626;
  --chart-1: #0b67b2;
  --chart-2: #b45309;
  --chart-3: #0f766e;
  --chart-4: #dc2626;
  --chart-5: #475569;
  color-scheme: light;
}
@media (prefers-color-scheme: dark) {
  :root:not([data-theme="light"]) {
    --background: #0d1218;
    --card: #151c25;
    --card-border: #232d3b;
    --border: #2f3c4e;
    --foreground: #e6edf3;
    --muted-foreground: #96a3b3;
    --primary: #4aa8f0;
    --primary-foreground: #07121c;
    --accent: #f0b429;
    --success: #34d399;
    --warning: #f0b429;
    --error: #f87171;
    --chart-1: #4aa8f0;
    --chart-2: #f0b429;
    --chart-3: #34d399;
    --chart-4: #f87171;
    --chart-5: #94a3b8;
    color-scheme: dark;
  }
}
:root[data-theme="dark"] {
  --background: #0d1218;
  --card: #151c25;
  --card-border: #232d3b;
  --border: #2f3c4e;
  --foreground: #e6edf3;
  --muted-foreground: #96a3b3;
  --primary: #4aa8f0;
  --primary-foreground: #07121c;
  --accent: #f0b429;
  --success: #34d399;
  --warning: #f0b429;
  --error: #f87171;
  --chart-1: #4aa8f0;
  --chart-2: #f0b429;
  --chart-3: #34d399;
  --chart-4: #f87171;
  --chart-5: #94a3b8;
  color-scheme: dark;
}
:root[data-theme="light"] {
  color-scheme: light;
}
`;

  return `${tokenBlock}
*, *::before, *::after { box-sizing: border-box; }
html, body {
  margin: 0;
  padding: 0;
  background: var(--background);
  color: var(--foreground);
  font-family: "Inter", "Noto Sans SC", "PingFang SC", system-ui, -apple-system, sans-serif;
  font-size: 14px;
  line-height: 1.45;
  -webkit-font-smoothing: antialiased;
  overflow-x: clip;
  accent-color: var(--primary);
}
.dt-shell {
  width: 100%;
  max-width: 1520px;
  margin: 0 auto;
  padding: 12px 14px 24px;
  container-type: inline-size;
}
.dt-num { font-variant-numeric: tabular-nums; font-family: "JetBrains Mono", "SFMono-Regular", ui-monospace, Menlo, monospace; }

/* Header */
.dt-header {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 10px 16px;
  padding-bottom: 10px;
  border-bottom: 1px solid var(--card-border);
}
.dt-brand { display: flex; align-items: center; gap: 11px; min-width: 0; }
.dt-logo-badge {
  width: 34px; height: 34px; flex: none;
  display: grid; place-items: center;
  border-radius: 9px;
  background: var(--primary);
  color: var(--primary-foreground);
  font-weight: 800; font-size: 16px; letter-spacing: -0.02em;
}
.dt-title {
  margin: 0;
  font-size: clamp(1rem, 0.9rem + 0.6vw, 1.3rem);
  font-weight: 700;
  letter-spacing: -0.015em;
  line-height: 1.25;
}
.dt-subtitle { margin: 2px 0 0; font-size: 12px; color: var(--muted-foreground); }
.dt-header-actions { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }

/* Tabs (modern-web-guidance: border underline indicator, horizontal scroll, no wrapping) */
.dt-tablist-wrap {
  margin-top: 8px;
  border-bottom: 1px solid var(--card-border);
}
.dt-tablist {
  display: flex;
  overflow-x: auto;
  scrollbar-width: none;
  scroll-snap-type: inline proximity;
  gap: 2px;
}
.dt-tablist::-webkit-scrollbar { display: none; }
.dt-tablist [role="tab"] {
  position: relative;
  flex: none;
  scroll-snap-align: start;
  border: 0;
  background: transparent;
  color: var(--muted-foreground);
  font: inherit;
  font-size: 13px;
  font-weight: 600;
  padding: 9px 14px;
  cursor: pointer;
  white-space: nowrap;
  transition: color 0.15s ease;
}
.dt-tablist [role="tab"]:hover { color: var(--foreground); }
.dt-tablist [role="tab"]:focus-visible { outline: 2px solid var(--primary); outline-offset: -2px; border-radius: 4px; }
.dt-tablist [role="tab"][aria-selected="true"] { color: var(--primary); }
.dt-tablist [role="tab"][aria-selected="true"]::after {
  content: "";
  position: absolute;
  inset: auto 0 0;
  border-block-end: 3px solid var(--primary);
}
.dt-panel-tablist { border-bottom: 1px solid var(--card-border); padding: 0 6px; }
.dt-panel-tablist [role="tab"] { padding: 10px 10px; font-size: 13px; }

/* Workspace Grid */
.dt-workspace {
  display: grid;
  grid-template-columns: minmax(0, 1fr);
  gap: 12px;
  margin-top: 12px;
  align-items: start;
}
@container (min-width: 1020px) {
  .dt-workspace {
    grid-template-columns: minmax(0, 1.62fr) minmax(320px, 0.9fr);
  }
}
.dt-stage { display: flex; flex-direction: column; gap: 12px; min-width: 0; }
.dt-twins-row { display: grid; grid-template-columns: minmax(0, 1fr); gap: 12px; }
@container (min-width: 720px) {
  .dt-twins-row { grid-template-columns: minmax(0, 1fr) minmax(0, 1.15fr); }
}

/* Cards */
.dt-card {
  background: var(--card);
  border: 1px solid var(--border);
  border-radius: 12px;
  overflow: hidden;
  min-width: 0;
}
.dt-card-head {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 9px 12px;
  border-bottom: 1px solid var(--card-border);
}
.dt-card-title { margin: 0; font-size: 13px; font-weight: 650; letter-spacing: -0.01em; }
.dt-mini-meta { font-size: 12px; color: var(--muted-foreground); }

/* Rig HUD */
.dt-hud-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 6px 12px;
  padding: 8px 12px;
  border-bottom: 1px solid var(--card-border);
  font-size: 12px;
}
.dt-hud-left { display: flex; align-items: center; gap: 8px; min-width: 0; }
.dt-hud-phase { color: var(--muted-foreground); font-size: 12px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; max-width: 340px; }
.dt-hud-metrics { display: flex; flex-wrap: wrap; gap: 10px; font-size: 12px; color: var(--muted-foreground); }
.dt-hud-metrics strong { color: var(--foreground); font-weight: 700; margin-left: 2px; }
.dt-status-chip {
  display: inline-flex; align-items: center;
  padding: 2px 8px; border-radius: 999px;
  font-size: 12px; font-weight: 700; letter-spacing: 0.02em;
  background: color-mix(in srgb, var(--primary) 14%, transparent);
  color: var(--primary);
  border: 1px solid color-mix(in srgb, var(--primary) 30%, transparent);
}
.dt-status-chip.is-ok {
  background: color-mix(in srgb, var(--success) 15%, transparent);
  color: var(--success);
  border-color: color-mix(in srgb, var(--success) 32%, transparent);
}
.dt-status-chip.is-warn {
  background: color-mix(in srgb, var(--warning) 16%, transparent);
  color: var(--warning);
  border-color: color-mix(in srgb, var(--warning) 35%, transparent);
}
.dt-status-chip.is-err {
  background: color-mix(in srgb, var(--error) 15%, transparent);
  color: var(--error);
  border-color: color-mix(in srgb, var(--error) 35%, transparent);
}

/* Canvases */
[hidden] { display: none !important; }
.dt-canvas-rig-wrap { position: relative; width: 100%; aspect-ratio: 16 / 6.8; min-height: 220px; }
.dt-canvas-rig-wrap canvas { width: 100%; height: 100%; display: block; cursor: grab; touch-action: none; }
.dt-canvas-rig-wrap canvas.is-dragging { cursor: grabbing; }
.dt-canvas-cam-wrap { position: relative; width: 100%; aspect-ratio: 16 / 6.3; min-height: 148px; background: #0d131a; }
.dt-canvas-cam-wrap canvas { width: 100%; height: 100%; display: block; cursor: pointer; }
.dt-cam-touch-hint { padding: 6px 12px; font-size: 12px; color: var(--muted-foreground); border-top: 1px solid var(--card-border); }
.dt-canvas-chassis-wrap { position: relative; width: 100%; aspect-ratio: 16 / 5.7; min-height: 148px; }
.dt-canvas-chassis-wrap canvas { width: 100%; height: 100%; display: block; }
.dt-hex-bar {
  padding: 6px 12px;
  font-size: 12px;
  color: var(--muted-foreground);
  border-top: 1px solid var(--card-border);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.dt-canvas-scope-wrap { position: relative; width: 100%; height: 210px; }
.dt-canvas-scope-wrap canvas { width: 100%; height: 100%; display: block; cursor: crosshair; }
.dt-scope-tooltip {
  position: absolute; top: 8px; right: 10px;
  pointer-events: none;
  padding: 4px 8px;
  border-radius: 6px;
  background: var(--card);
  border: 1px solid var(--border);
  font-size: 12px;
  color: var(--foreground);
  box-shadow: 0 2px 10px rgba(0, 0, 0, 0.14);
}
.dt-scope-toggles { display: flex; flex-wrap: wrap; gap: 6px; }
.dt-chip-check {
  display: inline-flex; align-items: center; gap: 5px;
  font-size: 12px; color: var(--foreground); cursor: pointer;
  padding: 2px 7px; border-radius: 999px;
  border: 1px solid var(--card-border);
  user-select: none;
}
.dt-chip-check input { margin: 0; width: 13px; height: 13px; cursor: pointer; }

/* Buttons & Segmented Controls */
.dt-action-bar {
  display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
  gap: 8px; padding: 9px 12px; border-top: 1px solid var(--card-border);
}
.dt-action-group { display: flex; flex-wrap: wrap; gap: 6px; }
.dt-btn {
  display: inline-flex; align-items: center; justify-content: center; gap: 5px;
  border: 1px solid var(--border);
  background: var(--background);
  color: var(--foreground);
  font: inherit; font-size: 12px; font-weight: 600;
  padding: 5px 10px; border-radius: 7px;
  cursor: pointer; white-space: nowrap;
  transition: background 0.15s ease, border-color 0.15s ease, transform 0.08s ease;
}
.dt-btn:hover:not(:disabled) { border-color: var(--primary); }
.dt-btn:active:not(:disabled) { transform: translateY(1px); }
.dt-btn:focus-visible { outline: 2px solid var(--primary); outline-offset: 2px; }
.dt-btn:disabled { opacity: 0.45; cursor: not-allowed; }
.dt-btn-primary { background: var(--primary); color: var(--primary-foreground); border-color: var(--primary); }
.dt-btn-primary:hover:not(:disabled) { filter: brightness(1.08); }
.dt-btn-warn { background: var(--warning); color: #ffffff; border-color: var(--warning); }

.dt-seg {
  display: inline-flex; border: 1px solid var(--border);
  border-radius: 7px; overflow: hidden; background: var(--background);
}
.dt-seg-btn {
  border: 0; background: transparent; color: var(--muted-foreground);
  font: inherit; font-size: 12px; font-weight: 600;
  padding: 4px 9px; cursor: pointer; white-space: nowrap;
}
.dt-seg-btn + .dt-seg-btn { border-left: 1px solid var(--card-border); }
.dt-seg-btn.is-active { background: var(--primary); color: var(--primary-foreground); }
.dt-seg-btn:focus-visible { outline: 2px solid var(--primary); outline-offset: -2px; }

/* Right Panel */
.dt-panel { display: flex; flex-direction: column; min-width: 0; }
.dt-panel-body { display: flex; flex-direction: column; gap: 9px; padding: 12px; }
.dt-row-between { display: flex; align-items: center; justify-content: space-between; gap: 8px; }
.dt-label { font-size: 12px; font-weight: 650; color: var(--foreground); }
.dt-helper { margin: 0; font-size: 12px; color: var(--muted-foreground); line-height: 1.4; }
.dt-field-block { display: flex; flex-direction: column; gap: 5px; }
.dt-section-divider {
  font-size: 12px; font-weight: 700; color: var(--muted-foreground);
  padding-top: 6px; margin-top: 2px;
  border-top: 1px solid var(--card-border);
}

/* Native Switch + Feature-Detected Fallback (modern-web-guidance) */
.dt-switch-row {
  display: flex; align-items: center; justify-content: space-between; gap: 10px;
  font-size: 12px; color: var(--foreground);
}
.dt-switch-row label { cursor: pointer; flex: 1; }
input[type="checkbox"][switch] {
  accent-color: var(--primary);
  margin: 0;
  cursor: pointer;
}
input[type="checkbox"][switch]:focus-visible {
  outline: 2px solid var(--primary);
  outline-offset: 3px;
}
/* Fallback pill toggle when browser lacks native switch attribute */
.no-native-switch input[type="checkbox"][switch] {
  appearance: none;
  -webkit-appearance: none;
  width: 36px; height: 20px; flex: none;
  border-radius: 999px;
  background: var(--border);
  position: relative;
  transition: background 0.16s ease;
}
.no-native-switch input[type="checkbox"][switch]::before {
  content: "";
  position: absolute;
  top: 2px; left: 2px;
  width: 16px; height: 16px;
  border-radius: 50%;
  background: #ffffff;
  box-shadow: 0 1px 3px rgba(0, 0, 0, 0.25);
  transition: transform 0.16s ease;
}
.no-native-switch input[type="checkbox"][switch]:checked {
  background: var(--primary);
}
.no-native-switch input[type="checkbox"][switch]:checked::before {
  transform: translateX(16px);
}

/* Sliders + @supports not fallback */
.dt-slider-row { display: flex; flex-direction: column; gap: 2px; }
.dt-slider-head { display: flex; justify-content: space-between; font-size: 12px; }
.dt-slider-head label { color: var(--foreground); }
.dt-slider-head span { color: var(--primary); font-weight: 600; }
.dt-slider-row input[type="range"] { width: 100%; margin: 0; cursor: pointer; accent-color: var(--primary); }
@supports not (accent-color: var(--primary)) {
  .dt-slider-row input[type="range"] { appearance: none; -webkit-appearance: none; background: transparent; height: 18px; }
  .dt-slider-row input[type="range"]::-webkit-slider-runnable-track { height: 6px; border-radius: 3px; background: var(--border); }
  .dt-slider-row input[type="range"]::-webkit-slider-thumb { -webkit-appearance: none; width: 14px; height: 14px; border-radius: 50%; background: var(--primary); margin-top: -4px; }
}

/* Open-loop preview, Calibration box, FF diag */
.dt-mini-canvas-box { border: 1px solid var(--card-border); border-radius: 8px; padding: 8px; background: var(--background); }
.dt-mini-canvas-box canvas { width: 100%; height: 96px; display: block; margin-top: 6px; }
.dt-cal-box { border: 1px solid var(--card-border); border-radius: 8px; padding: 8px; background: var(--background); display: flex; flex-direction: column; gap: 6px; }
.dt-cal-pre { margin: 0; font-size: 12px; white-space: pre-wrap; color: var(--foreground); line-height: 1.4; }
.dt-ff-diag { border: 1px solid var(--card-border); border-radius: 8px; padding: 8px; background: var(--background); display: flex; flex-direction: column; gap: 7px; }
.dt-ff-bars { display: flex; flex-direction: column; gap: 5px; }
.dt-ff-bar-row { display: grid; grid-template-columns: 44px 1fr 56px; align-items: center; gap: 6px; font-size: 12px; }
.dt-bar-track { height: 7px; background: var(--card-border); border-radius: 4px; position: relative; overflow: hidden; }
.dt-bar-fill { position: absolute; top: 0; bottom: 0; left: 50%; width: 0%; background: var(--warning); border-radius: 3px; }
.dt-export-row { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; padding-top: 6px; border-top: 1px solid var(--card-border); }
.dt-toast { min-height: 16px; font-size: 12px; color: var(--success); }

/* Benchmark Cards */
.dt-bench-list { display: flex; flex-direction: column; gap: 10px; }
.dt-bench-card { border: 1px solid var(--card-border); border-radius: 9px; padding: 9px; background: var(--background); display: flex; flex-direction: column; gap: 6px; }
.dt-bench-card h3 { margin: 0; font-size: 12.5px; font-weight: 700; }
.dt-bench-card canvas { width: 100%; height: 108px; display: block; }
.dt-bench-table { width: 100%; border-collapse: collapse; font-size: 12px; }
.dt-bench-table th, .dt-bench-table td { text-align: left; padding: 3px 4px; border-bottom: 1px solid var(--card-border); }
.dt-bench-table th { color: var(--muted-foreground); font-weight: 600; }
.dt-swatch { display: inline-block; width: 9px; height: 9px; border-radius: 2px; margin-right: 4px; vertical-align: middle; }
`;
}

// ==================== SLIDER DEFINITIONS ====================

const SLIDER_SPECS = {
  mainPos: [
    { key: "kp_far", label: "kp_far 远端", min: 0.4, max: 3.5, step: 0.05, fmt: (v) => v.toFixed(2) },
    { key: "kp_near", label: "kp_near 近端", min: 0.4, max: 3.5, step: 0.05, fmt: (v) => v.toFixed(2) },
    { key: "a_brake_cms2", label: "a_brake 制动上限", min: 4, max: 32, step: 1, fmt: (v) => `${v.toFixed(0)} cm/s²` },
    { key: "v_max_cms", label: "v_max 目标速度", min: 5, max: 24, step: 0.5, fmt: (v) => `${v.toFixed(1)} cm/s` },
    { key: "ki_x", label: "ki_x 外环积分", min: 0, max: 1.5, step: 0.05, fmt: (v) => v.toFixed(2) },
  ],
  mainVel: [
    { key: "kv_far", label: "kv_far 速度环", min: 1.0, max: 10.0, step: 0.1, fmt: (v) => v.toFixed(1) },
    { key: "kv_near", label: "kv_near 近端", min: 1.0, max: 10.0, step: 0.1, fmt: (v) => v.toFixed(1) },
    { key: "ka_far", label: "ka_far 超前阻尼", min: 0.0, max: 4.0, step: 0.05, fmt: (v) => v.toFixed(2) },
    { key: "ka_near", label: "ka_near 近端", min: 0.0, max: 4.0, step: 0.05, fmt: (v) => v.toFixed(2) },
    { key: "max_motor_deg", label: "max_motor_deg 行程", min: 10, max: 40, step: 1, fmt: (v) => `${v.toFixed(0)}°` },
  ],
  flatPid: [
    { key: "flat_kp", label: "单环 Kp", min: 0.5, max: 5.0, step: 0.1, fmt: (v) => v.toFixed(1) },
    { key: "flat_kd", label: "单环 Kd", min: 0.1, max: 3.0, step: 0.05, fmt: (v) => v.toFixed(2) },
  ],
  task3: [
    { key: "ol_theta_deg", label: "ol_theta 幅值", min: 4, max: 16, step: 0.5, fmt: (v) => `${v.toFixed(1)}°` },
    { key: "ol_a1_cms2", label: "ol_a1 (0→+5)", min: 10, max: 70, step: 0.5, fmt: (v) => `${v.toFixed(1)} cm/s²` },
    { key: "ol_a2_cms2", label: "ol_a2 (+5→-5)", min: 10, max: 70, step: 0.5, fmt: (v) => `${v.toFixed(1)} cm/s²` },
    { key: "ol_ramp_ms", label: "ol_ramp 斜坡", min: 50, max: 400, step: 10, fmt: (v) => `${v.toFixed(0)} ms` },
    { key: "ol_flip_ms", label: "ol_flip 反向", min: 100, max: 700, step: 20, fmt: (v) => `${v.toFixed(0)} ms` },
    { key: "ol_dwell_ms", label: "ol_dwell 停顿", min: 100, max: 800, step: 20, fmt: (v) => `${v.toFixed(0)} ms` },
    { key: "ol_lead_ms", label: "ol_lead 提前量", min: 0, max: 60, step: 2, fmt: (v) => `${v.toFixed(0)} ms` },
  ],
  ff: [
    { key: "ff_k_pwm", label: "ff_k_pwm", min: 0, max: 0.006, step: 0.0002, fmt: (v) => v.toFixed(4) },
    { key: "ff_k_encoder", label: "ff_k_encoder", min: 0, max: 0.006, step: 0.0002, fmt: (v) => v.toFixed(4) },
    { key: "ff_k_imu", label: "ff_k_imu", min: 0, max: 0.03, step: 0.001, fmt: (v) => v.toFixed(3) },
    { key: "ff_max_deg", label: "ff_max_deg 上限", min: 1, max: 12, step: 0.5, fmt: (v) => `${v.toFixed(1)}°` },
    { key: "ff_release_ms", label: "ff_release 释放", min: 100, max: 800, step: 25, fmt: (v) => `${v.toFixed(0)} ms` },
  ],
  plant: [
    { key: "zero_off", label: "机械零偏 zero_off", min: -4.0, max: 4.0, step: 0.1, fmt: (v) => `${fmtSigned(v, 1)}°` },
    { key: "fric", label: "滚阻摩擦 fric", min: 0.0, max: 6.0, step: 0.1, fmt: (v) => `${v.toFixed(1)} cm/s²` },
    { key: "crank", label: "连杆比 crank", min: 2.0, max: 4.5, step: 0.1, fmt: (v) => v.toFixed(1) },
    { key: "fps", label: "视觉帧率 fps", min: 12, max: 40, step: 1, fmt: (v) => `${v.toFixed(0)} Hz` },
    { key: "noise", label: "测量噪声 noise", min: 0.0, max: 0.25, step: 0.01, fmt: (v) => `${(v * 10).toFixed(1)} mm` },
    { key: "drop", label: "随机掉帧率 drop", min: 0.0, max: 0.20, step: 0.01, fmt: (v) => `${Math.round(v * 100)}%` },
    { key: "outlier", label: "离群误检 outlier", min: 0.0, max: 0.12, step: 0.01, fmt: (v) => `${Math.round(v * 100)}%` },
  ],
};

// ==================== CANVAS RENDERERS ====================

function drawRigCanvas(canvas, sim, theme, hoverInfo) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.clearRect(0, 0, w, h);

  // Subtle backdrop
  ctx.fillStyle = theme.pageBg;
  ctx.fillRect(0, 0, w, h);

  // Subtle workbench floor line
  const floorY = h - 30;
  ctx.strokeStyle = theme.border;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(0, floorY);
  ctx.lineTo(w, floorY);
  ctx.stroke();

  // Chassis base (shows wheels spinning in T4/T5-6 or impulse)
  const cx = w * 0.5;
  const chassisMoving = Math.abs(sim.chassis.speedMms) > 1.0 || Math.abs(sim.chassis.accelCms2) > 0.5;
  const chassisShift = chassisMoving ? Math.sin(sim.simTimeMs * 0.008) * Math.min(6, Math.abs(sim.chassis.accelCms2) * 0.05) : 0;
  const baseW = Math.min(w * 0.58, 420);
  const baseH = 26;
  const baseY = floorY - baseH - 14;
  const bx = cx - baseW * 0.5 + chassisShift;

  // Motion road ticks when chassis moves
  if (Math.abs(sim.chassis.speedMms) > 2) {
    ctx.strokeStyle = theme.muted;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = 2;
    const offset = ((sim.chassis.distanceMm * 0.45) % 44 + 44) % 44;
    for (let x = w + 44 - offset; x > -44; x -= 44) {
      ctx.beginPath();
      ctx.moveTo(x, floorY + 8);
      ctx.lineTo(x + 18, floorY + 8);
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }

  // Chassis body
  ctx.fillStyle = theme.dark ? "#1d2633" : "#e5eaf1";
  ctx.strokeStyle = theme.border;
  ctx.lineWidth = 1.5;
  roundRect(ctx, bx, baseY, baseW, baseH, 7);
  ctx.fill();
  ctx.stroke();

  // Wheels
  const wheelR = 14;
  for (const wx of [bx + 36, bx + baseW - 36]) {
    const wy = floorY - wheelR;
    ctx.fillStyle = theme.dark ? "#0f151d" : "#2d3748";
    ctx.beginPath();
    ctx.arc(wx, wy, wheelR, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = theme.metalLight;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(wx, wy, wheelR - 4, 0, Math.PI * 2);
    ctx.stroke();
    // Rotating spoke
    const sa = sim.chassis.wheelAngleRad;
    ctx.beginPath();
    ctx.moveTo(wx - Math.cos(sa) * 7, wy - Math.sin(sa) * 7);
    ctx.lineTo(wx + Math.cos(sa) * 7, wy + Math.sin(sa) * 7);
    ctx.stroke();
  }

  // Beam pivot & physical geometry
  const beamLenPx = Math.min(w * 0.80, 640);
  const pxPerCm = beamLenPx / (2.0 * BEAM_HALF_CM);
  const pivotX = cx + chassisShift;
  const pivotY = baseY - Math.max(84, Math.min(130, h * 0.38));
  const beamDeg = (sim.plant.thetaAct + sim.plant.config.zero_off) / Math.max(0.5, sim.plant.config.crank);
  const beamRad = (beamDeg * Math.PI) / 180.0;

  // Save geometry for pointer hit-testing
  canvas._rigGeom = { pivotX, pivotY, pxPerCm, beamRad, beamLenPx };

  // Fulcrum A-frame support column
  ctx.fillStyle = theme.metalDark;
  ctx.beginPath();
  ctx.moveTo(pivotX - 18, baseY);
  ctx.lineTo(pivotX - 6, pivotY + 6);
  ctx.lineTo(pivotX + 6, pivotY + 6);
  ctx.lineTo(pivotX + 18, baseY);
  ctx.closePath();
  ctx.fill();

  // ZDT Y42 stepper motor housing on the right side (inside wheel span)
  const motorX = pivotX + Math.min(beamLenPx * 0.28, baseW * 0.30);
  const motorY = baseY - 22;
  const crankR = 26;
  const motorRad = (sim.plant.thetaAct * Math.PI) / 180.0;
  const attachLocalX = Math.min(beamLenPx * 0.28, baseW * 0.30);
  const attachX = pivotX + Math.cos(beamRad) * attachLocalX;
  const attachY = pivotY + Math.sin(beamRad) * attachLocalX;
  const crankTipX = motorX + Math.cos(motorRad - Math.PI * 0.5) * crankR;
  const crankTipY = motorY + Math.sin(motorRad - Math.PI * 0.5) * crankR;

  // Motor pedestal
  ctx.fillStyle = theme.dark ? "#202a38" : "#cbd5e1";
  roundRect(ctx, motorX - 24, motorY - 22, 48, 44, 6);
  ctx.fill();
  ctx.strokeStyle = theme.border;
  ctx.stroke();

  // Angular travel gauge arc around motor
  const gaugeR = 38;
  const maxRad = (sim.mainCfg.max_motor_deg * Math.PI) / 180.0;
  const softRad = maxRad * sim.mainCfg.soft_frac;
  ctx.save();
  ctx.translate(motorX, motorY);
  // Soft band arcs
  ctx.strokeStyle = theme.warning;
  ctx.lineWidth = 4;
  ctx.globalAlpha = 0.45;
  ctx.beginPath();
  ctx.arc(0, 0, gaugeR, -Math.PI * 0.5 + softRad, -Math.PI * 0.5 + maxRad);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(0, 0, gaugeR, -Math.PI * 0.5 - maxRad, -Math.PI * 0.5 - softRad);
  ctx.stroke();
  // Neutral arc
  ctx.strokeStyle = theme.muted;
  ctx.globalAlpha = 0.35;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(0, 0, gaugeR, -Math.PI * 0.5 - softRad, -Math.PI * 0.5 + softRad);
  ctx.stroke();
  ctx.globalAlpha = 1;
  // Feedforward angle marker
  if (Math.abs(sim.lastTelem.ff_theta) > 0.08) {
    const ffRad = (sim.lastTelem.ff_theta * Math.PI) / 180.0;
    ctx.strokeStyle = theme.warning;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(Math.cos(-Math.PI * 0.5 + ffRad) * (gaugeR - 6), Math.sin(-Math.PI * 0.5 + ffRad) * (gaugeR - 6));
    ctx.lineTo(Math.cos(-Math.PI * 0.5 + ffRad) * (gaugeR + 5), Math.sin(-Math.PI * 0.5 + ffRad) * (gaugeR + 5));
    ctx.stroke();
  }
  ctx.restore();

  // Connecting pushrod & crank arm
  ctx.strokeStyle = theme.metalLight;
  ctx.lineWidth = 4;
  ctx.lineCap = "round";
  ctx.beginPath();
  ctx.moveTo(crankTipX, crankTipY);
  ctx.lineTo(attachX, attachY);
  ctx.stroke();

  ctx.strokeStyle = theme.primary;
  ctx.lineWidth = 5;
  ctx.beginPath();
  ctx.moveTo(motorX, motorY);
  ctx.lineTo(crankTipX, crankTipY);
  ctx.stroke();

  // Motor hub + status LED
  ctx.fillStyle = theme.foreground;
  ctx.beginPath();
  ctx.arc(motorX, motorY, 5, 0, Math.PI * 2);
  ctx.fill();
  ctx.fillStyle = sim.modeLabel === "STUCK" ? theme.error : sim.modeLabel === "IDLE" ? theme.muted : theme.success;
  ctx.beginPath();
  ctx.arc(motorX - 15, motorY - 14, 3.2, 0, Math.PI * 2);
  ctx.fill();

  // Clean chassis/motor label centered inside chassis bar (away from both wheels)
  ctx.fillStyle = theme.muted;
  ctx.font = "600 12px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.fillText(`MSPM0G3507 底盘 · ZDT Y42 (${fmtSigned(sim.plant.thetaAct, 1)}°)`, pivotX, baseY + baseH * 0.5 + 4);

  // Chassis acceleration arrow indicator cleanly outside the chassis edge
  if (Math.abs(sim.chassis.accelCms2) > 2.0) {
    const dir = sim.chassis.accelCms2 > 0 ? 1 : -1;
    const len = Math.min(72, 20 + Math.abs(sim.chassis.accelCms2) * 0.45);
    const ay = baseY + baseH * 0.5;
    const ax0 = dir > 0 ? bx + baseW + 10 : bx - 10;
    drawArrow(ctx, ax0, ay, ax0 + dir * len, ay, theme.warning, 3);
    ctx.fillStyle = theme.warning;
    ctx.font = "700 12px ui-monospace, monospace";
    ctx.textAlign = dir > 0 ? "left" : "right";
    ctx.fillText(`a=${fmtSigned(sim.chassis.accelCms2, 0)}`, ax0 + dir * (len + 6), ay + 4);
  }

  // ===== ROTATED 25 CM BEAM & STEEL BALL =====
  ctx.save();
  ctx.translate(pivotX, pivotY);
  ctx.rotate(beamRad);

  const halfPx = BEAM_HALF_CM * pxPerCm;
  const beamH = 12;

  // ±1cm tolerance zone around current target (or ±5cm markers in TASK3)
  const targetMarkers = sim.mission === "task3" ? [TASK_NEG_CM, 0, TASK_POS_CM] : [sim.holdTargetCm];
  for (const m of targetMarkers) {
    const mx = m * pxPerCm;
    const isActive = Math.abs(m - sim.lastTelem.x_ref) < 0.1;
    ctx.fillStyle = isActive ? "rgba(15, 118, 110, 0.20)" : "rgba(100, 116, 139, 0.12)";
    if (theme.dark && isActive) ctx.fillStyle = "rgba(52, 211, 153, 0.22)";
    ctx.fillRect(mx - pxPerCm, -beamH * 0.5 - 22, pxPerCm * 2, 22);
  }

  // Brushed aluminum beam bar
  const grad = ctx.createLinearGradient(0, -beamH * 0.5, 0, beamH * 0.5);
  grad.addColorStop(0, theme.dark ? "#94a3b8" : "#dce3ec");
  grad.addColorStop(0.5, theme.dark ? "#64748b" : "#b8c4d4");
  grad.addColorStop(1, theme.dark ? "#334155" : "#8b9bb0");
  ctx.fillStyle = grad;
  roundRect(ctx, -halfPx - 8, -beamH * 0.5, beamLenPx + 16, beamH, 3);
  ctx.fill();
  ctx.strokeStyle = theme.dark ? "#cbd5e1" : "#64748b";
  ctx.lineWidth = 1;
  ctx.stroke();

  // End stops
  ctx.fillStyle = theme.metalDark;
  ctx.fillRect(-halfPx - 9, -beamH * 0.5 - 16, 8, 22);
  ctx.fillRect(halfPx + 1, -beamH * 0.5 - 16, 8, 22);

  // Ruler ticks (-12..+12 cm)
  ctx.strokeStyle = theme.dark ? "#1e293b" : "#334155";
  ctx.lineWidth = 1;
  ctx.font = "600 12px ui-monospace, monospace";
  ctx.textAlign = "center";
  for (let cm = -12; cm <= 12; cm++) {
    const tx = cm * pxPerCm;
    const isMajor = cm === -10 || cm === -5 || cm === 0 || cm === 5 || cm === 10;
    ctx.beginPath();
    ctx.moveTo(tx, -beamH * 0.5);
    ctx.lineTo(tx, isMajor ? beamH * 0.5 : 0);
    ctx.stroke();
    if (isMajor) {
      ctx.fillStyle = cm === 0 || Math.abs(cm) === 5 ? theme.fg : theme.muted;
      ctx.fillText(cm === 0 ? "O" : `${cm > 0 ? "+" : ""}${cm}`, tx, beamH * 0.5 + 17);
    }
  }

  // Active target triangle chevron
  const refPx = sim.lastTelem.x_ref * pxPerCm;
  ctx.fillStyle = theme.success;
  ctx.beginPath();
  ctx.moveTo(refPx, -beamH * 0.5 - 2);
  ctx.lineTo(refPx - 6, -beamH * 0.5 - 12);
  ctx.lineTo(refPx + 6, -beamH * 0.5 - 12);
  ctx.closePath();
  ctx.fill();

  // Ball physical rendering
  const ballR = Math.max(13, BALL_RADIUS_CM * pxPerCm * 0.72);
  const ballX = sim.plant.x * pxPerCm;
  const ballY = -beamH * 0.5 - ballR;

  // Contact shadow
  ctx.fillStyle = "rgba(0,0,0,0.28)";
  ctx.beginPath();
  ctx.ellipse(ballX, -beamH * 0.5, ballR * 0.85, 3, 0, 0, Math.PI * 2);
  ctx.fill();

  // Metallic sphere shading
  const bGrad = ctx.createRadialGradient(ballX - ballR * 0.35, ballY - ballR * 0.38, ballR * 0.12, ballX, ballY, ballR);
  const isWd40 = sim.plantCfg.wd40_preset === "wd40";
  const isRusty = sim.plantCfg.wd40_preset === "rusty";
  if (isRusty) {
    bGrad.addColorStop(0, "#d8c3a5");
    bGrad.addColorStop(0.5, "#8b6d55");
    bGrad.addColorStop(1, "#3b2a20");
  } else if (isWd40) {
    bGrad.addColorStop(0, "#ffffff");
    bGrad.addColorStop(0.35, "#cfe9ff");
    bGrad.addColorStop(0.85, "#47627d");
    bGrad.addColorStop(1, "#1e293b");
  } else {
    bGrad.addColorStop(0, "#f8fafc");
    bGrad.addColorStop(0.45, "#94a3b8");
    bGrad.addColorStop(1, "#1e293b");
  }
  ctx.fillStyle = bGrad;
  ctx.beginPath();
  ctx.arc(ballX, ballY, ballR, 0, Math.PI * 2);
  ctx.fill();

  // Subtle rolling spin notch so user feels real angular rotation
  ctx.save();
  ctx.translate(ballX, ballY);
  ctx.rotate(sim.plant.ballSpinRad);
  ctx.strokeStyle = isWd40 ? "rgba(74,168,240,0.55)" : "rgba(255,255,255,0.4)";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, -ballR * 0.65);
  ctx.lineTo(0, -ballR * 0.25);
  ctx.stroke();
  ctx.restore();

  // Highlight outline when hovered/dragging
  if (hoverInfo?.overBall || sim._dragging) {
    ctx.strokeStyle = theme.primary;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(ballX, ballY, ballR + 3, 0, Math.PI * 2);
    ctx.stroke();
  }

  // Velocity vector arrow
  if (Math.abs(sim.plant.v) > 0.8) {
    const vLen = clamp(sim.plant.v * 2.5, 68);
    drawArrow(ctx, ballX, ballY - ballR - 8, ballX + vLen, ballY - ballR - 8, theme.primary, 2.5);
  }

  // Inertial phantom arrow on ball when chassis accelerates
  if (Math.abs(sim.chassis.accelCms2) > 4.0) {
    const iLen = clamp(-sim.chassis.accelCms2 * 0.45, 55);
    drawArrow(ctx, ballX, ballY, ballX + iLen, ballY, theme.error, 2);
  }

  ctx.restore();

  // Pivot pin
  ctx.fillStyle = theme.bg;
  ctx.strokeStyle = theme.primary;
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.arc(pivotX, pivotY, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  // Subtle beam tilt readout near left edge
  ctx.fillStyle = theme.muted;
  ctx.font = "600 12px ui-monospace, monospace";
  ctx.textAlign = "left";
  ctx.fillText(`摆杆 ${fmtSigned(beamDeg, 2)}°`, 12, h - 8);
  if (Math.abs(sim.plant.config.zero_off) > 0.05) {
    ctx.fillStyle = theme.warning;
    ctx.fillText(`机械零偏 ${fmtSigned(sim.plant.config.zero_off, 1)}°`, 120, h - 8);
  }
  ctx.textAlign = "right";
  ctx.fillStyle = theme.muted;
  ctx.fillText(`μ=${sim.plant.config.fric.toFixed(1)} cm/s² (${WD40_PRESETS[sim.plantCfg.wd40_preset]?.label || "自定义"})`, w - 12, h - 8);

  // TASK3 phase progress stepper ribbon on top of canvas
  if (sim.mission === "task3") {
    const phases = ["ARM", "READY", "GO+5", "GO-5", "SETTLE", "DONE"];
    const cur = phases.indexOf(sim.task3Fsm.state);
    const pillW = 58;
    const gap = 6;
    const totalW = phases.length * pillW + (phases.length - 1) * gap;
    let px = (w - totalW) * 0.5;
    const py = 12;
    phases.forEach((p, i) => {
      const done = i < cur;
      const active = i === cur;
      ctx.fillStyle = active ? theme.primary : done ? theme.success : theme.surfaceSubtle;
      ctx.strokeStyle = active ? theme.primary : done ? theme.success : theme.border;
      ctx.lineWidth = 1;
      roundRect(ctx, px, py, pillW, 22, 6);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = active || done ? "#ffffff" : theme.muted;
      ctx.font = "700 12px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText(p, px + pillW * 0.5, py + 15);
      px += pillW + gap;
    });
  }
}

function drawMaixCamCanvas(canvas, sim, theme) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.fillStyle = theme.camBg;
  ctx.fillRect(0, 0, w, h);

  // Top passive status strip (matching MaixCAM2 ctrl_ui.py)
  const topH = 24;
  const botH = 34;
  const viewH = h - topH - botH;
  const viewMidY = topH + viewH * 0.5;

  // Background vignette / metallic groove seen top-down
  const grooveY = viewMidY;
  const padX = 24;
  const spanW = w - padX * 2;
  ctx.fillStyle = "#18212c";
  roundRect(ctx, padX, grooveY - 22, spanW, 44, 6);
  ctx.fill();
  ctx.strokeStyle = "#2b394a";
  ctx.lineWidth = 1.5;
  ctx.stroke();

  // Calibration axis line
  ctx.strokeStyle = "rgba(110, 231, 242, 0.35)";
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.moveTo(padX + 6, grooveY);
  ctx.lineTo(padX + spanW - 6, grooveY);
  ctx.stroke();
  ctx.setLineDash([]);

  // -5, O, +5 reference ticks
  const xToPx = (cm) => padX + spanW * 0.5 + (cm / BEAM_HALF_CM) * (spanW * 0.46);
  for (const m of [-5, 0, 5]) {
    const mx = xToPx(m);
    ctx.strokeStyle = m === 0 ? "#34d399" : "rgba(255,255,255,0.28)";
    ctx.beginPath();
    ctx.moveTo(mx, grooveY - 18);
    ctx.lineTo(mx, grooveY + 18);
    ctx.stroke();
  }

  // Steel ball + YOLO26n bbox
  if (sim.plant.lastDetected) {
    const rawPx = xToPx(clamp(sim.plant.lastRawX, BEAM_HALF_CM));
    const estPx = xToPx(clamp(sim.plant.lastEstX, BEAM_HALF_CM));
    const ballPx = xToPx(clamp(sim.plant.x, BEAM_HALF_CM));

    // Actual ball image
    const bg = ctx.createRadialGradient(ballPx - 4, grooveY - 4, 2, ballPx, grooveY, 13);
    bg.addColorStop(0, "#ffffff");
    bg.addColorStop(0.55, "#9ca3af");
    bg.addColorStop(1, "#27313d");
    ctx.fillStyle = bg;
    ctx.beginPath();
    ctx.arc(ballPx, grooveY, 13, 0, Math.PI * 2);
    ctx.fill();

    // YOLO26n detection box
    ctx.strokeStyle = sim.plant.lastOutlier ? "#f87171" : "#34d399";
    ctx.lineWidth = 2;
    ctx.strokeRect(rawPx - 16, grooveY - 16, 32, 32);
    ctx.fillStyle = sim.plant.lastOutlier ? "#f87171" : "#34d399";
    ctx.font = "600 12px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText(`ball ${sim.plant.lastConf.toFixed(2)}`, rawPx, grooveY - 21);

    // Filtered crosshair
    ctx.strokeStyle = "#4aa8f0";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(estPx - 6, grooveY);
    ctx.lineTo(estPx + 6, grooveY);
    ctx.moveTo(estPx, grooveY - 6);
    ctx.lineTo(estPx, grooveY + 6);
    ctx.stroke();
  } else {
    ctx.fillStyle = "rgba(248, 113, 113, 0.16)";
    ctx.fillRect(padX, topH + 6, spanW, viewH - 12);
    ctx.fillStyle = "#f87171";
    ctx.font = "700 15px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText(sim.modeLabel === "SAFE_LOST" ? "SAFE_LOST · 摆杆缓回水平" : "BALL LOST · 等待检测", w * 0.5, grooveY + 5);
  }

  // Top status bar
  ctx.fillStyle = "rgba(0,0,0,0.6)";
  ctx.fillRect(0, 0, w, topH);
  ctx.fillStyle = "#e6edf3";
  ctx.font = "600 12px ui-monospace, monospace";
  ctx.textAlign = "left";
  ctx.fillText(`${sim.modeLabel}  x:${fmtSigned(sim.lastTelem.x_est, 2)}  ref:${fmtSigned(sim.lastTelem.x_ref, 1)}`, 8, 16);
  ctx.textAlign = "right";
  ctx.fillStyle = sim.lastTelem.ff_active ? "#f0b429" : "#96a3b3";
  ctx.fillText(`FF:${sim.lastTelem.ff_active ? "ON" : "OFF"}`, w - 8, 16);

  // Bottom clickable touch strip
  const btns = [
    { key: "HOLD", label: "HOLD", active: sim.modeLabel === "HOLD" },
    { key: "Q6", label: "Q6", active: sim.modeLabel === "Q6" },
    { key: "TASK3", label: "TASK3", active: sim.modeLabel === "TASK3" },
    { key: "STOP", label: "STOP", active: sim.modeLabel === "IDLE" },
    { key: "ZERO", label: "ZERO", active: false },
    { key: "FF", label: sim.mainCfg.ff_enabled ? "FF:ON" : "FF:0", active: Boolean(sim.mainCfg.ff_enabled) },
  ];
  const bw = w / btns.length;
  canvas._touchButtons = [];
  btns.forEach((b, i) => {
    const x = i * bw;
    const y = h - botH;
    ctx.fillStyle = b.active ? "#0b67b2" : "#1b2430";
    ctx.fillRect(x + 1, y + 1, bw - 2, botH - 2);
    ctx.strokeStyle = b.active ? "#4aa8f0" : "#2f3c4e";
    ctx.lineWidth = 1;
    ctx.strokeRect(x + 1, y + 1, bw - 2, botH - 2);
    ctx.fillStyle = b.active ? "#ffffff" : "#cbd5e1";
    ctx.font = "700 12px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText(b.label, x + bw * 0.5, y + botH * 0.5 + 4);
    canvas._touchButtons.push({ key: b.key, x0: x, y0: y, x1: x + bw, y1: y + botH });
  });
}

function drawChassisCanvas(canvas, sim, theme) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = theme.bg;
  ctx.fillRect(0, 0, w, h);

  const splitX = Math.max(150, Math.min(200, w * 0.44));

  // Left: 0.96" OLED simulation
  const oledPad = 8;
  const oledW = splitX - oledPad * 2;
  const oledH = h - 42;
  ctx.fillStyle = theme.oledBg;
  roundRect(ctx, oledPad, oledPad, oledW, oledH, 6);
  ctx.fill();
  ctx.strokeStyle = "#1f3a47";
  ctx.lineWidth = 1.5;
  ctx.stroke();

  ctx.fillStyle = theme.oledFg;
  ctx.font = "700 12px ui-monospace, monospace";
  ctx.textAlign = "left";
  const mText = sim.mission === "task56" ? "T5/6 STEADY" : sim.mission === "task4" ? "T4 A TO B" : sim.mission === "task3" ? "MAIX TASK3" : "STANDBY";
  ctx.fillText(mText, oledPad + 8, oledPad + 18);
  ctx.strokeStyle = theme.oledDim;
  ctx.beginPath();
  ctx.moveTo(oledPad + 6, oledPad + 24);
  ctx.lineTo(oledPad + oledW - 6, oledPad + 24);
  ctx.stroke();

  const chT = sim.mission === "task4" || sim.mission === "task56" ? sim.chassis.runTimeMs / 1000.0 : sim.simTimeMs / 1000.0;
  ctx.font = "500 12px ui-monospace, monospace";
  ctx.fillText(`T:${chT.toFixed(1)}s  PWM:${sim.chassis.pwm.toFixed(0)}`, oledPad + 8, oledPad + 42);
  ctx.fillText(`D:${sim.chassis.distanceMm.toFixed(0)}mm`, oledPad + 8, oledPad + 59);
  ctx.fillText(`V:${sim.chassis.speedMms.toFixed(0)}mm/s`, oledPad + 8, oledPad + 76);
  if (oledH > 96) {
    ctx.fillStyle = sim.chassis.overtime ? "#f87171" : theme.oledFg;
    ctx.fillText(sim.chassis.finished ? "DONE PASS" : `GYRO:${sim.chassis.yawDeg.toFixed(0)}°`, oledPad + 8, oledPad + 93);
  }

  // 8-channel grayscale sensor bar (L4..L1 R1..R4) below OLED
  const barY = oledPad + oledH + 10;
  const labels = ["L4", "L3", "L2", "L1", "R1", "R2", "R3", "R4"];
  const stepX = oledW / 8;
  for (let i = 0; i < 8; i++) {
    const active = Boolean(sim.chassis.lineMask & (1 << i));
    const sx = oledPad + i * stepX + stepX * 0.5;
    ctx.fillStyle = active ? theme.error : theme.border;
    ctx.beginPath();
    ctx.arc(sx, barY, 5, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = theme.muted;
    ctx.font = "600 10px ui-monospace, monospace";
    // Keep readable >=12px where room permits; only show end labels at 12px
    if (i === 0 || i === 3 || i === 4 || i === 7) {
      ctx.font = "600 12px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText(labels[i][0] + labels[i][1], sx, barY + 18);
    }
  }

  // Vertical divider
  ctx.strokeStyle = theme.cardBorder;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(splitX, 8);
  ctx.lineTo(splitX, h - 8);
  ctx.stroke();

  // Right: Track map (T4 / T5-6) OR live 3-level cascade signal flow (HOLD / TASK3)
  const rx = splitX + 10;
  const rw = w - rx - 10;
  const rh = h - 16;

  if (sim.mission === "task56") {
    // 5832 mm Stadium Oval Track
    const maxW = TRACK_STRAIGHT_MM + 2 * TRACK_RADIUS_MM;
    const maxH = 2 * TRACK_RADIUS_MM;
    const scale = Math.min((rw - 24) / maxW, (rh - 30) / maxH);
    const ox = rx + (rw - TRACK_STRAIGHT_MM * scale) * 0.5;
    const oy = 16 + (rh - 2 * TRACK_RADIUS_MM * scale) * 0.5;

    ctx.strokeStyle = theme.border;
    ctx.lineWidth = 6;
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(ox + TRACK_STRAIGHT_MM * scale, oy);
    ctx.arc(ox + TRACK_STRAIGHT_MM * scale, oy + TRACK_RADIUS_MM * scale, TRACK_RADIUS_MM * scale, -Math.PI * 0.5, Math.PI * 0.5);
    ctx.lineTo(ox, oy + 2 * TRACK_RADIUS_MM * scale);
    ctx.arc(ox, oy + TRACK_RADIUS_MM * scale, TRACK_RADIUS_MM * scale, Math.PI * 0.5, Math.PI * 1.5);
    ctx.stroke();

    // Start/finish bar A
    ctx.strokeStyle = theme.warning;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(ox, oy - 9);
    ctx.lineTo(ox, oy + 9);
    ctx.stroke();

    // Trail
    if (sim.chassis.trail.length > 1) {
      ctx.strokeStyle = theme.primary;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      sim.chassis.trail.forEach((pt, idx) => {
        const px = ox + pt.x * scale;
        const py = oy + pt.y * scale;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    // Car marker
    const cx = ox + sim.chassis.trackX * scale;
    const cy = oy + sim.chassis.trackY * scale;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(sim.chassis.heading);
    ctx.fillStyle = theme.success;
    roundRect(ctx, -7, -4.5, 14, 9, 2);
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = theme.muted;
    ctx.font = "600 12px ui-monospace, monospace";
    ctx.textAlign = "left";
    ctx.fillText(`5832mm 跑道  A 点${sim.chassis.crossLineSeen ? "✓" : ""}`, rx, h - 8);
  } else if (sim.mission === "task4") {
    const lineY = h * 0.45;
    const x0 = rx + 14;
    const x1 = rx + rw - 14;
    ctx.strokeStyle = theme.border;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(x0, lineY);
    ctx.lineTo(x1, lineY);
    ctx.stroke();
    const frac = Math.min(1, Math.max(0, sim.chassis.distanceMm / sim.chassisCfg.task4_target_mm));
    const px = x0 + frac * (x1 - x0);
    ctx.strokeStyle = theme.primary;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(x0, lineY);
    ctx.lineTo(px, lineY);
    ctx.stroke();
    ctx.fillStyle = theme.success;
    roundRect(ctx, px - 9, lineY - 7, 18, 14, 3);
    ctx.fill();
    ctx.fillStyle = theme.fg;
    ctx.font = "700 12px ui-monospace, monospace";
    ctx.textAlign = "left";
    ctx.fillText("A", x0 - 4, lineY + 24);
    ctx.textAlign = "right";
    ctx.fillText("B (1500mm)", x1 + 4, lineY + 24);
    ctx.textAlign = "left";
    ctx.fillStyle = theme.muted;
    ctx.fillText(sim.chassisCfg.smooth_scurve ? "五次 S 曲线 + 软停" : "硬阶跃对比模式", rx, h - 8);
  } else {
    // 3-Level Cascade Signal Flow
    const items = [
      { label: "e_x", val: sim.lastTelem.x_ref - sim.lastTelem.x_est, max: 10, unit: "cm", color: theme.chart1 },
      { label: "v_ref", val: sim.lastTelem.v_ref, max: 14, unit: "cm/s", color: theme.chart3 },
      { label: "ω_fb", val: sim.lastTelem.omega_fb, max: 90, unit: "°/s", color: theme.chart1 },
      { label: "ω_ff", val: sim.lastTelem.omega_ff, max: 30, unit: "°/s", color: theme.chart2 },
      { label: "θ_cmd", val: sim.lastTelem.theta_cmd, max: 30, unit: "°", color: theme.chart4 },
    ];
    ctx.fillStyle = theme.fg;
    ctx.font = "700 12px system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.fillText(sim.mission === "task3" && sim.lastTelem.openloop ? "开环播表旁路级联中" : "实时三级级联信号流", rx, 20);
    const startY = 34;
    const rowH = Math.min(24, (h - 46) / items.length);
    items.forEach((it, idx) => {
      const y = startY + idx * rowH;
      ctx.fillStyle = theme.muted;
      ctx.font = "600 12px ui-monospace, monospace";
      ctx.textAlign = "left";
      ctx.fillText(it.label, rx, y + 12);

      const barX = rx + 46;
      const barW = Math.max(40, rw - 116);
      const midX = barX + barW * 0.5;
      ctx.fillStyle = theme.surfaceSubtle;
      roundRect(ctx, barX, y + 3, barW, 9, 3);
      ctx.fill();
      const norm = clamp(it.val / it.max, 1.0);
      const fillW = Math.abs(norm) * (barW * 0.5);
      ctx.fillStyle = it.color;
      ctx.fillRect(norm >= 0 ? midX : midX - fillW, y + 3, fillW, 9);

      ctx.fillStyle = theme.fg;
      ctx.textAlign = "right";
      ctx.fillText(fmtSigned(it.val, it.max > 15 ? 0 : 1), rx + rw, y + 12);
    });
  }
}

function drawScopeCanvas(canvas, sim, theme, channels, hoverXNorm) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = theme.bg;
  ctx.fillRect(0, 0, w, h);

  const padL = 42;
  const padR = 14;
  const padT = 14;
  const padB = 24;
  const plotW = Math.max(40, w - padL - padR);
  const plotH = Math.max(40, h - padT - padB);
  const midY = padT + plotH * 0.5;

  // Grid
  ctx.strokeStyle = theme.gridLine;
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const gy = padT + (plotH * i) / 4;
    ctx.beginPath();
    ctx.moveTo(padL, gy);
    ctx.lineTo(padL + plotW, gy);
    ctx.stroke();
  }
  ctx.strokeStyle = theme.border;
  ctx.beginPath();
  ctx.moveTo(padL, midY);
  ctx.lineTo(padL + plotW, midY);
  ctx.stroke();

  const hist = sim.history;
  if (hist.length < 2) {
    ctx.fillStyle = theme.muted;
    ctx.font = "500 12px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("等待采样数据…", padL + plotW * 0.5, midY + 4);
    return null;
  }

  const tEnd = hist[hist.length - 1].t;
  const tStart = Math.max(0, tEnd - 10.0);
  const tSpan = Math.max(2.0, tEnd - tStart);
  const tx = (t) => padL + ((t - tStart) / tSpan) * plotW;
  const py = (val, maxAbs) => midY - clamp(val / maxAbs, 1.0) * (plotH * 0.46);

  function plotSeries(getter, maxAbs, color, dash = [], lw = 2) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.setLineDash(dash);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < hist.length; i++) {
      const s = hist[i];
      if (s.t < tStart) continue;
      const x = tx(s.t);
      const y = py(getter(s), maxAbs);
      if (!started) { ctx.moveTo(x, y); started = true; }
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
    ctx.restore();
  }

  if (channels.pos) {
    plotSeries((s) => s.x_ref, 12.5, theme.chart5, [5, 4], 1.5);
    plotSeries((s) => s.x, 12.5, theme.chart1, [], 2.2);
  }
  if (channels.vel) {
    plotSeries((s) => s.v_ref, 25, theme.chart3, [4, 4], 1.3);
    plotSeries((s) => s.v, 25, theme.chart3, [], 1.8);
  }
  if (channels.theta) {
    plotSeries((s) => s.ff_theta, 30, theme.chart2, [3, 3], 1.6);
    plotSeries((s) => s.theta_cmd, 30, theme.chart2, [], 1.9);
  }
  if (channels.accel) {
    plotSeries((s) => s.chassis_accel, 140, theme.chart4, [], 1.6);
    plotSeries((s) => s.omega, 100, theme.chart5, [2, 3], 1.3);
  }

  // Axis labels
  ctx.fillStyle = theme.muted;
  ctx.font = "500 12px ui-monospace, monospace";
  ctx.textAlign = "right";
  ctx.fillText(channels.pos ? "+12" : "+30", padL - 5, padT + 10);
  ctx.fillText("0", padL - 5, midY + 4);
  ctx.fillText(channels.pos ? "-12" : "-30", padL - 5, padT + plotH);

  ctx.textAlign = "left";
  ctx.fillText(`${tStart.toFixed(1)}s`, padL, h - 6);
  ctx.textAlign = "right";
  ctx.fillText(`${tEnd.toFixed(1)}s`, padL + plotW, h - 6);

  // Hover crosshair
  let hovered = null;
  if (hoverXNorm !== null && hoverXNorm >= 0 && hoverXNorm <= 1) {
    const targetT = tStart + hoverXNorm * tSpan;
    let best = hist[0];
    let bestD = Infinity;
    for (const s of hist) {
      const d = Math.abs(s.t - targetT);
      if (d < bestD) { bestD = d; best = s; }
    }
    const cx = tx(best.t);
    ctx.strokeStyle = theme.muted;
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(cx, padT);
    ctx.lineTo(cx, padT + plotH);
    ctx.stroke();
    ctx.setLineDash([]);
    hovered = best;
  }
  return hovered;
}

function drawOpenLoopPreviewCanvas(canvas, sim, theme) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = theme.cardBg || theme.bg;
  ctx.fillRect(0, 0, w, h);

  const previewPlan = new OpenLoopPlan();
  const ok = previewPlan.build(TASK_POS_CM, TASK_NEG_CM - TASK_POS_CM, sim.task3Cfg);
  const midY = h * 0.5;
  ctx.strokeStyle = theme.border;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(8, midY);
  ctx.lineTo(w - 8, midY);
  ctx.stroke();

  if (!ok) {
    ctx.fillStyle = theme.error;
    ctx.font = "600 12px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText(previewPlan.error, w * 0.5, midY + 4);
    return previewPlan;
  }

  const pts = previewPlan.sampleWaveform(140);
  const maxTh = Math.max(10, previewPlan.theta_deg * 1.25);
  const padX = 10;
  const plotW = w - padX * 2;
  ctx.strokeStyle = theme.primary;
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  pts.forEach((p, idx) => {
    const x = padX + (p.t / previewPlan.total_s) * plotW;
    const y = midY - (p.theta / maxTh) * (h * 0.38);
    if (idx === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.stroke();

  // Playhead when active
  if (sim.mission === "task3" && sim.task3Ctrl.plan.active) {
    const curT = sim.task3Ctrl.plan.clock(sim.simTimeMs);
    if (curT >= 0 && curT <= previewPlan.total_s) {
      const px = padX + (curT / previewPlan.total_s) * plotW;
      ctx.strokeStyle = theme.warning;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(px, 6);
      ctx.lineTo(px, h - 6);
      ctx.stroke();
    }
  }
  return previewPlan;
}

function drawBenchChart(canvas, curves, theme, { xMax, yLabel, refLine = null }) {
  const { ctx, w, h } = setupHiDpiCanvas(canvas);
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = theme.bg;
  ctx.fillRect(0, 0, w, h);

  const padL = 36;
  const padR = 10;
  const padT = 22;
  const padB = 20;
  const pw = Math.max(40, w - padL - padR);
  const ph = Math.max(30, h - padT - padB);

  let yMin = Infinity;
  let yMax = -Infinity;
  for (const c of curves) {
    for (const p of c.pts) {
      if (p.y < yMin) yMin = p.y;
      if (p.y > yMax) yMax = p.y;
    }
  }
  if (!Number.isFinite(yMin) || yMin === yMax) { yMin = -6; yMax = 6; }
  const margin = (yMax - yMin) * 0.14;
  yMin -= margin; yMax += margin;

  const mapX = (t) => padL + (t / xMax) * pw;
  const mapY = (y) => padT + ph - ((y - yMin) / (yMax - yMin)) * ph;

  ctx.strokeStyle = theme.gridLine;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(padL, mapY(0));
  ctx.lineTo(padL + pw, mapY(0));
  ctx.stroke();

  if (refLine !== null) {
    ctx.strokeStyle = theme.muted;
    ctx.setLineDash([3, 3]);
    ctx.beginPath();
    ctx.moveTo(padL, mapY(refLine));
    ctx.lineTo(padL + pw, mapY(refLine));
    ctx.stroke();
    ctx.setLineDash([]);
  }

  for (const c of curves) {
    ctx.strokeStyle = c.color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    c.pts.forEach((p, idx) => {
      const x = mapX(Math.min(xMax, p.t));
      const y = mapY(p.y);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  ctx.fillStyle = theme.muted;
  ctx.font = "500 12px ui-monospace, monospace";
  ctx.textAlign = "right";
  ctx.fillText(yMax.toFixed(0), padL - 5, padT + 6);
  ctx.fillText(yMin.toFixed(0), padL - 5, padT + ph);
  ctx.textAlign = "left";
  ctx.fillText(yLabel, padL, 13);
  ctx.textAlign = "right";
  ctx.fillText(`${xMax.toFixed(1)}s`, padL + pw, h - 4);
}

function drawArrow(ctx, x0, y0, x1, y1, color, lw = 2) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const ang = Math.atan2(dy, dx);
  const head = 7;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = lw;
  ctx.lineCap = "round";
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1, y1);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - head * Math.cos(ang - 0.45), y1 - head * Math.sin(ang - 0.45));
  ctx.lineTo(x1 - head * Math.cos(ang + 0.45), y1 - head * Math.sin(ang + 0.45));
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function roundRect(ctx, x, y, w, h, r) {
  const rr = Math.min(r, w * 0.5, h * 0.5);
  ctx.beginPath();
  ctx.moveTo(x + rr, y);
  ctx.arcTo(x + w, y, x + w, y + h, rr);
  ctx.arcTo(x + w, y + h, x, y + h, rr);
  ctx.arcTo(x, y + h, x, y, rr);
  ctx.arcTo(x, y, x + w, y, rr);
  ctx.closePath();
}

// ==================== APP BOOTSTRAP ====================

export function mountDigitalTwin(rootEl, { includeThemeToggle = false } = {}) {
  // Feature detect native <input type="checkbox" switch>
  if (!("switch" in HTMLInputElement.prototype)) {
    document.documentElement.classList.add("no-native-switch");
  }

  rootEl.innerHTML = buildWorkbenchMarkup({ includeThemeToggle });
  const sim = new DigitalTwinSim();
  sim.setMission("hold");

  // Sync theme from same-origin parent (e.g. yzsnow.github.io blog iframe)
  let parentHtmlForTheme = null;
  if (includeThemeToggle && window.parent && window.parent !== window) {
    try {
      parentHtmlForTheme = window.parent.document.documentElement;
      const isParentDark =
        parentHtmlForTheme.classList.contains("dark") ||
        parentHtmlForTheme.dataset.theme === "dark";
      document.documentElement.dataset.theme = isParentDark ? "dark" : "light";
    } catch {
      parentHtmlForTheme = null;
    }
  }

  let theme = readCanvasTheme();
  const refreshTheme = () => {
    theme = readCanvasTheme();
    drawAll();
    if (lastBench) renderBenchResults(lastBench);
  };
  window.addEventListener("themechange", refreshTheme);
  window.matchMedia?.("(prefers-color-scheme: dark)").addEventListener("change", refreshTheme);
  if (parentHtmlForTheme) {
    try {
      const parentObserver = new MutationObserver(() => {
        const isParentDark =
          parentHtmlForTheme.classList.contains("dark") ||
          parentHtmlForTheme.dataset.theme === "dark";
        const next = isParentDark ? "dark" : "light";
        if (document.documentElement.dataset.theme !== next) {
          document.documentElement.dataset.theme = next;
          refreshTheme();
        }
      });
      parentObserver.observe(parentHtmlForTheme, { attributes: true, attributeFilter: ["class", "data-theme"] });
    } catch {
      // Cross-origin or sandboxed parent — ignore gracefully
    }
  }

  const $ = (id) => document.getElementById(id);
  const rigCanvas = $("canvas-rig");
  const camCanvas = $("canvas-cam");
  const chassisCanvas = $("canvas-chassis");
  const scopeCanvas = $("canvas-scope");
  const olWaveCanvas = $("canvas-ol-wave");
  const scopeTooltip = $("scope-tooltip");

  const channels = { pos: true, vel: true, theta: true, accel: false };
  let hoverScopeX = null;
  let hoverRigInfo = { overBall: false };
  let lastBench = null;
  const sliderRefs = new Map();

  // Populate slider groups dynamically
  function mountSliders(containerId, specs, getObj, onChangeExtra) {
    const box = $(containerId);
    specs.forEach((sp) => {
      const row = document.createElement("div");
      row.className = "dt-slider-row";
      const val = getObj()[sp.key];
      const inputId = `sl-${containerId}-${sp.key}`;
      row.innerHTML = `
        <div class="dt-slider-head">
          <label for="${inputId}">${sp.label}</label>
          <span id="${inputId}-val" class="dt-num">${sp.fmt(val)}</span>
        </div>
        <input id="${inputId}" type="range" min="${sp.min}" max="${sp.max}" step="${sp.step}" value="${val}">
      `;
      box.appendChild(row);
      const input = row.querySelector("input");
      const valEl = row.querySelector(`#${inputId}-val`);
      sliderRefs.set(`${containerId}.${sp.key}`, { input, valEl, fmt: sp.fmt, getObj, key: sp.key });
      input.addEventListener("input", () => {
        const num = Number(input.value);
        getObj()[sp.key] = num;
        valEl.textContent = sp.fmt(num);
        sim.applyConfigs();
        if (onChangeExtra) onChangeExtra(sp.key, num);
      });
    });
  }

  function syncSlidersFromState() {
    sliderRefs.forEach((ref) => {
      const v = ref.getObj()[ref.key];
      ref.input.value = String(v);
      ref.valEl.textContent = ref.fmt(v);
    });
  }

  mountSliders("sliders-main-pos", SLIDER_SPECS.mainPos, () => sim.mainCfg);
  mountSliders("sliders-main-vel", SLIDER_SPECS.mainVel, () => sim.mainCfg);
  mountSliders("sliders-flat-pid", SLIDER_SPECS.flatPid, () => sim.mainCfg);
  mountSliders("sliders-task3", SLIDER_SPECS.task3, () => sim.task3Cfg, () => updateOlPreview());
  mountSliders("sliders-ff", SLIDER_SPECS.ff, () => sim.mainCfg);
  mountSliders("sliders-plant", SLIDER_SPECS.plant, () => sim.plantCfg, (key) => {
    if (key === "fric") {
      document.querySelectorAll("[data-wd40]").forEach((b) => b.classList.remove("is-active"));
    }
    if (sim.mainCfg.omega_n_link) applyOmegaN();
  });

  // ωn linkage
  const swWnLink = $("sw-wn-link");
  const slWn = $("sl-wn");
  const valWn = $("val-wn");
  function applyOmegaN() {
    const wn = Number(slWn.value);
    valWn.textContent = `${wn.toFixed(2)} rad/s`;
    const g = computeBandwidthGains(wn, sim.plantCfg.crank, sim.plantCfg.roll);
    sim.mainCfg.kp_far = g.kp;
    sim.mainCfg.kp_near = g.kp;
    sim.mainCfg.kv_far = g.kv;
    sim.mainCfg.kv_near = g.kv;
    sim.mainCfg.ka_far = g.ka;
    sim.mainCfg.ka_near = g.ka;
    sim.applyConfigs();
    syncSlidersFromState();
  }
  swWnLink.addEventListener("change", () => {
    sim.mainCfg.omega_n_link = swWnLink.checked ? 1 : 0;
    if (swWnLink.checked) applyOmegaN();
  });
  slWn.addEventListener("input", () => {
    sim.mainCfg.omega_n = Number(slWn.value);
    valWn.textContent = `${sim.mainCfg.omega_n.toFixed(2)} rad/s`;
    if (swWnLink.checked) applyOmegaN();
  });

  // Switches binding
  const bindSwitch = (id, get, set, extra) => {
    const el = $(id);
    if (!el) return;
    el.checked = Boolean(get());
    el.addEventListener("change", () => {
      set(el.checked ? 1 : 0);
      sim.applyConfigs();
      if (extra) extra(el.checked);
    });
  };
  bindSwitch("sw-v-from-pos", () => sim.mainCfg.v_from_pos, (v) => { sim.mainCfg.v_from_pos = v; sim.task3Cfg.v_from_pos = v; });
  bindSwitch("sw-dir-invert", () => sim.mainCfg.dir_invert, (v) => { sim.mainCfg.dir_invert = v; sim.task3Cfg.dir_invert = v; });
  bindSwitch("sw-ol-enable", () => sim.task3Cfg.ol_enable, (v) => { sim.task3Cfg.ol_enable = v; updateOlPreview(); });
  bindSwitch("sw-arm-skip", () => sim.task3Cfg.arm_skip, (v) => { sim.task3Cfg.arm_skip = v; });
  bindSwitch("sw-arm-confirm", () => sim.task3Cfg.arm_confirm, (v) => { sim.task3Cfg.arm_confirm = v; });
  bindSwitch("sw-ff-enable", () => sim.mainCfg.ff_enabled, (v) => { sim.mainCfg.ff_enabled = v; });
  bindSwitch("sw-scurve", () => sim.chassisCfg.smooth_scurve, (v) => { sim.chassisCfg.smooth_scurve = v; });
  bindSwitch("sw-uart-cut", () => sim.chassisCfg.uart_cut, (v) => { sim.chassisCfg.uart_cut = v; });

  // Segmented controls
  document.querySelectorAll("[data-speed]").forEach((btn) => {
    btn.addEventListener("click", () => {
      sim.speedScale = Number(btn.dataset.speed);
      document.querySelectorAll("[data-speed]").forEach((b) => b.classList.toggle("is-active", b === btn));
    });
  });

  document.querySelectorAll("[data-wd40]").forEach((btn) => {
    btn.addEventListener("click", () => {
      sim.setWd40Preset(btn.dataset.wd40);
      document.querySelectorAll("[data-wd40]").forEach((b) => b.classList.toggle("is-active", b === btn));
      syncSlidersFromState();
    });
  });

  document.querySelectorAll("[data-arch]").forEach((btn) => {
    btn.addEventListener("click", () => {
      sim.mainCfg.controller_arch = btn.dataset.arch;
      sim.applyConfigs();
      document.querySelectorAll("[data-arch]").forEach((b) => b.classList.toggle("is-active", b === btn));
    });
  });

  document.querySelectorAll("[data-motor]").forEach((btn) => {
    btn.addEventListener("click", () => {
      sim.plantCfg.motor = btn.dataset.motor;
      sim.applyConfigs();
      document.querySelectorAll("[data-motor]").forEach((b) => b.classList.toggle("is-active", b === btn));
    });
  });

  // Scope channel toggles
  document.querySelectorAll("[data-ch]").forEach((cb) => {
    cb.addEventListener("change", () => { channels[cb.dataset.ch] = cb.checked; });
  });

  // Mission & panel tablists
  const missionCta = $("btn-mission-cta");
  const task3ConfirmBtn = $("btn-task3-confirm");
  const panelTabsCtrl = bindTablist($("panel-tabs"), (key) => {
    if (key === "task3") updateOlPreview();
  });

  function updateMissionChrome(mission) {
    if (mission === "hold") {
      missionCta.textContent = "Q6 锁当前球位";
      $("hud-phase-text").textContent = "拖动钢球拨动，或点击标尺设定 Q6 目标位";
    } else if (mission === "task3") {
      missionCta.textContent = "重跑 TASK3";
      $("hud-phase-text").textContent = "O → +5 cm → -5 cm 限时 5s 闭环/双段开环走位";
      panelTabsCtrl.activateByKey("task3");
    } else if (mission === "task4") {
      missionCta.textContent = "重新发车 A→B";
      $("hud-phase-text").textContent = "1500mm 直线五次 S 曲线加减速 + 惯性前馈验证";
      panelTabsCtrl.activateByKey("ff");
    } else if (mission === "task56") {
      missionCta.textContent = "重新发车跑一圈";
      $("hud-phase-text").textContent = "5832mm 环形跑道 30s 稳球循迹与终点横线停车";
      panelTabsCtrl.activateByKey("ff");
    }
  }

  const missionTabsCtrl = bindTablist($("mission-tabs"), (key) => {
    sim.setMission(key);
    updateMissionChrome(key);
  });

  // Header buttons
  const pauseBtn = $("btn-pause");
  pauseBtn.addEventListener("click", () => {
    sim.paused = !sim.paused;
    pauseBtn.textContent = sim.paused ? "继续" : "暂停";
  });

  $("btn-reset").addEventListener("click", () => {
    sim.setMission(sim.mission);
  });

  if (includeThemeToggle) {
    const themeBtn = $("btn-theme");
    themeBtn?.addEventListener("click", () => {
      const curDark = theme.dark;
      document.documentElement.dataset.theme = curDark ? "light" : "dark";
      refreshTheme();
    });
  }

  // Action bar buttons
  missionCta.addEventListener("click", () => {
    if (sim.mission === "hold") sim.lockCurrentPositionQ6();
    else if (sim.mission === "task3") sim.startTask3();
    else sim.setMission(sim.mission);
  });
  task3ConfirmBtn.addEventListener("click", () => sim.task3Fsm.confirmStart());
  $("btn-poke-left").addEventListener("click", () => sim.injectBallImpulse(-18.0));
  $("btn-poke-right").addEventListener("click", () => sim.injectBallImpulse(18.0));
  $("btn-chassis-kick").addEventListener("click", () => sim.injectChassisImpulse(95.0, 340));
  $("btn-occlude").addEventListener("click", () => sim.triggerOcclusion(800));

  // Adopt TASK3 calibration
  $("btn-adopt-cal").addEventListener("click", () => {
    if (sim.adoptLastCalibration()) {
      syncSlidersFromState();
      updateOlPreview();
      $("export-toast-t3").textContent = "已采纳 ol_a1 / ol_a2 标定建议，可再次重跑 TASK3 验证。";
      setTimeout(() => { $("export-toast-t3").textContent = ""; }, 3500);
    }
  });

  // Export JSON (copy & download)
  function wireExport(target, copyId, dlId, toastId, filename) {
    $(copyId).addEventListener("click", async () => {
      const txt = sim.exportConfigJson(target);
      try {
        await navigator.clipboard.writeText(txt);
        $(toastId).textContent = `已复制 ${filename} 到剪贴板`;
      } catch {
        $(toastId).textContent = "当前环境禁止剪贴板写入，请使用下载 JSON。";
      }
      setTimeout(() => { $(toastId).textContent = ""; }, 3200);
    });
    $(dlId).addEventListener("click", () => {
      const blob = new Blob([sim.exportConfigJson(target)], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = filename;
      a.click();
      URL.revokeObjectURL(url);
      $(toastId).textContent = `已触发下载 ${filename}`;
      setTimeout(() => { $(toastId).textContent = ""; }, 3200);
    });
  }
  wireExport("main", "btn-export-main-copy", "btn-export-main-dl", "export-toast-main", "ctrl_config.json");
  wireExport("task3", "btn-export-t3-copy", "btn-export-t3-dl", "export-toast-t3", "task3_config.json");

  // Pointer drag ball & click beam to set Q6 target
  function pointerToBeam(evt) {
    const geom = rigCanvas._rigGeom;
    if (!geom) return null;
    const rect = rigCanvas.getBoundingClientRect();
    const mx = evt.clientX - rect.left;
    const my = evt.clientY - rect.top;
    const dx = mx - geom.pivotX;
    const dy = my - geom.pivotY;
    const localX = dx * Math.cos(-geom.beamRad) - dy * Math.sin(-geom.beamRad);
    const localY = dx * Math.sin(-geom.beamRad) + dy * Math.cos(-geom.beamRad);
    const xCm = localX / geom.pxPerCm;
    const ballDistCm = Math.abs(xCm - sim.plant.x);
    const overBall = ballDistCm < 1.8 && Math.abs(localY + 24) < 34;
    const onBeam = Math.abs(xCm) <= BEAM_HALF_CM && Math.abs(localY) < 38;
    return { xCm, overBall, onBeam };
  }

  let lastDragTime = 0;
  rigCanvas.addEventListener("pointerdown", (e) => {
    const hit = pointerToBeam(e);
    if (!hit) return;
    if (hit.overBall) {
      rigCanvas.setPointerCapture(e.pointerId);
      rigCanvas.classList.add("is-dragging");
      lastDragTime = performance.now();
      sim.startBallDrag(hit.xCm);
    } else if (hit.onBeam && (sim.mission === "hold" || sim.mission === "task4" || sim.mission === "task56")) {
      sim.setHoldTarget(hit.xCm);
    }
  });
  rigCanvas.addEventListener("pointermove", (e) => {
    const hit = pointerToBeam(e);
    if (hit) hoverRigInfo = { overBall: hit.overBall };
    if (sim._dragging && hit) {
      const now = performance.now();
      sim.moveBallDrag(hit.xCm, (now - lastDragTime) * 0.001);
      lastDragTime = now;
    }
  });
  const endDrag = () => {
    if (sim._dragging) {
      sim.endBallDrag();
      rigCanvas.classList.remove("is-dragging");
    }
  };
  rigCanvas.addEventListener("pointerup", endDrag);
  rigCanvas.addEventListener("pointercancel", endDrag);

  // MaixCAM2 touchscreen click strip
  camCanvas.addEventListener("click", (e) => {
    const btns = camCanvas._touchButtons || [];
    const rect = camCanvas.getBoundingClientRect();
    const x = e.clientX - rect.left;
    const y = e.clientY - rect.top;
    const hit = btns.find((b) => x >= b.x0 && x <= b.x1 && y >= b.y0 && y <= b.y1);
    if (!hit) return;
    if (hit.key === "HOLD") {
      sim.setHoldTarget(0.0);
      if (sim.modeLabel === "IDLE") sim.modeLabel = "HOLD";
      missionTabsCtrl.activateByKey("hold");
    } else if (hit.key === "Q6") {
      sim.lockCurrentPositionQ6();
    } else if (hit.key === "TASK3") {
      missionTabsCtrl.activateByKey("task3");
      sim.startTask3();
    } else if (hit.key === "STOP") {
      sim.stopMotorIdle();
    } else if (hit.key === "ZERO") {
      sim.setZeroBeam();
    } else if (hit.key === "FF") {
      sim.mainCfg.ff_enabled = sim.mainCfg.ff_enabled ? 0 : 1;
      $("sw-ff-enable").checked = Boolean(sim.mainCfg.ff_enabled);
      sim.applyConfigs();
    }
  });

  // Oscilloscope hover crosshair
  scopeCanvas.addEventListener("pointermove", (e) => {
    const rect = scopeCanvas.getBoundingClientRect();
    hoverScopeX = clamp((e.clientX - rect.left - 42) / Math.max(1, rect.width - 56), 1.0);
    if (hoverScopeX < 0) hoverScopeX = null;
  });
  scopeCanvas.addEventListener("pointerleave", () => {
    hoverScopeX = null;
    scopeTooltip.hidden = true;
  });

  // Benchmark suite
  function renderBenchResults(bench) {
    const container = $("bench-results");
    container.innerHTML = "";
    const status = $("bench-status");
    status.textContent = `已完成 4 组确定性离线对比实验（耗时 ${bench.elapsedMs.toFixed(1)} ms）。`;

    const cards = [
      {
        title: "1. TASK3 抗退化与自标定（20fps 噪声 0.8mm 滞后）",
        curves: [
          { label: "纯闭环", color: theme.chart4, pts: bench.task3Compare.closedLoop.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "开环未标定", color: theme.chart2, pts: bench.task3Compare.openLoopRaw.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "标定 3 趟", color: theme.chart3, pts: bench.task3Compare.openLoopCal3.series.map((p) => ({ t: p.t, y: p.x })) },
        ],
        xMax: 5.0,
        yLabel: "x(cm)",
        refLine: 5.0,
        rows: [
          ["纯闭环", bench.task3Compare.closedLoop.ok ? `${bench.task3Compare.closedLoop.t.toFixed(2)}s` : bench.task3Compare.closedLoop.why, `${bench.task3Compare.closedLoop.ep.toFixed(2)} / ${bench.task3Compare.closedLoop.en.toFixed(2)}`],
          ["开环未标定", bench.task3Compare.openLoopRaw.ok ? `${bench.task3Compare.openLoopRaw.t.toFixed(2)}s` : bench.task3Compare.openLoopRaw.why, `${bench.task3Compare.openLoopRaw.ep.toFixed(2)} / ${bench.task3Compare.openLoopRaw.en.toFixed(2)}`],
          ["标定 3 趟", bench.task3Compare.openLoopCal3.ok ? `${bench.task3Compare.openLoopCal3.t.toFixed(2)}s` : bench.task3Compare.openLoopCal3.why, `${bench.task3Compare.openLoopCal3.ep.toFixed(2)} / ${bench.task3Compare.openLoopCal3.en.toFixed(2)}`],
        ],
        headers: ["方案", "耗时", "+5/-5 误差(cm)"],
      },
      {
        title: "2. T4 1500mm：硬阶跃 vs 五次 S 曲线 vs +前馈",
        curves: [
          { label: "硬阶跃无FF", color: theme.chart4, pts: bench.ffCompare.hardNoFf.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "S曲线无FF", color: theme.chart2, pts: bench.ffCompare.scurveNoFf.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "S曲线+前馈", color: theme.chart1, pts: bench.ffCompare.scurveWithFf.series.map((p) => ({ t: p.t, y: p.x })) },
        ],
        xMax: 8.5,
        yLabel: "x(cm)",
        refLine: 0.0,
        rows: [
          ["硬阶跃无FF", `${bench.ffCompare.hardNoFf.maxErr.toFixed(2)} cm`, `${bench.ffCompare.hardNoFf.finishS.toFixed(2)}s`],
          ["S曲线无FF", `${bench.ffCompare.scurveNoFf.maxErr.toFixed(2)} cm`, `${bench.ffCompare.scurveNoFf.finishS.toFixed(2)}s`],
          ["S曲线+前馈", `${bench.ffCompare.scurveWithFf.maxErr.toFixed(2)} cm`, `ffPk ${bench.ffCompare.scurveWithFf.ffPeak.toFixed(1)}°`],
        ],
        headers: ["方案", "最大晃动", "备注"],
      },
      {
        title: "3. WD-40 摩擦对比（零偏 +1.2° 阶跃回中）",
        curves: [
          { label: "潮湿生锈 4.2", color: theme.chart2, pts: bench.wd40Compare.rusty.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "WD-40 0.6", color: theme.chart3, pts: bench.wd40Compare.wd40.series.map((p) => ({ t: p.t, y: p.x })) },
        ],
        xMax: 6.0,
        yLabel: "x(cm)",
        refLine: 0.0,
        rows: [
          ["潮湿生锈 (4.2)", `${bench.wd40Compare.rusty.settleS.toFixed(2)}s`, `${bench.wd40Compare.rusty.steadyErr.toFixed(3)} cm`],
          ["WD-40 (0.6)", `${bench.wd40Compare.wd40.settleS.toFixed(2)}s`, `${bench.wd40Compare.wd40.steadyErr.toFixed(3)} cm`],
        ],
        headers: ["工况", "收敛时间", "残差"],
      },
      {
        title: "4. 高速差分球速 vs Alpha-Beta 滞后速度（§4.2）",
        curves: [
          { label: "α-β 滞后", color: theme.chart4, pts: bench.velObserverCompare.alphaBetaLag.series.map((p) => ({ t: p.t, y: p.x })) },
          { label: "高速差分", color: theme.chart1, pts: bench.velObserverCompare.diffFast.series.map((p) => ({ t: p.t, y: p.x })) },
        ],
        xMax: 5.0,
        yLabel: "x(cm)",
        refLine: 0.0,
        rows: [
          ["α-β 滞后 (0)", `${bench.velObserverCompare.alphaBetaLag.overshoot.toFixed(2)} cm`, `${bench.velObserverCompare.alphaBetaLag.rmsErr.toFixed(2)} cm`],
          ["高速差分 (1)", `${bench.velObserverCompare.diffFast.overshoot.toFixed(2)} cm`, `${bench.velObserverCompare.diffFast.rmsErr.toFixed(2)} cm`],
        ],
        headers: ["速度源", "最大超调", "RMS误差"],
      },
    ];

    cards.forEach((c) => {
      const el = document.createElement("div");
      el.className = "dt-bench-card";
      const legend = c.curves.map((cv) => `<span><i class="dt-swatch" style="background:${cv.color}"></i>${cv.label}</span>`).join(" ");
      const thead = `<tr>${c.headers.map((h) => `<th>${h}</th>`).join("")}</tr>`;
      const tbody = c.rows.map((r, ri) => `<tr><td><i class="dt-swatch" style="background:${c.curves[ri].color}"></i>${r[0]}</td><td class="dt-num">${r[1]}</td><td class="dt-num">${r[2]}</td></tr>`).join("");
      el.innerHTML = `<h3>${c.title}</h3><canvas></canvas><div class="dt-mini-meta">${legend}</div><table class="dt-bench-table"><thead>${thead}</thead><tbody>${tbody}</tbody></table>`;
      container.appendChild(el);
      drawBenchChart(el.querySelector("canvas"), c.curves, theme, c);
    });
  }

  $("btn-run-bench").addEventListener("click", () => {
    lastBench = BenchmarkRunner.runAll();
    renderBenchResults(lastBench);
  });

  function updateOlPreview() {
    if (!olWaveCanvas || olWaveCanvas.offsetParent === null) return;
    const plan = drawOpenLoopPreviewCanvas(olWaveCanvas, sim, theme);
    const sum = $("ol-plan-summary");
    if (sum) {
      sum.textContent = plan.total_s > 0
        ? `T1=${(plan.t1_s * 1000).toFixed(0)}ms T2=${(plan.t2_s * 1000).toFixed(0)}ms 共${plan.total_s.toFixed(2)}s`
        : "参数不可行";
    }
  }

  // DOM telemetry updates (~15 Hz to keep DOM ultra light)
  let lastDomUpdate = 0;
  function updateDomTelemetry(now) {
    if (now - lastDomUpdate < 65) return;
    lastDomUpdate = now;

    const tm = sim.lastTelem;
    $("kpi-x").textContent = fmtSigned(tm.x, 2);
    $("kpi-theta").textContent = `${fmtSigned(tm.theta, 1)}°`;
    const dispT = sim.mission === "task3" ? sim.task3Fsm.elapsedS(sim.simTimeMs) : sim.mission === "task4" || sim.mission === "task56" ? sim.chassis.runTimeMs / 1000.0 : sim.simTimeMs / 1000.0;
    $("kpi-time").textContent = dispT.toFixed(2);

    const extraWrap = $("kpi-extra-wrap");
    if (sim.mission === "task3") {
      extraWrap.innerHTML = `+5/-5 <strong id="kpi-extra" class="dt-num">${sim.task3Fsm.err_pos_cm.toFixed(2)}/${sim.task3Fsm.err_neg_cm.toFixed(2)}</strong> cm`;
    } else if (sim.mission === "task4" || sim.mission === "task56") {
      extraWrap.innerHTML = `Max <strong id="kpi-extra" class="dt-num">${sim.metrics.maxErrCm.toFixed(2)}</strong> cm`;
    } else {
      extraWrap.innerHTML = `RMS <strong id="kpi-extra" class="dt-num">${sim.metrics.rmsErrCm.toFixed(2)}</strong> cm`;
    }

    const badge = $("hud-mode-badge");
    badge.textContent = sim.mission === "task3" ? `TASK3 · ${sim.task3Fsm.state}` : sim.modeLabel;
    badge.className = "dt-status-chip";
    if (sim.modeLabel === "SAFE_LOST" || sim.modeLabel === "STUCK" || sim.task3Fsm.overtime || sim.chassis.overtime) badge.classList.add("is-err");
    else if (sim.task3Fsm.state === Task3FSM.DONE || sim.chassis.finished) badge.classList.add("is-ok");
    else if (tm.ff_active) badge.classList.add("is-warn");

    task3ConfirmBtn.hidden = sim.task3Fsm.state !== Task3FSM.READY;

    $("cam-status-tag").textContent = `${sim.plantCfg.fps} FPS · ${tm.detected ? "YOLO26n" : "LOST"}`;
    $("uart-status-tag").textContent = sim.chassisCfg.uart_cut
      ? `UART1 断开 · 超时释出`
      : `UART1 OK:${sim.parser.framesOk} 丢:${sim.parser.droppedFrames}`;

    if (sim.chassis.lastFrameBytes) {
      const hex = Array.from(sim.chassis.lastFrameBytes.slice(0, 14)).map((b) => b.toString(16).padStart(2, "0").toUpperCase()).join(" ");
      $("uart-hex-line").textContent = `${hex} ... CRC16`;
    }

    // FF diag bars
    const ffBadge = $("ff-gate-badge");
    ffBadge.textContent = tm.ff_reason;
    ffBadge.className = "dt-status-chip" + (tm.ff_active ? " is-ok" : sim.mainCfg.ff_enabled ? " is-warn" : "");
    const setBar = (idBar, idVal, val) => {
      const maxD = Math.max(1, sim.mainCfg.ff_max_deg);
      const pct = clamp(val / maxD, 1.0) * 50;
      const bar = $(idBar);
      bar.style.left = pct >= 0 ? "50%" : `${50 + pct}%`;
      bar.style.width = `${Math.abs(pct)}%`;
      $(idVal).textContent = `${fmtSigned(val, 2)}°`;
    };
    setBar("bar-ff-pwm", "val-ff-pwm", sim.ff.contrib_pwm);
    setBar("bar-ff-enc", "val-ff-enc", sim.ff.contrib_enc);
    setBar("bar-ff-imu", "val-ff-imu", sim.ff.contrib_imu);
    $("ff-bias-info").textContent = `IMU 零偏: ${sim.ff.imu_bias_valid ? sim.ff.imu_bias_mg.toFixed(1) + " mg" : "待学习"} · 目标角: ${fmtSigned(tm.ff_target, 2)}° · 输出: ${fmtSigned(tm.ff_theta, 2)}°`;

    // TASK3 calibration report
    const calLog = $("cal-report-log");
    const adoptBtn = $("btn-adopt-cal");
    if (sim.task3Fsm.last_report) {
      calLog.textContent = sim.task3Fsm.last_report.textLines.join("\n");
      adoptBtn.disabled = !sim.task3Fsm.last_report.legs.some((l) => l.trusted);
    } else {
      adoptBtn.disabled = true;
    }
  }

  function drawAll() {
    drawRigCanvas(rigCanvas, sim, theme, hoverRigInfo);
    drawMaixCamCanvas(camCanvas, sim, theme);
    drawChassisCanvas(chassisCanvas, sim, theme);
    const hovered = drawScopeCanvas(scopeCanvas, sim, theme, channels, hoverScopeX);
    if (hovered) {
      scopeTooltip.hidden = false;
      scopeTooltip.textContent = `t=${hovered.t.toFixed(2)}s | x=${fmtSigned(hovered.x, 2)}cm | v=${fmtSigned(hovered.v, 1)} | θ=${fmtSigned(hovered.theta_cmd, 1)}° | ff=${fmtSigned(hovered.ff_theta, 2)}°`;
    } else {
      scopeTooltip.hidden = true;
    }
    if (olWaveCanvas && olWaveCanvas.offsetParent !== null) {
      drawOpenLoopPreviewCanvas(olWaveCanvas, sim, theme);
    }
  }

  // Main loop
  let prevRaf = performance.now();
  function tick(now) {
    const dtS = (now - prevRaf) * 0.001;
    prevRaf = now;
    sim.advance(dtS);
    drawAll();
    updateDomTelemetry(now);
    requestAnimationFrame(tick);
  }

  // Handle container resize cleanly
  const ro = new ResizeObserver(() => {
    drawAll();
    if (lastBench) renderBenchResults(lastBench);
  });
  ro.observe(rootEl);

  updateOlPreview();
  requestAnimationFrame(tick);

  return { sim, refreshTheme, runBench: () => { lastBench = BenchmarkRunner.runAll(); renderBenchResults(lastBench); } };
}
