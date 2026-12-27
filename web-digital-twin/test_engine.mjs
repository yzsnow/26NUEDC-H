import assert from "node:assert/strict";
import {
  MAIN_DEFAULTS,
  TASK3_DEFAULTS,
  FLAG_IMU_VALID,
  FLAG_ENCODER_VALID,
  FLAG_TASK_456,
  STATE_RUNNING,
  STATE_STABLE,
  TASK_POS_CM,
  TASK_NEG_CM,
  computeBandwidthGains,
  crc16Modbus,
  encodeInertiaFrame,
  InertiaTelemetryParser,
  InertiaFeedForward,
  Plant,
  CascadeController,
  FlatPidController,
  OpenLoopPlan,
  Task3Controller,
  Task3FSM,
  adoptCalibration,
  ChassisSimulator,
  DigitalTwinSim,
  BenchmarkRunner,
} from "./engine.js";

function logPass(name, detail = "") {
  console.log(`PASS: ${name}${detail ? " — " + detail : ""}`);
}

// 0. Pole placement helper
{
  const g = computeBandwidthGains(3.0, 3.0, 5.0 / 7.0);
  assert.equal(g.kp, 1.5);
  assert.ok(Math.abs(g.kv - 4.42) < 0.05, `kv=${g.kv}`);
  assert.ok(Math.abs(g.ka - 1.47) < 0.05, `ka=${g.ka}`);
  logPass("Bandwidth pole placement", `kp=${g.kp}, kv=${g.kv}, ka=${g.ka}`);
}

// 1. CRC16-Modbus & 32-byte frame encode/parse roundtrip + noise resync + dropped frame tracking
{
  const parser = new InertiaTelemetryParser();
  const f1 = encodeInertiaFrame({
    sequence: 10,
    task: 4,
    state: STATE_RUNNING,
    flags: FLAG_IMU_VALID | FLAG_ENCODER_VALID | FLAG_TASK_456,
    ax_mg: 120,
    encoder_speed_mms: 250,
    encoder_accel_mms2: 450,
    forward_pwm_tenths: 2100,
    forward_pwm_rate: 180,
  });
  const f2 = encodeInertiaFrame({
    sequence: 13, // skipped 11, 12 -> 2 dropped
    task: 5,
    state: STATE_STABLE,
    flags: FLAG_IMU_VALID,
    ax_mg: 18,
  });
  assert.equal(f1.length, 32);
  const noisy = new Uint8Array([0x00, 0xA5, 0x99, 0xFF, ...f1, 0x12, ...f2]);
  const parsed = parser.feed(noisy);
  assert.equal(parsed.length, 2);
  assert.equal(parsed[0].sequence, 10);
  assert.equal(parsed[0].ax_mg, 120);
  assert.equal(parsed[0].encoder_accel_mms2, 450);
  assert.equal(parsed[0].forward_pwm_rate, 180);
  assert.equal(parser.droppedFrames, 2);
  assert.equal(parser.noiseBytes, 5);

  // Verify corrupted CRC is rejected
  const bad = new Uint8Array(f1);
  bad[10] ^= 0xFF;
  const badOut = parser.feed(bad);
  assert.equal(badOut.length, 0);
  assert.equal(parser.crcErrors, 1);

  // Verify feedforward sign: +a_car -> +theta_target_deg
  const ff = new InertiaFeedForward({ ...MAIN_DEFAULTS, ff_enabled: 1 });
  ff.noteFrame(parsed[1], 0); // state=STABLE learns bias=18
  ff.noteFrame(parsed[0], 20); // state=RUNNING, ax=120 -> corrected +102 mg
  const t = ff.update(20, 0.04, true);
  assert.equal(t.active, true);
  assert.ok(t.target_deg > 0, `target_deg=${t.target_deg}`);
  assert.ok(t.contrib_pwm > 0 && t.contrib_enc > 0 && t.contrib_imu > 0);
  logPass("UART1 CRC16 frame & FF sign", `target=${t.target_deg.toFixed(2)}° (pwm=${t.contrib_pwm.toFixed(2)}, enc=${t.contrib_enc.toFixed(2)}, imu=${t.contrib_imu.toFixed(2)})`);
}

// 2. Nominal TASK3 (fric=0, noise=0, fps=25, instant)
{
  const r = BenchmarkRunner.runTask3Headless({ olEnable: 1, calRounds: 1, fric: 0.0, noise: 0.0, fps: 25.0, motor: "instant" });
  assert.equal(r.ok, true, `why=${r.why}`);
  assert.ok(r.t >= 2.5 && r.t <= 4.5, `t=${r.t}`);
  assert.ok(r.ep < 0.5, `ep=${r.ep}`);
  assert.ok(r.en < 0.5, `en=${r.en}`);
  logPass("Nominal TASK3", `t=${r.t.toFixed(2)}s, +5 err=${r.ep.toFixed(2)}cm, -5 err=${r.en.toFixed(2)}cm`);
}

// 3. Realistic TASK3 (fric=2.5, noise=0.08, fps=20, hold) after 3 cal rounds
{
  const r1 = BenchmarkRunner.runTask3Headless({ olEnable: 1, calRounds: 1, fric: 2.5, noise: 0.08, fps: 20.0, motor: "hold" });
  const r3 = BenchmarkRunner.runTask3Headless({ olEnable: 1, calRounds: 3, fric: 2.5, noise: 0.08, fps: 20.0, motor: "hold" });
  assert.equal(r3.ok, true, `why=${r3.why}`);
  assert.ok(r3.t < 4.8, `t=${r3.t}`);
  assert.ok(r3.ep < 0.8, `ep=${r3.ep}`);
  assert.ok(r3.en < 0.8, `en=${r3.en}`);
  logPass(
    "Realistic TASK3 (3 cal rounds)",
    `raw(+5:${r1.ep.toFixed(2)}, -5:${r1.en.toFixed(2)}) -> cal3(t=${r3.t.toFixed(2)}s, +5:${r3.ep.toFixed(2)}, -5:${r3.en.toFixed(2)}, a=[${r3.a1.toFixed(1)},${r3.a2.toFixed(1)}])`
  );
}

// 4. Cascade vs Flat PID with zero_off = +2.5 deg, ki_x = 0
{
  function runZeroOff(arch) {
    const cfg = { ...MAIN_DEFAULTS, controller_arch: arch, ki_x: 0.0 };
    const plant = new Plant({ zero_off: 2.5, fric: 0.4, noise: 0.02, fps: 25.0, motor: "slew" });
    const c = arch === "cascade" ? new CascadeController(cfg) : new FlatPidController(cfg);
    const dt = plant.dt;
    let nowMs = 0;
    for (let i = 0; i < 200; i++) { // 8 seconds
      plant.stepPhysics(c.theta_cmd, dt, 0.0, 0.0, 20);
      const det = plant.detect(nowMs, false);
      if (arch === "cascade") c.update(0.0, det.x_est_cm, det.v_est_cms, dt, nowMs, 0.0);
      else c.update(0.0, det.x_est_cm, det.v_est_cms, dt, 0.0);
      nowMs += dt * 1000.0;
    }
    return { steadyX: plant.x, theta: c.theta_cmd };
  }
  const cas = runZeroOff("cascade");
  const flat = runZeroOff("flat_pid");
  assert.ok(Math.abs(cas.steadyX) < 0.35, `cascade steadyX=${cas.steadyX}`);
  assert.ok(Math.abs(cas.steadyX) < Math.abs(flat.steadyX), `cas=${cas.steadyX}, flat=${flat.steadyX}`);
  logPass(
    "Cascade vs Flat PID (zero_off=+2.5°)",
    `cascade=${cas.steadyX.toFixed(3)}cm (θ=${cas.theta.toFixed(2)}°), flat=${flat.steadyX.toFixed(3)}cm (θ=${flat.theta.toFixed(2)}°)`
  );
}

// 5. T4 run with FF ON vs FF OFF (both default repo gains and tuned gains)
{
  const off = BenchmarkRunner.runT4FeedforwardHeadless({ ffEnabled: 0, smoothScurve: 1 });
  const onDefault = BenchmarkRunner.runT4FeedforwardHeadless({ ffEnabled: 1, smoothScurve: 1 });
  const onTuned = BenchmarkRunner.runT4FeedforwardHeadless({ ffEnabled: 1, smoothScurve: 1, kPwm: 0.0025, kEnc: 0.0025, kImu: 0.015, ffMax: 6.0 });
  const hard = BenchmarkRunner.runT4FeedforwardHeadless({ ffEnabled: 0, smoothScurve: 0 });
  assert.ok(onDefault.maxErr < off.maxErr, `onDefault=${onDefault.maxErr} >= off=${off.maxErr}`);
  assert.ok(onTuned.maxErr < onDefault.maxErr, `onTuned=${onTuned.maxErr} >= onDefault=${onDefault.maxErr}`);
  assert.ok(off.maxErr < hard.maxErr, `scurve=${off.maxErr} >= hard=${hard.maxErr}`);
  logPass(
    "T4 Feedforward & S-curve",
    `hard=${hard.maxErr.toFixed(2)}cm, scurve+FF_OFF=${off.maxErr.toFixed(2)}cm, scurve+FF_DEF=${onDefault.maxErr.toFixed(2)}cm (ffPk=${onDefault.ffPeak.toFixed(2)}°), scurve+FF_TUNED=${onTuned.maxErr.toFixed(2)}cm (t=${off.finishS.toFixed(2)}s)`
  );
}

// 6. SAFE_LOST ramps theta_cmd toward 0 when ball occluded > 500ms
{
  const sim = new DigitalTwinSim();
  sim.setMission("hold");
  sim.plant.reset(5.0, 0.0);
  sim.cascade.theta_cmd = -12.0;
  sim.plant.thetaAct = -12.0;
  const startTheta = Math.abs(sim.cascade.theta_cmd);
  sim.triggerOcclusion(1200);
  for (let i = 0; i < 30; i++) {
    sim.advance(0.04);
  }
  assert.equal(sim.modeLabel, "SAFE_LOST", `modeLabel=${sim.modeLabel}`);
  assert.ok(Math.abs(sim.cascade.theta_cmd) < startTheta * 0.6, `theta=${sim.cascade.theta_cmd}`);
  logPass("SAFE_LOST relaxation", `mode=${sim.modeLabel}, θ: -12.0° -> ${sim.cascade.theta_cmd.toFixed(2)}°`);
}

// 7. Full BenchmarkRunner suite timing + NaN check
{
  const bench = BenchmarkRunner.runAll();
  assert.ok(bench.elapsedMs < 1000, `elapsed=${bench.elapsedMs}ms`);
  const checkFinite = (obj, path = "bench") => {
    if (typeof obj === "number") assert.ok(Number.isFinite(obj), `Non-finite at ${path}`);
    else if (Array.isArray(obj)) obj.forEach((v, i) => checkFinite(v, `${path}[${i}]`));
    else if (obj && typeof obj === "object") Object.entries(obj).forEach(([k, v]) => checkFinite(v, `${path}.${k}`));
  };
  checkFinite(bench);
  logPass("BenchmarkRunner.runAll()", `elapsed=${bench.elapsedMs.toFixed(1)}ms, all finite`);
}

// 8. Verify T5/6 stadium lap completes around ~29-31s and triggers cross-line sensor
{
  const ch = new ChassisSimulator({ smooth_scurve: 1 });
  ch.startMode("task56");
  let frames = 0;
  for (let i = 0; i < 900; i++) { // 36s max
    ch.step(0.04, i * 40, () => frames++);
    if (ch.finished) break;
  }
  assert.equal(ch.finished, true, `dist=${ch.distanceMm.toFixed(0)}mm, t=${(ch.runTimeMs/1000).toFixed(2)}s`);
  assert.equal(ch.crossLineSeen, true);
  logPass("T5/6 5832mm lap", `t=${ch.finishTimeS.toFixed(2)}s, dist=${ch.distanceMm.toFixed(0)}mm, uartFrames=${frames}`);
}

console.log("\nALL 8 ENGINE TESTS PASSED.");
