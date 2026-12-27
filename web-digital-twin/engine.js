/**
 * 26NUEDC-H Digital Twin Physics & Control Kernel
 * Faithfully ported from yzsnow/26NUEDC-H:
 *   - maixcam2/带前馈通信/cascade.py
 *   - maixcam2/带前馈通信/task3_ctrl.py
 *   - maixcam2/带前馈通信/task3_config.py
 *   - maixcam2/带前馈通信/ball_position.py
 *   - maixcam2/带前馈通信/inertia_feedforward.py
 *   - maixcam2/带前馈通信/_sim_task3.py
 *   - m0g3507小车底盘/App/vehicle_config.h
 */

// ==================== CONSTANTS ====================

export const BEAM_HALF_CM = 12.5;
export const BALL_RADIUS_CM = 1.1;
export const TASK_POS_CM = 5.0;
export const TASK_NEG_CM = -5.0;
export const TASK_LIMIT_S = 5.0;
export const G_CMS2 = 980.0;

export const LANDMARK_FRAMES = 5;
export const TRIM_LPF = 0.08;
export const TRIM_WIN = 32;
export const TRIM_DEAD_DEG = 0.5;
export const CAL_MIN_RATIO = 0.3;
export const CAL_MAX_RATIO = 2.0;
export const OBS_RESET_MS = 250;

export const LAP_LENGTH_MM = 5832.0;
export const TASK4_TARGET_MM = 1500.0;
export const TRACK_STRAIGHT_MM = 1500.0;
export const TRACK_RADIUS_MM = (LAP_LENGTH_MM - 2.0 * TRACK_STRAIGHT_MM) / (2.0 * Math.PI); // ~450.73 mm

export const FRAME_HEADER_0 = 0xA5;
export const FRAME_HEADER_1 = 0x5A;
export const FRAME_VERSION = 0x01;
export const PAYLOAD_LENGTH = 26;
export const FRAME_LENGTH = 32;

export const FLAG_IMU_VALID = 1 << 0;
export const FLAG_ENCODER_VALID = 1 << 1;
export const FLAG_TASK_456 = 1 << 2;
export const FLAG_MOTOR_OUTPUT = 1 << 3;

export const STATE_IDLE = 0;
export const STATE_RUNNING = 1;
export const STATE_SOFT_STOP = 2;
export const STATE_STABLE = 3;

export const WD40_PRESETS = {
  rusty: { label: "潮湿生锈", fric: 4.2, desc: "未喷 WD-40，静摩擦死区大" },
  nominal: { label: "标准状态", fric: 1.5, desc: "仓库离线仿真标称滚阻" },
  wd40: { label: "已喷 WD-40", fric: 0.6, desc: "合页滑槽顺滑，静差显著降低" },
};

// Matches maixcam2/带前馈通信/main.py CONFIG
export const MAIN_DEFAULTS = {
  v_from_pos: 1,
  v_lpf: 0.70,
  kp_far: 1.50,
  kp_near: 1.50,
  near_band_cm: 2.0,
  ki_x: 0.0,
  i_lim_cms: 3.0,
  i_zone_cm: 2.0,
  v_max_cms: 12.0,
  v_floor_cms: 3.0,
  a_brake_cms2: 16.0,
  kv_far: 4.4,
  kv_near: 4.4,
  ka_far: 1.5,
  ka_near: 1.5,
  a_lpf: 0.50,
  a_max_cms2: 200.0,
  omega_max_dps: 90.0,
  max_motor_deg: 30.0,
  soft_frac: 0.75,
  dir_invert: 0,
  relax_dps: 25.0,
  x_ref_max_cm: 10.0,
  x_guard_cm: 10.0,
  lost_timeout_ms: 500,
  stuck_err_cm: 1.5,
  stuck_v_cms: 0.5,
  stuck_ms: 1500,
  // Inertia feed-forward
  ff_enabled: 0,
  ff_k_pwm: 0.0010,
  ff_k_encoder: 0.0010,
  ff_k_imu: 0.0050,
  ff_imu_axis: 0,
  ff_imu_invert: 0,
  ff_max_deg: 4.0,
  ff_attack_ms: 100.0,
  ff_release_ms: 350.0,
  ff_timeout_ms: 100.0,
  ff_omega_max_dps: 30.0,
  ff_bias_lpf: 0.05,
  // Educational architecture comparison
  controller_arch: "cascade", // "cascade" | "flat_pid"
  flat_kp: 2.2,
  flat_kd: 1.0,
  omega_n_link: 0,
  omega_n: 3.0,
};

// Matches maixcam2/带前馈通信/task3_config.py CONFIG
export const TASK3_DEFAULTS = {
  ol_enable: 1,
  ol_theta_deg: 9.0,
  ol_a1_cms2: 36.0,
  ol_a2_cms2: 36.0,
  ol_ramp_ms: 200,
  ol_flip_ms: 400,
  ol_dwell_ms: 300,
  ol_lead_ms: 20,
  v_from_pos: 1,
  v_lpf: 0.70,
  kp_far: 1.50,
  kp_near: 1.50,
  near_band_cm: 2.0,
  v_max_cms: 12.0,
  v_floor_cms: 3.0,
  a_brake_cms2: 16.0,
  ki_x: 0.0,
  i_lim_cms: 3.0,
  i_zone_cm: 2.0,
  kv_far: 4.4,
  kv_near: 4.4,
  ka_far: 1.5,
  ka_near: 1.5,
  a_lpf: 0.50,
  a_max_cms2: 200.0,
  omega_max_dps: 90.0,
  dir_invert: 0,
  max_motor_deg: 30.0,
  soft_frac: 0.75,
  x_ref_max_cm: 10.0,
  x_guard_cm: 10.0,
  arm_skip: 0,
  arm_confirm: 0,
  arm_pos_cm: 1.0,
  arm_v_cms: 1.0,
  arm_omega_dps: 2.5,
  arm_trim_deg: 1.2,
  arm_ms: 200,
  arm_max_ms: 4000,
  arrive_win_cm: 0.6,
  arrive_v_cms: 3.0,
  arrive_ms: 80,
  settle_pos_cm: 0.5,
  settle_v_cms: 1.5,
  settle_ms: 400,
  task_timeout_ms: 8000,
  stuck_err_cm: 1.5,
  stuck_v_cms: 0.5,
  stuck_ms: 1500,
};

export const PLANT_DEFAULTS = {
  crank: 3.0,
  roll: 5.0 / 7.0,
  zero_off: 0.0,
  fric: 1.5,
  fps: 25.0,
  noise: 0.08,
  drop: 0.0,
  burst: 1,
  outlier: 0.0,
  out_cm: 3.0,
  motor: "slew", // "instant" | "slew" | "hold"
  wd40_preset: "nominal",
};

export const CHASSIS_DEFAULTS = {
  smooth_scurve: 1,
  uart_cut: 0,
  imu_bias_mg: 18.0,
  task4_target_mm: TASK4_TARGET_MM,
  task4_cruise_pwm: 250.0,
  task56_cruise_pwm: 200.0,
  task56_arc_pwm: 195.0,
};

// ==================== HELPERS ====================

export function clamp(value, limit) {
  const lim = Math.abs(limit);
  return Math.max(-lim, Math.min(lim, value));
}

export function clampRange(value, low, high) {
  return Math.max(low, Math.min(high, value));
}

export function blendGain(far, near, errCm, bandCm) {
  if (bandCm <= 0.0) return far;
  const t = Math.min(1.0, Math.abs(errCm) / bandCm);
  return near + (far - near) * t;
}

export function medianOf(arr) {
  if (!arr.length) return 0.0;
  const sorted = arr.slice().sort((a, b) => a - b);
  const mid = sorted.length >> 1;
  return sorted.length % 2 === 1 ? sorted[mid] : 0.5 * (sorted[mid - 1] + sorted[mid]);
}

export function quintic(u) {
  if (u <= 0.0) return 0.0;
  if (u >= 1.0) return 1.0;
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

/** Deterministic PRNG (Mulberry32) */
export function createRng(seed = 42) {
  let state = seed >>> 0;
  return function nextSigned() {
    state = (state + 0x6D2B79F5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    const u01 = ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
    return u01 * 2.0 - 1.0;
  };
}

/**
 * Section 4.3 pole-placement formula from task3_config.py:
 *   c = roll * g * (pi / 180) / crank   (cm/s^2 per motor deg)
 *   kp = ωn / 2,  kv = 2 * ωn^2 / c,  ka = 2 * ωn / c
 */
export function computeBandwidthGains(omegaN, crank = 3.0, roll = 5.0 / 7.0) {
  const c = (roll * G_CMS2 * (Math.PI / 180.0)) / Math.max(0.5, crank);
  return {
    c,
    kp: Number((omegaN / 2.0).toFixed(2)),
    kv: Number(((2.0 * omegaN * omegaN) / c).toFixed(2)),
    ka: Number(((2.0 * omegaN) / c).toFixed(2)),
  };
}

// ==================== OBSERVER & PLANT ====================

export class AdaptiveAlphaBetaFilter {
  constructor({
    alphaSlow = 0.20,
    alphaFast = 0.95,
    betaSlow = 0.01,
    betaFast = 0.12,
    // Scaled from 10 px / ~24 px/cm beam span in 640px camera frame
    fastErrorCm = 10.0 / 24.0,
    resetMs = OBS_RESET_MS,
  } = {}) {
    this.alphaSlow = alphaSlow;
    this.alphaFast = alphaFast;
    this.betaSlow = betaSlow;
    this.betaFast = betaFast;
    this.fastErrorCm = fastErrorCm;
    this.resetMs = resetMs;
    this.reset();
  }

  reset() {
    this.x = null;
    this.vx = 0.0;
    this.lastMs = null;
  }

  update(measuredCm, nowMs) {
    if (this.x === null) {
      this.x = measuredCm;
      this.vx = 0.0;
      this.lastMs = nowMs;
      return { x: this.x, vx: this.vx };
    }
    const rawDt = (nowMs - this.lastMs) * 0.001;
    const dt = clampRange(rawDt, 0.005, 0.100);
    const pred = this.x + this.vx * dt;
    const err = measuredCm - pred;
    const motion = Math.min(1.0, Math.abs(err) / this.fastErrorCm) ** 2;
    const alpha = this.alphaSlow + (this.alphaFast - this.alphaSlow) * motion;
    const beta = this.betaSlow + (this.betaFast - this.betaSlow) * motion;
    this.x = pred + alpha * err;
    this.vx += (beta * err) / dt;
    this.lastMs = nowMs;
    return { x: this.x, vx: this.vx };
  }

  markMissing(nowMs) {
    if (this.lastMs !== null && nowMs - this.lastMs >= this.resetMs) {
      this.reset();
    }
  }
}

export class Plant {
  constructor(opts = {}) {
    this.config = { ...PLANT_DEFAULTS, ...opts };
    this.seed = opts.seed ?? 1337;
    this._rng = createRng(this.seed);
    this.observer = new AdaptiveAlphaBetaFilter({ resetMs: OBS_RESET_MS });
    this.reset();
  }

  reset(x0 = 0.0, v0 = 0.0, seed = null) {
    if (seed !== null) {
      this.seed = seed;
    }
    this._rng = createRng(this.seed);
    this.x = x0;
    this.v = v0;
    this.aTrue = 0.0;
    this.thetaAct = 0.0;
    this.ballSpinRad = 0.0;
    this.lastRawX = x0;
    this.lastEstX = x0;
    this.lastEstV = 0.0;
    this.lastDetected = true;
    this.lastOutlier = false;
    this.lastConf = 0.94;
    this._lostBurstLeft = 0;
    this._missMs = 0.0;
    this._wallImpact = 0.0;
    this.observer.reset();
  }

  get dt() {
    return 1.0 / Math.max(5.0, this.config.fps);
  }

  /** Integrate physical ball-on-beam rolling mechanics across micro-steps */
  stepPhysics(thetaCmd, dt, chassisAccelCms2 = 0.0, externalAccelCms2 = 0.0, sub = 20) {
    const th0 = this.thetaAct;
    const h = dt / sub;
    const crank = Math.max(0.5, this.config.crank);
    const roll = this.config.roll;
    const zeroOff = this.config.zero_off;
    const fric = Math.max(0.0, this.config.fric);
    const motorMode = this.config.motor;
    let lastA = 0.0;
    this._wallImpact = Math.max(0.0, this._wallImpact - dt * 4.0);

    for (let i = 0; i < sub; i++) {
      let th = th0;
      if (motorMode === "instant") {
        th = thetaCmd;
      } else if (motorMode === "slew") {
        th = th0 + ((thetaCmd - th0) * (i + 1)) / sub;
      }
      const beamRad = ((th + zeroOff) / crank) * (Math.PI / 180.0);
      // Forward chassis acceleration (+a_car) creates inertial force pushing ball toward -x
      let a = roll * (G_CMS2 * Math.sin(beamRad) - chassisAccelCms2 * Math.cos(beamRad)) + externalAccelCms2;

      if (Math.abs(this.v) < 0.05 && Math.abs(a) < fric) {
        a = 0.0;
      } else if (this.v > 0.0) {
        a -= fric;
      } else if (this.v < 0.0) {
        a += fric;
      } else {
        a -= Math.sign(a) * fric;
      }

      this.v += a * h;
      this.x += this.v * h;
      this.ballSpinRad += (this.v * h) / BALL_RADIUS_CM;
      lastA = a;

      if (Math.abs(this.x) > BEAM_HALF_CM) {
        this.x = Math.sign(this.x) * BEAM_HALF_CM;
        if (Math.abs(this.v) > 3.0) this._wallImpact = Math.min(1.0, Math.abs(this.v) / 25.0);
        this.v = -this.v * 0.15;
        if (Math.abs(this.v) < 0.3) this.v = 0.0;
      }
    }

    this.aTrue = lastA;
    this.thetaAct = thetaCmd;
  }

  /** Simulate a single MaixCAM2 camera + YOLO26n + AdaptiveAlphaBetaFilter frame */
  detect(nowMs, forcedOccluded = false) {
    const dtMs = this.dt * 1000.0;
    let dropped = false;
    if (forcedOccluded) {
      dropped = true;
    } else if (this._lostBurstLeft > 0) {
      this._lostBurstLeft--;
      dropped = true;
    } else if (this.config.drop > 0.0 && (this._rng() + 1.0) * 0.5 < this.config.drop) {
      this._lostBurstLeft = Math.max(0, Math.round(this.config.burst) - 1);
      dropped = true;
    }

    if (dropped) {
      this._missMs += dtMs;
      this.observer.markMissing(nowMs);
      if (this.observer.x === null) this.lastEstV = 0.0;
      this.lastDetected = false;
      this.lastOutlier = false;
      this.lastConf = 0.0;
      return {
        detected: false,
        raw_x_cm: null,
        x_est_cm: null,
        v_est_cms: this.lastEstV,
        confidence: 0.0,
        is_outlier: false,
      };
    }

    this._missMs = 0.0;
    const noiseTerm = this.config.noise * this._rng();
    let rawX = this.x + noiseTerm;
    let isOutlier = false;
    if (this.config.outlier > 0.0 && (this._rng() + 1.0) * 0.5 < this.config.outlier) {
      const sign = this._rng() >= 0.0 ? 1.0 : -1.0;
      rawX += sign * this.config.out_cm;
      isOutlier = true;
    }

    const obs = this.observer.update(rawX, nowMs);
    const speedNorm = Math.min(1.0, Math.abs(this.v) / 25.0);
    const conf = clampRange(0.95 - speedNorm * 0.14 - (isOutlier ? 0.18 : 0.0) + this._rng() * 0.03, 0.55, 0.99);

    this.lastRawX = rawX;
    this.lastEstX = obs.x;
    this.lastEstV = obs.vx;
    this.lastDetected = true;
    this.lastOutlier = isOutlier;
    this.lastConf = conf;

    return {
      detected: true,
      raw_x_cm: rawX,
      x_est_cm: obs.x,
      v_est_cms: obs.vx,
      confidence: conf,
      is_outlier: isOutlier,
    };
  }

  /** Convenience step used by headless benchmarks */
  step(thetaCmd, nowMs, chassisAccelCms2 = 0.0, externalAccelCms2 = 0.0, sub = 20) {
    this.stepPhysics(thetaCmd, this.dt, chassisAccelCms2, externalAccelCms2, sub);
    return this.detect(nowMs, false);
  }
}

// ==================== CONTROLLERS ====================

export class PositionLoop {
  constructor() {
    this.kp_far = 1.50;
    this.kp_near = 1.50;
    this.near_band_cm = 2.0;
    this.ki = 0.0;
    this.v_max_cms = 12.0;
    this.v_floor_cms = 3.0;
    this.a_brake_cms2 = 16.0;
    this.i_limit_cms = 3.0;
    this.i_zone_cm = 2.0;
    this.reset();
  }

  reset() {
    this.integral = 0.0;
    this.err_cm = 0.0;
  }

  update(xRefCm, xEstCm, dt) {
    const err = xRefCm - xEstCm;
    this.err_cm = err;
    const kp = blendGain(this.kp_far, this.kp_near, err, this.near_band_cm);
    let vRef = kp * err;
    if (this.ki > 0.0 && dt > 0.0 && Math.abs(err) < this.i_zone_cm) {
      this.integral = clamp(this.integral + this.ki * err * dt, this.i_limit_cms);
      vRef += this.integral;
    } else if (this.ki <= 0.0) {
      this.integral = 0.0;
    }
    const vBrake = Math.sqrt(2.0 * Math.max(0.0, this.a_brake_cms2) * Math.abs(err));
    const vCap = Math.min(this.v_max_cms, Math.max(this.v_floor_cms, vBrake));
    return clamp(vRef, vCap);
  }
}

export class BallSpeedEstimator {
  constructor() {
    this.from_position = true;
    this.lpf = 0.70;
    this.a_max_cms2 = 200.0;
    this.reset();
  }

  reset() {
    this.x_prev = null;
    this.v_est = 0.0;
  }

  update(xCm, externalVCms, dt) {
    if (!this.from_position) {
      this.x_prev = xCm;
      this.v_est = externalVCms;
      return this.v_est;
    }
    if (this.x_prev === null || dt <= 0.0) {
      this.x_prev = xCm;
      return this.v_est;
    }
    let vRaw = (xCm - this.x_prev) / dt;
    this.x_prev = xCm;
    const maxStep = Math.abs(this.a_max_cms2) * dt;
    vRaw = clampRange(vRaw, this.v_est - maxStep, this.v_est + maxStep);
    const alpha = clampRange(this.lpf, 0.0, 1.0);
    this.v_est += alpha * (vRaw - this.v_est);
    return this.v_est;
  }
}

export class BallVelocityLoop {
  constructor() {
    this.kv_far = 4.4;
    this.kv_near = 4.4;
    this.ka_far = 1.5;
    this.ka_near = 1.5;
    this.near_band_cm = 2.0;
    this.omega_max_dps = 90.0;
    this.a_lpf = 0.50;
    this.a_max_cms2 = 200.0;
    this.reset();
  }

  reset() {
    this.v_prev = null;
    this.a_est = 0.0;
    this.err_cms = 0.0;
  }

  trackAccel(vCms, dt) {
    const aRaw = this.v_prev === null || dt <= 0.0 ? 0.0 : (vCms - this.v_prev) / dt;
    this.v_prev = vCms;
    const clamped = clamp(aRaw, this.a_max_cms2);
    this.a_est += this.a_lpf * (clamped - this.a_est);
  }

  update(vRefCms, vEstCms, errCm, dt) {
    this.trackAccel(vEstCms, dt);
    this.err_cms = vRefCms - vEstCms;
    const kv = blendGain(this.kv_far, this.kv_near, errCm, this.near_band_cm);
    const ka = blendGain(this.ka_far, this.ka_near, errCm, this.near_band_cm);
    const omega = kv * this.err_cms - ka * this.a_est;
    return clamp(omega, this.omega_max_dps);
  }
}

export class TravelLimiter {
  constructor() {
    this.SATURATED_SCALE = 0.05;
    this.theta_limit_deg = 30.0;
    this.soft_frac = 0.75;
    this.active = false;
    this.saturated = false;
  }

  apply(omegaDps, thetaDeg) {
    this.active = false;
    this.saturated = false;
    const limit = Math.abs(this.theta_limit_deg);
    if (limit <= 0.0) {
      this.active = true;
      this.saturated = true;
      return 0.0;
    }
    const outward = (omegaDps > 0.0 && thetaDeg > 0.0) || (omegaDps < 0.0 && thetaDeg < 0.0);
    if (!outward) return omegaDps;
    const travel = Math.abs(thetaDeg);
    if (travel >= limit) {
      this.active = true;
      this.saturated = true;
      return 0.0;
    }
    const soft = limit * clampRange(this.soft_frac, 0.0, 1.0);
    if (travel <= soft) return omegaDps;
    const span = limit - soft;
    const scale = span <= 1e-6 ? 0.0 : clampRange((limit - travel) / span, 0.0, 1.0);
    this.active = true;
    this.saturated = scale <= this.SATURATED_SCALE;
    return omegaDps * scale;
  }
}

export class StuckMonitor {
  constructor() {
    this.err_cm = 1.5;
    this.v_cms = 0.5;
    this.hold_ms = 1500;
    this.since_ms = null;
  }

  reset() {
    this.since_ms = null;
  }

  update(errCm, vCms, limiterSaturated, nowMs) {
    const bad = Math.abs(errCm) > this.err_cm && Math.abs(vCms) < this.v_cms && limiterSaturated;
    if (!bad) {
      this.since_ms = null;
      return false;
    }
    if (this.since_ms === null) {
      this.since_ms = nowMs;
      return false;
    }
    return nowMs - this.since_ms >= this.hold_ms;
  }
}

export class CascadeController {
  constructor(cfg = MAIN_DEFAULTS) {
    this.pos = new PositionLoop();
    this.speed = new BallSpeedEstimator();
    this.vel = new BallVelocityLoop();
    this.limiter = new TravelLimiter();
    this.stuck = new StuckMonitor();
    this.dir_sign = 1.0;
    this.x_guard_cm = 10.0;
    this.x_ref_max_cm = 10.0;
    this.relax_dps = 25.0;
    this.theta_cmd = 0.0;
    this.omega = 0.0;
    this.omega_feedback = 0.0;
    this.omega_feedforward = 0.0;
    this.v_ref_cms = 0.0;
    this.sync(cfg);
  }

  sync(cfg) {
    this.pos.kp_far = cfg.kp_far;
    this.pos.kp_near = cfg.kp_near;
    this.pos.near_band_cm = cfg.near_band_cm;
    this.pos.ki = cfg.ki_x;
    this.pos.v_max_cms = cfg.v_max_cms;
    this.pos.v_floor_cms = cfg.v_floor_cms;
    this.pos.a_brake_cms2 = cfg.a_brake_cms2;
    this.pos.i_limit_cms = cfg.i_lim_cms;
    this.pos.i_zone_cm = cfg.i_zone_cm;

    this.speed.from_position = Boolean(cfg.v_from_pos);
    this.speed.lpf = cfg.v_lpf;
    this.speed.a_max_cms2 = cfg.a_max_cms2;

    this.vel.kv_far = cfg.kv_far;
    this.vel.kv_near = cfg.kv_near;
    this.vel.ka_far = cfg.ka_far;
    this.vel.ka_near = cfg.ka_near;
    this.vel.near_band_cm = cfg.near_band_cm;
    this.vel.omega_max_dps = cfg.omega_max_dps;
    this.vel.a_lpf = cfg.a_lpf;
    this.vel.a_max_cms2 = cfg.a_max_cms2;

    this.limiter.theta_limit_deg = cfg.max_motor_deg;
    this.limiter.soft_frac = cfg.soft_frac;

    this.stuck.err_cm = cfg.stuck_err_cm;
    this.stuck.v_cms = cfg.stuck_v_cms;
    this.stuck.hold_ms = cfg.stuck_ms;

    this.dir_sign = cfg.dir_invert ? -1.0 : 1.0;
    this.x_guard_cm = cfg.x_guard_cm;
    this.x_ref_max_cm = cfg.x_ref_max_cm;
    this.relax_dps = cfg.relax_dps;
  }

  reset(thetaDeg = null) {
    this.pos.reset();
    this.speed.reset();
    this.vel.reset();
    this.stuck.reset();
    this.omega = 0.0;
    this.omega_feedback = 0.0;
    this.omega_feedforward = 0.0;
    this.v_ref_cms = 0.0;
    if (thetaDeg !== null) this.theta_cmd = thetaDeg;
  }

  _guardEnds(vRefCms, xEstCm) {
    const guard = Math.abs(this.x_guard_cm);
    const travel = Math.abs(xEstCm);
    if (travel <= guard) return vRefCms;
    const outward = (vRefCms > 0.0 && xEstCm > 0.0) || (vRefCms < 0.0 && xEstCm < 0.0);
    if (!outward) return vRefCms;
    const span = Math.max(1.0, BEAM_HALF_CM - guard);
    const scale = clampRange((BEAM_HALF_CM - travel) / span, 0.0, 1.0);
    return vRefCms * scale;
  }

  update(xRefCm, xEstCm, vEstCms, dt, nowMs, omegaFfDps = 0.0) {
    const ref = clamp(xRefCm, this.x_ref_max_cm);
    const vCtrl = this.speed.update(xEstCm, vEstCms, dt);
    const vRef = this._guardEnds(this.pos.update(ref, xEstCm, dt), xEstCm);
    this.v_ref_cms = vRef;

    // Single sign convention point
    const omegaFb = this.vel.update(vRef, vCtrl, this.pos.err_cm, dt) * this.dir_sign;
    this.omega_feedback = omegaFb;
    this.omega_feedforward = omegaFfDps;
    let omega = clamp(omegaFb + omegaFfDps, this.vel.omega_max_dps);
    omega = this.limiter.apply(omega, this.theta_cmd);
    this.omega = omega;

    this.theta_cmd = clamp(this.theta_cmd + omega * dt, this.limiter.theta_limit_deg);
    const isStuck = this.stuck.update(this.pos.err_cm, vCtrl, this.limiter.saturated, nowMs);
    if (isStuck) this.pos.integral = 0.0;

    return {
      err_cm: this.pos.err_cm,
      v_ref_cms: vRef,
      v_est_cms: vCtrl,
      omega_dps: omega,
      omega_feedback_dps: omegaFb,
      omega_feedforward_dps: omegaFfDps,
      theta_cmd: this.theta_cmd,
      a_est_cms2: this.vel.a_est,
      limited: this.limiter.active,
      saturated: this.limiter.saturated,
      stuck: isStuck,
    };
  }

  relax(dt) {
    this.pos.reset();
    this.speed.reset();
    this.vel.reset();
    this.stuck.reset();
    this.omega_feedback = 0.0;
    this.omega_feedforward = 0.0;
    this.v_ref_cms = 0.0;
    if (Math.abs(this.theta_cmd) <= 1e-3) {
      this.theta_cmd = 0.0;
      this.omega = 0.0;
    } else {
      const step = this.relax_dps * dt;
      const dir = this.theta_cmd > 0.0 ? -1.0 : 1.0;
      if (step >= Math.abs(this.theta_cmd)) {
        this.theta_cmd = 0.0;
        this.omega = 0.0;
      } else {
        this.omega = dir * this.relax_dps;
        this.theta_cmd += dir * step;
      }
    }
    return {
      err_cm: 0.0,
      v_ref_cms: 0.0,
      v_est_cms: 0.0,
      omega_dps: this.omega,
      omega_feedback_dps: 0.0,
      omega_feedforward_dps: 0.0,
      theta_cmd: this.theta_cmd,
      a_est_cms2: 0.0,
      limited: false,
      saturated: false,
      stuck: false,
    };
  }
}

/** Educational comparison controller: single-loop PD/PID directly outputting theta */
export class FlatPidController {
  constructor(cfg = MAIN_DEFAULTS) {
    this.speed = new BallSpeedEstimator();
    this.theta_cmd = 0.0;
    this.omega = 0.0;
    this.v_ref_cms = 0.0;
    this.err_cm = 0.0;
    this.sync(cfg);
  }

  sync(cfg) {
    this.kp = cfg.flat_kp ?? 2.2;
    this.kd = cfg.flat_kd ?? 1.0;
    this.max_motor_deg = cfg.max_motor_deg;
    this.dir_sign = cfg.dir_invert ? -1.0 : 1.0;
    this.speed.from_position = Boolean(cfg.v_from_pos);
    this.speed.lpf = cfg.v_lpf;
    this.speed.a_max_cms2 = cfg.a_max_cms2;
  }

  reset(thetaDeg = 0.0) {
    this.speed.reset();
    this.theta_cmd = thetaDeg;
    this.omega = 0.0;
    this.err_cm = 0.0;
  }

  update(xRefCm, xEstCm, vEstCms, dt, ffThetaDeg = 0.0) {
    const vCtrl = this.speed.update(xEstCm, vEstCms, dt);
    const err = xRefCm - xEstCm;
    this.err_cm = err;
    const target = clamp((this.kp * err - this.kd * vCtrl) * this.dir_sign + ffThetaDeg, this.max_motor_deg);
    this.omega = dt > 0.0 ? (target - this.theta_cmd) / dt : 0.0;
    this.theta_cmd = target;
    return {
      err_cm: err,
      v_ref_cms: 0.0,
      v_est_cms: vCtrl,
      omega_dps: this.omega,
      omega_feedback_dps: this.omega,
      omega_feedforward_dps: 0.0,
      theta_cmd: this.theta_cmd,
      a_est_cms2: 0.0,
      limited: Math.abs(target) >= this.max_motor_deg - 0.01,
      saturated: false,
      stuck: false,
    };
  }
}

// ==================== TASK 3: OPEN-LOOP + CASCADE ====================

export class OpenLoopPlan {
  constructor() {
    this.reset();
  }

  reset() {
    this.active = false;
    this.t_start_ms = 0;
    this.segs = []; // [{ t0, t1, th0, th1, perDeg }]
    this.move2_start_s = 0.0;
    this.total_s = 0.0;
    this.t1_s = 0.0;
    this.t2_s = 0.0;
    this.theta_deg = 0.0;
    this.error = "";
    this.trim_deg = 0.0;
    this.omega_dps = 0.0;
    this.trim_settled = 9e9;
    this._r = 0;
    this._f = 0;
    this._th = 0;
    this._a2 = 0;
    this._move2_idx = 0;
  }

  static holdFor(dCm, aCms2, rS, fS) {
    if (aCms2 <= 0.0) return null;
    const b = rS + fS;
    const c = (rS * rS) / 3.0 + (rS * fS) / 2.0 + (fS * fS) / 6.0 - Math.abs(dCm) / aCms2;
    const disc = b * b - 4.0 * c;
    if (disc < 0.0) return null;
    const t = (-b + Math.sqrt(disc)) / 2.0;
    return t >= 0.0 ? t : null;
  }

  _moveSegs(t0S, sign, holdS, perDeg) {
    const a = sign * this._th;
    const out = [];
    let t = t0S;
    const table = [
      [this._r, 0.0, a],
      [holdS, a, a],
      [this._f, a, -a],
      [holdS, -a, -a],
      [this._r, -a, 0.0],
    ];
    for (const [dur, s0, s1] of table) {
      out.push({ t0: t, t1: t + dur, th0: s0, th1: s1, perDeg });
      t += dur;
    }
    return { segs: out, endT: t };
  }

  build(d1Cm, d2Cm, cfg) {
    this.reset();
    this._r = Math.max(0.0, cfg.ol_ramp_ms / 1000.0);
    this._f = Math.max(0.0, cfg.ol_flip_ms / 1000.0);
    this._th = Math.min(Math.abs(cfg.ol_theta_deg), Math.abs(cfg.max_motor_deg));
    const a1 = Math.abs(cfg.ol_a1_cms2);
    this._a2 = Math.abs(cfg.ol_a2_cms2);
    const dwell = Math.max(0.0, cfg.ol_dwell_ms / 1000.0);

    if (this._th <= 0.0 || a1 <= 0.0 || this._a2 <= 0.0) {
      this.error = "OL: 倾角或加速度为零";
      return false;
    }
    const t1 = OpenLoopPlan.holdFor(d1Cm, a1, this._r, this._f);
    const t2 = OpenLoopPlan.holdFor(d2Cm, this._a2, this._r, this._f);
    if (t1 === null || t2 === null) {
      this.error = "OL: 倾角过大，光斜坡就走过头了（减小 ol_theta_deg）";
      return false;
    }

    const m1 = this._moveSegs(0.0, d1Cm >= 0.0 ? 1.0 : -1.0, t1, a1 / this._th);
    const segs = m1.segs;
    let t = m1.endT;
    segs.push({ t0: t, t1: t + dwell, th0: 0.0, th1: 0.0, perDeg: 0.0 });
    t += dwell;
    this.move2_start_s = t;
    this._move2_idx = segs.length;
    const m2 = this._moveSegs(t, d2Cm >= 0.0 ? 1.0 : -1.0, t2, this._a2 / this._th);
    segs.push(...m2.segs);

    this.segs = segs;
    this.t1_s = t1;
    this.t2_s = t2;
    this.total_s = m2.endT;
    this.theta_deg = this._th;
    return true;
  }

  replanMove2(d2Cm) {
    if (!this.active && this.segs.length === 0) return false;
    const t2 = OpenLoopPlan.holdFor(d2Cm, this._a2, this._r, this._f);
    if (t2 === null) return false;
    const m2 = this._moveSegs(this.move2_start_s, d2Cm >= 0.0 ? 1.0 : -1.0, t2, this._a2 / this._th);
    this.segs = this.segs.slice(0, this._move2_idx).concat(m2.segs);
    this.t2_s = t2;
    this.total_s = m2.endT;
    return true;
  }

  start(nowMs) {
    this.t_start_ms = nowMs;
    this.active = true;
  }

  finish() {
    this.active = false;
  }

  clock(nowMs) {
    return (nowMs - this.t_start_ms) / 1000.0;
  }

  thetaAt(tS) {
    if (tS < 0.0 || tS >= this.total_s) return 0.0;
    for (const s of this.segs) {
      if (tS >= s.t0 && tS < s.t1) {
        if (s.t1 - s.t0 <= 1e-9) return s.th1;
        const u = (tS - s.t0) / (s.t1 - s.t0);
        return s.th0 + (s.th1 - s.th0) * u;
      }
    }
    return 0.0;
  }

  thetaNow(nowMs, dirInvert = 0, leadMs = 20) {
    if (!this.active) return null;
    const t = this.clock(nowMs);
    if (t > this.total_s) return null;
    const sign = dirInvert ? -1.0 : 1.0;
    return sign * this.thetaAt(t + leadMs / 1000.0) + this.trim_deg;
  }

  sampleWaveform(nPoints = 120) {
    const pts = [];
    const total = Math.max(0.1, this.total_s);
    for (let i = 0; i <= nPoints; i++) {
      const t = (total * i) / nPoints;
      pts.push({ t, theta: this.thetaAt(t) });
    }
    return pts;
  }
}

export class Task3Controller {
  constructor(cfg = TASK3_DEFAULTS) {
    this.cfg = cfg;
    this.plan = new OpenLoopPlan();
    this.cascade = new CascadeController({ ...MAIN_DEFAULTS, ...cfg });
    this.theta_cmd = 0.0;
    this.omega = 0.0;
    this.v_ref_cms = 0.0;
    this.err_cm = 0.0;
    this.a_est = 0.0;
    this.limited = false;
    this.saturated = false;
    this._was_ol = false;
    this.was_playing = false;
    this.resetTrim();
    this.reset(0.0);
  }

  sync(cfg) {
    this.cfg = cfg;
    this.cascade.sync({ ...MAIN_DEFAULTS, ...cfg });
  }

  resetTrim() {
    this.trim_hist = [];
    this.trim_est = 0.0;
    this.omega_slow = 0.0;
    this.plan.trim_settled = 9e9;
  }

  reset(thetaDeg = null) {
    this.cascade.reset(thetaDeg);
    this._was_ol = false;
    this.was_playing = false;
    this.omega = 0.0;
    this.v_ref_cms = 0.0;
    this.err_cm = 0.0;
    this.a_est = 0.0;
    this.limited = false;
    this.saturated = false;
    if (thetaDeg !== null) this.theta_cmd = thetaDeg;
  }

  observeTrim(thetaDeg, omegaDps) {
    this.omega_slow += TRIM_LPF * (omegaDps - this.omega_slow);
    this.trim_hist.push(thetaDeg);
    if (this.trim_hist.length > TRIM_WIN) this.trim_hist.shift();
    let lo = Infinity;
    let hi = -Infinity;
    let sum = 0.0;
    for (const v of this.trim_hist) {
      if (v < lo) lo = v;
      if (v > hi) hi = v;
      sum += v;
    }
    this.trim_est = sum / this.trim_hist.length;
    this.plan.trim_settled = this.trim_hist.length >= TRIM_WIN ? hi - lo : 9e9;
    this.plan.omega_dps = Math.abs(this.omega_slow);
  }

  update(xRefCm, xCm, vExtCms, dt, nowMs) {
    this.sync(this.cfg);
    const ref = clamp(xRefCm, this.cfg.x_ref_max_cm);

    if (!this.plan.active) {
      this.observeTrim(this.theta_cmd, this.omega);
    }
    this.plan.omega_dps = Math.abs(this.omega_slow);

    if (this.plan.active && !this.was_playing) {
      const est = this.trim_hist.length < TRIM_WIN ? 0.0 : this.trim_est;
      this.plan.trim_deg =
        Math.abs(est) <= TRIM_DEAD_DEG
          ? 0.0
          : est - (est > 0.0 ? TRIM_DEAD_DEG : -TRIM_DEAD_DEG);
    }
    this.was_playing = this.plan.active;

    const thetaOl = this.plan.thetaNow(nowMs, this.cfg.dir_invert, this.cfg.ol_lead_ms);
    if (thetaOl !== null) {
      // Keep velocity & accel filters hot during open-loop playback
      const vCtrl = this.cascade.speed.update(xCm, vExtCms, dt);
      this.cascade.vel.trackAccel(vCtrl, dt);
      this._was_ol = true;
      const clampedOl = clamp(thetaOl, this.cfg.max_motor_deg);
      this.omega = dt > 0.0 ? clamp((clampedOl - this.theta_cmd) / dt, this.cfg.omega_max_dps) : 0.0;
      this.theta_cmd = clampedOl;
      this.cascade.theta_cmd = clampedOl;
      this.err_cm = ref - xCm;
      this.v_ref_cms = 0.0;
      this.a_est = this.cascade.vel.a_est;
      this.limited = Math.abs(clampedOl) >= Math.abs(this.cfg.max_motor_deg) - 1e-4;
      this.saturated = false;
      return {
        err_cm: this.err_cm,
        v_ref_cms: 0.0,
        v_est_cms: vCtrl,
        omega_dps: this.omega,
        omega_feedback_dps: 0.0,
        omega_feedforward_dps: 0.0,
        theta_cmd: this.theta_cmd,
        a_est_cms2: this.a_est,
        limited: this.limited,
        stuck: false,
        openloop: true,
      };
    }

    if (this._was_ol) {
      this._was_ol = false;
      this.cascade.pos.integral = 0.0;
      this.cascade.stuck.reset();
      this.cascade.theta_cmd = this.theta_cmd;
    }

    const res = this.cascade.update(ref, xCm, vExtCms, dt, nowMs, 0.0);
    this.theta_cmd = res.theta_cmd;
    this.omega = res.omega_dps;
    this.v_ref_cms = res.v_ref_cms;
    this.err_cm = res.err_cm;
    this.a_est = res.a_est_cms2;
    this.limited = res.limited;
    this.saturated = res.saturated;
    return { ...res, openloop: false };
  }
}

export class Task3FSM {
  static IDLE = "IDLE";
  static ARM = "ARM";
  static READY = "READY";
  static GO_POS = "GO+5";
  static GO_NEG = "GO-5";
  static SETTLE = "SETTLE";
  static DONE = "DONE";

  constructor(cfg = TASK3_DEFAULTS, plan = null) {
    this.cfg = cfg;
    this.plan = plan || new OpenLoopPlan();
    this.reset();
  }

  reset() {
    this.state = Task3FSM.IDLE;
    this.t0 = null;
    this.arm_since = null;
    this.arm_start = null;
    this.go_pressed = false;
    this.arrive_since = null;
    this.settle_since = null;
    this.total_s = null;
    this.overtime = false;
    this.peak_pos_cm = null;
    this.trough_pos_cm = null;
    this.err_settle_cm = 0.0;
    this.ol_x0_cm = null;
    this.ol_x1_cm = null;
    this.ol_x2_cm = null;
    this.pos_hist = [];
    this.last_report = null;
    this.plan.reset();
  }

  start() {
    this.reset();
    this.state = Task3FSM.ARM;
  }

  confirmStart() {
    this.go_pressed = true;
  }

  get err_pos_cm() {
    return this.peak_pos_cm === null ? 0.0 : Math.abs(this.peak_pos_cm - TASK_POS_CM);
  }

  get err_neg_cm() {
    const troughErr = this.trough_pos_cm === null ? 0.0 : Math.abs(this.trough_pos_cm - TASK_NEG_CM);
    return Math.max(troughErr, this.err_settle_cm);
  }

  elapsedS(nowMs) {
    if (this.total_s !== null) return this.total_s;
    if (this.t0 === null) return 0.0;
    return Math.max(0.0, (nowMs - this.t0) / 1000.0);
  }

  _landmark(posCm) {
    if (!this.pos_hist.length) return posCm;
    return medianOf(this.pos_hist);
  }

  _leaveArm(posCm, nowMs) {
    this.state = Task3FSM.GO_POS;
    this.t0 = nowMs;
    if (this.cfg.ol_enable) {
      if (this.plan.build(TASK_POS_CM - posCm, TASK_NEG_CM - TASK_POS_CM, this.cfg)) {
        this.ol_x0_cm = this._landmark(posCm);
        this.plan.start(nowMs);
      }
    }
  }

  _buildReport(vCms) {
    const candidates = [
      ["move1", "ol_a1_cms2", this.ol_x0_cm, this.ol_x1_cm, TASK_POS_CM],
      ["move2", "ol_a2_cms2", this.ol_x1_cm, this.ol_x2_cm, TASK_NEG_CM],
    ];
    const legs = [];
    const textLines = [
      `OL 交棒: 位置 ${this.ol_x2_cm >= 0 ? "+" : ""}${this.ol_x2_cm.toFixed(2)}cm  速度 ${vCms >= 0 ? "+" : ""}${vCms.toFixed(1)}cm/s`,
    ];
    for (const [name, key, xFrom, xTo, target] of candidates) {
      if (xFrom === null || xTo === null) continue;
      const want = target - xFrom;
      const got = xTo - xFrom;
      if (Math.abs(want) < 0.1) continue;
      const ratio = got / want;
      const oldVal = this.cfg[key];
      if (ratio < CAL_MIN_RATIO) {
        legs.push({ name, key, want, got, ratio, oldVal, newVal: oldVal, clamped: false, trusted: false });
        textLines.push(`OL ${name}: 该走 ${want.toFixed(2)} 实走 ${got.toFixed(2)} cm -> 不可信，不建议修改`);
      } else {
        const clamped = ratio > CAL_MAX_RATIO;
        const used = clamped ? CAL_MAX_RATIO : ratio;
        const newVal = Number((oldVal * used).toFixed(2));
        legs.push({ name, key, want, got, ratio, oldVal, newVal, clamped, trusted: true });
        textLines.push(
          `OL ${name}: 该走 ${want.toFixed(2)} 实走 ${got.toFixed(2)} cm -> ${key} ${oldVal.toFixed(1)} -> ${newVal.toFixed(1)}${clamped ? " (夹)" : ""}`
        );
      }
    }
    this.last_report = { legs, textLines };
  }

  _stepOpenloop(posCm, vCms, nowMs) {
    const t = this.plan.clock(nowMs);
    if (t < this.plan.move2_start_s) {
      return TASK_POS_CM;
    }
    if (this.state !== Task3FSM.GO_NEG) {
      this.ol_x1_cm = this._landmark(posCm);
      this.plan.replanMove2(TASK_NEG_CM - this.ol_x1_cm);
      this.state = Task3FSM.GO_NEG;
    }
    if (t < this.plan.total_s) {
      return TASK_NEG_CM;
    }
    this.ol_x2_cm = this._landmark(posCm);
    this.plan.finish();
    this._buildReport(vCms);
    return TASK_NEG_CM;
  }

  _trackErrors(posCm) {
    if (this.state === Task3FSM.IDLE || this.state === Task3FSM.ARM || this.state === Task3FSM.READY) return;
    if (this.peak_pos_cm === null || posCm > this.peak_pos_cm) this.peak_pos_cm = posCm;
    if (this.state === Task3FSM.GO_NEG || this.state === Task3FSM.SETTLE || this.state === Task3FSM.DONE) {
      if (this.trough_pos_cm === null || posCm < this.trough_pos_cm) this.trough_pos_cm = posCm;
    }
    if (this.state === Task3FSM.SETTLE || this.state === Task3FSM.DONE) {
      this.err_settle_cm = Math.max(this.err_settle_cm, Math.abs(posCm - TASK_NEG_CM));
    }
  }

  step(posCm, vCms, nowMs) {
    this.pos_hist.push(posCm);
    if (this.pos_hist.length > LANDMARK_FRAMES) this.pos_hist.shift();
    this._trackErrors(posCm);

    if (this.state === Task3FSM.IDLE) return 0.0;

    if (this.state === Task3FSM.ARM) {
      if (this.cfg.arm_skip) {
        this._leaveArm(posCm, nowMs);
        return this.plan.active ? this._stepOpenloop(posCm, vCms, nowMs) : TASK_POS_CM;
      }
      if (this.arm_start === null) this.arm_start = nowMs;
      const centered = Math.abs(posCm) < this.cfg.arm_pos_cm && Math.abs(vCms) < this.cfg.arm_v_cms;
      const trimReady =
        !this.cfg.ol_enable ||
        (this.plan.omega_dps < this.cfg.arm_omega_dps && this.plan.trim_settled < this.cfg.arm_trim_deg);
      const timedOut = nowMs - this.arm_start >= this.cfg.arm_max_ms;

      let go = false;
      if (centered && trimReady) {
        if (this.arm_since === null) this.arm_since = nowMs;
        else if (nowMs - this.arm_since >= this.cfg.arm_ms) go = true;
      } else {
        this.arm_since = null;
      }
      if (go || timedOut) {
        if (!this.cfg.arm_confirm) {
          this._leaveArm(posCm, nowMs);
          return this.plan.active ? this._stepOpenloop(posCm, vCms, nowMs) : TASK_POS_CM;
        }
        this.state = Task3FSM.READY;
        this.go_pressed = false;
      }
      return 0.0;
    }

    if (this.state === Task3FSM.READY) {
      if (!this.go_pressed) return 0.0;
      this._leaveArm(posCm, nowMs);
      return this.plan.active ? this._stepOpenloop(posCm, vCms, nowMs) : TASK_POS_CM;
    }

    if (this.t0 !== null && !this.overtime && nowMs - this.t0 > this.cfg.task_timeout_ms) {
      this.overtime = true;
    }

    if (this.plan.active) {
      return this._stepOpenloop(posCm, vCms, nowMs);
    }

    if (this.state === Task3FSM.GO_POS) {
      const atPos = Math.abs(posCm - TASK_POS_CM) < this.cfg.arrive_win_cm && Math.abs(vCms) < this.cfg.arrive_v_cms;
      if (atPos) {
        if (this.arrive_since === null) this.arrive_since = nowMs;
        else if (nowMs - this.arrive_since >= this.cfg.arrive_ms) this.state = Task3FSM.GO_NEG;
      } else {
        this.arrive_since = null;
      }
      return TASK_POS_CM;
    }

    if (this.state === Task3FSM.GO_NEG || this.state === Task3FSM.SETTLE) {
      const inWin = Math.abs(posCm - TASK_NEG_CM) < this.cfg.settle_pos_cm && Math.abs(vCms) < this.cfg.settle_v_cms;
      if (inWin) {
        if (this.settle_since === null) {
          this.settle_since = nowMs;
          this.state = Task3FSM.SETTLE;
        } else if (nowMs - this.settle_since >= this.cfg.settle_ms) {
          this.state = Task3FSM.DONE;
          this.total_s = (nowMs - this.t0) / 1000.0;
        }
      } else {
        this.settle_since = null;
        this.state = Task3FSM.GO_NEG;
      }
      return TASK_NEG_CM;
    }

    return TASK_NEG_CM;
  }
}

export function adoptCalibration(cfg, report) {
  if (!report || !report.legs) return false;
  let changed = false;
  for (const leg of report.legs) {
    if (!leg.trusted) continue;
    cfg[leg.key] = leg.newVal;
    changed = true;
  }
  return changed;
}

// ==================== 50 HZ UART1 INERTIA PROTOCOL ====================

export function crc16Modbus(bytes, length = bytes.length) {
  let crc = 0xFFFF;
  for (let i = 0; i < length; i++) {
    crc ^= bytes[i];
    for (let b = 0; b < 8; b++) {
      crc = crc & 1 ? (crc >>> 1) ^ 0xA001 : crc >>> 1;
    }
  }
  return crc & 0xFFFF;
}

function toInt16(val) {
  return Math.max(-32768, Math.min(32767, Math.round(val)));
}

export function encodeInertiaFrame({
  sequence = 0,
  task = 4,
  state = STATE_STABLE,
  flags = 0,
  ax_mg = 0,
  ay_mg = 0,
  az_mg = 1000,
  roll_cdeg = 0,
  pitch_cdeg = 0,
  yaw_rate_cdps = 0,
  encoder_speed_mms = 0,
  encoder_accel_mms2 = 0,
  forward_pwm_tenths = 0,
  steer_pwm_tenths = 0,
  forward_pwm_rate = 0,
}) {
  const buf = new Uint8Array(FRAME_LENGTH);
  const view = new DataView(buf.buffer);
  buf[0] = FRAME_HEADER_0;
  buf[1] = FRAME_HEADER_1;
  buf[2] = FRAME_VERSION;
  buf[3] = PAYLOAD_LENGTH;
  buf[4] = sequence & 0xFF;
  buf[5] = task & 0xFF;
  buf[6] = state & 0xFF;
  buf[7] = flags & 0xFF;

  const vals = [
    ax_mg, ay_mg, az_mg, roll_cdeg, pitch_cdeg, yaw_rate_cdps,
    encoder_speed_mms, encoder_accel_mms2, forward_pwm_tenths, steer_pwm_tenths, forward_pwm_rate,
  ];
  for (let i = 0; i < 11; i++) {
    view.setInt16(8 + i * 2, toInt16(vals[i]), true);
  }
  const crc = crc16Modbus(buf, 30);
  view.setUint16(30, crc, true);
  return buf;
}

export class InertiaTelemetryParser {
  constructor(maxBuffer = 512) {
    this.buffer = [];
    this.maxBuffer = Math.max(FRAME_LENGTH * 2, maxBuffer);
    this.resetStats();
  }

  resetStats() {
    this.buffer = [];
    this.framesOk = 0;
    this.crcErrors = 0;
    this.formatErrors = 0;
    this.noiseBytes = 0;
    this.droppedFrames = 0;
    this.duplicateFrames = 0;
    this.lastSequence = null;
  }

  feed(bytes) {
    for (let i = 0; i < bytes.length; i++) this.buffer.push(bytes[i]);
    if (this.buffer.length > this.maxBuffer) {
      const excess = this.buffer.length - this.maxBuffer;
      this.buffer.splice(0, excess);
      this.noiseBytes += excess;
    }
    const frames = [];
    while (this.buffer.length >= 2) {
      let headerAt = -1;
      for (let i = 0; i < this.buffer.length - 1; i++) {
        if (this.buffer[i] === FRAME_HEADER_0 && this.buffer[i + 1] === FRAME_HEADER_1) {
          headerAt = i;
          break;
        }
      }
      if (headerAt < 0) {
        const keep = this.buffer[this.buffer.length - 1] === FRAME_HEADER_0 ? 1 : 0;
        const discard = this.buffer.length - keep;
        if (discard > 0) {
          this.buffer.splice(0, discard);
          this.noiseBytes += discard;
        }
        break;
      }
      if (headerAt > 0) {
        this.buffer.splice(0, headerAt);
        this.noiseBytes += headerAt;
      }
      if (this.buffer.length < FRAME_LENGTH) break;
      if (this.buffer[2] !== FRAME_VERSION || this.buffer[3] !== PAYLOAD_LENGTH) {
        this.buffer.shift();
        this.formatErrors++;
        continue;
      }
      const raw = new Uint8Array(this.buffer.slice(0, FRAME_LENGTH));
      const view = new DataView(raw.buffer);
      const expectedCrc = view.getUint16(30, true);
      if (crc16Modbus(raw, 30) !== expectedCrc) {
        this.buffer.shift();
        this.crcErrors++;
        continue;
      }
      this.buffer.splice(0, FRAME_LENGTH);
      const flags = raw[7];
      const frame = {
        raw,
        sequence: raw[4],
        task: raw[5],
        state: raw[6],
        flags,
        imu_valid: Boolean(flags & FLAG_IMU_VALID),
        encoder_valid: Boolean(flags & FLAG_ENCODER_VALID),
        task_456: Boolean(flags & FLAG_TASK_456),
        motor_output: Boolean(flags & FLAG_MOTOR_OUTPUT),
        ax_mg: view.getInt16(8, true),
        ay_mg: view.getInt16(10, true),
        az_mg: view.getInt16(12, true),
        roll_cdeg: view.getInt16(14, true),
        pitch_cdeg: view.getInt16(16, true),
        yaw_rate_cdps: view.getInt16(18, true),
        encoder_speed_mms: view.getInt16(20, true),
        encoder_accel_mms2: view.getInt16(22, true),
        forward_pwm_tenths: view.getInt16(24, true),
        steer_pwm_tenths: view.getInt16(26, true),
        forward_pwm_rate: view.getInt16(28, true),
        sequence_advanced: true,
        imuAxisMg(axis) {
          if (axis === 1) return this.ay_mg;
          if (axis === 2) return this.az_mg;
          return this.ax_mg;
        },
      };
      this._trackSeq(frame);
      this.framesOk++;
      frames.push(frame);
    }
    return frames;
  }

  _trackSeq(frame) {
    if (this.lastSequence === null) {
      this.lastSequence = frame.sequence;
      return;
    }
    const delta = (frame.sequence - this.lastSequence) & 0xFF;
    if (delta === 0) {
      frame.sequence_advanced = false;
      this.duplicateFrames++;
      return;
    }
    if (delta > 1) this.droppedFrames += delta - 1;
    this.lastSequence = frame.sequence;
  }
}

export class InertiaFeedForward {
  constructor(cfg = MAIN_DEFAULTS) {
    this.latest = null;
    this.last_new_ms = null;
    this.imu_bias_mg = 0.0;
    this.imu_bias_valid = false;
    this.theta_target_deg = 0.0;
    this.theta_deg = 0.0;
    this.omega_dps = 0.0;
    this.active = false;
    this.reason = "no-data";
    this.contrib_pwm = 0.0;
    this.contrib_enc = 0.0;
    this.contrib_imu = 0.0;
    this.sync(cfg);
  }

  sync(cfg) {
    const prevAxis = this.imu_axis;
    this.enabled = Boolean(cfg.ff_enabled);
    this.k_pwm = cfg.ff_k_pwm;
    this.k_encoder = cfg.ff_k_encoder;
    this.k_imu = cfg.ff_k_imu;
    this.imu_axis = Math.round(cfg.ff_imu_axis || 0);
    if (prevAxis !== undefined && prevAxis !== this.imu_axis) {
      this.imu_bias_mg = 0.0;
      this.imu_bias_valid = false;
    }
    this.imu_sign = cfg.ff_imu_invert ? -1.0 : 1.0;
    this.max_deg = Math.abs(cfg.ff_max_deg);
    this.attack_ms = Math.max(1.0, cfg.ff_attack_ms);
    this.release_ms = Math.max(1.0, cfg.ff_release_ms);
    this.timeout_ms = Math.max(1.0, cfg.ff_timeout_ms);
    this.omega_max_dps = Math.abs(cfg.ff_omega_max_dps);
    this.bias_lpf = clampRange(cfg.ff_bias_lpf, 0.0, 1.0);
  }

  resetOutput() {
    this.theta_target_deg = 0.0;
    this.theta_deg = 0.0;
    this.omega_dps = 0.0;
    this.active = false;
    this.reason = "mode";
    this.contrib_pwm = 0.0;
    this.contrib_enc = 0.0;
    this.contrib_imu = 0.0;
  }

  noteFrame(frame, nowMs) {
    this.latest = frame;
    if (!frame.sequence_advanced) return;
    this.last_new_ms = nowMs;
    if (frame.state === STATE_STABLE && frame.imu_valid) {
      const sample = frame.imuAxisMg(this.imu_axis);
      if (!this.imu_bias_valid) {
        this.imu_bias_mg = sample;
        this.imu_bias_valid = true;
      } else {
        this.imu_bias_mg += this.bias_lpf * (sample - this.imu_bias_mg);
      }
    }
  }

  frameAgeMs(nowMs) {
    if (this.last_new_ms === null) return -1;
    return Math.max(0, nowMs - this.last_new_ms);
  }

  _gate(nowMs, allow) {
    if (!allow) return [false, "mode"];
    if (!this.enabled) return [false, "disabled"];
    if (!this.latest || this.last_new_ms === null) return [false, "no-data"];
    if (this.frameAgeMs(nowMs) > this.timeout_ms) return [false, "timeout"];
    if (!this.latest.task_456) return [false, "task"];
    if (this.latest.state !== STATE_RUNNING && this.latest.state !== STATE_SOFT_STOP) return [false, "state"];
    return [true, "active"];
  }

  _target() {
    const f = this.latest;
    this.contrib_pwm = this.k_pwm * f.forward_pwm_rate;
    this.contrib_enc = f.encoder_valid ? this.k_encoder * f.encoder_accel_mms2 : 0.0;
    this.contrib_imu =
      f.imu_valid && this.imu_bias_valid
        ? this.k_imu * this.imu_sign * (f.imuAxisMg(this.imu_axis) - this.imu_bias_mg)
        : 0.0;
    return clamp(this.contrib_pwm + this.contrib_enc + this.contrib_imu, this.max_deg);
  }

  update(nowMs, dt, allow = true) {
    const [gate, reason] = this._gate(nowMs, allow);
    this.active = gate;
    this.reason = reason;
    if (gate) {
      this.theta_target_deg = this._target();
    } else {
      this.theta_target_deg = 0.0;
      this.contrib_pwm = 0.0;
      this.contrib_enc = 0.0;
      this.contrib_imu = 0.0;
    }

    if (dt <= 0.0) {
      this.omega_dps = 0.0;
      return this.telemetry(nowMs);
    }

    let step = 0.0;
    if (gate) {
      const alpha = Math.min(1.0, dt / (this.attack_ms / 1000.0));
      step = (this.theta_target_deg - this.theta_deg) * alpha;
    } else {
      const releaseRate = this.max_deg / (this.release_ms / 1000.0);
      step = clamp(-this.theta_deg, releaseRate * dt);
      if (Math.abs(step) >= Math.abs(this.theta_deg)) step = -this.theta_deg;
    }
    step = clamp(step, this.omega_max_dps * dt);
    this.theta_deg = clamp(this.theta_deg + step, this.max_deg);
    this.omega_dps = clamp(step / dt, this.omega_max_dps);
    return this.telemetry(nowMs);
  }

  telemetry(nowMs) {
    return {
      active: this.active,
      reason: this.reason,
      target_deg: this.theta_target_deg,
      theta_deg: this.theta_deg,
      omega_dps: this.omega_dps,
      age_ms: this.frameAgeMs(nowMs),
      imu_bias_mg: this.imu_bias_valid ? this.imu_bias_mg : null,
      contrib_pwm: this.contrib_pwm,
      contrib_enc: this.contrib_enc,
      contrib_imu: this.contrib_imu,
    };
  }
}

// ==================== CHASSIS & 5832MM TRACK SIMULATOR ====================

/** Map arc distance s ∈ [0, 5832 mm] to clockwise stadium oval pose (origin at start line A, heading +X) */
export function trackPoseFromDistance(sMm) {
  const L = TRACK_STRAIGHT_MM;
  const R = TRACK_RADIUS_MM;
  const arcLen = Math.PI * R;
  const total = 2.0 * L + 2.0 * arcLen;
  const s = ((sMm % total) + total) % total;

  // Segment 0: top straight left->right (0..L)
  if (s < L) {
    return { x: s, y: 0.0, heading: 0.0, onArc: false, segment: "straight1" };
  }
  // Segment 1: right semicircle clockwise (L .. L + pi*R)
  if (s < L + arcLen) {
    const phi = (s - L) / R; // 0 .. pi
    return {
      x: L + R * Math.sin(phi),
      y: R * (1.0 - Math.cos(phi)),
      heading: phi,
      onArc: true,
      segment: "arc1",
    };
  }
  // Segment 2: bottom straight right->left
  if (s < 2.0 * L + arcLen) {
    const u = s - (L + arcLen);
    return {
      x: L - u,
      y: 2.0 * R,
      heading: Math.PI,
      onArc: false,
      segment: "straight2",
    };
  }
  // Segment 3: left semicircle clockwise back to A
  const phi = (s - (2.0 * L + arcLen)) / R;
  return {
    x: -R * Math.sin(phi),
    y: R * (1.0 + Math.cos(phi)),
    heading: Math.PI + phi,
    onArc: true,
    segment: "arc2",
  };
}

export class ChassisSimulator {
  constructor(cfg = CHASSIS_DEFAULTS) {
    this.cfg = { ...CHASSIS_DEFAULTS, ...cfg };
    this.reset();
  }

  reset() {
    this.mode = "idle"; // "idle" | "task4" | "task56"
    this.state = STATE_STABLE;
    this.runTimeMs = 0.0;
    this.softStopStartMs = null;
    this.softStopStartPwm = 0.0;
    this.distanceMm = 0.0;
    this.pwm = 0.0;
    this.prevPwm = 0.0;
    this.pwmRate = 0.0;
    this.steerPwm = 0.0;
    this.speedMms = 0.0;
    this.prevSpeedMms = 0.0;
    this.accelCms2 = 0.0;
    this.yawDeg = 0.0;
    this.yawRateDps = 0.0;
    this.trackX = 0.0;
    this.trackY = 0.0;
    this.heading = 0.0;
    this.onArc = false;
    this.lineMask = 0x18; // L1 + R1 centered
    this.crossLineSeen = false;
    this.finished = false;
    this.overtime = false;
    this.finishTimeS = null;
    this.seq = 0;
    this.txTimerMs = 0.0;
    this.lastFrameBytes = null;
    this.wheelAngleRad = 0.0;
    this.trail = [];
    this._impulseAccelCms2 = 0.0;
    this._impulseLeftMs = 0.0;
  }

  startMode(mode) {
    const prevSeq = this.seq;
    this.reset();
    this.seq = prevSeq;
    this.mode = mode;
    this.state = mode === "idle" ? STATE_STABLE : STATE_RUNNING;
    this.runTimeMs = 0.0;
    this.distanceMm = 0.0;
    this.trail = [{ x: 0, y: 0 }];
  }

  injectImpulse(accelCms2, durationMs = 280) {
    this._impulseAccelCms2 = accelCms2;
    this._impulseLeftMs = durationMs;
  }

  step(dtS, nowMs, uartOutCallback) {
    const dtMs = dtS * 1000.0;
    const smooth = Boolean(this.cfg.smooth_scurve);
    // Physical calibration linking PWM to chassis ground speed:
    // ~200 PWM -> 224 mm/s => 5832 mm lap completes right around 29.0 s
    // ~250 PWM -> 280 mm/s => 1500 mm straight takes ~7.5 s
    const PWM_TO_MMS = 1.12;
    // Scale realistic acceleration feel slightly for chassis dynamic demo
    // (long wheelbase inertia + tire response lag)
    let chassisAccelCms2 = 0.0;
    let targetPwm = 0.0;
    let targetSteer = 0.0;

    if (this.mode === "idle" || this.finished) {
      targetPwm = 0.0;
      this.state = STATE_STABLE;
      this.yawRateDps = 0.0;
    } else if (this.mode === "task4") {
      this.runTimeMs += dtMs;
      if (this.runTimeMs > 10000.0) this.overtime = true;
      const targetDist = this.cfg.task4_target_mm;
      const accelDist = 500.0;
      const decelDist = 550.0;
      const startPwm = 120.0;
      const cruisePwm = this.cfg.task4_cruise_pwm;
      const finishPwm = 115.0;

      if (this.state === STATE_RUNNING) {
        if (this.distanceMm >= targetDist - 22.0) {
          this.state = STATE_SOFT_STOP;
          this.softStopStartMs = this.runTimeMs;
          this.softStopStartPwm = this.pwm;
        } else if (smooth) {
          if (this.distanceMm < accelDist) {
            targetPwm = startPwm + (cruisePwm - startPwm) * quintic(this.distanceMm / accelDist);
          } else if (this.distanceMm > targetDist - decelDist) {
            const u = clampRange((this.distanceMm - (targetDist - decelDist)) / (decelDist - 22.0), 0.0, 1.0);
            targetPwm = cruisePwm + (finishPwm - cruisePwm) * quintic(u);
          } else {
            targetPwm = cruisePwm;
          }
        } else {
          // Hard step profile for A/B comparison
          targetPwm = cruisePwm * 1.12;
        }
      }

      if (this.state === STATE_SOFT_STOP) {
        const stopDur = smooth ? 600.0 : 120.0;
        const u = clampRange((this.runTimeMs - this.softStopStartMs) / stopDur, 0.0, 1.0);
        targetPwm = smooth ? this.softStopStartPwm * (1.0 - u) : 0.0;
        if (u >= 1.0) {
          this.pwm = 0.0;
          this.speedMms = 0.0;
          this.state = STATE_STABLE;
          this.finished = true;
          this.finishTimeS = this.runTimeMs / 1000.0;
        }
      }
      this.trackX = this.distanceMm;
      this.trackY = 0.0;
      this.heading = 0.0;
      this.onArc = false;
      this.lineMask = 0x18;
    } else if (this.mode === "task56") {
      this.runTimeMs += dtMs;
      if (this.runTimeMs > 30000.0) this.overtime = true;
      const cruisePwm = this.cfg.task56_cruise_pwm;
      const arcPwm = this.cfg.task56_arc_pwm;
      const finishPwm = 124.0;
      const preDecelStart = LAP_LENGTH_MM - 650.0;

      const pose = trackPoseFromDistance(this.distanceMm);
      this.trackX = pose.x;
      this.trackY = pose.y;
      this.heading = pose.heading;
      this.onArc = pose.onArc;
      this.yawDeg = (pose.heading * 180.0) / Math.PI;
      targetSteer = pose.onArc ? 42.0 : 0.0;

      // 8-channel grayscale line sensors (L4 L3 L2 L1 R1 R2 R3 R4)
      if (this.distanceMm >= LAP_LENGTH_MM - 110.0 && this.distanceMm <= LAP_LENGTH_MM + 40.0) {
        this.lineMask = 0xFF; // Cross finish bar A
        this.crossLineSeen = true;
      } else if (pose.onArc) {
        this.lineMask = 0x70; // R1..R3 slight outer arc contact
      } else {
        this.lineMask = 0x18; // L1 + R1 centered
      }

      if (this.state === STATE_RUNNING) {
        if (this.distanceMm >= LAP_LENGTH_MM - 15.0) {
          this.state = STATE_SOFT_STOP;
          this.softStopStartMs = this.runTimeMs;
          this.softStopStartPwm = this.pwm;
        } else if (smooth) {
          const rampMs = 2400.0;
          const rampScale = quintic(this.runTimeMs / rampMs);
          let base = pose.onArc ? arcPwm : cruisePwm;
          if (this.distanceMm > preDecelStart) {
            const u = clampRange((this.distanceMm - preDecelStart) / (LAP_LENGTH_MM - preDecelStart), 0.0, 1.0);
            base = cruisePwm + (finishPwm - cruisePwm) * quintic(u);
          }
          targetPwm = base * rampScale;
        } else {
          targetPwm = (pose.onArc ? arcPwm : cruisePwm) * 1.1;
        }
      }

      if (this.state === STATE_SOFT_STOP) {
        const stopDur = smooth ? 1500.0 : 180.0;
        const u = clampRange((this.runTimeMs - this.softStopStartMs) / stopDur, 0.0, 1.0);
        targetPwm = this.softStopStartPwm * (1.0 - (smooth ? quintic(u) : u));
        if (u >= 1.0) {
          this.pwm = 0.0;
          this.speedMms = 0.0;
          this.state = STATE_STABLE;
          this.finished = true;
          this.finishTimeS = this.runTimeMs / 1000.0;
        }
      }
    }

    // Track motor ramp lag
    const riseTau = this.mode === "task4" ? (smooth ? 0.14 : 0.03) : smooth ? 0.25 : 0.04;
    if (!this.finished && this.mode !== "idle") {
      const alpha = Math.min(1.0, dtS / riseTau);
      this.pwm += (targetPwm - this.pwm) * alpha;
    } else {
      this.pwm = 0.0;
    }

    this.pwmRate = dtS > 1e-5 ? (this.pwm - this.prevPwm) / dtS : 0.0;
    this.prevPwm = this.pwm;

    // Physical wheel velocity response (with slight inertia scaling so T4/T5-6 visibly disturb the ball)
    const desiredSpeedMms = this.pwm * PWM_TO_MMS;
    const speedTau = smooth ? 0.10 : 0.025;
    this.speedMms += (desiredSpeedMms - this.speedMms) * Math.min(1.0, dtS / speedTau);
    const encAccelMms2 = dtS > 1e-5 ? (this.speedMms - this.prevSpeedMms) / dtS : 0.0;
    this.prevSpeedMms = this.speedMms;

    this.distanceMm += this.speedMms * dtS;
    this.wheelAngleRad += (this.speedMms * dtS) / 33.0; // ~66 mm wheel diameter
    this.steerPwm += (targetSteer - this.steerPwm) * Math.min(1.0, dtS / 0.15);
    this.yawRateDps = this.onArc ? (this.speedMms / TRACK_RADIUS_MM) * (180.0 / Math.PI) : 0.0;

    if (this.mode === "task56" && (!this.trail.length || Math.hypot(this.trackX - this.trail[this.trail.length - 1].x, this.trackY - this.trail[this.trail.length - 1].y) > 45)) {
      this.trail.push({ x: this.trackX, y: this.trackY });
      if (this.trail.length > 220) this.trail.shift();
    }

    // Physical acceleration imparted to ball (1000 mm/s² = 100 cm/s²)
    // Amplified slightly by chassis pitch coupling factor so subtle S-curve vs hard-step shows clearly on 25cm beam
    const couplingGain = this.mode === "task4" ? 1.35 : 1.15;
    chassisAccelCms2 = (encAccelMms2 / 10.0) * couplingGain;

    // Optional manual chassis acceleration impulse (testing FF response!)
    let impulseAccel = 0.0;
    if (this._impulseLeftMs > 0.0) {
      impulseAccel = this._impulseAccelCms2;
      chassisAccelCms2 += impulseAccel;
      this._impulseLeftMs = Math.max(0.0, this._impulseLeftMs - dtMs);
    }
    this.accelCms2 = chassisAccelCms2;

    // Emit 50 Hz binary UART1 inertia frame (every 20 ms)
    this.txTimerMs += dtMs;
    while (this.txTimerMs >= 20.0) {
      this.txTimerMs -= 20.0;
      const isTask456 = this.mode === "task4" || this.mode === "task56" || Math.abs(impulseAccel) > 0.1;
      const txState = Math.abs(impulseAccel) > 0.1 && this.mode === "idle" ? STATE_RUNNING : this.state;
      const taskId = this.mode === "task4" ? 4 : this.mode === "task56" ? 5 : Math.abs(impulseAccel) > 0.1 ? 4 : 0;
      const flags =
        FLAG_IMU_VALID |
        FLAG_ENCODER_VALID |
        (isTask456 ? FLAG_TASK_456 : 0) |
        (this.pwm > 2.0 ? FLAG_MOTOR_OUTPUT : 0);

      // Physical accel -> IMU mg (1 g = 980 cm/s² = 1000 mg)
      const axMg = this.cfg.imu_bias_mg + (chassisAccelCms2 / G_CMS2) * 1000.0;
      const reportedEncAccel = encAccelMms2 + impulseAccel * 10.0;
      const reportedPwmRate = this.pwmRate + impulseAccel * 5.0;

      const bytes = encodeInertiaFrame({
        sequence: this.seq,
        task: taskId,
        state: txState,
        flags,
        ax_mg: axMg,
        ay_mg: this.onArc ? (this.speedMms * this.speedMms) / (TRACK_RADIUS_MM * 9.81) * 1000.0 : 0.0,
        az_mg: 1000.0,
        roll_cdeg: 0,
        pitch_cdeg: 0,
        yaw_rate_cdps: this.yawRateDps * 100.0,
        encoder_speed_mms: this.speedMms,
        encoder_accel_mms2: reportedEncAccel,
        forward_pwm_tenths: this.pwm * 10.0,
        steer_pwm_tenths: this.steerPwm * 10.0,
        forward_pwm_rate: reportedPwmRate,
      });
      this.seq = (this.seq + 1) & 0xFF;
      this.lastFrameBytes = bytes;
      if (uartOutCallback && !this.cfg.uart_cut) {
        uartOutCallback(bytes, nowMs);
      }
    }
  }
}

// ==================== REAL-TIME ORCHESTRATOR ====================

export class DigitalTwinSim {
  constructor() {
    this.mainCfg = { ...MAIN_DEFAULTS };
    this.task3Cfg = { ...TASK3_DEFAULTS };
    this.plantCfg = { ...PLANT_DEFAULTS };
    this.chassisCfg = { ...CHASSIS_DEFAULTS };

    this.plant = new Plant(this.plantCfg);
    this.cascade = new CascadeController(this.mainCfg);
    this.flatPid = new FlatPidController(this.mainCfg);
    this.task3Ctrl = new Task3Controller(this.task3Cfg);
    this.task3Fsm = new Task3FSM(this.task3Cfg, this.task3Ctrl.plan);
    this.parser = new InertiaTelemetryParser();
    this.ff = new InertiaFeedForward(this.mainCfg);
    this.chassis = new ChassisSimulator(this.chassisCfg);

    this.mission = "hold"; // "hold" | "task3" | "task4" | "task56"
    this.modeLabel = "HOLD"; // "HOLD" | "Q6" | "TASK3" | "SAFE_LOST" | "STUCK" | "IDLE"
    this.holdTargetCm = 0.0;
    this.paused = false;
    this.speedScale = 1.0;

    this.simTimeMs = 0.0;
    this._frameAccumS = 0.0;
    this._lostMs = 0.0;
    this._occlusionLeftMs = 0.0;
    this._extAccelCms2 = 0.0;
    this._extImpulseLeftMs = 0.0;
    this._dragging = false;
    this._dragTargetX = 0.0;
    this._dragVel = 0.0;

    this.history = []; // rolling 10s buffer
    this.metrics = this._emptyMetrics();
    this._errSqSum = 0.0;
    this._errSamples = 0;

    // Seed stationary IMU bias right away so user sees converged bias on load
    for (let i = 0; i < 6; i++) {
      const fBytes = encodeInertiaFrame({ sequence: i, task: 0, state: STATE_STABLE, flags: FLAG_IMU_VALID, ax_mg: this.chassisCfg.imu_bias_mg });
      const parsed = this.parser.feed(fBytes);
      for (const fr of parsed) this.ff.noteFrame(fr, i * 20);
    }
    this.chassis.seq = 6;
    this.lastTelem = this._makeTelemetrySnapshot(0, { detected: true, x_est_cm: 0, v_est_cms: 0, confidence: 0.94, is_outlier: false }, { theta_deg: 0, target_deg: 0, omega_dps: 0, active: false, reason: "disabled" }, 0);
  }

  _emptyMetrics() {
    return {
      maxErrCm: 0.0,
      rmsErrCm: 0.0,
      ffPeakDeg: 0.0,
      thetaPeakDeg: 0.0,
      settledAtS: null,
      task3TimeS: null,
      task3ErrPosCm: 0.0,
      task3ErrNegCm: 0.0,
      lapTimeS: null,
    };
  }

  resetStats() {
    this.metrics = this._emptyMetrics();
    this._errSqSum = 0.0;
    this._errSamples = 0;
    this.history = [];
  }

  applyConfigs() {
    this.plant.config = { ...this.plantCfg };
    this.chassis.cfg = { ...this.chassisCfg };
    this.cascade.sync(this.mainCfg);
    this.flatPid.sync(this.mainCfg);
    this.task3Ctrl.sync(this.task3Cfg);
    this.ff.sync(this.mainCfg);
  }

  setMission(mission) {
    this.mission = mission;
    this.applyConfigs();
    this._lostMs = 0.0;
    this._occlusionLeftMs = 0.0;
    this.resetStats();

    if (mission === "hold") {
      this.chassis.startMode("idle");
      this.task3Fsm.reset();
      this.holdTargetCm = 0.0;
      this.modeLabel = "HOLD";
      this.plant.reset(4.5, 0.0); // Start slightly offset so first load shows crisp settling!
      this.cascade.reset(0.0);
      this.flatPid.reset(0.0);
      this.ff.resetOutput();
    } else if (mission === "task3") {
      this.chassis.startMode("idle");
      this.holdTargetCm = 0.0;
      this.plant.reset(0.0, 0.0);
      this.task3Ctrl.resetTrim();
      this.task3Ctrl.reset(0.0);
      this.task3Fsm.start();
      this.modeLabel = "TASK3";
      this.ff.resetOutput();
    } else if (mission === "task4") {
      this.task3Fsm.reset();
      this.holdTargetCm = 0.0;
      this.plant.reset(0.0, 0.0);
      this.cascade.reset(0.0);
      this.flatPid.reset(0.0);
      this.ff.resetOutput();
      this.chassis.startMode("task4");
      this.modeLabel = "HOLD";
    } else if (mission === "task56") {
      this.task3Fsm.reset();
      this.holdTargetCm = 0.0;
      this.plant.reset(0.0, 0.0);
      this.cascade.reset(0.0);
      this.flatPid.reset(0.0);
      this.ff.resetOutput();
      this.chassis.startMode("task56");
      this.modeLabel = "HOLD";
    }
  }

  startTask3() {
    this.mission = "task3";
    this.applyConfigs();
    this.chassis.startMode("idle");
    this.plant.reset(0.0, 0.0);
    // Preserve trim_hist when arm_skip=1 and we already held ball at center; otherwise clear cleanly
    if (!this.task3Cfg.arm_skip || this.task3Ctrl.trim_hist.length < TRIM_WIN) {
      this.task3Ctrl.resetTrim();
    }
    this.task3Ctrl.reset(0.0);
    this.task3Fsm.cfg = this.task3Cfg;
    this.task3Fsm.start();
    this.modeLabel = "TASK3";
    this.resetStats();
  }

  setHoldTarget(cm) {
    this.holdTargetCm = clamp(cm, this.mainCfg.x_ref_max_cm);
    if (this.mission === "task3") {
      this.mission = "hold";
      this.task3Fsm.reset();
    }
    this.modeLabel = Math.abs(this.holdTargetCm) > 0.2 ? "Q6" : "HOLD";
  }

  lockCurrentPositionQ6() {
    this.holdTargetCm = clamp(this.plant.x, this.mainCfg.x_ref_max_cm);
    this.modeLabel = "Q6";
  }

  setZeroBeam() {
    this.cascade.reset(0.0);
    this.flatPid.reset(0.0);
    this.task3Ctrl.resetTrim();
    this.task3Ctrl.reset(0.0);
    this.ff.resetOutput();
    this.plant.thetaAct = 0.0;
  }

  stopMotorIdle() {
    this.task3Fsm.reset();
    this.chassis.startMode("idle");
    this.modeLabel = "IDLE";
  }

  adoptLastCalibration() {
    const ok = adoptCalibration(this.task3Cfg, this.task3Fsm.last_report);
    if (ok) this.applyConfigs();
    return ok;
  }

  setWd40Preset(presetKey) {
    const preset = WD40_PRESETS[presetKey];
    if (!preset) return;
    this.plantCfg.wd40_preset = presetKey;
    this.plantCfg.fric = preset.fric;
    this.applyConfigs();
  }

  injectBallImpulse(dvCms) {
    this.plant.v += dvCms;
    this._extAccelCms2 = Math.sign(dvCms) * 18.0;
    this._extImpulseLeftMs = 60.0;
  }

  injectChassisImpulse(accelCms2 = 95.0, durationMs = 320) {
    this.chassis.injectImpulse(accelCms2, durationMs);
  }

  triggerOcclusion(durationMs = 700) {
    this._occlusionLeftMs = Math.max(this._occlusionLeftMs, durationMs);
  }

  startBallDrag(xCm) {
    this._dragging = true;
    this._dragTargetX = clamp(xCm, BEAM_HALF_CM);
    this._dragVel = 0.0;
    this.plant.x = this._dragTargetX;
    this.plant.v = 0.0;
  }

  moveBallDrag(xCm, dtS) {
    if (!this._dragging) return;
    const nx = clamp(xCm, BEAM_HALF_CM);
    if (dtS > 0.002) {
      this._dragVel = this._dragVel * 0.55 + ((nx - this._dragTargetX) / dtS) * 0.45;
    }
    this._dragTargetX = nx;
    this.plant.x = nx;
    this.plant.v = clamp(this._dragVel, 60.0);
  }

  endBallDrag() {
    if (!this._dragging) return;
    this._dragging = false;
    this.plant.v = clamp(this._dragVel, 45.0);
  }

  exportConfigJson(target = "main") {
    if (target === "task3") {
      const out = { _ver: 2 };
      const keys = [
        "ol_enable", "ol_theta_deg", "ol_a1_cms2", "ol_a2_cms2",
        "ol_ramp_ms", "ol_flip_ms", "ol_dwell_ms", "ol_lead_ms",
        "v_from_pos", "v_lpf", "kp_far", "kp_near", "near_band_cm",
        "v_max_cms", "v_floor_cms", "a_brake_cms2", "ki_x",
        "kv_far", "kv_near", "ka_far", "ka_near", "a_lpf",
        "omega_max_dps", "max_motor_deg", "soft_frac", "dir_invert",
      ];
      for (const k of keys) out[k] = this.task3Cfg[k];
      return JSON.stringify(out, null, 2);
    }
    const out = { _ver: 1 };
    const keys = [
      "v_from_pos", "v_lpf", "kp_far", "kp_near", "near_band_cm",
      "ki_x", "i_lim_cms", "i_zone_cm", "v_max_cms", "v_floor_cms",
      "a_brake_cms2", "kv_far", "kv_near", "ka_far", "ka_near",
      "a_lpf", "a_max_cms2", "omega_max_dps", "max_motor_deg", "soft_frac",
      "dir_invert", "relax_dps", "x_ref_max_cm", "x_guard_cm",
      "ff_enabled", "ff_k_pwm", "ff_k_encoder", "ff_k_imu",
      "ff_imu_axis", "ff_imu_invert", "ff_max_deg", "ff_attack_ms",
      "ff_release_ms", "ff_timeout_ms", "ff_omega_max_dps", "ff_bias_lpf",
    ];
    for (const k of keys) out[k] = this.mainCfg[k];
    return JSON.stringify(out, null, 2);
  }

  advance(realDtS) {
    if (this.paused) return;
    const scaledDt = Math.min(0.08, Math.max(0.0, realDtS)) * this.speedScale;
    this._frameAccumS += scaledDt;
    const stepDt = this.plant.dt;
    let safety = 0;
    while (this._frameAccumS >= stepDt && safety < 6) {
      this._stepOneControlFrame(stepDt);
      this._frameAccumS -= stepDt;
      safety++;
    }
  }

  _stepOneControlFrame(dt) {
    this.applyConfigs();
    this.simTimeMs += dt * 1000.0;

    // 1. Advance chassis + emit 50 Hz UART1 binary frames into parser -> feedforward
    this.chassis.step(dt, this.simTimeMs, (bytes, nowMs) => {
      const frames = this.parser.feed(bytes);
      for (const fr of frames) this.ff.noteFrame(fr, nowMs);
    });

    // External hand impulse decay
    let extA = 0.0;
    if (this._extImpulseLeftMs > 0.0) {
      extA = this._extAccelCms2;
      this._extImpulseLeftMs = Math.max(0.0, this._extImpulseLeftMs - dt * 1000.0);
    }

    // 2. Step physics
    const currentThetaCmd =
      this.mission === "task3"
        ? this.task3Ctrl.theta_cmd
        : this.mainCfg.controller_arch === "flat_pid"
          ? this.flatPid.theta_cmd
          : this.cascade.theta_cmd;

    if (!this._dragging) {
      this.plant.stepPhysics(currentThetaCmd, dt, this.chassis.accelCms2, extA, 20);
    } else {
      this.plant.thetaAct = currentThetaCmd;
      this.plant.aTrue = 0.0;
    }

    // 3. Vision frame + AdaptiveAlphaBetaFilter
    const forcedOcc = this._occlusionLeftMs > 0.0;
    if (forcedOcc) this._occlusionLeftMs = Math.max(0.0, this._occlusionLeftMs - dt * 1000.0);
    const det = this.plant.detect(this.simTimeMs, forcedOcc);

    let xRef = this.holdTargetCm;
    let ctrlOut = {
      err_cm: 0, v_ref_cms: 0, v_est_cms: det.v_est_cms,
      omega_dps: 0, omega_feedback_dps: 0, omega_feedforward_dps: 0,
      theta_cmd: currentThetaCmd, a_est_cms2: 0, limited: false, stuck: false,
    };
    let ffTelem = this.ff.telemetry(this.simTimeMs);

    if (this.modeLabel === "IDLE") {
      this.ff.update(this.simTimeMs, dt, false);
    } else if (!det.detected) {
      this._lostMs += dt * 1000.0;
      const allowFf = false;
      ffTelem = this.ff.update(this.simTimeMs, dt, allowFf);
      if (this._lostMs > this.mainCfg.lost_timeout_ms && this.task3Fsm.state !== Task3FSM.DONE) {
        this.modeLabel = "SAFE_LOST";
        ctrlOut = this.cascade.relax(dt);
        if (this.mission === "task3") this.task3Ctrl.theta_cmd = ctrlOut.theta_cmd;
        if (this.mainCfg.controller_arch === "flat_pid") this.flatPid.theta_cmd = ctrlOut.theta_cmd;
      }
    } else {
      this._lostMs = 0.0;
      if (this.modeLabel === "SAFE_LOST") {
        this.modeLabel = this.mission === "task3" ? "TASK3" : Math.abs(this.holdTargetCm) > 0.2 ? "Q6" : "HOLD";
      }

      if (this.mission === "task3") {
        ffTelem = this.ff.update(this.simTimeMs, dt, false);
        xRef = this.task3Fsm.step(det.x_est_cm, det.v_est_cms, this.simTimeMs);
        ctrlOut = this.task3Ctrl.update(xRef, det.x_est_cm, det.v_est_cms, dt, this.simTimeMs);
        if (this.task3Fsm.state === Task3FSM.DONE) {
          this.metrics.task3TimeS = this.task3Fsm.total_s;
          this.metrics.task3ErrPosCm = this.task3Fsm.err_pos_cm;
          this.metrics.task3ErrNegCm = this.task3Fsm.err_neg_cm;
        }
      } else {
        const allowFf = this.modeLabel === "HOLD" || this.modeLabel === "Q6";
        ffTelem = this.ff.update(this.simTimeMs, dt, allowFf);
        if (this.mainCfg.controller_arch === "flat_pid") {
          ctrlOut = this.flatPid.update(xRef, det.x_est_cm, det.v_est_cms, dt, ffTelem.theta_deg);
        } else {
          ctrlOut = this.cascade.update(xRef, det.x_est_cm, det.v_est_cms, dt, this.simTimeMs, ffTelem.omega_dps);
        }
        // Keep TASK3 trim buffer warm when holding at center
        if (Math.abs(xRef) < 0.3 && this.modeLabel === "HOLD") {
          this.task3Ctrl.observeTrim(ctrlOut.theta_cmd, ctrlOut.omega_dps);
        }
      }
      if (ctrlOut.stuck) {
        this.modeLabel = "STUCK";
      }
    }

    // 4. Metrics & rolling oscilloscope history (10s)
    const errTrue = Math.abs(this.plant.x - xRef);
    if (!this._dragging && this.modeLabel !== "IDLE") {
      if (errTrue > this.metrics.maxErrCm) this.metrics.maxErrCm = errTrue;
      this._errSqSum += errTrue * errTrue;
      this._errSamples++;
      this.metrics.rmsErrCm = Math.sqrt(this._errSqSum / this._errSamples);
    }
    if (Math.abs(ffTelem.theta_deg) > this.metrics.ffPeakDeg) this.metrics.ffPeakDeg = Math.abs(ffTelem.theta_deg);
    if (Math.abs(ctrlOut.theta_cmd) > this.metrics.thetaPeakDeg) this.metrics.thetaPeakDeg = Math.abs(ctrlOut.theta_cmd);
    if (this.chassis.finished && this.chassis.finishTimeS !== null) this.metrics.lapTimeS = this.chassis.finishTimeS;

    const snap = this._makeTelemetrySnapshot(xRef, det, ffTelem, ctrlOut.omega_dps, ctrlOut);
    this.lastTelem = snap;
    this.history.push(snap);
    const maxPts = Math.ceil(10.0 * this.plantCfg.fps);
    if (this.history.length > maxPts) this.history.splice(0, this.history.length - maxPts);
  }

  _makeTelemetrySnapshot(xRef, det, ffTelem, omegaDps, ctrlOut = {}) {
    return {
      t: this.simTimeMs / 1000.0,
      x: this.plant.x,
      x_est: det.x_est_cm ?? this.plant.lastEstX,
      x_ref: xRef,
      v: this.plant.v,
      v_est: ctrlOut.v_est_cms ?? det.v_est_cms ?? 0.0,
      v_ref: ctrlOut.v_ref_cms ?? 0.0,
      a_est: ctrlOut.a_est_cms2 ?? 0.0,
      theta: this.plant.thetaAct,
      theta_cmd: ctrlOut.theta_cmd ?? this.plant.thetaAct,
      omega: omegaDps,
      omega_fb: ctrlOut.omega_feedback_dps ?? omegaDps,
      omega_ff: ffTelem.omega_dps ?? 0.0,
      ff_theta: ffTelem.theta_deg ?? 0.0,
      ff_target: ffTelem.target_deg ?? 0.0,
      ff_active: Boolean(ffTelem.active),
      ff_reason: ffTelem.reason || "disabled",
      chassis_accel: this.chassis.accelCms2,
      chassis_speed_mms: this.chassis.speedMms,
      detected: det.detected,
      is_outlier: det.is_outlier,
      openloop: Boolean(ctrlOut.openloop),
      limited: Boolean(ctrlOut.limited),
      stuck: Boolean(ctrlOut.stuck),
    };
  }
}

// ==================== HEADLESS A/B BENCHMARKS ====================

function runTask3Headless({ olEnable = 0, calRounds = 1, fric = 2.5, noise = 0.08, fps = 20.0, motor = "hold", seed = 7 }) {
  const cfg = { ...TASK3_DEFAULTS, ol_enable: olEnable, ol_a1_cms2: 36.0, ol_a2_cms2: 36.0 };
  const plant = new Plant({ fric, noise, fps, motor, seed });
  let lastRes = null;

  for (let round = 0; round < calRounds; round++) {
    plant.reset(0.0, 0.0, seed);
    const ctrl = new Task3Controller(cfg);
    const fsm = new Task3FSM(cfg, ctrl.plan);
    fsm.start();
    const dt = plant.dt;
    let nowMs = 0.0;
    let doneAt = null;
    let peak = null;
    let trough = null;
    let settleErr = 0.0;
    let thetaPk = 0.0;
    let why = null;
    let lostMs = 0.0;
    const series = [];

    while (nowMs / 1000.0 < 12.0) {
      const det = plant.step(ctrl.theta_cmd, nowMs);
      if (!det.detected) {
        lostMs += dt * 1000.0;
        if (lostMs > 500.0 && fsm.state !== Task3FSM.DONE) {
          why = "SAFE_LOST";
          break;
        }
        nowMs += dt * 1000.0;
        continue;
      }
      lostMs = 0.0;
      let tgt = fsm.step(det.x_est_cm, det.v_est_cms, nowMs);
      if (fsm.state === Task3FSM.READY) {
        fsm.confirmStart();
        tgt = fsm.step(det.x_est_cm, det.v_est_cms, nowMs);
      }
      const res = ctrl.update(tgt, det.x_est_cm, det.v_est_cms, dt, nowMs);
      if (res.stuck) {
        why = "STUCK";
        break;
      }
      thetaPk = Math.max(thetaPk, Math.abs(ctrl.theta_cmd));
      if (fsm.t0 !== null) {
        const relT = (nowMs - fsm.t0) / 1000.0;
        if (relT <= 5.5) series.push({ t: relT, x: plant.x, theta: ctrl.theta_cmd });
        if (peak === null || plant.x > peak) peak = plant.x;
        if (fsm.state === Task3FSM.GO_NEG || fsm.state === Task3FSM.SETTLE || fsm.state === Task3FSM.DONE) {
          if (trough === null || plant.x < trough) trough = plant.x;
        }
        if (fsm.state === Task3FSM.SETTLE || fsm.state === Task3FSM.DONE) {
          settleErr = Math.max(settleErr, Math.abs(plant.x - TASK_NEG_CM));
        }
      }
      if (fsm.state === Task3FSM.DONE) {
        if (doneAt === null) doneAt = nowMs;
        if ((nowMs - doneAt) / 1000.0 >= 0.8) break;
      }
      nowMs += dt * 1000.0;
    }

    if (why === null && fsm.total_s === null) why = "TIMEOUT";
    if (round < calRounds - 1 && fsm.last_report) {
      adoptCalibration(cfg, fsm.last_report);
    }
    lastRes = {
      ok: why === null,
      why,
      t: fsm.total_s ?? 0,
      ep: peak === null ? 0 : Math.abs(peak - TASK_POS_CM),
      en: Math.max(trough === null ? 0 : Math.abs(trough - TASK_NEG_CM), settleErr),
      thetaPk,
      a1: cfg.ol_a1_cms2,
      a2: cfg.ol_a2_cms2,
      series,
    };
  }
  return lastRes;
}

function runT4FeedforwardHeadless({ ffEnabled = 0, smoothScurve = 1, kPwm = 0.001, kEnc = 0.001, kImu = 0.005, ffMax = 4.0 }) {
  const mainCfg = {
    ...MAIN_DEFAULTS,
    ff_enabled: ffEnabled,
    ff_k_pwm: kPwm,
    ff_k_encoder: kEnc,
    ff_k_imu: kImu,
    ff_max_deg: ffMax,
  };
  const plant = new Plant({ fric: 1.0, noise: 0.02, fps: 25.0, motor: "slew", seed: 11 });
  const cascade = new CascadeController(mainCfg);
  const parser = new InertiaTelemetryParser();
  const ff = new InertiaFeedForward(mainCfg);
  const chassis = new ChassisSimulator({ smooth_scurve: smoothScurve, uart_cut: 0, imu_bias_mg: 18.0 });

  // Warm IMU bias
  for (let i = 0; i < 6; i++) {
    const frs = parser.feed(encodeInertiaFrame({ sequence: i, task: 0, state: STATE_STABLE, flags: FLAG_IMU_VALID, ax_mg: 18.0 }));
    for (const fr of frs) ff.noteFrame(fr, i * 20);
  }
  chassis.startMode("task4");
  chassis.seq = 6;
  const dt = plant.dt;
  let nowMs = 0.0;
  let maxErr = 0.0;
  let ffPeak = 0.0;
  const series = [];

  while (nowMs / 1000.0 < 8.5) {
    chassis.step(dt, nowMs, (bytes, ms) => {
      const frs = parser.feed(bytes);
      for (const fr of frs) ff.noteFrame(fr, ms);
    });
    plant.stepPhysics(cascade.theta_cmd, dt, chassis.accelCms2, 0.0, 20);
    const det = plant.detect(nowMs, false);
    const ffT = ff.update(nowMs, dt, true);
    cascade.update(0.0, det.x_est_cm, det.v_est_cms, dt, nowMs, ffT.omega_dps);
    maxErr = Math.max(maxErr, Math.abs(plant.x));
    ffPeak = Math.max(ffPeak, Math.abs(ffT.theta_deg));
    series.push({ t: nowMs / 1000.0, x: plant.x, ff: ffT.theta_deg, a_car: chassis.accelCms2 });
    if (chassis.finished && nowMs / 1000.0 > (chassis.finishTimeS || 0) + 1.2) break;
    nowMs += dt * 1000.0;
  }
  return { maxErr, ffPeak, finishS: chassis.finishTimeS || nowMs / 1000.0, series };
}

function runWd40Headless(fric) {
  const mainCfg = { ...MAIN_DEFAULTS };
  const plant = new Plant({ fric, noise: 0.04, fps: 25.0, motor: "slew", zero_off: 1.2, seed: 5 });
  const cascade = new CascadeController(mainCfg);
  plant.reset(5.5, 0.0, 5);
  const dt = plant.dt;
  let nowMs = 0.0;
  let settleS = 6.0;
  let inBandSince = null;
  const series = [];

  while (nowMs / 1000.0 < 6.0) {
    plant.stepPhysics(cascade.theta_cmd, dt, 0.0, 0.0, 20);
    const det = plant.detect(nowMs, false);
    cascade.update(0.0, det.x_est_cm, det.v_est_cms, dt, nowMs, 0.0);
    if (Math.abs(plant.x) < 0.35 && Math.abs(plant.v) < 1.0) {
      if (inBandSince === null) inBandSince = nowMs;
      else if (nowMs - inBandSince >= 350.0 && settleS === 6.0) settleS = (inBandSince) / 1000.0;
    } else {
      inBandSince = null;
    }
    series.push({ t: nowMs / 1000.0, x: plant.x, theta: cascade.theta_cmd });
    nowMs += dt * 1000.0;
  }
  const steadyErr = Math.abs(plant.x);
  return { settleS, steadyErr, series };
}

function runVelObserverHeadless(vFromPos) {
  const mainCfg = { ...MAIN_DEFAULTS, v_from_pos: vFromPos };
  const plant = new Plant({ fric: 1.0, noise: 0.05, fps: 25.0, motor: "hold", seed: 9 });
  const cascade = new CascadeController(mainCfg);
  plant.reset(6.0, 0.0, 9);
  const dt = plant.dt;
  let nowMs = 0.0;
  let overshoot = 0.0;
  let rmsSum = 0.0;
  let count = 0;
  const series = [];

  while (nowMs / 1000.0 < 5.0) {
    plant.stepPhysics(cascade.theta_cmd, dt, 0.0, 0.0, 20);
    const det = plant.detect(nowMs, false);
    cascade.update(0.0, det.x_est_cm, det.v_est_cms, dt, nowMs, 0.0);
    if (plant.x < 0.0) overshoot = Math.max(overshoot, Math.abs(plant.x));
    rmsSum += plant.x * plant.x;
    count++;
    series.push({ t: nowMs / 1000.0, x: plant.x, v_est: cascade.speed.v_est });
    nowMs += dt * 1000.0;
  }
  return { overshoot, rmsErr: Math.sqrt(rmsSum / Math.max(1, count)), series };
}

export const BenchmarkRunner = {
  runAll() {
    const t0 = performance.now ? performance.now() : Date.now();
    const task3Compare = {
      closedLoop: runTask3Headless({ olEnable: 0, calRounds: 1 }),
      openLoopRaw: runTask3Headless({ olEnable: 1, calRounds: 1 }),
      openLoopCal3: runTask3Headless({ olEnable: 1, calRounds: 3 }),
    };
    const ffCompare = {
      hardNoFf: runT4FeedforwardHeadless({ ffEnabled: 0, smoothScurve: 0 }),
      scurveNoFf: runT4FeedforwardHeadless({ ffEnabled: 0, smoothScurve: 1 }),
      scurveWithFf: runT4FeedforwardHeadless({ ffEnabled: 1, smoothScurve: 1, kPwm: 0.0025, kEnc: 0.0025, kImu: 0.015, ffMax: 6.0 }),
    };
    const wd40Compare = {
      rusty: runWd40Headless(4.2),
      wd40: runWd40Headless(0.6),
    };
    const velObserverCompare = {
      diffFast: runVelObserverHeadless(1),
      alphaBetaLag: runVelObserverHeadless(0),
    };
    const elapsedMs = (performance.now ? performance.now() : Date.now()) - t0;
    return { task3Compare, ffCompare, wd40Compare, velObserverCompare, elapsedMs };
  },
  runTask3Headless,
  runT4FeedforwardHeadless,
  runWd40Headless,
  runVelObserverHeadless,
};
