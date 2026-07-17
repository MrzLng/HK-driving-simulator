/**
 * VehiclePhysics.ts
 * ---------------------------------------------------------------------------
 * A self-contained, engine-agnostic vehicle model: a kinematic "bicycle
 * model" (the standard arcade-driving-game approximation -- two axles
 * collapsed to a single steered front wheel and a single rear wheel) with
 * simple longitudinal accel/brake/drag, plus a lightweight vertical
 * spring so the car settles onto the ground smoothly instead of snapping.
 *
 * WHY ARCADE MODEL OVER A FULL RAYCAST-SUSPENSION RIGID BODY (e.g.
 * cannon-es's RaycastVehicle):
 *   A raycast vehicle needs a *collision* representation of the road
 *   surface to cast rays against every physics tick. Our only source of
 *   truth for the real road surface is the streaming, asynchronously-
 *   loading 3D Tileset -- which may simply not have any geometry loaded
 *   yet under the car (see "Edge case: async tile loading" below). A
 *   raycast vehicle with nothing to hit falls straight through the earth.
 *   The kinematic model sidesteps this: it only ever needs a *height*
 *   at (x, y), not a full collidable mesh, and a height field degrades
 *   gracefully (falls back to an estimate) instead of catastrophically
 *   (falls to -infinity). If you later want real suspension physics
 *   against actual building/curb geometry, swap `stepVehicle`'s vertical
 *   handling for a cannon-es RaycastVehicle driven by a decimated
 *   collision mesh -- see scripts/preprocess-collision-mesh.js for how to
 *   build that mesh offline from the same official data.
 *
 * All positions/velocities here are in the LOCAL ENU frame from
 * GeospatialUtils.ts -- this file has no idea Cesium or the globe exist.
 */

/**
 * Plain, dependency-free pose type. This file must not import Cesium --
 * that's the whole point of keeping physics engine-agnostic. App.ts is
 * responsible for converting Pose <-> GeospatialUtils.LocalPose (a Pose's
 * shape is a structural subset of LocalPose, so the conversion is just
 * re-wrapping `position` in a real Cesium.Cartesian3).
 */
export interface Pose {
  position: { x: number; y: number; z: number };
  heading: number;
  pitch: number;
  roll: number;
}

// ---------------------------------------------------------------------------
// Tunables
// ---------------------------------------------------------------------------

export interface VehicleTuning {
  wheelbaseM: number; // distance between front & rear axle
  maxSteerRad: number; // max steering angle at the front wheel
  steerRateRadPerSec: number; // how fast the steer angle can change (stick feel)
  maxSpeedMPerSec: number; // forward top speed
  maxReverseSpeedMPerSec: number;
  accelMPerSec2: number; // throttle acceleration
  brakeMPerSec2: number; // brake deceleration
  dragCoeff: number; // quadratic air/rolling drag: a = -dragCoeff * v * |v|
  engineBrakeMPerSec2: number; // deceleration applied with no input (coasting)
  suspensionStiffness: number; // spring constant, 1/s^2-ish (critically damped)
  suspensionDamping: number; // damping ratio, ~1.0 = critically damped
}

export const DEFAULT_TUNING: VehicleTuning = {
  wheelbaseM: 2.6,
  maxSteerRad: (35 * Math.PI) / 180,
  steerRateRadPerSec: (180 * Math.PI) / 180,
  maxSpeedMPerSec: 40, // ~144 km/h
  maxReverseSpeedMPerSec: 8,
  accelMPerSec2: 6.5,
  brakeMPerSec2: 10,
  dragCoeff: 0.02,
  engineBrakeMPerSec2: 1.2,
  suspensionStiffness: 90,
  suspensionDamping: 0.9,
};

/** Raw per-frame input state, sampled straight from keyboard flags. */
export interface VehicleInput {
  throttle: boolean; // W / ArrowUp
  brake: boolean; // S / ArrowDown (brake if moving forward, reverse if stopped)
  steerLeft: boolean; // A / ArrowLeft
  steerRight: boolean; // D / ArrowRight
}

/** Full simulation state carried frame-to-frame. */
export interface VehicleState {
  pose: Pose; // position.z is world "up" height (see stepVehicle for datum notes)
  speedMPerSec: number; // signed, +forward / -reverse, along heading
  steerAngleRad: number;
  verticalVelocityMPerSec: number; // for the suspension spring
  groundHeightAtCarM: number; // last known ground height under the car (world "up" datum)
}

export function createInitialState(startHeading = 0): VehicleState {
  return {
    pose: { position: { x: 0, y: 0, z: 0.4 }, heading: startHeading, pitch: 0, roll: 0 },
    speedMPerSec: 0,
    steerAngleRad: 0,
    verticalVelocityMPerSec: 0,
    groundHeightAtCarM: 0,
  };
}

// ---------------------------------------------------------------------------
// Fixed-timestep step function
// ---------------------------------------------------------------------------

const RIDE_HEIGHT_M = 0.4; // resting clearance between chassis origin and ground

/**
 * Advance the simulation by exactly `dt` seconds (call this from a fixed-
 * timestep accumulator loop in App.ts -- NEVER with a variable dt, or the
 * integration becomes frame-rate dependent and steering/speed will feel
 * different at 30fps vs 144fps).
 *
 * `groundHeightM` is the current best-known ground height (world "up",
 * i.e. height above ellipsoid or above the local frame's datum -- pick
 * one and be consistent) at the car's (x, y); App.ts is responsible for
 * sourcing this from GeospatialUtils' sampler + fallback field.
 */
export function stepVehicle(
  state: VehicleState,
  input: VehicleInput,
  groundHeightM: number,
  dt: number,
  tuning: VehicleTuning = DEFAULT_TUNING
): VehicleState {
  // --- Steering: move steerAngle toward the commanded extreme at a fixed rate.
  const steerTarget = input.steerLeft === input.steerRight
    ? 0
    : input.steerLeft
    ? tuning.maxSteerRad
    : -tuning.maxSteerRad;

  const steerDelta = clamp(
    steerTarget - state.steerAngleRad,
    -tuning.steerRateRadPerSec * dt,
    tuning.steerRateRadPerSec * dt
  );
  const steerAngleRad = state.steerAngleRad + steerDelta;

  // --- Longitudinal: throttle/brake/coast, with quadratic drag.
  let accel = 0;
  const movingForward = state.speedMPerSec > 0.05;

  if (input.throttle && !input.brake) {
    accel += tuning.accelMPerSec2;
  } else if (input.brake && !input.throttle) {
    if (movingForward) {
      accel -= tuning.brakeMPerSec2; // braking to a stop
    } else {
      accel -= tuning.accelMPerSec2 * 0.6; // reverse gear (slower accel than forward)
    }
  } else if (!input.throttle && !input.brake) {
    // Coasting: engine braking pulls speed toward zero.
    accel -= Math.sign(state.speedMPerSec) * tuning.engineBrakeMPerSec2;
  }

  const drag = -tuning.dragCoeff * state.speedMPerSec * Math.abs(state.speedMPerSec);
  let speedMPerSec = state.speedMPerSec + (accel + drag) * dt;

  // Don't let engine-braking/drag overshoot through zero and oscillate.
  if (!input.throttle && !input.brake && Math.sign(speedMPerSec) !== Math.sign(state.speedMPerSec)) {
    speedMPerSec = 0;
  }
  speedMPerSec = clamp(speedMPerSec, -tuning.maxReverseSpeedMPerSec, tuning.maxSpeedMPerSec);

  // --- Kinematic bicycle model: yaw rate from speed + steer angle.
  // (Standard result: yawRate = v / L * tan(steerAngle), measuring steer
  // at an equivalent single front wheel a wheelbase L ahead of the rear axle.)
  const yawRate = (speedMPerSec / tuning.wheelbaseM) * Math.tan(steerAngleRad);
  const heading = normalizeAngle(state.pose.heading + yawRate * dt);

  // Integrate position along the (now-updated) heading -- using the
  // average of old/new heading (a cheap "midpoint" step) keeps tight
  // low-speed turns from visibly cutting corners at low frame rates.
  const midHeading = normalizeAngle(state.pose.heading + yawRate * dt * 0.5);
  const dx = speedMPerSec * Math.cos(midHeading) * dt;
  const dy = speedMPerSec * Math.sin(midHeading) * dt;

  const x = state.pose.position.x + dx;
  const y = state.pose.position.y + dy;

  // --- Vertical: critically-damped spring pulling chassis toward ride height.
  const targetZ = groundHeightM + RIDE_HEIGHT_M;
  const currentZ = groundHeightM + (state.pose.position.z - state.groundHeightAtCarM);
  // ^ re-express current world-height relative to the *new* ground sample,
  //   so a curb step-up/down is felt as a spring compression, not a teleport.
  const zError = targetZ - currentZ;
  const springAccel = zError * tuning.suspensionStiffness;
  const dampingAccel = -state.verticalVelocityMPerSec * 2 * Math.sqrt(tuning.suspensionStiffness) * tuning.suspensionDamping;
  const verticalVelocityMPerSec = state.verticalVelocityMPerSec + (springAccel + dampingAccel) * dt;
  const z = currentZ + verticalVelocityMPerSec * dt;

  return {
    pose: {
      position: { x, y, z },
      heading,
      pitch: state.pose.pitch, // (left as a hook: derive from suspension compression per-wheel for visual pitch/roll on bumps/braking)
      roll: state.pose.roll,
    },
    speedMPerSec,
    steerAngleRad,
    verticalVelocityMPerSec,
    groundHeightAtCarM: groundHeightM,
  };
}

// ---------------------------------------------------------------------------
// Fallback ground-height field (the "catch the car" system)
// ---------------------------------------------------------------------------

/**
 * Tracks the best available ground height at every (x, y) the car has
 * visited, so that if the authoritative tile-based sample momentarily
 * returns nothing (see GeospatialUtils.sampleRenderedGroundHeight), we
 * reuse the last good value instead of free-falling. Cheap grid hash --
 * fine for a single vehicle over a session-length drive.
 */
export class FallbackHeightField {
  private cellSizeM: number;
  private cells = new Map<string, number>();
  private lastKnownHeightM: number;

  constructor(initialHeightM: number, cellSizeM = 4) {
    this.lastKnownHeightM = initialHeightM;
    this.cellSizeM = cellSizeM;
  }

  private key(x: number, y: number): string {
    const cx = Math.round(x / this.cellSizeM);
    const cy = Math.round(y / this.cellSizeM);
    return `${cx}:${cy}`;
  }

  /** Record a trusted (tile-derived) height sample at (x, y). */
  record(x: number, y: number, heightM: number): void {
    this.cells.set(this.key(x, y), heightM);
    this.lastKnownHeightM = heightM;
  }

  /**
   * Resolve the height to actually drive on at (x, y): prefer an exact
   * cell hit, then fall back to the last known height anywhere (better
   * than a hard-coded constant once the car has moved at all), then a
   * caller-supplied hard floor for the very first frames before any
   * real sample has ever landed.
   */
  resolve(x: number, y: number, hardFloorM: number): number {
    const hit = this.cells.get(this.key(x, y));
    if (hit !== undefined) return hit;
    if (this.cells.size > 0) return this.lastKnownHeightM;
    return hardFloorM;
  }
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

function clamp(v: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, v));
}

function normalizeAngle(a: number): number {
  const twoPi = Math.PI * 2;
  let r = a % twoPi;
  if (r > Math.PI) r -= twoPi;
  if (r < -Math.PI) r += twoPi;
  return r;
}
