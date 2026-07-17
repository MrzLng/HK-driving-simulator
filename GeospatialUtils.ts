/**
 * GeospatialUtils.ts
 * ---------------------------------------------------------------------------
 * Converts between the vehicle's local, flat "tangent plane" physics space
 * (East-North-Up / ENU, plain meters, plain trig) and Cesium's global
 * Earth-Centered-Earth-Fixed (ECEF) Cartesian3 space.
 *
 * WHY THIS FILE EXISTS
 * Rigid-body / arcade vehicle physics assumes a flat, non-rotating world:
 * "drive 3m forward" means "add 3 * heading_vector to position". That is
 * only true in a *local* tangent plane. On the globe, "forward" rotates
 * as you move (the ground curves away under you), so we:
 *
 *   1. Pick an ENU frame anchored at some reference point near the car
 *      (an "origin"). Cesium.Transforms.eastNorthUpToFixedFrame(origin)
 *      gives us a 4x4 matrix that maps local (x=East, y=North, z=Up)
 *      meters -> ECEF Cartesian3.
 *   2. Run ALL vehicle physics in that local frame (cheap, flat, no trig
 *      surprises, no giant coordinate numbers).
 *   3. Convert to ECEF only when we need to feed Cesium (rendering,
 *      camera, tile queries).
 *   4. Periodically "rebase" the frame's origin to stay near the car,
 *      because the flat-plane approximation silently degrades with
 *      distance from the origin (curvature error grows ~ d^2 / (2R),
 *      R ~ 6,371,000m -> ~8mm of error at 10km, ~78cm at 100km -- fine
 *      for a while, but you don't want it compounding over a long drive
 *      session, and re-anchoring keeps all the physics numbers small,
 *      which matters for float precision, see the note at the bottom).
 *
 * None of this "accumulates" error frame-to-frame -- we always compute
 * position fresh from (origin, localOffset), we never integrate matrix
 * multiplications on top of each other. Rebasing exists to bound the
 * *local offset* magnitude and the curvature approximation error, not to
 * fix drift.
 */

import * as Cesium from "cesium";

// ---------------------------------------------------------------------------
// Types
// ---------------------------------------------------------------------------

/** A local tangent-plane frame anchored at some point on the globe. */
export interface LocalFrame {
  /** The anchor point, in ECEF. */
  originEcef: Cesium.Cartesian3;
  /** The anchor point, in lon/lat/height (radians, radians, meters). */
  originCarto: Cesium.Cartographic;
  /** Local (ENU) -> ECEF. */
  localToFixed: Cesium.Matrix4;
  /** ECEF -> local (ENU). Inverse of the above. */
  fixedToLocal: Cesium.Matrix4;
}

/** Vehicle pose expressed purely in the local ENU frame. */
export interface LocalPose {
  /** x = East (m), y = North (m), z = Up (m), all relative to frame origin. */
  position: Cesium.Cartesian3;
  /** Yaw, radians, 0 = facing East, positive = counter-clockwise (toward North). */
  heading: number;
  pitch: number;
  roll: number;
}

// ---------------------------------------------------------------------------
// Frame construction / rebasing
// ---------------------------------------------------------------------------

/**
 * Build a new local tangent-plane frame anchored at (lon, lat, height).
 * Longitude/latitude in DEGREES (matches Cesium.Cartesian3.fromDegrees).
 */
export function createLocalFrame(
  longitudeDeg: number,
  latitudeDeg: number,
  heightM = 0
): LocalFrame {
  const originEcef = Cesium.Cartesian3.fromDegrees(longitudeDeg, latitudeDeg, heightM);
  const localToFixed = Cesium.Transforms.eastNorthUpToFixedFrame(originEcef, Cesium.Ellipsoid.WGS84);
  const fixedToLocal = Cesium.Matrix4.inverseTransformation(localToFixed, new Cesium.Matrix4());

  return {
    originEcef,
    originCarto: Cesium.Cartographic.fromDegrees(longitudeDeg, latitudeDeg, heightM),
    localToFixed,
    fixedToLocal,
  };
}

/**
 * Re-anchor the frame so its origin sits directly under `pose`, and
 * translate `pose` so it now reads (0, 0, up) in the new frame.
 * Call this from the game loop whenever the car strays too far from the
 * current origin (see REBASE_DISTANCE_M in VehiclePhysics.ts / App.ts).
 *
 * Mutates nothing; returns the new frame + the re-expressed pose.
 */
export function rebaseFrame(
  frame: LocalFrame,
  pose: LocalPose
): { frame: LocalFrame; pose: LocalPose } {
  const worldPos = localToWorldPosition(frame, pose.position);
  const worldCarto = Cesium.Cartographic.fromCartesian(worldPos, Cesium.Ellipsoid.WGS84);

  const newFrame = createLocalFrame(
    Cesium.Math.toDegrees(worldCarto.longitude),
    Cesium.Math.toDegrees(worldCarto.latitude),
    // Anchor the new frame's *ground* origin at the car's current altitude
    // above the ellipsoid minus its local "up" offset, so the car's z in
    // the new frame equals its height-above-ground in the old one.
    worldCarto.height - pose.position.z
  );

  const newPose: LocalPose = {
    position: new Cesium.Cartesian3(0, 0, pose.position.z),
    heading: pose.heading,
    pitch: pose.pitch,
    roll: pose.roll,
  };

  return { frame: newFrame, pose: newPose };
}

/** Straight-line distance (m) from the frame origin to a local position. */
export function distanceFromOrigin(localPosition: Cesium.Cartesian3): number {
  return Cesium.Cartesian3.magnitude(
    new Cesium.Cartesian3(localPosition.x, localPosition.y, 0)
  );
}

// ---------------------------------------------------------------------------
// Position / orientation conversion
// ---------------------------------------------------------------------------

const scratchCartesian3 = new Cesium.Cartesian3();

/** Local ENU meters -> ECEF Cartesian3. */
export function localToWorldPosition(
  frame: LocalFrame,
  localPosition: Cesium.Cartesian3,
  result: Cesium.Cartesian3 = new Cesium.Cartesian3()
): Cesium.Cartesian3 {
  return Cesium.Matrix4.multiplyByPoint(frame.localToFixed, localPosition, result);
}

/** ECEF Cartesian3 -> local ENU meters (relative to `frame`'s origin). */
export function worldToLocalPosition(
  frame: LocalFrame,
  worldPosition: Cesium.Cartesian3,
  result: Cesium.Cartesian3 = new Cesium.Cartesian3()
): Cesium.Cartesian3 {
  return Cesium.Matrix4.multiplyByPoint(frame.fixedToLocal, worldPosition, result);
}

/**
 * Build the world-space (ECEF) orientation quaternion for a vehicle at a
 * given local pose. We deliberately recompute the ENU basis at the car's
 * *exact* world position (via headingPitchRollQuaternion) rather than
 * reusing `frame.localToFixed`'s rotation, because the frame's basis is
 * only exactly "flat" at its own origin -- a few hundred meters away its
 * East/North/Up vectors have drifted slightly from the true local ENU at
 * that point (the globe curves). This keeps rendering orientation exact
 * regardless of how stale the frame is, independent of the rebase cadence.
 */
export function computeWorldOrientation(
  frame: LocalFrame,
  pose: LocalPose
): Cesium.Quaternion {
  const worldPosition = localToWorldPosition(frame, pose.position, scratchCartesian3);
  const hpr = new Cesium.HeadingPitchRoll(pose.heading, pose.pitch, pose.roll);
  return Cesium.Transforms.headingPitchRollQuaternion(worldPosition, hpr);
}

/** Convenience: full model matrix (position + orientation) for the car mesh. */
export function computeModelMatrix(
  frame: LocalFrame,
  pose: LocalPose,
  result: Cesium.Matrix4 = new Cesium.Matrix4()
): Cesium.Matrix4 {
  const worldPosition = localToWorldPosition(frame, pose.position);
  const orientation = computeWorldOrientation(frame, pose);
  return Cesium.Matrix4.fromRotationTranslation(
    Cesium.Matrix3.fromQuaternion(orientation, new Cesium.Matrix3()),
    worldPosition,
    result
  );
}

// ---------------------------------------------------------------------------
// Ground height sampling (feeds the fallback/collision system)
// ---------------------------------------------------------------------------

export type GroundSampleSource = "rendered-tiles" | "fallback";

export interface GroundSample {
  heightM: number;
  source: GroundSampleSource;
}

/**
 * Fast, synchronous ground height query at a local (x, y) position.
 * Uses Cesium.Scene#sampleHeight, which reads back the *already rendered*
 * depth buffer -- cheap (no network round-trip) but only correct where a
 * 3D Tile has actually loaded and drawn a pixel there. Returns null if
 * nothing has been rendered at that spot yet (tile not loaded, off
 * screen, still streaming, etc.) -- callers must supply a fallback.
 */
export function sampleRenderedGroundHeight(
  scene: Cesium.Scene,
  frame: LocalFrame,
  localX: number,
  localY: number
): number | null {
  const worldPos = localToWorldPosition(
    frame,
    new Cesium.Cartesian3(localX, localY, 0)
  );
  const carto = Cesium.Cartographic.fromCartesian(worldPos, Cesium.Ellipsoid.WGS84);
  if (!carto) return null;

  try {
    if (!scene.sampleHeightSupported) return null;
    const height = scene.sampleHeight(carto);
    return typeof height === "number" && isFinite(height) ? height : null;
  } catch {
    // sampleHeight throws if called outside a render (e.g. before the
    // first frame) or if the depth extension isn't available -- treat
    // as "no data" rather than crashing the physics loop.
    return null;
  }
}

/**
 * Slower, asynchronous, tile-accurate ground height query. Use this to
 * *correct* the fallback height once real tile data streams in for a
 * spot the car already drove over (see FallbackHeightField in
 * VehiclePhysics.ts) -- never call this every physics tick, it's not
 * built for per-frame use.
 */
export async function sampleAuthoritativeGroundHeight(
  scene: Cesium.Scene,
  frame: LocalFrame,
  localX: number,
  localY: number
): Promise<number | null> {
  const worldPos = localToWorldPosition(
    frame,
    new Cesium.Cartesian3(localX, localY, 0)
  );
  const carto = Cesium.Cartographic.fromCartesian(worldPos, Cesium.Ellipsoid.WGS84);
  if (!carto) return null;

  const results = await Cesium.sampleHeightMostDetailed(scene, [carto]);
  const h = results?.[0]?.height;
  return typeof h === "number" && isFinite(h) ? h : null;
}

/*
 * -----------------------------------------------------------------------
 * A NOTE ON FLOATING-POINT PRECISION (why this file's approach matters)
 * -----------------------------------------------------------------------
 * ECEF coordinates near Hong Kong are numbers like:
 *   x ≈ -2,414,266.0,  y ≈ 5,386,065.0,  z ≈ 2,405,712.0   (meters)
 *
 * A float32 (GPU-native) has ~7 significant decimal digits. A number
 * around 5,000,000 only has ~0.5m of representable precision left in
 * float32 -- nowhere near enough for a car's suspension travel or wheel
 * contact, which needs sub-centimeter precision. This is the classic
 * "jittering vertices" bug in any globe renderer.
 *
 * Two independent facts prevent this from biting us:
 *
 *  1. All the *math* in this file (Matrix4, Cartesian3, Cartographic)
 *     runs in JavaScript's native `number` type, which is a float64
 *     (double) with ~15-17 significant digits -- plenty for ECEF-scale
 *     numbers. As long as we keep computing positions on the CPU in
 *     double precision and only hand Cesium a finished Matrix4/Cartesian3
 *     each frame, we never lose precision *before* it reaches the GPU.
 *
 *  2. Cesium's own renderer never uploads raw ECEF floats to the GPU as
 *     float32. Internally it uses "Relative-To-Center" (RTC) rendering:
 *     every primitive (including 3D Tiles and Cesium.Model) is rendered
 *     relative to a per-primitive or per-frame reference center, with
 *     the large part of the coordinate encoded/subtracted on the CPU
 *     (see Cesium's EncodedCartesian3 / RTC_CENTER glTF extension) so the
 *     GPU only ever deals with small, high-precision offsets. This is
 *     handled for you automatically as long as you go through Cesium's
 *     normal APIs (Cesium3DTileset, Cesium.Model, Entity, Primitive) --
 *     it's what you'd lose if you tried to hand-roll a raw WebGL mesh
 *     with ECEF vertex positions baked in directly.
 *
 * Net effect: keep the car's *own* modelMatrix computed fresh each frame
 * from (frame, localPose) via computeModelMatrix() above -- never bake a
 * world-space position into the mesh's vertices, never accumulate a
 * transform by multiplying it onto itself frame after frame -- and both
 * the physics and the rendering stay jitter-free indefinitely, near the
 * frame origin or 50km away.
 */
