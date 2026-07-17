/**
 * App.ts
 * ---------------------------------------------------------------------------
 * Wires everything together:
 *   - A performance-tuned Cesium.Viewer (no game-irrelevant chrome).
 *   - The HK Lands Department 3D Visualisation Map, streamed as Cesium 3D
 *     Tiles via the CSDI Portal endpoint.
 *   - Keyboard input -> VehiclePhysics, run on a FIXED timestep accumulator
 *     that is decoupled from Cesium's own (variable, vsync-driven) render
 *     loop, so vehicle handling feels identical at 30fps, 60fps or 144fps.
 *   - A third-person chase camera that lerps smoothly in local ENU space.
 *   - The "car falls through the earth before tiles load" problem, solved
 *     by FallbackHeightField + an invisible catch-plane for the first
 *     frames before *any* sample has ever landed.
 */

import * as Cesium from "cesium";
import {
  createLocalFrame,
  rebaseFrame,
  distanceFromOrigin,
  localToWorldPosition,
  computeModelMatrix,
  sampleRenderedGroundHeight,
  sampleAuthoritativeGroundHeight,
  type LocalFrame,
  type LocalPose,
} from "./GeospatialUtils";
import {
  createInitialState,
  stepVehicle,
  FallbackHeightField,
  DEFAULT_TUNING,
  type VehicleState,
  type VehicleInput,
  type Pose,
} from "./VehiclePhysics";

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/** CSDI Portal streaming endpoint for the 3D Visualisation Map (Cesium 3D Tiles). */
const CSDI_3D_TILES_ASSET_URL =
  "https://api.portal.csdi.gov.hk/geodata-gov/rest/services/CS/3D_Visualisation/tileset.json"; // <- replace with the exact endpoint/asset id issued to you on registration; kept as a named constant so it's a one-line change.

/** A starting point in Hong Kong (e.g. near Central) -- swap for your scene's spawn. */
const SPAWN_LONGITUDE_DEG = 114.1577;
const SPAWN_LATITUDE_DEG = 22.2793;
const SPAWN_HEIGHT_M = 20; // rough guess, above sea level; corrected once real ground data streams in

/** Re-anchor the local physics frame once the car strays this far from its origin. */
const REBASE_DISTANCE_M = 1500;

/** Fixed physics tick -- decoupled from display refresh rate. */
const PHYSICS_HZ = 120;
const PHYSICS_DT = 1 / PHYSICS_HZ;
const MAX_STEPS_PER_FRAME = 8; // safety valve: if a tab was backgrounded, don't try to replay minutes of physics at once

// ---------------------------------------------------------------------------
// Viewer setup
// ---------------------------------------------------------------------------

function createViewer(containerId: string): Cesium.Viewer {
  const viewer = new Cesium.Viewer(containerId, {
    // Strip everything a driving game doesn't need -- each of these is a
    // measurable amount of DOM + per-frame work when left on.
    animation: false,
    timeline: false,
    geocoder: false,
    homeButton: false,
    sceneModePicker: false,
    baseLayerPicker: false,
    navigationHelpButton: false,
    fullscreenButton: false,
    infoBox: false,
    selectionIndicator: false,
    shouldAnimate: false, // we drive the simulation clock ourselves
    baseLayer: false, // no default imagery layer -- the 3D Tiles are the world
    contextOptions: { webgl: { alpha: false, antialias: true } },
  });

  // We don't need Cesium's simulation-time clock ticking a calendar/animation;
  // it stays fixed. Rendering itself still runs continuously via Cesium's
  // internal requestAnimationFrame loop (requestRenderMode is left at its
  // default of "false" == continuous rendering), independent of our own
  // physics rAF loop below.
  viewer.clock.shouldAnimate = false;

  viewer.scene.globe.show = false; // the 3D Tiles supply the terrain/buildings; the WGS84 ellipsoid globe underneath would just z-fight with it
  viewer.scene.skyAtmosphere.show = true;
  viewer.scene.fog.enabled = true;

  // sampleHeight() (used for ground collision) needs the depth buffer.
  if (!viewer.scene.pickPositionSupported) {
    console.warn("[App] Depth-buffer picking not supported on this device; ground sampling will always use the fallback field.");
  }

  return viewer;
}

async function loadCityTileset(viewer: Cesium.Viewer): Promise<Cesium.Cesium3DTileset> {
  // Cesium3DTileset.fromUrl streams tiles on demand as the camera moves --
  // it does NOT block on downloading the whole city. Only the tiles whose
  // bounding volumes are near the camera/car load in, which is exactly why
  // we cannot assume ground geometry exists yet under a fast-moving car
  // (see "Edge case: async tile loading" in the game loop below).
  const tileset = await Cesium.Cesium3DTileset.fromUrl(CSDI_3D_TILES_ASSET_URL, {
    // Bias toward loading tiles a bit further out / more aggressively than
    // the visual-quality default, since we also depend on this data for
    // (approximate) collision, not just what's on screen.
    maximumScreenSpaceError: 16,
    skipLevelOfDetail: true,
    baseScreenSpaceError: 1024,
    skipScreenSpaceErrorFactor: 16,
    skipLevels: 1,
    immediatelyLoadDesiredLevelOfDetail: false,
    loadSiblings: false,
    cullWithChildrenBounds: true,
  });

  viewer.scene.primitives.add(tileset);
  return tileset;
}

// ---------------------------------------------------------------------------
// Car model
// ---------------------------------------------------------------------------

async function loadCarModel(
  viewer: Cesium.Viewer,
  frame: LocalFrame,
  pose: Pose
): Promise<Cesium.Model> {
  const modelMatrix = computeModelMatrix(frame, pose as unknown as LocalPose);
  const model = await Cesium.Model.fromGltfAsync({
    url: "./assets/car.glb", // export your car mesh with +Y forward / +Z up, meters scale
    modelMatrix,
    scale: 1.0,
    // Keep the car lit consistently regardless of time-of-day/sun angle
    // quirks in a fixed demo scene; remove if you want dynamic lighting.
    lightColor: new Cesium.Cartesian3(1.2, 1.2, 1.2),
  });
  viewer.scene.primitives.add(model);
  return model;
}

// ---------------------------------------------------------------------------
// Keyboard input
// ---------------------------------------------------------------------------

class InputManager {
  private keys = new Set<string>();

  constructor() {
    window.addEventListener("keydown", (e) => this.keys.add(e.code));
    window.addEventListener("keyup", (e) => this.keys.delete(e.code));
    // Don't let physics inputs get "stuck on" if the window loses focus
    // mid-keypress (alt-tabbing while holding W is the classic bug here).
    window.addEventListener("blur", () => this.keys.clear());
  }

  read(): VehicleInput {
    return {
      throttle: this.keys.has("KeyW") || this.keys.has("ArrowUp"),
      brake: this.keys.has("KeyS") || this.keys.has("ArrowDown"),
      steerLeft: this.keys.has("KeyA") || this.keys.has("ArrowLeft"),
      steerRight: this.keys.has("KeyD") || this.keys.has("ArrowRight"),
    };
  }
}

// ---------------------------------------------------------------------------
// Chase camera
// ---------------------------------------------------------------------------

interface ChaseCamState {
  /** Smoothed camera position, in the SAME local frame as the car. */
  localPosition: { x: number; y: number; z: number };
  smoothedHeading: number;
}

const CHASE_DISTANCE_M = 8;
const CHASE_HEIGHT_M = 3.2;
const CHASE_POSITION_LERP_RATE = 6; // higher = snappier / less floaty
const CHASE_HEADING_LERP_RATE = 5;

function updateChaseCamera(
  viewer: Cesium.Viewer,
  frame: LocalFrame,
  carPose: Pose,
  chase: ChaseCamState,
  dt: number
): void {
  // Desired camera position, purely in local ENU space: straight behind
  // the car along its heading, raised up a bit. Doing this lerp in local
  // meters (not raw ECEF) means "6 units behind the car" always means
  // the same physical thing regardless of where on the globe we are.
  const behindX = carPose.position.x - Math.cos(carPose.heading) * CHASE_DISTANCE_M;
  const behindY = carPose.position.y - Math.sin(carPose.heading) * CHASE_DISTANCE_M;
  const behindZ = carPose.position.z + CHASE_HEIGHT_M;

  const posLerpT = 1 - Math.exp(-CHASE_POSITION_LERP_RATE * dt); // frame-rate-independent exponential smoothing
  chase.localPosition.x = lerp(chase.localPosition.x, behindX, posLerpT);
  chase.localPosition.y = lerp(chase.localPosition.y, behindY, posLerpT);
  chase.localPosition.z = lerp(chase.localPosition.z, behindZ, posLerpT);

  const headingLerpT = 1 - Math.exp(-CHASE_HEADING_LERP_RATE * dt);
  chase.smoothedHeading = lerpAngle(chase.smoothedHeading, carPose.heading, headingLerpT);

  const cameraWorldPos = localToWorldPosition(frame, chase.localPosition as unknown as Cesium.Cartesian3);
  const lookTargetWorldPos = localToWorldPosition(frame, {
    x: carPose.position.x,
    y: carPose.position.y,
    z: carPose.position.z + 1.0, // look slightly above the car's origin, not its floor
  } as unknown as Cesium.Cartesian3);

  // setView (not camera.lookAt's tracked-entity mode) so we have full control
  // and no leftover "look at" reference frame from a previous frame biting us.
  viewer.camera.setView({
    destination: cameraWorldPos,
    orientation: {
      direction: Cesium.Cartesian3.normalize(
        Cesium.Cartesian3.subtract(lookTargetWorldPos, cameraWorldPos, new Cesium.Cartesian3()),
        new Cesium.Cartesian3()
      ),
      up: computeLocalUp(frame, cameraWorldPos),
    },
  });
}

function computeLocalUp(frame: LocalFrame, worldPos: Cesium.Cartesian3): Cesium.Cartesian3 {
  // "Up" for the camera should be the true surface-normal up at the
  // camera's position, not the frame's stale origin-up, so the horizon
  // stays level even a while after the last rebase.
  return Cesium.Ellipsoid.WGS84.geodeticSurfaceNormal(worldPos, new Cesium.Cartesian3());
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function lerpAngle(a: number, b: number, t: number): number {
  let diff = ((b - a + Math.PI) % (Math.PI * 2)) - Math.PI;
  if (diff < -Math.PI) diff += Math.PI * 2;
  return a + diff * t;
}

// ---------------------------------------------------------------------------
// Main
// ---------------------------------------------------------------------------

async function main() {
  const viewer = createViewer("cesiumContainer");

  let frame = createLocalFrame(SPAWN_LONGITUDE_DEG, SPAWN_LATITUDE_DEG, 0);
  let vehicleState: VehicleState = createInitialState(/* startHeading */ 0);

  const heightField = new FallbackHeightField(SPAWN_HEIGHT_M);
  const input = new InputManager();
  const chase: ChaseCamState = {
    localPosition: { x: -CHASE_DISTANCE_M, y: 0, z: CHASE_HEIGHT_M },
    smoothedHeading: 0,
  };

  // Kick off tileset + car model loading WITHOUT blocking the render/physics
  // loop below -- this is the crux of "what if the player starts driving
  // before the city has streamed in": the loop starts immediately and just
  // treats "no tileset yet" the same as "no tile loaded at this spot yet".
  let tileset: Cesium.Cesium3DTileset | null = null;
  loadCityTileset(viewer)
    .then((t) => {
      tileset = t;
    })
    .catch((err) => {
      console.error("[App] Failed to load city tileset -- continuing on fallback ground only.", err);
    });

  let carModel: Cesium.Model | null = null;
  loadCarModel(viewer, frame, vehicleState.pose)
    .then((m) => {
      carModel = m;
    })
    .catch((err) => {
      console.error("[App] Failed to load car model.", err);
    });

  // --- Edge case: async tile loading -------------------------------------
  // Periodically (not every frame -- this is comparatively expensive)
  // request an authoritative, tile-accurate height at the car's current
  // position and bake it into the fallback field. This "corrects" any
  // spot the fast synchronous sampleHeight() missed because the tile
  // hadn't rendered yet when the car passed over it, without ever
  // blocking the physics tick on the result.
  const AUTHORITATIVE_SAMPLE_INTERVAL_MS = 250;
  setInterval(() => {
    sampleAuthoritativeGroundHeight(
      viewer.scene,
      frame,
      vehicleState.pose.position.x,
      vehicleState.pose.position.y
    )
      .then((h) => {
        if (h !== null) {
          heightField.record(vehicleState.pose.position.x, vehicleState.pose.position.y, h);
        }
      })
      .catch(() => {
        /* transient network/tile error -- next interval will retry */
      });
  }, AUTHORITATIVE_SAMPLE_INTERVAL_MS);

  // --- Fixed-timestep game loop, decoupled from Cesium's render clock -----
  let physicsAccumulatorSec = 0;
  let lastTimestampMs: number | null = null;

  function frameCallback(timestampMs: number) {
    requestAnimationFrame(frameCallback);

    if (lastTimestampMs === null) {
      lastTimestampMs = timestampMs;
      return;
    }
    const wallDtSec = Math.min((timestampMs - lastTimestampMs) / 1000, 0.25); // clamp a huge stall (tab backgrounded) to 250ms of catch-up
    lastTimestampMs = timestampMs;
    physicsAccumulatorSec += wallDtSec;

    let steps = 0;
    while (physicsAccumulatorSec >= PHYSICS_DT && steps < MAX_STEPS_PER_FRAME) {
      stepSimulation(PHYSICS_DT);
      physicsAccumulatorSec -= PHYSICS_DT;
      steps++;
    }
    if (steps === MAX_STEPS_PER_FRAME) {
      // We fell too far behind (e.g. a long GC pause) -- drop the rest
      // rather than spiral into "death by physics catch-up".
      physicsAccumulatorSec = 0;
    }

    // Camera + model matrix updates happen once per RENDERED frame (not
    // once per physics step) -- there's no visual benefit to updating
    // them faster than the display refreshes, and Cesium renders on its
    // own internal clock regardless of what we do here.
    if (carModel) {
      carModel.modelMatrix = computeModelMatrix(frame, vehicleState.pose as unknown as LocalPose);
    }
    updateChaseCamera(viewer, frame, vehicleState.pose, chase, wallDtSec);
  }

  function stepSimulation(dt: number) {
    // --- Edge case: async tile loading (the "catch the car" logic) -------
    // 1. Try the cheap, synchronous, currently-rendered-depth sample.
    // 2. If that spot hasn't drawn anything yet, fall back to the height
    //    field (last authoritative sample near here, or anywhere, or the
    //    hard-coded spawn estimate for the very first frames).
    const rendered = sampleRenderedGroundHeight(
      viewer.scene,
      frame,
      vehicleState.pose.position.x,
      vehicleState.pose.position.y
    );
    let groundHeightM: number;
    if (rendered !== null) {
      heightField.record(vehicleState.pose.position.x, vehicleState.pose.position.y, rendered);
      groundHeightM = rendered;
    } else {
      groundHeightM = heightField.resolve(
        vehicleState.pose.position.x,
        vehicleState.pose.position.y,
        SPAWN_HEIGHT_M
      );
    }

    vehicleState = stepVehicle(vehicleState, input.read(), groundHeightM, dt, DEFAULT_TUNING);

    // --- Frame rebasing: keep the local tangent-plane approximation valid.
    if (distanceFromOrigin(vehicleState.pose.position as unknown as Cesium.Cartesian3) > REBASE_DISTANCE_M) {
      const rebased = rebaseFrame(frame, vehicleState.pose as unknown as LocalPose);
      frame = rebased.frame;
      vehicleState = { ...vehicleState, pose: rebased.pose as unknown as Pose };
    }
  }

  requestAnimationFrame(frameCallback);
}

main().catch((err) => {
  console.error("[App] Fatal startup error:", err);
});
