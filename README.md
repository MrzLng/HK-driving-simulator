# HK Driving Sim — core boilerplate

A CesiumJS driving simulator over the real Hong Kong Lands Department city
model. This is architecture + working boilerplate, not a finished game —
treat it as the skeleton to hang your own art, tuning, and gameplay off of.

## Files

| File | Responsibility |
|---|---|
| `src/GeospatialUtils.ts` | ENU (local, flat) ⟷ ECEF (Cesium global) conversions, frame rebasing, ground-height sampling |
| `src/VehiclePhysics.ts` | Engine-agnostic kinematic bicycle-model vehicle + fallback height field |
| `src/App.ts` | Cesium viewer setup, 3D Tiles loading, input, fixed-timestep loop, chase camera |
| `scripts/preprocess-collision-mesh.js` | Offline (Node, build-time) pipeline for turning Open3Dhk FBX tiles into a lightweight collision heightmap |

## Setup

```bash
npm install
npm run dev
```

You'll need to fill in two things before it does anything real:

1. **`CSDI_3D_TILES_ASSET_URL`** in `App.ts` — the exact 3D Tiles
   `tileset.json` endpoint/asset ID issued when you register for the CSDI
   Portal's 3D Visualisation Map API. It's left as a placeholder constant
   because the real URL includes an asset ID tied to your registration.
2. **`assets/car.glb`** — any vehicle mesh, exported with meters scale,
   +Y forward, +Z up (or adjust the model's local rotation offset in
   `loadCarModel` to match whatever your export gives you).
3. If you want the offline collision pipeline running against real data:
   `HK_MAP_API_KEY=<your key> node scripts/preprocess-collision-mesh.js 11-NW-10B`
   — **never put that key in client-side code**; it only ever runs at
   build time, from a machine you control (see the comment at the top of
   that script for why).

## The three hard problems this boilerplate solves

**1. Flat physics on a curved planet.** Vehicle dynamics assume a flat,
non-rotating plane. Cesium's world is ECEF Cartesian3 centered on the
Earth's core. `GeospatialUtils.ts` keeps all vehicle math in a local
East-North-Up tangent plane and only converts to ECEF when talking to
Cesium, re-anchoring ("rebasing") that plane every `REBASE_DISTANCE_M`
(1.5 km) so the flat-earth approximation never has room to drift —
curvature error grows with distance² (roughly 8 mm of error at 10 km,
about 78 cm at 100 km), so periodic rebasing keeps it negligible
indefinitely rather than letting it slowly accumulate over a long drive.

**2. The car can't wait for the city to finish streaming in.** The 3D
Tileset loads incrementally and asynchronously — there is no moment you
can point to and say "the ground now definitely exists everywhere the car
might go." `App.ts` handles this with two layers:
- A cheap, synchronous check each physics tick (`sampleRenderedGroundHeight`,
  reading Cesium's already-rendered depth buffer) — if a tile has drawn a
  pixel at the car's spot, use that height, and remember it.
- `FallbackHeightField`, a simple spatial hash of every height sample
  seen so far. If the synchronous check comes back empty (tile not
  loaded, still streaming, momentarily off-frustum), it falls back to
  the nearest known-good height rather than free-falling — and a slower
  background loop (`sampleAuthoritativeGroundHeight`, tile-accurate but
  async) continuously corrects those fallback guesses toward ground
  truth without ever blocking the physics tick on a network round trip.
- On the very first frames, before *any* sample exists anywhere, it
  falls back further still to a hard-coded spawn-height estimate — this
  is the "invisible catch-plane."

**3. Vertex jitter from huge ECEF numbers.** ECEF coordinates near Hong
Kong are on the order of several million meters — a GPU-native float32
only has ~7 significant digits, nowhere near enough precision for
centimeter-level suspension/wheel contact at that magnitude. This is
avoided by (a) doing all position math in JS's native float64 on the CPU,
handing Cesium a finished matrix each frame rather than incrementally
mutating one, and (b) relying on Cesium's built-in Relative-To-Center
(RTC) rendering, which every standard primitive (`Cesium3DTileset`,
`Cesium.Model`, `Entity`) already uses to keep GPU-side numbers small —
this is automatic as long as you go through those APIs and never hand-roll
a raw WebGL primitive with baked-in ECEF vertex positions. See the long
comment at the bottom of `GeospatialUtils.ts` for the full reasoning.

## Upgrade path: real suspension physics

The vehicle model here is a kinematic bicycle model (arcade-style,
frame-rate-independent, no dependency on a collidable mesh existing).
If you want actual raycast suspension against real curb/road geometry
later, the natural swap is `cannon-es`'s `RaycastVehicle`, fed by the
decimated collision mesh from `preprocess-collision-mesh.js` (rather than
just its rasterized heightmap) — `stepVehicle`'s vertical-spring section
is the piece you'd replace; the ENU/rebase/precision handling in
`GeospatialUtils.ts` stays exactly the same either way.
