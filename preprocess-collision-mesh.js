#!/usr/bin/env node
/**
 * preprocess-collision-mesh.js
 * ---------------------------------------------------------------------------
 * OFFLINE, BUILD-TIME script (Node.js) -- this deliberately does NOT run in
 * the browser at drive-time. Two independent reasons:
 *
 *   1. Security: the Open3Dhk Download API takes a `key` query param.
 *      Shipping that key in client-side JS on a public static site means
 *      anyone can read it out of the network tab and use your quota /
 *      violate the terms of the data license. Fetching + unpacking happens
 *      here, at build time, on a machine you control; only the *derived*,
 *      already-simplified static assets (a lightweight heightmap / low-poly
 *      collision mesh) ship to the browser.
 *
 *   2. Performance: the FBX/OBJ tiles from this endpoint are full visual
 *      fidelity (facade textures, detailed roof structures, etc.) -- total
 *      overkill for "is there ground/a wall here", and far too heavy to
 *      parse client-side per tile in real time. We decimate once, offline,
 *      into something a physics query can consume in microseconds.
 *
 * PIPELINE (this script documents + drives the pipeline; steps 2 and 3
 * shell out to external tools since general-purpose FBX parsing in pure
 * Node isn't practical -- swap in whatever conversion toolchain you have
 * available, e.g. Blender in --background --python mode, or FBX2glTF):
 *
 *   1. Download the tile zip for a given map sheet number from the
 *      Open3Dhk Download API.
 *   2. Unzip, convert FBX -> glTF/OBJ if needed for your toolchain.
 *   3. Decimate/simplify heavily (this is collision geometry, not visuals
 *      -- a few thousand triangles per tile is plenty) and drop anything
 *      that isn't roads/ground/building footprints (facade detail, street
 *      furniture, etc. are irrelevant to "will the car clip through this").
 *   4. Rasterize the simplified ground mesh into a heightmap grid (e.g.
 *      1m or 2m cells) covering the tile -- this is the artifact actually
 *      consumed at runtime by a fast, allocation-free height lookup, which
 *      is far cheaper per-frame than raycasting against a mesh and is
 *      exactly the same shape of data FallbackHeightField already expects.
 *   5. Emit the heightmap (+ optionally the decimated mesh, if you later
 *      upgrade to a real raycast-suspension vehicle) as a static asset
 *      under your site's /assets/collision/ directory.
 *
 * USAGE
 *   HK_MAP_API_KEY=xxxxx node preprocess-collision-mesh.js 11-NW-10B
 *
 * Run this once per tile sheet you need for your driving area, check the
 * output into your static assets, and re-run only when the source data
 * updates -- there is no reason to do any of this at request time.
 */

const fs = require("fs");
const path = require("path");
const https = require("https");

const TILE_SHEET = process.argv[2];
const API_KEY = process.env.HK_MAP_API_KEY;
const FORMAT = "FBX";

if (!TILE_SHEET) {
  console.error("Usage: HK_MAP_API_KEY=<key> node preprocess-collision-mesh.js <tile-sheet-number>");
  console.error("Example tile sheet: 11-NW-10B");
  process.exit(1);
}
if (!API_KEY) {
  console.error("Missing HK_MAP_API_KEY. Never hardcode the key in source -- pass it via env var at build time.");
  process.exit(1);
}

const OUTPUT_DIR = path.join(__dirname, "..", "build", "collision-raw");
const DOWNLOAD_HOST = "data11.map.gov.hk";

/** Step 1: download the tile zip for the given sheet. */
function downloadTileZip(tileSheet) {
  return new Promise((resolve, reject) => {
    fs.mkdirSync(OUTPUT_DIR, { recursive: true });
    const destPath = path.join(OUTPUT_DIR, `${tileSheet}.zip`);
    const url = `https://${DOWNLOAD_HOST}/api/3d-zip/${FORMAT}/${tileSheet}.zip?key=${API_KEY}`;

    const file = fs.createWriteStream(destPath);
    https
      .get(url, (res) => {
        if (res.statusCode !== 200) {
          reject(new Error(`Download failed for ${tileSheet}: HTTP ${res.statusCode}`));
          return;
        }
        res.pipe(file);
        file.on("finish", () => file.close(() => resolve(destPath)));
      })
      .on("error", reject);
  });
}

/**
 * Steps 2-4 are intentionally left as an integration point rather than a
 * from-scratch implementation: FBX parsing/decimation is a solved problem
 * in existing tools (Blender's Python API, or FBX2glTF + gltf-pipeline /
 * meshoptimizer for decimation, or CesiumGS's own `3d-tiles-tools` if you
 * decide to work from the CSDI 3D Tiles instead of the raw FBX). Wire in
 * whichever your team already has installed, e.g.:
 *
 *   blender --background --python convert_and_decimate.py -- \
 *     --in {unzippedFbxPath} --out {outGltfPath} --ratio 0.02
 *
 * then rasterize the simplified ground mesh to a heightmap grid (any
 * straightforward "for each cell, min/max the mesh's height at that XY"
 * routine -- e.g. via a Blender bake, or a small three.js/raycasting
 * script over the decimated mesh in Node with headless WebGL).
 */
function convertDecimateAndRasterize(zipPath, tileSheet) {
  console.log(
    `[preprocess] Downloaded ${zipPath}. Next: unzip -> convert FBX -> decimate -> ` +
      `rasterize to heightmap. Plug your team's toolchain into ` +
      `convertDecimateAndRasterize() for tile ${tileSheet}.`
  );
  // Placeholder output path where the runtime asset should end up:
  return path.join(__dirname, "..", "assets", "collision", `${tileSheet}.heightmap.json`);
}

async function main() {
  const zipPath = await downloadTileZip(TILE_SHEET);
  const heightmapPath = convertDecimateAndRasterize(zipPath, TILE_SHEET);
  console.log(`[preprocess] Done. Runtime asset target: ${heightmapPath}`);
}

main().catch((err) => {
  console.error("[preprocess] Failed:", err);
  process.exit(1);
});
