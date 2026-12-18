import * as THREE from "./vendor/three.module.js";
import { initLiquidGlass, glassMotionReduced, glassMode, onGlassModeChange, setGlassMode } from "./liquid-glass.js";
import { initTrackRefraction } from "./track-refraction.js";
import { createSegmentedControl } from "./segmented-control.js";
import { TfGraphView, formatTfAge } from "./tf-graph.js";
import { createDualView } from "./dual.js";
import { buildMujocoScene } from "./mujoco-scene.js";

// --- Glass strength preference
// Glass Strength is an explicit, browser-local appearance choice. It lives in
// localStorage rather than the server-side UI preferences because it selects a
// per-device rendering material, not a layout shared by every browser. Full is
// the default when nothing has been saved.
const GLASS_STRENGTH_KEY = "web_control_glass_strength";
const GLASS_STRENGTH_VALUES = ["full", "light", "off"];

function readStoredGlassStrength() {
  try {
    const value = window.localStorage.getItem(GLASS_STRENGTH_KEY);
    return GLASS_STRENGTH_VALUES.includes(value) ? value : null;
  } catch (_error) {
    return null;
  }
}

function storeGlassStrength(mode) {
  if (!GLASS_STRENGTH_VALUES.includes(mode)) return;
  try {
    window.localStorage.setItem(GLASS_STRENGTH_KEY, mode);
  } catch (_error) {
    // Storage can be unavailable; the current page still applies the choice.
  }
}

function updateGlassStrengthControl(mode) {
  const select = document.getElementById("glassStrength");
  if (select && select.value !== mode) select.value = mode;
}

function applyGlassStrength(mode) {
  const applied = setGlassMode(mode);
  storeGlassStrength(applied);
  updateGlassStrengthControl(applied);
  return applied;
}

function attachGlassStrengthControl() {
  const select = document.getElementById("glassStrength");
  if (!select) return;
  updateGlassStrengthControl(glassMode());
  select.addEventListener("change", (event) => applyGlassStrength(event.target.value));
}
// --- End glass strength preference

// --- Theme preference (light / dark)
const THEME_STORAGE_KEY = "web_control.theme";

function readStoredTheme() {
  try {
    const value = window.localStorage.getItem(THEME_STORAGE_KEY);
    return value === "light" || value === "dark" ? value : null;
  } catch (_error) {
    return null;
  }
}

function effectiveTheme(override = readStoredTheme()) {
  if (override === "light" || override === "dark") return override;
  return window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches ? "dark" : "light";
}

function applyTheme(theme, persist = false) {
  if (persist && (theme === "light" || theme === "dark")) {
    try {
      window.localStorage.setItem(THEME_STORAGE_KEY, theme);
    } catch (_error) {
      // Ignore storage failures when running in restricted contexts.
    }
  }
  const stored = persist ? theme : readStoredTheme();
  if (stored === "light" || stored === "dark") {
    document.documentElement.dataset.theme = stored;
  } else {
    delete document.documentElement.dataset.theme;
  }
  const active = effectiveTheme(stored);
  const toggleBtn = document.getElementById("themeToggle");
  if (toggleBtn) {
    const isDark = active === "dark";
    toggleBtn.textContent = isDark ? "☀ 浅色" : "☾ 深色";
    toggleBtn.setAttribute("aria-pressed", String(isDark));
    toggleBtn.title = isDark ? "当前为深色主题，点击切换浅色" : "当前为浅色主题，点击切换深色";
  }
}

function initThemeToggle() {
  applyTheme(readStoredTheme(), false);
  const toggleBtn = document.getElementById("themeToggle");
  if (toggleBtn) {
    toggleBtn.addEventListener("click", () => {
      const next = effectiveTheme() === "dark" ? "light" : "dark";
      applyTheme(next, true);
    });
  }
  if (window.matchMedia) {
    const media = window.matchMedia("(prefers-color-scheme: dark)");
    if (typeof media.addEventListener === "function") {
      media.addEventListener("change", () => {
        if (!readStoredTheme()) applyTheme(null, false);
      });
    }
  }
}
// --- End theme preference

// Map clouds use automatic height colouring by default.  Dedicated ground
// layers opt into flat colours so ground stays visually distinct from the
// navigation/mapping height field.
const LAYERS = {
  global_map: { color: 0x6f8fb0, points3d: [], enabled: true, object: null, lastFetch3d: 0, staticLoaded: false, opacity: 0.72 },
  local_map: { color: 0x8ea4b8, points3d: [], enabled: true, object: null, lastFetch3d: 0 },
  // Localization already publishes this live scan in the map frame.  It uses
  // the normal height-coloured cloud style and follows every new frame.
  current_lidar: { color: 0x8ea4b8, points3d: [], enabled: true, object: null, lastFetch3d: 0 },
  mapcloud: { color: 0x49b59f, points3d: [], enabled: true, object: null, lastFetch3d: 0, staticLoaded: false },
  mapground: { color: 0xd9a441, points3d: [], enabled: true, object: null, lastFetch3d: 0, staticLoaded: false, flatColor: true },
  // The live navigation obstacle aggregate is a flat, deliberately larger red
  // overlay.  No height/intensity attribute is consumed, so its colour cannot
  // be tinted away by the map cloud pipeline.
  obstacles: { color: 0xff0000, points3d: [], enabled: true, object: null, lastFetch3d: 0, pointSize: 5, opacity: 1.0, flatColor: true },
  // Grid planner terrain is a triangle mesh with per-vertex colours from the
  // latched MarkerArray, not a height-coloured point cloud.
  grid_terrain: { color: 0x7ed0ff, points3d: [], colors: [], format: "triangles", enabled: true, object: null, lastFetch3d: 0 },
  grid_terrain_ackermann: { color: 0xe7ac68, points3d: [], colors: [], format: "triangles", enabled: true, object: null, lastFetch3d: 0 },
  gpu_ground: { color: 0x22c55e, points3d: [], enabled: false, object: null, lastFetch3d: 0, pointSize: 3, opacity: 0.85, flatColor: true },
};

const MAPPING_LAYERS = {
  global_map: { color: 0x8ea4b8, points3d: [], enabled: true, object: null, lastFetch3d: 0 },
  ground: { color: 0xd9a441, points3d: [], enabled: false, object: null, lastFetch3d: 0, flatColor: true },
  frontier: { color: 0xff6b00, points3d: [], enabled: true, object: null, lastFetch3d: 0, pointSize: 5, opacity: 1.0, flatColor: true },
  grid_terrain: { color: 0x7ed0ff, points3d: [], colors: [], format: "triangles", enabled: true, object: null, lastFetch3d: 0 },
  grid_terrain_ackermann: { color: 0xe7ac68, points3d: [], colors: [], format: "triangles", enabled: true, object: null, lastFetch3d: 0 },
  obstacles: { color: 0xff0000, points3d: [], enabled: false, object: null, lastFetch3d: 0, pointSize: 5, opacity: 1.0, flatColor: true },
  terrain: { color: 0x2dd4bf, points3d: [], enabled: false, object: null, lastFetch3d: 0, opacity: 0.75 },
  gpu_ground: { color: 0x22c55e, points3d: [], enabled: false, object: null, lastFetch3d: 0, pointSize: 3, opacity: 0.85, flatColor: true },
};

const TARGET_MARKER_COLOR = 0x0a84ff;

const state = {
  mode: "view",
  view: "3d",
  selection: null,
  activeGoal: null,
  lastGoal: null,
  odom: null,
  navigationAction: null,
  navigationControl: null,
  paths: {},
  pathTopics: [],
  trajectoryTopic: "",
  probeTrajectoryTopic: "",
  mappingOdom: null,
  mappingPath: [],
  mappingExtraPaths: {},
  mappingVehicles: null,
  coopExploreMarkers: [],
  showCoopFrontierMarkers: true,
  coopMappingBusy: false,
  explorationTrajectoryTopic: "/best_trajectory",
  explorationState: null,
  explorationWaypoint: null,
  mapSceneCleared: false,
  mapCatalog: null,
  mapError: null,
  mapSelectionError: null,
  mapSelectionNotice: null,
  mapSelectPending: false,
  localizationRunning: false,
  navigationRunning: false,
  navigationPlanner: "original",
  navigationPlannerPending: false,
  vehicle: null,
  vehicleSwitchPending: false,
  vehicleSwitchError: "",
  chassisRunning: false,
  imuRunning: false,
  lidarRunning: false,
  mappingRunning: false,
  explorationRunning: false,
  managedProcessPending: {
    chassis: null,
    imu: null,
    lidar: null,
    localization: null,
    navigation: null,
    mapping: null,
    exploration: null,
  },
  saveMapState: null,
  saveMapBrowsePath: "",
  saveMapBrowserParent: null,
  saveMapBrowserWritable: false,
  saveMapBrowserEntries: [],
  saveMapBrowserError: null,
  saveMapBrowseSeq: 0,
  saveMapDialogSeq: 0,
  saveMapDefaultDirectory: "",
  recording: null,
  recordingTopics: [],
  recordingTopicsError: null,
  recordingBrowserPath: "",
  recordingBrowserEntries: [],
  recordingStartError: null,
  recordingActionError: null,
  recordingAutoName: null,
  recordingUsedName: null,
  recordingPending: false,
  hideCompletedPaths: false,
  showPaths: true,
  showTrajectory: true,
  showVehicle: true,
  showMappingPath: true,
  showExplorationPaths: true,
  showExplorationTrajectory: false,
  showExplorationWaypoint: true,
  showMappingVehicle: true,
  showPerceptionWindow: true,
  // Mirror of the shared preprocessor's crop bounds, polled through
  // /api/state. Null until that node answers.
  perceptionWindow: null,
  camera: { yaw: -0.72, pitch: 0.82, distance: 58, target: new THREE.Vector3(0, 0, 0), ortho: false },
  pointer: { active: false, button: 0, start: null, previous: null, selecting: false, touches: new Map(), touchStart: null },
};

let saveMapSubmissionError = null;

initLiquidGlass({ savedMode: readStoredGlassStrength() });
initTrackRefraction();
onGlassModeChange(updateGlassStrengthControl);
updateGlassStrengthControl(glassMode());

const mapCanvas3d = document.getElementById("mapCanvas3d");
const hud = document.getElementById("hud");
const VIEWER_SESSION_KEY = "web_control_viewer_id";

const SCENE_BG = 0x0b0f19;
const WORKBENCH_MAP_BACKGROUND = 0x252c2e;
const scene = new THREE.Scene();
scene.background = new THREE.Color(SCENE_BG);
const CAMERA_FOV_DEG = 55;
const CAMERA_HALF_FOV_TAN = Math.tan((CAMERA_FOV_DEG * Math.PI) / 360);
const perspectiveCamera = new THREE.PerspectiveCamera(CAMERA_FOV_DEG, 1, 0.1, 5000);
const orthoCamera = new THREE.OrthographicCamera(-20, 20, 20, -20, 0.1, 5000);
function activeCamera() {
  return state.camera.ortho ? orthoCamera : perspectiveCamera;
}
function syncCameraModeButtons() {
  const topBtn = document.querySelector('#mapCameraTools [data-dock-cam="top"]');
  const isoBtn = document.querySelector('#mapCameraTools [data-dock-cam="iso"]');
  if (topBtn) topBtn.classList.toggle("active", Boolean(state.camera.ortho));
  if (isoBtn) isoBtn.classList.toggle("active", !state.camera.ortho);
}
const renderer = new THREE.WebGLRenderer({ canvas: mapCanvas3d, antialias: true, alpha: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.setClearColor(0x0b0f19, 1);
const raycaster = new THREE.Raycaster();
raycaster.params.Points.threshold = 0.35;
const pointerNdc = new THREE.Vector2();
const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);

const layerGroup = new THREE.Group();
const pathGroup = new THREE.Group();
const markerGroup = new THREE.Group();
const vehicleGroup = new THREE.Group();
const mappingLayerGroup = new THREE.Group();
const mappingPathGroup = new THREE.Group();
const mappingExplorationPathGroup = new THREE.Group();
const mappingWaypointGroup = new THREE.Group();
const mappingVehicleGroup = new THREE.Group();
const mappingCoopFrontierGroup = new THREE.Group();
const perceptionWindowGroup = new THREE.Group();
const singleSimSceneGroup = new THREE.Group();
const singleOfflineGridGroup = new THREE.Group();
const dualView = createDualView({
  post: postJson, get: getJson, getCloud: getCloudLayer, toThree: rosToThree,
  makeCloud: makePointCloud, makeTerrain: makeTerrainMesh, marker: updateMarkerSlot,
  vehicleModel: makeVehicleMarker, render: ensureMapRenderLoop, stop: stopTeleop,
  onCamera: (next) => {
    if (!next) return;
    if (next.target) state.camera.target.copy(next.target);
    if (Number.isFinite(next.distance)) state.camera.distance = Math.max(5, Math.min(280, next.distance));
    if (Number.isFinite(next.pitch)) state.camera.pitch = Math.max(0.18, Math.min(1.48, next.pitch));
    if (Number.isFinite(next.yaw)) state.camera.yaw = next.yaw;
    ensureMapRenderLoop();
  },
});
scene.add(
  layerGroup,
  pathGroup,
  markerGroup,
  vehicleGroup,
  mappingLayerGroup,
  mappingPathGroup,
  mappingExplorationPathGroup,
  mappingWaypointGroup,
  mappingVehicleGroup,
  mappingCoopFrontierGroup,
  perceptionWindowGroup,
  singleSimSceneGroup,
  singleOfflineGridGroup,
  dualView.root,
);

scene.add(new THREE.GridHelper(120, 60, 0x8aa0b4, 0x334155));
const axes = new THREE.AxesHelper(4);
axes.position.set(0, 0.04, 0);
scene.add(axes);
scene.add(new THREE.HemisphereLight(0xffffff, 0x223044, 1.15));
const sun = new THREE.DirectionalLight(0xffffff, 1.4);
sun.position.set(20, 38, 12);
scene.add(sun);
const fillLight = new THREE.DirectionalLight(0xdbeafe, 0.48);
fillLight.position.set(-25, 22, -18);
scene.add(fillLight);

let singleSimScene = null;
let singleSimSceneSource = "";
let singleSimSceneFailedFor = "";
let singleSimScenePending = false;
let showSingleSimScene = true;

let singleOfflineGridTerrain = null;
let singleOfflineGridSource = "";
let singleOfflineGridFailedFor = "";
let singleOfflineGridPending = false;

function hasLiveSingleGridTerrain() {
  return Boolean(LAYERS.grid_terrain?.object && LAYERS.grid_terrain?.points3d?.length >= 9);
}

function activeSingleGridTerrainObject() {
  if (hasLiveSingleGridTerrain()) return LAYERS.grid_terrain.object;
  return singleOfflineGridTerrain;
}

function clearSingleOfflineGridTerrain() {
  if (singleOfflineGridTerrain) {
    singleOfflineGridGroup.remove(singleOfflineGridTerrain);
    disposeObjectResources(singleOfflineGridTerrain);
    singleOfflineGridTerrain = null;
  }
}

function applySingleOfflineGridVisibility() {
  const isDual = state.vehicle?.active === "dual";
  singleOfflineGridGroup.visible =
    state.view === "3d" &&
    !isDual &&
    Boolean(LAYERS.grid_terrain?.enabled) &&
    Boolean(singleOfflineGridTerrain) &&
    !hasLiveSingleGridTerrain();
}

function refreshSingleOfflineGridTerrain(selectedMap) {
  const requested = selectedMap || "";
  if (
    singleOfflineGridPending ||
    singleOfflineGridSource === requested ||
    singleOfflineGridFailedFor === requested
  ) {
    return;
  }
  if (!requested) {
    clearSingleOfflineGridTerrain();
    singleOfflineGridSource = "";
    applySingleOfflineGridVisibility();
    return;
  }
  singleOfflineGridPending = true;
  getCloudLayer("/api/map/grid_terrain").then((data) => {
    clearSingleOfflineGridTerrain();
    if (data?.points && data.points.length >= 9) {
      singleOfflineGridTerrain = makeTerrainMesh(data.points, data.colors, LAYERS.grid_terrain.color);
      singleOfflineGridGroup.add(singleOfflineGridTerrain);
    }
    singleOfflineGridSource = requested;
    singleOfflineGridFailedFor = "";
    applySingleOfflineGridVisibility();
    ensureMapRenderLoop();
  }).catch(() => {
    singleOfflineGridFailedFor = requested;
  }).finally(() => {
    singleOfflineGridPending = false;
  });
}

function clearSingleSimScene() {
  if (singleSimScene) {
    singleSimSceneGroup.remove(singleSimScene.group);
    singleSimScene.dispose();
    singleSimScene = null;
  }
}

function applySingleSimSceneVisibility() {
  const isDual = state.vehicle?.active === "dual";
  singleSimSceneGroup.visible = state.view === "3d" && !isDual && showSingleSimScene;
}

function refreshSingleSimScene(selectedMap) {
  const requested = selectedMap || "";
  if (singleSimScenePending || singleSimSceneSource === requested || singleSimSceneFailedFor === requested) {
    return;
  }
  if (!requested) {
    clearSingleSimScene();
    singleSimSceneSource = "";
    return;
  }
  singleSimScenePending = true;
  getJson("/api/map/mujoco_scene").then((data) => {
    clearSingleSimScene();
    if (data?.available && data.xml) {
      singleSimScene = buildMujocoScene(data);
      if (singleSimScene) {
        singleSimSceneGroup.add(singleSimScene.group);
      }
    }
    singleSimSceneSource = requested;
    singleSimSceneFailedFor = "";
    applySingleSimSceneVisibility();
    ensureMapRenderLoop();
  }).catch(() => {
    singleSimSceneFailedFor = requested;
  }).finally(() => {
    singleSimScenePending = false;
  });
}

function rosToThree(x, y, z = 0) {
  return new THREE.Vector3(x, z, -y);
}

function threeToRos(point) {
  return { x: point.x, y: -point.z, z: point.y };
}

function fmt(value, digits = 2) {
  return Number.isFinite(value) ? value.toFixed(digits) : "--";
}

function fmtPercent(value) {
  return Number.isFinite(value) ? `${value.toFixed(1)}%` : "--";
}

function fmtStorage(kb) {
  if (!Number.isFinite(kb)) return "--";
  const gib = kb / 1024 / 1024;
  if (gib >= 1) return `${gib.toFixed(1)} GiB`;
  return `${(kb / 1024).toFixed(0)} MiB`;
}

function usageLevel(value) {
  if (!Number.isFinite(value)) return "waiting";
  if (value >= 85) return "high";
  if (value >= 65) return "medium";
  return "low";
}

const FETCH_TIMEOUT_MS = 15000;

async function fetchWithTimeout(url, options) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), FETCH_TIMEOUT_MS);
  try {
    return await fetch(url, { ...options, signal: controller.signal });
  } catch (error) {
    if (error && error.name === "AbortError") throw new Error("Request timed out.");
    throw error;
  } finally {
    clearTimeout(timer);
  }
}

async function getJson(url) {
  const response = await fetchWithTimeout(url, { cache: "no-store" });
  if (!response.ok) {
    let message = `${response.status} ${response.statusText}`;
    try {
      const data = await response.json();
      if (data?.message) message = data.message;
    } catch {
      // Keep status text fallback when error body is not JSON.
    }
    throw new Error(message);
  }
  return response.json();
}


// Cloud layers arrive as a framed float32 binary body: "WCB1", a little-
// endian uint32 header length, JSON metadata, then positions (and colours for
// triangle layers).  Building typed arrays from the buffer avoids parsing one
// JS object per point, which is what froze the page on large maps.  A JSON
// body from an older server is still accepted.
async function getCloudLayer(url) {
  const response = await fetchWithTimeout(url, { cache: "no-store" });
  if (!response.ok) throw new Error(`${response.status} ${response.statusText}`);
  const buffer = await response.arrayBuffer();
  if (buffer.byteLength < 8) throw new Error("cloud response is truncated");
  const view = new DataView(buffer);
  if (view.getUint32(0, false) !== 0x57434231) {
    return JSON.parse(new TextDecoder().decode(buffer));
  }
  const headerLength = view.getUint32(4, true);
  if (8 + headerLength > buffer.byteLength) {
    throw new Error("cloud header is truncated");
  }
  const header = JSON.parse(
    new TextDecoder().decode(new Uint8Array(buffer, 8, headerLength)),
  );
  const count = Number(header.count) || 0;
  const offset = 8 + headerLength;
  if (header.format === "cells") {
    const origin = Array.isArray(header.origin) ? header.origin : [0, 0, 0];
    const ox = Number(origin[0]) || 0;
    const oy = Number(origin[1]) || 0;
    const oz = Number(origin[2]) || 0;
    const res = Number(header.resolution) || 0.2;
    const zScale = Number(header.z_scale) || 0.001;
    if (buffer.byteLength < offset + count * 16) {
      throw new Error("compact terrain cells payload is truncated");
    }
    const positions = new Float32Array(count * 18);
    const colors = new Float32Array(count * 18);
    const inv255 = 1 / 255;
    for (let i = 0; i < count; i += 1) {
      const pOff = offset + i * 16;
      const ix = view.getInt16(pOff + 0, true);
      const iy = view.getInt16(pOff + 2, true);
      const z0 = oz + view.getInt16(pOff + 4, true) * zScale;
      const z1 = oz + view.getInt16(pOff + 6, true) * zScale;
      const z2 = oz + view.getInt16(pOff + 8, true) * zScale;
      const z3 = oz + view.getInt16(pOff + 10, true) * zScale;
      const r = view.getUint8(pOff + 12) * inv255;
      const g = view.getUint8(pOff + 13) * inv255;
      const b = view.getUint8(pOff + 14) * inv255;
      const x0 = ox + ix * res;
      const y0 = oy + iy * res;
      const x1 = x0 + res;
      const y1 = y0 + res;
      const out = i * 18;
      positions[out + 0] = x0;  positions[out + 1] = y0;  positions[out + 2] = z0;
      positions[out + 3] = x1;  positions[out + 4] = y0;  positions[out + 5] = z1;
      positions[out + 6] = x1;  positions[out + 7] = y1;  positions[out + 8] = z2;
      positions[out + 9] = x0;  positions[out + 10] = y0; positions[out + 11] = z0;
      positions[out + 12] = x1; positions[out + 13] = y1; positions[out + 14] = z2;
      positions[out + 15] = x0; positions[out + 16] = y1; positions[out + 17] = z3;
      for (let v = 0; v < 18; v += 3) {
        colors[out + v + 0] = r;
        colors[out + v + 1] = g;
        colors[out + v + 2] = b;
      }
    }
    return { ...header, format: "triangles", count: count * 6, points: positions, colors };
  }
  const positions = new Float32Array(
    buffer.slice(offset, offset + count * 12),
  );
  let colors;
  if (header.format === "triangles") {
    const colorOffset = offset + count * 12;
    if (buffer.byteLength >= colorOffset + count * 12) {
      colors = new Float32Array(
        buffer.slice(colorOffset, colorOffset + count * 12),
      );
    }
  }
  return { ...header, points: positions, colors };
}

async function getText(url) {
  const response = await fetchWithTimeout(url, { cache: "no-store" });
  if (!response.ok) throw new Error(`${response.status} ${response.statusText}`);
  return response.text();
}

function jsonRequestHeaders() {
  const headers = { "Content-Type": "application/json" };
  if (state.vehicle?.session) headers["X-Web-Vehicle-Session"] = state.vehicle.session;
  return headers;
}

function activeMappingRobot() {
  const select = document.getElementById("mappingRobotSelect");
  const val = select?.value;
  return val === "ackermann" ? "ackermann" : "diff_drive";
}

function syncUnifiedMappingTargets(data) {
  if (!data) return;
  state.coopVehicles = data.vehicles || {};
  const select = document.getElementById("mappingRobotSelect");
  const badge = document.getElementById("mappingRobotStatus");
  if (select) {
    select.disabled = false;
    select.title = "选择遥控轮盘与车端硬件按钮控制的目标车辆";
  }
  const robot = activeMappingRobot();
  const info = state.coopVehicles[robot];
  const online = Boolean(info?.agent_online);
  const procMap = (info?.processes && typeof info.processes === "object") ? info.processes : {};
  const getRunning = (pMap, target) => {
    const item = Array.isArray(pMap) ? pMap.find((p) => p.target === target) : pMap?.[target];
    return Boolean(item?.running);
  };
  if (badge) {
    const isMap = getRunning(procMap, "mapping");
    const isExp = getRunning(procMap, "exploration");
    badge.textContent = !online ? "离线" : (isExp ? "探索中" : (isMap ? "建图中" : "在线"));
    badge.className = `coop-badge ${online ? "is-good" : ""}`;
  }
  for (const target of ["chassis", "imu", "lidar"]) {
    setManagedProcessRunning(target, getRunning(procMap, target));
    updateManagedProcessButton(target);
  }
  updateCoopMappingFleetUi();
}

function updateCoopMappingFleetUi() {
  const vehicles = state.coopVehicles || {};
  const mapVehicles = state.mappingVehicles || {};
  let anyMapping = false;
  let anyExploring = false;
  let anyOnline = false;

  for (const r of ["diff_drive", "ackermann"]) {
    const vInfo = vehicles[r] || {};
    const mvInfo = mapVehicles[r] || {};
    const pMap = (vInfo.processes && typeof vInfo.processes === "object") ? vInfo.processes : {};
    const procRunning = (target) => {
      const item = Array.isArray(pMap) ? pMap.find((p) => p.target === target) : pMap?.[target];
      return Boolean(item?.running);
    };
    const online = Boolean(vInfo.agent_online || mvInfo.agent_online);
    const mapRun = Boolean(mvInfo.mapping_running ?? procRunning("mapping"));
    const expRun = Boolean(mvInfo.exploration_running ?? procRunning("exploration"));
    if (online) anyOnline = true;
    if (mapRun) anyMapping = true;
    if (expRun) anyExploring = true;

    const badge = document.querySelector(`[data-coop-map-badge="${r}"]`);
    if (badge) {
      badge.textContent = !online ? "离线" : (expRun ? "探索中" : (mapRun ? "建图中" : "在线"));
      badge.className = `coop-badge ${online ? "is-good" : ""}`;
    }
    const mapBtn = document.querySelector(`[data-coop-map-robot="${r}"][data-coop-map-target="mapping"]`);
    if (mapBtn) {
      mapBtn.textContent = mapRun ? "停建图" : "建图";
      mapBtn.classList.toggle("is-running", mapRun);
      mapBtn.disabled = state.coopMappingBusy || !online;
    }
    const expBtn = document.querySelector(`[data-coop-map-robot="${r}"][data-coop-map-target="exploration"]`);
    if (expBtn) {
      expBtn.textContent = expRun ? "停探索" : "探索";
      expBtn.classList.toggle("is-running", expRun);
      expBtn.disabled = state.coopMappingBusy || !online || (!mapRun && !expRun);
    }
  }

  state.mappingRunning = anyMapping;
  state.explorationRunning = anyExploring;
  const allMapBtn = document.getElementById("coopMappingAllToggle");
  if (allMapBtn) {
    allMapBtn.textContent = anyMapping ? "停止双车建图" : "启动双车建图";
    allMapBtn.setAttribute("aria-pressed", String(anyMapping));
    allMapBtn.classList.toggle("active", anyMapping);
    allMapBtn.disabled = state.coopMappingBusy || (!anyOnline && !anyMapping);
  }
  const allExpBtn = document.getElementById("coopExploreAllToggle");
  if (allExpBtn) {
    allExpBtn.textContent = anyExploring ? "停止协同探索" : "启动协同探索";
    allExpBtn.setAttribute("aria-pressed", String(anyExploring));
    allExpBtn.classList.toggle("active", anyExploring);
    allExpBtn.disabled = state.coopMappingBusy || (!anyMapping && !anyExploring);
  }
}

async function runCoopMappingAction(robot, target, action) {
  if (state.coopMappingBusy) return;
  state.coopMappingBusy = true;
  updateCoopMappingFleetUi();
  try {
    const payload = { robot, target, action, planner: "coop" };
    const response = await postJson("/api/coop/process", payload);
    setManagedActionStatus(response.message || (action === "stop" ? "已停止" : "已启动"));
    if (target === "mapping" && action === "stop" && robot === "all") {
      clearMappingSceneState();
    }
    await Promise.all([pollState(), pollMappingState()]);
  } catch (error) {
    setManagedActionStatus(`操作失败: ${error.message}`);
  } finally {
    state.coopMappingBusy = false;
    updateCoopMappingFleetUi();
  }
}

async function postJson(url, payload) {
  if (state.vehicle?.active === "dual" && !payload?.robot &&
    ["/api/teleop", "/api/initialpose", "/api/goal", "/api/navigation/pause",
      "/api/navigation/resume", "/api/navigation/clear"].includes(url)) {
    const robot = (url === "/api/teleop" && state.view === "mapping")
      ? activeMappingRobot()
      : dualView.focus;
    payload = { ...payload, robot };
  }
  const response = await fetchWithTimeout(url, {
    method: "POST",
    headers: jsonRequestHeaders(),
    body: JSON.stringify(payload),
  });
  const data = await response.json();
  if (!response.ok || !data.ok) throw new Error(data.message || response.statusText);
  return data;
}

// --- Live performance meters
// Latency and FPS come from signals the page already produces: the round-trip
// time of lightweight state polls (browser <-> web backend) and the WebGL map
// render loop's animation frames. Both meters smooth recent samples and fall
// back to "--" while unavailable or stale. The factories take an injected
// monotonic clock so their math and lifecycle stay testable.
const LATENCY_SMOOTHING = 0.25;
const LATENCY_STALE_MS = 3000;
const LATENCY_DISPLAY_INTERVAL_MS = 2000;
const FPS_WINDOW_MS = 750;
const FPS_SMOOTHING = 0.4;
const FPS_STALE_MS = 1500;

function createLatencyMeter(options) {
  const config = options || {};
  const now = config.now;
  const staleMs = Number.isFinite(config.staleMs) ? config.staleMs : LATENCY_STALE_MS;
  const smoothing = Number.isFinite(config.smoothing) ? config.smoothing : LATENCY_SMOOTHING;
  const displayIntervalMs = Number.isFinite(config.displayIntervalMs)
    ? config.displayIntervalMs
    : LATENCY_DISPLAY_INTERVAL_MS;
  const onChange = typeof config.onChange === "function" ? config.onChange : function () {};
  let smoothed = null;
  let lastSuccess = null;
  let lastPublishedAt = null;
  let lastPublishedAvailable = false;

  function state() {
    if (smoothed === null || lastSuccess === null || now() - lastSuccess > staleMs) {
      return { text: "--", available: false };
    }
    return { text: `${Math.round(smoothed)} ms`, available: true };
  }

  function publish() {
    const next = state();
    const timestamp = now();
    const availabilityChanged = next.available !== lastPublishedAvailable;
    const intervalElapsed = lastPublishedAt === null || timestamp - lastPublishedAt >= displayIntervalMs;
    if (availabilityChanged || intervalElapsed) {
      onChange(next.text, next.available);
      lastPublishedAt = timestamp;
      lastPublishedAvailable = next.available;
    }
    return next;
  }

  function record(startedAt, ok) {
    if (!ok) {
      lastSuccess = null;
      return publish();
    }
    const elapsed = now() - startedAt;
    if (!Number.isFinite(elapsed) || elapsed < 0) {
      lastSuccess = null;
      return publish();
    }
    smoothed = smoothed === null ? elapsed : smoothed + smoothing * (elapsed - smoothed);
    lastSuccess = now();
    return publish();
  }

  return {
    record,
    refresh: publish,
    text: () => state().text,
    available: () => state().available,
  };
}

function createFpsMeter(options) {
  const config = options || {};
  const now = config.now;
  const windowMs = Number.isFinite(config.windowMs) ? config.windowMs : FPS_WINDOW_MS;
  const staleMs = Number.isFinite(config.staleMs) ? config.staleMs : FPS_STALE_MS;
  const smoothing = Number.isFinite(config.smoothing) ? config.smoothing : FPS_SMOOTHING;
  const onChange = typeof config.onChange === "function" ? config.onChange : function () {};
  let active = false;
  let windowStart = null;
  let windowFrames = 0;
  let smoothed = null;
  let lastFrame = null;

  function state() {
    if (!active || smoothed === null || lastFrame === null || now() - lastFrame > staleMs) {
      return { text: "--", available: false };
    }
    return { text: `${Math.round(smoothed)}`, available: true };
  }

  function publish() {
    const next = state();
    onChange(next.text, next.available);
    return next;
  }

  function setActive(isActive) {
    active = Boolean(isActive);
    if (!active) {
      windowStart = null;
      windowFrames = 0;
      smoothed = null;
      lastFrame = null;
    }
    return publish();
  }

  function markFrame() {
    const timestamp = now();
    active = true;
    if (windowStart === null) {
      windowStart = timestamp;
      windowFrames = 0;
    }
    windowFrames += 1;
    lastFrame = timestamp;
    const elapsed = timestamp - windowStart;
    if (elapsed >= windowMs) {
      const fps = (windowFrames / elapsed) * 1000;
      smoothed = smoothed === null ? fps : smoothed + smoothing * (fps - smoothed);
      windowStart = timestamp;
      windowFrames = 0;
    }
    return publish();
  }

  return {
    markFrame,
    setActive,
    refresh: publish,
    text: () => state().text,
    available: () => state().available,
  };
}
// --- End live performance meters

// --- Live performance indicator UI
function updatePerformancePill(statusId, valueId, text, available, label) {
  const element = document.getElementById(statusId);
  const value = document.getElementById(valueId);
  if (!element || !value) return;
  const live = Boolean(available) && text !== "--";
  value.textContent = live ? text : "--";
  element.classList.toggle("is-idle", !live);
  element.setAttribute("aria-label", live ? `${label} ${text}` : `${label} unavailable`);
}

function updateLatencyIndicator(text, available) {
  updatePerformancePill("latencyStatus", "latencyValue", text, available, "Backend latency");
}

function updateFpsIndicator(text, available) {
  updatePerformancePill("fpsStatus", "fpsValue", text, available, "Map frame rate");
}
// --- End live performance indicator UI

const latencyMeter = createLatencyMeter({
  now: () => performance.now(),
  displayIntervalMs: LATENCY_DISPLAY_INTERVAL_MS,
  onChange: updateLatencyIndicator,
});
const fpsMeter = createFpsMeter({
  now: () => performance.now(),
  onChange: updateFpsIndicator,
});

// Time an existing frequent lightweight poll so the latency pill reflects the
// real browser -> web backend HTTP round trip (request send through response
// headers). HTTP and network failures are recorded so the pill falls back to
// "--" instead of showing a stale value.
async function timedGetJson(url) {
  const startedAt = performance.now();
  let sampled = false;
  try {
    const response = await fetchWithTimeout(url, { cache: "no-store" });
    sampled = true;
    latencyMeter.record(startedAt, response.ok);
    if (!response.ok) throw new Error(`${response.status} ${response.statusText}`);
    return await response.json();
  } catch (error) {
    // Network/abort failures never produced a response, so sample them here.
    if (!sampled) latencyMeter.record(startedAt, false);
    throw error;
  }
}

function refreshPerformanceIndicators() {
  latencyMeter.refresh();
  fpsMeter.refresh();
}

function viewerSessionId() {
  let viewerId = sessionStorage.getItem(VIEWER_SESSION_KEY);
  if (viewerId) return viewerId;
  if (window.crypto && window.crypto.randomUUID) {
    viewerId = window.crypto.randomUUID();
  } else {
    viewerId = `${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`;
  }
  sessionStorage.setItem(VIEWER_SESSION_KEY, viewerId);
  return viewerId;
}

function updateViewerCount(count) {
  const element = document.getElementById("viewerCount");
  if (!element) return;
  const viewers = Number.isFinite(count) ? Math.max(0, Math.round(count)) : 0;
  element.textContent = `${viewers} watching`;
}

async function heartbeatViewer() {
  try {
    const data = await postJson("/api/viewer", { viewer_id: viewerSessionId() });
    updateViewerCount(data.viewers);
  } catch (_error) {
    updateViewerCount(0);
  }
}

let lastRenderWidth = 0;
let lastRenderHeight = 0;

function resizeAll() {
  // clientWidth/clientHeight are the untransformed layout box. The viewport's
  // fade animates a scale, so the bounding rect changes every frame even when
  // the layout does not; measuring it would rebuild the drawing buffer for the
  // whole fade. The compositor scales the buffer instead, which is what the
  // transform is for.
  const width = Math.max(1, mapCanvas3d.clientWidth);
  const height = Math.max(1, mapCanvas3d.clientHeight);
  if (width === lastRenderWidth && height === lastRenderHeight) {
    return false;
  }
  lastRenderWidth = width;
  lastRenderHeight = height;
  renderer.setSize(width, height, false);
  perspectiveCamera.aspect = width / height;
  perspectiveCamera.updateProjectionMatrix();
  return true;
}

function updateCamera() {
  const { yaw, pitch, distance, target, ortho } = state.camera;
  if (ortho) {
    const aspect = (lastRenderWidth > 0 && lastRenderHeight > 0)
      ? lastRenderWidth / lastRenderHeight
      : (perspectiveCamera.aspect || 1);
    const halfH = Math.max(1, distance * CAMERA_HALF_FOV_TAN);
    const halfW = halfH * aspect;
    orthoCamera.left = -halfW;
    orthoCamera.right = halfW;
    orthoCamera.top = halfH;
    orthoCamera.bottom = -halfH;
    orthoCamera.updateProjectionMatrix();
    orthoCamera.position.set(target.x, target.y + Math.max(200, distance * 2), target.z);
    orthoCamera.up.set(-Math.cos(yaw), 0, -Math.sin(yaw));
    orthoCamera.lookAt(target);
    orthoCamera.updateMatrixWorld();
    return;
  }
  const cp = Math.cos(pitch);
  perspectiveCamera.up.set(0, 1, 0);
  perspectiveCamera.position.set(
    target.x + Math.cos(yaw) * cp * distance,
    target.y + Math.sin(pitch) * distance,
    target.z + Math.sin(yaw) * cp * distance,
  );
  perspectiveCamera.lookAt(target);
  perspectiveCamera.updateMatrixWorld();
}

let mapRenderFrame = null;

function mapViewActive() {
  return state.view === "3d" || state.view === "mapping";
}

// During the 650ms grid slide the canvas CSS box changes every frame while
// noteLayoutResize deliberately defers observer/window notifications. Re-sync
// the cached drawing buffer so the old buffer is never stretched, then let
// render() update the camera and draw in the same animation frame before paint.
// Gated to a live grid-expecting transition in a visible map view; joystick and
// HUD stay settle-only, and reduced motion keeps the next-frame settle path.
// resizeAll() remains the only renderer.setSize call site.
function syncMapViewportDuringGridTransition() {
  if (!pageTransition.active || !pageTransition.expectsGrid) return false;
  if (!mapViewActive() || glassMotionReduced()) return false;
  resizeAll();
  return true;
}

function render() {
  if (mapRenderFrame !== null) {
    cancelAnimationFrame(mapRenderFrame);
    mapRenderFrame = null;
  }
  if (document.hidden) return;
  const gridMoving = syncMapViewportDuringGridTransition();
  updateCamera();
  renderer.render(scene, activeCamera());
  if (mapViewActive()) {
    fpsMeter.markFrame();
    if (gridMoving) mapRenderFrame = requestAnimationFrame(render);
  }
}

// Collapse changes that arrive before paint into a single draw.
function ensureMapRenderLoop() {
  if (mapRenderFrame === null && mapViewActive() && !document.hidden) {
    fpsMeter.setActive(true);
    mapRenderFrame = requestAnimationFrame(render);
  }
}

function pauseMapRenderLoop() {
  fpsMeter.setActive(false);
  if (mapRenderFrame !== null) {
    cancelAnimationFrame(mapRenderFrame);
    mapRenderFrame = null;
  }
}

function canvasPoint(event) {
  const rect = mapCanvas3d.getBoundingClientRect();
  return {
    x: event.clientX - rect.left,
    y: event.clientY - rect.top,
    button: event.button,
  };
}

function touchGesture() {
  const touches = Array.from(state.pointer.touches.values());
  if (touches.length < 2) return null;
  const first = touches[0];
  const second = touches[1];
  const center = { x: (first.x + second.x) / 2, y: (first.y + second.y) / 2 };
  const distance = Math.hypot(second.x - first.x, second.y - first.y);
  return { center, distance };
}

function setMapPickRay(event) {
  const rect = mapCanvas3d.getBoundingClientRect();
  pointerNdc.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
  pointerNdc.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
  raycaster.setFromCamera(pointerNdc, activeCamera());
}

function groundIntersection(event, height = 0) {
  setMapPickRay(event);
  groundPlane.constant = -height;
  const hit = new THREE.Vector3();
  return raycaster.ray.intersectPlane(groundPlane, hit) ? hit : null;
}

function raycastPickPoint(objects, recursive = false) {
  if (!objects || !objects.length) return null;
  const hits = raycaster.intersectObjects(objects, recursive);
  if (!hits.length) return null;
  const hit = hits[0];
  if (hit.object.isPoints && hit.index !== undefined) {
    const point = new THREE.Vector3().fromBufferAttribute(
      hit.object.geometry.getAttribute("position"), hit.index);
    return hit.object.localToWorld(point);
  }
  const result = hit.point.clone();
  const offsetY = Number(hit.object.userData?.pickOffsetY);
  if (Number.isFinite(offsetY) && offsetY !== 0) {
    result.y -= offsetY;
  }
  return result;
}

// Unified 3D picking prefers the continuous 3D grid terrain mesh (live topic or
// offline GridMapMesh.wcb1) so picked (x, y, z) matches the planner's terrain
// surface across slopes and multi-level decks, falling back to ground cloud and
// simulation floor planes only when no grid terrain is hit.
function goalSurfaceIntersection(event) {
  setMapPickRay(event);
  const gridObj = activeSingleGridTerrainObject();
  if (gridObj) {
    const gridHit = raycastPickPoint([gridObj], false);
    if (gridHit) return gridHit;
  }
  const fallbackObjects = [];
  if (LAYERS.mapground?.enabled && LAYERS.mapground.object) {
    fallbackObjects.push(LAYERS.mapground.object);
  }
  if (showSingleSimScene && singleSimSceneGroup.visible && singleSimScene?.floorMeshes?.length) {
    fallbackObjects.push(...singleSimScene.floorMeshes);
  }
  return raycastPickPoint(fallbackObjects, false);
}

function initialPoseSurfaceIntersection(event) {
  setMapPickRay(event);
  const gridObj = activeSingleGridTerrainObject();
  if (gridObj) {
    const gridHit = raycastPickPoint([gridObj], false);
    if (gridHit) return gridHit;
  }
  const fallbackPrimary = [];
  if (LAYERS.mapground?.enabled && LAYERS.mapground.object) {
    fallbackPrimary.push(LAYERS.mapground.object);
  }
  if (showSingleSimScene && singleSimSceneGroup.visible && singleSimScene?.floorMeshes?.length) {
    fallbackPrimary.push(...singleSimScene.floorMeshes);
  }
  const primaryHit = raycastPickPoint(fallbackPrimary, false);
  if (primaryHit) return primaryHit;
  const fallbackClouds = ["global_map", "mapcloud"]
    .map((name) => LAYERS[name])
    .filter((layer) => layer?.enabled && layer.object)
    .map((layer) => layer.object);
  return raycastPickPoint(fallbackClouds, false);
}

function selectionIntersection(event) {
  if (state.vehicle?.active === "dual") {
    setMapPickRay(event);
    const tiers = dualView.pickTiers || [];
    for (const objects of tiers) {
      const hit = raycastPickPoint(objects, true);
      if (hit) return hit;
    }
    return groundIntersection(event, 0);
  }
  if (state.mode === "initial") return initialPoseSurfaceIntersection(event);
  if (state.mode === "goal") return goalSurfaceIntersection(event);
  return null;
}

function setSelectionFromPoint(point, yaw = 0) {
  const pose = threeToRos(point);
  state.selection = { x: pose.x, y: pose.y, z: pose.z, yaw };
  updateSelectionDisplay();
  updateTargetMarkers();
}

function panCameraByScreenDelta(dx, dy) {
  const cam = activeCamera();
  const scale = state.camera.ortho && lastRenderHeight > 0
    ? (2 * state.camera.distance * CAMERA_HALF_FOV_TAN) / lastRenderHeight
    : state.camera.distance * 0.0018;
  const right = new THREE.Vector3().setFromMatrixColumn(cam.matrix, 0);
  const up = new THREE.Vector3().setFromMatrixColumn(cam.matrix, 1);
  state.camera.target.addScaledVector(right, -dx * scale);
  state.camera.target.addScaledVector(up, dy * scale);
  ensureMapRenderLoop();
}

function rotateCameraByScreenDelta(dx, dy) {
  state.camera.yaw += dx * 0.006;
  if (!state.camera.ortho) {
    state.camera.pitch = Math.max(0.18, Math.min(1.38, state.camera.pitch + dy * 0.006));
  }
  ensureMapRenderLoop();
}

function handleTouchPanZoom(event) {
  state.pointer.touches.set(event.pointerId, canvasPoint(event));
  const gesture = touchGesture();
  if (!gesture) return;
  if (!state.pointer.touchStart) {
    state.pointer.touchStart = { ...gesture, cameraDistance: state.camera.distance };
    return;
  }
  const startDistance = Math.max(1, state.pointer.touchStart.distance);
  const zoomRatio = startDistance / Math.max(1, gesture.distance);
  state.camera.distance = Math.max(5, Math.min(280, state.pointer.touchStart.cameraDistance * zoomRatio));
  const dx = gesture.center.x - state.pointer.touchStart.center.x;
  const dy = gesture.center.y - state.pointer.touchStart.center.y;
  panCameraByScreenDelta(dx, dy);
  state.pointer.touchStart = { ...gesture, cameraDistance: state.camera.distance };
}

// --- Height colour palette
// RViz-style axis-Z colouring over the current cloud's finite ROS-z min/max.
// The low band is deliberately compressed: 0-1.5% of the normalized range is
// blue, saturated yellow arrives by 3%, then orange/red and finally magenta.
// That makes small relative height changes just above the lowest displayed
// points decisively warm instead of another shade of blue.  "Low" refers only
// to this cloud's height range; it is not a terrain/ground estimate.
// Stops are [normalized z, red, green, blue] and are module-level so the
// per-point path allocates only the final RGB buffer.
const HEIGHT_COLOR_STOPS = [
  [0.000, 0.00, 0.15, 1.00], // low-height blue band
  [0.015, 0.00, 0.30, 1.00], // end of the blue band
  [0.030, 1.00, 1.00, 0.00], // saturated yellow by 3%
  [0.200, 1.00, 0.55, 0.00], // orange
  [0.450, 1.00, 0.10, 0.00], // red-orange
  [0.750, 1.00, 0.00, 0.35], // red-magenta
  [1.000, 1.00, 0.00, 1.00], // high magenta
];

function writeHeightColor(target, offset, height, minHeight, maxHeight) {
  // A cloud with no finite height span still needs a valid colour.  Use the
  // low-band blue as a deterministic fallback; it does not imply that the
  // points are actually on the ground.
  let ratio = 0;
  if (Number.isFinite(height) && Number.isFinite(minHeight) && maxHeight > minHeight) {
    ratio = (height - minHeight) / (maxHeight - minHeight);
    ratio = Math.max(0, Math.min(1, ratio));
  }
  let index = 0;
  while (index < HEIGHT_COLOR_STOPS.length - 2 && ratio > HEIGHT_COLOR_STOPS[index + 1][0]) {
    index += 1;
  }
  const low = HEIGHT_COLOR_STOPS[index];
  const high = HEIGHT_COLOR_STOPS[index + 1];
  const mix = (ratio - low[0]) / (high[0] - low[0]);
  target[offset] = low[1] + (high[1] - low[1]) * mix;
  target[offset + 1] = low[2] + (high[2] - low[2]) * mix;
  target[offset + 2] = low[3] + (high[3] - low[3]) * mix;
}
// --- End height colour palette

function makePointCloud(points, color, options = {}) {
  const geometry = new THREE.BufferGeometry();
  // The binary endpoint delivers one flat float32 array per attribute; nested
  // triples are still accepted for JSON responses and tests.
  const flat =
    ArrayBuffer.isView(points) ||
    (Array.isArray(points) && points.length > 0 && typeof points[0] === "number");
  const count = flat ? points.length / 3 : points.length;
  const positions = new Float32Array(count * 3);
  const heightColored = !options.flatColor;
  let minHeight = Infinity;
  let maxHeight = -Infinity;
  const heightAt = (index) => (flat ? points[index * 3 + 2] : points[index][2]);
  const xAt = (index) => (flat ? points[index * 3] : points[index][0]);
  const yAt = (index) => (flat ? points[index * 3 + 1] : points[index][1]);
  for (let index = 0; index < count; index += 1) {
    const rawHeight = heightAt(index);
    const finiteHeight = Number.isFinite(rawHeight);
    if (heightColored && finiteHeight) {
      if (rawHeight < minHeight) minHeight = rawHeight;
      if (rawHeight > maxHeight) maxHeight = rawHeight;
    }
    const offset = index * 3;
    positions[offset] = xAt(index);
    positions[offset + 1] = finiteHeight ? rawHeight : 0;
    positions[offset + 2] = -yAt(index);
  }
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  const useVertexColors = heightColored && count > 0;
  if (useVertexColors) {
    const colors = new Float32Array(count * 3);
    for (let index = 0; index < count; index += 1) {
      writeHeightColor(colors, index * 3, heightAt(index), minHeight, maxHeight);
    }
    geometry.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  }
  const pointSize = Number.isFinite(options.pointSize) ? options.pointSize : 2;
  const opacity = Number.isFinite(options.opacity) ? options.opacity : 0.86;
  return new THREE.Points(
    geometry,
    new THREE.PointsMaterial({
      color: heightColored ? 0xffffff : color,
      size: pointSize,
      sizeAttenuation: false,
      transparent: true,
      opacity,
      vertexColors: useVertexColors,
    }),
  );
}

function makeTerrainMesh(points, colors, color) {
  const geometry = new THREE.BufferGeometry();
  // The backend sends one flat float array per attribute, which parses and
  // uploads without allocating one JS array per vertex.  Nested triples are
  // still accepted for older cached bodies.
  const flatPoints =
    (Array.isArray(points) || ArrayBuffer.isView(points)) &&
    points.length > 0 &&
    typeof points[0] === "number";
  const vertexCount = flatPoints ? points.length / 3 : points.length;
  const positions = new Float32Array(vertexCount * 3);
  if (flatPoints) {
    for (let index = 0; index < points.length; index += 3) {
      positions[index] = points[index];
      positions[index + 1] = points[index + 2];
      positions[index + 2] = -points[index + 1];
    }
  } else {
    for (let index = 0; index < vertexCount; index += 1) {
      const point = points[index];
      const p = rosToThree(point[0], point[1], point[2]);
      positions[index * 3] = p.x;
      positions[index * 3 + 1] = p.y;
      positions[index * 3 + 2] = p.z;
    }
  }
  geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  // One RGB triple per vertex; a mismatched or missing colour buffer falls
  // back to the flat layer colour instead of misaligning arrays.
  const flatColors =
    (Array.isArray(colors) || ArrayBuffer.isView(colors)) &&
    colors.length > 0 &&
    typeof colors[0] === "number";
  const colorLength = flatColors ? colors.length / 3 : colors ? colors.length : 0;
  const useVertexColors =
    (Array.isArray(colors) || ArrayBuffer.isView(colors)) && vertexCount > 0 && colorLength === vertexCount;
  if (useVertexColors) {
    let vertexColors;
    if (flatColors) {
      vertexColors = Float32Array.from(colors);
    } else {
      vertexColors = new Float32Array(vertexCount * 3);
      for (let index = 0; index < vertexCount; index += 1) {
        const value = colors[index];
        vertexColors[index * 3] = value[0];
        vertexColors[index * 3 + 1] = value[1];
        vertexColors[index * 3 + 2] = value[2];
      }
    }
    geometry.setAttribute("color", new THREE.BufferAttribute(vertexColors, 3));
  }
  geometry.computeBoundingSphere();
  return new THREE.Mesh(
    geometry,
    new THREE.MeshBasicMaterial({
      color: useVertexColors ? 0xffffff : color,
      vertexColors: useVertexColors,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.72,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -1,
    }),
  );
}


// Point clouds and path meshes own the GPU buffers created for them.  Release
// those resources when a refresh replaces the object.  Markers use a separate
// ownership path because THREE r160 ArrowHelper shares its line/cone geometry
// module-wide; that geometry must never be disposed per marker.
function disposeObjectResources(object) {
  if (!object) return;
  if (object.geometry && typeof object.geometry.dispose === "function") {
    object.geometry.dispose();
  }
  const materials = Array.isArray(object.material)
    ? object.material
    : object.material ? [object.material] : [];
  materials.forEach((material) => {
    if (material && typeof material.dispose === "function") material.dispose();
  });
}

function disposeGroupResources(group) {
  while (group.children.length) {
    const object = group.children[0];
    group.remove(object);
    disposeObjectResources(object);
  }
}

function updateLayerObject(name) {
  const layer = LAYERS[name];
  if (layer.object) {
    layerGroup.remove(layer.object);
    disposeObjectResources(layer.object);
  }
  layer.object =
    layer.format === "triangles"
      ? makeTerrainMesh(layer.points3d, layer.colors, layer.color)
      : makePointCloud(layer.points3d, layer.color, layer);
  if (name === "grid_terrain_ackermann" && layer.object) {
    layer.object.position.y = 0.015;
  }
  layer.object.visible = layer.enabled;
  layerGroup.add(layer.object);
  if (name === "grid_terrain") {
    applySingleOfflineGridVisibility();
  }
  ensureMapRenderLoop();
}

function updateMappingLayerObject(name) {
  const layer = MAPPING_LAYERS[name];
  if (layer.object) {
    mappingLayerGroup.remove(layer.object);
    disposeObjectResources(layer.object);
  }
  layer.object =
    layer.format === "triangles"
      ? makeTerrainMesh(layer.points3d, layer.colors, layer.color)
      : makePointCloud(layer.points3d, layer.color, layer);
  if (name === "grid_terrain_ackermann" && layer.object) {
    layer.object.position.y = 0.015;
  }
  layer.object.visible = layer.enabled;
  mappingLayerGroup.add(layer.object);
  ensureMapRenderLoop();
}

function clearNavigationSceneState() {
  refreshController.invalidatePaths();
  state.paths = {};
  state.activeGoal = null;
  state.lastGoal = null;
  state.hideCompletedPaths = true;
  updatePaths();
  updateTargetPoseDisplay();
  updateTargetMarkers();
}

// mapcloud/mapground/obstacles are published by the navigation process; clear
// them immediately on navigation stop instead of waiting for the next poll to
// pull the now-empty backend cache.  global_map/local_map are
// localization-owned and stay until localization itself restarts.
function clearNavigationLayers() {
  ["mapcloud", "mapground", "obstacles", "grid_terrain", "gpu_ground"].forEach((name) => {
    LAYERS[name].points3d = [];
    if (Array.isArray(LAYERS[name].colors)) LAYERS[name].colors = [];
    LAYERS[name].lastFetch3d = 0;
    LAYERS[name].staticLoaded = false;
    updateLayerObject(name);
  });
  refreshController.invalidateNavigationLayers([
    "mapcloud",
    "mapground",
    "obstacles",
    "grid_terrain",
    "gpu_ground",
  ]);
}

// A real map selection/loading-mode change or localization runtime change makes
// every navigation cloud stale.  Keep the UI responsive but wait for fresh
// nonempty static clouds instead of showing the previous map's points.
function invalidateNavigationMapCaches() {
  Object.keys(LAYERS).forEach((name) => {
    LAYERS[name].points3d = [];
    if (Array.isArray(LAYERS[name].colors)) LAYERS[name].colors = [];
    LAYERS[name].lastFetch3d = 0;
    LAYERS[name].staticLoaded = false;
    updateLayerObject(name);
  });
  refreshController.invalidateNavigationLayers();
}

function clearMappingSceneState() {
  Object.keys(MAPPING_LAYERS).forEach((name) => {
    MAPPING_LAYERS[name].points3d = [];
    if (Array.isArray(MAPPING_LAYERS[name].colors)) MAPPING_LAYERS[name].colors = [];
    MAPPING_LAYERS[name].lastFetch3d = 0;
    updateMappingLayerObject(name);
  });
  refreshController.invalidateMappingState();
  state.mappingPath = [];
  state.mappingExtraPaths = {};
  state.mappingOdom = null;
  state.mappingVehicles = null;
  state.coopExploreMarkers = [];
  updateMappingPath();
  updateMappingExplorationPaths();
  updateMappingPose(null);
  clearGroup(mappingVehicleGroup);
  disposeGroupResources(mappingCoopFrontierGroup);
  ensureMapRenderLoop();
}

function clearMapSceneState() {
  if (state.mapSceneCleared) return;
  Object.keys(LAYERS).forEach((name) => {
    LAYERS[name].points3d = [];
    if (Array.isArray(LAYERS[name].colors)) LAYERS[name].colors = [];
    LAYERS[name].lastFetch3d = 0;
    LAYERS[name].staticLoaded = false;
    updateLayerObject(name);
  });
  refreshController.invalidateNavigationLayers();
  state.odom = null;
  state.selection = null;
  clearNavigationSceneState();
  updateVehicleMarker();
  updateSelectionDisplay();
  state.mapSceneCleared = true;
}

function mapSourcesAreWaiting(layers) {
  return Object.keys(LAYERS).every((name) => {
    const summary = layers[name];
    return summary && summary.status === "waiting" && !summary.count;
  });
}

// Markers are persistent slots: an odometry/frame update only moves the
// existing Group and turns its ArrowHelper.  Rebuilding a Group, ArrowHelper
// and TorusGeometry for every pose update leaked one torus per frame.
function disposeMarkerResources(marker) {
  const owned = marker && marker.userData && marker.userData.markerOwnedResources;
  if (!owned) return;
  owned.forEach((resource) => {
    if (resource && typeof resource.dispose === "function") resource.dispose();
  });
  marker.userData.markerOwnedResources = [];
}

function clearGroup(group) {
  while (group.children.length) {
    const object = group.children[0];
    group.remove(object);
    disposeMarkerResources(object);
  }
  const slots = group.userData.markerSlots;
  if (slots) Object.keys(slots).forEach((key) => delete slots[key]);
}

function markerPoseIsFinite(pose) {
  return !!pose && Number.isFinite(Number(pose.x)) && Number.isFinite(Number(pose.y));
}

function updateMarkerSlot(group, key, factory, pose, heightOffset = 0.1) {
  const slots =
    group.userData.markerSlots ||
    (group.userData.markerSlots = Object.create(null));
  if (!markerPoseIsFinite(pose)) {
    if (slots[key]?.visible) {
      slots[key].visible = false;
      ensureMapRenderLoop();
    }
    return;
  }
  let marker = slots[key];
  if (!marker) {
    marker = factory();
    slots[key] = marker;
    group.add(marker);
  }
  const x = Number(pose.x);
  const y = Number(pose.y);
  const z = Number.isFinite(Number(pose.z)) ? Number(pose.z) : 0;
  const yaw = Number.isFinite(Number(pose.yaw)) ? Number(pose.yaw) : 0;
  marker.position.copy(rosToThree(x, y, z + heightOffset));
  const direction =
    marker.userData.markerDirection ||
    (marker.userData.markerDirection = new THREE.Vector3());
  const attitude = rosPoseQuaternion(pose);
  if (attitude) {
    // The marker group carries the full body attitude, so local vectors stay
    // body-forward and pitch/roll/yaw tilt the whole mesh or arrow together.
    marker.quaternion.set(attitude.x, attitude.y, attitude.z, attitude.w);
    direction.set(1, 0, 0);
  } else if (marker.userData.markerBodyRotatesYaw) {
    marker.quaternion.set(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));
    direction.set(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();
  } else {
    marker.quaternion.set(0, 0, 0, 1);
    direction.set(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();
  }
  if (marker.userData.markerArrow) {
    marker.userData.markerArrow.setDirection(direction);
  }
  marker.visible = true;
  ensureMapRenderLoop();
}

function makeArrowMarker(pose, color) {
  const group = new THREE.Group();
  group.position.copy(rosToThree(pose.x, pose.y, (pose.z || 0) + 0.1));
  const yaw = pose.yaw || 0;
  const dir = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw)).normalize();
  const arrow = new THREE.ArrowHelper(
    dir,
    new THREE.Vector3(0, 0.15, 0),
    3.2,
    color,
    0.9,
    0.45,
  );
  group.add(arrow);
  const ringGeometry = new THREE.TorusGeometry(0.9, 0.035, 10, 48);
  const ringMaterial = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: 0.9,
  });
  const ring = new THREE.Mesh(ringGeometry, ringMaterial);
  ring.rotation.x = Math.PI / 2;
  group.add(ring);
  // ArrowHelper's line/cone geometries are module-shared in THREE r160.  Own
  // the ring and the per-helper materials, never the shared arrow geometries.
  group.userData.markerArrow = arrow;
  group.userData.markerDirection = dir;
  group.userData.markerOwnedResources = [
    ringGeometry,
    ringMaterial,
    arrow.line && arrow.line.material,
    arrow.cone && arrow.cone.material,
  ].filter(Boolean);
  return group;
}

function makeRoundedRectShape(length, width, radius) {
  const halfL = length / 2;
  const halfW = width / 2;
  const r = Math.max(0.001, Math.min(radius, halfL - 0.001, halfW - 0.001));
  const shape = new THREE.Shape();
  shape.moveTo(-halfL + r, -halfW);
  shape.lineTo(halfL - r, -halfW);
  shape.absarc(halfL - r, -halfW + r, r, -Math.PI / 2, 0, false);
  shape.lineTo(halfL, halfW - r);
  shape.absarc(halfL - r, halfW - r, r, 0, Math.PI / 2, false);
  shape.lineTo(-halfL + r, halfW);
  shape.absarc(-halfL + r, halfW - r, r, Math.PI / 2, Math.PI, false);
  shape.lineTo(-halfL, -halfW + r);
  shape.absarc(-halfL + r, -halfW + r, r, Math.PI, Math.PI * 1.5, false);
  return shape;
}

function makeExtrudedShellGeometry(length, width, height, radius, bevel = 0.008) {
  const shape = makeRoundedRectShape(length, width, radius);
  const geometry = new THREE.ExtrudeGeometry(shape, {
    depth: height,
    bevelEnabled: bevel > 0,
    bevelThickness: bevel,
    bevelSize: bevel,
    bevelSegments: 2,
    curveSegments: 16,
  });
  geometry.rotateX(-Math.PI / 2);
  return geometry;
}

function makeDiffDriveVehicleMarker(pose, color = 0x32d74b) {
  const group = new THREE.Group();
  const baseLinkHeight = 0.0;
  const px = Number.isFinite(Number(pose && pose.x)) ? Number(pose.x) : 0;
  const py = Number.isFinite(Number(pose && pose.y)) ? Number(pose.y) : 0;
  const pz = Number.isFinite(Number(pose && pose.z)) ? Number(pose.z) : 0;
  const yaw = Number.isFinite(Number(pose && pose.yaw)) ? Number(pose.yaw) : 0;
  group.position.copy(rosToThree(px, py, pz));
  group.quaternion.set(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));

  const ownedResources = [];
  const ownGeo = (geometry) => {
    ownedResources.push(geometry);
    return geometry;
  };
  const ownMat = (material) => {
    ownedResources.push(material);
    return material;
  };
  const addPart = (geometry, material, x, y, z, rx = 0, ry = 0, rz = 0) => {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(x, y - baseLinkHeight, z);
    mesh.rotation.x = rx;
    mesh.rotation.y = ry;
    mesh.rotation.z = rz;
    group.add(mesh);
    return mesh;
  };

  const skirtMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x1b222c, roughness: 0.78, metalness: 0.2 }),
  );
  const shellMaterial = ownMat(
    new THREE.MeshStandardMaterial({
      color: 0xe2eaf2,
      roughness: 0.34,
      metalness: 0.3,
      emissive: 0x162230,
    }),
  );
  const topCoverMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x2f3b4d, roughness: 0.45, metalness: 0.4 }),
  );
  const beltMaterial = ownMat(new THREE.MeshBasicMaterial({ color }));
  const tireMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x181d24, roughness: 0.85 }),
  );
  const hubMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.65, roughness: 0.3 }),
  );
  const casterMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7, metalness: 0.3 }),
  );
  const rackMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x3b4656, roughness: 0.5, metalness: 0.45 }),
  );
  const lidarHousingMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.5 }),
  );
  const lidarRingMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0x38bdf8 }));
  const headlightMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0xe0f7ff }));
  const taillightMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0xff453a }));
  const ringMaterial = ownMat(
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.55 }),
  );

  // DT01 Pro rounded differential AMR silhouette: skirt (45mm ground clearance), main shell, glowing belt, top cover.
  addPart(ownGeo(makeExtrudedShellGeometry(0.73, 0.454, 0.04, 0.14, 0.004)), skirtMaterial, 0, 0.045, 0);
  addPart(ownGeo(makeExtrudedShellGeometry(0.72, 0.442, 0.13, 0.135, 0.008)), shellMaterial, 0, 0.095, 0);
  addPart(ownGeo(makeExtrudedShellGeometry(0.728, 0.45, 0.036, 0.138, 0.002)), beltMaterial, 0, 0.225, 0);
  addPart(ownGeo(makeExtrudedShellGeometry(0.70, 0.43, 0.055, 0.128, 0.008)), topCoverMaterial, 0, 0.261, 0);

  // Two central differential drive wheels + metallic hubs.
  const driveTireGeo = ownGeo(new THREE.CylinderGeometry(0.095, 0.095, 0.055, 22));
  const driveHubGeo = ownGeo(new THREE.CylinderGeometry(0.052, 0.052, 0.062, 16));
  for (const wz of [-0.24, 0.24]) {
    addPart(driveTireGeo, tireMaterial, 0, 0.095, wz, Math.PI / 2, 0, 0);
    addPart(driveHubGeo, hubMaterial, 0, 0.095, wz, Math.PI / 2, 0, 0);
  }

  // Four small corner caster wheels.
  const casterGeo = ownGeo(new THREE.CylinderGeometry(0.042, 0.042, 0.028, 14));
  for (const cx of [-0.23, 0.23]) {
    for (const cz of [-0.145, 0.145]) {
      addPart(casterGeo, casterMaterial, cx, 0.042, cz, Math.PI / 2, 0, 0);
    }
  }

  // Front LED visor strip and rear red status bar.
  addPart(ownGeo(new THREE.BoxGeometry(0.03, 0.036, 0.22)), headlightMaterial, 0.362, 0.165, 0);
  addPart(ownGeo(new THREE.BoxGeometry(0.028, 0.032, 0.18)), taillightMaterial, -0.362, 0.165, 0);

  // Compact 4-post sensor rack + top plate + Hesai LiDAR head (0.46m above ground).
  const postGeo = ownGeo(new THREE.BoxGeometry(0.018, 0.10, 0.018));
  for (const rx of [-0.085, 0.085]) {
    for (const rz of [-0.085, 0.085]) {
      addPart(postGeo, rackMaterial, rx, 0.365, rz);
    }
  }
  addPart(ownGeo(new THREE.BoxGeometry(0.22, 0.014, 0.20)), rackMaterial, 0, 0.415, 0);
  addPart(ownGeo(new THREE.CylinderGeometry(0.072, 0.072, 0.088, 20)), lidarHousingMaterial, 0.01, 0.46, 0);
  addPart(ownGeo(new THREE.CylinderGeometry(0.075, 0.075, 0.028, 20)), lidarRingMaterial, 0.01, 0.46, 0);

  // Tighter differential ground footprint ring.
  addPart(
    ownGeo(new THREE.TorusGeometry(0.54, 0.026, 10, 48)),
    ringMaterial,
    0,
    0.008,
    0,
    Math.PI / 2,
    0,
    0,
  );

  group.userData.vehicleType = "diff_drive";
  group.userData.markerBodyRotatesYaw = true;
  group.userData.markerDirection = new THREE.Vector3(
    Math.cos(yaw),
    0,
    -Math.sin(yaw),
  ).normalize();
  group.userData.markerOwnedResources = ownedResources;
  return group;
}

function makeVehicleMarker(pose, color = 0x32d74b, vehicleType = "ackermann") {
  if (vehicleType === "diff_drive" || vehicleType === "differential") {
    return makeDiffDriveVehicleMarker(pose, color);
  }
  const group = new THREE.Group();
  const baseLinkHeight = 0.296;
  const px = Number.isFinite(Number(pose && pose.x)) ? Number(pose.x) : 0;
  const py = Number.isFinite(Number(pose && pose.y)) ? Number(pose.y) : 0;
  const pz = Number.isFinite(Number(pose && pose.z)) ? Number(pose.z) : 0;
  const yaw = Number.isFinite(Number(pose && pose.yaw)) ? Number(pose.yaw) : 0;
  group.position.copy(rosToThree(px, py, pz));
  group.quaternion.set(0, Math.sin(yaw / 2), 0, Math.cos(yaw / 2));

  const ownedResources = [];
  const ownGeo = (geometry) => {
    ownedResources.push(geometry);
    return geometry;
  };
  const ownMat = (material) => {
    ownedResources.push(material);
    return material;
  };
  const addPart = (geometry, material, x, y, z, rx = 0, ry = 0, rz = 0) => {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(x, y - baseLinkHeight, z);
    mesh.rotation.x = rx;
    mesh.rotation.y = ry;
    mesh.rotation.z = rz;
    group.add(mesh);
    return mesh;
  };

  const chassisMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x2b3340, roughness: 0.6, metalness: 0.4 }),
  );
  const hullMaterial = ownMat(
    new THREE.MeshStandardMaterial({
      color: 0xd8e2ee,
      roughness: 0.35,
      metalness: 0.35,
      emissive: 0x162230,
    }),
  );
  const bumperMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x253041, roughness: 0.5, metalness: 0.4 }),
  );
  const deckMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x2d3748, roughness: 0.45, metalness: 0.4 }),
  );
  const accentMaterial = ownMat(new THREE.MeshBasicMaterial({ color }));
  const tireMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x1b2028, roughness: 0.85 }),
  );
  const hubMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.6 }),
  );
  const mastMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x3b4656, roughness: 0.5, metalness: 0.4 }),
  );
  const lidarHousingMaterial = ownMat(
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.5 }),
  );
  const lidarRingMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0x38bdf8 }));
  const headlightMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0xe0f7ff }));
  const taillightMaterial = ownMat(new THREE.MeshBasicMaterial({ color: 0xff453a }));
  const ringMaterial = ownMat(
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.55 }),
  );

  // Lower chassis frame, main hull, front nose, upper deck, and accent trim.
  addPart(ownGeo(new THREE.BoxGeometry(0.84, 0.08, 0.44)), chassisMaterial, 0, 0.16, 0);
  addPart(ownGeo(new THREE.BoxGeometry(0.94, 0.20, 0.52)), hullMaterial, 0.02, 0.30, 0);
  addPart(ownGeo(new THREE.BoxGeometry(0.20, 0.12, 0.48)), bumperMaterial, 0.50, 0.25, 0);
  addPart(ownGeo(new THREE.BoxGeometry(0.54, 0.14, 0.44)), deckMaterial, -0.06, 0.46, 0);
  addPart(ownGeo(new THREE.BoxGeometry(0.56, 0.035, 0.46)), accentMaterial, -0.06, 0.395, 0);

  // Four Ackermann wheels sharing one tire geometry and one hub geometry.
  const tireGeometry = ownGeo(new THREE.CylinderGeometry(0.16, 0.16, 0.11, 20));
  const hubGeometry = ownGeo(new THREE.CylinderGeometry(0.085, 0.085, 0.118, 16));
  for (const wx of [0.30, -0.30]) {
    for (const wz of [-0.32, 0.32]) {
      addPart(tireGeometry, tireMaterial, wx, 0.16, wz, Math.PI / 2, 0, 0);
      addPart(hubGeometry, hubMaterial, wx, 0.16, wz, Math.PI / 2, 0, 0);
    }
  }

  // Mast and Hesai spinning LiDAR head with cyan optical band (0.68m above ground).
  addPart(ownGeo(new THREE.CylinderGeometry(0.032, 0.04, 0.15, 12)), mastMaterial, 0.08, 0.585, 0);
  addPart(
    ownGeo(new THREE.CylinderGeometry(0.085, 0.085, 0.10, 20)),
    lidarHousingMaterial,
    0.08,
    0.68,
    0,
  );
  addPart(
    ownGeo(new THREE.CylinderGeometry(0.088, 0.088, 0.032, 20)),
    lidarRingMaterial,
    0.08,
    0.68,
    0,
  );

  // Front LED headlights and rear red taillights.
  const headlightGeometry = ownGeo(new THREE.BoxGeometry(0.04, 0.06, 0.11));
  const taillightGeometry = ownGeo(new THREE.BoxGeometry(0.035, 0.055, 0.11));
  for (const lz of [-0.16, 0.16]) {
    addPart(headlightGeometry, headlightMaterial, 0.59, 0.27, lz);
    addPart(taillightGeometry, taillightMaterial, -0.46, 0.30, lz);
  }

  // Subtle ground footprint ring.
  addPart(
    ownGeo(new THREE.TorusGeometry(0.78, 0.028, 10, 48)),
    ringMaterial,
    0,
    0.008,
    0,
    Math.PI / 2,
    0,
    0,
  );

  group.userData.vehicleType = "ackermann";
  group.userData.markerBodyRotatesYaw = true;
  group.userData.markerDirection = new THREE.Vector3(
    Math.cos(yaw),
    0,
    -Math.sin(yaw),
  ).normalize();
  group.userData.markerOwnedResources = ownedResources;
  return group;
}

function updateTargetMarkers() {
  updateMarkerSlot(
    markerGroup,
    "selection",
    () => makeArrowMarker(state.selection, TARGET_MARKER_COLOR),
    state.selection && state.mode !== "view" ? state.selection : null,
  );
  const goal = state.activeGoal || state.lastGoal;
  updateMarkerSlot(
    markerGroup,
    "goal",
    () => makeArrowMarker(goal, TARGET_MARKER_COLOR),
    goal,
  );
}

function activeSingleVehicleType() {
  return state.vehicle?.active === "ackermann" ? "ackermann" : "diff_drive";
}

function updateVehicleMarker() {
  const pose = state.showVehicle ? state.odom?.vehicle_pose : null;
  const vehicleType = activeSingleVehicleType();
  if (vehicleGroup.userData.activeVehicleType !== vehicleType) {
    clearGroup(vehicleGroup);
    vehicleGroup.userData.activeVehicleType = vehicleType;
  }
  updateMarkerSlot(
    vehicleGroup,
    "vehicle",
    () => makeVehicleMarker(pose, 0x32d74b, vehicleType),
    pose,
    0,
  );
}

function updateMappingVehicleMarker() {
  if (!state.showMappingVehicle) {
    clearGroup(mappingVehicleGroup);
    ensureMapRenderLoop();
    return;
  }
  const mv = state.mappingVehicles;
  const dualColors = { diff_drive: 0x76beca, ackermann: 0xe7ac68 };
  let drewAny = false;
  if (mv && typeof mv === "object") {
    for (const r of ["diff_drive", "ackermann"]) {
      const info = mv[r];
      const pose = info && info.has_tf && info.pose ? info.pose : null;
      if (pose) drewAny = true;
      updateMarkerSlot(
        mappingVehicleGroup,
        `mapping-vehicle-${r}`,
        () => makeVehicleMarker(pose, dualColors[r], r),
        pose,
        0,
      );
    }
  }
  if (!drewAny) {
    const fallbackPose = state.mappingOdom?.vehicle_pose || null;
    const vehicleType = activeMappingRobot();
    updateMarkerSlot(
      mappingVehicleGroup,
      "mapping-vehicle-fallback",
      () => makeVehicleMarker(fallbackPose, dualColors[vehicleType] || 0x32d74b, vehicleType),
      fallbackPose,
      0,
    );
  } else {
    updateMarkerSlot(mappingVehicleGroup, "mapping-vehicle-fallback", () => null, null, 0);
  }
  ensureMapRenderLoop();
}

function updateCoopFrontierMarkers() {
  ensureMapRenderLoop();
  disposeGroupResources(mappingCoopFrontierGroup);
  if (!state.showCoopFrontierMarkers || !Array.isArray(state.coopExploreMarkers)) return;
  for (const item of state.coopExploreMarkers) {
    const c = Array.isArray(item.color) && item.color.length >= 3
      ? new THREE.Color(item.color[0], item.color[1], item.color[2])
      : new THREE.Color(0x22d3ee);
    if (item.kind === "sphere" && Array.isArray(item.pos) && item.pos.length >= 3) {
      const radius = Number.isFinite(item.scale) ? Math.max(0.18, item.scale * 0.5) : 0.30;
      const mesh = new THREE.Mesh(
        new THREE.SphereGeometry(radius, 14, 14),
        new THREE.MeshStandardMaterial({
          color: c,
          emissive: c,
          emissiveIntensity: 0.45,
          roughness: 0.35,
          transparent: true,
          opacity: 0.9,
        }),
      );
      mesh.position.copy(rosToThree(item.pos[0], item.pos[1], item.pos[2]));
      mappingCoopFrontierGroup.add(mesh);
    }
  }
}

// --- Perception window overlay
// The shared cloud preprocessor crops every scan in the robot body frame: a
// disc of `window` metres around the body origin, between `min_height` and
// `max_height` along the body z axis.  Those bounds are queried from that node
// through /api/state, so this outlines the volume the running navigation stack
// actually applies instead of a second copy of the launch-time numbers.
const PERCEPTION_WINDOW_COLOR = 0x35c8ff;
const PERCEPTION_WINDOW_RING_SEGMENTS = 96;
const PERCEPTION_WINDOW_GENERATRICES = 8;
let perceptionWindowKey = "";
let perceptionWindowLabelKey = "";

// Body-frame wire cylinder.  Rings lie in the body XY plane, which
// rosToThree maps to the Three.js XZ plane, so the outline tilts with the
// vehicle once the group carries the body attitude.  Each ring is a closed
// polyline (`LineLoop`) so its dash distances accumulate around the whole
// circle; drawing it as many short segments would make every segment shorter
// than one dash and the ring would render solid.
function perceptionWindowRingPositions(window, height) {
  const radius = Number(window);
  const ringHeight = Number(height);
  const positions = [];
  for (let index = 0; index < PERCEPTION_WINDOW_RING_SEGMENTS; index += 1) {
    const angle = (index / PERCEPTION_WINDOW_RING_SEGMENTS) * Math.PI * 2;
    positions.push(
      Math.cos(angle) * radius,
      ringHeight,
      Math.sin(angle) * radius,
    );
  }
  return positions;
}

function perceptionWindowGeneratrixPositions(window, minHeight, maxHeight) {
  const radius = Number(window);
  const low = Number(minHeight);
  const high = Number(maxHeight);
  const positions = [];
  for (let index = 0; index < PERCEPTION_WINDOW_GENERATRICES; index += 1) {
    const angle = (index / PERCEPTION_WINDOW_GENERATRICES) * Math.PI * 2;
    const x = Math.cos(angle) * radius;
    const z = Math.sin(angle) * radius;
    positions.push(x, low, z, x, high, z);
  }
  return positions;
}

// Every indicator segment is dashed.  The dash must be shorter than the
// shortest drawn span (a 0.8 m generatrix for the -0.2..0.6 m window) so no
// span renders as one solid stroke.
function perceptionWindowMaterial() {
  return new THREE.LineDashedMaterial({
    color: PERCEPTION_WINDOW_COLOR,
    dashSize: 0.3,
    gapSize: 0.2,
    transparent: true,
    opacity: 0.85,
    depthWrite: false,
  });
}

// rosToThree maps (x, y, z) -> (x, z, -y).  That mapping is a proper rotation,
// so the vector part of a quaternion transforms the same way: ROS yaw (about
// z) becomes Three.js yaw (about y) and ROS pitch (about y) becomes a rotation
// about -z.  Missing or degenerate components mean "no attitude": the caller
// falls back to the yaw-only overlay.
function rosPoseQuaternion(pose) {
  if (!pose || typeof pose !== "object") return null;
  const qx = Number(pose.qx);
  const qy = Number(pose.qy);
  const qz = Number(pose.qz);
  const qw = Number(pose.qw);
  if (![qx, qy, qz, qw].every(Number.isFinite)) return null;
  const norm = Math.hypot(qx, qy, qz, qw);
  if (!(norm > 1e-6)) return null;
  return { x: qx / norm, y: qz / norm, z: -qy / norm, w: qw / norm };
}

function clearPerceptionWindowGeometry() {
  perceptionWindowGroup.traverse((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      const materials = Array.isArray(child.material) ? child.material : [child.material];
      materials.forEach((material) => material.dispose());
    }
  });
  perceptionWindowGroup.clear();
  perceptionWindowKey = "";
}

function buildPerceptionWindowGeometry(layer) {
  const key = `${layer.window}|${layer.min_height}|${layer.max_height}`;
  if (key === perceptionWindowKey) return;
  clearPerceptionWindowGeometry();
  perceptionWindowKey = key;
  for (const height of [layer.min_height, layer.max_height]) {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute(
      "position",
      new THREE.Float32BufferAttribute(
        perceptionWindowRingPositions(layer.window, height), 3,
      ),
    );
    const ring = new THREE.LineLoop(geometry, perceptionWindowMaterial());
    ring.computeLineDistances();
    ring.name = "perception_window_ring";
    perceptionWindowGroup.add(ring);
  }
  const generatrixGeometry = new THREE.BufferGeometry();
  generatrixGeometry.setAttribute(
    "position",
    new THREE.Float32BufferAttribute(
      perceptionWindowGeneratrixPositions(
        layer.window,
        layer.min_height,
        layer.max_height,
      ), 3,
    ),
  );
  const generatrices = new THREE.LineSegments(
    generatrixGeometry, perceptionWindowMaterial(),
  );
  generatrices.computeLineDistances();
  generatrices.name = "perception_window_edges";
  perceptionWindowGroup.add(generatrices);
}

function updatePerceptionWindowLabel(layer) {
  const label = document.getElementById("perceptionWindowSize");
  if (!label) return;
  if (!layer || !layer.available || !Number.isFinite(layer.window)) {
    if (perceptionWindowLabelKey !== "") {
      perceptionWindowLabelKey = "";
      label.textContent = "";
    }
    return;
  }
  // Pose updates call this at sensor rate; only touch the DOM on a real change.
  const key = `${layer.window}|${layer.min_height}|${layer.max_height}`;
  if (key === perceptionWindowLabelKey) return;
  perceptionWindowLabelKey = key;
  label.textContent =
    `r ${layer.window.toFixed(1)} m · z ${layer.min_height.toFixed(2)}…${layer.max_height.toFixed(2)} m`;
}

function updatePerceptionWindow() {
  const layer = state.perceptionWindow;
  updatePerceptionWindowLabel(layer);
  const pose = state.odom && state.odom.pose ? state.odom.pose : null;
  const visible = Boolean(
    state.showPerceptionWindow &&
    layer && layer.available && Number.isFinite(layer.window) &&
    pose &&
    state.view === "3d"
  );
  if (!visible) {
    if (perceptionWindowGroup.visible) {
      perceptionWindowGroup.visible = false;
      ensureMapRenderLoop();
    }
    return;
  }
  buildPerceptionWindowGeometry(layer);
  perceptionWindowGroup.position.copy(rosToThree(pose.x, pose.y, pose.z || 0));
  const quaternion = rosPoseQuaternion(pose);
  if (quaternion) {
    // The crop plane is perpendicular to the body z axis, so the outline must
    // follow roll and pitch too, not just the heading.
    perceptionWindowGroup.quaternion.set(
      quaternion.x, quaternion.y, quaternion.z, quaternion.w,
    );
  } else {
    perceptionWindowGroup.rotation.set(0, pose.yaw || 0, 0);
  }
  perceptionWindowGroup.visible = true;
  ensureMapRenderLoop();
}
// --- End perception window overlay

function pathPointToThree(point) {
  if (Array.isArray(point)) {
    const z = point.length > 2 && Number.isFinite(point[2]) ? point[2] : 0;
    return rosToThree(point[0], point[1], z + 0.08);
  }
  const x = Number(point?.x);
  const y = Number(point?.y);
  const z = Number.isFinite(Number(point?.z)) ? Number(point.z) : 0;
  return rosToThree(x, y, z + 0.08);
}

function updatePaths() {
  ensureMapRenderLoop();
  disposeGroupResources(pathGroup);
  if (state.hideCompletedPaths) return;
  // The predicted local trajectory shares this pipeline but has its own
  // checkbox and is drawn amber so it stays distinguishable from the blue
  // global planning path.
  // Per-topic colours so the local reference path is distinguishable from the
  // global one; both are nav_msgs/Path and would otherwise share one blue.
  const pathColors = {
    "/global_path": 0x0a84ff,
    "/debug/local_pruned_path": 0xff2d95,
  };
  const predictedColor = 0xff9f0a;
  // The distance probe is the same prediction continued past the time rollout,
  // so it shares the trajectory checkbox but is drawn green to show that it is
  // a collision probe rather than planned travel.
  const probeColor = 0x30d158;
  Object.entries(state.paths).forEach(([topic, path]) => {
    const isProbe = Boolean(
      state.probeTrajectoryTopic && topic === state.probeTrajectoryTopic,
    );
    const isPredicted = isProbe || Boolean(
      state.trajectoryTopic && topic === state.trajectoryTopic,
    );
    if (isPredicted ? !state.showTrajectory : !state.showPaths) return;
    if (!path || path.length < 2) return;
    const points = path.map((point) => {
      const p = pathPointToThree(point);
      // Lift the predicted tube slightly so an overlap with the global path
      // does not z-fight. The probe sits just above it so the joint is visible.
      if (isProbe) p.y += 0.06;
      else if (isPredicted) p.y += 0.04;
      return p;
    });
    const pathCurve = new THREE.CatmullRomCurve3(points);
    const geometry = new THREE.TubeGeometry(pathCurve, Math.max(2, points.length * 2), 0.08, 8, false);
    const color = isProbe
      ? probeColor
      : isPredicted
        ? predictedColor
        : pathColors[topic] || 0x0a84ff;
    const line = new THREE.Mesh(
      geometry,
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.9 }),
    );
    line.name = topic;
    pathGroup.add(line);
  });
}

function updateMappingPath() {
  ensureMapRenderLoop();
  disposeGroupResources(mappingPathGroup);
  if (!state.showMappingPath) return;
  const dualColors = { diff_drive: 0x76beca, ackermann: 0xe7ac68 };
  let drewDual = false;
  if (state.mappingVehicles && typeof state.mappingVehicles === "object") {
    for (const r of ["diff_drive", "ackermann"]) {
      const pts = state.mappingVehicles[r]?.mapping_path;
      if (!Array.isArray(pts) || pts.length < 2) continue;
      drewDual = true;
      const threePts = pts.map((point) => pathPointToThree(point));
      const curve = new THREE.CatmullRomCurve3(threePts);
      const geometry = new THREE.TubeGeometry(curve, Math.max(2, threePts.length * 2), 0.07, 8, false);
      const line = new THREE.Mesh(
        geometry,
        new THREE.MeshBasicMaterial({ color: dualColors[r], transparent: true, opacity: 0.92 }),
      );
      line.name = `mapping_path_${r}`;
      mappingPathGroup.add(line);
    }
  }
  if (!drewDual && state.mappingPath && state.mappingPath.length >= 2) {
    const points = state.mappingPath.map((point) => pathPointToThree(point));
    const pathCurve = new THREE.CatmullRomCurve3(points);
    const geometry = new THREE.TubeGeometry(pathCurve, Math.max(2, points.length * 2), 0.08, 8, false);
    const line = new THREE.Mesh(
      geometry,
      new THREE.MeshBasicMaterial({ color: 0x32d74b, transparent: true, opacity: 0.9 }),
    );
    line.name = "mapping_path";
    mappingPathGroup.add(line);
  }
}

function updateMappingExplorationPaths() {
  ensureMapRenderLoop();
  disposeGroupResources(mappingExplorationPathGroup);
  const pathColors = {
    exploration_global_path: 0x38bdf8,
    exploration_local_path: 0xff9f0a,
  };
  const dualPathColors = {
    diff_drive: 0x38bdf8,
    ackermann: 0xf97316,
  };
  const trajectoryColor = 0xffe600;
  const dualTrajectoryColors = {
    diff_drive: 0xffe600,
    ackermann: 0xfacc15,
  };

  const addTube = (rawPts, color, radius, yOffset, name) => {
    if (!Array.isArray(rawPts) || rawPts.length < 2) return false;
    const points = [];
    for (const point of rawPts) {
      const p = pathPointToThree(point);
      if (yOffset) p.y += yOffset;
      if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || !Number.isFinite(p.z)) continue;
      if (points.length === 0 || points[points.length - 1].distanceToSquared(p) > 1e-6) {
        points.push(p);
      }
    }
    if (points.length < 2) return false;
    const pathCurve = new THREE.CatmullRomCurve3(points);
    const geometry = new THREE.TubeGeometry(
      pathCurve,
      Math.max(2, points.length * 2),
      radius,
      8,
      false,
    );
    const line = new THREE.Mesh(
      geometry,
      new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: 0.92,
      }),
    );
    line.name = name;
    mappingExplorationPathGroup.add(line);
    return true;
  };

  let drewDualGlobalPath = false;
  let drewDualTrajectory = false;
  if (state.mappingVehicles && typeof state.mappingVehicles === "object") {
    for (const r of ["diff_drive", "ackermann"]) {
      const mv = state.mappingVehicles[r];
      if (!mv) continue;
      if (state.showExplorationPaths &&
          addTube(mv.exploration_path, dualPathColors[r] || 0x38bdf8, 0.08, 0.03, `exploration_path_${r}`)) {
        drewDualGlobalPath = true;
      }
      if (state.showExplorationTrajectory &&
          addTube(mv.exploration_trajectory, dualTrajectoryColors[r] || trajectoryColor, 0.07, 0.06, `exploration_trajectory_${r}`)) {
        drewDualTrajectory = true;
      }
    }
  }

  Object.entries(state.mappingExtraPaths || {}).forEach(([topic, path]) => {
    const isTrajectory = Boolean(
      state.explorationTrajectoryTopic && topic === state.explorationTrajectoryTopic,
    );
    if (isTrajectory ? !state.showExplorationTrajectory : !state.showExplorationPaths) return;
    if (isTrajectory && drewDualTrajectory) return;
    if (!isTrajectory && topic === "exploration_global_path" && drewDualGlobalPath) return;
    addTube(
      path,
      isTrajectory ? trajectoryColor : (pathColors[topic] || 0x38bdf8),
      isTrajectory ? 0.07 : 0.08,
      isTrajectory ? 0.05 : 0,
      topic,
    );
  });
}

function updateExplorationWaypoint() {
  ensureMapRenderLoop();
  disposeGroupResources(mappingWaypointGroup);
  if (!state.showExplorationWaypoint) return;

  const addPin = (wp, color, opacityScale = 1.0) => {
    if (!wp) return false;
    const x = Number(wp.x);
    const y = Number(wp.y);
    const z = Number.isFinite(Number(wp.z)) ? Number(wp.z) : 0;
    if (!Number.isFinite(x) || !Number.isFinite(y)) return false;

    const anchor = rosToThree(x, y, z);
    const sphere = new THREE.Mesh(
      new THREE.SphereGeometry(0.28, 18, 14),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.95 * opacityScale }),
    );
    sphere.position.set(anchor.x, anchor.y + 0.55, anchor.z);

    const stem = new THREE.Mesh(
      new THREE.CylinderGeometry(0.04, 0.04, 0.55, 10),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.85 * opacityScale }),
    );
    stem.position.set(anchor.x, anchor.y + 0.275, anchor.z);

    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.35, 0.5, 32),
      new THREE.MeshBasicMaterial({
        color,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.9 * opacityScale,
      }),
    );
    ring.rotation.x = Math.PI / 2;
    ring.position.set(anchor.x, anchor.y + 0.04, anchor.z);

    mappingWaypointGroup.add(sphere, stem, ring);
    return true;
  };

  let drewDual = false;
  if (state.mappingVehicles && typeof state.mappingVehicles === "object") {
    const dualPinColors = {
      diff_drive: 0x38bdf8,
      ackermann: 0xf97316,
    };
    for (const r of ["diff_drive", "ackermann"]) {
      const wp = state.mappingVehicles[r]?.waypoint;
      if (!wp) continue;
      const stale = wp.status === "stale";
      if (addPin(wp, dualPinColors[r] || 0xff2d55, stale ? 0.55 : 1.0)) {
        drewDual = true;
      }
    }
  }

  if (!drewDual && state.explorationWaypoint) {
    const wp = state.explorationWaypoint;
    const color = wp.status === "stale" ? 0xff9f0a : 0xff2d55;
    addPin(wp, color, 1.0);
  }
}

async function pollState() {
  refreshPoseAgeDisplay();
  try {
    const data = await timedGetJson("/api/state");
    updateStatus(data);
    updateViewerCount(data.viewers);
    document.getElementById("serverState").textContent = "active";
    document.getElementById("serverState").className = "pill active";
  } catch (_error) {
    document.getElementById("serverState").textContent = "error";
    document.getElementById("serverState").className = "pill error";
  }
}

let dualPosePollInFlight = false;

async function pollDualVehiclePoses() {
  const isVisible = () => state.vehicle?.active === "dual" &&
    state.view === "3d" && !document.hidden;
  if (dualPosePollInFlight || !isVisible()) return;

  dualPosePollInFlight = true;
  try {
    const request = dualView.showExternalObstacles
      ? getCloudLayer("/api/coop/poses?external_obstacles=1")
      : getJson("/api/coop/poses");
    const snapshot = await request.catch(() => null);
    if (isVisible()) dualView.updateMotion(snapshot, state);
  } finally {
    dualPosePollInFlight = false;
  }
}

async function pollLogs() {
  try {
    const url = `/api/logs?chassis=${lastLogSeq.chassis}&imu=${lastLogSeq.imu}&lidar=${lastLogSeq.lidar}&localization=${lastLogSeq.localization}&navigation=${lastLogSeq.navigation}&mapping=${lastLogSeq.mapping}&exploration=${lastLogSeq.exploration}&coop_mapping=${lastLogSeq.coop_mapping}`;
    const data = await getJson(url);
    updateTerminalLog("chassis", data.logs && data.logs.chassis);
    updateTerminalLog("imu", data.logs && data.logs.imu);
    updateTerminalLog("lidar", data.logs && data.logs.lidar);
    updateTerminalLog("localization", data.logs && data.logs.localization);
    updateTerminalLog("navigation", data.logs && data.logs.navigation);
    updateTerminalLog("mapping", data.logs && data.logs.mapping);
    updateTerminalLog("exploration", data.logs && data.logs.exploration);
    updateTerminalLog("coop_mapping", data.logs && data.logs.coop_mapping);
  } catch (_error) {
    updateTerminalLog("chassis", null);
    updateTerminalLog("imu", null);
    updateTerminalLog("lidar", null);
    updateTerminalLog("localization", null);
    updateTerminalLog("navigation", null);
    updateTerminalLog("mapping", null);
    updateTerminalLog("exploration", null);
    updateTerminalLog("coop_mapping", null);
  }
}

async function pollSystem() {
  if (state.view !== "system") return;
  try {
    updateSystem(await getJson("/api/system"));
  } catch (_error) {
    updateSystem(null);
  }
}

// --- Topic and wheel-motion diagnostics
// This poll is intentionally global: rate chips live on both Navigation and
// Mapping, while the backend timer and persistent log run regardless of UI.
const DIAGNOSTICS_STATUS_LABELS = {
  active: "正常",
  idle: "发布暂停",
  stats_stale: "统计过期",
  stale: "数据过期",
  waiting: "等待数据",
  no_publisher: "无发布者",
  publisher_only: "未测频（有发布者）",
  unknown: "发布者待确认",
  unavailable: "不可用",
};

// Backend state is authoritative.  The visible switch is never sourced from
// localStorage, and a pending POST/stale poll cannot overwrite a newer choice.
const diagnosticsView = {
  pollSeq: 0,
  logging: {
    pending: false,
    pendingValue: null,
    enabled: null,
    error: null,
    writeError: null,
  },
};

function diagnosticsStatusLabel(status) {
  return DIAGNOSTICS_STATUS_LABELS[status] || status || "不可用";
}

function formatDiagnosticsAge(age) {
  if (!Number.isFinite(age)) return "--";
  if (age < 10) return `${age.toFixed(1)}s`;
  return `${Math.round(age)}s`;
}

function diagnosticsPublisherPresence(row) {
  const count = row && row.publisher_count;
  if (Number.isInteger(count) && count > 0) return `${count} 个发布者`;
  if (count === 0) return "无发布者";
  return "发布者待确认";
}

function formatRateValue(hz) {
  if (!Number.isFinite(hz) || hz < 0) return "--";
  return `${hz.toFixed(hz >= 10 ? 1 : 2)} Hz`;
}

function diagnosticsSourceLabel(source) {
  if (source === "driver_publish") return "驱动发布";
  if (source === "received") return "网页接收";
  return "";
}

function formatDiagnosticsHz(row) {
  if (!row) return "--";
  // Publisher presence is not a rate measurement.  Keep the disabled-receive
  // mode explicitly unmeasured instead of letting a null rate become 0 Hz,
  // but do not mask a globally unavailable diagnostics service.  A missing
  // publisher or an unconfirmed graph query stays "--"; only the confirmed
  // presence-without-receipt state is labelled "未测频".
  if (row.status === "unavailable") return "--";
  if (row.status === "publisher_only") return "未测频";
  if (row.status === "stats_stale") return "--";
  if (row.status !== "active" && row.status !== "idle") return "--";
  if (row.receive_enabled === false && row.hz_source !== "driver_publish") {
    return "未测频";
  }
  const value = formatRateValue(row.hz);
  if (value === "--") return "--";
  const source = diagnosticsSourceLabel(row.hz_source || row.rate_source);
  if (row.status === "idle" && row.hz_source === "driver_publish") {
    // A fresh driver report with 0 Hz is a measured idle state, not missing
    // telemetry: show 0 explicitly instead of turning it into "--".
    return `${value} · ${source || "驱动发布"}（当前无发布）`;
  }
  return source ? `${value} · ${source}` : value;
}

function updateRateChips(data) {
  const topics = data && Array.isArray(data.topics) ? data.topics : [];
  const byKey = new Map(topics.map((row) => [row.key, row]));
  document.querySelectorAll("[data-diagnostics-chip]").forEach((chip) => {
    const key = chip.dataset.diagnosticsChip;
    const row = byKey.get(key);
    const name = key === "imu" ? "IMU" : "Lidar";
    if (!row) {
      chip.textContent = `${name} --`;
      chip.dataset.state = "unavailable";
      return;
    }
    chip.dataset.state = row.status;
    if (row.status === "unavailable") {
      chip.textContent = `${name} ${diagnosticsStatusLabel(row.status)}`;
    } else if (row.status === "no_publisher") {
      // A real absence of publishers is more useful than "unmeasured", and it
      // is not a spurious warning caused by intentionally skipping receipt.
      chip.textContent = `${name} ${diagnosticsStatusLabel(row.status)}`;
    } else if (row.status === "publisher_only") {
      chip.textContent = `${name} 未测频 · ${diagnosticsPublisherPresence(row)}`;
    } else if (row.status === "unknown") {
      chip.textContent = `${name} ${diagnosticsPublisherPresence(row)}`;
    } else if (row.status === "stats_stale") {
      chip.textContent = `${name} 统计过期`;
    } else if (row.receive_enabled === false && row.hz_source !== "driver_publish") {
      // Defensive fallback for an unexpected state while receipt is disabled:
      // never imply a measured rate.
      chip.textContent = `${name} 未测频 · ${diagnosticsPublisherPresence(row)}`;
    } else if (row.status === "idle" && row.hz_source === "driver_publish") {
      chip.textContent = `${name} 发布 ${formatRateValue(row.hz)}`;
    } else if (row.status === "active") {
      const source = row.hz_source || row.rate_source;
      if (source === "driver_publish") {
        chip.textContent = `${name} 发布 ${formatRateValue(row.hz)}`;
      } else if (source === "received") {
        chip.textContent = `${name} 接收 ${formatRateValue(row.hz)}`;
      } else {
        chip.textContent = `${name} ${formatRateValue(row.hz)}`;
      }
    } else {
      chip.textContent = `${name} ${diagnosticsStatusLabel(row.status)}`;
    }
  });
}

function diagnosticsTopicRow(row) {
  const tr = document.createElement("tr");
  tr.dataset.topicKey = row.key || "";
  const values = [
    row.topic || "--",
    row.message_type || "--",
    Number.isFinite(row.publisher_count) ? String(row.publisher_count) : "--",
    formatDiagnosticsHz(row),
    formatDiagnosticsAge(row.last_age_sec),
    diagnosticsStatusLabel(row.status),
  ];
  values.forEach((value, index) => {
    const cell = document.createElement(index === 0 ? "th" : "td");
    if (index === 0) cell.scope = "row";
    cell.textContent = value;
    if (index === 5) cell.className = `diagnostics-state state-${row.status || "unavailable"}`;
    tr.appendChild(cell);
  });
  return tr;
}

function updateDiagnosticsMotion(motion) {
  const stateLabels = { moving: "移动", stationary: "静止", unknown: "未知" };
  const motionState = document.getElementById("diagnosticsMotionState");
  const source = document.getElementById("diagnosticsMotionSource");
  const speed = document.getElementById("diagnosticsSpeed");
  const distance = document.getElementById("diagnosticsDistance");
  const segment = document.getElementById("diagnosticsSegment");
  const validityText = document.getElementById("diagnosticsValidity");
  if (!motion) {
    if (motionState) motionState.textContent = "未知";
    if (source) source.textContent = "来源 --";
    if (speed) speed.textContent = "--";
    if (distance) distance.textContent = "--";
    if (segment) segment.textContent = "--";
    if (validityText) validityText.textContent = "轮速估计：未收到诊断数据";
    return;
  }
  let stateLabel = stateLabels[motion.state] || "未知";
  if (motion.state === "moving" && motion.direction) {
    stateLabel += motion.direction === "reverse" ? " · 倒车" : " · 前进";
  }
  if (motionState) motionState.textContent = stateLabel;
  if (source) source.textContent = `来源 ${motion.source_topic || motion.topic || "--"} · 轮速`;
  const validity = motion.validity || {};
  const speedCurrent = validity.available === true
    && validity.paused !== true
    && validity.valid !== false;
  if (speed) {
    speed.textContent = speedCurrent && Number.isFinite(motion.speed_mps)
      ? `${motion.speed_mps.toFixed(2)} m/s`
      : "--（当前不可用）";
  }
  const total = motion.total_distance_m;
  if (distance) {
    distance.textContent = Number.isFinite(total) ? `${total.toFixed(2)} m（轮速估计）` : "--（未收到里程计）";
  }
  if (segment) {
    const segDistance = motion.segment_distance_m;
    const segDuration = motion.segment_duration_sec;
    segment.textContent = validity.available === true && Number.isFinite(segDistance)
      ? `${segDistance.toFixed(2)} m / ${Number.isFinite(segDuration) ? segDuration.toFixed(1) : "--"} s`
      : "--";
  }
  if (validityText) {
    if (!validity.available) {
      validityText.textContent = "轮速估计：不可用（尚未收到有效底盘里程计）";
    } else if (validity.paused) {
      validityText.textContent = `轮速估计：已暂停（${validity.reason || "数据中断"}），累计里程保留且可能不完整`;
    } else if (validity.incomplete) {
      validityText.textContent = "轮速估计：当前有效，但本次会话曾中断，累计里程可能不完整";
    } else {
      validityText.textContent = "轮速估计：当前有效（仅统计本次网页节点会话）";
    }
  }
}

function renderDiagnosticsImu(obs) {
  const imu = document.getElementById("diagnosticsImu");
  if (!imu) return;
  if (!obs) {
    imu.textContent = "IMU 辅助观察不可用（接口不可用或无有效观测）";
    return;
  }
  const accel = obs.acceleration_mps2 || {};
  const gyro = obs.angular_velocity_rps || {};
  const vector = (v) => ["x", "y", "z"]
    .map((axis) => (Number.isFinite(v[axis]) ? v[axis].toFixed(2) : "--"))
    .join("/");
  const reading = `acc ${vector(accel)} m/s² · gyro ${vector(gyro)} rad/s`;
  if (obs.status === "stale") {
    const age = formatDiagnosticsAge(obs.last_age_sec);
    imu.textContent = `IMU 最近一次辅助观察（已过期 ${age}，非运动依据） ${reading}`;
  } else if (obs.status === "active" || obs.status == null) {
    imu.textContent = `IMU 辅助观察（非运动依据） ${reading}`;
  } else {
    imu.textContent = `IMU 辅助观察不可用（${diagnosticsStatusLabel(obs.status)}）`;
  }
}

function topicLoggingButtons() {
  return Array.from(document.querySelectorAll("[data-topic-logging-toggle]"));
}

function topicLoggingStates() {
  return Array.from(document.querySelectorAll("[data-topic-logging-state]"));
}

function renderTopicLogging() {
  const buttons = topicLoggingButtons();
  const states = topicLoggingStates();
  if (!buttons.length && !states.length) return;
  const logging = diagnosticsView.logging;
  const known = typeof logging.enabled === "boolean";
  const enabled = known ? logging.enabled : null;
  let message;
  let isError = false;
  if (logging.error) {
    message = logging.error;
    isError = true;
  } else if (logging.pending) {
    message = "正在保存...";
  } else if (logging.writeError) {
    message = `日志写入错误：${logging.writeError}`;
    isError = true;
  } else {
    message = "";
  }
  // Both pages share one authoritative state and stay visually synchronized.
  buttons.forEach((button) => {
    button.textContent = enabled === true ? "停止记录话题" : "开始记录话题";
    button.disabled = logging.pending || !known;
    button.classList.toggle("start-log", enabled !== true);
    button.classList.toggle("stop-log", enabled === true);
    button.setAttribute("aria-pressed", String(enabled === true));
    button.setAttribute("aria-busy", String(logging.pending));
  });
  states.forEach((stateText) => {
    stateText.textContent = message;
    stateText.hidden = message === "";
    stateText.className = isError
      ? "topic-logging-state is-error"
      : "topic-logging-state";
  });
}

function applyTopicLoggingFromData(data) {
  const logging = diagnosticsView.logging;
  // Never let a poll that raced a pending POST change the visible buttons.
  if (
    !logging.pending
    && data
    && typeof data.topic_logging_enabled === "boolean"
  ) {
    logging.enabled = data.topic_logging_enabled;
  }
  logging.writeError = data && data.logging && data.logging.error
    ? String(data.logging.error)
    : null;
  renderTopicLogging();
}

async function toggleTopicLogging() {
  const logging = diagnosticsView.logging;
  if (logging.pending || typeof logging.enabled !== "boolean") {
    renderTopicLogging();
    return;
  }
  // The buttons are actions, not checkboxes: derive the target from the
  // shared authoritative state so a click on a child target is harmless.
  const desired = !logging.enabled;
  const previous = logging.enabled;
  logging.pending = true;
  logging.pendingValue = desired;
  logging.error = null;
  renderTopicLogging();
  try {
    const data = await postJson("/api/diagnostics/logging", { enabled: desired });
    // A successful switch invalidates any GET that started before it.
    diagnosticsView.pollSeq += 1;
    if (!data || typeof data.topic_logging_enabled !== "boolean") {
      throw new Error("后台响应缺少话题日志状态");
    }
    logging.enabled = data.topic_logging_enabled;
    logging.writeError = data.logging && data.logging.error
      ? String(data.logging.error)
      : null;
  } catch (error) {
    const detail = error && error.message ? error.message : String(error);
    const token = ++diagnosticsView.pollSeq;
    let resynced = false;
    try {
      const fresh = await getJson("/api/diagnostics");
      if (token === diagnosticsView.pollSeq) {
        if (fresh && typeof fresh.topic_logging_enabled === "boolean") {
          logging.enabled = fresh.topic_logging_enabled;
          resynced = true;
        }
        logging.writeError = fresh && fresh.logging && fresh.logging.error
          ? String(fresh.logging.error)
          : null;
      }
    } catch (_resyncError) {
      // Keep the previous authoritative value if the resync is unreachable.
    }
    if (!resynced) logging.enabled = previous;
    // Persistent and actionable: later polls must not silently erase it.
    const recovery = resynced
      ? "已重新读取后台状态，请检查后重试。"
      : "未能确认后台状态，暂显示上次状态，请检查连接后重试。";
    logging.error = `保存话题日志开关失败：${detail}。${recovery}`;
  } finally {
    logging.pending = false;
    logging.pendingValue = null;
    renderTopicLogging();
  }
}

function updateDiagnostics(data) {
  const status = document.getElementById("diagnosticsStatus");
  const tbody = document.getElementById("diagnosticsTopics");
  updateRateChips(data);
  applyTopicLoggingFromData(data);
  if (!data || data.ok === false) {
    if (status) status.textContent = data && data.message ? data.message : "unavailable";
    if (tbody) {
      tbody.replaceChildren();
      const tr = document.createElement("tr");
      const td = document.createElement("td");
      td.colSpan = 6;
      td.className = "diagnostics-empty";
      td.textContent = "诊断接口不可用";
      tr.appendChild(td);
      tbody.appendChild(tr);
    }
    updateDiagnosticsMotion(null);
    renderDiagnosticsImu(null);
    return;
  }
  const topics = Array.isArray(data.topics) ? data.topics : [];
  if (tbody) {
    tbody.replaceChildren(...topics.map(diagnosticsTopicRow));
    if (!topics.length) {
      const tr = document.createElement("tr");
      const td = document.createElement("td");
      td.colSpan = 6;
      td.className = "diagnostics-empty";
      td.textContent = "未配置诊断话题";
      tr.appendChild(td);
      tbody.appendChild(tr);
    }
  }
  const logging = data.logging || {};
  const activeCount = topics.filter((row) => row.status === "active").length;
  if (status) {
    status.textContent = logging.error
      ? `日志错误：${logging.error}`
      : `${topics.length} 个话题 · ${activeCount} 个正常`;
    status.className = logging.error
      ? "system-panel-status is-error"
      : "system-panel-status";
  }
  updateDiagnosticsMotion(data.motion || null);
  renderDiagnosticsImu(data.imu_observation);
}

async function pollDiagnostics() {
  const token = ++diagnosticsView.pollSeq;
  try {
    const data = await getJson("/api/diagnostics");
    if (token !== diagnosticsView.pollSeq) return;
    updateDiagnostics(data);
  } catch (_error) {
    if (token !== diagnosticsView.pollSeq) return;
    updateDiagnostics(null);
  }
}

// --- System TF tree
// Low-frequency poll that only runs while the System view is visible, with a
// request token so a slow response from a previous view/tab can never
// overwrite the current tree.
const TF_AGE_STALE_LABEL = "stale";
const tfViewState = { requestSeq: 0, sessionsSeq: 0 };
let tfGraphView = null;

async function pollTf() {
  if (state.view !== "system") return;
  const token = ++tfViewState.requestSeq;
  try {
    const data = await getJson("/api/tf");
    if (token !== tfViewState.requestSeq || state.view !== "system") return;
    updateTfTree(data);
  } catch (_error) {
    if (token !== tfViewState.requestSeq || state.view !== "system") return;
    updateTfTree(null);
  }
}

function ensureTfGraphView() {
  const host = document.getElementById("tfTree");
  if (!host) return null;
  if (!tfGraphView) {
    tfGraphView = new TfGraphView(host, {
      // Only real /api/tf fields are surfaced; nothing is fabricated.
      onSelect: showTfSelection,
    });
  }
  return tfGraphView;
}

function showTfSelection(node) {
  const output = document.getElementById("tfSelection");
  if (!output) return;
  if (!node) {
    output.textContent = "选择坐标系查看变换。";
    return;
  }
  const edge = node.edge;
  const parts = [node.frame, `parent: ${node.parent || "none"}`];
  parts.push(`type: ${edge ? (edge.static ? "static" : "dynamic") : "root"}`);
  if (edge) {
    parts.push(`age: ${formatTfAge(edge.age)}`);
    if (edge.stale) parts.push(TF_AGE_STALE_LABEL);
  }
  parts.push(`children: ${Array.isArray(node.children) ? node.children.length : 0}`);
  output.textContent = parts.join(" · ");
}

function renderTfDetached(data) {
  const detachedBox = document.getElementById("tfDetached");
  if (!detachedBox) return;
  detachedBox.replaceChildren();
  const detached = data && Array.isArray(data.detached) ? data.detached : [];
  if (!detached.length) {
    detachedBox.hidden = true;
    return;
  }
  const heading = document.createElement("p");
  heading.className = "tf-detached-title";
  heading.textContent = "Unplaced edges";
  detachedBox.appendChild(heading);
  const list = document.createElement("ul");
  list.className = "tf-detached-list";
  detached.forEach((edge) => {
    const item = document.createElement("li");
    const kind = edge.static ? "static" : "dynamic";
    item.textContent = `${edge.parent || "?"} -> ${edge.child || "?"} (${kind}): ${edge.reason || "unplaced"}`;
    list.appendChild(item);
  });
  detachedBox.appendChild(list);
  detachedBox.hidden = false;
}

function updateTfTree(data) {
  const status = document.getElementById("tfTreeStatus");
  const view = ensureTfGraphView();
  if (!data) {
    if (status) status.textContent = "暂不可用";
    if (view) {
      view.setActive(state.view === "system");
      view.update({ ok: false, status: "unavailable", trees: [], detached: [] });
    }
    renderTfDetached(null);
    return;
  }
  const trees = Array.isArray(data.trees) ? data.trees : [];
  if (status) {
    status.textContent = data.message || `${data.frame_count ?? 0} 个坐标系`;
  }
  if (view) {
    view.setActive(state.view === "system");
    view.update({ ...data, trees });
  }
  renderTfDetached(data);
}

// --- System saved (persistent) logs
function savedLogTarget() {
  const select = document.getElementById("savedLogTarget");
  return select ? select.value : "";
}

function savedLogSession() {
  const select = document.getElementById("savedLogSession");
  return select ? select.value : "";
}

function setSavedLogStatus(message) {
  const element = document.getElementById("savedLogStatus");
  if (element) element.textContent = message;
}

function updateSavedLogActions() {
  const hasSession = Boolean(savedLogSession());
  const view = document.getElementById("savedLogView");
  const download = document.getElementById("savedLogDownload");
  if (view) view.disabled = !hasSession;
  if (download) {
    if (hasSession) {
      download.href = `/api/logs/download?target=${encodeURIComponent(savedLogTarget())}&session=${encodeURIComponent(savedLogSession())}`;
      download.classList.remove("disabled");
    } else {
      download.href = "#";
      download.classList.add("disabled");
    }
  }
}

async function refreshSavedLogSessions() {
  const target = savedLogTarget();
  const label = MANAGED_PROCESS_LABELS[target] || target;
  const token = ++tfViewState.sessionsSeq;
  const select = document.getElementById("savedLogSession");
  if (!select || !target) return;
  try {
    const data = await getJson(`/api/logs/sessions?target=${encodeURIComponent(target)}`);
    if (token !== tfViewState.sessionsSeq || target !== savedLogTarget()) return;
    select.replaceChildren();
    const sessions = Array.isArray(data.sessions) ? data.sessions : [];
    sessions.forEach((session) => {
      const option = document.createElement("option");
      option.value = session.session;
      const when = new Date(session.started_at * 1000).toLocaleString();
      const active = session.active ? " (running)" : "";
      option.textContent = `${when}${active}`;
      select.appendChild(option);
    });
    if (!sessions.length) {
      const option = document.createElement("option");
      option.value = "";
      option.textContent = "no saved runs";
      select.appendChild(option);
      setSavedLogStatus(
        data.persist_error ? `Log persistence error: ${data.persist_error}` : `No saved logs for ${label}.`,
      );
    } else if (data.persist_error) {
      setSavedLogStatus(`Log persistence error: ${data.persist_error}`);
    } else {
      setSavedLogStatus(`${sessions.length} saved run(s) for ${label}.`);
    }
    updateSavedLogActions();
  } catch (error) {
    if (token !== tfViewState.sessionsSeq) return;
    select.replaceChildren();
    setSavedLogStatus(`Saved log list failed: ${error.message}`);
    updateSavedLogActions();
  }
}

async function viewSavedLogTail() {
  const target = savedLogTarget();
  const session = savedLogSession();
  const output = document.getElementById("savedLogTail");
  if (!output || !session) return;
  const token = ++tfViewState.sessionsSeq;
  try {
    const text = await getText(
      `/api/logs/tail?target=${encodeURIComponent(target)}&session=${encodeURIComponent(session)}`,
    );
    if (token !== tfViewState.sessionsSeq || session !== savedLogSession()) return;
    output.textContent = text || "No output.";
    output.scrollTop = output.scrollHeight;
    setSavedLogStatus(`Showing tail of ${session}.`);
  } catch (error) {
    if (token !== tfViewState.sessionsSeq) return;
    setSavedLogStatus(`Read failed: ${error.message}`);
  }
}

// --- Data refresh scheduler
// Every resource below is revision-driven.  A cloud/path task starts only when
// a newer metadata revision arrives (or when a hidden layer becomes visible
// again), and each resource has at most one request in flight.  There is no
// queue: a slow request can never delay another resource.  The 50 ms scheduler
// tick only drains pending revisions; it is not a path/pose download cadence.
// Pose travels inline in the SSE revision so no per-odometry HTTP request is
// needed.  Static navigation clouds still load once per lifecycle.
const REFRESH_RATES_MS = Object.freeze({
  schedulerTick: 50,
});

// These navigation clouds are static after their first valid nonempty load.
// Their revisions only change on a real map/lifecycle reset, so an unchanged
// revision never re-downloads them.
const STATIC_NAVIGATION_LAYERS = new Set(["global_map", "mapcloud", "mapground"]);

function createRefreshController({
  now = () => Date.now(),
  getJson,
  getCloudLayer = getJson,
  getView,
  navigationLayers,
  mappingLayers,
  getPathTopics = () => [],
  getMappingExtraPaths = () => [],
  pathsVisible = () => true,
  mappingPathVisible = () => true,
  mappingExtraPathVisible = () => false,
  applyNavigationLayer = () => {},
  applyMappingLayer = () => {},
  applyPath = () => {},
  applyMappingPath = () => {},
  applyMappingExtraPath = () => {},
  applyPose = () => {},
  clearPath = () => {},
  clearMappingPath = () => {},
  clearMappingExtraPath = () => {},
  clearPose = () => {},
  isHidden = () => false,
}) {
  const pathTasks = new Map();
  const mappingExtraPathTasks = new Map();
  const mappingPathTask = makePathTask("mapping_path", "mapping");
  const cloudTasks = new Map();
  const poseApplied = { nav: -1, mapping: -1 };
  const poseGeneration = { nav: null, mapping: null };
  const poseCleared = { nav: false, mapping: false };
  // Meaningful revision identity for an applied pose.  The server's pose dict
  // carries a wall-time-derived "age" on every metadata refresh; age-only
  // churn must not re-apply the same pose.  Version, status, frame, generation
  // and the actual pose/stamp stay in the signature.
  const poseSignature = { nav: null, mapping: null };
  // Immutable per-web-service epoch.  A change means the server process was
  // replaced, so old version counters and in-flight responses are retired.
  let activeEpoch = null;
  const retiredEpochs = new Set();

  function makeTask(key, interval) {
    return { key, interval, due: 0, inFlight: false, generation: 0 };
  }

  function makePathTask(key, owner = "nav") {
    return {
      key,
      owner,
      latestVersion: -1,
      appliedVersion: -1,
      serverGeneration: null,
      latestCleared: false,
      inFlight: false,
      generation: 0,
      retryAt: 0,
    };
  }

  function invalidateTask(task) {
    task.generation += 1;
    task.due = 0;
  }

  function syncPathTasks() {
    const topics = Array.from(new Set(getPathTopics() || []));
    for (const topic of topics) {
      if (topic !== "mapping_path" && !pathTasks.has(topic)) {
        pathTasks.set(topic, makePathTask(topic, "nav"));
      }
    }
    for (const topic of Array.from(pathTasks.keys())) {
      if (!topics.includes(topic)) {
        pathTasks.delete(topic);
        clearPath(topic);
      }
    }
  }

  function syncMappingExtraPathTasks() {
    const topics = Array.from(new Set(getMappingExtraPaths() || []));
    for (const topic of topics) {
      if (topic !== "mapping_path" && !mappingExtraPathTasks.has(topic)) {
        mappingExtraPathTasks.set(topic, makePathTask(topic, "mapping_extra"));
      }
    }
    for (const topic of Array.from(mappingExtraPathTasks.keys())) {
      if (!topics.includes(topic)) {
        mappingExtraPathTasks.delete(topic);
        clearMappingExtraPath(topic);
      }
    }
  }

  function ensurePathTask(topic) {
    if (topic === "mapping_path") return mappingPathTask;
    let task = pathTasks.get(topic);
    if (!task) {
      task = makePathTask(topic, "nav");
      pathTasks.set(topic, task);
    }
    return task;
  }

  function ensureMappingExtraPathTask(topic) {
    let task = mappingExtraPathTasks.get(topic);
    if (!task) {
      task = makePathTask(topic, "mapping_extra");
      mappingExtraPathTasks.set(topic, task);
    }
    return task;
  }

  function pathTaskVisible(task) {
    if (task.owner === "mapping") {
      return getView() === "mapping" && mappingPathVisible();
    }
    if (task.owner === "mapping_extra") {
      return getView() === "mapping" && mappingExtraPathVisible(task.key);
    }
    return getView() === "3d" && pathsVisible(task.key);
  }

  function resetPathTaskLifecycle(task) {
    task.generation += 1;
    task.latestVersion = -1;
    task.appliedVersion = -1;
    task.latestCleared = false;
    task.serverGeneration = null;
    task.retryAt = 0;
    if (task.owner === "mapping") clearMappingPath();
    else if (task.owner === "mapping_extra") clearMappingExtraPath(task.key);
    else clearPath(task.key);
  }

  function resetAllPathTasks() {
    for (const task of pathTasks.values()) resetPathTaskLifecycle(task);
    for (const task of mappingExtraPathTasks.values()) resetPathTaskLifecycle(task);
    resetPathTaskLifecycle(mappingPathTask);
  }

  function resetPose(kind) {
    poseApplied[kind] = -1;
    poseGeneration[kind] = null;
    poseCleared[kind] = true;
    poseSignature[kind] = null;
    clearPose(kind);
  }

  function resetAllPoses() {
    resetPose("nav");
    resetPose("mapping");
  }

  function cloudKey(group, name) {
    return `${group}:${name}`;
  }

  function cloudLayer(task) {
    return task.group === "nav" ? navigationLayers[task.name] : mappingLayers[task.name];
  }

  function cloudViewVisible(group) {
    const view = getView();
    return group === "nav" ? view === "3d" : view === "mapping";
  }

  function ensureCloudTask(group, name) {
    const key = cloudKey(group, name);
    let task = cloudTasks.get(key);
    if (!task) {
      task = {
        key,
        group,
        name,
        latestVersion: -1,
        appliedVersion: -1,
        requestedVersion: -1,
        serverGeneration: null,
        latestCleared: false,
        inFlight: false,
        generation: 0,
        retryAt: 0,
      };
      cloudTasks.set(key, task);
    }
    return task;
  }

  function numeric(value) {
    const parsed = Number(value);
    return Number.isFinite(parsed) ? parsed : null;
  }

  function observeEpoch(rawEpoch) {
    const epoch = typeof rawEpoch === "string" ? rawEpoch.trim() : "";
    if (!epoch) return "none";
    if (retiredEpochs.has(epoch)) return "stale";
    if (activeEpoch === epoch) return "current";
    if (activeEpoch === null) {
      activeEpoch = epoch;
      return "current";
    }
    // A new immutable server epoch means a new web-service process.  Retire
    // the old one so delayed events/responses from it cannot come back.
    retiredEpochs.add(activeEpoch);
    activeEpoch = epoch;
    return "new";
  }

  function resetCloudTaskLifecycle(task) {
    const layer = cloudLayer(task);
    const hadGeometry = Boolean(
      layer &&
      (Array.isArray(layer.points3d) || ArrayBuffer.isView(layer.points3d)) &&
      layer.points3d.length
    );
    if (layer) {
      layer.points3d = [];
      layer.lastFetch3d = 0;
      layer.staticLoaded = false;
    }
    // Bump the client epoch so a response already in flight is ignored, but
    // keep ``inFlight`` set: the next revision starts only after it settles.
    task.generation += 1;
    task.latestVersion = -1;
    task.appliedVersion = -1;
    task.requestedVersion = -1;
    task.retryAt = 0;
    task.latestCleared = false;
    task.serverGeneration = null;
    if (hadGeometry) {
      if (task.group === "nav") applyNavigationLayer(task.name, layer);
      else applyMappingLayer(task.name, layer);
    }
  }

  function resetAllCloudTasks() {
    for (const task of cloudTasks.values()) resetCloudTaskLifecycle(task);
  }

  function resetAllResources() {
    resetAllCloudTasks();
    resetAllPathTasks();
    resetAllPoses();
  }

  function requestCloudLayer(task, { force = false } = {}) {
    if (task.inFlight) return null;
    if (isHidden()) return null;
    const layer = cloudLayer(task);
    if (!layer || !layer.enabled || !cloudViewVisible(task.group)) return null;
    if (
      task.group === "nav" &&
      STATIC_NAVIGATION_LAYERS.has(task.name) &&
      layer.staticLoaded
    ) {
      return null;
    }
    if (!force && task.latestVersion <= task.appliedVersion) return null;
    if (task.retryAt && now() < task.retryAt) return null;
    task.retryAt = 0;
    task.inFlight = true;
    const generation = task.generation;
    const requestedVersion = task.latestVersion;
    task.requestedVersion = requestedVersion;
    const url = task.group === "nav"
      ? `/api/map3d.bin?layer=${encodeURIComponent(task.name)}`
      : `/api/mapping/map3d.bin?layer=${encodeURIComponent(task.name)}`;
    return (async () => {
      const startedAt = typeof performance !== "undefined" && performance.now
        ? performance.now()
        : Date.now();
      try {
        const data = await getCloudLayer(url);
        const epochState = observeEpoch(data && data.epoch);
        if (epochState === "stale") return;
        if (epochState === "new") {
          resetAllResources();
          // The new server reset every task and cleared its geometry.  This
          // response belongs to the new epoch, so adopt its counters instead
          // of discarding the request that discovered the restart.
          const adoptedVersion = numeric(data && data.version);
          const adoptedGeneration = numeric(data && data.generation);
          if (adoptedGeneration !== null) task.serverGeneration = adoptedGeneration;
          if (adoptedVersion !== null) {
            task.latestVersion = Math.max(task.latestVersion, adoptedVersion);
          }
        } else if (task.generation !== generation) {
          return; // lifecycle/epoch reset while this response was in flight
        }
        if (!cloudViewVisible(task.group)) return;
        const current = cloudLayer(task);
        if (!current || !current.enabled) return;
        const responseGeneration = numeric(data && data.generation);
        if (
          responseGeneration !== null &&
          task.serverGeneration !== null &&
          responseGeneration !== task.serverGeneration
        ) {
          return; // response from an older per-layer generation
        }
        const responseVersion = numeric(data && data.version);
        // A newer clear revision invalidates this request even when the old
        // response has no version/generation metadata of its own.
        if (task.latestCleared && requestedVersion < task.latestVersion) {
          return;
        }
        const points = data.points && (Array.isArray(data.points) || ArrayBuffer.isView(data.points)) ? data.points : [];
        current.points3d = points;
        // Triangle layers carry per-vertex colours; ordinary point clouds
        // leave both fields unset and keep the existing renderer.
        current.colors = data.colors && (Array.isArray(data.colors) || ArrayBuffer.isView(data.colors)) ? data.colors : [];
        current.format = data.format === "triangles" ? "triangles" : "points";
        current.lastFetch3d = now();
        if (task.group === "nav" && STATIC_NAVIGATION_LAYERS.has(task.name)) {
          current.staticLoaded = points.length > 0;
        }
        if (task.group === "nav") applyNavigationLayer(task.name, current);
        else applyMappingLayer(task.name, current);
        // Mark the requested revision handled only after its geometry was
        // applied.  A newer event that raced this fetch stays pending below.
        task.retryAt = 0;
        if (responseVersion !== null) {
          task.latestVersion = Math.max(task.latestVersion, responseVersion);
        }
        const appliedVersion = epochState === "new"
          ? (responseVersion === null ? -1 : responseVersion)
          : (responseVersion === null ? requestedVersion : Math.max(requestedVersion, responseVersion));
        if (task.appliedVersion < appliedVersion) {
          task.appliedVersion = appliedVersion;
        }
      } catch (_error) {
        // Never mark a failed revision as applied and never spin: the scheduler
        // retries this layer after a bounded one-second delay.
        if (task.generation === generation) task.retryAt = now() + 1000;
      } finally {
        task.inFlight = false;
        const elapsedMs = (typeof performance !== "undefined" && performance.now
          ? performance.now()
          : Date.now()) - startedAt;
        if (elapsedMs >= 150) {
          console.warn(
            `cloud layer ${task.group}/${task.name} took ${elapsedMs.toFixed(0)} ms`,
          );
        }
        // Catch up after any lifecycle reset too; a newer revision is pending
        // even though this response belonged to the retired generation.
        if (task.latestVersion > task.appliedVersion) {
          if (!task.retryAt || now() >= task.retryAt) requestCloudLayer(task);
        }
      }
    })();
  }

  function noteCloudEntry(entry) {
    const version = Number(entry.version);
    if (!Number.isFinite(version)) return;
    const layers = entry.group === "nav" ? navigationLayers : mappingLayers;
    if (!layers || !Object.prototype.hasOwnProperty.call(layers, entry.layer)) return;
    const task = ensureCloudTask(entry.group, entry.layer);
    const serverGeneration = numeric(entry.generation);
    let lifecycleReset = false;
    if (serverGeneration !== null) {
      if (
        task.serverGeneration !== null &&
        serverGeneration !== task.serverGeneration
      ) {
        // A lifecycle clear bumps the per-layer generation.  Clear the layer
        // immediately and invalidate any response from its old generation.
        resetCloudTaskLifecycle(task);
        lifecycleReset = true;
      }
      task.serverGeneration = serverGeneration;
    }
    if (version < task.latestVersion) return; // out-of-order/stale generation
    const count = numeric(entry.count);
    const isClear = entry.status === "waiting" || (count !== null && count === 0);
    if (version > task.latestVersion && isClear && !lifecycleReset) {
      // Clear revisions also invalidate in-flight nonempty geometry when an
      // older/alternate server does not send a generation field.
      resetCloudTaskLifecycle(task);
      if (serverGeneration !== null) task.serverGeneration = serverGeneration;
    }
    const advanced = version > task.latestVersion;
    if (advanced) task.latestVersion = version;
    task.status = typeof entry.status === "string" ? entry.status : task.status;
    if (advanced) task.latestCleared = isClear;
    // A duplicate revision is a no-op.  The second condition still lets a
    // layer that was disabled/other-view catch up when it becomes visible.
    if (!advanced && task.latestVersion <= task.appliedVersion) return;
    if (!task.inFlight) requestCloudLayer(task);
  }

  function applyPathMetadata(task, entry) {
    const version = Number(entry.version);
    if (!Number.isFinite(version)) return;
    const serverGeneration = numeric(entry.generation);
    let lifecycleReset = false;
    if (serverGeneration !== null) {
      if (
        task.serverGeneration !== null &&
        serverGeneration !== task.serverGeneration
      ) {
        resetPathTaskLifecycle(task);
        lifecycleReset = true;
      }
      task.serverGeneration = serverGeneration;
    }
    if (version < task.latestVersion && !lifecycleReset) return;
    const count = numeric(entry.count);
    const isClear = entry.status === "waiting" || (count !== null && count === 0);
    if (version > task.latestVersion && isClear && !lifecycleReset) {
      resetPathTaskLifecycle(task);
      if (serverGeneration !== null) task.serverGeneration = serverGeneration;
      lifecycleReset = true;
    }
    const advanced = version > task.latestVersion || lifecycleReset;
    if (advanced) task.latestVersion = version;
    if (advanced && isClear) {
      // The clear metadata is authoritative and immediate: no geometry fetch
      // can win a race with it.  A lifecycle reset above already cleared.
      task.appliedVersion = Math.max(task.appliedVersion, version);
      task.latestCleared = true;
      if (!lifecycleReset) {
        if (task.owner === "mapping") clearMappingPath();
        else if (task.owner === "mapping_extra") clearMappingExtraPath(task.key);
        else clearPath(task.key);
      }
      return;
    }
    task.latestCleared = false;
    if (!task.inFlight) requestPath(task.key, task);
  }

  function notePathEntry(entry) {
    const topic = typeof entry.layer === "string" ? entry.layer : "";
    if (!topic) return;
    if (topic === "mapping_path") {
      applyPathMetadata(mappingPathTask, entry);
      return;
    }
    const inNav = (getPathTopics() || []).includes(topic);
    const inMappingExtra = (getMappingExtraPaths() || []).includes(topic);
    if (!inNav && !inMappingExtra) {
      // Never create an arbitrary path resource from an event.
      return;
    }
    if (inNav) applyPathMetadata(ensurePathTask(topic), entry);
    if (inMappingExtra) applyPathMetadata(ensureMappingExtraPathTask(topic), entry);
  }

  function poseRevision(entry, pose) {
    return JSON.stringify([
      Number(entry.version),
      numeric(entry.generation),
      entry.status === undefined ? null : entry.status,
      entry.frame_id === undefined ? null : entry.frame_id,
      pose && typeof pose === "object" ? numeric(pose.x) : null,
      pose && typeof pose === "object" ? numeric(pose.y) : null,
      pose && typeof pose === "object" ? numeric(pose.z) : null,
      pose && typeof pose === "object" ? numeric(pose.yaw) : null,
      pose && typeof pose === "object" ? numeric(pose.stamp) : null,
      // Body attitude drives the tilted perception-window outline, so a
      // corrected orientation must count as a new pose at one version.
      pose && typeof pose === "object" ? numeric(pose.qx) : null,
      pose && typeof pose === "object" ? numeric(pose.qy) : null,
      pose && typeof pose === "object" ? numeric(pose.qz) : null,
      pose && typeof pose === "object" ? numeric(pose.qw) : null,
      pose?.vehicle_pose ?? null,
    ]);
  }

  function notePoseEntry(entry) {
    const kind = entry.layer === "mapping" ? "mapping" : "nav";
    const version = Number(entry.version);
    const serverGeneration = numeric(entry.generation);
    let lifecycleReset = false;
    if (serverGeneration !== null) {
      if (poseGeneration[kind] !== null && serverGeneration < poseGeneration[kind]) return;
      if (
        poseGeneration[kind] !== null &&
        serverGeneration !== poseGeneration[kind]
      ) {
        poseApplied[kind] = -1;
        poseCleared[kind] = true;
        poseSignature[kind] = null;
        clearPose(kind);
        lifecycleReset = true;
      }
      poseGeneration[kind] = serverGeneration;
    }
    if (!Number.isFinite(version)) return;
    if (version < poseApplied[kind] && !lifecycleReset) return;
    const pose = entry.pose && typeof entry.pose === "object" ? entry.pose : null;
    const signature = poseRevision(entry, pose);
    if (
      !lifecycleReset &&
      version === poseApplied[kind] &&
      signature === poseSignature[kind]
    ) {
      // The server refreshes "age" on every metadata snapshot.  An equal
      // version with no meaningful change is not a new pose and must not
      // re-apply the transform or clear a waiting/cleared state.
      return;
    }
    if (entry.status === "waiting" || !pose) {
      poseApplied[kind] = Math.max(poseApplied[kind], version);
      poseSignature[kind] = signature;
      if (!poseCleared[kind]) clearPose(kind);
      poseCleared[kind] = true;
      return;
    }
    const x = numeric(pose.x);
    const y = numeric(pose.y);
    const z = numeric(pose.z);
    const yaw = numeric(pose.yaw);
    if (x === null || y === null || z === null || yaw === null) {
      // Never turn missing odometry into a fake origin.
      poseApplied[kind] = Math.max(poseApplied[kind], version);
      poseSignature[kind] = signature;
      if (!poseCleared[kind]) clearPose(kind);
      poseCleared[kind] = true;
      return;
    }
    poseApplied[kind] = Math.max(poseApplied[kind], version);
    poseSignature[kind] = signature;
    poseCleared[kind] = false;
    // The quaternion is optional: servers that only publish yaw keep the
    // horizontal fallback outline instead of failing the whole pose.
    const attitude = {};
    for (const [key, value] of [
      ["qx", pose.qx], ["qy", pose.qy], ["qz", pose.qz], ["qw", pose.qw],
    ]) {
      const parsed = numeric(value);
      if (parsed !== null) attitude[key] = parsed;
    }
    const hasAttitude = ["qx", "qy", "qz", "qw"].every(
      (key) => attitude[key] !== undefined,
    );
    applyPose(kind, {
      pose: { x, y, z, yaw, ...(hasAttitude ? attitude : {}) },
      ...(pose.vehicle_pose ? { vehicle_pose: pose.vehicle_pose } : {}),
      status: entry.status,
      frame_id: entry.frame_id,
      age: numeric(pose.age),
      stamp: numeric(pose.stamp),
    });
  }

  function noteCloudMetadata(entries, epoch) {
    const epochState = observeEpoch(epoch);
    if (epochState === "stale") return;
    if (epochState === "new") resetAllResources();
    if (!Array.isArray(entries)) return;
    for (const entry of entries) {
      if (!entry) continue;
      if (entry.group === "nav" || entry.group === "mapping") {
        noteCloudEntry(entry);
      } else if (entry.group === "path") {
        notePathEntry(entry);
      } else if (entry.group === "pose") {
        notePoseEntry(entry);
      }
    }
  }

  function drainCloudTasks(at, started) {
    for (const task of cloudTasks.values()) {
      if (task.inFlight || task.latestVersion <= task.appliedVersion) continue;
      if (task.retryAt && at < task.retryAt) continue;
      const request = requestCloudLayer(task);
      if (request) started.push(request);
    }
  }

  function pollCloudFallback(group, names) {
    const started = [];
    for (const name of Array.from(new Set(names || []))) {
      const layers = group === "nav" ? navigationLayers : mappingLayers;
      const layer = layers && layers[name];
      if (!layer || !layer.enabled) continue;
      if (group === "nav" && STATIC_NAVIGATION_LAYERS.has(name) && layer.staticLoaded) continue;
      const task = ensureCloudTask(group, name);
      if (task.inFlight) continue;
      task.retryAt = 0;
      const request = requestCloudLayer(task, { force: true });
      if (request) started.push(request);
    }
    return started;
  }

  function requestPath(topic, task, { force = false } = {}) {
    if (task.owner === "nav" && pathTasks.get(topic) !== task) return null;
    if (task.owner === "mapping_extra" && mappingExtraPathTasks.get(topic) !== task) return null;
    if (task.inFlight || isHidden()) return null;
    if (!pathTaskVisible(task)) return null;
    if (!force && task.latestVersion <= task.appliedVersion) return null;
    if (task.retryAt && now() < task.retryAt) return null;
    task.retryAt = 0;
    task.inFlight = true;
    const generation = task.generation;
    const requestedVersion = task.latestVersion;
    const url = task.owner === "mapping"
      ? "/api/mapping/path"
      : `/api/path?topic=${encodeURIComponent(topic)}`;
    return (async () => {
      try {
        const data = await getJson(url);
        if (task.owner === "nav" && pathTasks.get(topic) !== task) return;
        if (task.owner === "mapping_extra" && mappingExtraPathTasks.get(topic) !== task) return;
        const epochState = observeEpoch(data && data.epoch);
        if (epochState === "stale") return;
        if (epochState === "new") {
          resetAllResources();
          const adoptedVersion = numeric(data && data.version);
          const adoptedGeneration = numeric(data && data.generation);
          if (adoptedGeneration !== null) task.serverGeneration = adoptedGeneration;
          if (adoptedVersion !== null) {
            task.latestVersion = Math.max(task.latestVersion, adoptedVersion);
          }
        } else if (task.generation !== generation) {
          return; // lifecycle reset while this response was in flight
        }
        if (!pathTaskVisible(task)) return;
        const responseGeneration = numeric(data && data.generation);
        if (
          responseGeneration !== null &&
          task.serverGeneration !== null &&
          responseGeneration !== task.serverGeneration
        ) {
          return; // response from an older lifecycle generation
        }
        const responseVersion = numeric(data && data.version);
        if (task.latestCleared && requestedVersion < task.latestVersion) {
          return;
        }
        const points = Array.isArray(data.points) ? data.points : [];
        if (task.owner === "mapping") applyMappingPath(points);
        else if (task.owner === "mapping_extra") applyMappingExtraPath(topic, points);
        else applyPath(topic, points);
        task.retryAt = 0;
        if (responseVersion !== null) {
          task.latestVersion = Math.max(task.latestVersion, responseVersion);
        }
        const appliedVersion = epochState === "new"
          ? (responseVersion === null ? -1 : responseVersion)
          : (responseVersion === null ? requestedVersion : Math.max(requestedVersion, responseVersion));
        if (task.appliedVersion < appliedVersion) {
          task.appliedVersion = appliedVersion;
        }
      } catch (_error) {
        // Keep the last path but retry a failed revision only after a bounded
        // delay; no spinner and no request loop.
        if (task.generation === generation) task.retryAt = now() + 1000;
      } finally {
        task.inFlight = false;
        if (task.latestVersion > task.appliedVersion) {
          if (!task.retryAt || now() >= task.retryAt) requestPath(topic, task);
        }
      }
    })();
  }

  function drainPathTasks(at, started) {
    if (isHidden()) return;
    if (getView() === "3d") syncPathTasks();
    if (getView() === "mapping") syncMappingExtraPathTasks();
    for (const task of pathTasks.values()) {
      if (task.inFlight || task.latestVersion <= task.appliedVersion) continue;
      if (task.retryAt && at < task.retryAt) continue;
      const request = requestPath(task.key, task);
      if (request) started.push(request);
    }
    for (const task of mappingExtraPathTasks.values()) {
      if (task.inFlight || task.latestVersion <= task.appliedVersion) continue;
      if (task.retryAt && at < task.retryAt) continue;
      const request = requestPath(task.key, task);
      if (request) started.push(request);
    }
    if (
      !mappingPathTask.inFlight &&
      mappingPathTask.latestVersion > mappingPathTask.appliedVersion &&
      (!mappingPathTask.retryAt || at >= mappingPathTask.retryAt)
    ) {
      const request = requestPath("mapping_path", mappingPathTask);
      if (request) started.push(request);
    }
  }

  function pollPathFallback(names) {
    const started = [];
    const inMapping = getView() === "mapping";
    const topics = Array.from(new Set(
      names || (inMapping ? ["mapping_path", ...(getMappingExtraPaths() || [])] : getPathTopics()) || [],
    ));
    for (const topic of topics) {
      const task = (inMapping && topic !== "mapping_path")
        ? ensureMappingExtraPathTask(topic)
        : ensurePathTask(topic);
      if (task.inFlight || !pathTaskVisible(task)) continue;
      task.retryAt = 0;
      const request = requestPath(topic, task, { force: true });
      if (request) started.push(request);
    }
    return started;
  }

  function pollFallback(desired) {
    const started = [];
    if (desired && desired.group && Array.isArray(desired.layers)) {
      started.push(...pollCloudFallback(desired.group, desired.layers));
    }
    started.push(...pollPathFallback(desired && desired.paths));
    return started;
  }

  function tick(at = now()) {
    const started = [];
    // Catch up any revision that arrived while a previous fetch was in flight.
    // This does not impose a cadence: each loop only starts a fetch when a
    // newer revision is actually pending and the resource has no request open.
    drainCloudTasks(at, started);
    drainPathTasks(at, started);
    return started;
  }

  function invalidateNavigationLayer(name) {
    const layer = navigationLayers[name];
    if (layer) {
      layer.points3d = [];
      layer.lastFetch3d = 0;
      layer.staticLoaded = false;
    }
    const task = cloudTasks.get(cloudKey("nav", name));
    if (task) {
      task.generation += 1;
      task.latestVersion = -1;
      task.appliedVersion = -1;
      task.requestedVersion = -1;
      task.retryAt = 0;
    }
  }

  function invalidateNavigationLayers(names = Object.keys(navigationLayers)) {
    for (const name of names) invalidateNavigationLayer(name);
  }

  function invalidatePaths() {
    syncPathTasks();
    for (const [topic, task] of pathTasks) {
      invalidateTask(task);
      task.latestVersion = -1;
      task.appliedVersion = -1;
      task.serverGeneration = null;
      clearPath(topic);
    }
  }

  function invalidateMappingExtraPaths() {
    syncMappingExtraPathTasks();
    for (const [topic, task] of mappingExtraPathTasks) {
      invalidateTask(task);
      task.latestVersion = -1;
      task.appliedVersion = -1;
      task.serverGeneration = null;
      clearMappingExtraPath(topic);
    }
  }

  function invalidateMappingState() {
    for (const name of Object.keys(mappingLayers || {})) {
      const layer = mappingLayers[name];
      if (layer) {
        layer.points3d = [];
        if (Array.isArray(layer.colors)) layer.colors = [];
        layer.lastFetch3d = 0;
      }
      const task = cloudTasks.get(cloudKey("mapping", name));
      if (task) {
        task.generation += 1;
        task.latestVersion = -1;
        task.appliedVersion = -1;
        task.requestedVersion = -1;
        task.serverGeneration = null;
        task.latestCleared = false;
        task.retryAt = 0;
      }
    }
    resetPathTaskLifecycle(mappingPathTask);
    clearMappingPath();
    invalidateMappingExtraPaths();
    poseApplied.mapping = -1;
    poseGeneration.mapping = null;
    poseCleared.mapping = false;
    poseSignature.mapping = null;
    clearPose("mapping");
  }

  return {
    tick,
    noteCloudMetadata,
    pollCloudFallback,
    pollFallback,
    invalidateNavigationLayer,
    invalidateNavigationLayers,
    invalidatePaths,
    invalidateMappingExtraPaths,
    invalidateMappingState,
  };
}

function createCloudStreamController({
  EventSourceCtor = (typeof EventSource === "function" ? EventSource : null),
  getDesired,
  onMetadata = () => {},
  onFallback = () => {},
  fallbackIntervalMs = 1000,
  reconnectDelayMs = 1000,
  maxReconnectDelayMs = 10000,
  setTimer = (fn, ms) => setTimeout(fn, ms),
  clearTimer = (id) => clearTimeout(id),
  setIntervalFn = (fn, ms) => setInterval(fn, ms),
  clearIntervalFn = (id) => clearInterval(id),
} = {}) {
  let current = null;
  let activeSignature = "";
  let reconnectTimer = null;
  let fallbackTimer = null;
  let fallbackSignature = "";
  let failures = 0;

  function desiredSignature(desired) {
    if (!desired) return "";
    const layers = Array.isArray(desired.layers) ? desired.layers : [];
    const paths = Array.isArray(desired.paths)
      ? desired.paths.slice().sort()
      : [];
    return JSON.stringify([
      desired.group || "",
      layers,
      paths,
      desired.pose || false,
    ]);
  }

  function streamUrl(desired) {
    const layers = Array.isArray(desired.layers) ? desired.layers : [];
    const paths = Array.isArray(desired.paths) ? desired.paths : [];
    const params = new URLSearchParams();
    params.set("group", desired.group || "nav");
    if (layers.length) params.set("layers", layers.join(","));
    else params.set("clouds", "0");
    if (paths.length) params.set("paths", paths.join(","));
    if (desired.pose) params.set("pose", desired.pose === true ? "1" : String(desired.pose));
    return `/api/cloud/events?${params.toString()}`;
  }

  function hasResources(desired) {
    if (!desired) return false;
    return Boolean(
      (Array.isArray(desired.layers) && desired.layers.length) ||
      (Array.isArray(desired.paths) && desired.paths.length) ||
      desired.pose,
    );
  }

  function parse(event, record) {
    // Ignore a callback queued on a closed/replaced EventSource.  Without this
    // guard an old server session could still mutate the current task cursors.
    if (current !== record) return;
    try {
      const payload = JSON.parse(event.data);
      if (payload && Array.isArray(payload.layers)) {
        const epoch = typeof payload.epoch === "string" ? payload.epoch : "";
        onMetadata(payload.layers, epoch);
      }
    } catch (_error) {
      // A malformed metadata event is ignored; the next snapshot/reconnect is
      // authoritative and no stale geometry is marked as handled.
    }
  }

  function stopFallback() {
    if (fallbackTimer !== null) {
      clearIntervalFn(fallbackTimer);
      fallbackTimer = null;
    }
    fallbackSignature = "";
  }

  function startFallback(desired) {
    if (fallbackTimer !== null || !desired) return;
    fallbackSignature = desiredSignature(desired);
    onFallback(desired);
    fallbackTimer = setIntervalFn(() => {
      // The checked layers stay live while the tab is hidden; only a closed
      // page (the stream dies with it) stops the demand renewal.
      const latest = getDesired();
      if (!latest || desiredSignature(latest) !== fallbackSignature) return;
      onFallback(latest);
    }, fallbackIntervalMs);
  }

  function clearReconnect() {
    if (reconnectTimer !== null) {
      clearTimer(reconnectTimer);
      reconnectTimer = null;
    }
  }

  function close() {
    clearReconnect();
    stopFallback();
    const previous = current;
    current = null;
    activeSignature = "";
    if (previous) {
      try {
        previous.source.close();
      } catch (_error) {
        // Already closed.
      }
    }
  }

  function connect(desired) {
    const signature = desiredSignature(desired);
    if (!EventSourceCtor) {
      startFallback(desired);
      return;
    }
    const source = new EventSourceCtor(streamUrl(desired));
    const record = { source, signature, group: desired.group, layers: desired.layers };
    current = record;
    source.addEventListener("snapshot", (event) => parse(event, record));
    source.addEventListener("cloud", (event) => parse(event, record));
    source.onopen = () => {
      if (current !== record) return;
      failures = 0;
      stopFallback();
    };
    source.onerror = () => {
      if (current !== record) return;
      failures += 1;
      // Even while the native EventSource is still CONNECTING, repeated errors
      // activate the bounded fallback.  A successful onopen stops it again.
      if (failures >= 2) startFallback(desired);
      const closedState = typeof EventSourceCtor.CLOSED === "number" ? EventSourceCtor.CLOSED : 2;
      if (source.readyState !== closedState) return; // EventSource reconnects itself
      current = null;
      try {
        source.close();
      } catch (_error) {
        // Already closed.
      }
      const delay = Math.min(maxReconnectDelayMs, reconnectDelayMs * Math.max(1, failures));
      reconnectTimer = setTimer(() => {
        reconnectTimer = null;
        const latest = getDesired();
        if (!latest) {
          close();
          return;
        }
        if (desiredSignature(latest) !== signature) {
          sync();
          return;
        }
        connect(latest);
      }, delay);
    };
  }

  function sync() {
    const desired = getDesired();
    if (!hasResources(desired)) {
      close();
      return;
    }
    const signature = desiredSignature(desired);
    if (
      signature === activeSignature &&
      (current !== null || reconnectTimer !== null || fallbackTimer !== null)
    ) {
      return;
    }
    close();
    activeSignature = signature;
    connect(desired);
  }

  return {
    sync,
    close,
    isOpen: () => current !== null,
    get signature() { return activeSignature; },
  };
}
// --- End data refresh scheduler

const refreshController = createRefreshController({
  now: () => Date.now(),
  getJson,
  getCloudLayer,
  getView: () => state.view,
  navigationLayers: LAYERS,
  mappingLayers: MAPPING_LAYERS,
  getPathTopics: () => state.pathTopics,
  getMappingExtraPaths: () => [
    "exploration_local_path",
    "exploration_global_path",
    ...(state.explorationTrajectoryTopic ? [state.explorationTrajectoryTopic] : []),
  ],
  pathsVisible: (topic) => {
    const isPredicted = Boolean(
      state.trajectoryTopic && topic === state.trajectoryTopic,
    ) || Boolean(
      state.probeTrajectoryTopic && topic === state.probeTrajectoryTopic,
    );
    const enabled = isPredicted ? state.showTrajectory : state.showPaths;
    return enabled && !state.hideCompletedPaths;
  },
  mappingPathVisible: () => state.showMappingPath,
  mappingExtraPathVisible: (topic) => (
    state.explorationTrajectoryTopic && topic === state.explorationTrajectoryTopic
      ? state.showExplorationTrajectory
      : state.showExplorationPaths
  ),
  isHidden: () => document.hidden,
  applyNavigationLayer(name, layer) {
    if (layer.points3d.length) state.mapSceneCleared = false;
    updateLayerObject(name);
  },
  applyMappingLayer(name) {
    updateMappingLayerObject(name);
  },
  applyPath(topic, points) {
    const isPredicted = Boolean(
      state.trajectoryTopic && topic === state.trajectoryTopic,
    ) || Boolean(
      state.probeTrajectoryTopic && topic === state.probeTrajectoryTopic,
    );
    const enabled = isPredicted ? state.showTrajectory : state.showPaths;
    if (!enabled || state.hideCompletedPaths || state.view !== "3d") return;
    state.paths[topic] = points;
    updatePaths();
  },
  applyMappingPath(points) {
    if (state.view !== "mapping" || !state.showMappingPath) return;
    state.mappingPath = points;
    updateMappingPath();
  },
  applyMappingExtraPath(topic, points) {
    const isTrajectory = Boolean(
      state.explorationTrajectoryTopic && topic === state.explorationTrajectoryTopic,
    );
    const enabled = isTrajectory ? state.showExplorationTrajectory : state.showExplorationPaths;
    if (state.view !== "mapping" || !enabled) return;
    state.mappingExtraPaths[topic] = points;
    updateMappingExplorationPaths();
  },
  applyPose(kind, odom) {
    if (kind === "mapping") updateMappingPose(odom);
    else updateNavigationPose(odom);
  },
  clearPath(topic) {
    delete state.paths[topic];
    updatePaths();
  },
  clearMappingPath() {
    state.mappingPath = [];
    updateMappingPath();
  },
  clearMappingExtraPath(topic) {
    delete state.mappingExtraPaths[topic];
    updateMappingExplorationPaths();
  },
  clearPose(kind) {
    if (kind === "mapping") updateMappingPose(null);
    else updateNavigationPose(null);
  },
});

function desiredCloudStream() {
  // Checked layers stay live even while the tab is hidden; the backend keeps
  // their subscriptions and caches so returning does not reload anything.
  if (state.view === "3d") {
    if (state.vehicle?.active === "dual") return null;
    const layers = Object.keys(LAYERS).filter((name) => LAYERS[name].enabled);
    const topics = Array.isArray(state.pathTopics) ? state.pathTopics : [];
    // Like a layer checkbox, disabling the predicted trajectory removes it
    // from the stream so no path metadata or snapshot is requested.
    const paths = topics.filter((topic) =>
      (state.trajectoryTopic && topic === state.trajectoryTopic) ||
      (state.probeTrajectoryTopic && topic === state.probeTrajectoryTopic)
        ? state.showTrajectory
        : true,
    );
    return {
      group: "nav",
      layers,
      paths,
      pose: "nav",
    };
  }
  if (state.view === "mapping") {
    const layers = Object.keys(MAPPING_LAYERS).filter((name) => MAPPING_LAYERS[name].enabled);
    const paths = ["mapping_path"];
    if (state.showExplorationPaths) {
      paths.push("exploration_local_path", "exploration_global_path");
    }
    if (state.showExplorationTrajectory && state.explorationTrajectoryTopic) {
      paths.push(state.explorationTrajectoryTopic);
    }
    return {
      group: "mapping",
      layers,
      paths,
      pose: "mapping",
    };
  }
  return null;
}

const cloudStreamController = createCloudStreamController({
  getDesired: desiredCloudStream,
  onMetadata: (entries, epoch) => refreshController.noteCloudMetadata(entries, epoch),
  onFallback: (desired) => {
    void refreshController.pollFallback(desired);
    // Pose is inline in SSE; only the no-EventSource fallback needs the GET.
    void pollPose();
  },
});

function syncCloudStream() {
  cloudStreamController.sync();
}

async function pollMappingState() {
  if (state.view !== "mapping") return;
  try {
    const data = await getJson("/api/mapping/state");
    updateMappingStatus(data);
    updateSaveMapStatus(data.save_map);
    updateRecordingStatus(data.recording);
  } catch (_error) {
    updateMappingStatus(null);
    updateSaveMapStatus(null);
    updateRecordingStatus(null);
  }
}

let poseFallbackInFlight = false;

async function pollPose() {
  // Fallback only when EventSource is unavailable; never a normal timer.
  if (poseFallbackInFlight || state.view === "system" || document.hidden) return;
  poseFallbackInFlight = true;
  const previousNav = state.odom;
  const previousMapping = state.mappingOdom;
  try {
    const data = await timedGetJson("/api/pose");
    if (state.view === "system" || document.hidden) return;
    const entries = [];
    for (const [kind, field] of [["nav", "odom"], ["mapping", "mapping_odom"]]) {
      const odom = data && data[field];
      if (!odom) continue;
      entries.push({
        group: "pose", layer: kind,
        version: odom.version, generation: odom.generation,
        status: odom.status, frame_id: odom.frame_id,
        pose: odom.pose ? { ...odom.pose, age: odom.age, stamp: odom.stamp } : null,
      });
    }
    refreshController.noteCloudMetadata(entries, data && data.epoch);
  } catch (_error) {
    if (!document.hidden && state.view !== "system" && state.odom === previousNav && state.mappingOdom === previousMapping) {
      updateLivePose(null);
    }
  } finally {
    poseFallbackInFlight = false;
  }
}

// Pose metadata suppresses age-only refreshes, so the received age is anchored
// to a browser-monotonic instant.  The quiet HUD tick can then keep the age
// advancing without applying the pose or touching any marker/geometry.  Using
// a browser-only duration also makes this independent of server/browser clock
// skew.
const poseAgeAnchors = { nav: null, mapping: null };

function poseAgeNow() {
  if (typeof performance !== "undefined" && performance && typeof performance.now === "function") {
    return performance.now();
  }
  return Date.now();
}

function poseAgeText(kind, now = poseAgeNow()) {
  const anchor = poseAgeAnchors[kind];
  if (!anchor) return "--";
  return `${fmt(anchor.age + Math.max(0, now - anchor.at) / 1000, 1)} s`;
}

function rememberPoseAge(kind, odom) {
  const age =
    odom && typeof odom.age === "number" && Number.isFinite(odom.age)
      ? Math.max(0, odom.age)
      : null;
  poseAgeAnchors[kind] = age === null ? null : { age, at: poseAgeNow() };
}

function refreshPoseAgeDisplay(now = poseAgeNow()) {
  if (document.hidden || state.view === "system") return;
  document.getElementById("odomAge").textContent = poseAgeText("nav", now);
  document.getElementById("mappingOdomAge").textContent = poseAgeText("mapping", now);
}

function updateNavigationPose(odom) {
  state.odom = odom && odom.pose ? odom : null;
  const pose = state.odom ? state.odom.pose : null;
  document.getElementById("poseX").textContent = pose ? fmt(pose.x) : "--";
  document.getElementById("poseY").textContent = pose ? fmt(pose.y) : "--";
  document.getElementById("poseZ").textContent = pose ? fmt(pose.z) : "--";
  document.getElementById("poseYaw").textContent = pose ? fmt(pose.yaw, 3) : "--";
  rememberPoseAge("nav", state.odom);
  document.getElementById("odomAge").textContent = poseAgeText("nav");
  updateVehicleMarker();
  updatePerceptionWindow();
}

function updateMappingPose(odom) {
  state.mappingOdom = odom && odom.pose ? odom : null;
  const pose = state.mappingOdom ? state.mappingOdom.pose : null;
  document.getElementById("mappingPoseX").textContent = pose ? fmt(pose.x) : "--";
  document.getElementById("mappingPoseY").textContent = pose ? fmt(pose.y) : "--";
  document.getElementById("mappingPoseZ").textContent = pose ? fmt(pose.z) : "--";
  document.getElementById("mappingPoseYaw").textContent = pose ? fmt(pose.yaw, 3) : "--";
  rememberPoseAge("mapping", state.mappingOdom);
  document.getElementById("mappingOdomAge").textContent = poseAgeText("mapping");
  updateMappingVehicleMarker();
}

function updateLivePose(data) {
  updateNavigationPose(data && data.odom);
  updateMappingPose(data && data.mapping_odom);
}

function updateDualTeleopBanner() {
  const banner = document.getElementById("dualTeleopBanner");
  if (!banner) return;
  const activeNav = state.view === "3d" && mappingJoystickVisibility.requested;
  if (!activeNav) {
    banner.hidden = true;
    return;
  }
  const isDual = state.vehicle?.active === "dual";
  if (isDual && dualView.focus !== "diff_drive" && dualView.focus !== "ackermann") {
    banner.hidden = true;
    return;
  }
  const label = !isDual ? (state.vehicle?.active === "ackermann" ? "阿克曼车" : "差速车") :
    (dualView.focus === "ackermann" ? "阿克曼车" : "差速车");
  const running = isDual && dualView.mission?.status === 1;
  banner.textContent = running ? `遥控已武装：${label}（推动摇杆将自动暂停协同任务）` : `正在遥控：${label}`;
  banner.dataset.robot = isDual ? dualView.focus : (state.vehicle?.active || "diff_drive");
  banner.hidden = false;
}

function updateDockControls() {
  const dock = document.getElementById("mapDock");
  if (!dock) return;
  const isDual = state.vehicle?.active === "dual";
  dock.hidden = state.view !== "3d";
  const cameraTools = document.getElementById("mapCameraTools");
  if (cameraTools) cameraTools.hidden = state.view === "system";
  const workbenchMap = state.view === "mapping" || (isDual && state.view === "3d");
  scene.background.setHex(workbenchMap ? WORKBENCH_MAP_BACKGROUND : SCENE_BG);
  const focusGroup = document.getElementById("dockFocusGroup");
  const focusSep = document.getElementById("dockFocusSep");
  if (focusGroup) {
    focusGroup.hidden = !isDual;
    for (const btn of focusGroup.querySelectorAll("[data-dock-focus]")) {
      btn.classList.toggle("active", btn.dataset.dockFocus === dualView.focus);
    }
  }
  if (focusSep) focusSep.hidden = !isDual;
  const modeSeg = document.getElementById("modeSegment");
  if (modeSeg) {
    const initBtn = modeSeg.querySelector('[data-mode="initial"]');
    if (initBtn) initBtn.disabled = isDual && dualView.focus === "mission";
    const goalBtn = modeSeg.querySelector('[data-mode="goal"]');
    const missionRunning = isDual && dualView.mission?.status === 1;
    const singleGoalBlocked = isDual && dualView.focus !== "mission" && missionRunning;
    if (goalBtn) {
      goalBtn.disabled = singleGoalBlocked;
      goalBtn.title = singleGoalBlocked ? "协同任务运行中，请先暂停再向单车发点" : "";
    }
    if (singleGoalBlocked && state.mode === "goal") {
      setMode("view");
    }
    if (!dock.hidden && modeSegmentControl) modeSegmentControl.sync();
  }
  updateDockConfirm();
}

function updateDockConfirm() {
  const box = document.getElementById("dockConfirm");
  if (!box) return;
  const isDual = state.vehicle?.active === "dual";
  const missionAdd = isDual && dualView.focus === "mission" && state.mode === "goal";
  const show = state.view === "3d" && state.mode !== "view" && Boolean(state.selection) && !missionAdd;
  box.hidden = !show;
  if (!show) return;
  const labelEl = document.getElementById("dockConfirmText");
  const targetName = isDual ? (dualView.focus === "ackermann" ? "[阿克曼] " : "[差速] ") : "";
  const verb = state.mode === "initial" ? "重定位" : "目标点";
  if (labelEl && state.selection) {
    labelEl.textContent = `${targetName}${verb} (${fmt(state.selection.x)}, ${fmt(state.selection.y)}, ${fmt(state.selection.z)})`;
  }
}

function updateStatus(data) {
  if (updateVehicleSelector(data.vehicle)) return;
  const isDual = state.vehicle?.active === "dual";
  document.querySelector(".app")?.classList.toggle("dual-mode", isDual);
  if (isDual) {
    layerGroup.visible = pathGroup.visible = vehicleGroup.visible = false;
    singleSimSceneGroup.visible = false;
    singleOfflineGridGroup.visible = false;
    const focus = dualView.focus;
    dualView.update(data, state.view === "3d", state);
    syncUnifiedMappingTargets(data);
    updateNavigationControls(data.mission?.status === 1 || focus === "mission" ?
      null : data.vehicles?.[focus]?.navigation_control);
    updatePublishPoseButton();
    updateMappingJoystickToggle();
    updateDockControls();
    return;
  }
  applySingleSimSceneVisibility();
  applySingleOfflineGridVisibility();
  if (state.view === "3d") {
    refreshSingleSimScene(data.selected_map || "");
    refreshSingleOfflineGridTerrain(data.selected_map || "");
  }
  updateDockControls();
  // Pose is applied only from the SSE snapshot/event.  A slower /api/state poll
  // must never overwrite a newer pushed pose.
  state.navigationAction = data.navigation_action || null;
  state.perceptionWindow = data.perception_window || null;
  updatePerceptionWindow();
  updateNavigationReadiness(data.navigation_ready, data.planner_result);
  if (!state.navigationPlannerPending) {
    state.navigationPlanner =
      data.navigation_planner === "grid" ? "grid" : "original";
  }
  updateNavigationPlannerPicker();
  updateTargetPoseDisplay();
  maybeClearGoalFromActionStatus();
  updateNavigationControls(data.navigation_control);

  const sources = document.getElementById("sources");
  sources.innerHTML = "";
  Object.entries(data.layers || {}).forEach(([name, summary]) => sources.appendChild(sourceRow(name, summary)));
  Object.entries(data.paths || {}).forEach(([name, summary]) => sources.appendChild(sourceRow(name, summary)));
  sources.appendChild(sourceRow("odom", data.odom));
  if (mapSourcesAreWaiting(data.layers || {})) {
    clearMapSceneState();
  }
  // Topic names still come from status polling, but path downloads are driven
  // by metadata revisions.  A topic-list change only reconnects the stream.
  state.trajectoryTopic =
    typeof data.trajectory_topic === "string" ? data.trajectory_topic : "";
  state.probeTrajectoryTopic =
    typeof data.probe_trajectory_topic === "string"
      ? data.probe_trajectory_topic
      : "";
  const topics = Object.keys(data.paths || {});
  const topicsChanged = topics.join("|") !== (state.pathTopics || []).join("|");
  state.pathTopics = topics;
  if (topicsChanged) syncCloudStream();
}

function updateVehicleSelector(vehicle) {
  if (vehicle?.session) {
    if (state.vehicle && vehicle.session !== state.vehicle.session) {
      window.location.reload();
      return true;
    }
    state.vehicle = vehicle;
  }
  const select = document.getElementById("vehicleSelect");
  const note = document.getElementById("vehicleStatus");
  if (!select || !note) return false;
  if (!state.vehicleSwitchPending && state.vehicle) {
    select.value = state.vehicle.active;
  }
  select.disabled = state.vehicleSwitchPending || !state.vehicle?.available;
  const text = state.vehicleSwitchPending ? "正在切换车辆…" :
    (state.vehicleSwitchError || state.vehicle?.blocked_reason || "");
  note.textContent = text;
  note.hidden = !text;
  note.classList.toggle("error", Boolean(state.vehicleSwitchError));
  for (const target of state.vehicle?.unavailable_targets || []) updateManagedProcessButton(target);
  return false;
}

async function selectVehicle(vehicle) {
  if (!state.vehicle?.available || state.vehicleSwitchPending || vehicle === state.vehicle.active) return;
  state.vehicleSwitchPending = true;
  state.vehicleSwitchError = "";
  updateVehicleSelector();
  try {
    await stopTeleop("vehicle switch");
    await postJson("/api/vehicle", { vehicle });
    const deadline = Date.now() + 10000;
    while (Date.now() < deadline) {
      const current = await getJson("/api/vehicle").catch(() => null);
      if (current?.active === vehicle && current.session !== state.vehicle.session) {
        window.location.reload();
        return;
      }
      await new Promise((resolve) => window.setTimeout(resolve, 250));
    }
    throw new Error("等待车辆切换超时，请刷新页面查看当前车辆");
  } catch (error) {
    state.vehicleSwitchError = error.message;
  }
  state.vehicleSwitchPending = false;
  updateVehicleSelector();
}

function updateExplorationDisplay(data) {
  const statusEl = document.getElementById("explorationStatus");
  const wpX = document.getElementById("explorationWpX");
  const wpY = document.getElementById("explorationWpY");
  const wpZ = document.getElementById("explorationWpZ");
  if (!statusEl || !wpX || !wpY || !wpZ) return;

  const exploration = data && data.exploration ? data.exploration : null;
  const waypoint = exploration && exploration.waypoint ? exploration.waypoint : null;
  state.explorationState = exploration;
  state.explorationWaypoint = waypoint;

  const running = Boolean(
    (exploration && typeof exploration.running === "boolean" && exploration.running) ||
    state.explorationRunning,
  );
  if (!running && !waypoint && !(exploration && exploration.finished)) {
    statusEl.textContent = "未启动";
  } else if (exploration && exploration.finished) {
    statusEl.textContent = "探索完成";
  } else if (waypoint) {
    statusEl.textContent = waypoint.status === "stale" ? "目标点数据较旧" : "探索中";
  } else {
    statusEl.textContent = "已启动，等待目标点...";
  }

  wpX.textContent = waypoint ? fmt(waypoint.x) : "--";
  wpY.textContent = waypoint ? fmt(waypoint.y) : "--";
  wpZ.textContent = waypoint ? fmt(waypoint.z) : "--";
  updateExplorationWaypoint();
}

function clearExplorationVisuals() {
  // Preserve already-built grid_terrain so stopping autonomous exploration
  // allows continuing manual mapping without losing the terrain visualization;
  // grid_terrain is cleared when mapping itself stops/restarts.
  ["frontier", "obstacles", "terrain", "gpu_ground"].forEach((name) => {
    if (!MAPPING_LAYERS[name]) return;
    MAPPING_LAYERS[name].points3d = [];
    if (Array.isArray(MAPPING_LAYERS[name].colors)) MAPPING_LAYERS[name].colors = [];
    MAPPING_LAYERS[name].lastFetch3d = 0;
    updateMappingLayerObject(name);
  });
  state.mappingExtraPaths = {};
  state.explorationWaypoint = null;
  state.explorationState = null;
  refreshController.invalidateMappingExtraPaths();
  updateMappingExplorationPaths();
  updateExplorationDisplay(null);
}

function updateMappingStatus(data) {
  // Mapping pose is pushed through the same revision stream; do not apply the
  // stale pose carried by this slower status payload.
  const sources = document.getElementById("mappingSources");
  sources.innerHTML = "";
  if (!data) {
    sources.appendChild(sourceRow("mapping", { status: "waiting", age: null, frame_id: "", count: 0 }));
    updateExplorationDisplay(null);
    return;
  }
  if (typeof data.trajectory_topic === "string" &&
      data.trajectory_topic !== state.explorationTrajectoryTopic) {
    state.explorationTrajectoryTopic = data.trajectory_topic;
    syncCloudStream();
  }
  Object.entries(data.layers || {}).forEach(([name, summary]) => sources.appendChild(sourceRow(name, summary)));
  sources.appendChild(sourceRow("path", data.path));
  Object.entries(data.exploration_paths || {}).forEach(([name, summary]) => {
    sources.appendChild(sourceRow(name, summary));
  });
  if (data.exploration && data.exploration.waypoint) {
    sources.appendChild(sourceRow("waypoint", { ...data.exploration.waypoint, count: 1 }));
  }
  sources.appendChild(sourceRow("odom", data.odom));
  updateExplorationDisplay(data);

  // M02/M03 Dual-Robot Cooperative Mapping & Exploration live telemetry + 3D overlays
  state.mappingVehicles = data.mapping_vehicles || null;
  state.coopExploreMarkers = Array.isArray(data.coop_explore_markers) ? data.coop_explore_markers : [];
  updateCoopMappingFleetUi();
  updateMappingVehicleMarker();
  updateMappingPath();
  updateMappingExplorationPaths();
  updateExplorationWaypoint();
  updateCoopFrontierMarkers();

  const pill = document.getElementById("coopMappingStatusPill");
  if (pill) {
    const active = Boolean(data.coop_mapping_running || data.coop_map);
    pill.textContent = active ? "M02/M03 运行中" : "融合待机";
    pill.className = `coop-badge ${active ? "is-good" : ""}`;
  }
  const cm = data.coop_map;
  const subEl = document.getElementById("coopSubmapCount");
  if (subEl) {
    const sd = cm?.submaps?.diff_drive ?? 0;
    const sa = cm?.submaps?.ackermann ?? 0;
    subEl.textContent = `${sd} / ${sa}`;
  }
  const loopEl = document.getElementById("coopInterLoops");
  if (loopEl) loopEl.textContent = cm ? `${cm.inter_loops ?? 0}` : "0";
  const icpEl = document.getElementById("coopIcpStats");
  if (icpEl) {
    if (cm && Number.isFinite(cm.last_rebuild_ms) && cm.last_rebuild_ms > 0) {
      const fit = Number.isFinite(cm.last_icp_fitness_m2) && cm.last_icp_fitness_m2 > 0
        ? `${cm.last_icp_fitness_m2.toFixed(3)}m² / ` : "";
      icpEl.textContent = `${fit}${cm.last_rebuild_ms.toFixed(1)}ms`;
    } else {
      icpEl.textContent = "--";
    }
  }
  const ce = data.coop_explore;
  const frEl = document.getElementById("coopFrontierStats");
  if (frEl) {
    frEl.textContent = ce
      ? `${ce.unified_frontiers ?? 0} / ${ce.exclusive_frontiers ?? 0}`
      : "0 / 0";
  }
  const covEl = document.getElementById("coopCoverageArea");
  if (covEl) {
    covEl.textContent = Number.isFinite(ce?.coverage?.total_m2)
      ? `${ce.coverage.total_m2.toFixed(1)} m²`
      : "--";
  }
  const dupEl = document.getElementById("coopDuplicateRatio");
  if (dupEl) {
    dupEl.textContent = Number.isFinite(ce?.coverage?.duplicate_ratio)
      ? `${(ce.coverage.duplicate_ratio * 100).toFixed(1)}%`
      : "--";
  }
  if (ce?.finished) {
    const expSt = document.getElementById("explorationStatus");
    if (expSt) expSt.textContent = "双车协同探索完成";
  } else if (ce && (ce.unified_frontiers > 0)) {
    const expSt = document.getElementById("explorationStatus");
    if (expSt) expSt.textContent = `协同探索中（${ce.unified_frontiers} 前沿）`;
  }
}

function updateSaveMapStatus(status) {
  const button = document.getElementById("openSaveMap");
  const result = document.getElementById("saveMapStatus");
  const tiledOption = document.getElementById("saveMapTiled");
  if (tiledOption && typeof status?.supports_tiled_map === "boolean") {
    tiledOption.disabled = !status.supports_tiled_map;
    tiledOption.closest("label").style.display = status.supports_tiled_map ? "" : "none";
  }
  const running = status && status.state === "running";
  button.disabled = !status || !status.available || running;
  if (running) {
    result.textContent = `正在保存至${status.destination ? ` ${status.destination}` : "所选目录"}…`;
  } else if (saveMapSubmissionError) {
    result.textContent = `地图保存失败（${saveMapSubmissionError}）`;
  } else if (status && (status.state === "succeeded" || status.state === "failed")) {
    result.textContent = status.message || (status.state === "succeeded" ? "地图已保存。" : "地图保存失败。");
  } else {
    result.textContent = status && status.available
      ? "可以保存地图。"
      : "启动建图后可保存地图。";
  }
  if (status && status.state) {
    // Pick up a newly saved map directory the moment the export succeeds.
    if (status.state === "succeeded" && state.saveMapState !== "succeeded") {
      refreshMaps(true);
    }
    state.saveMapState = status.state;
  }
}

function saveMapDestination(parent, name) {
  const base = parent === "/" ? "" : parent.replace(/\/+$/, "");
  return `${base}/${name}`;
}

function invalidateSaveMapDialog() {
  state.saveMapDialogSeq += 1;
  state.saveMapBrowseSeq += 1;
  state.saveMapBrowserWritable = false;
  const use = document.getElementById("saveMapBrowserUse");
  if (use) use.disabled = true;
}

function useSaveMapDirectory() {
  const directory = document.getElementById("saveMapDirectory");
  if (!directory) return;
  directory.value = state.saveMapBrowsePath || "";
  directory.setCustomValidity("");
  const browser = document.getElementById("saveMapBrowser");
  if (browser) browser.hidden = true;
  updateSaveMapOutput();
}

function updateSaveMapOutput() {
  const directory = document.getElementById("saveMapDirectory");
  const name = document.getElementById("saveMapName");
  const output = document.getElementById("saveMapOutput");
  if (!directory || !name || !output) return;
  const parent = directory.value.trim();
  const folder = name.value.trim();
  output.textContent = parent && folder ? `Output: ${saveMapDestination(parent, folder)}` : "";
}

function renderSaveMapBrowser() {
  const list = document.getElementById("saveMapBrowserList");
  const path = document.getElementById("saveMapBrowserPath");
  const up = document.getElementById("saveMapBrowserUp");
  const use = document.getElementById("saveMapBrowserUse");
  if (!list || !path || !up || !use) return;
  path.textContent = state.saveMapBrowsePath || "";
  list.replaceChildren();
  for (const entry of state.saveMapBrowserEntries || []) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "recording-browser-entry";
    button.textContent = entry.writable ? entry.name : `${entry.name} (not writable)`;
    button.addEventListener("click", () => loadSaveMapDirectory(entry.path));
    list.appendChild(button);
  }
  if (!(state.saveMapBrowserEntries || []).length) {
    const empty = document.createElement("p");
    empty.textContent = "No subdirectories.";
    list.appendChild(empty);
  }
  up.disabled = !state.saveMapBrowserParent;
  use.disabled = !state.saveMapBrowserWritable;
}

async function loadSaveMapDirectory(path, show = true) {
  const seq = ++state.saveMapBrowseSeq;
  const browser = document.getElementById("saveMapBrowser");
  const errorBox = document.getElementById("saveMapBrowserError");
  if (show && browser) browser.hidden = false;
  if (errorBox) errorBox.textContent = "";
  state.saveMapBrowserError = null;
  // A previously selected directory must not remain selectable while this
  // request is in flight. It is re-enabled only for the fresh response.
  state.saveMapBrowserWritable = false;
  const use = document.getElementById("saveMapBrowserUse");
  if (use) use.disabled = true;
  try {
    const data = await getJson(`/api/mapping/save_map/browse?path=${encodeURIComponent(path || "")}`);
    if (seq !== state.saveMapBrowseSeq) return;
    state.saveMapBrowsePath = data.path || "";
    state.saveMapBrowserParent = data.parent || null;
    state.saveMapBrowserWritable = Boolean(data.writable);
    state.saveMapBrowserEntries = data.entries || [];
    state.saveMapDefaultDirectory = data.default_directory || data.path || "";
    renderSaveMapBrowser();
  } catch (error) {
    if (seq !== state.saveMapBrowseSeq) return;
    state.saveMapBrowsePath = "";
    state.saveMapBrowserParent = null;
    state.saveMapBrowserWritable = false;
    state.saveMapBrowserEntries = [];
    state.saveMapBrowserError = `Cannot read directory: ${error.message}`;
    if (errorBox) errorBox.textContent = state.saveMapBrowserError;
    renderSaveMapBrowser();
  }
}

async function openSaveMapDialog() {
  saveMapSubmissionError = null;
  const dialog = document.getElementById("saveMapDialog");
  const directory = document.getElementById("saveMapDirectory");
  const browser = document.getElementById("saveMapBrowser");
  const errorBox = document.getElementById("saveMapBrowserError");
  if (errorBox) errorBox.textContent = "";
  state.saveMapBrowserError = null;
  if (directory) directory.setCustomValidity("");
  const name = document.getElementById("saveMapName");
  if (name) name.setCustomValidity("");
  if (browser) browser.hidden = true;
  const generation = ++state.saveMapDialogSeq;
  state.saveMapBrowseSeq += 1;
  updateSaveMapOutput();
  dialog.showModal();
  if (directory && !directory.value.trim()) {
    await loadSaveMapDirectory("", false);
    if (generation !== state.saveMapDialogSeq || !dialog.open) return;
    if (!directory.value.trim() && state.saveMapDefaultDirectory) {
      directory.value = state.saveMapDefaultDirectory;
      updateSaveMapOutput();
    }
  }
  if (generation !== state.saveMapDialogSeq || !dialog.open) return;
  if (directory) directory.focus();
}

async function submitSaveMap(event) {
  event.preventDefault();
  const dialog = document.getElementById("saveMapDialog");
  const directoryInput = document.getElementById("saveMapDirectory");
  const nameInput = document.getElementById("saveMapName");
  const directory = directoryInput.value.trim();
  const name = nameInput.value.trim();
  directoryInput.setCustomValidity("");
  nameInput.setCustomValidity("");
  let invalidInput = null;
  let message = "";
  if (!directory.startsWith("/") || directory.split("/").includes("..") || directory.includes("\0")) {
    message = "Enter an absolute parent directory without '..' or NUL bytes.";
    invalidInput = directoryInput;
  } else if (!/^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$/.test(name)) {
    message = "The folder name must start with a letter or number and use only letters, numbers, dot, underscore or dash.";
    invalidInput = nameInput;
  }
  if (invalidInput) {
    invalidInput.setCustomValidity(message);
    invalidInput.reportValidity();
    return;
  }
  const destination = saveMapDestination(directory, name);
  if (!destination.startsWith("/") || destination === "/") {
    directoryInput.setCustomValidity("The output folder must resolve to an absolute path.");
    directoryInput.reportValidity();
    return;
  }
  if (!window.confirm(`Save the map to ${destination}?\n\nExisting map files in this folder will be overwritten.`)) return;

  dialog.close();
  saveMapSubmissionError = null;
  document.getElementById("openSaveMap").disabled = true;
  document.getElementById("saveMapStatus").textContent = `Starting map save to ${destination} ...`;
  try {
    await postJson("/api/mapping/save_map", {
      destination,
      save_tiled_map: !document.getElementById("saveMapTiled").disabled &&
        document.getElementById("saveMapTiled").checked,
    });
    pollMappingState();
  } catch (error) {
    saveMapSubmissionError = error.message;
    document.getElementById("saveMapStatus").textContent = `地图保存失败（${saveMapSubmissionError}）`;
  }
}


function recordingTimestamp(date = new Date()) {
  const pad = (value) => String(value).padStart(2, "0");
  return `mapping_${date.getFullYear()}${pad(date.getMonth() + 1)}${pad(date.getDate())}_${pad(date.getHours())}${pad(date.getMinutes())}${pad(date.getSeconds())}`;
}

function freshRecordingName(avoided = []) {
  const base = recordingTimestamp();
  const taken = new Set(avoided.filter(Boolean));
  if (!taken.has(base)) return base;
  let suffix = 2;
  while (taken.has(`${base}_${suffix}`)) suffix += 1;
  return `${base}_${suffix}`;
}

function updateRecordingStatus(recording) {
  state.recording = recording || null;
  const open = document.getElementById("openRecordBag");
  const stop = document.getElementById("stopRecording");
  const status = document.getElementById("recordingStatus");
  const output = document.getElementById("recordingOutput");
  if (!open || !stop || !status || !output) return;
  const current = recording && recording.state;
  const pending = state.recordingPending;
  const actionError = state.recordingActionError;
  open.disabled = pending || !recording || !recording.available || current === "recording" || current === "stopping";
  stop.disabled = pending || current !== "recording";
  status.classList.toggle("recording-status-error", Boolean(actionError) || current === "failed");
  output.textContent = recording && recording.output_dir ? `保存位置：${recording.output_dir}` : "";
  if (actionError) {
    status.textContent = actionError;
  } else if (!recording) {
    status.textContent = "无法获取录制状态。";
  } else if (current === "recording") {
    status.textContent = `正在录制 ${(recording.topics || []).length} 个话题。`;
  } else if (current === "stopping") {
    status.textContent = "正在停止并保存数据包，请稍候…";
  } else if (current === "stopped") {
    status.textContent = "录制完成，数据包已保存。";
  } else if (current === "failed") {
    status.textContent = `录制失败：${recording.message || "未知错误"}`;
  } else if (!recording.available) {
    status.textContent = "rosbag2 不可用，暂时无法录制。";
  } else {
    status.textContent = "当前未录制。";
  }
  if (current === "stopped" || current === "failed") {
    const logTail = (recording.log_tail || []).slice(-5).join(" | ");
    if (current === "failed" && logTail && !String(recording.message || "").includes(logTail)) {
      status.textContent += ` 日志：${logTail}`;
    }
  }
}

function renderRecordingTopics() {
  const container = document.getElementById("recordingTopics");
  if (!container) return;
  const checked = new Set(
    [...container.querySelectorAll("input[type=checkbox]:checked")].map((input) => input.value)
  );
  container.replaceChildren();
  const topics = state.recordingTopics || [];
  if (!topics.length) {
    const empty = document.createElement("p");
    empty.textContent = "当前没有可用话题；请先启动建图。";
    container.appendChild(empty);
  }
  for (const topic of topics) {
    const label = document.createElement("label");
    label.className = "recording-topic";
    const input = document.createElement("input");
    input.type = "checkbox";
    input.value = topic.name;
    input.checked = checked.has(topic.name);
    const name = document.createElement("span");
    name.textContent = topic.name;
    const types = document.createElement("small");
    types.textContent = (topic.types || []).join(", ");
    label.append(input, name, types);
    container.appendChild(label);
  }
  const error = document.getElementById("recordingTopicsError");
  if (error) error.textContent = state.recordingTopicsError || "";
}

async function refreshRecordingTopics() {
  const button = document.getElementById("refreshRecordingTopics");
  if (button) button.disabled = true;
  state.recordingTopicsError = null;
  try {
    const data = await getJson("/api/mapping/record/topics");
    state.recordingTopics = data.topics || [];
  } catch (error) {
    state.recordingTopicsError = `读取话题失败：${error.message}`;
  } finally {
    if (button) button.disabled = false;
    renderRecordingTopics();
  }
}

function renderRecordingBrowser() {
  const list = document.getElementById("recordingBrowserList");
  const path = document.getElementById("recordingBrowserPath");
  const up = document.getElementById("recordingBrowserUp");
  const use = document.getElementById("recordingBrowserUse");
  if (!list || !path || !up || !use) return;
  path.textContent = state.recordingBrowserPath || "";
  list.replaceChildren();
  for (const entry of state.recordingBrowserEntries || []) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "recording-browser-entry";
    button.textContent = entry.writable ? entry.name : `${entry.name}（不可写）`;
    button.addEventListener("click", () => loadRecordingDirectory(entry.path));
    list.appendChild(button);
  }
  if (!(state.recordingBrowserEntries || []).length) {
    const empty = document.createElement("p");
    empty.textContent = "没有子目录。";
    list.appendChild(empty);
  }
  up.disabled = !state.recordingBrowserParent;
  use.disabled = !state.recordingBrowserWritable;
}

async function loadRecordingDirectory(path, show = true) {
  const browser = document.getElementById("recordingBrowser");
  if (show && browser) browser.hidden = false;
  try {
    const data = await getJson(`/api/mapping/record/browse?path=${encodeURIComponent(path || "")}`);
    state.recordingBrowserPath = data.path || "";
    state.recordingBrowserParent = data.parent || null;
    state.recordingBrowserWritable = Boolean(data.writable);
    state.recordingBrowserEntries = data.entries || [];
    state.recordingDefaultDirectory = data.default_directory || data.path || "";
    renderRecordingBrowser();
  } catch (error) {
    state.recordingStartError = `读取目录失败：${error.message}`;
    const box = document.getElementById("recordingError");
    if (box) box.textContent = state.recordingStartError;
  }
}

async function openRecordBagDialog() {
  state.recordingStartError = null;
  state.recordingActionError = null;
  state.recordingTopicsError = null;
  const dialog = document.getElementById("recordBagDialog");
  const name = document.getElementById("recordingName");
  const directory = document.getElementById("recordingDirectory");
  const error = document.getElementById("recordingError");
  if (error) error.textContent = "";
  updateRecordingStatus(state.recording);
  renderRecordingTopics();
  if (name) {
    const previous = name.value.trim();
    const autoName = state.recordingAutoName;
    const usedName = state.recordingUsedName;
    if (!previous || previous === autoName || previous === usedName) {
      name.value = freshRecordingName([autoName, usedName]);
      state.recordingAutoName = name.value;
    }
  }
  if (dialog) dialog.showModal();
  await refreshRecordingTopics();
  if (directory && !directory.value) {
    await loadRecordingDirectory("", false);
    if (state.recordingDefaultDirectory) directory.value = state.recordingDefaultDirectory;
  }
  if (name) name.focus();
  if (name) name.select();
}

async function submitRecording(event) {
  event.preventDefault();
  const dialog = document.getElementById("recordBagDialog");
  const directoryInput = document.getElementById("recordingDirectory");
  const nameInput = document.getElementById("recordingName");
  const errorBox = document.getElementById("recordingError");
  const directory = directoryInput.value.trim();
  const name = nameInput.value.trim();
  const topics = [...document.querySelectorAll("#recordingTopics input[type=checkbox]:checked")].map((input) => input.value);
  let message = "";
  if (!topics.length) message = "请至少选择一个话题。";
  else if (!directory.startsWith("/") || directory.split("/").includes("..")) message = "请输入机器人上已存在的绝对目录，且不能包含 '..'。";
  else if (!/^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$/.test(name)) message = "文件夹名称只能包含字母、数字、点、下划线或短横线，且以字母或数字开头。";
  if (message) {
    errorBox.textContent = message;
    return;
  }
  errorBox.textContent = "";
  state.recordingStartError = null;
  state.recordingActionError = null;
  state.recordingPending = true;
  updateRecordingStatus(state.recording);
  const start = document.getElementById("startRecording");
  if (start) start.disabled = true;
  try {
    const data = await postJson("/api/mapping/record/start", { directory, name, topics });
    if (dialog) dialog.close();
    state.recordingUsedName = name;
    state.recordingActionError = null;
    updateRecordingStatus(data.recording);
    pollMappingState();
  } catch (error) {
    state.recordingStartError = error.message;
    errorBox.textContent = `开始录制失败：${error.message}`;
  } finally {
    state.recordingPending = false;
    if (start) start.disabled = false;
    updateRecordingStatus(state.recording);
  }
}

async function stopRecording() {
  state.recordingActionError = null;
  state.recordingPending = true;
  updateRecordingStatus(state.recording);
  const status = document.getElementById("recordingStatus");
  if (status) status.textContent = "正在停止并保存数据包，请稍候…";
  try {
    const data = await postJson("/api/mapping/record/stop", {});
    state.recordingActionError = null;
    updateRecordingStatus(data.recording);
  } catch (error) {
    state.recordingActionError = `停止录制失败：${error.message}`;
  } finally {
    state.recordingPending = false;
    updateRecordingStatus(state.recording);
    pollMappingState();
  }
}

function sourceRow(name, summary) {
  const row = document.createElement("div");
  row.className = "source";
  const label = document.createElement("div");
  label.className = "name";
  label.textContent = String(name).replace(/^\/+/, "");
  const pill = document.createElement("div");
  pill.className = `pill ${summary.status}`;
  pill.textContent = summary.status;
  const detail = document.createElement("div");
  detail.className = "detail";
  const age = summary.age == null ? "--" : `${fmt(summary.age, 1)}s`;
  detail.textContent = `frame ${summary.frame_id || "--"} | age ${age} | count ${summary.count || 0}`;
  row.append(label, pill, detail);
  return row;
}

const plannerReasonLabels = {
  waiting_static_map: "等待静态地图",
  waiting_cost_scene: "等待代价场景",
  waiting_terrain: "等待地形数据",
  waiting_distance_field: "等待距离场",
  source_unverified: "等待地图来源校验",
  source_mismatch: "地图来源不一致",
  frame_mismatch: "地图坐标系不一致",
  start_projection_failed: "起点无法投影到地面",
  goal_projection_failed: "目标点无法投影到地面",
  start_goal_projection_failed: "起点和目标点无法投影到地面",
  failed_projection: "起点或目标点无法投影到地面",
  invalid_start: "起点无效",
  invalid_goal: "目标点无效",
  invalid_request: "规划请求无效",
  failed_raw_route: "找不到可行路线",
  no_route: "找不到可行路线",
  budget_exhausted: "规划达到耗时或搜索上限",
  latest_validation_invalid: "候选路径校验失败",
  scene_latest_rejected: "候选路径校验失败",
  scene_path_changed: "路径环境已变化",
  scene_static_map_changed: "静态地图已变化",
  "vehicle-capability-unconfigured": "车辆参数不完整",
  busy: "规划器正在处理其他请求",
  not_ready: "规划器未就绪",
  internal_error: "规划器内部错误",
};

function plannerReasonLabel(code, detail, fallback) {
  if (Object.hasOwn(plannerReasonLabels, code) && code.endsWith("projection_failed")) {
    return plannerReasonLabels[code];
  }
  if (/\b(tf|transform)\b|extrapolation/i.test(detail || "")) {
    return "坐标变换不可用";
  }
  if (/\b(stale|too old|out of date)\b/i.test(detail || "")) {
    return "位姿或输入数据已过期";
  }
  return Object.hasOwn(plannerReasonLabels, code) ? plannerReasonLabels[code] : fallback;
}

function updateNavigationReadiness(readiness, result) {
  const badge = document.getElementById("navigationReady");
  const backend = readiness?.planner === "grid" ? "Grid" : "Original";
  const localization = readiness?.localized ? "已定位" : "等待定位";
  const plannerStatus = readiness?.planner_status;
  let plannerMessage = readiness?.planner_message || "等待规划器上线";
  if (plannerStatus === "planner_not_ready") {
    plannerMessage = plannerReasonLabel(readiness.code, readiness.detail, plannerMessage);
  } else if (plannerStatus === "planner_status_timeout" && Number.isFinite(readiness.age_sec)) {
    plannerMessage += `（${readiness.age_sec.toFixed(1)} 秒未更新）`;
  }
  const badgeText = `${backend} · ${localization} · ${plannerMessage}`;
  if (badge.textContent !== badgeText) badge.textContent = badgeText;
  badge.className = `readiness ${readiness?.ready ? "ready" : "waiting"}`;

  const readinessDetails = document.getElementById("plannerReadinessDetails");
  readinessDetails.hidden = !readiness?.detail;
  document.getElementById("plannerReadinessDetail").textContent = readiness?.detail || "";

  const summary = document.getElementById("plannerResult");
  const resultTime = document.getElementById("plannerResultTime");
  const details = document.getElementById("plannerResultDetails");
  if (!result) {
    summary.textContent = "暂无规划结果";
    resultTime.hidden = true;
    details.hidden = true;
    return;
  }
  const elapsed = result.elapsed_ms ? `${Number(result.elapsed_ms).toFixed(0)} ms` : "";
  const length = result.path_length_m ? `${Number(result.path_length_m).toFixed(2)} m` : "";
  const completed = new Date(Number(result.completed_at_unix) * 1000);
  const hasTime = Number.isFinite(completed.getTime());
  resultTime.hidden = !hasTime;
  if (hasTime) {
    resultTime.dateTime = completed.toISOString();
    resultTime.textContent = completed.toLocaleTimeString();
  }
  const verdict = result.status === "success" ? ["规划成功", length, elapsed] :
    result.status === "canceled" ? ["规划已取消"] :
    ["规划失败", plannerReasonLabel(result.code, result.detail, "原因见详情")];
  const resultText = verdict.filter(Boolean).join(" · ");
  if (summary.textContent !== resultText) summary.textContent = resultText;
  details.hidden = false;
  const metadata = [
    result.status !== "success" && elapsed && `耗时 ${elapsed}`,
    result.request_id && `请求编号 ${result.request_id}`,
    result.goal_seq && `目标编号 ${result.goal_seq}`,
    (result.raw_code || result.code) && `错误码 ${result.raw_code || result.code}`,
    result.detail,
  ].filter(Boolean);
  document.getElementById("plannerResultDetail").textContent = metadata.join("\n");
}

// --- Map selector ---------------------------------------------------------
//
// The catalog is fetched on demand (page load, Refresh, after a successful
// Save Map, or after a rejected selection) instead of on the fast poll loop.
// Process-running state used to lock selection comes from the existing
// terminal-log polling so the panel never issues its own aggressive GET.

const MAP_MODE_LABELS = {
  auto: "自动（有分块优先）",
  tiled: "分块",
  global: "全局",
};
let mapSelectionRequestSeq = 0;
// Catalog refreshes have their own generation so an older GET can neither
// overwrite a newer refresh nor data saved by a selection mutation.
let mapCatalogRefreshSeq = 0;

function mapModeLabel(mode) {
  return MAP_MODE_LABELS[mode] || "--";
}

function mapSelectionLockReason() {
  const running = [];
  if (state.localizationRunning) running.push("localization");
  if (state.navigationRunning) running.push("navigation");
  if (!running.length) return null;
  return `Stop ${running.join(" and ")} before changing the map, loading mode, or automatic relocalization.`;
}

function updateAutoRelocalizationControl() {
  const button = document.getElementById("autoRelocalizationToggle");
  if (!button) return;
  const payload = state.mapCatalog;
  const selection = payload && payload.selection ? payload.selection : null;
  const available = Boolean(
    selection &&
    selection.valid &&
    selection.auto_relocalization_available
  );
  const requested = Boolean(
    selection && selection.auto_relocalization
  );
  const effective = Boolean(available && requested);
  button.classList.toggle("start-log", !effective);
  button.classList.toggle("stop-log", effective);
  button.setAttribute("aria-pressed", String(effective));
  button.setAttribute("aria-busy", String(state.mapSelectPending));
  if (!available) {
    button.textContent = selection?.localization_global_only ? "使用手动初始位姿" : "自动重定位不可用";
    button.title = selection && selection.name
      ? (selection.auto_relocalization_message ||
        "所选地图缺少 sc_db.bin，无法自动重定位")
      : "地图状态未加载";
    button.disabled = true;
    return;
  }
  button.textContent = effective ? "关闭自动重定位" : "开启自动重定位";
  button.title = effective
    ? "关闭后需手动设置初始位姿"
    : "开启后在启动定位时自动估计初始位姿";
  button.disabled =
    mapSelectionLockReason() !== null || state.mapSelectPending;
}

function updateMapSelectionLock() {
  const select = document.getElementById("mapSelect");
  const modeSelect = document.getElementById("mapMode");
  const payload = state.mapCatalog;
  const maps = payload && Array.isArray(payload.maps) ? payload.maps : [];
  const selection = payload && payload.selection ? payload.selection : null;
  const reason = mapSelectionLockReason();
  if (select) {
    select.disabled = reason !== null || maps.length === 0 || state.mapSelectPending;
  }
  if (modeSelect) {
    // A mode only describes an already valid selection.  A persisted manual
    // tiled preference that no longer resolves is still recoverable here: the
    // map itself remains valid, so the user can choose Auto/Global.
    modeSelect.disabled =
      reason !== null ||
      state.mapSelectPending ||
      !selection ||
      selection.localization_global_only ||
      !selection.name ||
      !selection.valid;
  }
  updateAutoRelocalizationControl();
  const note = document.getElementById("mapLockNote");
  if (note) {
    note.hidden = reason === null;
    note.textContent = reason || "";
  }
}

function updateMapPanel() {
  const select = document.getElementById("mapSelect");
  const modeSelect = document.getElementById("mapMode");
  const warning = document.getElementById("mapWarning");
  const status = document.getElementById("mapStatus");
  if (!select || !warning || !status) return;

  const payload = state.mapCatalog;
  const maps = payload && Array.isArray(payload.maps) ? payload.maps : [];
  const selection = payload && payload.selection ? payload.selection : null;
  const selectedEntry = selection && selection.valid && selection.entry ? selection.entry : null;

  select.innerHTML = "";
  if (maps.length) {
    const placeholder = document.createElement("option");
    placeholder.value = "";
    placeholder.textContent = "Select a map...";
    select.appendChild(placeholder);
    maps.forEach((entry) => {
      const option = document.createElement("option");
      option.value = entry.name;
      option.textContent = entry.warning ? `${entry.name} (tile warning)` : entry.name;
      select.appendChild(option);
    });
  } else {
    const empty = document.createElement("option");
    empty.value = "";
    empty.textContent = "no maps found";
    select.appendChild(empty);
  }
  const names = new Set(maps.map((entry) => entry.name));
  if (selection && selection.name && !names.has(selection.name)) {
    const stale = document.createElement("option");
    stale.value = selection.name;
    stale.textContent = `${selection.name} (unavailable)`;
    select.appendChild(stale);
  }
  select.value = selection && selection.name ? selection.name : "";

  const warningText = selectedEntry && selectedEntry.warning ? `Tile warning: ${selectedEntry.warning}` : "";
  warning.hidden = warningText === "";
  warning.textContent = warningText;

  const savedMode = selection?.localization_global_only ? "global" : (selection?.mode || "auto");
  if (modeSelect) modeSelect.value = savedMode;

  let statusMessage = "";
  let statusIsError = false;
  if (state.mapSelectionError) {
    statusMessage = `Map selection failed: ${state.mapSelectionError}`;
    statusIsError = true;
  } else if (state.mapError) {
    statusMessage = `Map list unavailable: ${state.mapError}`;
    statusIsError = true;
  } else if (state.mapSelectionNotice) {
    statusMessage = state.mapSelectionNotice;
  } else if (selection && selection.name && !selection.valid) {
    statusMessage = `Selected map '${selection.name}' is unavailable: ${selection.message || "choose another map"}.`;
    statusIsError = true;
  } else if (selection && selection.name && selection.mode_valid === false) {
    statusMessage = `Selected map '${selection.name}' has an unavailable loading mode: ${selection.mode_message || "choose Auto or Global"}.`;
    statusIsError = true;
  }
  status.textContent = statusMessage;
  status.hidden = statusMessage === "";
  status.className = statusIsError ? "result error" : "result";

  updateMapSelectionLock();
}

async function refreshMaps(clearMessages = false) {
  const refreshId = ++mapCatalogRefreshSeq;
  const mutationId = mapSelectionRequestSeq;
  const mutationWasPending = state.mapSelectPending;
  if (clearMessages) {
    state.mapSelectionError = null;
    state.mapSelectionNotice = null;
  }
  // A GET issued during (or before) a selection mutation may carry the old
  // saved mode.  It must never overwrite the mutation response or a later
  // refresh, and a superseded GET failure must not clear a newer catalog.
  const isCurrent = () =>
    refreshId === mapCatalogRefreshSeq &&
    mutationId === mapSelectionRequestSeq &&
    !mutationWasPending &&
    !state.mapSelectPending;
  try {
    const data = await getJson("/api/maps");
    if (!isCurrent()) return;
    state.mapCatalog = data;
    state.mapError = null;
  } catch (error) {
    if (!isCurrent()) return;
    state.mapCatalog = null;
    state.mapError = error.message;
  }
  updateMapPanel();
}

async function selectMap(name) {
  const status = document.getElementById("mapStatus");
  if (!name) {
    updateMapPanel();
    return;
  }
  const requestId = ++mapSelectionRequestSeq;
  state.mapSelectionError = null;
  state.mapSelectionNotice = `Selecting map '${name}'...`;
  state.mapSelectPending = true;
  if (status) {
    status.textContent = state.mapSelectionNotice;
    status.className = "result";
    status.hidden = false;
  }
  updateMapSelectionLock();
  try {
    const data = await postJson("/api/maps/select", { name });
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    if (state.mapCatalog) state.mapCatalog.selection = data.selection;
    state.mapSelectionNotice = null;
    updateMapPanel();
    invalidateNavigationMapCaches();
    void refreshController.tick();
  } catch (error) {
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    state.mapSelectionError = error.message;
    state.mapSelectionNotice = null;
    // The server is authoritative; resync in case the UI state was stale.
    await refreshMaps();
  }
}

async function selectNavigationPlanner(planner) {
  const select = document.getElementById("navigationPlanner");
  if (planner !== "original" && planner !== "grid") {
    updateNavigationPlannerPicker();
    return;
  }
  // The server refuses this too; checking here avoids a round trip and keeps
  // the displayed value authoritative while navigation is running.
  if (
    state.navigationPlannerPending ||
    state.navigationRunning ||
    Boolean(state.managedProcessPending.navigation)
  ) {
    updateNavigationPlannerPicker();
    return;
  }
  if (planner === state.navigationPlanner) {
    updateNavigationPlannerPicker();
    return;
  }
  state.navigationPlannerPending = true;
  updateNavigationPlannerPicker();
  try {
    const response = await postJson("/api/navigation/planner", { planner });
    state.navigationPlanner =
      response.planner === "grid" ? "grid" : "original";
    setManagedActionStatus(
      `${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`,
    );
  } catch (error) {
    setManagedActionStatus(`Planner change failed: ${error.message}`);
  } finally {
    state.navigationPlannerPending = false;
    updateNavigationPlannerPicker();
  }
}

async function selectMapMode(mode) {
  const modeSelect = document.getElementById("mapMode");
  const status = document.getElementById("mapStatus");
  const selection = state.mapCatalog && state.mapCatalog.selection;
  const name = selection && selection.name;
  if (
    !name ||
    !selection.valid ||
    !Object.prototype.hasOwnProperty.call(MAP_MODE_LABELS, mode) ||
    (modeSelect && modeSelect.disabled)
  ) {
    updateMapPanel();
    return;
  }
  const requestId = ++mapSelectionRequestSeq;
  state.mapSelectionError = null;
  state.mapSelectionNotice = `Applying loading mode '${mapModeLabel(mode)}'...`;
  state.mapSelectPending = true;
  if (modeSelect) modeSelect.value = mode;
  if (status) {
    status.textContent = state.mapSelectionNotice;
    status.className = "result";
    status.hidden = false;
  }
  updateMapSelectionLock();
  try {
    const data = await postJson("/api/maps/select", { name, mode });
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    if (state.mapCatalog) state.mapCatalog.selection = data.selection;
    state.mapSelectionNotice = null;
    updateMapPanel();
    invalidateNavigationMapCaches();
    void refreshController.tick();
  } catch (error) {
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    state.mapSelectionError = error.message;
    state.mapSelectionNotice = null;
    // Never silently change the preference locally: restore the server's
    // persisted selection and mode after a rejected request.
    await refreshMaps();
  }
}

async function toggleAutoRelocalization() {
  const button = document.getElementById("autoRelocalizationToggle");
  const status = document.getElementById("mapStatus");
  const selection = state.mapCatalog && state.mapCatalog.selection;
  if (
    !selection ||
    !selection.valid ||
    !selection.auto_relocalization_available ||
    (button && button.disabled)
  ) {
    updateMapPanel();
    return;
  }
  const next = !(selection.effective_auto_relocalization === true);
  const requestId = ++mapSelectionRequestSeq;
  state.mapSelectionError = null;
  state.mapSelectionNotice = next
    ? "Enabling automatic relocalization..."
    : "Disabling automatic relocalization...";
  state.mapSelectPending = true;
  if (status) {
    status.textContent = state.mapSelectionNotice;
    status.className = "result";
    status.hidden = false;
  }
  updateMapSelectionLock();
  try {
    const data = await postJson("/api/maps/select", {
      auto_relocalization: next,
    });
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    if (state.mapCatalog) state.mapCatalog.selection = data.selection;
    state.mapSelectionNotice = null;
    updateMapPanel();
    // A flag-only change does not alter the loaded geometry, so unlike a map
    // name/mode change it must not invalidate the cached map clouds.
  } catch (error) {
    if (requestId !== mapSelectionRequestSeq) return;
    state.mapSelectPending = false;
    state.mapSelectionError = error.message;
    state.mapSelectionNotice = null;
    // The server is authoritative; restore the last persisted flag instead of
    // leaving a failed toggle visually flipped.
    await refreshMaps();
  }
}

// Per-target cursor: the max line seq we have already rendered. The server
// only returns lines with seq > this, so polling is incremental. 0 means
// "nothing yet" and makes the server return the current full buffer, which we
// replace into the element (first render / reconnect).
const lastLogSeq = { chassis: 0, imu: 0, lidar: 0, localization: 0, navigation: 0, mapping: 0, exploration: 0, coop_mapping: 0 };

function updateTerminalLog(target, summary) {
  const stateElements = document.querySelectorAll(`[data-log-state="${target}"]`);
  const outputElements = Array.from(
    document.querySelectorAll(`[data-log-output="${target}"]`),
  );
  const setState = (text, className) => {
    stateElements.forEach((element) => {
      element.textContent = text;
      element.className = className;
    });
  };
  if (!summary) {
    setState("error", "pill error");
    return;
  }
  if (state.vehicle?.active !== "dual") {
    setManagedProcessRunning(target, Boolean(summary.running));
    if (target === "localization" || target === "navigation") {
      updateMapSelectionLock();
    }
    updateManagedProcessButton(target);
  }
  const lines = Array.isArray(summary.lines) ? summary.lines : [];
  const seq = typeof summary.seq === "number" ? summary.seq : undefined;
  const previousSeq = lastLogSeq[target];
  // A restarted web process starts its per-target sequence at zero again.  A
  // delta computed with the old, higher cursor can therefore return a LOWER
  // non-zero seq and no rows at all; treating that as an ordinary cursor
  // advance would leave the old session's DOM on screen.
  const rolledBack = seq !== undefined && previousSeq > 0 && seq < previousSeq;
  const isInitial = previousSeq === 0 || rolledBack;
  const duplicateSeq = seq !== undefined && !rolledBack && seq === previousSeq;

  // Incremental append keeps an active selection in earlier text alive, but a
  // terminal that only ever appends grows without bound.  Retain a fixed
  // line/byte window per target (shared by both page copies) and clip a single
  // enormous line before it is stored so one write cannot defeat the byte cap.
  const MAX_LINES = 400;
  const MAX_BYTES = 64 * 1024;
  const MAX_LINE_CHARS = 4096;
  const encoder = typeof TextEncoder === "function" ? new TextEncoder() : null;
  const byteLength = (text) => {
    if (!text) return 0;
    return encoder ? encoder.encode(text).length : text.length;
  };
  const clipLine = (value) => {
    const text =
      typeof value === "string" ? value : String(value == null ? "" : value);
    return text.length > MAX_LINE_CHARS
      ? text.slice(0, MAX_LINE_CHARS) + "\u2026"
      : text;
  };
  const normalizeLines = (values) => {
    const result = [];
    values.forEach((value) => {
      const text =
        typeof value === "string" ? value : String(value == null ? "" : value);
      // Backend entries are already single lines; clip before split so a
      // multi-megabyte value cannot allocate a megabyte-sized array.
      const bounded =
        text.length > MAX_LINE_CHARS
          ? text.slice(0, MAX_LINE_CHARS) + "\u2026"
          : text;
      bounded.split(/\r\n|\r|\n/).forEach((part) => result.push(clipLine(part)));
    });
    return result;
  };
  const buffers =
    updateTerminalLog._buffers || (updateTerminalLog._buffers = Object.create(null));
  const buffer =
    buffers[target] ||
    (buffers[target] = { lines: [], bytes: 0, pending: false });
  const appendToBuffer = (incoming) => {
    const previousLines = buffer.lines.length;
    incoming.forEach((line) => {
      buffer.bytes += byteLength(line) + (buffer.lines.length ? 1 : 0);
      buffer.lines.push(line);
    });
    let removedLines = 0;
    while (buffer.lines.length > MAX_LINES || buffer.bytes > MAX_BYTES) {
      const removed = buffer.lines.shift();
      buffer.bytes -= byteLength(removed);
      if (buffer.lines.length) buffer.bytes -= 1;
      removedLines += 1;
    }
    return { removedLines, previousLines };
  };
  const replaceBuffer = (incoming) => {
    buffer.lines = incoming.slice();
    buffer.bytes = buffer.lines.reduce(
      (total, line, index) => total + byteLength(line) + (index ? 1 : 0),
      0,
    );
    while (buffer.lines.length > MAX_LINES || buffer.bytes > MAX_BYTES) {
      const removed = buffer.lines.shift();
      buffer.bytes -= byteLength(removed);
      if (buffer.lines.length) buffer.bytes -= 1;
    }
  };
  const atBottom = (outputElement) =>
    outputElement.scrollTop + outputElement.clientHeight >=
    outputElement.scrollHeight - 8;
  const renderBuffer = (removedLines = 0, previousLines = 0) => {
    const text = buffer.lines.length ? buffer.lines.join("\n") : "No output.";
    outputElements.forEach((outputElement) => {
      const wasAtBottom = atBottom(outputElement);
      const previousScrollTop = outputElement.scrollTop;
      const previousScrollHeight = outputElement.scrollHeight;
      outputElement.textContent = text;
      if (wasAtBottom) {
        outputElement.scrollTop = outputElement.scrollHeight;
      } else if (removedLines > 0 && previousLines > 0) {
        // Trimming removed old rows from the top.  Shift a scrolled-up viewport
        // by their average height so it keeps showing roughly the same rows
        // instead of an arbitrary physical scrollTop.
        const removedHeight =
          (previousScrollHeight / previousLines) * removedLines;
        outputElement.scrollTop = Math.max(
          0,
          previousScrollTop - removedHeight,
        );
      }
    });
  };
  const appendText = (text) => {
    outputElements.forEach((outputElement) => {
      const wasAtBottom = atBottom(outputElement);
      outputElement.appendChild(document.createTextNode(text));
      if (wasAtBottom) outputElement.scrollTop = outputElement.scrollHeight;
    });
  };

  // A full textContent rewrite would wipe an active text selection in a log;
  // only that case needs to defer. Incremental append adds a text node at the
  // end and does not perturb offsets in existing text, so a selection there
  // survives even while new lines keep arriving. The same target can be
  // mounted on both the Navigation and Mapping pages, so every matching output
  // element is updated.
  const selection = window.getSelection();
  const selectingHere =
    selection &&
    selection.rangeCount > 0 &&
    selection.toString().length > 0 &&
    outputElements.some((element) => element.contains(selection.anchorNode));

  if (seq === undefined || isInitial) {
    // First render, reconnect, rollback, or legacy server without seq: replace
    // contents. A rollback also invalidates an earlier selection: the old
    // session must not stay mounted indefinitely just because it is selected.
    replaceBuffer(normalizeLines(lines));
    buffer.pending = false;
    if (!selectingHere || rolledBack) {
      renderBuffer();
    } else {
      // Keep the selection in the bounded old DOM; render the new snapshot as
      // soon as the selection clears. The retained buffer stays capped.
      buffer.pending = true;
    }
    if (rolledBack) {
      // The response was computed with the obsolete cursor; do not adopt its
      // lower seq. The next poll asks from 0 and receives the new server's
      // retained window, whose earlier rows the old cursor omitted.
      lastLogSeq[target] = 0;
    } else if (seq !== undefined) {
      lastLogSeq[target] = seq;
    }
  } else if (duplicateSeq) {
    // A repeated seq is not new data; never append the same window twice.
    if (buffer.pending && !selectingHere) {
      renderBuffer();
      buffer.pending = false;
    }
  } else if (lines.length) {
    // Incremental: append only the new lines, even while the user is selecting
    // — appending a text node preserves any selection in earlier text.
    const incoming = normalizeLines(lines);
    if (!buffer.lines.length) {
      // "No output." is a placeholder, not retained text. Replace it instead
      // of appending, so it cannot become a fake prefix for the first row.
      replaceBuffer(incoming);
      if (!selectingHere) {
        renderBuffer();
        buffer.pending = false;
      } else {
        buffer.pending = true;
      }
    } else {
      const { removedLines, previousLines } = appendToBuffer(incoming);
      if (buffer.pending) {
        if (!selectingHere) {
          renderBuffer(removedLines, previousLines);
          buffer.pending = false;
        }
      } else if (removedLines) {
        // The cap wins over selection: never let a selection keep the terminal
        // unbounded. Only a trimming update requires a full render.
        renderBuffer(removedLines, previousLines);
      } else {
        appendText("\n" + incoming.join("\n"));
      }
    }
    lastLogSeq[target] = seq;
  } else if (seq !== undefined) {
    lastLogSeq[target] = seq;
    if (buffer.pending && !selectingHere) {
      renderBuffer();
      buffer.pending = false;
    }
  }
  const isDual = state.vehicle?.active === "dual";
  const running = isDual ? managedProcessRunning(target) : Boolean(summary.running);
  if (!isDual && !summary.enabled) {
    setState("disabled", "pill waiting");
  } else if (running) {
    setState("running", "pill active");
  } else if (summary.returncode === 0) {
    setState("exited", "pill loaded");
  } else if (summary.returncode == null) {
    setState("waiting", "pill waiting");
  } else {
    setState(`error ${summary.returncode}`, "pill error");
  }
}

const MANAGED_PROCESS_LABELS = {
  chassis: "hunter",
  imu: "IMU",
  lidar: "Lidar",
  localization: "Localization",
  navigation: "Navigation",
  mapping: "Mapping",
  exploration: "Exploration",
  diagnostics: "话题与运动日志",
};

function setManagedProcessRunning(target, running) {
  const previous = managedProcessRunning(target);
  if (target === "localization") state.localizationRunning = running;
  else if (target === "navigation") state.navigationRunning = running;
  else if (target === "chassis") state.chassisRunning = running;
  else if (target === "imu") state.imuRunning = running;
  else if (target === "lidar") state.lidarRunning = running;
  else if (target === "mapping") state.mappingRunning = running;
  else if (target === "exploration") state.explorationRunning = running;
  if (previous === running) return;
  if (target === "localization") {
    if (running) invalidateNavigationMapCaches();
    else clearMapSceneState();
  } else if (target === "navigation" && !running) {
    clearNavigationSceneState();
    clearNavigationLayers();
  } else if (target === "exploration" && !running) {
    clearExplorationVisuals();
  }
  if (target === "navigation") updateNavigationPlannerPicker();
}

function managedProcessRunning(target) {
  if (target === "localization") return state.localizationRunning;
  if (target === "navigation") return state.navigationRunning;
  if (target === "chassis") return state.chassisRunning;
  if (target === "imu") return state.imuRunning;
  if (target === "lidar") return state.lidarRunning;
  if (target === "mapping") return state.mappingRunning;
  if (target === "exploration") return state.explorationRunning;
  return false;
}

function updateNavigationPlannerPicker() {
  const select = document.getElementById("navigationPlanner");
  if (!select) return;
  select.value = state.navigationPlanner;
  // The backend refuses a change while the navigation launch is alive, so
  // disable the picker here as well; that keeps two planners from being
  // selected for the same start.
  select.disabled =
    state.navigationPlannerPending ||
    state.navigationRunning ||
    Boolean(state.managedProcessPending.navigation);
  select.title = select.disabled
    ? "停止导航后可切换全局规划器"
    : "导航停止后可切换";
}

function managedProcessButtons(target) {
  return Array.from(document.querySelectorAll(`[data-managed-target="${target}"]`));
}

function updateManagedProcessButton(target) {
  const running = managedProcessRunning(target);
  const pending = state.managedProcessPending[target];
  const unavailable = state.vehicle?.unavailable_targets?.includes(target);
  const label = MANAGED_PROCESS_LABELS[target] || target;
  const action = running ? "Stop" : "Start";
  const text = pending
    ? `${pending === "stop" ? "Stopping" : "Starting"} ${label}...`
    : `${action} ${label}`;
  // Hardware toggles are mounted on both pages and share one backend process,
  // so every matching button reflects the same running/pending state.
  managedProcessButtons(target).forEach((button) => {
    const processLabel = button.dataset?.processLabel;
    if (processLabel) {
      const actionLabel = pending === "stop" || (!pending && running) ? "停止" : "启动";
      const label = /^[A-Za-z]/.test(processLabel) ? ` ${processLabel}` : processLabel;
      button.textContent = pending ? `正在${actionLabel}${label}…` : actionLabel + label;
    } else {
      button.textContent = text;
    }
    button.disabled = Boolean(pending);
    button.classList.toggle("start-log", !running);
    button.classList.toggle("stop-log", running);
    button.setAttribute("aria-pressed", String(running));
    if (unavailable && !running) {
      button.disabled = true;
      button.title = target === "exploration"
        ? "当前探索配置仅用于双轮差速车"
        : "请在仿真或车端启动此设备";
    }
    button.setAttribute("aria-busy", String(Boolean(pending)));
  });
}

async function toggleManagedTarget(target) {
  if (state.managedProcessPending[target]) return;
  const running = managedProcessRunning(target);
  const nextRunning = !running;
  state.managedProcessPending[target] = running ? "stop" : "start";
  updateManagedProcessButton(target);
  if (target === "navigation") updateNavigationPlannerPicker();
  try {
    const succeeded = running ? await stopManagedTarget(target) : await startManagedTarget(target);
    if (succeeded) {
      setManagedProcessRunning(target, nextRunning);
      if (target === "localization" || target === "navigation") {
        updateMapSelectionLock();
      }
    }
  } finally {
    state.managedProcessPending[target] = null;
    updateManagedProcessButton(target);
    if (target === "navigation") updateNavigationPlannerPicker();
  }
}

function updateMeter(id, value) {
  const element = document.getElementById(id);
  if (!element) return;
  const percent = Number.isFinite(value) ? Math.max(0, Math.min(100, value)) : 0;
  element.style.width = `${percent}%`;
}

function updateStatusBadge(id, value) {
  const element = document.getElementById(id);
  if (!element) return;
  const level = usageLevel(value);
  element.className = `system-card-status load-${level}`;
  element.textContent = { waiting: "等待数据", low: "负载低", medium: "负载较高", high: "负载高" }[level];
}

function createCpuCoreRow(core) {
  const row = document.createElement("div");
  row.className = "cpu-core-row";
  row.dataset.coreId = String(core.id);
  const label = document.createElement("span");
  label.className = "cpu-core-label";
  label.textContent = `cpu${core.id}`;
  const track = document.createElement("div");
  track.className = "cpu-core-track";
  const fill = document.createElement("div");
  fill.className = "cpu-core-fill";
  track.appendChild(fill);
  const value = document.createElement("span");
  value.className = "cpu-core-value";
  row.append(label, track, value);
  return row;
}

function updateCpuCores(cores) {
  const list = document.getElementById("systemCpuCores");
  const activeIds = new Set(cores.map((core) => String(core.id)));
  list.querySelectorAll(".cpu-core-row").forEach((row) => {
    if (!activeIds.has(row.dataset.coreId)) row.remove();
  });
  const empty = list.querySelector(".cpu-core-empty");
  if (empty && cores.length) empty.remove();
  if (!cores.length) {
    if (!empty) {
      const nextEmpty = document.createElement("div");
      nextEmpty.className = "cpu-core-empty";
      nextEmpty.textContent = "等待 CPU 数据";
      list.appendChild(nextEmpty);
    }
    return;
  }
  cores.forEach((core) => {
    const percent = Number.isFinite(core.percent) ? Math.max(0, Math.min(100, core.percent)) : 0;
    let row = list.querySelector(`[data-core-id="${core.id}"]`);
    if (!row) {
      row = createCpuCoreRow(core);
      list.appendChild(row);
    }
    row.className = `cpu-core-row load-${usageLevel(core.percent)}`;
    row.style.setProperty("--cpu-percent", `${percent}%`);
    const value = row.querySelector(".cpu-core-value");
    if (value) value.textContent = fmtPercent(core.percent);
  });
}

function updateSystem(data) {
  const cpuTotal = data && data.cpu ? data.cpu.total_percent : null;
  document.getElementById("systemCpuTotal").textContent = fmtPercent(cpuTotal);
  updateMeter("systemCpuMeter", cpuTotal);
  updateStatusBadge("systemCpuStatus", cpuTotal);
  for (const [name, resource] of [["Memory", data?.memory], ["Swap", data?.swap]]) {
    const percent = resource?.percent;
    const detail = document.getElementById(`system${name}Detail`);
    document.getElementById(`system${name}`).textContent = fmtPercent(percent);
    detail.hidden = !resource;
    detail.textContent = resource ? `${fmtStorage(resource.used_kb)} / ${fmtStorage(resource.total_kb)}` : "";
    updateMeter(`system${name}Meter`, percent);
    updateStatusBadge(`system${name}Status`, percent);
  }
  updateCpuCores(data && data.cpu && data.cpu.cores ? data.cpu.cores : []);
}

function updateSelectionDisplay() {
  const s = state.selection;
  document.getElementById("selX").textContent = s ? fmt(s.x) : "--";
  document.getElementById("selY").textContent = s ? fmt(s.y) : "--";
  document.getElementById("selZ").textContent = s ? fmt(s.z || 0) : "--";
  document.getElementById("selYaw").textContent = s ? fmt(s.yaw, 3) : "--";
  updateDockConfirm();
}

function updateTargetPoseDisplay() {
  const goal = state.activeGoal || state.lastGoal;
  document.getElementById("goalX").textContent = goal ? fmt(goal.x) : "--";
  document.getElementById("goalY").textContent = goal ? fmt(goal.y) : "--";
  document.getElementById("goalZ").textContent = goal ? fmt(goal.z || 0) : "--";
  document.getElementById("goalYaw").textContent = goal ? fmt(goal.yaw, 3) : "--";
}

// --- Navigation pause/resume controls
function updateNavigationControls(control) {
  const previous = state.navigationControl;
  state.navigationControl = control || null;
  const primary = document.getElementById("navigationPrimary");
  const clear = document.getElementById("navigationClear");
  const status = document.getElementById("navigationControlState");
  const value = control || {
    state: "idle",
    has_goal: false,
    can_pause: false,
    can_resume: false,
    can_clear: false,
    paused_goal: null,
  };
  const labels = {
    idle: "Idle",
    navigating: "Navigating",
    pausing: "Pausing",
    paused: "Paused",
    resuming: "Resuming",
    clearing: "Clearing",
  };
  status.textContent = labels[value.state] || "Idle";
  if (value.state === "pausing") {
    primary.textContent = "Pausing...";
    primary.disabled = true;
  } else if (value.state === "resuming") {
    primary.textContent = "Resuming...";
    primary.disabled = true;
  } else if (value.state === "paused") {
    primary.textContent = "Resume Navigation";
    primary.disabled = !value.can_resume;
  } else {
    primary.textContent = "Pause Navigation";
    primary.disabled = !value.can_pause;
  }
  clear.textContent = value.state === "clearing" ? "Clearing..." : "Clear Goal";
  clear.disabled = !value.can_clear;
  if (value.paused_goal) {
    state.lastGoal = { ...value.paused_goal };
    updateTargetPoseDisplay();
    updateTargetMarkers();
  }
  if (!value.has_goal && previous && previous.has_goal && !value.paused_goal) {
    clearNavigationSceneState();
  }
  updatePublishPoseButton();
}

async function postNavigationCommand(path, failureLabel) {
  const result = document.getElementById("publishResult");
  try {
    const response = await postJson(path, {});
    if (response.navigation_control) {
      updateNavigationControls(response.navigation_control);
    }
    result.textContent = `${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`;
    pollState();
  } catch (error) {
    // The server state stays authoritative; the periodic poll keeps rendering
    // the transition even after a timeout or conflict.
    result.textContent = `${failureLabel}: ${error.message}`;
    pollState();
  }
}
// --- End navigation pause/resume controls

// --- Mapping joystick
const JOYSTICK_SEND_INTERVAL_MS = 100;
const JOYSTICK_DEADZONE = 0.08;
const STICK_ROLES = ["throttle", "steering"];
const TELEOP_ARROW_KEYS = new Set(["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"]);
const KEYBOARD_THROTTLE = 1.0;

const teleop = {
  clientId: viewerSessionId(),
  seq: 0,
  stopRequired: false,
  active: false,
  throttle: 0,
  steering: 0,
  lastSentAt: -Infinity,
  sendTimer: null,
  layoutMode: false,
  pointers: { throttle: null, steering: null },
  keys: new Set(),
};

// Normalize one stick offset to its single axis.  The throttle stick is
// vertical only (up is forward) and the steering stick is horizontal only
// (left is positive).  A displacement inside the dead zone is zero.
function stickAxisValue(role, offsetX, offsetY, radius) {
  if (!Number.isFinite(radius) || radius <= 0) return 0;
  const clamp = (value) => Math.max(-1, Math.min(1, value));
  const deadzone = (value) => (Math.abs(value) < JOYSTICK_DEADZONE ? 0 : value);
  if (role === "throttle") return deadzone(clamp(-offsetY / radius));
  return deadzone(clamp(-offsetX / radius));
}

// Keep each knob on its locked axis: x fixed for throttle, y fixed for steering.
function stickKnobOffset(role, offsetX, offsetY) {
  if (role === "throttle") return { dx: 0, dy: offsetY };
  return { dx: offsetX, dy: 0 };
}

// Read the pointer's displacement from the base center and project it onto the
// role's single axis.  Each stick is one-dimensional: the throttle reads only
// vertical travel and the steering reads only horizontal travel.  Discarding
// the perpendicular component (instead of radially clamping the 2D vector)
// keeps a diagonal gesture at full commanded magnitude.
function stickOffset(event, base, role) {
  const rect = base.getBoundingClientRect();
  const radius = Math.max(1, Math.min(rect.width, rect.height) / 2);
  const clamp = (value) => Math.max(-radius, Math.min(radius, value));
  const dx = event.clientX - (rect.left + rect.width / 2);
  const dy = event.clientY - (rect.top + rect.height / 2);
  if (role === "throttle") return { dx: 0, dy: clamp(dy), radius };
  return { dx: clamp(dx), dy: 0, radius };
}

function stickBaseElement(role) {
  return document.getElementById(role === "throttle" ? "throttleBase" : "steeringBase");
}

function stickKnobElement(role) {
  return document.getElementById(role === "throttle" ? "throttleKnob" : "steeringKnob");
}

function renderStickKnob(role, dx, dy) {
  const knob = stickKnobElement(role);
  if (!knob) return;
  const offset = stickKnobOffset(role, dx, dy);
  knob.style.transform = `translate(${offset.dx}px, ${offset.dy}px)`;
}

function anyTeleopAxis() {
  return teleop.throttle !== 0 || teleop.steering !== 0;
}

// A stick pointer can stay captured while its axis is centered (zero).  Loop
// lifetime tracks the pointer, not the axis value, so releasing one stick must
// not tear down the shared keepalive for a still-held centered stick.
function anyTeleopPointer() {
  return teleop.pointers.throttle !== null || teleop.pointers.steering !== null;
}

function hasTeleopInput() {
  return anyTeleopPointer() || teleop.keys.size > 0;
}

function resetStickAxis(role) {
  teleop.pointers[role] = null;
  teleop[role] = 0;
  renderStickKnob(role, 0, 0);
}

function resetTeleopAxes() {
  teleop.keys.clear();
  for (const role of STICK_ROLES) resetStickAxis(role);
}

// Teleop errors surface through the existing accessible settings error surface.
// That surface lives in the layout block, so guard the lookup: teleop safety
// must never depend on the UI being present.
function surfaceJoystickError(message) {
  try {
    joystickLayout.saveError = message;
    renderJoystickSettingsError();
  } catch (_error) {
    // No error surface in this scope; the watchdog still stops motion.
  }
}

function startTeleopSendLoop() {
  if (teleop.sendTimer !== null) return;
  teleop.sendTimer = window.setInterval(async () => {
    if (!teleop.active || !anyTeleopAxis()) return;
    await sendTeleopCommand(teleop.throttle, teleop.steering);
  }, JOYSTICK_SEND_INTERVAL_MS);
}

function stopTeleopSendLoop() {
  if (teleop.sendTimer === null) return;
  window.clearInterval(teleop.sendTimer);
  teleop.sendTimer = null;
}

async function sendTeleopCommand(throttle, steering, force = false) {
  const now = Date.now();
  if (!force && now - teleop.lastSentAt < JOYSTICK_SEND_INTERVAL_MS) return false;
  teleop.lastSentAt = now;
  const isStop = throttle === 0 && steering === 0;
  // Set the stop obligation before the request can reach the server so a
  // failure can never leave an un-stopped command behind.
  if (!isStop) teleop.stopRequired = true;
  teleop.seq += 1;
  const seq = teleop.seq;
  try {
    const response = await postJson("/api/teleop", {
      throttle,
      steering,
      client_id: teleop.clientId,
      seq,
    });
    if (response?.pending) {
      surfaceJoystickError(response.message || "正在等待协同任务停车后接管遥控…");
      return true;
    }
    if (response && response.stale) return true;
    // Concurrent requests can complete out of order.  Once a newer command has
    // been sent, an older accepted response (for example the combined stop sent
    // when one stick was released) must not overwrite active/stopRequired and
    // tear down the keepalive for a still-held stick.
    if (seq !== teleop.seq) return true;
    if (isStop) teleop.stopRequired = false;
    teleop.active = !isStop;
    return true;
  } catch (error) {
    // A newer command may already own the sticks: this failing request can be
    // an older in-flight request that was superseded before it rejected (for
    // example an active command overtaken by a newer combined one).  Its
    // failure must not tear down the live keepalive, recenter a still-held
    // stick, or surface a stop; only the latest seq runs the global safety
    // stop.  Resolve like the stale accepted response so callers can ignore it.
    if (seq !== teleop.seq) return true;
    const keyboardStopRequired = teleop.keys.size > 0 && teleop.stopRequired;
    stopTeleopSendLoop();
    resetTeleopAxes();
    teleop.active = false;
    teleop.lastSentAt = -Infinity;
    surfaceJoystickError(`drive stopped: ${error.message}`);
    if (keyboardStopRequired) await sendTeleopCommand(0, 0, true);
    return false;
  }
}

async function stopTeleop(reason, force = false) {
  const wasActive = teleop.active || hasTeleopInput() || teleop.stopRequired;
  stopTeleopSendLoop();
  resetTeleopAxes();
  teleop.active = false;
  teleop.lastSentAt = -Infinity;
  if (!wasActive && !force) return;
  await sendTeleopCommand(0, 0, true);
}

function updateKeyboardTeleop() {
  const { keys } = teleop;
  if (keys.size === 0) return stopTeleop("keyboard release", true);

  const throttle = KEYBOARD_THROTTLE * (Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")));
  const steering = Number(keys.has("ArrowLeft")) - Number(keys.has("ArrowRight"));
  if (throttle === teleop.throttle && steering === teleop.steering) return;

  teleop.throttle = throttle;
  teleop.steering = steering;
  teleop.active = anyTeleopAxis();
  startTeleopSendLoop();
  return sendTeleopCommand(throttle, steering, true);
}

function ignoresTeleopKeys(target) {
  return target?.isContentEditable || target?.closest?.("input, textarea, select, dialog, #tfTree");
}

function dualTeleopAllowed() {
  return state.view === "3d" && state.vehicle?.active === "dual" &&
    (dualView.focus === "diff_drive" || dualView.focus === "ackermann");
}

function navTeleopAllowed() {
  return state.view === "mapping" ||
    (state.view === "3d" && (state.vehicle?.active !== "dual" || dualTeleopAllowed()));
}

function handleTeleopKeyDown(event) {
  if (
    !TELEOP_ARROW_KEYS.has(event.key) || event.defaultPrevented ||
    event.altKey || event.ctrlKey || event.metaKey || event.shiftKey || event.isComposing ||
    !navTeleopAllowed() || !mappingJoystickVisibility.visible || document.hidden ||
    teleop.layoutMode || anyTeleopPointer() || ignoresTeleopKeys(event.target)
  ) return;

  event.preventDefault();
  if (event.repeat || teleop.keys.has(event.key)) return;
  teleop.keys.add(event.key);
  return updateKeyboardTeleop();
}

function handleTeleopKeyUp(event) {
  if (!teleop.keys.delete(event.key)) return;
  event.preventDefault();
  return updateKeyboardTeleop();
}

function attachTeleopKeyboard() {
  window.addEventListener("keydown", handleTeleopKeyDown);
  window.addEventListener("keyup", handleTeleopKeyUp, true);
  document.addEventListener("focusin", (event) => {
    if (teleop.keys.size > 0 && ignoresTeleopKeys(event.target)) return stopTeleop("focus");
  });
}

// Release one stick: zero only that axis and immediately send the combined
// remaining state.  The loop stays installed while any stick pointer remains
// down, even a centered one, so its next movement keeps the 10Hz keepalive.
// Releasing the last pointer is an all-stop.
async function stopStickAxis(role) {
  if (teleop.pointers[role] === null) return;
  resetStickAxis(role);
  if (anyTeleopPointer()) {
    startTeleopSendLoop();
    await sendTeleopCommand(teleop.throttle, teleop.steering, true);
    return;
  }
  stopTeleopSendLoop();
  teleop.active = false;
  teleop.lastSentAt = -Infinity;
  await sendTeleopCommand(0, 0, true);
}

function sendTeleopKeepaliveStop() {
  const activeVehicle = typeof state !== "undefined" ? state.vehicle?.active : null;
  const session = typeof state !== "undefined" ? state.vehicle?.session : null;
  const focus = (typeof state !== "undefined" && state.view === "mapping")
    ? activeMappingRobot()
    : (typeof dualView !== "undefined" ? dualView.focus : null);
  if (activeVehicle === "dual" && focus !== "diff_drive" && focus !== "ackermann") {
    return;
  }
  teleop.seq += 1;
  const body = JSON.stringify({
    throttle: 0,
    steering: 0,
    client_id: teleop.clientId,
    seq: teleop.seq,
    ...(activeVehicle === "dual" ? { robot: focus } : {}),
  });
  if (!session && navigator && typeof navigator.sendBeacon === "function") {
    navigator.sendBeacon("/api/teleop", body);
    return;
  }
  fetchWithTimeout("/api/teleop", {
    method: "POST",
    headers: jsonRequestHeaders(),
    body,
    keepalive: true,
  }).catch(() => {});
}

async function stickPointerDown(role, event) {
  if (teleop.layoutMode) return;
  if (teleop.pointers[role] !== null) return;
  event.preventDefault();
  event.stopPropagation();
  if (teleop.keys.size > 0) resetTeleopAxes();
  teleop.pointers[role] = event.pointerId;
  teleop.active = true;
  startTeleopSendLoop();
  // No element pointer capture: the driving pointers are routed at the window
  // by pointerId, so releasing one contact can never retarget or cancel the
  // capture of the other.  Geometry comes from the role's own base rather than
  // event.currentTarget, which is the window once a move is routed there.
  const base = stickBaseElement(role);
  const offset = stickOffset(event, base, role);
  teleop[role] = stickAxisValue(role, offset.dx, offset.dy, offset.radius);
  renderStickKnob(role, offset.dx, offset.dy);
  await sendTeleopCommand(teleop.throttle, teleop.steering, true);
}

async function stickPointerMove(role, event) {
  if (event.pointerId !== teleop.pointers[role]) return;
  event.preventDefault();
  event.stopPropagation();
  const offset = stickOffset(event, stickBaseElement(role), role);
  const previousAxis = teleop[role];
  teleop[role] = stickAxisValue(role, offset.dx, offset.dy, offset.radius);
  renderStickKnob(role, offset.dx, offset.dy);
  // Send immediately whenever the changed axis crosses the dead zone so a
  // center <-> active transition is never delayed by the send throttle.
  const crossing = (previousAxis === 0) !== (teleop[role] === 0);
  await sendTeleopCommand(teleop.throttle, teleop.steering, crossing);
}

async function stickPointerUp(role, event) {
  const ownsPointer = event.pointerId === teleop.pointers[role];
  if (!ownsPointer) {
    // A failed send clears the captured pointers but keeps the stop
    // obligation; the next release with no live axis still delivers the zero.
    if (!teleop.stopRequired || hasTeleopInput()) return;
    event.preventDefault();
    event.stopPropagation();
    await stopTeleop("release", true);
    return;
  }
  event.preventDefault();
  event.stopPropagation();
  await stopStickAxis(role);
}

async function stickPointerCancel(role, event) {
  const ownsPointer = event.pointerId === teleop.pointers[role];
  if (!ownsPointer) {
    if (!teleop.stopRequired || hasTeleopInput()) return;
    event.preventDefault();
    event.stopPropagation();
    await stopTeleop("cancel", true);
    return;
  }
  event.preventDefault();
  event.stopPropagation();
  await stopStickAxis(role);
}

// Pointer ownership is keyed by pointerId for the whole page.  Move/up/cancel
// are observed once at the window and dispatched to the single role that owns
// the event's pointerId, so a terminal event for one contact can only ever
// release that contact.  No element pointer capture is used: each role's base
// only needs its pointerdown, and touch keeps its implicit capture so its move
// events keep bubbling through the window even when the finger leaves the base.
function stickRoleForPointer(pointerId) {
  for (const role of STICK_ROLES) {
    if (teleop.pointers[role] === pointerId) return role;
  }
  return null;
}

function handleStickPointerMove(event) {
  const role = stickRoleForPointer(event.pointerId);
  if (!role) return undefined;
  return stickPointerMove(role, event);
}

function handleStickPointerUp(event) {
  return routeStickTerminal("release", event);
}

function handleStickPointerCancel(event) {
  return routeStickTerminal("cancel", event);
}

// A real terminal event for a held pointer stops that stick for safety; only
// events for pointers nobody owns fall through to the stop-obligation check.
function routeStickTerminal(reason, event) {
  const role = stickRoleForPointer(event.pointerId);
  if (role) {
    return reason === "cancel" ? stickPointerCancel(role, event) : stickPointerUp(role, event);
  }
  // A failed send clears the captured pointers but keeps the stop obligation,
  // so the next terminal event for a now-unowned pointer must still deliver the
  // zero. A duplicate or unrelated terminal event must leave active steering
  // and throttle inputs in place.
  if (!teleop.stopRequired || hasTeleopInput()) return undefined;
  event.preventDefault();
  event.stopPropagation();
  return stopTeleop(reason, true);
}

// Wire the driving sticks: pointerdown on each base, everything afterwards at
// the window.  lostpointercapture is deliberately not observed; without capture
// it is not needed, and treating it as a cancel is what let one contact's
// capture-topology change recenter the other.
function attachStickPointerRouting() {
  for (const role of STICK_ROLES) {
    const base = stickBaseElement(role);
    if (!base || typeof base.addEventListener !== "function") continue;
    base.addEventListener("pointerdown", (event) => stickPointerDown(role, event));
    base.addEventListener("contextmenu", (event) => event.preventDefault());
  }
  window.addEventListener("pointermove", handleStickPointerMove, { passive: false });
  window.addEventListener("pointerup", handleStickPointerUp);
  window.addEventListener("pointercancel", handleStickPointerCancel);
}

async function handleJoystickBlur() {
  await stopTeleop("blur");
}

async function handleVisibilityChange() {
  if (document.hidden) {
    await stopTeleop("hidden");
    return;
  }
  noteLayoutResize();
}

function handlePageHide() {
  if (!teleop.active && !hasTeleopInput() && !teleop.stopRequired) return;
  stopTeleopSendLoop();
  resetTeleopAxes();
  teleop.active = false;
  teleop.lastSentAt = -Infinity;
  sendTeleopKeepaliveStop();
}

const JOYSTICK_REVEAL_MS = 420;
const JOYSTICK_HIDE_MS = 220;
const mappingJoystickVisibility = {
  token: 0,
  frameId: null,
  timerId: null,
  visible: false,
  requested: false,
  pendingReveal: false,
};

function updateMappingJoystickToggle() {
  const enabled = mappingJoystickVisibility.requested;
  const currentView = typeof state !== "undefined" ? state.view : null;
  const activeVehicle = typeof state !== "undefined" ? state.vehicle?.active : null;
  const dualAllowed = typeof dualTeleopAllowed === "function" ? dualTeleopAllowed() : false;
  const dockAllowed = currentView === "3d" && (activeVehicle !== "dual" || dualAllowed);
  for (const id of ["mappingJoystickToggle", "dockJoystickBtn"]) {
    const button = document.getElementById(id);
    if (!button) continue;
    button.setAttribute("aria-pressed", String(enabled));
    button.classList.toggle("active", enabled);
    if (id === "dockJoystickBtn") {
      button.disabled = activeVehicle === "dual" && !dockAllowed;
      button.textContent = enabled ? "收起遥控" : "遥控";
    } else {
      button.textContent = enabled ? "隐藏轮盘" : "显示轮盘";
      button.classList.toggle("start-log", !enabled);
      button.classList.toggle("stop-log", enabled);
    }
  }
  if (typeof updateDualTeleopBanner === "function") {
    updateDualTeleopBanner();
  }
}

function toggleMappingJoystick() {
  if (!navTeleopAllowed()) return;
  const visible = !mappingJoystickVisibility.requested;
  const result = setMappingJoystickVisible(visible, {
    deferReveal: pageTransition.active && pageTransition.expectsGrid,
  });
  if (!visible) exitJoystickLayout();
  return result;
}

function cancelMappingJoystickVisibility() {
  if (mappingJoystickVisibility.frameId !== null) {
    cancelAnimationFrame(mappingJoystickVisibility.frameId);
    mappingJoystickVisibility.frameId = null;
  }
  if (mappingJoystickVisibility.timerId !== null) {
    clearTimeout(mappingJoystickVisibility.timerId);
    mappingJoystickVisibility.timerId = null;
  }
}

function concealMappingJoystick(joystick) {
  if (!joystick) return;
  joystick.classList.remove("joystick-revealed");
  joystick.classList.add("joystick-concealed");
  joystick.inert = true;
  joystick.setAttribute("aria-hidden", "true");
}

function revealMappingJoystick(joystick, token) {
  if (token !== mappingJoystickVisibility.token) return; // stale request
  mappingJoystickVisibility.frameId = null;
  if (!joystick) return;
  joystick.classList.remove("joystick-concealed");
  joystick.classList.add("joystick-revealed");
  joystick.inert = false;
  joystick.setAttribute("aria-hidden", "false");
  mappingJoystickVisibility.visible = true;
}

function scheduleMappingJoystickReveal(joystick, token) {
  if (token !== mappingJoystickVisibility.token) return; // stale request
  if (glassMotionReduced()) {
    revealMappingJoystick(joystick, token);
    return;
  }
  mappingJoystickVisibility.frameId = requestAnimationFrame(() =>
    revealMappingJoystick(joystick, token),
  );
}

function flushPendingMappingJoystickReveal() {
  if (!mappingJoystickVisibility.pendingReveal) return;
  const token = mappingJoystickVisibility.token;
  mappingJoystickVisibility.pendingReveal = false;
  scheduleMappingJoystickReveal(document.getElementById("mappingJoystick"), token);
}

async function setMappingJoystickVisible(visible, options = {}) {
  mappingJoystickVisibility.requested = visible;
  updateMappingJoystickToggle();
  const joystick = document.getElementById("mappingJoystick");
  const stage = document.querySelector(".stage");
  if (stage) stage.classList.toggle("mapping-active", visible);

  mappingJoystickVisibility.token += 1;
  const token = mappingJoystickVisibility.token;
  cancelMappingJoystickVisibility();
  mappingJoystickVisibility.pendingReveal = false;

  if (!visible) {
    // Safety first: disable control and start the fade before awaiting the stop.
    concealMappingJoystick(joystick);
    mappingJoystickVisibility.visible = false;
    const hideMs = glassMotionReduced() ? 0 : JOYSTICK_HIDE_MS;
    if (hideMs === 0) {
      if (joystick) joystick.hidden = true;
    } else {
      mappingJoystickVisibility.timerId = setTimeout(() => {
        mappingJoystickVisibility.timerId = null;
        if (token !== mappingJoystickVisibility.token) return; // stale request
        if (joystick) joystick.hidden = true;
      }, hideMs);
    }
    if (teleop.active || teleop.stopRequired || hasTeleopInput()) await stopTeleop("tab");
    return;
  }

  // Expose the joystick while still visually concealed so it can be measured at
  // its final size, positioned, and only then faded into place.
  if (joystick) {
    joystick.hidden = false;
    concealMappingJoystick(joystick);
  }

  if (options.deferReveal) {
    // The sidebar grid is still sliding, so measuring now would persist a
    // mid-transition anchor. Stay concealed and inert until the settle flush
    // repositions the joystick at the final geometry.
    mappingJoystickVisibility.pendingReveal = true;
    return;
  }

  if (joystick) applyJoystickLayout();
  scheduleMappingJoystickReveal(joystick, token);
}
// --- End mapping joystick

// --- Joystick layout
const JOYSTICK_MIN_SIZE = 140;
const JOYSTICK_MAX_SIZE = 260;
const JOYSTICK_DEFAULT_SIZE = 180;
const JOYSTICK_VIEWPORT_MARGIN = 12;
// The CSS resize handle is 0.16 of the base and overhangs its edge by 0.08.
const JOYSTICK_RESIZE_HANDLE_OVERHANG_RATIO = 0.08;

const joystickLayout = {
  sticks: {
    throttle: { size: JOYSTICK_DEFAULT_SIZE, x: null, y: null },
    steering: { size: JOYSTICK_DEFAULT_SIZE, x: null, y: null },
  },
  mode: false,
  gesture: null,
  saveError: null,
  revision: 0,
};

function clampNumber(value, minimum, maximum) {
  return Math.max(minimum, Math.min(maximum, value));
}

function finiteNumberOr(value, fallback) {
  const number = Number(value);
  return Number.isFinite(number) ? number : fallback;
}

function finiteOffsetOrNull(value) {
  // A null/absent offset means "use the role default"; only a real number is
  // accepted, because Number(null) is 0 and would otherwise masquerade as one.
  if (typeof value !== "number") return null;
  return Number.isFinite(value) && value >= 0 ? value : null;
}

function clampedJoystickSize(value) {
  return clampNumber(value, JOYSTICK_MIN_SIZE, JOYSTICK_MAX_SIZE);
}

function joystickResizeOverhang(role) {
  return joystickLayout.sticks[role].size * JOYSTICK_RESIZE_HANDLE_OVERHANG_RATIO;
}

function joystickViewport() {
  return document.getElementById("view3d");
}

function joystickViewportWidth(viewport) {
  const raw = viewport?.clientWidth || 0;
  if (!raw) return 0;
  const app = typeof document.querySelector === "function" ? document.querySelector(".app") : null;
  if (!app || app.classList?.contains("sidebar-collapsed") || app.classList?.contains("system-mode")) {
    return raw;
  }
  if ((app.classList?.contains("dual-mode") || app.classList?.contains("mapping-mode")) &&
      window.matchMedia?.("(max-width: 720px)").matches) {
    return raw;
  }
  const panel = typeof document.getElementById === "function" ? document.getElementById("controlPanel") : null;
  const panelWidth = panel?.offsetWidth || 0;
  if (!panelWidth) return raw;
  return Math.max(240, raw - panelWidth - 28);
}

function joystickContainer() {
  return document.getElementById("mappingJoystick");
}

function stickElement(role) {
  return document.getElementById(role === "throttle" ? "throttleStick" : "steeringStick");
}

function applyStickSize(role) {
  const stick = stickElement(role);
  if (!stick) return;
  stick.style.setProperty("--stick-size", `${joystickLayout.sticks[role].size}px`);
}

function stickMaxLeft(size, viewportWidth, overhang) {
  return Math.max(
    JOYSTICK_VIEWPORT_MARGIN,
    viewportWidth - size - JOYSTICK_VIEWPORT_MARGIN - overhang,
  );
}

function stickMaxTop(size, viewportHeight, overhang) {
  return Math.max(
    JOYSTICK_VIEWPORT_MARGIN,
    viewportHeight - size - JOYSTICK_VIEWPORT_MARGIN - overhang,
  );
}

// The single coordinate reference and clamping routine shared by the live
// preview and the applied/saved geometry.  Offsets are viewport pixels from the
// top-left; a null offset means the role default (throttle lower-left, steering
// lower-right).  A saved in-bounds position is used unchanged, so collapsing or
// expanding the sidebar never rescales or rebases it.
function stickGeometry(role, viewportWidth, viewportHeight) {
  const stick = joystickLayout.sticks[role];
  const size = stick.size;
  const overhang = joystickResizeOverhang(role);
  const defaultLeft =
    role === "throttle"
      ? JOYSTICK_VIEWPORT_MARGIN
      : viewportWidth - size - JOYSTICK_VIEWPORT_MARGIN - overhang;
  const defaultTop = viewportHeight - size - JOYSTICK_VIEWPORT_MARGIN - overhang;
  const left = Number.isFinite(stick.x) ? stick.x : defaultLeft;
  const top = Number.isFinite(stick.y) ? stick.y : defaultTop;
  return {
    left: clampNumber(
      left,
      JOYSTICK_VIEWPORT_MARGIN,
      stickMaxLeft(size, viewportWidth, overhang),
    ),
    top: clampNumber(
      top,
      JOYSTICK_VIEWPORT_MARGIN,
      stickMaxTop(size, viewportHeight, overhang),
    ),
    size,
    overhang,
  };
}

function applyJoystickLayout() {
  const joystick = joystickContainer();
  const viewport = joystickViewport();
  for (const role of STICK_ROLES) applyStickSize(role);
  if (!viewport) {
    updateHudPlacement();
    return;
  }
  if (joystick && joystick.hidden) {
    updateHudPlacement();
    return;
  }
  const viewportWidth = joystickViewportWidth(viewport);
  const viewportHeight = viewport.clientHeight || 0;
  if (!viewportWidth || !viewportHeight) {
    updateHudPlacement();
    return;
  }
  for (const role of STICK_ROLES) {
    const stick = stickElement(role);
    if (!stick) continue;
    const geometry = stickGeometry(role, viewportWidth, viewportHeight);
    stick.style.left = `${geometry.left}px`;
    stick.style.top = `${geometry.top}px`;
    // Materialize a null role default the first time it is shown at a real
    // viewport so a later sidebar collapse cannot recompute the steering
    // default from the wider viewport and drift the stick off its pixels.
    // Finite (including clamped-out) offsets are never rewritten, and this is
    // in-memory only: saving still happens through the layout gesture paths.
    const stored = joystickLayout.sticks[role];
    if (!Number.isFinite(stored.x)) stored.x = geometry.left;
    if (!Number.isFinite(stored.y)) stored.y = geometry.top;
  }
  updateHudPlacement();
}

// Copy the applied (possibly clamped) preview back into the in-memory model so
// a save writes exactly the geometry the operator sees.
function syncStickOffsetsFromDom(role) {
  const stick = stickElement(role);
  if (!stick) return;
  const left = Number.parseFloat(stick.style.left);
  const top = Number.parseFloat(stick.style.top);
  if (Number.isFinite(left)) joystickLayout.sticks[role].x = left;
  if (Number.isFinite(top)) joystickLayout.sticks[role].y = top;
}

function beginJoystickMove(role, event) {
  if (!joystickLayout.mode || joystickLayout.gesture) return;
  event.preventDefault();
  event.stopPropagation();
  const stick = stickElement(role);
  const viewport = joystickViewport();
  if (!stick || !viewport) return;
  // A new gesture invalidates any preference response still in flight so its
  // saved values cannot overwrite the live preview.
  joystickLayout.revision += 1;
  const stickRect = stick.getBoundingClientRect();
  const viewportRect = viewport.getBoundingClientRect();
  joystickLayout.gesture = {
    kind: "move",
    role,
    pointerId: event.pointerId,
    startX: event.clientX,
    startY: event.clientY,
    left: stickRect.left - viewportRect.left,
    top: stickRect.top - viewportRect.top,
  };
  const handle = event.currentTarget;
  if (handle && typeof handle.setPointerCapture === "function") {
    handle.setPointerCapture(event.pointerId);
  }
}

function moveJoystickGesture(event) {
  const gesture = joystickLayout.gesture;
  if (!gesture || gesture.kind !== "move" || event.pointerId !== gesture.pointerId) return;
  event.preventDefault();
  event.stopPropagation();
  const stick = stickElement(gesture.role);
  const viewport = joystickViewport();
  if (!stick || !viewport) return;
  const viewportWidth = joystickViewportWidth(viewport);
  const viewportHeight = viewport.clientHeight || 0;
  const size = joystickLayout.sticks[gesture.role].size;
  const overhang = joystickResizeOverhang(gesture.role);
  const left = clampNumber(
    gesture.left + (event.clientX - gesture.startX),
    JOYSTICK_VIEWPORT_MARGIN,
    stickMaxLeft(size, viewportWidth, overhang),
  );
  const top = clampNumber(
    gesture.top + (event.clientY - gesture.startY),
    JOYSTICK_VIEWPORT_MARGIN,
    stickMaxTop(size, viewportHeight, overhang),
  );
  joystickLayout.sticks[gesture.role].x = left;
  joystickLayout.sticks[gesture.role].y = top;
  stick.style.left = `${left}px`;
  stick.style.top = `${top}px`;
  updateHudPlacement();
}

function beginJoystickResize(role, event) {
  if (!joystickLayout.mode || joystickLayout.gesture) return;
  event.preventDefault();
  event.stopPropagation();
  // A new gesture invalidates any preference response still in flight so its
  // saved values cannot overwrite the live preview.
  joystickLayout.revision += 1;
  joystickLayout.gesture = {
    kind: "resize",
    role,
    pointerId: event.pointerId,
    startX: event.clientX,
    startY: event.clientY,
    startSize: joystickLayout.sticks[role].size,
  };
  const handle = event.currentTarget;
  if (handle && typeof handle.setPointerCapture === "function") {
    handle.setPointerCapture(event.pointerId);
  }
}

function resizeJoystickGesture(event) {
  const gesture = joystickLayout.gesture;
  if (!gesture || gesture.kind !== "resize" || event.pointerId !== gesture.pointerId) return;
  event.preventDefault();
  event.stopPropagation();
  const delta = event.clientX - gesture.startX + (event.clientY - gesture.startY);
  joystickLayout.sticks[gesture.role].size = clampedJoystickSize(
    gesture.startSize + delta,
  );
  applyJoystickLayout();
}

async function finishJoystickGesture(event) {
  const gesture = joystickLayout.gesture;
  if (!gesture) return;
  if (event && event.pointerId !== undefined && event.pointerId !== gesture.pointerId) return;
  if (event) {
    event.preventDefault();
    event.stopPropagation();
  }
  const role = gesture.role;
  joystickLayout.gesture = null;
  applyJoystickLayout();
  syncStickOffsetsFromDom(role);
  await persistJoystickPreferences();
}

function renderJoystickSettingsError() {
  const element = document.getElementById("joystickSettingsError");
  if (!element) return;
  if (joystickLayout.saveError) {
    element.hidden = false;
    element.textContent = `Joystick error: ${joystickLayout.saveError}`;
  } else {
    element.hidden = true;
    element.textContent = "";
  }
}

function setJoystickHandleAttributes() {
  const settings = document.getElementById("joystickSettings");
  if (settings) settings.setAttribute("aria-pressed", String(joystickLayout.mode));
  const joystick = joystickContainer();
  if (joystick) joystick.classList.toggle("layout-mode", joystickLayout.mode);
}

async function enterJoystickLayout() {
  if (joystickLayout.mode) return;
  teleop.layoutMode = true;
  await stopTeleop("settings", true);
  // A tab change or Done press during the awaited stop clears
  // teleop.layoutMode; its continuation must not re-enable layout mode.
  if (!teleop.layoutMode) return;
  joystickLayout.mode = true;
  joystickLayout.saveError = null;
  setJoystickHandleAttributes();
  renderJoystickSettingsError();
  applyJoystickLayout();
}

function exitJoystickLayout() {
  if (!joystickLayout.mode && !teleop.layoutMode) return;
  teleop.layoutMode = false;
  joystickLayout.mode = false;
  joystickLayout.gesture = null;
  setJoystickHandleAttributes();
  renderJoystickSettingsError();
  applyJoystickLayout();
}

function applySavedStickPreferences(saved, fallbackToDefaults) {
  for (const role of STICK_ROLES) {
    const stick = joystickLayout.sticks[role];
    const source = saved && typeof saved === "object" ? saved[role] : null;
    if (source && typeof source === "object") {
      stick.size = clampedJoystickSize(
        finiteNumberOr(
          source.size,
          fallbackToDefaults ? JOYSTICK_DEFAULT_SIZE : stick.size,
        ),
      );
      stick.x = finiteOffsetOrNull(source.x);
      stick.y = finiteOffsetOrNull(source.y);
    } else if (fallbackToDefaults) {
      stick.size = JOYSTICK_DEFAULT_SIZE;
      stick.x = null;
      stick.y = null;
    }
  }
}

// Layer checkboxes are shared robot-side preferences, so a fresh browser or a
// restarted page opens with the operator's saved scene instead of all-on.
let layerPreferencesDirty = false;

function applySavedLayerPreferences(saved) {
  if (layerPreferencesDirty || !saved || typeof saved !== "object") return;
  document.querySelectorAll("input[data-layer]").forEach((input) => {
    const name = input.dataset.layer;
    if (typeof saved[name] !== "boolean") return;
    input.checked = saved[name];
    LAYERS[name].enabled = saved[name];
    if (LAYERS[name].object) LAYERS[name].object.visible = saved[name];
  });
  applySingleOfflineGridVisibility();
  ensureMapRenderLoop();
  syncCloudStream();
  void refreshController.tick();
}

async function refreshLayerPreferences() {
  try {
    const data = await getJson("/api/ui/preferences");
    applySavedLayerPreferences(data && data.layers);
  } catch (_error) {
    // Keep the markup defaults when the saved preferences are unavailable.
  }
}

async function persistLayerPreferences() {
  const layers = {};
  document.querySelectorAll("input[data-layer]").forEach((input) => {
    layers[input.dataset.layer] = input.checked;
  });
  try {
    await postJson("/api/ui/preferences", { layers });
  } catch (_error) {
    // A failed save keeps the local choice for this page session.
  }
}

async function persistJoystickPreferences() {
  joystickLayout.revision += 1;
  const revision = joystickLayout.revision;
  // Resolve any role-default (null) offsets to the geometry on screen before
  // posting, so a resize-only gesture still saves concrete viewport pixels.
  applyJoystickLayout();
  for (const role of STICK_ROLES) syncStickOffsetsFromDom(role);
  try {
    const data = await postJson("/api/ui/preferences", {
      throttle: { ...joystickLayout.sticks.throttle },
      steering: { ...joystickLayout.sticks.steering },
    });
    if (revision !== joystickLayout.revision) return false;
    applySavedStickPreferences(data && data.joystick ? data.joystick : null, false);
    joystickLayout.saveError = null;
    renderJoystickSettingsError();
    applyJoystickLayout();
    return true;
  } catch (error) {
    if (revision !== joystickLayout.revision) return false;
    joystickLayout.saveError = error.message;
    renderJoystickSettingsError();
    applyJoystickLayout();
    return false;
  }
}

async function refreshJoystickPreferences() {
  const revision = joystickLayout.revision;
  try {
    const data = await getJson("/api/ui/preferences");
    if (revision !== joystickLayout.revision) return;
    applySavedStickPreferences(data && data.joystick ? data.joystick : null, true);
  } catch (_error) {
    // Keep the defaults already in joystickLayout when the request fails.
  }
  applyJoystickLayout();
}

function updateHudPlacement() {
  const stage = document.querySelector(".stage");
  const hud = document.getElementById("hud");
  const joystick = joystickContainer();
  if (!stage || !hud) return;
  if (state.view !== "mapping" || !joystick || joystick.hidden) {
    stage.classList.remove("hud-lower-right", "hud-center");
    return;
  }
  // Both lower corners hold a stick, so the HUD parks at the lower center
  // between them while Mapping is active.
  stage.classList.remove("hud-lower-right");
  stage.classList.toggle("hud-center", true);
}
// --- End joystick layout

// --- Sidebar collapse
const sidebarState = { collapsed: false };
// The effective collapse starts false because the initial DOM is expanded.
let appliedEffectiveCollapse = false;

function syncSidebarToggle(toggle) {
  if (!toggle) return;
  toggle.setAttribute("aria-expanded", String(!sidebarState.collapsed));
  toggle.setAttribute(
    "aria-label",
    sidebarState.collapsed ? "Expand sidebar" : "Collapse sidebar",
  );
}

// Applies the effective sidebar collapse. options.snapGrid skips the CSS grid
// slide for this one change: a live 3D view re-syncs its drawing buffer on every
// frame of the slide (resizeAll -> renderer.setSize), which stalls weak GPUs
// once the scene holds six figures of points.
function applyEffectiveSidebar(options = {}) {
  const effective = sidebarState.collapsed || state.view === "system";
  const app = document.querySelector(".app");
  const panel = document.getElementById("controlPanel");
  const toggle = document.getElementById("sidebarToggle");
  if (appliedEffectiveCollapse === effective) {
    syncSidebarToggle(toggle);
    return { changed: false, snapped: false };
  }
  const snapped = Boolean(options.snapGrid) && Boolean(app) && !glassMotionReduced();
  if (snapped) app.classList.add("grid-snap");
  appliedEffectiveCollapse = effective;
  if (app) app.classList.toggle("sidebar-collapsed", effective);
  if (snapped) {
    // Commit the snapped columns before restoring the transition, otherwise the
    // browser would interpolate from the previous width.
    void app.offsetWidth;
    app.classList.remove("grid-snap");
  }
  if (panel) {
    panel.inert = effective;
    panel.setAttribute("aria-hidden", String(effective));
  }
  syncSidebarToggle(toggle);
  if (effective && panel && panel.contains(document.activeElement)) {
    // System mode hides the toggle, so hand focus to the visible system tab.
    const focusTarget =
      state.view === "system"
        ? document.getElementById("tabSystem") || document.querySelector("#viewTabs .tab.active")
        : toggle;
    if (focusTarget) focusTarget.focus();
  }
  return { changed: true, snapped };
}

function setSidebarCollapsed(collapsed) {
  sidebarState.collapsed = Boolean(collapsed);
  // Deliberate toggle: keep the slide, only tab switches snap.
  if (applyEffectiveSidebar().changed) {
    beginLayoutTransition({ gridChanged: true });
    ensureMapRenderLoop();
  }
}

function toggleSidebar() {
  setSidebarCollapsed(!sidebarState.collapsed);
}

function observeMapStageResize() {
  if (typeof ResizeObserver !== "function") return;
  const stage = document.querySelector(".stage");
  if (!stage) return;
  const observer = new ResizeObserver(() => {
    noteLayoutResize();
  });
  observer.observe(stage);
}
// --- End sidebar collapse

// --- Page transition state machine
const LAYOUT_SETTLE_FALLBACK_MS = 780;

const pageTransition = {
  active: false,
  token: 0,
  pendingFlush: false,
  // A transition may settle early only when the grid geometry itself changed.
  // Pure view/panel/thumb transitions have no grid event to trust, so they
  // settle on the fallback timer instead.
  expectsGrid: false,
  fallbackTimerId: null,
  fallbackFrameId: null,
  resizeFrameId: null,
};

function cancelLayoutFallback() {
  if (pageTransition.fallbackTimerId !== null) {
    clearTimeout(pageTransition.fallbackTimerId);
    pageTransition.fallbackTimerId = null;
  }
  if (pageTransition.fallbackFrameId !== null) {
    cancelAnimationFrame(pageTransition.fallbackFrameId);
    pageTransition.fallbackFrameId = null;
  }
}

function beginLayoutTransition(options = {}) {
  // A grid run that is still physically moving stays sticky: a later pure
  // (tab/panel) begin must not clear expectsGrid, or live resize would stop and
  // a joystick reveal could measure mid-slide. settleLayoutTransition clears it.
  const existingGridInFlight =
    pageTransition.active && pageTransition.expectsGrid;
  const snapped = Boolean(options.snapped) && !glassMotionReduced();
  pageTransition.token += 1;
  const token = pageTransition.token;
  pageTransition.active = true;
  pageTransition.pendingFlush = true;
  // A snapped grid never moves, so nothing needs per-frame viewport sync; the
  // next-frame settle resizes the drawing buffer once.
  pageTransition.expectsGrid =
    !snapped && (existingGridInFlight || Boolean(options.gridChanged));
  cancelLayoutFallback();
  if (snapped || glassMotionReduced()) {
    pageTransition.fallbackFrameId = requestAnimationFrame(
      () => settleLayoutTransition(token),
    );
  } else {
    pageTransition.fallbackTimerId = setTimeout(
      () => settleLayoutTransition(token),
      LAYOUT_SETTLE_FALLBACK_MS,
    );
  }
  return token;
}

function settleLayoutTransition(token) {
  if (token !== pageTransition.token) return; // stale request
  // Cancel only through the API that produced the handle: timeout and frame
  // ids can numerically collide, so cross-cancelling would hit unrelated work.
  cancelLayoutFallback();
  pageTransition.active = false;
  pageTransition.expectsGrid = false;
  if (pageTransition.pendingFlush) {
    pageTransition.pendingFlush = false;
    doDeferredLayoutFlush();
  }
}

function noteLayoutResize() {
  if (pageTransition.active) {
    pageTransition.pendingFlush = true;
    return;
  }
  if (pageTransition.resizeFrameId !== null) return;
  pageTransition.resizeFrameId = requestAnimationFrame(() => {
    pageTransition.resizeFrameId = null;
    doDeferredLayoutFlush();
  });
}

function doDeferredLayoutFlush() {
  if (pageTransition.active) {
    // Never resize the drawing buffer mid-transition; the settle will flush.
    pageTransition.pendingFlush = true;
    return;
  }
  resizeAll(); // the only renderer.setSize call site
  applyJoystickLayout();
  updateHudPlacement();
  // Any reveal deferred for the grid slide may now measure settled geometry.
  flushPendingMappingJoystickReveal();
  updateCamera();
  renderer.render(scene, activeCamera()); // synchronous settle frame
}

function handleLayoutTransitionEnd(event) {
  // Settle layout transitions once the floating card slide or app grid finishes.
  if (!pageTransition.active || !pageTransition.expectsGrid) return;
  if (event.pseudoElement) return;
  const appEl = document.querySelector(".app");
  const panelEl = document.getElementById("controlPanel");
  const appDone = event.target === appEl && event.propertyName === "grid-template-columns";
  const panelDone = event.target === panelEl && event.propertyName === "transform";
  if (!appDone && !panelDone) return;
  settleLayoutTransition(pageTransition.token);
}

function attachLayoutTransitionListener() {
  const appEl = document.querySelector(".app");
  if (appEl) appEl.addEventListener("transitionend", handleLayoutTransitionEnd);
  const panelEl = document.getElementById("controlPanel");
  if (panelEl) panelEl.addEventListener("transitionend", handleLayoutTransitionEnd);
}
// --- End page transition state machine

function maybeClearGoalFromActionStatus() {
  if (!state.activeGoal || !state.navigationAction || !state.navigationAction.data) return;
  const status = state.navigationAction.data.status;
  const stamp = state.navigationAction.stamp || 0;
  if (status === "succeeded" && stamp >= state.activeGoal.publishedAt) {
    state.activeGoal = null;
    state.lastGoal = null;
    refreshController.invalidatePaths();
    state.paths = {};
    state.hideCompletedPaths = true;
    updateTargetPoseDisplay();
    updateTargetMarkers();
    updatePaths();
  }
}

const GLASS_DROP_FALLBACK_MS = 520;
const glassDropCleanups = new WeakMap();

function clearGlassDrop(element) {
  const pending = glassDropCleanups.get(element);
  if (!pending) return;
  glassDropCleanups.delete(element);
  element.removeEventListener("animationend", pending.clear);
  window.clearTimeout(pending.timerId);
  element.classList.remove("glass-drop");
}

function markGlassDrop(element) {
  if (!element) return;
  // Rapid re-marks must not stack listeners or timers: retire the prior
  // cleanup before arming the next one.
  clearGlassDrop(element);
  element.classList.remove("glass-drop");
  // One forced reflow restarts the keyframes when the same element is re-marked.
  void element.offsetWidth;
  element.classList.add("glass-drop");
  const clear = () => clearGlassDrop(element);
  element.addEventListener("animationend", clear, { once: true });
  const timerId = window.setTimeout(clear, GLASS_DROP_FALLBACK_MS);
  glassDropCleanups.set(element, { clear, timerId });
}

const TAB_ORDER = ["3d", "mapping", "system"];
let viewTabsControl = null;
let modeSegmentControl = null;

// One reusable drag controller positions and drags both segmented controls.
// Selection still flows through the existing click/keyboard handlers; a drag
// release calls the same setTab/setMode path exactly once.
function attachSegmentedControls() {
  const viewTabs = document.getElementById("viewTabs");
  if (viewTabs) {
    viewTabsControl = createSegmentedControl({
      track: viewTabs,
      buttons: Array.from(viewTabs.querySelectorAll(".tab")),
      onSelect: (index) => setTab(TAB_ORDER[index]),
    });
  }
  const modeSegment = document.getElementById("modeSegment");
  if (modeSegment) {
    const modeButtons = Array.from(modeSegment.querySelectorAll(".mode"));
    modeSegmentControl = createSegmentedControl({
      track: modeSegment,
      buttons: modeButtons,
      onSelect: (index) => setMode(modeButtons[index].dataset.mode),
    });
  }
}

function setMode(mode) {
  const previousMode = state.mode;
  state.mode = mode;
  document.getElementById("modeSegment").dataset.active = mode;
  let shouldClearSelection = false;
  if (previousMode !== mode) {
    shouldClearSelection = true;
  }
  if (mode === "view") {
    shouldClearSelection = true;
  }
  if (shouldClearSelection) {
    state.selection = null;
    updateSelectionDisplay();
  }
  document.querySelectorAll(".mode").forEach((button) => {
    button.classList.toggle("active", button.dataset.mode === mode);
  });
  if (modeSegmentControl) modeSegmentControl.sync();
  if (previousMode !== mode) markGlassDrop(document.getElementById("modeSegment"));
  updatePublishPoseButton();
  updateTargetMarkers();
  updateDockControls();
}

function focusIfInside(container, target) {
  if (!container || !target) return;
  const active = document.activeElement;
  if (active && active !== document.body && container.contains(active)) target.focus();
}

function setTab(tab) {
  const view3d = document.getElementById("view3d");
  const viewSystem = document.getElementById("viewSystem");
  const viewTabs = document.getElementById("viewTabs");
  const previous3dActive = view3d.classList.contains("active");
  const previousSystemActive = viewSystem.classList.contains("active");
  const previousPanel = document.querySelector(".panel-view.active");
  const previousTab = viewTabs.dataset.active;

  state.view = tab;
  viewTabs.dataset.active = tab;
  document.getElementById("tab3dMap").classList.toggle("active", tab === "3d");
  document.getElementById("tabMapping").classList.toggle("active", tab === "mapping");
  document.getElementById("tabSystem").classList.toggle("active", tab === "system");
  if (viewTabsControl) viewTabsControl.sync();

  const isMapView = tab === "3d" || tab === "mapping";
  view3d.classList.toggle("active", isMapView);
  viewSystem.classList.toggle("active", tab === "system");
  view3d.inert = !isMapView;
  view3d.setAttribute("aria-hidden", String(!isMapView));
  viewSystem.inert = tab !== "system";
  viewSystem.setAttribute("aria-hidden", String(tab !== "system"));

  document.querySelector(".app").classList.toggle("system-mode", tab === "system");
  document.querySelector(".app").classList.toggle("mapping-mode", tab === "mapping");

  // Leaving or entering Mapping resets the explicit opt-in. Hiding also stops
  // teleop synchronously before the layout transition starts.
  if (tab !== previousTab) {
    setMappingJoystickVisible(false);
    exitJoystickLayout();
  }

  const panelName = tab === "system" ? "" : (tab === "mapping" ? "mapping" : "navigation");
  document.querySelectorAll("[data-panel]").forEach((panel) => {
    const isActive = panel.dataset.panel === panelName;
    panel.classList.toggle("active", panel.dataset.panel === panelName);
    panel.inert = !isActive;
    panel.setAttribute("aria-hidden", String(!isActive));
  });

  const dual = state.vehicle?.active === "dual";
  document.querySelector(".app").classList.toggle("dual-mode", dual);
  if (tab === "3d" && dual) {
    dualView.root.visible = true;
  } else {
    dualView.hide();
  }
  updateDockControls();
  updateMappingJoystickToggle();
  layerGroup.visible = tab === "3d" && !dual;
  pathGroup.visible = tab === "3d" && !dual;
  markerGroup.visible = tab === "3d";
  vehicleGroup.visible = tab === "3d" && !dual;
  applySingleSimSceneVisibility();
  applySingleOfflineGridVisibility();
  mappingLayerGroup.visible = tab === "mapping";
  mappingPathGroup.visible = tab === "mapping";
  mappingExplorationPathGroup.visible = tab === "mapping";
  mappingWaypointGroup.visible = tab === "mapping";
  mappingVehicleGroup.visible = tab === "mapping";
  mappingCoopFrontierGroup.visible = tab === "mapping";
  updatePerceptionWindow();

  const viewChanged =
    view3d.classList.contains("active") !== previous3dActive ||
    viewSystem.classList.contains("active") !== previousSystemActive;
  const panelChanged = document.querySelector(".panel-view.active") !== previousPanel;
  // Entering or leaving System changes the sidebar width. Snap that one grid
  // change instead of sliding it: the resumed 3D render loop would otherwise
  // rebuild the drawing buffer every frame of the 650ms slide.
  const sidebar = applyEffectiveSidebar({ snapGrid: true });
  const sidebarChanged = sidebar.changed;

  if (viewChanged || panelChanged || sidebarChanged) {
    if (previousTab !== tab) markGlassDrop(viewTabs);
    beginLayoutTransition({ gridChanged: sidebarChanged, snapped: sidebar.snapped });
  }

  // Defer whenever the grid is still moving: either this click changed the
  // sidebar geometry, or an earlier click left a grid-expecting transition in
  // flight and a re-entrant Mapping click must not measure mid-slide.
  const deferJoystickReveal =
    sidebarChanged || (pageTransition.active && pageTransition.expectsGrid);

  if (tab === "mapping" && mappingJoystickVisibility.requested) {
    setMappingJoystickVisible(true, { deferReveal: deferJoystickReveal });
  }

  const activeTabButton =
    tab === "system"
      ? document.getElementById("tabSystem")
      : tab === "mapping"
        ? document.getElementById("tabMapping")
        : document.getElementById("tab3dMap");
  if (previous3dActive && !view3d.classList.contains("active")) {
    focusIfInside(view3d, activeTabButton);
  }
  if (previousSystemActive && !viewSystem.classList.contains("active")) {
    focusIfInside(viewSystem, activeTabButton);
  }
  if (previousPanel && previousPanel !== document.querySelector(".panel-view.active")) {
    focusIfInside(previousPanel, activeTabButton);
  }

  if (isMapView) {
    ensureMapRenderLoop();
  } else {
    pauseMapRenderLoop();
  }

  if (tab === "3d") {
    void refreshController.tick();
  } else if (tab === "mapping") {
    pollMappingState();
    void refreshController.tick();
  } else if (tab === "system") {
    pollSystem();
    if (typeof pollTf === "function") pollTf();
    if (typeof refreshSavedLogSessions === "function") refreshSavedLogSessions();
  }
  // One metadata stream for the visible view; switching tabs or hiding the
  // page closes the previous stream before a replacement is opened.
  syncCloudStream();

  // Hidden System view must not poll or accept graph interaction.
  if (typeof ensureTfGraphView === "function") {
    const tfGraph = ensureTfGraphView();
    if (tfGraph) tfGraph.setActive(tab === "system");
  }
}

function selectedPosePayload() {
  return { ...state.selection };
}

function updatePublishPoseButton() {
  const button = document.getElementById("publishPose");
  const control = state.navigationControl;
  const transitioning = Boolean(control) && ["pausing", "resuming", "clearing"].includes(control.state);
  button.disabled = state.mode === "view";
  if (state.mode === "goal" && transitioning) {
    button.disabled = true;
  }
  if (state.vehicle?.active === "dual") {
    button.disabled ||= dualView.focus === "mission" ||
      (state.mode === "goal" && dualView.mission?.status === 1);
  }
  button.textContent = "✓ 立即下发";
}

async function publishPose() {
  const result = document.getElementById("publishResult");
  if (state.mode === "view") {
    result.textContent = "Switch to Initial Pose or Goal mode first.";
    return;
  }
  if (!state.selection) {
    result.textContent = "Select a pose in the 3D map first.";
    return;
  }
  try {
    if (state.mode === "initial") {
      const response = await postJson("/api/initialpose", selectedPosePayload());
      state.selection = null;
      updateSelectionDisplay();
      updateTargetMarkers();
      result.textContent = `${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`;
      return;
    }
    if (state.mode === "goal") {
      const payload = selectedPosePayload();
      const response = await postJson("/api/goal", payload);
      state.activeGoal = { ...payload, publishedAt: response.stamp };
      state.lastGoal = { ...state.activeGoal };
      state.hideCompletedPaths = false;
      refreshController.invalidatePaths();
      state.paths = {};
      state.selection = null;
      updateSelectionDisplay();
      updatePaths();
      updateTargetPoseDisplay();
      updateTargetMarkers();
      result.textContent = `${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`;
    }
  } catch (error) {
    result.textContent = `Publish failed: ${error.message}`;
  }
}

function setManagedActionStatus(message) {
  const result = document.getElementById("publishResult");
  const text = message == null ? "" : String(message);
  if (result) result.textContent = text;
  // The hardware startup card is mounted on both pages; both status lines show
  // the latest managed-process result or error and stay hidden when empty.
  document.querySelectorAll("[data-managed-status]").forEach((element) => {
    element.textContent = text;
    element.hidden = text === "";
  });
}

async function stopManagedTarget(target) {
  try {
    if (state.vehicle?.active === "dual") {
      const robot = activeMappingRobot();
      const response = await postJson("/api/coop/process", { robot, target, action: "stop" });
      setManagedActionStatus(`${robot} ${response.message || "已停止"}`);
      if (target === "mapping") {
        clearMappingSceneState();
      }
      pollState();
      return true;
    }
    const response = await postJson("/api/managed/stop", { target });
    setManagedActionStatus(`${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`);
    if (target === "all" || target === "localization") {
      clearMapSceneState();
    } else if (target === "navigation") {
      clearNavigationSceneState();
      clearNavigationLayers();
    } else if (target === "mapping") {
      clearMappingSceneState();
    }
    pollState();
    await pollLogs();
    return true;
  } catch (error) {
    setManagedActionStatus(`Stop failed: ${error.message}`);
    return false;
  }
}

async function startManagedTarget(target) {
  try {
    if (state.vehicle?.active === "dual") {
      const robot = activeMappingRobot();
      if (target === "mapping") {
        clearMappingSceneState();
      }
      const payload = { robot, target, action: "start" };
      if (target === "exploration") {
        payload.planner = "multilayer";
      }
      const response = await postJson("/api/coop/process", payload);
      setManagedActionStatus(`${robot} ${response.message || "已启动"}`);
      pollState();
      return true;
    }
    if (target === "mapping") {
      clearMappingSceneState();
    }
    const response = await postJson("/api/managed/start", { target });
    setManagedActionStatus(`${response.message} @ ${new Date(response.stamp * 1000).toLocaleTimeString()}`);
    await pollLogs();
    return true;
  } catch (error) {
    setManagedActionStatus(`Start failed: ${error.message}`);
    // Revalidate the selection so a stale/unavailable map becomes visible.
    refreshMaps();
    return false;
  }
}

function attachTopicLoggingEvents() {
  document.querySelectorAll("[data-topic-logging-toggle]").forEach((button) => {
    // Nested click targets bubble to the button; desired state is never read
    // from the event target.
    button.addEventListener("click", () => toggleTopicLogging());
  });
}

function attachEvents() {
  dualView.attach((target) => {
    setMode(target === "mission" ? "goal" : "view");
    if (target === "mission" && mappingJoystickVisibility.requested) {
      setMappingJoystickVisible(false);
    }
    updateMappingJoystickToggle();
    updateDockControls();
    void pollState();
  });

  const singleSubTabs = document.getElementById("singleSubTabs");
  if (singleSubTabs) {
    singleSubTabs.addEventListener("click", (event) => {
      const btn = event.target.closest("[data-single-tab]");
      if (!btn) return;
      const tab = btn.dataset.singleTab;
      for (const b of singleSubTabs.querySelectorAll("[data-single-tab]")) {
        b.classList.toggle("active", b === btn);
      }
      for (const pane of document.querySelectorAll("[data-single-pane]")) {
        const active = pane.dataset.singlePane === tab;
        pane.classList.toggle("active", active);
        pane.hidden = !active;
      }
    });
  }

  document.getElementById("dockFocusGroup")?.addEventListener("click", (event) => {
    const btn = event.target.closest("[data-dock-focus]");
    if (!btn) return;
    const target = btn.dataset.dockFocus;
    if (dualView.focus === target) {
      if (target === "mission" && state.mode !== "goal") setMode("goal");
      return;
    }
    dualView.setFocus(target);
  });

  document.getElementById("dockCancelBtn")?.addEventListener("click", () => {
    state.selection = null;
    updateSelectionDisplay();
    updateTargetMarkers();
  });

  const dockAutoPublish = document.getElementById("dockAutoPublish");
  if (dockAutoPublish) {
    try {
      dockAutoPublish.checked = window.localStorage.getItem("web_control.dock.auto_publish") === "1";
    } catch {
      // Ignore storage read errors.
    }
    dockAutoPublish.addEventListener("change", () => {
      try {
        window.localStorage.setItem("web_control.dock.auto_publish", dockAutoPublish.checked ? "1" : "0");
      } catch {
        // Ignore storage write errors.
      }
    });
  }

  syncCameraModeButtons();
  document.getElementById("mapCameraTools")?.addEventListener("click", (event) => {
    const camBtn = event.target.closest("[data-dock-cam]");
    if (!camBtn) return;
    const mode = camBtn.dataset.dockCam;
    if (mode === "top") {
      state.camera.ortho = true;
      state.camera.pitch = Math.PI / 2;
      state.camera.yaw = -Math.PI / 2;
      syncCameraModeButtons();
      ensureMapRenderLoop();
    } else if (mode === "iso") {
      state.camera.ortho = false;
      state.camera.pitch = 0.72;
      state.camera.yaw = 0.85;
      syncCameraModeButtons();
      ensureMapRenderLoop();
    } else if (mode === "fit") {
      const isMapping = state.view === "mapping";
      if (!isMapping && state.vehicle?.active === "dual") {
        dualView.frameAll();
      } else {
        const obj = isMapping
          ? [MAPPING_LAYERS.global_map, MAPPING_LAYERS.ground, MAPPING_LAYERS.terrain]
            .find((layer) => layer?.enabled && layer.object?.geometry)?.object
          : LAYERS.global_map?.object || LAYERS.mapcloud?.object || LAYERS.grid_terrain?.object;
        if (obj?.geometry) {
          obj.geometry.computeBoundingBox();
          const box = obj.geometry.boundingBox;
          if (box && !box.isEmpty()) {
            box.getCenter(state.camera.target);
            const size = new THREE.Vector3();
            box.getSize(size);
            state.camera.distance = Math.max(12, Math.min(220, Math.hypot(size.x, size.z) * 0.95));
          }
        } else {
          state.camera.target.set(0, 0, 0);
          state.camera.distance = 26;
        }
        ensureMapRenderLoop();
      }
    }
  });
  window.addEventListener("resize", noteLayoutResize);
  document.getElementById("mappingRobotSelect")?.addEventListener("change", () => {
    syncUnifiedMappingTargets({ vehicles: state.coopVehicles || {} });
  });
  document.getElementById("coopMappingAllToggle")?.addEventListener("click", () => {
    void runCoopMappingAction("all", "mapping", state.mappingRunning ? "stop" : "start");
  });
  document.getElementById("coopExploreAllToggle")?.addEventListener("click", () => {
    void runCoopMappingAction("all", "exploration", state.explorationRunning ? "stop" : "start");
  });
  document.querySelectorAll("[data-coop-map-robot][data-coop-map-target]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const robot = btn.getAttribute("data-coop-map-robot");
      const target = btn.getAttribute("data-coop-map-target");
      const running = btn.classList.contains("is-running");
      void runCoopMappingAction(robot, target, running ? "stop" : "start");
    });
  });
  document.getElementById("coopFrontierMarkersLayer")?.addEventListener("change", (event) => {
    state.showCoopFrontierMarkers = event.target.checked;
    updateCoopFrontierMarkers();
  });
  document.getElementById("vehicleSelect")?.addEventListener("change", (event) => {
    void selectVehicle(event.target.value);
  });
  document.getElementById("tab3dMap").addEventListener("click", () => setTab("3d"));
  document.getElementById("tabMapping").addEventListener("click", () => setTab("mapping"));
  document.getElementById("tabSystem").addEventListener("click", () => setTab("system"));
  attachTopicLoggingEvents();
  const tfRefresh = document.getElementById("tfTreeRefresh");
  if (tfRefresh) tfRefresh.addEventListener("click", () => pollTf());
  const tfZoomIn = document.getElementById("tfTreeZoomIn");
  if (tfZoomIn) {
    tfZoomIn.addEventListener("click", () => {
      const view = ensureTfGraphView();
      if (view) view.zoomBy(1.25);
    });
  }
  const tfZoomOut = document.getElementById("tfTreeZoomOut");
  if (tfZoomOut) {
    tfZoomOut.addEventListener("click", () => {
      const view = ensureTfGraphView();
      if (view) view.zoomBy(0.8);
    });
  }
  const tfFit = document.getElementById("tfTreeFit");
  if (tfFit) {
    tfFit.addEventListener("click", () => {
      const view = ensureTfGraphView();
      if (view) view.fit();
    });
  }
  const savedLogTargetSelect = document.getElementById("savedLogTarget");
  if (savedLogTargetSelect) {
    savedLogTargetSelect.addEventListener("change", () => {
      const output = document.getElementById("savedLogTail");
      if (output) output.textContent = "";
      updateSavedLogActions();
      refreshSavedLogSessions();
    });
  }
  const savedLogRefreshButton = document.getElementById("savedLogRefresh");
  if (savedLogRefreshButton) {
    savedLogRefreshButton.addEventListener("click", () => refreshSavedLogSessions());
  }
  const savedLogViewButton = document.getElementById("savedLogView");
  if (savedLogViewButton) {
    savedLogViewButton.addEventListener("click", () => viewSavedLogTail());
  }
  // Lightweight accordion for secondary sidebar groups (logs, layers, sources).
  document.querySelectorAll(".collapsible .collapse-toggle").forEach((button) => {
    button.addEventListener("click", () => {
      const section = button.closest(".collapsible");
      if (!section) return;
      const body = section.querySelector(".collapse-body");
      const collapsed = section.hasAttribute("data-collapsed");
      if (collapsed) {
        section.removeAttribute("data-collapsed");
        if (body) body.hidden = false;
        button.setAttribute("aria-expanded", "true");
        button.textContent = "Hide";
      } else {
        section.setAttribute("data-collapsed", "true");
        if (body) body.hidden = true;
        button.setAttribute("aria-expanded", "false");
        button.textContent = "Show";
      }
    });
  });
  document.querySelectorAll(".mode").forEach((button) => button.addEventListener("click", () => setMode(button.dataset.mode)));
  document.querySelectorAll("input[data-layer]").forEach((input) => {
    input.addEventListener("change", () => {
      layerPreferencesDirty = true;
      LAYERS[input.dataset.layer].enabled = input.checked;
      if (LAYERS[input.dataset.layer].object) LAYERS[input.dataset.layer].object.visible = input.checked;
      if (input.dataset.layer === "grid_terrain") {
        applySingleOfflineGridVisibility();
      }
      ensureMapRenderLoop();
      syncCloudStream();
      void refreshController.tick();
      void persistLayerPreferences();
    });
  });
  document.getElementById("pathLayer").addEventListener("change", (event) => {
    state.showPaths = event.target.checked;
    updatePaths();
    dualView.paint(state);
    // Resuming a hidden path applies only the latest pending revision.
    void refreshController.tick();
  });
  document.getElementById("trajectoryLayer").addEventListener("change", (event) => {
    state.showTrajectory = event.target.checked;
    updatePaths();
    dualView.paint(state);
    // Match layer toggles: stop requesting the topic while hidden and apply
    // only the latest pending revision when it is shown again.
    syncCloudStream();
    void refreshController.tick();
  });
  document.getElementById("vehicleLayer").addEventListener("change", (event) => {
    state.showVehicle = event.target.checked;
    updateVehicleMarker();
    dualView.paint(state);
  });
  document.getElementById("perceptionWindowLayer").addEventListener("change", (event) => {
    state.showPerceptionWindow = event.target.checked;
    updatePerceptionWindow();
  });
  document.getElementById("simSceneLayer")?.addEventListener("change", (event) => {
    showSingleSimScene = event.target.checked;
    applySingleSimSceneVisibility();
    ensureMapRenderLoop();
  });
  document.querySelectorAll("input[data-mapping-layer]").forEach((input) => {
    input.addEventListener("change", () => {
      MAPPING_LAYERS[input.dataset.mappingLayer].enabled = input.checked;
      if (MAPPING_LAYERS[input.dataset.mappingLayer].object) {
        MAPPING_LAYERS[input.dataset.mappingLayer].object.visible = input.checked;
      }
      ensureMapRenderLoop();
      syncCloudStream();
      void refreshController.tick();
    });
  });
  document.getElementById("mappingPathLayer").addEventListener("change", (event) => {
    state.showMappingPath = event.target.checked;
    updateMappingPath();
    void refreshController.tick();
  });
  document.getElementById("explorationPathsLayer").addEventListener("change", (event) => {
    state.showExplorationPaths = event.target.checked;
    updateMappingExplorationPaths();
    syncCloudStream();
    void refreshController.tick();
  });
  const explorationTrajectoryBox = document.getElementById("explorationTrajectoryLayer");
  if (explorationTrajectoryBox) {
    explorationTrajectoryBox.addEventListener("change", (event) => {
      state.showExplorationTrajectory = event.target.checked;
      updateMappingExplorationPaths();
      syncCloudStream();
      void refreshController.tick();
    });
  }
  document.getElementById("explorationWaypointLayer").addEventListener("change", (event) => {
    state.showExplorationWaypoint = event.target.checked;
    updateExplorationWaypoint();
  });
  document.getElementById("mappingVehicleLayer").addEventListener("change", (event) => {
    state.showMappingVehicle = event.target.checked;
    updateMappingVehicleMarker();
  });

  // Persist all overlay / mapping / dual-mirrored layer checkboxes across reloads.
  {
    const UI_LAYER_STORAGE_KEY = "web_control.ui.layers.v1";
    const loadUiLayerPrefs = () => {
      try {
        const raw = window.localStorage.getItem(UI_LAYER_STORAGE_KEY);
        const parsed = raw ? JSON.parse(raw) : {};
        return parsed && typeof parsed === "object" ? parsed : {};
      } catch {
        return {};
      }
    };
    const saveUiLayerPref = (key, value) => {
      try {
        const current = loadUiLayerPrefs();
        current[key] = Boolean(value);
        window.localStorage.setItem(UI_LAYER_STORAGE_KEY, JSON.stringify(current));
      } catch {
        // Ignore storage quota errors cleanly.
      }
    };
    const savedUiLayers = loadUiLayerPrefs();
    const dualMirrors = {
      pathLayer: "dualPathLayer",
      trajectoryLayer: "dualTrajectoryLayer",
      vehicleLayer: "dualVehicleLayer",
    };
    const rememberedLayerIds = [
      "pathLayer",
      "trajectoryLayer",
      "vehicleLayer",
      "perceptionWindowLayer",
      "simSceneLayer",
      "mappingPathLayer",
      "coopFrontierMarkersLayer",
      "explorationPathsLayer",
      "explorationWaypointLayer",
      "mappingVehicleLayer",
    ];
    for (const id of rememberedLayerIds) {
      const box = document.getElementById(id);
      if (!box) continue;
      box.addEventListener("change", () => {
        saveUiLayerPref(id, box.checked);
        const mirrorId = dualMirrors[id];
        if (mirrorId) {
          const mirrorBox = document.getElementById(mirrorId);
          if (mirrorBox && mirrorBox.checked !== box.checked) {
            mirrorBox.checked = box.checked;
          }
        }
      });
      if (typeof savedUiLayers[id] === "boolean" && box.checked !== savedUiLayers[id]) {
        box.checked = savedUiLayers[id];
        box.dispatchEvent(new Event("change"));
      }
    }
    document.querySelectorAll("input[data-mapping-layer]").forEach((box) => {
      const key = "mapping:" + box.dataset.mappingLayer;
      box.addEventListener("change", () => saveUiLayerPref(key, box.checked));
      if (typeof savedUiLayers[key] === "boolean" && box.checked !== savedUiLayers[key]) {
        box.checked = savedUiLayers[key];
        box.dispatchEvent(new Event("change"));
      }
    });
  }
  document.getElementById("navigationPrimary").addEventListener("click", () => {
    const control = state.navigationControl;
    if (control && control.state === "paused") {
      postNavigationCommand("/api/navigation/resume", "Resume failed");
    } else {
      postNavigationCommand("/api/navigation/pause", "Pause failed");
    }
  });
  document.getElementById("navigationClear").addEventListener("click", () => postNavigationCommand("/api/navigation/clear", "Clear failed"));
  updatePublishPoseButton();
  document.getElementById("publishPose").addEventListener("click", publishPose);
  document.querySelectorAll("[data-managed-target]").forEach((button) =>
    button.addEventListener("click", () => toggleManagedTarget(button.dataset.managedTarget))
  );
  document.getElementById("mapSelect").addEventListener("change", (event) => selectMap(event.target.value));
  document.getElementById("mapMode")?.addEventListener("change", (event) => selectMapMode(event.target.value));
  document.getElementById("navigationPlanner")?.addEventListener("change", (event) => selectNavigationPlanner(event.target.value));
  document.getElementById("autoRelocalizationToggle")?.addEventListener("click", () => toggleAutoRelocalization());
  document.getElementById("refreshMaps").addEventListener("click", () => refreshMaps(true));
  document.getElementById("sidebarToggle").addEventListener("click", toggleSidebar);
  attachGlassStrengthControl();
  attachSegmentedControls();
  observeMapStageResize();
  attachLayoutTransitionListener();
  document.getElementById("openSaveMap").addEventListener("click", openSaveMapDialog);
  const saveMapDialog = document.getElementById("saveMapDialog");
  saveMapDialog.addEventListener("close", () => {
    // Abandon any directory or initialization request still in flight.
    invalidateSaveMapDialog();
  });
  document.getElementById("cancelSaveMap").addEventListener("click", () => saveMapDialog.close());
  document.getElementById("browseSaveMapDirectory").addEventListener("click", () => {
    const directory = document.getElementById("saveMapDirectory");
    loadSaveMapDirectory(directory.value.trim());
  });
  document.getElementById("saveMapBrowserUp").addEventListener("click", () => {
    loadSaveMapDirectory(state.saveMapBrowserParent || "");
  });
  document.getElementById("saveMapBrowserUse").addEventListener("click", useSaveMapDirectory);
  for (const id of ["saveMapDirectory", "saveMapName"]) {
    document.getElementById(id).addEventListener("input", (event) => {
      event.target.setCustomValidity("");
      updateSaveMapOutput();
    });
  }
  document.getElementById("saveMapForm").addEventListener("submit", submitSaveMap);

  document.getElementById("openRecordBag").addEventListener("click", openRecordBagDialog);
  document.getElementById("stopRecording").addEventListener("click", stopRecording);
  document.getElementById("refreshRecordingTopics").addEventListener("click", refreshRecordingTopics);
  document.getElementById("browseRecordingDirectory").addEventListener("click", () => loadRecordingDirectory(document.getElementById("recordingDirectory").value.trim()));
  document.getElementById("recordingBrowserUp").addEventListener("click", () => loadRecordingDirectory(state.recordingBrowserParent || ""));
  document.getElementById("recordingBrowserUse").addEventListener("click", () => {
    document.getElementById("recordingDirectory").value = state.recordingBrowserPath || "";
    document.getElementById("recordingBrowser").hidden = true;
  });
  document.getElementById("cancelRecordBag").addEventListener("click", () => document.getElementById("recordBagDialog").close());
  document.getElementById("recordBagForm").addEventListener("submit", submitRecording);

  // Driving pointers are routed at the window by pointerId so one stick's
  // terminal event can never cancel the other.  Move/resize gestures are shared
  // but read their role from the captured gesture.
  attachStickPointerRouting();
  for (const role of STICK_ROLES) {
    const moveHandle = document.getElementById(
      role === "throttle" ? "throttleMoveHandle" : "steeringMoveHandle",
    );
    if (moveHandle) {
      moveHandle.addEventListener("pointerdown", (event) => beginJoystickMove(role, event));
      moveHandle.addEventListener("pointermove", moveJoystickGesture);
      moveHandle.addEventListener("pointerup", finishJoystickGesture);
      moveHandle.addEventListener("pointercancel", finishJoystickGesture);
      moveHandle.addEventListener("lostpointercapture", finishJoystickGesture);
    }
    const resizeHandle = document.getElementById(
      role === "throttle" ? "throttleResizeHandle" : "steeringResizeHandle",
    );
    if (resizeHandle) {
      resizeHandle.addEventListener("pointerdown", (event) => beginJoystickResize(role, event));
      resizeHandle.addEventListener("pointermove", resizeJoystickGesture);
      resizeHandle.addEventListener("pointerup", finishJoystickGesture);
      resizeHandle.addEventListener("pointercancel", finishJoystickGesture);
      resizeHandle.addEventListener("lostpointercapture", finishJoystickGesture);
    }
  }
  window.addEventListener("blur", handleJoystickBlur);
  window.addEventListener("pagehide", handlePageHide);
  document.addEventListener("visibilitychange", handleVisibilityChange);
  attachTeleopKeyboard();

  const joystickSettings = document.getElementById("joystickSettings");
  const joystickToggle = document.getElementById("mappingJoystickToggle");
  if (joystickToggle) joystickToggle.addEventListener("click", toggleMappingJoystick);
  const dockJoystickBtn = document.getElementById("dockJoystickBtn");
  if (dockJoystickBtn) dockJoystickBtn.addEventListener("click", toggleMappingJoystick);
  if (joystickSettings) joystickSettings.addEventListener("click", enterJoystickLayout);
  const joystickDone = document.getElementById("joystickDone");
  if (joystickDone) joystickDone.addEventListener("click", exitJoystickLayout);

  mapCanvas3d.addEventListener("contextmenu", (event) => event.preventDefault());
  mapCanvas3d.addEventListener("webglcontextrestored", ensureMapRenderLoop);
  mapCanvas3d.addEventListener("wheel", (event) => {
    event.preventDefault();
    state.camera.distance = Math.max(5, Math.min(280, state.camera.distance * (event.deltaY < 0 ? 0.88 : 1.13)));
    ensureMapRenderLoop();
  }, { passive: false });
  mapCanvas3d.addEventListener("pointerdown", (event) => {
    event.preventDefault();
    mapCanvas3d.setPointerCapture(event.pointerId);
    const point = canvasPoint(event);
    if (event.pointerType === "touch") {
      state.pointer.touches.set(event.pointerId, point);
      state.pointer.touchStart = touchGesture();
      if (state.pointer.touchStart) {
        state.pointer.touchStart.cameraDistance = state.camera.distance;
        state.pointer.selecting = false;
        return;
      }
    }
    state.pointer = {
      active: true,
      button: event.button,
      start: point,
      previous: point,
      selecting: false,
      touches: state.pointer.touches,
      touchStart: state.pointer.touchStart,
    };
    if (event.pointerType === "touch") {
      state.pointer.touches.set(event.pointerId, point);
    }
    if (state.mode !== "view" && event.button === 0) {
      const hit = selectionIntersection(event);
      if (hit) {
        setSelectionFromPoint(hit, 0);
        state.pointer.selecting = true;
      }
    }
  });
  mapCanvas3d.addEventListener("pointermove", (event) => {
    if (event.pointerType === "touch" && state.pointer.touches.size >= 2) {
      event.preventDefault();
      handleTouchPanZoom(event);
      return;
    }
    if (!state.pointer.active || !state.pointer.previous) return;
    event.preventDefault();
    if (event.pointerType === "touch") {
      state.pointer.touches.set(event.pointerId, canvasPoint(event));
    }
    const point = canvasPoint(event);
    const dx = point.x - state.pointer.previous.x;
    const dy = point.y - state.pointer.previous.y;
    if (state.pointer.selecting && state.selection) {
      const hit = groundIntersection(event, state.selection.z);
      if (hit) {
        const pose = threeToRos(hit);
        state.selection.yaw = Math.atan2(pose.y - state.selection.y, pose.x - state.selection.x);
        updateSelectionDisplay();
        updateTargetMarkers();
      }
    } else if (state.pointer.button === 2 || state.pointer.button === 1) {
      panCameraByScreenDelta(dx, dy);
    } else {
      rotateCameraByScreenDelta(dx, dy);
    }
    state.pointer.previous = point;
  });
  const endPointer = (event) => {
    state.pointer.touches.delete(event.pointerId);
    state.pointer.touchStart = touchGesture();
    if (state.pointer.touchStart) {
      state.pointer.touchStart.cameraDistance = state.camera.distance;
      return;
    }
    if (event.type === "pointerup" && state.pointer.selecting && state.selection) {
      if (state.mode === "goal" && state.vehicle?.active === "dual" && dualView.focus === "mission") {
        dualView.push(state.selection);
        state.selection = null;
        updateTargetMarkers();
        updateSelectionDisplay();
      } else if (state.view === "3d" && document.getElementById("dockAutoPublish")?.checked) {
        void publishPose().then(() => {
          if (state.mode === "initial") {
            state.selection = null;
            updateSelectionDisplay();
            updateTargetMarkers();
          }
        });
      }
    } else if ((event.type === "pointercancel" || event.type === "pointerleave") &&
      state.pointer.selecting)
    {
      state.selection = null;
      updateTargetMarkers();
      updateSelectionDisplay();
    }
    state.pointer.active = false;
    state.pointer.selecting = false;
    state.pointer.previous = null;
  };
  mapCanvas3d.addEventListener("pointerup", endPointer);
  mapCanvas3d.addEventListener("pointercancel", endPointer);
  mapCanvas3d.addEventListener("pointerleave", endPointer);
}

function initSimResetButton() {
  const btn = document.getElementById("simResetBtn");
  if (!btn) return;
  const defaultLabel = "↺ 重置仿真";
  const defaultTitle = "调用 /sim/reset_world 重置仿真世界";
  let resetLabelTimer = null;
  let busy = false;
  btn.addEventListener("click", async () => {
    if (busy) return;
    if (!window.confirm("确定要重置仿真世界（/sim/reset_world）吗？")) return;
    busy = true;
    if (resetLabelTimer) {
      clearTimeout(resetLabelTimer);
      resetLabelTimer = null;
    }
    btn.disabled = true;
    btn.textContent = "重置中…";
    try {
      const data = await postJson("/api/sim/reset", {});
      const msg = data.message || "仿真端已重置";
      btn.textContent = "✓ 已重置";
      btn.title = msg;
      if (hud) hud.textContent = msg;
      await Promise.all([pollState(), pollMappingState()]);
      resetLabelTimer = setTimeout(() => {
        btn.textContent = defaultLabel;
        btn.title = defaultTitle;
      }, 1800);
    } catch (error) {
      const msg = error?.message || "重置仿真失败";
      btn.textContent = "✕ 失败";
      btn.title = msg;
      if (hud) hud.textContent = `重置仿真失败: ${msg}`;
      resetLabelTimer = setTimeout(() => {
        btn.textContent = defaultLabel;
        btn.title = defaultTitle;
      }, 2500);
    } finally {
      busy = false;
      btn.disabled = false;
    }
  });
}

function start() {
  initThemeToggle();
  initSimResetButton();
  attachEvents();
  document.addEventListener("visibilitychange", syncCloudStream);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) pauseMapRenderLoop();
    else ensureMapRenderLoop();
  });
  resizeAll();
  setTab("3d");
  pollState();
  pollLogs();
  pollDiagnostics();
  heartbeatViewer();
  void refreshController.tick();
  pollMappingState();
  refreshMaps();
  refreshJoystickPreferences();
  refreshLayerPreferences();
  setSidebarCollapsed(false);
  setInterval(pollState, 1000);
  setInterval(pollDualVehiclePoses, 200);
  setInterval(pollMappingState, 600);
  setInterval(pollLogs, 1000);
  setInterval(pollDiagnostics, 1000);
  setInterval(heartbeatViewer, 3000);
  setInterval(() => refreshController.tick(), REFRESH_RATES_MS.schedulerTick);
  setInterval(pollSystem, 1000);
  setInterval(pollTf, 3000);
  setInterval(refreshPerformanceIndicators, 500);
  render();
}

start();
