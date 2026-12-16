import * as THREE from "./vendor/three.module.js";
import { buildMujocoScene } from "./mujoco-scene.js";

const names = { diff_drive: "差速车", ackermann: "阿克曼车" };
const colors = { diff_drive: 0x76beca, ackermann: 0xe7ac68 };
const priorMapColor = 0x9ea9ad;
const priorGroundColor = 0x728884;
const CLOUD_HEIGHT_STOPS = [
  [0.00, 0.15, 0.39, 0.92], // deep blue (floor)
  [0.16, 0.02, 0.71, 0.83], // bright cyan (low ramp)
  [0.34, 0.13, 0.77, 0.37], // emerald green (deck / mid-low)
  [0.56, 0.98, 0.80, 0.08], // vivid yellow (mid wall)
  [0.78, 0.98, 0.45, 0.09], // orange (upper wall)
  [1.00, 0.94, 0.27, 0.27], // coral red (wall top)
];

function buildHeightColoredCloud(pts, toThree, pointSize = 2.4, opacity = 0.92) {
  const n = pts.length;
  const positions = new Float32Array(n * 3);
  const colorsBuf = new Float32Array(n * 3);
  const zs = [];
  zs.length = 0;
  for (let i = 0; i < n; i += 1) {
    const p = pts[i];
    const v = toThree(p[0], p[1], p[2]);
    positions[i * 3] = v.x;
    positions[i * 3 + 1] = v.y;
    positions[i * 3 + 2] = v.z;
    if (Number.isFinite(p[2])) zs.push(p[2]);
  }
  zs.sort((a, b) => a - b);
  const zMin = zs.length ? zs[Math.floor(zs.length * 0.02)] : -0.2;
  const zMaxRaw = zs.length ? zs[Math.floor(zs.length * 0.98)] : 2.8;
  const zMax = zMaxRaw > zMin + 0.15 ? zMaxRaw : zMin + 1.0;
  const invSpan = 1 / (zMax - zMin);

  for (let i = 0; i < n; i += 1) {
    const z = Number.isFinite(pts[i][2]) ? pts[i][2] : zMin;
    const t = Math.max(0, Math.min(1, (z - zMin) * invSpan));
    let s = 0;
    while (s < CLOUD_HEIGHT_STOPS.length - 2 && t > CLOUD_HEIGHT_STOPS[s + 1][0]) s += 1;
    const lo = CLOUD_HEIGHT_STOPS[s];
    const hi = CLOUD_HEIGHT_STOPS[s + 1];
    const f = (t - lo[0]) / Math.max(1e-6, hi[0] - lo[0]);
    colorsBuf[i * 3] = lo[1] + (hi[1] - lo[1]) * f;
    colorsBuf[i * 3 + 1] = lo[2] + (hi[2] - lo[2]) * f;
    colorsBuf[i * 3 + 2] = lo[3] + (hi[3] - lo[3]) * f;
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setAttribute("color", new THREE.BufferAttribute(colorsBuf, 3));
  const mat = new THREE.PointsMaterial({
    color: 0xffffff,
    size: pointSize,
    sizeAttenuation: false,
    transparent: true,
    opacity,
    vertexColors: true,
  });
  const cloud = new THREE.Points(geo, mat);
  cloud.userData.zRange = [zMin, zMax];
  return cloud;
}
const taskStates = ["待分配", "执行中", "已完成", "待接管", "失败", "已取消"];
const taskColors = [0xef4444, 0xf97316, 0x22c55e, 0xef4444, 0xef4444, 0xef4444];
const taskTone = ["pending", "active", "done", "reassigned", "failed", "canceled"];
const missionStates = ["待开始", "执行中", "已暂停", "已完成", "已取消", "未完成"];
const missionTone = ["idle", "running", "paused", "done", "canceled", "failed"];
const roles = ["空闲", "执行中", "助导", "被助导", "已锁定"];
const health = ["正常", "降级", "雷达故障", "相机故障", "失联"];
const targets = {
  localization: "定位", navigation: "导航", mapping: "建图", exploration: "探索",
  chassis: "底盘", imu: "IMU", lidar: "雷达",
};
const CORE_TARGETS = ["localization", "navigation"];
const HW_TARGETS = ["chassis", "imu", "lidar"];
const TEMPLATE_STORAGE_KEY = "web_control.dual.route_templates.v1";
const DUAL_LAYER_STORAGE_KEY = "web_control.dual.layers.v1";
const PLANNER_REASON_LABELS = {
  waiting_static_map: "等待静态地图构建",
  waiting_cost_scene: "等待代价场景",
  waiting_terrain: "等待地形数据",
  waiting_distance_field: "等待距离场",
  source_unverified: "等待地图来源校验",
  source_mismatch: "地图来源不一致",
  frame_mismatch: "地图坐标系不一致",
  start_projection_failed: "起点无法投影到地面",
  goal_projection_failed: "目标点无法投影到地面",
  start_goal_projection_failed: "起点和目标点无法投影到地面",
  failed_projection: "起终点无法投影到地面",
  invalid_start: "起点无效",
  invalid_goal: "目标点无效",
  failed_raw_route: "找不到可行路线",
  no_route: "找不到可行路线",
  budget_exhausted: "搜索超出耗时上限",
  latest_validation_invalid: "候选路径校验失败",
  scene_latest_rejected: "候选路径校验失败",
  "vehicle-capability-unconfigured": "车辆参数不完整",
  not_ready: "规划器未就绪",
  internal_error: "规划器内部错误",
};

function shortPlannerReason(code, detail) {
  if (/build_failed|continuous ground surface|violated its bounds/i.test(detail || "")) {
    return "静态地形图构建失败";
  }
  if (/invalid_options/i.test(detail || "")) {
    return "规划参数配置无效";
  }
  if (/\b(tf|transform)\b|extrapolation/i.test(detail || "")) {
    return "坐标变换不可用";
  }
  if (Object.hasOwn(PLANNER_REASON_LABELS, code)) {
    return PLANNER_REASON_LABELS[code];
  }
  return detail || code || "未就绪";
}

function describeVehicleStartup(v, stoppingSet = null) {
  const agentOnline = Boolean(v?.agent_online);
  const locRunning = Boolean(v?.processes?.localization?.running);
  const navRunning = Boolean(v?.processes?.navigation?.running);
  const stoppingLoc = Boolean(stoppingSet?.has("localization"));
  const stoppingNav = Boolean(stoppingSet?.has("navigation"));
  const isStopping = stoppingLoc || stoppingNav;
  const locDiag = v?.localization_diag || null;
  const pr = v?.planner_readiness || {};
  const backend = (pr.planner || v?.processes?.navigation?.planner) === "original" ? "原全局" : "Grid";

  const agent = agentOnline
    ? { label: "代理在线", tone: "good" }
    : { label: "代理离线", tone: "bad" };

  let loc;
  if (stoppingLoc) {
    loc = { label: "定位停止中", tone: "warn" };
  } else if (v?.online || locDiag?.ok) {
    loc = { label: "定位正常", tone: "good" };
  } else if (locDiag?.message) {
    const msg = locDiag.message;
    if (/Set an initial pose/i.test(msg)) loc = { label: "待设初值", tone: "warn" };
    else if (/Registering the manual initial pose/i.test(msg)) loc = { label: "配准初值…", tone: "warn" };
    else if (/Auto-relocalizing/i.test(msg)) loc = { label: "自动重定位…", tone: "warn" };
    else if (/Waiting for synchronized lidar/i.test(msg)) loc = { label: "待雷达数据", tone: "warn" };
    else if (/Waiting for base-to-lidar TF/i.test(msg)) loc = { label: "待雷达TF", tone: "warn" };
    else if (/registration failed/i.test(msg)) loc = { label: "配准失败", tone: "bad" };
    else loc = { label: "定位等待中", tone: "warn" };
  } else if (locRunning) {
    loc = { label: "定位启动中", tone: "warn" };
  } else {
    loc = { label: "定位未启", tone: "idle" };
  }

  let nav;
  if (stoppingNav) {
    nav = { label: "导航停止中", tone: "warn" };
  } else if (pr.status === "ready") {
    nav = { label: `${backend}就绪`, tone: "good" };
  } else if (pr.status === "not_ready") {
    const code = pr.code || "";
    const detail = pr.detail || "";
    if (/build_failed|invalid_options|rejected|violated|error/i.test(detail) ||
        code === "source_mismatch" || code === "frame_mismatch" ||
        code === "internal_error" || code === "vehicle-capability-unconfigured") {
      nav = { label: `${backend}异常`, tone: "bad" };
    } else if (code === "waiting_static_map") {
      nav = { label: `${backend}建图中`, tone: "warn" };
    } else if (code === "waiting_terrain" || code === "waiting_distance_field" || code === "waiting_cost_scene") {
      nav = { label: `${backend}初始化`, tone: "warn" };
    } else {
      nav = { label: `${backend}未就绪`, tone: "warn" };
    }
  } else if (pr.status === "timeout") {
    nav = { label: `${backend}超时`, tone: "bad" };
  } else if (pr.status === "waiting_for_planner" || navRunning) {
    nav = { label: `${backend}启动中`, tone: "warn" };
  } else {
    nav = { label: "导航未启", tone: "idle" };
  }

  const ready = !isStopping && loc.tone === "good" && nav.tone === "good";
  let overallLabel;
  let overallTone;
  if (isStopping) {
    overallLabel = "停止中";
    overallTone = "warn";
  } else if (ready) {
    overallLabel = "可导航";
    overallTone = "good";
  } else if (!agentOnline && loc.tone === "idle" && nav.tone === "idle") {
    overallLabel = "离线";
    overallTone = "bad";
  } else if (loc.tone === "bad" || nav.tone === "bad") {
    overallLabel = "启动异常";
    overallTone = "bad";
  } else if (loc.tone === "idle" && nav.tone === "idle") {
    overallLabel = "未启动";
    overallTone = "idle";
  } else if (loc.tone === "good" && nav.tone === "idle") {
    overallLabel = "仅定位";
    overallTone = "idle";
  } else if (loc.tone === "idle" && nav.tone === "good") {
    overallLabel = "缺定位";
    overallTone = "warn";
  } else {
    overallLabel = "启动中";
    overallTone = "warn";
  }

  let note = "";
  let noteTone = "warn";
  if (!isStopping && pr.status === "not_ready" && (pr.code || pr.detail)) {
    note = `${backend}：${shortPlannerReason(pr.code, pr.detail)}`;
    noteTone = nav.tone === "bad" ? "bad" : "warn";
  } else if (!isStopping && pr.status === "timeout") {
    const sec = Number.isFinite(pr.age_sec) ? `${pr.age_sec.toFixed(0)}s` : "";
    note = `${backend} 状态超时${sec ? `（${sec}）` : ""}`;
    noteTone = "bad";
  } else if (!isStopping && v?.planner_result?.status === "failure") {
    note = `上次规划失败：${shortPlannerReason(v.planner_result.code, v.planner_result.detail)}`;
    noteTone = "bad";
  }

  return { agent, loc, nav, ready, isStopping, overallLabel, overallTone, note, noteTone };
}

function text(tag, value, className = "") {
  const element = document.createElement(tag);
  if (className) element.className = className;
  element.textContent = value;
  return element;
}

function button(caption, action, className = "") {
  const control = text("button", caption, className);
  control.type = "button";
  if (action) control.addEventListener("click", action);
  return control;
}

function hexColor(value) {
  return "#" + value.toString(16).padStart(6, "0");
}

function labelSprite(value, color, subtle = false) {
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 68;
  const ctx = canvas.getContext("2d");
  const accent = hexColor(color);
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  const x = 14;
  const y = 10;
  const w = 228;
  const h = 48;
  const r = 24;
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
  ctx.fillStyle = subtle ? "rgba(15, 23, 42, 0.72)" : "rgba(11, 23, 41, 0.90)";
  ctx.fill();
  ctx.lineWidth = subtle ? 2 : 3;
  ctx.strokeStyle = accent;
  ctx.stroke();
  ctx.fillStyle = subtle ? "#e2e8f0" : accent;
  ctx.font = "bold 28px Inter, system-ui, sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(value, 128, 35);
  const texture = new THREE.CanvasTexture(canvas);
  const sprite = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: texture, depthTest: false, transparent: true, opacity: subtle ? 0.85 : 1 }),
  );
  sprite.scale.set(1.75, 0.46, 1);
  return sprite;
}

function disposeObjectTree(object) {
  if (!object) return;
  object.traverse((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      const materials = Array.isArray(child.material) ? child.material : [child.material];
      for (const mat of materials) {
        if (mat.map) mat.map.dispose();
        mat.dispose();
      }
    }
  });
}

function makeTaskPin(item, toThree, color, draft = false) {
  const group = new THREE.Group();
  const p = item.target_pose || item;
  const anchor = toThree(p.x, p.y, p.z || 0);
  const opacity = draft ? 0.65 : 0.95;

  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.24, 0.34, 28),
    new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide, transparent: true, opacity }),
  );
  ring.rotation.x = -Math.PI / 2;
  ring.position.set(anchor.x, anchor.y + 0.03, anchor.z);

  const stem = new THREE.Mesh(
    new THREE.CylinderGeometry(0.025, 0.025, 0.42, 10),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity }),
  );
  stem.position.set(anchor.x, anchor.y + 0.24, anchor.z);

  const yaw = Number.isFinite(p.yaw) ? p.yaw : 0;
  const cone = new THREE.Mesh(
    new THREE.ConeGeometry(0.09, 0.26, 12),
    new THREE.MeshBasicMaterial({ color, transparent: true, opacity }),
  );
  cone.rotation.z = -Math.PI / 2;
  const dir = new THREE.Vector3(Math.cos(yaw), 0, -Math.sin(yaw));
  cone.position.set(anchor.x + dir.x * 0.28, anchor.y + 0.06, anchor.z + dir.z * 0.28);
  cone.rotation.y = yaw;

  const badge = labelSprite((draft ? "草稿 M" : "M") + item.task_id, color, draft);
  badge.position.set(anchor.x, anchor.y + 0.68, anchor.z);

  group.add(ring, stem, cone, badge);
  return group;
}

const BUILTIN_ROUTE_TEMPLATES = [
  {
    name: "双车协同_6点测试",
    builtin: true,
    tasks: [
      { task_id: 1, x: 29.6728, y: 3.5675, z: -0.1209, yaw: 0.1594, preferred_robot: "auto" },
      { task_id: 2, x: 23.0427, y: 12.5602, z: -0.1640, yaw: 0.1929, preferred_robot: "auto" },
      { task_id: 3, x: 19.5893, y: 3.0769, z: -0.1542, yaw: 0.8890, preferred_robot: "auto" },
      { task_id: 4, x: 6.4848, y: -10.9212, z: -0.1670, yaw: 0.1824, preferred_robot: "auto" },
      { task_id: 5, x: 28.6905, y: -4.5594, z: -0.1058, yaw: 3.1398, preferred_robot: "auto" },
      { task_id: 6, x: 2.0249, y: 11.8435, z: -0.2340, yaw: 0.9414, preferred_robot: "auto" },
    ],
  },
];

function loadUserTemplates() {
  try {
    const raw = window.localStorage.getItem(TEMPLATE_STORAGE_KEY);
    const parsed = raw ? JSON.parse(raw) : [];
    return Array.isArray(parsed) ? parsed : [];
  } catch {
    return [];
  }
}

function loadTemplates() {
  const user = loadUserTemplates();
  const seen = new Set(user.map((t) => t.name));
  const merged = [...user];
  for (const tpl of BUILTIN_ROUTE_TEMPLATES) {
    if (!seen.has(tpl.name)) {
      merged.push({ ...tpl, tasks: tpl.tasks.map((pt) => ({ ...pt })) });
    }
  }
  return merged;
}

function saveTemplates(list) {
  try {
    window.localStorage.setItem(TEMPLATE_STORAGE_KEY, JSON.stringify(list));
  } catch {
    // Ignore storage quota errors cleanly.
  }
}

function loadDualLayerPrefs() {
  try {
    const raw = window.localStorage.getItem(DUAL_LAYER_STORAGE_KEY);
    const parsed = raw ? JSON.parse(raw) : {};
    return parsed && typeof parsed === "object" ? parsed : {};
  } catch {
    return {};
  }
}

function saveDualLayerPref(key, value) {
  try {
    const current = loadDualLayerPrefs();
    current[key] = Boolean(value);
    window.localStorage.setItem(DUAL_LAYER_STORAGE_KEY, JSON.stringify(current));
  } catch {
    // Ignore storage quota errors cleanly.
  }
}

export function createDualView({ post, get, getCloud, toThree, makeCloud, makeTerrain, marker, vehicleModel, render, stop, onCamera }) {
  const root = new THREE.Group();
  const robots = new THREE.Group();
  const tracks = new THREE.Group();
  const taskMarkers = new THREE.Group();
  const externalObstaclesGroup = new THREE.Group();
  root.add(robots, tracks, taskMarkers, externalObstaclesGroup);
  root.visible = false;

  const panel = document.getElementById("dualControls");
  const hudBar = document.getElementById("coopHudBar");
  const focus = document.getElementById("coopFocus");
  const feedback = document.getElementById("coopFeedback");
  const drafts = [];
  let nextId = 1;
  let latest = {};
  let livePoses = null;
  let liveExternalObstacles = null;
  let liveTrajectories = null;
  let liveProbes = null;
  let pointCloud = null;
  let groundCloud = null;
  let cachedMapPts = [];
  let cachedGroundPts = [];
  let gridTerrainMesh = null;
  let simScene = null;
  let showPriorMap = true;
  let colorPriorByHeight = true;
  let showGridTerrain = true;
  let showSimScene = true;
  let showExternalObstacles = true;
  let mapSource = "";
  let mapFailedFor = "";
  let mapPending = false;
  let gridTerrainKey = "";
  let gridTerrainFailedKey = "";
  let gridTerrainPending = false;
  let simSceneSource = "";
  let simSceneFailedFor = "";
  let simScenePending = false;
  let taskSignature = "";
  let missionTaskSignature = "";
  let activeLogRequest = null;
  let rawLogLines = [];

  const mapTracks = new Map();
  const externalObsMeshes = new Map();
  const vehicleCardEls = new Map();

  function mapBaseName(path) {
    if (!path) return "";
    const trimmed = String(path).replace(/\/+$/, "");
    const idx = trimmed.lastIndexOf("/");
    return idx >= 0 ? trimmed.slice(idx + 1) : trimmed;
  }

  const setFeedback = (message, tone = "") => {
    feedback.textContent = message || "";
    feedback.dataset.tone = tone;
  };

  const performed = async (action) => {
    try {
      const result = await action();
      setFeedback(result?.message || "操作已发送", "ok");
      return result;
    } catch (error) {
      setFeedback(error.message || "操作失败", "err");
      return null;
    }
  };

  function clearMapObjects() {
    if (pointCloud) {
      root.remove(pointCloud);
      disposeObjectTree(pointCloud);
      pointCloud = null;
    }
    if (groundCloud) {
      root.remove(groundCloud);
      disposeObjectTree(groundCloud);
      groundCloud = null;
    }
  }

  function clearSimScene() {
    if (simScene) {
      root.remove(simScene.group);
      simScene.dispose();
      simScene = null;
    }
  }

  function clearGridTerrain() {
    if (gridTerrainMesh) {
      root.remove(gridTerrainMesh);
      disposeObjectTree(gridTerrainMesh);
      gridTerrainMesh = null;
    }
  }

  function updateCloudLegend() {
    const legend = document.getElementById("dualCloudLegend");
    if (!legend) return;
    const visible = Boolean(root.visible && showPriorMap && colorPriorByHeight && pointCloud?.userData?.zRange);
    legend.hidden = !visible;
    if (visible) {
      const [zMin, zMax] = pointCloud.userData.zRange;
      const minEl = document.getElementById("dualCloudLegendMin");
      const maxEl = document.getElementById("dualCloudLegendMax");
      if (minEl) minEl.textContent = `${zMin.toFixed(1)} m`;
      if (maxEl) maxEl.textContent = `${zMax.toFixed(1)} m`;
    }
  }

  function applyMapVisibility() {
    if (pointCloud) pointCloud.visible = showPriorMap;
    if (groundCloud) groundCloud.visible = showPriorMap && !colorPriorByHeight;
    updateCloudLegend();
  }

  function rebuildMapObjects() {
    clearMapObjects();
    if (cachedMapPts.length > 0) {
      pointCloud = colorPriorByHeight
        ? buildHeightColoredCloud(cachedMapPts, toThree, 2.4, 0.92)
        : (makeCloud
          ? makeCloud(cachedMapPts, priorMapColor, { pointSize: 1.8, opacity: 0.48, flatColor: true })
          : new THREE.Points(
              new THREE.BufferGeometry().setFromPoints(cachedMapPts.map(([x, y, z]) => toThree(x, y, z))),
              new THREE.PointsMaterial({ color: priorMapColor, size: 1.8, sizeAttenuation: false, opacity: 0.48, transparent: true }),
            ));
      root.add(pointCloud);
    }
    if (cachedGroundPts.length > 0) {
      groundCloud = new THREE.Points(
        new THREE.BufferGeometry().setFromPoints(cachedGroundPts.map(([x, y, z]) => toThree(x, y, z))),
        new THREE.PointsMaterial({ color: priorGroundColor, size: 1.5, sizeAttenuation: false, opacity: 0.19, transparent: true }),
      );
      root.add(groundCloud);
    }
    applyMapVisibility();
  }

  function applyGridTerrainVisibility() {
    if (gridTerrainMesh) gridTerrainMesh.visible = showGridTerrain;
  }

  function applySimSceneVisibility() {
    if (simScene) simScene.group.visible = showSimScene;
  }

  function refreshGridTerrain() {
    if (typeof getCloud !== "function" || typeof makeTerrain !== "function") return;
    const requestedMap = latest.coop_map || "";
    const rev = Number(latest.grid_terrain_revision || 0);
    const key = `${requestedMap}|${rev}`;
    if (gridTerrainPending || gridTerrainKey === key || gridTerrainFailedKey === key) return;
    if (!requestedMap && rev === 0) {
      clearGridTerrain();
      gridTerrainKey = "";
      return;
    }
    gridTerrainPending = true;
    getCloud("/api/coop/grid_terrain").then((data) => {
      clearGridTerrain();
      if (data?.points && data.points.length >= 9) {
        gridTerrainMesh = makeTerrain(data.points, data.colors, 0x38bdf8);
        gridTerrainMesh.position.y = 0.015;
        gridTerrainMesh.userData.pickOffsetY = 0.015;
        gridTerrainMesh.visible = showGridTerrain;
        root.add(gridTerrainMesh);
      }
      gridTerrainKey = key;
      gridTerrainFailedKey = "";
      render();
    }).catch(() => {
      gridTerrainFailedKey = key;
    }).finally(() => {
      gridTerrainPending = false;
    });
  }

  function frameCloudObject(cloud) {
    if (!cloud || typeof onCamera !== "function") return;
    let box;
    if (cloud.geometry) {
      cloud.geometry.computeBoundingBox();
      box = cloud.geometry.boundingBox;
    } else {
      box = new THREE.Box3().setFromObject(cloud);
    }
    if (!box || box.isEmpty()) return;
    const center = new THREE.Vector3();
    const size = new THREE.Vector3();
    box.getCenter(center);
    box.getSize(size);
    const span = Math.max(12, Math.hypot(size.x, size.z) * 0.95);
    onCamera({ target: center, distance: Math.min(220, span) });
  }

  function refreshSimScene() {
    const requestedMap = latest.coop_map || "";
    if (simScenePending || simSceneSource === requestedMap || simSceneFailedFor === requestedMap) return;
    if (!requestedMap) {
      clearSimScene();
      simSceneSource = "";
      return;
    }
    simScenePending = true;
    get("/api/map/mujoco_scene").then((data) => {
      clearSimScene();
      if (data?.available && data.xml) {
        simScene = buildMujocoScene(data);
        if (simScene) {
          root.add(simScene.group);
          applySimSceneVisibility();
        }
      }
      simSceneSource = requestedMap;
      simSceneFailedFor = "";
      if (!pointCloud && !groundCloud && simScene) {
        frameCloudObject(simScene.group);
      }
      render();
    }).catch(() => {
      simSceneFailedFor = requestedMap;
    }).finally(() => { simScenePending = false; });
  }

  function refreshMap() {
    const requestedMap = latest.coop_map || "";
    if (mapPending || mapSource === requestedMap || mapFailedFor === requestedMap) return;
    if (!requestedMap) {
      clearMapObjects();
      mapSource = "";
      return;
    }
    mapPending = true;
    get("/api/coop/map").then((data) => {
      cachedMapPts = Array.isArray(data.points) ? data.points : [];
      cachedGroundPts = Array.isArray(data.ground_points) ? data.ground_points : [];
      rebuildMapObjects();
      mapSource = requestedMap;
      mapFailedFor = "";
      frameCloudObject(pointCloud || groundCloud);
      render();
    }).catch((error) => {
      mapFailedFor = requestedMap;
      setFeedback("地图加载失败: " + error.message, "err");
    }).finally(() => { mapPending = false; });
  }

  function line(key, points, color, opacity, visible) {
    const serialized = JSON.stringify(points);
    let entry = mapTracks.get(key);
    if (!entry || entry.serialized !== serialized) {
      if (entry) {
        tracks.remove(entry.line);
        disposeObjectTree(entry.line);
      }
      const object = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points.map((p) => toThree(p.x, p.y, p.z + 0.04))),
        new THREE.LineBasicMaterial({ color, opacity, transparent: opacity < 1 }),
      );
      tracks.add(object);
      entry = { line: object, serialized };
      mapTracks.set(key, entry);
    }
    entry.line.visible = visible && points.length >= 2;
  }

  function updateExternalObstacles(name, points) {
    const pts = Array.isArray(points) ? points : [];
    const sig = JSON.stringify(pts);
    let entry = externalObsMeshes.get(name);
    if (!entry || entry.serialized !== sig) {
      if (entry) {
        externalObstaclesGroup.remove(entry.mesh);
        disposeObjectTree(entry.mesh);
        externalObsMeshes.delete(name);
      }
      if (pts.length > 0) {
        const obsColor = name === "ackermann" ? 0xc084fc : 0xf43f5e;
        const mesh = new THREE.Points(
          new THREE.BufferGeometry().setFromPoints(pts.map(([x, y, z]) => toThree(x, y, z || 0))),
          new THREE.PointsMaterial({
            color: obsColor,
            size: 6,
            sizeAttenuation: false,
            transparent: true,
            opacity: 0.92,
          }),
        );
        externalObstaclesGroup.add(mesh);
        entry = { mesh, serialized: sig };
        externalObsMeshes.set(name, entry);
      } else {
        entry = null;
      }
    }
    if (entry?.mesh) {
      entry.mesh.visible = showExternalObstacles && pts.length > 0;
    }
  }

  function vehiclePose(name) {
    return livePoses === null ? latest.vehicles?.[name]?.pose : livePoses[name];
  }

  function externalObstaclePoints(name) {
    return liveExternalObstacles?.[name] ?? latest.vehicles?.[name]?.external_obstacles;
  }

  function vehicleTrajectory(name) {
    return liveTrajectories?.[name] ?? latest.vehicles?.[name]?.trajectory ?? [];
  }

  function vehicleProbe(name) {
    return liveProbes?.[name] ?? latest.vehicles?.[name]?.probe ?? [];
  }

  function paintVehicle(name, flags) {
    const pose = flags.showVehicle === false ? null : vehiclePose(name);
    marker(robots, name, () => vehicleModel(pose, colors[name], name), pose, 0);
  }

  function paint(flags = {}) {
    if (!root.visible) return;
    for (const [name, color] of Object.entries(colors)) {
      const data = latest.vehicles?.[name] || {};
      paintVehicle(name, flags);
      line(name + "/path", data.path || [], color, 1, flags.showPaths !== false);
      line(name + "/trajectory", vehicleTrajectory(name), color, 0.8, flags.showTrajectory !== false);
      line(name + "/probe", vehicleProbe(name), 0x22c55e, 0.72, flags.showTrajectory !== false);
      updateExternalObstacles(name, externalObstaclePoints(name));
    }
    const submitted = (latest.mission?.tasks || []).map((item) => ({ ...item, _draft: false }));
    const draftItems = drafts.map((item) => ({ ...item, status: 0, target_pose: item, _draft: true }));
    const combined = submitted.concat(draftItems);
    const signature = JSON.stringify(combined.map((item) =>
      [item.task_id, item.status, item.assigned_robot, item.target_pose, item._draft]));
    if (signature !== taskSignature) {
      for (const child of taskMarkers.children.slice()) {
        taskMarkers.remove(child);
        disposeObjectTree(child);
      }
      for (const item of combined) {
        const color = item._draft ? 0xef4444 : (taskColors[item.status] ?? 0xef4444);
        taskMarkers.add(makeTaskPin(item, toThree, color, item._draft));
      }
      taskSignature = signature;
    }
    render();
  }

  function formatPoseCompact(pose) {
    if (!pose) return "位姿 --";
    const yawDeg = Number.isFinite(pose.yaw) ? Math.round((pose.yaw * 180) / Math.PI) : 0;
    return `(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}) · ${yawDeg}°`;
  }

  function renderDraft() {
    const list = document.getElementById("coopDraft");
    const empty = document.getElementById("coopDraftEmpty");
    if (empty) empty.hidden = drafts.length > 0;
    list.replaceChildren();
    for (const target of drafts) {
      const row = document.createElement("li");
      row.className = "coop-draft-row";
      const tag = text("span", `草稿 M${target.task_id}`, "coop-item-id");
      const coords = text(
        "span",
        `(${target.x.toFixed(1)}, ${target.y.toFixed(1)}, ${(Number.isFinite(target.z) ? target.z : 0).toFixed(2)})`,
        "coop-item-coord",
      );
      const assignment = document.createElement("select");
      assignment.className = "coop-mini-select";
      assignment.setAttribute("aria-label", `M${target.task_id} 车辆偏好`);
      for (const [value, caption] of Object.entries({ auto: "自动", ...names })) {
        const option = text("option", caption);
        option.value = value;
        assignment.append(option);
      }
      assignment.value = target.preferred_robot;
      assignment.addEventListener("change", () => { target.preferred_robot = assignment.value; });
      const del = button("×", () => {
        const idx = drafts.indexOf(target);
        if (idx >= 0) drafts.splice(idx, 1);
        if (!drafts.length && !(latest.mission?.tasks?.length)) nextId = 1;
        renderDraft();
        updatePrimaryAction();
        paint();
      }, "coop-mini-btn is-bad");
      del.title = "移除航点";
      row.append(tag, coords, assignment, del);
      list.append(row);
    }
  }

  function renderTemplatePicker() {
    const select = document.getElementById("coopTemplateSelect");
    if (!select) return;
    const prev = select.value;
    const templates = loadTemplates();
    select.replaceChildren(text("option", templates.length ? `路线模板 (${templates.length})…` : "暂无模板…"));
    select.firstChild.value = "";
    for (const tpl of templates) {
      const opt = text("option", `${tpl.name} (${tpl.tasks.length}点)`);
      opt.value = tpl.name;
      select.append(opt);
    }
    if (templates.some((t) => t.name === prev)) select.value = prev;
  }

  async function submitDrafts(autoStart) {
    if (!drafts.length) throw new Error("请先在地图上添加航点");
    const tasks = drafts.slice();
    const result = await post("/api/coop/mission", { tasks, auto_start: autoStart, append: true });
    const submitted = new Set(tasks);
    drafts.splice(0, drafts.length, ...drafts.filter((task) => !submitted.has(task)));
    renderDraft();
    updatePrimaryAction();
    paint();
    return result;
  }

  const stoppingTargets = new Map();

  function markStopping(robot, targetList) {
    let set = stoppingTargets.get(robot);
    if (!set) {
      set = new Set();
      stoppingTargets.set(robot, set);
    }
    for (const t of targetList) set.add(t);
    if (latest && Object.keys(latest).length) updatePanel(latest);
  }

  function clearStopping(robot, targetList) {
    const set = stoppingTargets.get(robot);
    if (!set) return;
    for (const t of targetList) set.delete(t);
    if (!set.size) stoppingTargets.delete(robot);
    if (latest && Object.keys(latest).length) updatePanel(latest);
  }

  function applyLocalStopSnapshot(robot, target) {
    const v = latest?.vehicles?.[robot];
    if (!v) return;
    if (v.processes?.[target]) {
      v.processes[target].running = false;
      v.processes[target].pid = 0;
    }
    if (target === "navigation") {
      v.planner_readiness = { ready: false, status: "stopped", planner: "", code: "", detail: "", age_sec: null };
      v.planner_result = null;
    } else if (target === "localization") {
      v.online = false;
      v.localization_diag = null;
    }
  }

  async function process(robot, target, action) {
    const payload = { robot, target, action };
    if (action === "start" || action === "restart") {
      payload.planner = document.getElementById("coopPlannerSelect")?.value || "grid";
    }
    const result = await post("/api/coop/process", payload);
    if (action === "stop") {
      applyLocalStopSnapshot(robot, target);
    }
    return result;
  }

  async function both(action) {
    const order = action === "start" ? ["localization", "navigation"] : ["navigation", "localization"];
    const onlineRobots = Object.entries(names).filter(([robot]) =>
      Boolean(latest?.vehicles?.[robot]?.agent_online));
    if (!onlineRobots.length) {
      throw new Error("当前没有在线车端代理");
    }
    if (action === "stop") {
      for (const [robot] of onlineRobots) {
        markStopping(robot, order);
      }
    }
    const failures = [];
    for (const [robot, caption] of onlineRobots) {
      try {
        for (const target of order) {
          try {
            await process(robot, target, action);
          } catch (error) {
            failures.push(`${caption} ${targets[target]} ${error.message}`);
            if (action === "start") break;
          }
        }
      } finally {
        if (action === "stop") {
          clearStopping(robot, order);
        }
      }
    }
    if (failures.length) throw new Error(failures.join(" · "));
    const label = onlineRobots.length > 1 ? "在线双车" : onlineRobots[0][1];
    return { message: action === "start" ? `${label}定位与导航已启动` : `${label}定位与导航已停止` };
  }

  function renderLogText() {
    const pre = document.getElementById("coopLogText");
    const warnOnly = document.getElementById("coopLogWarnOnly")?.checked;
    const filtered = warnOnly
      ? rawLogLines.filter((line) => /warn|error|fail|fatal|exception|traceback/i.test(line))
      : rawLogLines;
    pre.textContent = filtered.length ? filtered.join("\n") : (rawLogLines.length ? "当前筛选下无 WARN/ERROR 日志" : "暂无日志输出");
    pre.scrollTop = pre.scrollHeight;
  }

  async function fetchLogs(robot, target) {
    activeLogRequest = { robot, target };
    const title = document.getElementById("coopLogTitle");
    if (title) title.textContent = `${names[robot] || robot} · ${targets[target] || target} 终端日志`;
    const result = await get("/api/coop/process/logs?" +
      new URLSearchParams({ robot, target, lines: "200" }));
    rawLogLines = Array.isArray(result.lines) ? result.lines : [];
    renderLogText();
    const dialog = document.getElementById("coopLogs");
    if (!dialog.open) dialog.showModal();
    return result;
  }

  function makeProcessRow(name, target, title) {
    const row = document.createElement("div");
    row.className = "coop-process";
    const targetName = text("span", title, "coop-process-name");
    const btns = document.createElement("div");
    btns.className = "coop-process-btns";
    const toggleBtn = button("启动", null, "coop-mini-btn");
    toggleBtn.addEventListener("click", () => {
      const running = toggleBtn.dataset.running === "1";
      const act = running ? "stop" : "start";
      void performed(async () => {
        if (act === "stop" && (target === "localization" || target === "navigation")) {
          markStopping(name, [target]);
        }
        try {
          return await process(name, target, act);
        } finally {
          if (act === "stop" && (target === "localization" || target === "navigation")) {
            clearStopping(name, [target]);
          }
        }
      });
    });
    const logBtn = button("日志", () => void performed(() => fetchLogs(name, target)), "coop-mini-btn");
    btns.append(toggleBtn, logBtn);
    row.append(targetName, btns);
    return { row, toggleBtn, logBtn };
  }

  function ensureVehicleCard(name, caption) {
    if (vehicleCardEls.has(name)) return vehicleCardEls.get(name);
    const cards = document.getElementById("coopVehicles");
    const card = document.createElement("article");
    card.className = "coop-vehicle-card";
    card.style.setProperty("--vehicle-color", hexColor(colors[name]));

    const head = document.createElement("div");
    head.className = "coop-vehicle-head";
    const titleWrap = document.createElement("div");
    titleWrap.className = "coop-vehicle-title";
    const dot = document.createElement("span");
    dot.className = "coop-dot";
    const title = text("strong", caption);
    titleWrap.append(dot, title);

    const statusBadge = text("span", "离线", "coop-badge");
    head.append(titleWrap, statusBadge);

    const startupStrip = document.createElement("div");
    startupStrip.className = "coop-startup-chips";
    const agentChip = text("span", "代理离线", "coop-startup-chip");
    const locChip = text("span", "定位未启", "coop-startup-chip");
    const navChip = text("span", "导航未启", "coop-startup-chip");
    startupStrip.append(agentChip, locChip, navChip);

    const plannerNote = text("p", "", "coop-planner-note");
    plannerNote.hidden = true;

    const locLine = text("p", "", "coop-vehicle-sub");
    locLine.hidden = true;
    const configLine = text("p", "", "coop-vehicle-meta");
    configLine.hidden = true;
    const telemetryLine = text("p", "", "coop-vehicle-meta");
    telemetryLine.hidden = true;

    const coreList = document.createElement("div");
    coreList.className = "coop-process-list";
    const procRows = {};
    for (const target of CORE_TARGETS) {
      const rowRef = makeProcessRow(name, target, targets[target]);
      coreList.append(rowRef.row);
      procRows[target] = rowRef;
    }

    const hwDetails = document.createElement("details");
    hwDetails.className = "coop-hw-details";
    const hwSummary = text("summary", "硬件驱动（底盘 / IMU / 雷达）");
    const hwList = document.createElement("div");
    hwList.className = "coop-process-list";
    for (const target of HW_TARGETS) {
      const rowRef = makeProcessRow(name, target, targets[target]);
      hwList.append(rowRef.row);
      procRows[target] = rowRef;
    }
    hwDetails.append(hwSummary, hwList);

    const recoverBtn = button("恢复参与调度", () => void performed(() =>
      post("/api/coop/mission", { action: "recover_robot", robot: name })), "coop-mini-btn is-good");
    recoverBtn.hidden = true;

    card.append(head, startupStrip, plannerNote, locLine, configLine, telemetryLine, coreList, hwDetails, recoverBtn);
    cards.append(card);

    const refs = {
      card, dot, statusBadge, agentChip, locChip, navChip, plannerNote,
      locLine, configLine, telemetryLine, procRows, hwDetails, recoverBtn,
    };
    vehicleCardEls.set(name, refs);
    return refs;
  }

  function focusVehicle(name) {
    setFocus(name);
    const pose = vehiclePose(name);
    if (pose && typeof onCamera === "function") {
      onCamera({ target: toThree(pose.x, pose.y, pose.z || 0), distance: 16 });
    }
  }

  function setFocus(target) {
    if (focus.value !== target) {
      focus.value = target;
      focus.dispatchEvent(new Event("change", { bubbles: true }));
    }
  }

  function updatePrimaryAction() {
    const primary = document.getElementById("coopPrimaryAction");
    if (!primary) return;
    const mission = latest.mission;
    const available = Boolean(mission?.available);
    const mStatus = mission?.status;
    const hasTasks = Boolean(mission?.tasks?.length);

    primary.classList.remove("is-primary", "is-good", "is-warn");
    if (!available) {
      primary.textContent = "协同调度器离线";
      primary.disabled = true;
      primary.dataset.mode = "none";
      return;
    }
    if (mStatus === 1) {
      primary.textContent = "⏸ 暂停协同任务";
      primary.classList.add("is-warn");
      primary.disabled = false;
      primary.dataset.mode = "pause";
    } else if (mStatus === 2) {
      primary.textContent = drafts.length ? `▶ 追加并继续 (${drafts.length} 点)` : "▶ 继续协同任务";
      primary.classList.add("is-good");
      primary.disabled = false;
      primary.dataset.mode = "resume";
    } else if (drafts.length > 0) {
      primary.textContent = `▶ 下发并开始 (${drafts.length} 点)`;
      primary.classList.add("is-primary");
      primary.disabled = false;
      primary.dataset.mode = "submit";
    } else if (mStatus === 0 && hasTasks) {
      primary.textContent = "▶ 开始队列任务";
      primary.classList.add("is-good");
      primary.disabled = false;
      primary.dataset.mode = "start";
    } else {
      primary.textContent = "请先选“协同”加点或载入模板";
      primary.classList.add("is-primary");
      primary.disabled = true;
      primary.dataset.mode = "none";
    }
  }

  function updateMiniStrip(data) {
    for (const name of Object.keys(names)) {
      const row = panel.querySelector(`[data-mini-focus="${name}"]`);
      const details = panel.querySelector(`[data-mini-details="${name}"]`);
      const v = data.vehicles?.[name] || {};
      const skew = Math.abs(v.clock_skew_sec || 0);
      const locked = Boolean(v.locked || v.role === 4);
      const safety = v.safety_scale;
      const conf = Number.isFinite(v.confidence) ? v.confidence : null;
      const focused = focus.value === name;
      row.classList.toggle("is-online", Boolean(v.online));
      row.classList.toggle("is-locked", locked || Boolean(safety?.force_stop));
      row.setAttribute("aria-pressed", String(focused));
      const statusEl = row.querySelector("[data-mini-status]");
      const poseEl = details.querySelector("[data-mini-pose]");
      const metaEl = details.querySelector("[data-mini-meta]");
      const startup = describeVehicleStartup(v, stoppingTargets.get(name));
      row.title = startup.note ? `${names[name]}：${startup.note}` : `聚焦${names[name]}`;
      if (statusEl) {
        const task = v.active_task_id ? `执行 M${v.active_task_id}` : (v.role && roles[v.role]) || "待命";
        const lockStatus = safety?.force_stop ? "急停锁定" : locked && "已锁定";
        const runtimeAlerts = [
          lockStatus,
          v.online && v.health && health[v.health],
          v.online && conf !== null && conf < 0.7 && "置信度低",
          v.online && skew > 0.15 && "时钟偏差",
        ].filter(Boolean);

        let textValue;
        let tone = startup.overallTone;
        if (runtimeAlerts.length) {
          textValue = runtimeAlerts.join(" · ");
          tone = lockStatus || (v.health >= 2) ? "bad" : "warn";
        } else if (startup.ready) {
          textValue = `${startup.nav.label} · ${task}`;
          tone = v.planner_result?.status === "failure" ? "warn" : "good";
        } else if (!v.agent_online && startup.loc.tone === "idle" && startup.nav.tone === "idle") {
          textValue = "代理离线";
          tone = "bad";
        } else {
          textValue = `${startup.loc.label} · ${startup.nav.label}`;
        }
        statusEl.textContent = textValue;
        statusEl.dataset.tone = tone;
      }
      if (poseEl) poseEl.textContent = formatPoseCompact(vehiclePose(name));
      if (metaEl) {
        const res = Number.isFinite(v.localization_residual) ? v.localization_residual : null;
        const parts = [conf !== null ? `置信度 ${Math.round(conf * 100)}%` : "置信度 --"];
        if (res !== null) parts.push(`残差 ${res.toFixed(3)}`);
        parts.push(`Δt ${skew.toFixed(2)}s`);
        if (safety?.force_stop) parts.push("急停锁");
        else if (safety && Number.isFinite(safety.speed_limit_scale) && safety.speed_limit_scale < 0.99) {
          parts.push(`限速 ${Math.round(safety.speed_limit_scale * 100)}%`);
        }
        metaEl.textContent = parts.join(" · ");
        metaEl.classList.toggle("is-warn", Boolean(
          skew > 0.15 || (conf !== null && conf < 0.7) || safety?.force_stop ||
          (safety && Number.isFinite(safety.speed_limit_scale) && safety.speed_limit_scale < 0.99),
        ));
      }
    }

    const lockedBanner = document.getElementById("coopLockedBanner");
    if (lockedBanner) {
      const lockedNames = Object.keys(names).filter((n) => {
        const v = data.vehicles?.[n];
        return v && (v.locked || v.role === 4);
      });
      lockedBanner.hidden = lockedNames.length === 0;
      if (lockedNames.length > 0) {
        const sig = lockedNames.join(",");
        if (lockedBanner.dataset.sig !== sig) {
          lockedBanner.dataset.sig = sig;
          lockedBanner.replaceChildren();
          for (const n of lockedNames) {
            lockedBanner.append(button(`🔓 恢复 ${names[n]} 参与调度`, () => void performed(() =>
              post("/api/coop/mission", { action: "recover_robot", robot: n })), "coop-mini-btn is-good"));
          }
        }
      } else {
        lockedBanner.dataset.sig = "";
      }
    }
  }

  function updateHudBar(data) {
    if (!hudBar) return;
    const mission = data.mission;
    const stateText = mission?.available ? (missionStates[mission.status] || "未知") : "离线";
    const mTone = mission?.available ? (missionTone[mission.status] || "idle") : "offline";
    const tasks = mission?.tasks || [];
    const doneCount = tasks.filter((t) => t.status === 2).length;

    const pill = document.getElementById("coopHudMissionState");
    if (pill) {
      pill.textContent = stateText;
      pill.dataset.tone = mTone;
    }
    const prog = document.getElementById("coopHudProgress");
    if (prog) {
      prog.hidden = tasks.length === 0;
      prog.textContent = `${doneCount}/${tasks.length}`;
    }

    const emerg = document.getElementById("coopHudEmergency");
    if (emerg) {
      const paused = mission?.status === 2;
      emerg.textContent = paused ? "恢复" : "急停";
      emerg.disabled = !mission?.available || (mission.status !== 1 && mission.status !== 2);
      emerg.dataset.action = paused ? "resume" : "pause";
    }
  }

  function updateSingleNavBar(data) {
    const bar = document.getElementById("coopSingleNavBar");
    if (!bar) return;
    const robot = focus.value;
    if (robot !== "diff_drive" && robot !== "ackermann") {
      bar.hidden = true;
      return;
    }
    bar.hidden = false;
    const nav = data?.vehicles?.[robot]?.navigation_control || {};
    const missionRunning = data?.mission?.status === 1;
    const titleEl = document.getElementById("coopSingleNavLabel");
    const stateEl = document.getElementById("coopSingleNavState");
    const primaryBtn = document.getElementById("coopSingleNavPrimary");
    const clearBtn = document.getElementById("coopSingleNavClear");
    if (titleEl) titleEl.textContent = `单车控制 · ${names[robot] || robot}`;
    const stateTextMap = {
      active: "执行中",
      paused: "已暂停",
      pausing: "暂停中",
      resuming: "恢复中",
      clearing: "清除中",
    };
    if (stateEl) {
      stateEl.textContent = missionRunning ? "协同占用" : (stateTextMap[nav.state] || "空闲");
    }
    if (primaryBtn) {
      const isPaused = nav.state === "paused";
      primaryBtn.textContent = isPaused ? "继续单车" : "暂停单车";
      primaryBtn.dataset.action = isPaused ? "resume" : "pause";
      primaryBtn.disabled = missionRunning || !(isPaused ? nav.can_resume : nav.can_pause);
    }
    if (clearBtn) {
      clearBtn.disabled = missionRunning || !nav.can_clear;
    }
  }

  function updatePanel(data) {
    if (typeof data.use_sim_time === "boolean") {
      const status = document.getElementById("coopTimeModeStatus");
      const mode = data.use_sim_time ? "仿真时间" : "系统时间";
      const message = data.use_sim_time && !data.sim_clock_ready ? `${mode} · 等待 /clock` :
        data.time_mode_synced ? mode : `${mode} · 等待车端同步`;
      if (status.textContent !== message) status.textContent = message;
      status.hidden = false;
    }
    updateMiniStrip(data);
    updateSingleNavBar(data);

    const runningMaps = {};
    for (const [name, caption] of Object.entries(names)) {
      const value = data.vehicles?.[name] || {};
      const refs = ensureVehicleCard(name, caption);
      const startup = describeVehicleStartup(value, stoppingTargets.get(name));
      refs.card.classList.toggle("is-online", Boolean(value.online));
      refs.statusBadge.textContent = startup.overallLabel;
      refs.statusBadge.dataset.tone = startup.overallTone;

      refs.agentChip.textContent = startup.agent.label;
      refs.agentChip.dataset.tone = startup.agent.tone;
      refs.locChip.textContent = startup.loc.label;
      refs.locChip.dataset.tone = startup.loc.tone;
      refs.navChip.textContent = startup.nav.label;
      refs.navChip.dataset.tone = startup.nav.tone;

      if (startup.note) {
        refs.plannerNote.textContent = startup.note;
        refs.plannerNote.dataset.tone = startup.noteTone;
        refs.plannerNote.hidden = false;
      } else {
        refs.plannerNote.hidden = true;
      }

      const reason = value.health_reason || value.localization_status || "";
      if (reason && reason !== "ok") {
        refs.locLine.textContent = reason;
        refs.locLine.hidden = false;
      } else {
        refs.locLine.hidden = true;
      }

      const navProc = value.processes?.navigation;
      const locProc = value.processes?.localization;
      const activeMap = mapBaseName(
        (navProc?.running && navProc.map_path) || (locProc?.running && locProc.map_path) || "",
      );
      if (activeMap) runningMaps[name] = activeMap;
      const activePlanner = navProc?.running ? (navProc.planner || "") : "";
      if (activeMap || activePlanner) {
        const cfgParts = [];
        if (activeMap) cfgParts.push(`运行地图：${activeMap}`);
        if (activePlanner) cfgParts.push(`规划器：${activePlanner}`);
        refs.configLine.textContent = cfgParts.join(" · ");
        refs.configLine.hidden = false;
      } else {
        refs.configLine.hidden = true;
      }

      const conf = Number.isFinite(value.confidence) ? value.confidence : null;
      const res = Number.isFinite(value.localization_residual) ? value.localization_residual : null;
      const skew = Number.isFinite(value.clock_skew_sec) ? value.clock_skew_sec : 0;
      const safety = value.safety_scale;
      if (value.online || safety || res !== null) {
        const teleParts = [];
        if (conf !== null) teleParts.push(`置信度 ${Math.round(conf * 100)}%`);
        if (res !== null) teleParts.push(`残差 ${res.toFixed(3)}`);
        teleParts.push(`Δt ${skew.toFixed(2)}s`);
        if (safety?.force_stop) teleParts.push("MPPI 急停锁");
        else if (safety) {
          if (Number.isFinite(safety.speed_limit_scale) && safety.speed_limit_scale < 0.99) {
            teleParts.push(`限速 ${Math.round(safety.speed_limit_scale * 100)}%`);
          }
          if (Number.isFinite(safety.safety_margin_scale) && safety.safety_margin_scale > 1.01) {
            teleParts.push(`裕度 ×${safety.safety_margin_scale.toFixed(2)}`);
          }
        }
        refs.telemetryLine.textContent = teleParts.join(" · ");
        refs.telemetryLine.classList.toggle("is-warn", Boolean(
          Math.abs(skew) > 0.15 || (conf !== null && conf < 0.7) || safety?.force_stop,
        ));
        refs.telemetryLine.hidden = false;
      } else {
        refs.telemetryLine.hidden = true;
      }

      const agentOnline = Boolean(value.agent_online);
      let anyHwConfigured = false;
      for (const target of [...CORE_TARGETS, ...HW_TARGETS]) {
        const status = value.processes?.[target];
        const rowRef = refs.procRows[target];
        if (!rowRef) continue;
        const hiddenDriver = HW_TARGETS.includes(target) && (!status || status.detail === "driver not configured");
        rowRef.row.hidden = hiddenDriver;
        if (HW_TARGETS.includes(target) && !hiddenDriver) anyHwConfigured = true;
        if (hiddenDriver) continue;
        const running = Boolean(status?.running);
        rowRef.toggleBtn.dataset.running = running ? "1" : "0";
        rowRef.toggleBtn.textContent = running ? "停止" : "启动";
        rowRef.toggleBtn.classList.toggle("is-bad", running);
        rowRef.toggleBtn.classList.toggle("is-good", !running);
        rowRef.toggleBtn.disabled = !agentOnline;
        rowRef.logBtn.disabled = !agentOnline;
      }
      refs.hwDetails.hidden = !anyHwConfigured;
      refs.recoverBtn.hidden = !(value.locked || value.role === 4);
    }

    const mismatchBanner = document.getElementById("coopMapMismatchBanner");
    if (mismatchBanner) {
      const selectedMap = mapBaseName(data.selected_map || document.getElementById("mapSelect")?.value || "");
      const diffMap = runningMaps.diff_drive || "";
      const ackMap = runningMaps.ackermann || "";
      let mismatchMsg = "";
      if (diffMap && ackMap && diffMap !== ackMap) {
        mismatchMsg = `地图不一致：差速车（${diffMap}）与阿克曼车（${ackMap}）加载的先验地图不同`;
      } else if (selectedMap && ((diffMap && diffMap !== selectedMap) || (ackMap && ackMap !== selectedMap))) {
        const runningList = [
          diffMap ? `差速:${diffMap}` : "",
          ackMap ? `阿克曼:${ackMap}` : "",
        ].filter(Boolean).join(" / ");
        mismatchMsg = `地图与监控选择不一致：监控（${selectedMap}）≠ 车端（${runningList}）`;
      }
      mismatchBanner.hidden = !mismatchMsg;
      if (mismatchMsg) mismatchBanner.textContent = mismatchMsg;
    }

    const mission = data.mission;
    const statusEl = document.getElementById("coopMissionStatus");
    const available = Boolean(mission?.available);
    const tasks = mission?.tasks || [];
    const status = mission?.status;
    const label = missionStates[status] || "未知";
    const completed = tasks.filter((task) => task.status === 2).length;
    const progress = tasks.length ? ` · ${completed}/${tasks.length}` : "";
    statusEl.textContent = available ? label + progress : "离线";
    statusEl.dataset.tone = available ? (missionTone[mission.status] || "idle") : "offline";

    const sig = JSON.stringify(tasks.map((t) => [t.task_id, t.status, t.assigned_robot, t.note, t.preferred_robot]));
    if (sig !== missionTaskSignature) {
      missionTaskSignature = sig;
      const list = document.getElementById("coopTasks");
      list.replaceChildren();
      for (const item of tasks) {
        const row = document.createElement("li");
        row.className = "coop-task-row";
        const idBadge = text("span", `M${item.task_id}`, "coop-item-id");
        const stateBadge = text("span", taskStates[item.status] || "未知", "coop-task-pill");
        stateBadge.dataset.tone = taskTone[item.status] || "pending";
        const owner = text("span", names[item.assigned_robot] || (item.preferred_robot && item.preferred_robot !== "auto" ? `偏好 ${names[item.preferred_robot]}` : "待领单"), "coop-task-owner");
        row.append(idBadge, stateBadge, owner);
        if (item.note) row.append(text("span", item.note, "coop-task-note"));
        list.append(row);
      }
    }

    updatePrimaryAction();
    const mStatus = mission?.status;
    const queueBtn = panel.querySelector('[data-coop-command="queue"]');
    const cancelBtn = panel.querySelector('[data-coop-command="cancel"]');
    const clearBtn = document.getElementById("coopClearAll");
    if (queueBtn) queueBtn.disabled = !available || mStatus === 1 || !drafts.length;
    if (cancelBtn) cancelBtn.disabled = !available || (mStatus !== 1 && mStatus !== 2);
    if (clearBtn) clearBtn.disabled = (!drafts.length && (!available || mStatus === 1 || !tasks.length));
    for (const btn of panel.querySelectorAll("[data-coop-takeover]")) {
      btn.disabled = !available;
    }

    const faultModeNames = {
      none: "透传待命",
      lidar_drop: "雷达断流",
      lidar_noise: "点云噪声",
      gradual_drift: "定位漂移",
      low_cost_mask: "低配屏蔽",
      weak_network: "跨车弱网",
    };
    for (const robotName of ["diff_drive", "ackermann"]) {
      const row = panel.querySelector(`[data-fault-status="${robotName}"]`);
      const badge = row?.querySelector("[data-fault-badge]");
      if (!badge) continue;
      const fi = data.vehicles?.[robotName]?.fault_injector;
      if (!fi?.online || !fi.status) {
        badge.textContent = "未启动";
        badge.className = "coop-badge";
        continue;
      }
      const st = fi.status;
      if (st.active) {
        const modeLabel = faultModeNames[st.fault_mode] || st.fault_mode || "已注入";
        const extra = [];
        if (st.fault_mode === "gradual_drift" && Number.isFinite(st.drift_xy_m)) {
          extra.push(`${st.drift_xy_m.toFixed(2)}m`);
        } else if (st.lidar_dropped_frames > 0) {
          extra.push(`丢${st.lidar_dropped_frames}帧`);
        }
        if (st.comms_degrade_enabled && st.fault_mode !== "weak_network") {
          extra.push("+弱网");
        }
        badge.textContent = extra.length ? `${modeLabel} (${extra.join(" ")})` : modeLabel;
        badge.className = "coop-badge is-warn";
      } else {
        badge.textContent = "透传待命";
        badge.className = "coop-badge is-ok";
      }
    }
    const selectedFaultRobot = document.getElementById("coopFaultRobot")?.value || "diff_drive";
    const selectedFaultOnline = Boolean(data.vehicles?.[selectedFaultRobot]?.fault_injector?.online);
    const faultApplyBtn = document.getElementById("coopFaultApply");
    const faultStopBtn = document.getElementById("coopFaultStop");
    const faultResetBtn = document.getElementById("coopFaultReset");
    const faultHint = document.getElementById("coopFaultHint");
    if (faultApplyBtn) faultApplyBtn.disabled = !selectedFaultOnline;
    if (faultStopBtn) faultStopBtn.disabled = !selectedFaultOnline;
    if (faultResetBtn) faultResetBtn.disabled = !selectedFaultOnline;
    if (faultHint) {
      faultHint.hidden = selectedFaultOnline;
      if (!selectedFaultOnline) {
        faultHint.textContent = `${names[selectedFaultRobot] || selectedFaultRobot} 未运行 fault_injector；启动 coop_vehicle.launch.py 时传 enable_fault_injector:=true 即可启用。`;
      }
    }

    updateHudBar(data);
  }

  const api = {
    root,
    get focus() { return focus.value; },
    setFocus,
    get mission() { return latest.mission; },
    get mapObject() { return pointCloud; },
    get gridTerrainObject() { return gridTerrainMesh; },
    get groundObject() {
      if (gridTerrainMesh) return gridTerrainMesh;
      if (groundCloud) return groundCloud;
      if (showSimScene && simScene?.floorMeshes?.length) return simScene.floorMeshes[0];
      return pointCloud;
    },
    get pickTiers() {
      const tiers = [];
      if (gridTerrainMesh) tiers.push([gridTerrainMesh]);
      const secondary = [];
      if (groundCloud) secondary.push(groundCloud);
      if (showSimScene && simScene?.floorMeshes?.length) secondary.push(...simScene.floorMeshes);
      if (secondary.length) tiers.push(secondary);
      if (pointCloud) tiers.push([pointCloud]);
      return tiers;
    },
    frameAll() { frameCloudObject(pointCloud || groundCloud || (showSimScene ? simScene?.group : null)); },
    push(pose) {
      if (latest.mission?.status === 1) {
        setFeedback("请先暂停协同任务再添加目标点", "err");
        return;
      }
      if (drafts.length >= 500) {
        setFeedback("单次最多添加 500 个任务点", "err");
        return;
      }
      const highest = Math.max(0, ...(latest.mission?.tasks || []).map((item) => item.task_id),
        ...drafts.map((item) => item.task_id));
      nextId = Math.max(1, highest + 1);
      drafts.push({ ...pose, task_id: nextId++, preferred_robot: "auto" });
      renderDraft();
      updatePrimaryAction();
      paint();
      setFeedback(`已添加待下发航点 M${nextId - 1}`, "ok");
    },
    update(data, visible, flags) {
      latest = data;
      root.visible = visible;
      panel.hidden = !visible;
      if (hudBar) hudBar.hidden = !visible;
      if (visible) {
        refreshMap();
        refreshSimScene();
        refreshGridTerrain();
        updateCloudLegend();
        updatePanel(data);
        paint(flags);
      } else {
        updateCloudLegend();
      }
    },
    get showExternalObstacles() { return showExternalObstacles; },
    updateMotion(snapshot, flags = {}) {
      if (snapshot === null && livePoses === null) return;
      livePoses = snapshot?.poses ?? snapshot;
      liveTrajectories = snapshot?.trajectories ?? null;
      liveProbes = snapshot?.probes ?? null;
      liveExternalObstacles = null;
      if (snapshot?.obstacle_ranges) {
        liveExternalObstacles = {};
        for (const [name, { start, count }] of Object.entries(snapshot.obstacle_ranges)) {
          const points = [];
          for (let i = start * 3; i < (start + count) * 3; i += 3) {
            points.push([snapshot.points[i], snapshot.points[i + 1], snapshot.points[i + 2]]);
          }
          liveExternalObstacles[name] = points;
        }
      }
      if (!root.visible) return;
      for (const [name, color] of Object.entries(colors)) {
        paintVehicle(name, flags);
        line(name + "/trajectory", vehicleTrajectory(name), color, 0.8, flags.showTrajectory !== false);
        line(name + "/probe", vehicleProbe(name), 0x22c55e, 0.72, flags.showTrajectory !== false);
        updateExternalObstacles(name, externalObstaclePoints(name));
        const poseEl = panel.querySelector(`[data-mini-details="${name}"] [data-mini-pose]`);
        if (poseEl) {
          const text = formatPoseCompact(vehiclePose(name));
          if (poseEl.textContent !== text) poseEl.textContent = text;
        }
      }
      render();
    },
    paint(flags) {
      paint(flags);
    },
    hide() {
      root.visible = false;
      panel.hidden = true;
      if (hudBar) hudBar.hidden = true;
      updateCloudLegend();
    },
    attach(onFocus) {
      let selectedFocus = focus.value;
      renderDraft();
      renderTemplatePicker();
      updatePrimaryAction();

      focus.addEventListener("change", async () => {
        const target = focus.value;
        focus.value = selectedFocus;
        await stop("vehicle focus");
        selectedFocus = focus.value = target;
        updateMiniStrip(latest);
        updateSingleNavBar(latest);
        onFocus(target);
      });

      const subTabs = document.getElementById("dualSubTabs");
      if (subTabs) {
        subTabs.addEventListener("click", (event) => {
          const btn = event.target.closest("[data-dual-tab]");
          if (!btn) return;
          const tab = btn.dataset.dualTab;
          for (const b of subTabs.querySelectorAll("[data-dual-tab]")) {
            b.classList.toggle("active", b === btn);
          }
          for (const pane of panel.querySelectorAll("[data-dual-pane]")) {
            const active = pane.dataset.dualPane === tab;
            pane.classList.toggle("active", active);
            pane.hidden = !active;
          }
        });
      }

      for (const mini of panel.querySelectorAll("[data-mini-focus]")) {
        mini.addEventListener("click", () => focusVehicle(mini.dataset.miniFocus));
      }

      document.getElementById("coopStartBoth").addEventListener("click", () =>
        void performed(() => both("start")));
      document.getElementById("coopStopBoth").addEventListener("click", () =>
        void performed(() => both("stop")));

      document.getElementById("coopPrimaryAction")?.addEventListener("click", (event) => {
        const mode = event.currentTarget.dataset.mode;
        if (mode === "none") return;
        void performed(async () => {
          if (mode === "submit" || (mode === "resume" && drafts.length)) return submitDrafts(true);
          return post("/api/coop/mission", { action: mode });
        });
      });

      document.getElementById("coopClearAll")?.addEventListener("click", () => {
        void performed(async () => {
          let result = { message: "已清空草稿航点" };
          drafts.length = 0;
          if (latest.mission?.available && latest.mission?.tasks?.length && latest.mission.status !== 1) {
            result = await post("/api/coop/mission", { action: "clear" });
          }
          nextId = 1;
          renderDraft();
          updatePrimaryAction();
          paint();
          return result;
        });
      });

      panel.querySelector('[data-coop-command="queue"]')?.addEventListener("click", () => {
        void performed(() => submitDrafts(false));
      });

      panel.querySelector('[data-coop-command="cancel"]')?.addEventListener("click", () => {
        void performed(() => post("/api/coop/mission", { action: "cancel" }));
      });

      for (const btn of panel.querySelectorAll("[data-coop-takeover]")) {
        btn.addEventListener("click", () => {
          const robot = btn.dataset.coopTakeover;
          void performed(() => post("/api/coop/mission", { action: "takeover", robot }));
        });
      }

      const syncFaultModeInputs = () => {
        const mode = document.getElementById("coopFaultMode")?.value || "lidar_drop";
        const overlay = Boolean(document.getElementById("coopFaultCommsOverlay")?.checked);
        for (const box of panel.querySelectorAll("[data-fault-params]")) {
          const boxMode = box.dataset.faultParams;
          box.hidden = boxMode !== mode && !(boxMode === "weak_network" && overlay && mode !== "weak_network");
        }
        const overlayWrap = document.getElementById("coopFaultCommsOverlayWrap");
        if (overlayWrap) overlayWrap.hidden = mode === "weak_network";
        const fullMask = document.getElementById("coopFaultFullMask");
        const partialFov = document.getElementById("coopFaultPartialFov");
        if (partialFov && fullMask) partialFov.hidden = fullMask.checked;
      };
      const numVal = (id, fallback) => {
        const v = Number(document.getElementById(id)?.value);
        return Number.isFinite(v) ? v : fallback;
      };
      document.getElementById("coopFaultMode")?.addEventListener("change", syncFaultModeInputs);
      document.getElementById("coopFaultFullMask")?.addEventListener("change", syncFaultModeInputs);
      document.getElementById("coopFaultCommsOverlay")?.addEventListener("change", syncFaultModeInputs);
      document.getElementById("coopFaultRobot")?.addEventListener("change", () => render(latest));
      syncFaultModeInputs();

      document.getElementById("coopFaultApply")?.addEventListener("click", () => {
        const robot = document.getElementById("coopFaultRobot")?.value || "diff_drive";
        const mode = document.getElementById("coopFaultMode")?.value || "lidar_drop";
        const commsOverlay = mode === "weak_network" ||
          Boolean(document.getElementById("coopFaultCommsOverlay")?.checked);
        const params = {};
        if (mode === "lidar_drop") {
          params.lidar_drop_rate = numVal("coopFaultDropRate", 1.0);
        } else if (mode === "lidar_noise") {
          params.lidar_noise_stddev_m = numVal("coopFaultNoiseStd", 0.35);
          params.lidar_outlier_ratio = numVal("coopFaultOutlierRatio", 0.05);
        } else if (mode === "gradual_drift") {
          params.drift_rate_x_mps = numVal("coopFaultDriftX", 0.08);
          params.drift_rate_yaw_rps = numVal("coopFaultDriftYaw", 0.03);
        } else if (mode === "low_cost_mask") {
          const full = Boolean(document.getElementById("coopFaultFullMask")?.checked);
          params.low_cost_full_mask = full;
          if (!full) {
            params.low_cost_max_range_m = numVal("coopFaultMaxRange", 3.5);
            params.low_cost_fov_deg = numVal("coopFaultFovDeg", 70.0);
          }
        }
        if (commsOverlay) {
          params.comms_drop_rate = numVal("coopFaultCommsDrop", 0.30);
          params.comms_latency_ms = numVal("coopFaultCommsLat", 200.0);
          params.comms_jitter_ms = numVal("coopFaultCommsJitter", 60.0);
        }
        void performed(() => post("/api/coop/fault_injector", {
          robot,
          action: "apply",
          fault_mode: mode,
          active: true,
          comms_degrade_enabled: commsOverlay,
          params,
        }));
      });

      document.getElementById("coopFaultStop")?.addEventListener("click", () => {
        const robot = document.getElementById("coopFaultRobot")?.value || "diff_drive";
        void performed(() => post("/api/coop/fault_injector", { robot, action: "stop" }));
      });

      document.getElementById("coopFaultReset")?.addEventListener("click", () => {
        const robot = document.getElementById("coopFaultRobot")?.value || "diff_drive";
        void performed(() => post("/api/coop/fault_injector", { robot, action: "reset" }));
      });

      document.getElementById("coopTemplateSave")?.addEventListener("click", () => {
        const sourceTasks = drafts.length ? drafts :
          (latest.mission?.tasks || []).map((t) => ({
            task_id: t.task_id, x: t.target_pose.x, y: t.target_pose.y,
            z: t.target_pose.z, yaw: t.target_pose.yaw, preferred_robot: t.preferred_robot || "auto",
          }));
        if (!sourceTasks.length) {
          setFeedback("当前没有可保存的航点", "err");
          return;
        }
        const name = window.prompt("输入实验路线模板名称：", `路线_${new Date().toLocaleTimeString("zh-CN", { hour12: false })}`);
        if (!name || !name.trim()) return;
        const trimmed = name.trim();
        const templates = loadUserTemplates().filter((t) => t.name !== trimmed);
        templates.unshift({ name: trimmed, tasks: sourceTasks });
        saveTemplates(templates.slice(0, 20));
        renderTemplatePicker();
        document.getElementById("coopTemplateSelect").value = trimmed;
        setFeedback(`已保存模板「${trimmed}」`, "ok");
      });

      document.getElementById("coopTemplateLoad")?.addEventListener("click", () => {
        const select = document.getElementById("coopTemplateSelect");
        const tpl = loadTemplates().find((t) => t.name === select?.value);
        if (!tpl) {
          setFeedback("请先选择模板", "err");
          return;
        }
        drafts.length = 0;
        const baseId = Math.max(0, ...(latest.mission?.tasks || []).map((item) => item.task_id)) + 1;
        tpl.tasks.forEach((pt, i) => {
          drafts.push({ ...pt, task_id: baseId + i });
        });
        nextId = baseId + tpl.tasks.length;
        renderDraft();
        updatePrimaryAction();
        paint();
        setFeedback(`已载入模板「${tpl.name}」(${tpl.tasks.length} 点)`, "ok");
      });

      document.getElementById("coopTemplateDelete")?.addEventListener("click", () => {
        const select = document.getElementById("coopTemplateSelect");
        if (!select?.value) return;
        const user = loadUserTemplates();
        const remaining = user.filter((t) => t.name !== select.value);
        if (remaining.length === user.length && BUILTIN_ROUTE_TEMPLATES.some((t) => t.name === select.value)) {
          setFeedback("内置模板不可删除", "err");
          return;
        }
        saveTemplates(remaining);
        renderTemplatePicker();
        setFeedback("模板已删除");
      });

      document.getElementById("coopResetView")?.addEventListener("click", () => {
        frameCloudObject(pointCloud || groundCloud || (showSimScene ? simScene?.group : null));
      });

      const savedDualLayers = loadDualLayerPrefs();
      const bindDualLayerToggle = (id, key, apply) => {
        const box = document.getElementById(id);
        if (!box) return;
        if (typeof savedDualLayers[key] === "boolean") {
          box.checked = savedDualLayers[key];
          apply(box.checked);
        }
        box.addEventListener("change", (event) => {
          const checked = event.target.checked;
          saveDualLayerPref(key, checked);
          apply(checked);
        });
      };

      bindDualLayerToggle("dualSimSceneLayer", "sim_scene", (checked) => {
        showSimScene = checked;
        applySimSceneVisibility();
        render();
      });

      bindDualLayerToggle("dualPriorMapLayer", "prior_map", (checked) => {
        showPriorMap = checked;
        applyMapVisibility();
        render();
      });

      bindDualLayerToggle("dualCloudHeightColor", "cloud_height_color", (checked) => {
        colorPriorByHeight = checked;
        if (cachedMapPts.length > 0) {
          rebuildMapObjects();
        } else {
          updateCloudLegend();
        }
        render();
      });

      bindDualLayerToggle("dualGridTerrainLayer", "grid_terrain", (checked) => {
        showGridTerrain = checked;
        applyGridTerrainVisibility();
        render();
      });

      bindDualLayerToggle("dualExternalObsLayer", "external_obstacles", (checked) => {
        showExternalObstacles = checked;
        paint();
      });

      document.getElementById("coopSingleNavPrimary")?.addEventListener("click", (event) => {
        const robot = focus.value;
        if (robot !== "diff_drive" && robot !== "ackermann") return;
        const action = event.currentTarget.dataset.action === "resume" ? "resume" : "pause";
        void performed(() => post(`/api/navigation/${action}`, { robot }));
      });

      document.getElementById("coopSingleNavClear")?.addEventListener("click", () => {
        const robot = focus.value;
        if (robot !== "diff_drive" && robot !== "ackermann") return;
        void performed(() => post("/api/navigation/clear", { robot }));
      });

      for (const [dualId, legacyId] of [
        ["dualPathLayer", "pathLayer"],
        ["dualTrajectoryLayer", "trajectoryLayer"],
        ["dualVehicleLayer", "vehicleLayer"],
      ]) {
        const dualBox = document.getElementById(dualId);
        const legacyBox = document.getElementById(legacyId);
        if (dualBox && legacyBox) {
          dualBox.checked = legacyBox.checked;
          dualBox.addEventListener("change", () => {
            legacyBox.checked = dualBox.checked;
            legacyBox.dispatchEvent(new Event("change", { bubbles: true }));
          });
        }
      }

      document.getElementById("coopHudEmergency")?.addEventListener("click", (event) => {
        const action = event.currentTarget.dataset.action || "pause";
        void performed(() => post("/api/coop/mission", { action }));
      });

      document.getElementById("coopLogWarnOnly")?.addEventListener("change", renderLogText);
      document.getElementById("coopLogRefresh")?.addEventListener("click", () => {
        if (activeLogRequest) {
          void performed(() => fetchLogs(activeLogRequest.robot, activeLogRequest.target));
        }
      });
      document.getElementById("coopLogCopy")?.addEventListener("click", async () => {
        const content = document.getElementById("coopLogText").textContent || "";
        try {
          await navigator.clipboard.writeText(content);
          setFeedback("日志已复制到剪贴板", "ok");
        } catch {
          setFeedback("无法访问剪贴板", "err");
        }
      });
    },
  };
  return api;
}
