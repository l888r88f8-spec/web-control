import * as THREE from "./vendor/three.module.js";
import { buildMujocoScene } from "./mujoco-scene.js";

const names = { diff_drive: "差速车", ackermann: "阿克曼车" };
const colors = { diff_drive: 0x76beca, ackermann: 0xe7ac68 };
const priorMapColor = 0x9ea9ad;
const priorGroundColor = 0x728884;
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

function loadTemplates() {
  try {
    const raw = window.localStorage.getItem(TEMPLATE_STORAGE_KEY);
    const parsed = raw ? JSON.parse(raw) : [];
    return Array.isArray(parsed) ? parsed : [];
  } catch {
    return [];
  }
}

function saveTemplates(list) {
  try {
    window.localStorage.setItem(TEMPLATE_STORAGE_KEY, JSON.stringify(list));
  } catch {
    // Ignore storage quota errors cleanly.
  }
}

export function createDualView({ post, get, toThree, makeCloud, marker, vehicleModel, render, stop, onCamera }) {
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
  let pointCloud = null;
  let groundCloud = null;
  let simScene = null;
  let showPriorMap = true;
  let showSimScene = true;
  let showExternalObstacles = true;
  let mapSource = "";
  let mapFailedFor = "";
  let mapPending = false;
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

  function applyMapVisibility() {
    if (pointCloud) pointCloud.visible = showPriorMap;
    if (groundCloud) groundCloud.visible = showPriorMap;
  }

  function applySimSceneVisibility() {
    if (simScene) simScene.group.visible = showSimScene;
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
      clearMapObjects();
      const pts = Array.isArray(data.points) ? data.points : [];
      const gpts = Array.isArray(data.ground_points) ? data.ground_points : [];
      if (pts.length > 0) {
        pointCloud = makeCloud
          ? makeCloud(pts, priorMapColor, { pointSize: 1.8, opacity: 0.48, flatColor: true })
          : new THREE.Points(
              new THREE.BufferGeometry().setFromPoints(pts.map(([x, y, z]) => toThree(x, y, z))),
              new THREE.PointsMaterial({ color: priorMapColor, size: 1.8, sizeAttenuation: false, opacity: 0.48, transparent: true }),
            );
        root.add(pointCloud);
      }
      if (gpts.length > 0) {
        groundCloud = new THREE.Points(
          new THREE.BufferGeometry().setFromPoints(gpts.map(([x, y, z]) => toThree(x, y, z))),
          new THREE.PointsMaterial({ color: priorGroundColor, size: 1.5, sizeAttenuation: false, opacity: 0.19, transparent: true }),
        );
        root.add(groundCloud);
      }
      applyMapVisibility();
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
      line(name + "/trajectory", data.trajectory || [], color, 0.8, flags.showTrajectory !== false);
      line(name + "/probe", data.probe || [], 0x22c55e, 0.72, flags.showTrajectory !== false);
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
      const coords = text("span", `(${target.x.toFixed(1)}, ${target.y.toFixed(1)})`, "coop-item-coord");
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

  async function process(robot, target, action) {
    const payload = { robot, target, action };
    if (action === "start" || action === "restart") {
      payload.planner = document.getElementById("coopPlannerSelect")?.value || "grid";
    }
    return post("/api/coop/process", payload);
  }

  async function both(action) {
    const order = action === "start" ? ["localization", "navigation"] : ["navigation", "localization"];
    const onlineRobots = Object.entries(names).filter(([robot]) =>
      Boolean(latest?.vehicles?.[robot]?.agent_online));
    if (!onlineRobots.length) {
      throw new Error("当前没有在线车端代理");
    }
    const failures = [];
    for (const [robot, caption] of onlineRobots) {
      for (const target of order) {
        try {
          await process(robot, target, action);
        } catch (error) {
          failures.push(`${caption} ${targets[target]} ${error.message}`);
          if (action === "start") break;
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
      void performed(() => process(name, target, running ? "stop" : "start"));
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

    card.append(head, locLine, configLine, telemetryLine, coreList, hwDetails, recoverBtn);
    cards.append(card);

    const refs = {
      card, dot, statusBadge, locLine, configLine, telemetryLine, procRows, hwDetails, recoverBtn,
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
      if (statusEl) {
        const task = v.active_task_id ? `执行 M${v.active_task_id}` : (v.role && roles[v.role]) || "待命";
        const lockStatus = safety?.force_stop ? "急停锁定" : locked && "已锁定";
        const alerts = [
          !v.online && (v.agent_online ? "未定位" : "离线"),
          lockStatus,
          v.online && v.health && health[v.health],
          v.online && conf !== null && conf < 0.7 && "定位置信度低",
          v.online && skew > 0.15 && "时钟偏差",
        ];
        statusEl.textContent = alerts.filter(Boolean).join(" · ") || task;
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
      refs.card.classList.toggle("is-online", Boolean(value.online));
      refs.statusBadge.textContent = [
        value.online ? "已定位" : (value.agent_online ? "未定位" : "离线"),
        value.agent_online ? "代理就绪" : "代理离线",
      ].join(" · ");
      const reason = value.health_reason || value.localization_status || "";
      if (reason) {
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

    updateHudBar(data);
  }

  const api = {
    root,
    get focus() { return focus.value; },
    setFocus,
    get mission() { return latest.mission; },
    get mapObject() { return pointCloud; },
    get groundObject() {
      if (showSimScene && simScene?.floorMeshes?.length) return simScene.floorMeshes[0];
      return groundCloud || pointCloud;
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
        updatePanel(data);
        paint(flags);
      }
    },
    get showExternalObstacles() { return showExternalObstacles; },
    updateMotion(snapshot, flags) {
      if (snapshot === null && livePoses === null) return;
      livePoses = snapshot?.poses ?? snapshot;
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
      for (const name of Object.keys(names)) {
        paintVehicle(name, flags);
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
        const templates = loadTemplates().filter((t) => t.name !== trimmed);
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
        const remaining = loadTemplates().filter((t) => t.name !== select.value);
        saveTemplates(remaining);
        renderTemplatePicker();
        setFeedback("模板已删除");
      });

      document.getElementById("coopResetView")?.addEventListener("click", () => {
        frameCloudObject(pointCloud || groundCloud || (showSimScene ? simScene?.group : null));
      });

      document.getElementById("dualSimSceneLayer")?.addEventListener("change", (event) => {
        showSimScene = event.target.checked;
        applySimSceneVisibility();
        render();
      });

      document.getElementById("dualPriorMapLayer")?.addEventListener("change", (event) => {
        showPriorMap = event.target.checked;
        applyMapVisibility();
        render();
      });

      document.getElementById("dualExternalObsLayer")?.addEventListener("change", (event) => {
        showExternalObstacles = event.target.checked;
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
