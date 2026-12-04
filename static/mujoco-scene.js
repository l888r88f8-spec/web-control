import * as THREE from "./vendor/three.module.js";

const SKIP_BODY_NAMES = new Set(["base_link", "diff_drive_base_link"]);
const WALL_NAMES = new Set(["left", "right", "front", "back"]);

function parseNumbers(raw, fallback = []) {
  if (!raw || typeof raw !== "string") return fallback.slice();
  const nums = raw.trim().split(/[\s,]+/).filter(Boolean).map(Number);
  return nums.every(Number.isFinite) ? nums : fallback.slice();
}

function makeEulerQuaternion(roll, pitch, yaw) {
  const qx = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), roll);
  const qy = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), pitch);
  const qz = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), yaw);
  return qz.multiply(qy).multiply(qx);
}

function parseElementQuaternion(elem, angleUnit) {
  const quatAttr = elem.getAttribute("quat");
  if (quatAttr) {
    const q = parseNumbers(quatAttr);
    if (q.length === 4) {
      // MuJoCo stores quaternions as (w, x, y, z); Three.js expects (x, y, z, w).
      return new THREE.Quaternion(q[1], q[2], q[3], q[0]).normalize();
    }
  }
  const eulerAttr = elem.getAttribute("euler");
  if (eulerAttr) {
    const e = parseNumbers(eulerAttr);
    if (e.length === 3) {
      const scale = angleUnit === "degree" ? Math.PI / 180 : 1;
      return makeEulerQuaternion(e[0] * scale, e[1] * scale, e[2] * scale);
    }
  }
  const axisAngleAttr = elem.getAttribute("axisangle");
  if (axisAngleAttr) {
    const a = parseNumbers(axisAngleAttr);
    if (a.length === 4) {
      const axis = new THREE.Vector3(a[0], a[1], a[2]);
      if (axis.lengthSq() > 1e-12) {
        const angle = angleUnit === "degree" ? (a[3] * Math.PI) / 180 : a[3];
        return new THREE.Quaternion().setFromAxisAngle(axis.normalize(), angle);
      }
    }
  }
  const xyAxesAttr = elem.getAttribute("xyaxes");
  if (xyAxesAttr) {
    const m = parseNumbers(xyAxesAttr);
    if (m.length === 6) {
      const xAxis = new THREE.Vector3(m[0], m[1], m[2]).normalize();
      const yTemp = new THREE.Vector3(m[3], m[4], m[5]).normalize();
      const zAxis = new THREE.Vector3().crossVectors(xAxis, yTemp).normalize();
      const yAxis = new THREE.Vector3().crossVectors(zAxis, xAxis).normalize();
      const mat = new THREE.Matrix4().makeBasis(xAxis, yAxis, zAxis);
      return new THREE.Quaternion().setFromRotationMatrix(mat);
    }
  }
  return new THREE.Quaternion();
}

function makeFloorGridTexture(rgba) {
  const canvas = document.createElement("canvas");
  canvas.width = 256;
  canvas.height = 256;
  const ctx = canvas.getContext("2d");

  const r = Math.round(Math.max(0, Math.min(1, rgba[0])) * 255);
  const g = Math.round(Math.max(0, Math.min(1, rgba[1])) * 255);
  const b = Math.round(Math.max(0, Math.min(1, rgba[2])) * 255);
  // Darken slightly so the simulation floor stays legible against bright UI/markers.
  const baseR = Math.round(r * 0.42);
  const baseG = Math.round(g * 0.46);
  const baseB = Math.round(b * 0.52);
  ctx.fillStyle = `rgb(${baseR}, ${baseG}, ${baseB})`;
  ctx.fillRect(0, 0, 256, 256);

  // Subtle sub-grid (every 0.5m when repeat scales 1 tile = 2m).
  ctx.strokeStyle = "rgba(203, 213, 225, 0.08)";
  ctx.lineWidth = 1;
  for (let i = 64; i < 256; i += 64) {
    ctx.beginPath();
    ctx.moveTo(i, 0);
    ctx.lineTo(i, 256);
    ctx.moveTo(0, i);
    ctx.lineTo(256, i);
    ctx.stroke();
  }

  // Major grid border.
  ctx.strokeStyle = "rgba(226, 232, 240, 0.22)";
  ctx.lineWidth = 2;
  ctx.strokeRect(0, 0, 256, 256);

  const texture = new THREE.CanvasTexture(canvas);
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 4;
  return texture;
}

function hasRobotJoint(bodyElem) {
  for (const child of bodyElem.children) {
    if (child.tagName === "freejoint" || child.tagName === "joint") {
      return true;
    }
  }
  return false;
}

function buildGeomNode(geomElem, angleUnit, floorMeshes, textures) {
  if ((geomElem.getAttribute("group") || "0") === "3") {
    return null;
  }

  const name = geomElem.getAttribute("name") || "";
  const type = (geomElem.getAttribute("type") || "sphere").toLowerCase();
  const size = parseNumbers(geomElem.getAttribute("size"), [1, 1, 1]);
  const rgba = parseNumbers(geomElem.getAttribute("rgba"), [0.65, 0.68, 0.72, 1.0]);
  const color = new THREE.Color(rgba[0], rgba[1], rgba[2]);
  const opacity = Number.isFinite(rgba[3]) ? Math.max(0.05, Math.min(1.0, rgba[3])) : 1.0;

  let pos = parseNumbers(geomElem.getAttribute("pos"), [0, 0, 0]);
  if (pos.length !== 3) pos = [0, 0, 0];
  let quat = parseElementQuaternion(geomElem, angleUnit);
  let effectiveSize = size;

  const fromtoAttr = geomElem.getAttribute("fromto");
  if (fromtoAttr && (type === "cylinder" || type === "capsule")) {
    const ft = parseNumbers(fromtoAttr);
    if (ft.length === 6) {
      const p0 = new THREE.Vector3(ft[0], ft[1], ft[2]);
      const p1 = new THREE.Vector3(ft[3], ft[4], ft[5]);
      const mid = p0.clone().add(p1).multiplyScalar(0.5);
      const dir = p1.clone().sub(p0);
      const length = dir.length();
      pos = [mid.x, mid.y, mid.z];
      if (length > 1e-8) {
        quat = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), dir.normalize());
      }
      const radius = size[0] || 0.1;
      effectiveSize = [radius, length * 0.5];
    }
  }

  let geometry = null;
  let isPlane = false;
  let isPerimeterWall = false;

  if (type === "plane") {
    const sx = effectiveSize[0] > 0 ? effectiveSize[0] : 80;
    const sy = effectiveSize[1] > 0 ? effectiveSize[1] : 80;
    geometry = new THREE.PlaneGeometry(sx * 2, sy * 2);
    isPlane = true;
  } else if (type === "box") {
    const hx = effectiveSize[0] ?? 0.5;
    const hy = effectiveSize[1] ?? hx;
    const hz = effectiveSize[2] ?? hy;
    geometry = new THREE.BoxGeometry(hx * 2, hy * 2, hz * 2);
    isPerimeterWall = WALL_NAMES.has(name) || (Math.min(hx, hy) <= 0.35 && hz >= 2.5);
  } else if (type === "cylinder") {
    const r = effectiveSize[0] ?? 0.5;
    const h = effectiveSize[1] ?? r;
    geometry = new THREE.CylinderGeometry(r, r, h * 2, 28);
    geometry.rotateX(Math.PI / 2);
  } else if (type === "capsule") {
    const r = effectiveSize[0] ?? 0.5;
    const h = effectiveSize[1] ?? r;
    geometry = new THREE.CapsuleGeometry(r, h * 2, 8, 24);
    geometry.rotateX(Math.PI / 2);
  } else if (type === "sphere") {
    const r = effectiveSize[0] ?? 0.5;
    geometry = new THREE.SphereGeometry(r, 24, 18);
  } else if (type === "ellipsoid") {
    const rx = effectiveSize[0] ?? 0.5;
    const ry = effectiveSize[1] ?? rx;
    const rz = effectiveSize[2] ?? ry;
    geometry = new THREE.SphereGeometry(1, 24, 18);
    geometry.scale(rx, ry, rz);
  } else {
    return null;
  }

  let material;
  if (isPlane) {
    const sx = effectiveSize[0] > 0 ? effectiveSize[0] : 80;
    const sy = effectiveSize[1] > 0 ? effectiveSize[1] : 80;
    const texture = makeFloorGridTexture(rgba);
    // Tile every 2 meters in world space.
    texture.repeat.set(Math.max(1, sx), Math.max(1, sy));
    textures.push(texture);
    material = new THREE.MeshStandardMaterial({
      map: texture,
      roughness: 0.9,
      metalness: 0.04,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: 2,
      polygonOffsetUnits: 2,
    });
  } else if (isPerimeterWall) {
    material = new THREE.MeshStandardMaterial({
      color,
      roughness: 0.55,
      metalness: 0.06,
      opacity: Math.min(opacity, 0.36),
      transparent: true,
      depthWrite: false,
      side: THREE.DoubleSide,
    });
  } else {
    material = new THREE.MeshStandardMaterial({
      color,
      roughness: 0.62,
      metalness: 0.08,
      opacity,
      transparent: opacity < 1,
    });
  }

  const mesh = new THREE.Mesh(geometry, material);
  mesh.name = name || type;
  mesh.position.set(pos[0], pos[1], pos[2]);
  mesh.quaternion.copy(quat);

  if (isPlane) {
    floorMeshes.push(mesh);
    return mesh;
  }

  const lum = 0.2126 * color.r + 0.7152 * color.g + 0.0722 * color.b;
  const edgeColor = isPerimeterWall ? 0x94a3b8 : (lum < 0.2 ? 0x64748b : 0x0f172a);
  const edges = new THREE.LineSegments(
    new THREE.EdgesGeometry(geometry, isPerimeterWall ? 15 : 28),
    new THREE.LineBasicMaterial({
      color: edgeColor,
      transparent: true,
      opacity: isPerimeterWall ? 0.55 : 0.34,
    }),
  );
  mesh.add(edges);
  return mesh;
}

export function buildMujocoScene(payload) {
  if (!payload || !payload.xml) return null;

  const parser = new DOMParser();
  const includes = payload.includes && typeof payload.includes === "object" ? payload.includes : {};
  const mujocoGroup = new THREE.Group();
  const floorMeshes = [];
  const textures = [];
  const visitedIncludes = new Set();
  let geomCount = 0;

  function parseXmlTree(xmlString, parentGroup, angleUnit) {
    const doc = parser.parseFromString(xmlString, "application/xml");
    if (doc.querySelector("parsererror")) {
      throw new Error("Invalid MuJoCo XML document");
    }
    const root = doc.documentElement;
    if (!root) return;

    const compiler = root.querySelector("compiler");
    let currentAngleUnit = angleUnit;
    if (compiler && compiler.getAttribute("angle")) {
      currentAngleUnit = compiler.getAttribute("angle").toLowerCase();
    }

    function walkChildren(container, targetGroup) {
      for (const child of container.children) {
        if (child.tagName === "include") {
          const file = child.getAttribute("file") || "";
          if (file && includes[file] && !visitedIncludes.has(file)) {
            visitedIncludes.add(file);
            parseXmlTree(includes[file], targetGroup, currentAngleUnit);
          }
        } else if (child.tagName === "body") {
          const bName = child.getAttribute("name") || "";
          if (SKIP_BODY_NAMES.has(bName) || hasRobotJoint(child)) {
            continue;
          }
          const bodyGroup = new THREE.Group();
          bodyGroup.name = bName;
          const bPos = parseNumbers(child.getAttribute("pos"), [0, 0, 0]);
          if (bPos.length === 3) {
            bodyGroup.position.set(bPos[0], bPos[1], bPos[2]);
          }
          bodyGroup.quaternion.copy(parseElementQuaternion(child, currentAngleUnit));
          targetGroup.add(bodyGroup);
          walkChildren(child, bodyGroup);
        } else if (child.tagName === "geom") {
          const mesh = buildGeomNode(child, currentAngleUnit, floorMeshes, textures);
          if (mesh) {
            targetGroup.add(mesh);
            geomCount += 1;
          }
        }
      }
    }

    if (root.tagName === "mujocoinclude") {
      walkChildren(root, parentGroup);
    } else if (root.tagName === "mujoco") {
      const worldbody = root.querySelector("worldbody");
      if (worldbody) {
        walkChildren(worldbody, parentGroup);
      }
    }
  }

  parseXmlTree(payload.xml, mujocoGroup, "degree");
  if (geomCount === 0) return null;

  const tf = payload.transform || {};
  const mapAlignGroup = new THREE.Group();
  mapAlignGroup.position.set(
    Number(tf.x) || 0,
    Number(tf.y) || 0,
    Number(tf.z) || 0,
  );
  mapAlignGroup.quaternion.copy(
    makeEulerQuaternion(Number(tf.roll) || 0, Number(tf.pitch) || 0, Number(tf.yaw) || 0),
  );
  mapAlignGroup.add(mujocoGroup);

  // Convert ROS map Z-up to Three.js Y-up: (x, y, z) -> (x, z, -y).
  const rootGroup = new THREE.Group();
  rootGroup.name = "mujocoSimScene";
  rootGroup.rotation.x = -Math.PI / 2;
  rootGroup.add(mapAlignGroup);

  function dispose() {
    rootGroup.traverse((obj) => {
      if (obj.geometry) obj.geometry.dispose();
      if (obj.material) {
        const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const mat of mats) {
          if (mat.map) mat.map.dispose();
          mat.dispose();
        }
      }
    });
    for (const tex of textures) {
      tex.dispose();
    }
  }

  return { group: rootGroup, floorMeshes, geomCount, dispose };
}
