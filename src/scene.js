import * as T from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { pose, nearest } from "./sweep.js";
import visuals from "../examples/openarm/visuals.json";
import { interpolate } from "./io.js";

const vec = (a) => new T.Vector3(...a);
const decode = (s, Type) =>
  new Type(Uint8Array.from(atob(s), (c) => c.charCodeAt(0)).buffer);
const material = (color, opts = {}) =>
  new T.MeshStandardMaterial({
    color,
    metalness: 0.22,
    roughness: 0.62,
    side: T.DoubleSide,
    ...opts,
  });

function capsule({ a, b, r }, mat) {
  const axis = vec(b).sub(vec(a)),
    span = axis.length();
  const g =
    span < 1e-8
      ? new T.SphereGeometry(r, 20, 14)
      : new T.CapsuleGeometry(r, span, 7, 22);
  const mesh = new T.Mesh(g, mat);
  mesh.position.copy(vec(a).lerp(vec(b), 0.5));
  if (span >= 1e-8)
    mesh.quaternion.setFromUnitVectors(
      new T.Vector3(0, 1, 0),
      axis.normalize(),
    );
  return mesh;
}
function dispose(group) {
  group.traverse((o) => {
    o.geometry?.dispose();
    o.material?.dispose();
  });
  group.clear();
}
function robot(model, real) {
  const root = new T.Group(),
    links = new Map();
  function group(key) {
    if (!links.has(key)) {
      const o = new T.Group();
      o.matrixAutoUpdate = false;
      root.add(o);
      links.set(key, o);
    }
    return links.get(key);
  }
  const shapes = [],
    guards = [];
  if (real) {
    for (const { link, shape, matrix } of visuals.links) {
      for (const data of visuals.geometry[shape]) {
        const g = new T.BufferGeometry();
        g.setAttribute(
          "position",
          new T.BufferAttribute(decode(data.vertices, Float32Array), 3),
        );
        g.setIndex(new T.BufferAttribute(decode(data.indices, Uint16Array), 1));
        g.computeVertexNormals();
        const dark = data.tone < 100;
        const mat = material(dark ? 0xb3c5d4 : 0x374c60, {
          metalness: dark ? 0.32 : 0.6,
        });
        const m = new T.Mesh(g, mat);
        m.applyMatrix4(new T.Matrix4().fromArray(matrix));
        group(link).add(m);
        shapes.push({ link, m });
      }
    }
  }
  for (const b of model.spec.bodies) {
    const mat = real
      ? material(0x58cced, {
          transparent: true,
          opacity: 0.22,
          depthWrite: false,
        })
      : material(0xa6bed3);
    const m = capsule(b, mat);
    group(b.link).add(m);
    if (real) guards.push({ link: b.link, m });
    else shapes.push({ link: b.link, m });
  }
  function move(q, selected, color, proxy) {
    const tf = pose(model, q).transforms;
    for (const [link, obj] of links) {
      obj.matrix.fromArray(tf.get(link));
      obj.matrixWorldNeedsUpdate = true;
    }
    for (const { link, m } of shapes) {
      m.material.emissive.setHex(selected?.includes(link) ? color : 0);
      m.material.emissiveIntensity = 0.54;
    }
    for (const { link, m } of guards) {
      m.visible = proxy;
      m.material.color.setHex(selected?.includes(link) ? color : 0x5ed5f8);
    }
  }
  return { root, move };
}

function trajectory(model, frames, color) {
  const g = new T.Group();
  const movingKeys = model.spec.joints.filter((j) => j.type !== "fixed");
  const names =
    model.names.includes("openarm_left_joint7") &&
    model.names.includes("openarm_right_joint7")
      ? ["openarm_left_ee_base_link", "openarm_right_ee_base_link"]
      : movingKeys.slice(-1).map((j) => j.child);
  const pts = names.map(() => []);
  for (let i = 0; i <= 72; i++) {
    const t = frames[0].t + ((frames.at(-1).t - frames[0].t) * i) / 72;
    const tf = pose(model, interpolate(frames, t)).transforms;
    names.forEach((n, k) => {
      const el = tf.get(n);
      if (el) pts[k].push(vec(el.slice(12, 15)));
    });
  }
  for (const path of pts) {
    if (path.length < 2 || path.every((v) => v.distanceTo(path[0]) < 0.0001))
      continue;
    const line = new T.Line(
      new T.BufferGeometry().setFromPoints(path),
      new T.LineBasicMaterial({ color, transparent: true, opacity: 0.95 }),
    );
    g.add(line);
    for (const pos of [path[0], path.at(-1)]) {
      const m = new T.Mesh(
        new T.SphereGeometry(0.005, 10, 8),
        new T.MeshBasicMaterial({ color }),
      );
      m.position.copy(pos);
      g.add(m);
    }
  }
  return g;
}

function panel(canvas, color) {
  const renderer = new T.WebGLRenderer({
    canvas,
    antialias: true,
    alpha: true,
    powerPreference: "low-power",
    preserveDrawingBuffer: true,
  });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
  const scene = new T.Scene(),
    camera = new T.PerspectiveCamera(34, 1, 0.002, 100);
  camera.up.set(0, 0, 1);
  scene.add(new T.HemisphereLight(0xf1f7ff, 0xaecbfd, 1.75));
  for (const [x, y, z, shade, power] of [
    [4, 4, 7, 0xfff7e9, 2.7],
    [-2, -4, 2, 0x99dfff, 3.5],
    [0, -3, 1, 0xcbdaff, 0.65],
  ]) {
    const l = new T.DirectionalLight(shade, power);
    l.position.set(x, y, z);
    scene.add(l);
  }
  const grid = new T.GridHelper(4, 40, 0x466680, 0x30465c);
  grid.rotateX(Math.PI / 2);
  grid.material.transparent = true;
  grid.material.opacity = 0.59;
  scene.add(grid);
  const content = new T.Group();
  scene.add(content);
  const controls = new OrbitControls(camera, canvas);
  controls.enablePan = false;
  controls.minDistance = 0.03;
  controls.maxDistance = 50;
  controls.maxPolarAngle = Math.PI * 0.94;
  const orb = new T.Mesh(
    new T.SphereGeometry(0.016, 24, 16),
    new T.MeshBasicMaterial({ color, depthTest: false }),
  );
  const halo = new T.Mesh(
    new T.RingGeometry(0.025, 0.029, 48),
    new T.MeshBasicMaterial({
      color,
      side: T.DoubleSide,
      depthTest: false,
      transparent: true,
      opacity: 0.95,
    }),
  );
  orb.renderOrder = 7;
  halo.renderOrder = 8;
  scene.add(orb, halo);
  let rig, trail, model, real;
  function set(m, frames, isDemo, reference) {
    model = m;
    real = isDemo;
    dispose(content);
    rig = robot(model, real);
    trail = trajectory(model, frames, color);
    if (reference) {
      const original = trajectory(model, reference, 0xd2e6fd);
      original.traverse((o) => {
        if (o.material) {
          o.material.transparent = true;
          o.material.opacity = 0.65;
        }
      });
      trail.add(original);
    }
    content.add(rig.root, trail);
  }
  function reset(center, distance, direction) {
    camera.near = Math.max(0.0001, distance / 1000);
    camera.far = distance * 100;
    camera.position.copy(center).addScaledVector(direction, distance);
    grid.scale.setScalar(distance / 1.85);
    controls.target.copy(center);
    controls.minDistance = distance * 0.15;
    controls.maxDistance = distance * 10;
    controls.update();
  }
  function render() {
    const w = canvas.clientWidth,
      h = canvas.clientHeight;
    if (w < 2 || h < 2) return;
    const ratio = renderer.getPixelRatio();
    if (
      canvas.width !== Math.floor(w * ratio) ||
      canvas.height !== Math.floor(h * ratio)
    ) {
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    }
    camera.updateProjectionMatrix();
    halo.quaternion.copy(camera.quaternion);
    renderer.render(scene, camera);
  }
  function draw(q, margin, proxy, trails, emphasis) {
    const d = nearest(model, q);
    const hit = d.gap <= margin;
    const pair = hit ? d.pair : emphasis;
    const shade = hit ? 0xff482b : color;
    rig.move(q, pair, shade, proxy);
    trail.visible = trails;
    orb.visible = halo.visible = !!(hit && d.points);
    if (orb.visible) {
      orb.position.copy(vec(d.points[0])).lerp(vec(d.points[1]), 0.5);
      halo.position.copy(orb.position);
      orb.material.color.setHex(shade);
      halo.material.color.setHex(shade);
    }
    render();
    return d;
  }
  return { controls, render, camera, set, draw, reset };
}

export function scene(left, right) {
  const a = panel(left, 0xfa805c),
    b = panel(right, 0x31e1ad);
  let locked = false,
    center = new T.Vector3(),
    distance = 2,
    dir = vec([1, 0.65, 0.55]).normalize();
  function sync(from, to) {
    if (locked) return;
    locked = true;
    to.camera.position.copy(from.camera.position);
    to.controls.target.copy(from.controls.target);
    to.controls.update();
    from.render();
    to.render();
    locked = false;
  }
  a.controls.addEventListener("change", () => sync(a, b));
  b.controls.addEventListener("change", () => sync(b, a));
  const resizer = new ResizeObserver(() => {
    a.render();
    b.render();
  });
  resizer.observe(left);
  resizer.observe(right);
  function reset() {
    locked = true;
    for (const p of [a, b]) p.reset(center, distance, dir);
    locked = false;
    a.render();
    b.render();
  }
  function set(model, frames, patched, real, view, reference) {
    a.set(model, frames, real, reference);
    b.set(model, patched ?? frames, real, reference);
    if (real) {
      center = new T.Vector3(0.13, 0, view === "video" ? 0.615 : 0.44);
      dir = vec(
        view === "torso" ? [0.78, 1, 0.45] : [1, 0.45, 0.55],
      ).normalize();
      distance =
        (view === "video" ? 2.83 : 1.82) * (left.clientWidth < 320 ? 1.22 : 1);
    } else {
      const box = new T.Box3();
      const begin = frames[0].t,
        end = frames.at(-1).t;
      for (let i = 0; i <= 16; i++) {
        for (const p of pose(
          model,
          interpolate(frames, begin + ((end - begin) * i) / 16),
        ).bodies) {
          for (const v of [p.a, p.b])
            box
              .expandByPoint(vec(v).addScalar(p.r))
              .expandByPoint(vec(v).addScalar(-p.r));
        }
      }
      center = box.getCenter(new T.Vector3());
      distance = Math.max(0.1, box.getSize(new T.Vector3()).length() * 1.8);
      dir = vec([1, 0.7, 0.7]).normalize();
    }
    reset();
  }
  return {
    set,
    reset,
    focus(points) {
      const target = vec(points[0]).lerp(vec(points[1]), 0.5);
      locked = true;
      for (const p of [a, b]) p.reset(target, distance * 0.5, dir);
      locked = false;
      a.render();
      b.render();
    },
    draw(q0, q1, margin, proxy, trails, pair) {
      return [
        a.draw(q0, margin, proxy, trails, null),
        b.draw(q1, margin, proxy, trails, pair),
      ];
    },
  };
}
