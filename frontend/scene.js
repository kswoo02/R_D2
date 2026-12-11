// 랩퍼 3D 작업 공간. 두산 M0609 실제 메시 + URDF 관절 구조로 그리고,
// 목표 위치까지의 관절각은 역기구학(감쇠 최소제곱)으로 구해 팔이 실제처럼 움직이게 한다.
// 이 장면은 "현재 단계"를 따라 보여주는 시각화다. 로봇의 실제 관절값을 읽어 오는 것은 아니다.
import * as THREE from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const COLORS = { cuso4: "#2a66b8", methyl: "#e2572b" };
const NAMES = { cuso4: "황산구리", methyl: "메틸오렌지" };
const POUR_DEG = { "적게": 55, "보통": 75, "많이": 95 };
const POUR_LEVEL = { "적게": 0.016, "보통": 0.030, "많이": 0.046 };
const DOING = { pick: "집는 중", move_to_beaker: "비커로 이동 중", pour: "붓는 중", put_back: "되돌려 놓는 중",
                pick_beaker: "비커 집는 중", shake: "흔드는 중", place_beaker: "비커 내려놓는 중", home: "홈으로 복귀" };

// ---- 작업대 배치 (미터, z 위쪽, 로봇 베이스가 원점) ----
const BEAKER = new THREE.Vector3(0.0, 0.46, 0);
const BEAKER_H = 0.12, BEAKER_R = 0.055;
const SLOT = { cuso4: new THREE.Vector3(0.52, -0.12, 0.02), methyl: new THREE.Vector3(0.52, 0.06, 0.02),
               spare: new THREE.Vector3(0.52, 0.24, 0.02) };
const BOTTLE_HALF = 0.061;                  // 병 중심에서 마개 끝까지
const Z_TRAVEL = 0.32;                      // 병을 든 채 이동하는 TCP 높이
const HOME_Q = [0, 0, Math.PI / 2, 0, Math.PI / 2, 0];
const LIMITS = [[-3.1, 3.1], [-1.9, 1.9], [-2.6, 2.6], [-3.1, 3.1], [-2.0, 2.0], [-3.1, 3.1]];
const TOOL_LEN = 0.19;                      // 플랜지에서 그리퍼 끝(TCP)까지

// URDF(m0609.white.urdf)의 관절 원점/축. rpy 는 고정축 Rz·Ry·Rx → three 의 'ZYX' 순서.
const JOINTS = [
  { xyz: [0, 0, 0.1345], rpy: [0, 0, 0], meshes: ["1_0"] },
  { xyz: [0, 0.0062, 0], rpy: [0, -1.571, -1.571], meshes: ["2_0", "2_1", "2_2"] },
  { xyz: [0.411, 0, 0], rpy: [0, 0, 1.571], meshes: ["3_0"] },
  { xyz: [0, -0.368, 0], rpy: [1.571, 0, 0], meshes: ["4_0", "4_1"] },
  { xyz: [0, 0, 0], rpy: [-1.571, 0, 0], meshes: ["5_0"] },
  { xyz: [0, -0.121, 0], rpy: [1.571, 0, 0], meshes: ["6_0"] },
];

// 조명 없는 단색 재질. 입체감은 윤곽선과 격자로 준다.
const flat = (o) => new THREE.MeshBasicMaterial({ color: o.color, transparent: !!o.transparent, opacity: o.opacity ?? 1, side: o.side });
const EDGE = "#26373f";
function edge(mesh, angle = 30) {
  mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, angle), new THREE.LineBasicMaterial({ color: EDGE })));
}
const V = (x, y, z) => new THREE.Vector3(x, y, z);
const cylZ = (rt, rb, h, seg = 48, open = false) => new THREE.CylinderGeometry(rt, rb, h, seg, 1, open).rotateX(Math.PI / 2);
const ease = (u) => (u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2);

export function createBench(host) {
  const canvasBox = host.querySelector(".stage-canvas") || host;
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  canvasBox.append(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#e4eaed");
  const camera = new THREE.PerspectiveCamera(34, 2, 0.05, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(1.3, -0.9, 0.95);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0.2, 0.22, 0.2);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI / 2 - 0.06;
  controls.minDistance = 0.7; controls.maxDistance = 3.2;
  controls.update();


  // 작업대
  const table = new THREE.Mesh(new THREE.BoxGeometry(1.5, 1.2, 0.04),
    flat({ color: "#b4c2ca" }));
  table.position.set(0.25, 0.3, -0.02); scene.add(table);
  const grid = new THREE.GridHelper(1.5, 15, "#8fa1ab", "#c9d4da"); grid.rotation.x = Math.PI / 2; grid.position.set(0.25, 0.3, 0.0006); scene.add(grid);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(8, 8), flat({ color: "#e4eaed" }));
  floor.position.z = -0.04; scene.add(floor);

  // 용액 선반 (동쪽)
  const shelf = new THREE.Mesh(new THREE.BoxGeometry(0.17, 0.5, 0.02),
    flat({ color: "#f4f7f8" }));
  shelf.position.set(0.52, 0.06, 0.01); scene.add(shelf);
  for (const k of ["cuso4", "methyl", "spare"]) {
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.036, 0.042, 48),
      new THREE.MeshBasicMaterial({ color: "#5f7280", side: THREE.DoubleSide }));
    ring.position.set(SLOT[k].x, SLOT[k].y, 0.0215); scene.add(ring);
  }

  // 작업 반경 안전 테이프 (노란색) 와 비커 트레이
  const tape = new THREE.Mesh(new THREE.RingGeometry(0.205, 0.225, 96), new THREE.MeshBasicMaterial({ color: "#f2b705", side: THREE.DoubleSide }));
  tape.position.z = 0.0008; scene.add(tape);
  const tray = new THREE.Mesh(cylZ(0.085, 0.085, 0.006, 64), flat({ color: "#f4f7f8" }));
  tray.position.set(BEAKER.x, BEAKER.y, 0.003); scene.add(tray);

  // ---- 로봇 ----
  const root = new THREE.Group(); scene.add(root);
  const rot = [], statics = [];
  let parent = root;
  const loader = new ColladaLoader();
  const bodyMat = flat({ color: "#f7f9fa" });
  function addMesh(group, file) {
    loader.load(`robot/m0609/MF0609_${file}.dae`, (dae) => {
      dae.scene.scale.setScalar(0.001);
      dae.scene.traverse((o) => {
        if (!o.isMesh) return;
        const col = o.material.color ? o.material.color.clone() : new THREE.Color("#f1f3f2");
        o.material = flat({ color: col });
        edge(o, 28);
              });
      group.add(dae.scene);
    });
  }
  addMesh(root, "0_0");
  for (const j of JOINTS) {
    const frame = new THREE.Group();
    frame.position.set(...j.xyz);
    frame.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], "ZYX");
    parent.add(frame);
    const r = new THREE.Group(); frame.add(r);
    j.meshes.forEach((m) => addMesh(r, m));
    statics.push(frame); rot.push(r); parent = r;
  }

  // RG2 풍의 그리퍼 + TCP
  const tool = new THREE.Group(); tool.position.z = TOOL_LEN; rot[5].add(tool);
  const dark = flat({ color: "#46535b" });
  const grey = flat({ color: "#c9d2d7" });
  const mount = new THREE.Mesh(cylZ(0.038, 0.038, 0.022), grey); mount.position.z = 0.011;
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.055, 0.065), dark); body.position.z = 0.055;
  const fingers = [-1, 1].map((s) => {
    const f = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.03, 0.075), grey);
    return f;
  });
  rot[5].add(mount, body, ...fingers);
  let fingerX = 0.05, fingerTarget = 0.05;
  function placeFingers() {
    fingers[0].position.set(-fingerX, 0, TOOL_LEN - 0.045);
    fingers[1].position.set(fingerX, 0, TOOL_LEN - 0.045);
  }
  placeFingers();

  // ---- 병 / 비커 ----
  function makeBottle(key) {
    const g = new THREE.Group();
    const glass = flat({ color: COLORS[key], roughness: 0.15, metalness: 0,
                                                   transparent: true, opacity: 0.88, clearcoat: 0.6 });
    const bodyM = new THREE.Mesh(cylZ(0.03, 0.03, 0.08), glass); bodyM.position.z = -0.021;
    const neck = new THREE.Mesh(cylZ(0.0145, 0.0145, 0.03), glass); neck.position.z = 0.034;
    const cap = new THREE.Mesh(cylZ(0.0175, 0.0175, 0.014), dark); cap.position.z = 0.054;
    const label = new THREE.Mesh(cylZ(0.0306, 0.0306, 0.034), flat({ color: "#f7f9fa", roughness: 0.6 }));
    label.position.z = -0.021;
    [bodyM, neck, cap, label].forEach((m) => { g.add(m); });
    g.userData.radius = 0.03;
    return g;
  }
  const bottles = { cuso4: makeBottle("cuso4"), methyl: makeBottle("methyl") };
  scene.add(bottles.cuso4, bottles.methyl);

  const beaker = new THREE.Group(); scene.add(beaker);
  const glassMat = flat({ color: "#cfe8ee", roughness: 0.05, transparent: true, opacity: 0.38,
                                                    side: THREE.DoubleSide, clearcoat: 1 });
  const wall = new THREE.Mesh(cylZ(BEAKER_R, BEAKER_R, BEAKER_H, 56, true), glassMat);
  wall.position.z = BEAKER_H / 2;
  const bottom = new THREE.Mesh(cylZ(BEAKER_R, BEAKER_R, 0.004, 56), glassMat); bottom.position.z = 0.002;
  const rim = new THREE.Mesh(new THREE.TorusGeometry(BEAKER_R, 0.0028, 8, 56), flat({ color: "#5f7c84", roughness: 0.3 })); rim.position.z = BEAKER_H;
  beaker.add(wall, bottom, rim);
  [0.03, 0.06, 0.09].forEach((h) => {          // 눈금
    const tick = new THREE.Mesh(new THREE.TorusGeometry(BEAKER_R + 0.0004, 0.0007, 6, 56, Math.PI / 3), flat({ color: "#35505a" }));
    tick.position.z = h; tick.rotation.z = Math.PI * 0.62; beaker.add(tick);
  });
  beaker.userData.radius = BEAKER_R;
  const layers = ["cuso4", "methyl"].map((k) => {
    const m = new THREE.Mesh(cylZ(BEAKER_R - 0.004, BEAKER_R - 0.004, 1, 56),
      flat({ color: COLORS[k], roughness: 0.2, transparent: true, opacity: 0.9 }));
    m.visible = false; m.userData.noEdge = true; beaker.add(m); return m;
  });
  const stream = new THREE.Mesh(cylZ(0.004, 0.004, 1, 12), flat({ color: "#fff", transparent: true, opacity: 0.9 }));
  stream.visible = false; stream.userData.noEdge = true; scene.add(stream);

  const NO_EDGE = ["RingGeometry", "PlaneGeometry", "TorusGeometry"];
  scene.traverse((o) => { if (o.isMesh && !o.userData.noEdge && !NO_EDGE.includes(o.geometry.type)) edge(o); });

  // ---- 상태 ----
  const liq = { cuso4: { level: 0, target: 0 }, methyl: { level: 0, target: 0 }, mix: 0, mixTarget: 0 };
  let q = HOME_Q.slice();
  let holdObj = null, poured = 0, mixedDone = false;
  const queue = [];
  let play = null;
  let frozen = false;

  function setQ(vals) { for (let i = 0; i < 6; i++) rot[i].rotation.z = vals[i]; }
  setQ(q);

  // ---- 순기구학 / 역기구학 ----
  const tmpP = new THREE.Vector3(), tmpZ = new THREE.Vector3();
  function fk(vals) {
    setQ(vals); root.updateMatrixWorld(true);
    tool.getWorldPosition(tmpP);
    const e = tool.matrixWorld.elements; tmpZ.set(e[8], e[9], e[10]).normalize();
  }
  function err(vals, tp, tz) {
    fk(vals);
    return [tmpP.x - tp.x, tmpP.y - tp.y, tmpP.z - tp.z, 0.15 * (tmpZ.x - tz.x), 0.15 * (tmpZ.y - tz.y), 0.15 * (tmpZ.z - tz.z)];
  }
  function solve6(A, b) {
    const n = 6, M = A.map((r, i) => [...r, b[i]]);
    for (let c = 0; c < n; c++) {
      let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      for (let r = c + 1; r < n; r++) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
    }
    const x = new Array(n).fill(0);
    for (let r = n - 1; r >= 0; r--) { let s = M[r][n]; for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k]; x[r] = s / M[r][r]; }
    return x;
  }
  function ik(tp, tz, seed) {
    let cur = seed.slice();
    for (let it = 0; it < 90; it++) {
      const f = err(cur, tp, tz);
      if (Math.hypot(f[0], f[1], f[2]) < 4e-4 && Math.hypot(f[3], f[4], f[5]) < 1e-3) break;
      const J = [];
      for (let i = 0; i < 6; i++) {
        const t = cur.slice(); t[i] += 1e-4;
        const f2 = err(t, tp, tz);
        J.push(f2.map((v, k) => (v - f[k]) / 1e-4));      // J[i][k] = d f_k / d q_i
      }
      const A = [], b = [];
      for (let i = 0; i < 6; i++) {
        A.push([]);
        for (let j = 0; j < 6; j++) { let s = 0; for (let k = 0; k < 6; k++) s += J[i][k] * J[j][k]; A[i].push(s + (i === j ? 0.002 : 0)); }
        let g = 0; for (let k = 0; k < 6; k++) g += J[i][k] * f[k];
        b.push(-g - 0.002 * (cur[i] - seed[i]));
      }
      const dq = solve6(A, b);
      for (let i = 0; i < 6; i++) {
        const step = Math.max(-0.25, Math.min(0.25, dq[i]));
        cur[i] = Math.max(LIMITS[i][0], Math.min(LIMITS[i][1], cur[i] + step));
      }
    }
    return cur;
  }

  // ---- 동작 스크립트 ----
  // 한 구간: 현재 TCP 자세에서 (pos, zAxis) 까지 직선 이동. grip: 'open'|'close'. events: 구간 끝에 실행.
  const DOWN = V(0, 0, -1);
  let last = { pos: null, z: DOWN.clone(), q: HOME_Q.slice() };   // 큐에 쌓인 마지막 자세
  function tcpOf(vals) { fk(vals); return { pos: tmpP.clone(), z: tmpZ.clone() }; }
  function makeSeg(to, opts = {}) {
    const from = last, N = opts.wait ? 1 : Math.max(2, Math.round(from.pos.distanceTo(to.pos) / 0.05) + 2);
    const qs = [from.q];
    let seed = from.q;
    if (!opts.wait) {
      for (let i = 1; i <= N; i++) {
        const u = i / N;
        const p = from.pos.clone().lerp(to.pos, u), z = from.z.clone().lerp(to.z, u).normalize();
        seed = ik(p, z, seed); qs.push(seed);
      }
    } else qs.push(from.q);
    last = { pos: to.pos.clone(), z: to.z.clone(), q: qs[qs.length - 1] };
    return { qs, dur: opts.dur ?? Math.max(0.35, from.pos.distanceTo(to.pos) / 0.55), grip: opts.grip, events: opts.events || [], stream: opts.stream, shake: opts.shake };
  }
  const at = (x, y, z, zAxis) => ({ pos: V(x, y, z), z: zAxis || DOWN });

  function scriptFor(step) {
    const a = step.action, p = step.params, segs = [];
    const S = (to, o) => segs.push(makeSeg(to, o));
    const zc = SLOT.cuso4.z + BOTTLE_HALF;                      // 병 중심 높이
    if (a === "pick" || a === "put_back") {
      const s = SLOT[p.reagent];
      if (a === "pick") {
        S(at(s.x, s.y, Z_TRAVEL), { grip: "open" });
        S(at(s.x, s.y, zc), { grip: "open", dur: 0.55 });
        S(at(s.x, s.y, zc), { wait: true, grip: "close", dur: 0.4, events: [{ t: "attach", o: p.reagent }] });
        S(at(s.x, s.y, Z_TRAVEL));
      } else {
        S(at(s.x, s.y, Z_TRAVEL));
        S(at(s.x, s.y, zc + 0.002), { dur: 0.55 });
        S(at(s.x, s.y, zc + 0.002), { wait: true, grip: "open", dur: 0.4, events: [{ t: "detach", o: p.reagent, to: s }] });
        S(at(s.x, s.y, Z_TRAVEL), { grip: "open" });
      }
    } else if (a === "move_to_beaker") {
      S(at(BEAKER.x, BEAKER.y - 0.12, Z_TRAVEL));
      S(at(BEAKER.x, BEAKER.y - 0.06, 0.26));
    } else if (a === "pour") {
      const t = (POUR_DEG[p.amount] * Math.PI) / 180, neckZ = BEAKER_H + 0.055;
      const tcp = at(BEAKER.x, BEAKER.y - BOTTLE_HALF * Math.sin(t), neckZ - BOTTLE_HALF * Math.cos(t), V(0, -Math.sin(t), -Math.cos(t)));
      S(tcp, { dur: 0.9, events: [{ t: "pourStart", o: p.reagent, amount: p.amount }] });
      S(tcp, { wait: true, dur: 1.0, stream: p.reagent });
      S(at(BEAKER.x, BEAKER.y - 0.06, 0.26), { dur: 0.7, events: [{ t: "pourEnd" }] });
    } else if (a === "pick_beaker") {
      S(at(BEAKER.x, BEAKER.y, Z_TRAVEL), { grip: "open" });
      S(at(BEAKER.x, BEAKER.y, BEAKER_H / 2), { grip: "open", dur: 0.55 });
      S(at(BEAKER.x, BEAKER.y, BEAKER_H / 2), { wait: true, grip: "close", dur: 0.4, events: [{ t: "attach", o: "beaker" }] });
      S(at(BEAKER.x, BEAKER.y, Z_TRAVEL - 0.08));
    } else if (a === "shake") {
      S(at(BEAKER.x, BEAKER.y, 0.26), { dur: 0.4 });
      S(at(BEAKER.x, BEAKER.y, 0.26), { wait: true, dur: 1.6, shake: true, events: [{ t: "mix" }] });
    } else if (a === "place_beaker") {
      S(at(BEAKER.x, BEAKER.y, BEAKER_H / 2 + 0.002), { dur: 0.6 });
      S(at(BEAKER.x, BEAKER.y, BEAKER_H / 2 + 0.002), { wait: true, grip: "open", dur: 0.4, events: [{ t: "detach", o: "beaker", to: BEAKER }] });
      S(at(BEAKER.x, BEAKER.y, Z_TRAVEL), { grip: "open" });
    } else if (a === "home") {
      const h = tcpOf(HOME_Q);
      S({ pos: h.pos, z: h.z }, { dur: 1.1 });
      segs[segs.length - 1].qs[segs[segs.length - 1].qs.length - 1] = HOME_Q.slice();
      last.q = HOME_Q.slice();
    }
    return segs;
  }

  // ---- 이벤트 / 상태 ----
  function holdRadius(name) { return name === "beaker" ? BEAKER_R : bottles[name].userData.radius; }
  function objOf(name) { return name === "beaker" ? beaker : bottles[name]; }
  function runEvent(ev) {
    if (ev.t === "attach") { holdObj = ev.o; tool.attach(objOf(ev.o)); fingerTarget = holdRadius(ev.o) + 0.006; }
    else if (ev.t === "detach") {
      const o = objOf(ev.o); scene.attach(o); holdObj = null;
      o.position.set(ev.to.x, ev.to.y, ev.o === "beaker" ? 0 : ev.to.z + BOTTLE_HALF + 0.0); o.quaternion.identity();
      fingerTarget = 0.05;
    }
    else if (ev.t === "pourStart") { liq[ev.o].target = POUR_LEVEL[ev.amount]; poured++; }
    else if (ev.t === "mix") { liq.mixTarget = 1; mixedDone = true; }
  }

  function settle(upTo, steps) {
    // 화면 상태를 "upTo 단계가 시작하기 직전"으로 되돌린다 (초기화/새로고침/재시작).
    queue.length = 0; play = null; frozen = false; stream.visible = false;
    for (const k of ["cuso4", "methyl"]) { scene.attach(bottles[k]); bottles[k].position.copy(SLOT[k]).z += BOTTLE_HALF; bottles[k].quaternion.identity(); liq[k].level = liq[k].target = 0; }
    scene.attach(beaker); beaker.position.copy(BEAKER); beaker.quaternion.identity();
    liq.mix = liq.mixTarget = 0; poured = 0; mixedDone = false; holdObj = null;
    fingerTarget = fingerX = 0.05; placeFingers();
    q = HOME_Q.slice(); setQ(q);
    const h = tcpOf(HOME_Q); last = { pos: h.pos, z: h.z, q: HOME_Q.slice() };
    steps.slice(0, upTo).forEach((s) => { if (s.action === "pour") { liq[s.params.reagent].level = liq[s.params.reagent].target = POUR_LEVEL[s.params.amount]; poured++; } if (s.action === "shake") { liq.mix = liq.mixTarget = 1; mixedDone = true; } });
  }

  // ---- 라벨 (DOM) ----
  const labelBox = host.querySelector(".stage-labels");
  const mk = (cls) => { const d = document.createElement("div"); d.className = "tag " + cls; labelBox.append(d); return d; };
  const tagBeaker = mk("tag-beaker"), tagShelf = mk("tag-shelf"), tagCu = mk("tag-cu"), tagMo = mk("tag-mo"), tagSpare = mk("tag-spare");
  const tagAct = mk("tag-act");
  tagCu.textContent = NAMES.cuso4; tagMo.textContent = NAMES.methyl; 
  const proj = new THREE.Vector3();
  function place(el, world, dx = 0, dy = 0) {
    proj.copy(world).project(camera);
    const w = renderer.domElement.clientWidth, h = renderer.domElement.clientHeight;
    el.style.transform = `translate(${(proj.x * 0.5 + 0.5) * w + dx}px, ${(-proj.y * 0.5 + 0.5) * h + dy}px)`;
  }
  const wp = new THREE.Vector3();

  // ---- 프레임 루프 ----
  const clock = new THREE.Clock();
  let t0 = 0;
  function frame() {
    const dt = Math.min(clock.getDelta(), 0.05); t0 += dt;
    if (!frozen) {
      if (!play && queue.length) { play = { seg: queue.shift(), t: 0 }; if (play.seg.grip === "close") fingerTarget = fingerTarget; if (play.seg.grip === "open") fingerTarget = 0.05; if (play.seg.grip === "close" && !holdObj) fingerTarget = 0.03; }
      if (play) {
        play.t += dt;
        const u = Math.min(play.t / play.seg.dur, 1), e = ease(u), n = play.seg.qs.length - 1, f = e * n;
        const i = Math.min(Math.floor(f), n - 1), w = f - i;
        q = play.seg.qs[i].map((v, k) => v + (play.seg.qs[i + 1][k] - v) * w);
        if (play.seg.shake) { q = q.slice(); q[0] += Math.sin(play.t * 22) * 0.06; q[5] += Math.sin(play.t * 22) * 0.1; }
        setQ(q);
        stream.visible = !!play.seg.stream && u > 0.08;
        if (u >= 1) { play.seg.events.forEach(runEvent); if (!play.seg.stream) stream.visible = false; play = null; }
      }
    }
    fingerX += (fingerTarget - fingerX) * Math.min(1, dt * 12); placeFingers();

    // 액체 수위 / 혼합색
    for (const k of ["cuso4", "methyl"]) liq[k].level += (liq[k].target - liq[k].level) * Math.min(1, dt * 2.2);
    liq.mix += (liq.mixTarget - liq.mix) * Math.min(1, dt * 1.6);
    let base = 0.004;
    const mixCol = new THREE.Color("#8a5f86");
    ["cuso4", "methyl"].forEach((k, i) => {
      const h = liq[k].level, m = layers[i];
      m.visible = h > 0.0008;
      m.scale.z = Math.max(h, 0.0001); m.position.z = base + h / 2; base += h;
      m.material.color.set(COLORS[k]).lerp(mixCol, liq.mix);
    });
    // 쏟아지는 액체
    if (stream.visible && play && play.seg.stream) {
      beaker.updateMatrixWorld(true);
      const neck = new THREE.Vector3(0, 0, BOTTLE_HALF + 0.004).applyMatrix4(bottles[play.seg.stream].matrixWorld);
      const surface = BEAKER.z + 0.004 + liq.cuso4.level + liq.methyl.level;
      const len = Math.max(neck.z - surface, 0.01);
      stream.scale.z = len; stream.position.set(neck.x, neck.y, surface + len / 2);
      stream.material.color.set(COLORS[play.seg.stream]);
    }

    controls.update();
    renderer.render(scene, camera);

    // 라벨 위치
    bottles.cuso4.getWorldPosition(wp); place(tagCu, wp.clone().add(V(0, 0, 0.075)));
    bottles.methyl.getWorldPosition(wp); place(tagMo, wp.clone().add(V(0, 0, 0.075)));
    beaker.getWorldPosition(wp); place(tagBeaker, V(wp.x, wp.y, 0), 0, 8);
    tool.getWorldPosition(wp); place(tagAct, wp, 22, -26);
    tagCu.style.opacity = holdObj === "cuso4" ? 0 : 1; tagMo.style.opacity = holdObj === "methyl" ? 0 : 1;
    requestAnimationFrame(frame);
  }

  function resize() {
    const w = canvasBox.clientWidth, h = canvasBox.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(canvasBox); resize();
  requestAnimationFrame(frame);

  // ---- 서버 상태 반영 ----
  let lastCurrent = -2, prevIdle0 = false, prevState = "", first = true;
  settle(0, []);                                  // 서버 상태를 받기 전에도 물건을 제자리에 둔다
  function update(snap) {
    if (first) { first = false; settle(snap.current >= 0 ? snap.current : snap.done, snap.steps); }
    const idle0 = snap.current < 0 && snap.done === 0;
    if (idle0 && !prevIdle0) settle(0, snap.steps);
    if (snap.state === "estop") { frozen = true; stream.visible = false; queue.length = 0; play = null; }
    else if (prevState === "estop") settle(0, snap.steps);
    if (snap.current !== lastCurrent && snap.current >= 0) {
      if (lastCurrent === -2 && snap.current > 0) settle(snap.current, snap.steps);   // 실행 중 새로고침
      scriptFor(snap.steps[snap.current]).forEach((s) => queue.push(s));
    }
    lastCurrent = snap.current; prevIdle0 = idle0; prevState = snap.state;

    const cur = snap.current >= 0 ? snap.steps[snap.current] : null;
    tagAct.textContent = !cur ? "" : snap.state === "estop" ? "정지" : DOING[cur.action] + (cur.params.amount ? ` · ${cur.params.amount}` : "");
    const nLayers = (liq.cuso4.target > 0 ? 1 : 0) + (liq.methyl.target > 0 ? 1 : 0);
    tagBeaker.textContent = `로봇 앞 비커 · ${nLayers === 0 ? "비어 있음" : mixedDone ? "혼합 완료" : nLayers === 1 ? "용액 1종 담김" : "용액 2종 담김"}`;
  }

  // 디버깅용 (콘솔에서 확인)
  window.__bench = { fk: (v) => { fk(v); return { pos: tmpP.toArray(), z: tmpZ.toArray() }; }, ik, camera, controls, HOME_Q };
  return { update };
}
