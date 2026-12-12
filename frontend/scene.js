// 랩퍼 3D 작업 공간. 두산 M0609 실제 메시 + URDF 관절 구조로 그리고,
// 목표 위치까지의 관절각은 역기구학(감쇠 최소제곱)으로 구해 팔이 실제처럼 움직이게 한다.
// 이 장면은 "현재 단계"를 따라 보여주는 시각화다. 로봇의 실제 관절값을 읽어 오는 것은 아니다.
import * as THREE from "three";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";

const COLORS = { cuso4: "#2563eb", methyl: "#f0641e" };
const ROBOT_COLOR = "#f1f4f6";                          // 팔 링크와 그리퍼를 한 색으로 통일 (dae 파일 색은 링크마다 달랐다)
const NAMES = { cuso4: "황산구리", methyl: "메틸오렌지" };
const POUR_DEG = { "적게": 55, "보통": 75, "많이": 95 };
const POUR_LEVEL = { "적게": 0.016, "보통": 0.030, "많이": 0.046 };
const DOING = { pick: "집는 중", move_to_beaker: "비커로 이동 중", pour: "붓는 중", put_back: "되돌려 놓는 중",
                pick_beaker: "비커 집는 중", shake: "흔드는 중", place_beaker: "비커 내려놓는 중", home: "홈으로 복귀" };

// ---- 작업대 배치 (미터, z 위쪽, 로봇 베이스가 원점) ----
const BEAKER = new THREE.Vector3(0.0, 0.46, 0);
const BEAKER_H = 0.12, BEAKER_R = 0.055;
// 맵 좌표는 labter/grid_coordinates.json (15cm 격자, mm, 베이스 기준). 백엔드가 /api/grid 로 내준다.
// 행,열 = "0,0" (slot_move 1번), "0,1", "1,3" (lid_open 통). 파일이 바뀌면 새로고침만으로 따라온다.
const GRID = await fetch("/api/grid").then((r) => (r.ok ? r.json() : null)).catch(() => null);
if (!GRID) console.error("격자 좌표(/api/grid)를 읽지 못했다. 맵의 통 위치가 기본값으로 그려진다.");
// 읽지 못했을 때의 기본값: 위 파일의 실측 기준 좌표(통 0,0 / 통 1,3 / 뚜껑 1,3)와 0,1 = 0,0 에서 y -150
const FALLBACK = { bottle: { "0,0": { x: 717.55, y: 221.38, z: 104.7 }, "0,1": { x: 717.55, y: 71.38, z: 104.7 }, "1,3": { x: 570.68, y: -225.13, z: 100.93 } },
                   lid: { "1,3": { x: 576.73, y: -219.56, z: 204.26 } } };
const cellOf = (kind, key) => (GRID && GRID[kind] && GRID[kind][key]) || FALLBACK[kind === "통_옆으로_잡기" ? "bottle" : "lid"][key];
const bottle00 = cellOf("통_옆으로_잡기", "0,0"), bottle01 = cellOf("통_옆으로_잡기", "0,1");
const bottle13 = cellOf("통_옆으로_잡기", "1,3"), lid13 = cellOf("뚜껑_위에서_잡기", "1,3");
const SLOT_Z = 0;                                                // 바닥에 둔다 (선반 높이는 코드에 없다)
const SLOT = { cuso4: new THREE.Vector3(bottle00.x / 1000, bottle00.y / 1000, SLOT_Z), methyl: new THREE.Vector3(bottle01.x / 1000, bottle01.y / 1000, SLOT_Z) };
const ANSWER = new THREE.Vector3(bottle13.x / 1000, bottle13.y / 1000, SLOT_Z);   // 1,3 칸
const BOTTLE_HALF = 0.061;                  // 병 중심에서 마개 끝까지
const Z_TRAVEL = 0.32;                      // 병을 든 채 이동하는 TCP 높이
const HOME_Q = [0, 0, Math.PI / 2, 0, Math.PI / 2, 0];
const LIMITS = [[-3.1, 3.1], [-1.9, 1.9], [-2.6, 2.6], [-3.1, 3.1], [-2.0, 2.0], [-3.1, 3.1]];
const TOOL_LEN = 0.205;                     // 플랜지에서 TCP 까지. slot_move.py 의 PICK_J/PICK_X 짝으로 계산(잔차 2.5mm 이하)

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
// 로봇 전용 윤곽선: 조명을 없앤 단색 면에서 링크 모양이 보이도록 꺾이는 모서리에 어두운 선을 긋는다
// 로봇 재질 하나를 모든 부품이 공유한다 (아래 matcap 설명 참고)
const ROBOT_MAT = (() => {
  // matcap: 음영이 "보는 방향" 기준으로만 정해져 조명이 없어도 둥근 입체감이 있고, 부품마다 색이 달라지지 않는다
  const cv = document.createElement("canvas"); cv.width = cv.height = 128; const g = cv.getContext("2d");
  const gr = g.createRadialGradient(46, 40, 6, 64, 64, 66); gr.addColorStop(0, "#ffffff"); gr.addColorStop(0.55, "#d9dde0"); gr.addColorStop(1, "#8f979d");
  g.fillStyle = gr; g.fillRect(0, 0, 128, 128);
  const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace;
  return new THREE.MeshMatcapMaterial({ color: ROBOT_COLOR, matcap: t, side: THREE.DoubleSide });
})();
const ROBOT_EDGE = new THREE.LineBasicMaterial({ color: "#3b4a54" });
function robotEdge(mesh, deg = 28) { mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(mesh.geometry, deg), ROBOT_EDGE)); }
function edge() { /* 사실적인 표현: 만화 같은 윤곽선은 그리지 않는다 */ }
const V = (x, y, z) => new THREE.Vector3(x, y, z);
const cylZ = (rt, rb, h, seg = 48, open = false) => new THREE.CylinderGeometry(rt, rb, h, seg, 1, open).rotateX(Math.PI / 2);
const ease = (u) => (u < 0.5 ? 4 * u * u * u : 1 - Math.pow(-2 * u + 2, 3) / 2);

// 확인용: 주소에 ?pose=0,0,90,0,90,0 (도) 를 붙이면 실제 값 대신 그 자세로 고정해서 그린다.
const POSE_DEBUG = (() => { const p = new URLSearchParams(location.search).get("pose"); const v = p && p.split(",").map(Number); return v && v.length === 6 && v.every(Number.isFinite) ? v.map((d) => d * Math.PI / 180) : null; })();

export function createBench(host) {
  const canvasBox = host.querySelector(".stage-canvas") || host;
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = false;   // 그림자는 쓰지 않는다
   renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  canvasBox.append(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#d6e0e8");      // 실험실 배경: 벽 없이 하나의 밝은 회청색
  scene.fog = new THREE.Fog("#d6e0e8", 2.6, 5.2);            // 바닥이 멀어지면 배경색으로 녹아 가장자리 선이 안 보인다
  // 로봇 몸체만 조명을 받는다(나머지는 단색). 관절 경계와 둥근 면이 구분되게 한다.
  // 반구 조명의 "하늘" 방향은 기본이 +Y 다. 이 장면은 Z 가 위라서 +Z 로 맞춘다 (안 맞추면 옆/아래면이 엉뚱하게 칠해진다)
  // 조명은 쓰지 않는다. 모든 재질이 자기 색 그대로 보인다 (로봇은 matcap, 나머지는 아래에서 단색으로 바꾼다)
  const pmrem = new THREE.PMREMGenerator(renderer);       // 유리와 로봇 표면에 비치는 부드러운 실내 반사광
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture; scene.environmentIntensity = 0;
  const camera = new THREE.PerspectiveCamera(34, 2, 0.05, 20);
  camera.up.set(0, 0, 1);
  camera.position.set(1.7, -1.25, 0.9);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0.4, 0.1, 0.22);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI / 2 - 0.06;
  controls.minDistance = 0.7; controls.maxDistance = 3.2;
  controls.update();


  // 작업대
  const table = new THREE.Mesh(new THREE.BoxGeometry(1.5, 1.2, 0.04),
    flat({ color: "#b4c2ca" }));
  table.visible = false;                          // 작업대 크기는 코드에 없다
  // 바닥: 실험실 작업대. 어두운 에폭시 상판 + 금속 테두리 (윗면 z=-0.001)
  const benchTop = new THREE.Mesh(new THREE.BoxGeometry(1.75, 1.4, 0.03), flat({ color: "#aab4bd" }));
  benchTop.position.set(0.125, 0.25, -0.016); benchTop.castShadow = true; scene.add(benchTop);
  // ---- 맵 꾸밈: 하늘색 발광 테두리, 로봇 아래 빛 번짐, 바닥 헤일로, 작업 반경 호 (M0609 사양 반경 0.9m) ----
  const SKY = "#4cc9f0";
  const glowTex = (inner, outer) => {
    const cv = document.createElement("canvas"); cv.width = cv.height = 256;
    const g = cv.getContext("2d"), gr = g.createRadialGradient(128, 128, 0, 128, 128, 128);
    gr.addColorStop(0, inner); gr.addColorStop(1, outer); g.fillStyle = gr; g.fillRect(0, 0, 256, 256);
    const t = new THREE.CanvasTexture(cv); t.colorSpace = THREE.SRGBColorSpace; return t;
  };
  const glowPlane = (size, tex, x, y, z) => {
    const m = new THREE.Mesh(new THREE.PlaneGeometry(size, size), new THREE.MeshBasicMaterial({ map: tex, transparent: true, depthWrite: false }));
    m.position.set(x, y, z); m.renderOrder = 1; scene.add(m);
  };
  // 상판 윗면: 반사 없는 균일한 무광 단색
  { const top = new THREE.Mesh(new THREE.PlaneGeometry(1.75, 1.4), new THREE.MeshBasicMaterial({ color: "#2a3238", toneMapped: false }));
    top.position.set(0.125, 0.25, 0.0004); scene.add(top);
    const sh = new THREE.Mesh(new THREE.PlaneGeometry(1.75, 1.4), new THREE.ShadowMaterial({ opacity: 0.5 }));   // 빛 번짐 없이 그림자만
    sh.position.set(0.125, 0.25, 0.0008); sh.receiveShadow = true; scene.add(sh); }
  const glassMatReal = () => new THREE.MeshPhysicalMaterial({ color: "#e4f4f8", metalness: 0, roughness: 0.04, transparent: true, opacity: 0.3,
    clearcoat: 0, side: THREE.DoubleSide, depthWrite: false });
  const BX0 = -0.75, BX1 = 1.0, BY0 = -0.45, BY1 = 0.95, EZ = 0.002, ET = 0.007;               // 상판 범위(위 BoxGeometry 와 같음)
  const glowEdge = flat({ color: "#c3cbd2" });
  for (const [w, d, x, y] of [[BX1 - BX0, ET, (BX0 + BX1) / 2, BY0], [BX1 - BX0, ET, (BX0 + BX1) / 2, BY1], [ET, BY1 - BY0, BX0, (BY0 + BY1) / 2], [ET, BY1 - BY0, BX1, (BY0 + BY1) / 2]]) {
    const e = new THREE.Mesh(new THREE.BoxGeometry(w, d, 0.004), glowEdge); e.position.set(x, y, EZ); scene.add(e);
  }
  const plate = benchTop;
  // 실험실 방: 바닥(밝은 에폭시), 작업대 다리, 안쪽 벽 두 면과 초록 띠
  const FLOOR_Z = -0.85;
  // 바닥 타일: 아주 옅은 줄눈 (60cm 간격). 멀어지면 안개에 녹아 사라진다
  const tileCv = document.createElement("canvas"); tileCv.width = tileCv.height = 256;
  { const g = tileCv.getContext("2d"); g.fillStyle = "#d1dbe3"; g.fillRect(0, 0, 256, 256); g.fillStyle = "#bfcbd6"; g.fillRect(0, 0, 256, 3); g.fillRect(0, 0, 3, 256); }
  const tileTex = new THREE.CanvasTexture(tileCv); tileTex.colorSpace = THREE.SRGBColorSpace;
  tileTex.wrapS = tileTex.wrapT = THREE.RepeatWrapping; tileTex.repeat.set(20, 20); tileTex.anisotropy = renderer.capabilities.getMaxAnisotropy();
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.MeshBasicMaterial({ map: tileTex }));
  floor.position.z = FLOOR_Z; scene.add(floor);
  const floorShadow = new THREE.Mesh(new THREE.PlaneGeometry(12, 12), new THREE.ShadowMaterial({ opacity: 0.28 }));
  floorShadow.position.z = FLOOR_Z + 0.001; floorShadow.receiveShadow = true; scene.add(floorShadow);
  // 바닥 안전선: 작업대 둘레의 노란 테이프 사각형
  { const tapeMat = new THREE.MeshBasicMaterial({ color: "#f2b705" }), X0 = -0.87, X1 = 1.12, Y0 = -0.57, Y1 = 1.07, T = 0.05;
    for (const [w, d, x, y] of [[X1 - X0, T, (X0 + X1) / 2, Y0], [X1 - X0, T, (X0 + X1) / 2, Y1], [T, Y1 - Y0, X0, (Y0 + Y1) / 2], [T, Y1 - Y0, X1, (Y0 + Y1) / 2]]) {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(w, d), tapeMat); m.position.set(x, y, FLOOR_Z + 0.002); scene.add(m);
    } }
  // 작업대 다리: 가는 금속 기둥 네 개
  const legMat = new THREE.MeshStandardMaterial({ color: "#8e9aa5", roughness: 0.6, metalness: 0.3 });
  for (const [lx, ly] of [[-0.68, -0.38], [0.93, -0.38], [-0.68, 0.88], [0.93, 0.88]]) {
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.05, 0.82), legMat);
    leg.position.set(lx, ly, -0.03 - 0.41); leg.castShadow = true; scene.add(leg);
  }
  // 실험 소품: 작업 칸에서 떨어진 안쪽 모서리에 삼각 플라스크, 비커, 시험관 꽂이
  const labGlass = () => glassMatReal();
  const lathe = (pts) => new THREE.LatheGeometry(pts.map(([r, h]) => new THREE.Vector2(r, h)), 40).rotateX(Math.PI / 2);
  const liquidMat = (c) => new THREE.MeshStandardMaterial({ color: c, roughness: 0.15, transparent: true, opacity: 0.9 });
  function flask(x, y, c) {
    const f = new THREE.Mesh(lathe([[0.0, 0], [0.05, 0], [0.052, 0.004], [0.03, 0.09], [0.017, 0.12], [0.017, 0.16], [0.021, 0.163]]), labGlass()); f.position.set(x, y, 0);
    const l = new THREE.Mesh(lathe([[0.0, 0.004], [0.047, 0.004], [0.031, 0.06], [0.0, 0.06]]), liquidMat(c)); l.position.set(x, y, 0);
    l.castShadow = true; scene.add(f, l);
  }
  function beakerProp(x, y, c) {
    const w = new THREE.Mesh(cylZ(0.035, 0.035, 0.09, 32, true), labGlass()); w.position.set(x, y, 0.045);
    const bt = new THREE.Mesh(cylZ(0.035, 0.035, 0.003, 32), labGlass()); bt.position.set(x, y, 0.0015);
    const l = new THREE.Mesh(cylZ(0.033, 0.033, 0.04, 32), liquidMat(c)); l.position.set(x, y, 0.022);
    l.castShadow = true; scene.add(w, bt, l);
  }
  flask(0.93, 0.89, "#7ec8e3"); flask(0.86, 0.9, "#e8a05a"); beakerProp(0.93, 0.79, "#9ad1a0");
  { // 시험관 꽂이
    const rack = new THREE.Group(), wood = new THREE.MeshStandardMaterial({ color: "#c9d1d8", roughness: 0.7 });
    const bar = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.05, 0.012), wood); bar.position.z = 0.07; rack.add(bar);
    for (const sx of [-0.09, 0.09]) { const lg = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.05, 0.075), wood); lg.position.set(sx, 0, 0.037); rack.add(lg); }
    const cols = ["#7ec8e3", "#e8a05a", "#9ad1a0", "#d98aa8", "#7ec8e3"];
    cols.forEach((c, i) => {
      const x = -0.075 + i * 0.0375;
      const tube = new THREE.Mesh(cylZ(0.0085, 0.0085, 0.11, 20, true), labGlass()); tube.position.set(x, 0, 0.1);
      const liq = new THREE.Mesh(cylZ(0.007, 0.007, 0.05, 20), liquidMat(c)); liq.position.set(x, 0, 0.075); liq.castShadow = true;
      rack.add(tube, liq);
    });
    rack.position.set(-0.6, 0.89, 0); rack.rotation.z = 0.08; scene.add(rack);
  }

  // 전자 저울: 로봇 왼쪽 옆 (팔과 같은 색 몸체, 은색 접시, 어두운 표시창)
  { const sc = new THREE.Group();
    const bodyM = ROBOT_MAT;
    const base = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.26, 0.04), bodyM); base.position.z = 0.02;
    const panel = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.03, 0.004), new THREE.MeshBasicMaterial({ color: "#2a3238" })); panel.position.set(0, -0.105, 0.042);
    const digits = new THREE.Mesh(new THREE.PlaneGeometry(0.1, 0.015), new THREE.MeshBasicMaterial({ color: "#7ee0a8" })); digits.position.set(0, -0.105, 0.0442);
    const pan = new THREE.Mesh(cylZ(0.08, 0.08, 0.006, 48), new THREE.MeshStandardMaterial({ color: "#c3cbd2", roughness: 0.3, metalness: 0.7 })); pan.position.set(0, 0.03, 0.043);
    [base, pan].forEach((m) => { m.castShadow = true; });
    sc.add(base, panel, digits, pan); sc.position.set(-0.3, 0.0, 0); sc.rotation.z = 0; scene.add(sc); }

  // 격자 칸 표시: 요청한 세 칸(0,0 / 0,1 / 1,3)만 바닥에 원으로 그린다
  for (const [pos, color] of [[SLOT.cuso4, "#6f86b8"], [SLOT.methyl, "#6f86b8"], [ANSWER, "#4cc9f0"]]) {
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.04, 0.05, 48), new THREE.MeshBasicMaterial({ color, side: THREE.DoubleSide }));
    ring.position.set(pos.x, pos.y, 0.002); scene.add(ring);
  }
  // 1,3 칸: 통 + 뚜껑 (lid_open). 뚜껑은 위에서 잡는 점(z)에 얇은 원판으로 표시
  const jar = new THREE.Mesh(cylZ(0.04, 0.04, 0.2, 40), glassMatReal());
  jar.position.set(ANSWER.x, ANSWER.y, 0.1); edge(jar, 30); scene.add(jar);
  const lid = new THREE.Mesh(cylZ(0.042, 0.042, 0.012, 40), new THREE.MeshStandardMaterial({ color: "#2fb6e0", roughness: 0.35, metalness: 0.1 })); lid.castShadow = true;
  lid.position.set(ANSWER.x, ANSWER.y, 0.2 + 0.006); scene.add(lid);       // 통 꼭대기 한가운데에 얹는다 (잡는 점 좌표는 통 중심에서 약 8 mm 벗어나 있어 그대로 쓰면 삐뚤어져 보인다)

  // 작업 반경 안전 테이프 (노란색) 와 비커 트레이
  const tape = new THREE.Mesh(new THREE.RingGeometry(0.205, 0.225, 96), new THREE.MeshBasicMaterial({ color: "#f2b705", side: THREE.DoubleSide }));
  tape.position.z = 0.0008; tape.visible = false;     // 안전 반경은 코드에 없다
  const tray = new THREE.Mesh(cylZ(0.085, 0.085, 0.006, 64), flat({ color: "#f4f7f8" }));
  tray.position.set(BEAKER.x, BEAKER.y, 0.003); tray.visible = false;   // 비커 위치는 코드에 없다

  // ---- 로봇 ----
  const root = new THREE.Group(); scene.add(root);
  const rot = [], statics = [];
  let parent = root;
  const loader = new ColladaLoader();
  function addMesh(group, file) {
    loader.load(`robot/m0609/MF0609_${file}.dae`, (dae) => {
      // ColladaLoader 는 Z_UP 파일을 Y_UP 으로 보이게 X축 -90도 돌려 놓는다. 이 장면은 Z 가 위라서 그 회전을 되돌린다.
      // (돌린 채로 두면 메시마다 링크 원점 기준으로 90도 틀어져 부품이 따로 떨어져 보인다)
      dae.scene.rotation.set(0, 0, 0);
      dae.scene.scale.setScalar(0.001);
      dae.scene.traverse((o) => {
        if (!o.isMesh) return;
        o.material = ROBOT_MAT; o.castShadow = true;
        robotEdge(o, 28);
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
  const shade = () => ROBOT_MAT;
  const dark = shade(), grey = dark;   // 그리퍼도 팔과 같은 색
  const BODY_TOP = 0.0875;                              // 몸체 아래면. 손가락은 여기서 TCP 까지 이어진다
  const mount = new THREE.Mesh(cylZ(0.038, 0.038, 0.022), grey); mount.position.z = 0.011;
  const neck = new THREE.Mesh(cylZ(0.03, 0.03, 0.01), dark); neck.position.z = 0.027;
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.055, 0.065), dark); body.position.z = 0.055;
  // 손가락: 몸체 아래면에 붙은 가로 팔 + TCP 까지 내려오는 세로 손가락. 폭에 따라 팔 길이가 늘어난다.
  const FING_H = TOOL_LEN - BODY_TOP;
  const fingers = [], arms = [];
  for (const s of [-1, 1]) {
    fingers.push(new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.03, FING_H), grey));
    arms.push(new THREE.Mesh(new THREE.BoxGeometry(1, 0.03, 0.016), grey));
  }
  [mount, neck, body, ...fingers, ...arms].forEach((m) => robotEdge(m, 30));
  [mount, neck, body, ...fingers, ...arms].forEach((m) => { m.castShadow = true; });
  rot[5].add(mount, neck, body, ...fingers, ...arms);
  let fingerX = 0.05, fingerTarget = 0.05;
  function placeFingers() {
    [-1, 1].forEach((sg, i) => {
      fingers[i].position.set(sg * fingerX, 0, BODY_TOP + FING_H / 2);
      const x0 = 0.04, len = Math.max(0.02, Math.abs(fingerX - x0) + 0.007);   // 몸체 안쪽(x0)에서 손가락까지
      arms[i].scale.x = len;
      arms[i].position.set(sg * (x0 + (fingerX - x0) / 2), 0, BODY_TOP + 0.008);
    });
  }
  placeFingers();

  // ---- 병 / 비커 ----
  function makeBottle(key) {          // 투명한 유리병 + 안의 시약 + 마개
    const g = new THREE.Group();
    const bodyM = new THREE.Mesh(cylZ(0.03, 0.03, 0.08), glassMatReal()); bodyM.position.z = -0.021;
    const neck = new THREE.Mesh(cylZ(0.0145, 0.0145, 0.03), glassMatReal()); neck.position.z = 0.034;
    const liquid = new THREE.Mesh(cylZ(0.0268, 0.0268, 0.052), new THREE.MeshStandardMaterial({ color: COLORS[key], roughness: 0.12, metalness: 0, transparent: true, opacity: 0.92 }));
    liquid.position.z = -0.032;
    const cap = new THREE.Mesh(cylZ(0.0175, 0.0175, 0.014), new THREE.MeshStandardMaterial({ color: "#1b222b", roughness: 0.45, metalness: 0.1 })); cap.position.z = 0.054;
    liquid.castShadow = true; cap.castShadow = true;
    [bodyM, neck, liquid, cap].forEach((m) => { g.add(m); });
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

  // 조명이 없으므로 빛이 필요한 재질(Standard/Physical)은 같은 색의 단색 재질로 바꾼다. 로봇(matcap)과 이미 단색인 것은 그대로 둔다.
  scene.traverse((o) => {
    if (!o.isMesh || !o.material || !(o.material.isMeshStandardMaterial)) return;
    const m = o.material;
    o.material = new THREE.MeshBasicMaterial({ color: m.color, transparent: m.transparent, opacity: m.opacity, side: m.side, depthWrite: m.depthWrite });
  });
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
  const tagBeaker = mk("tag-beaker"), tagShelf = mk("tag-shelf"), tagCu = mk("tag-cu"), tagMo = mk("tag-mo"), tagAnswer = mk("tag-answer");
  const tagAct = mk("tag-act");
  tagAnswer.textContent = "1,3 · 정답 위치"; tagCu.textContent = "0,0 · 통";
  beaker.visible = false; tagBeaker.style.display = "none"; tagMo.textContent = "0,1 · 통";   // 좌표가 코드에 없는 물건 숨김
  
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
    if (live) { q = live; setQ(q); }          // 실제 로봇: 팔은 실제 관절값만 따른다
    else if (!frozen) {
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
    place(tagAnswer, V(ANSWER.x, ANSWER.y, 0.04));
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
  let live = null, liveDone = -1;
  // 실제 로봇 모드: 끝난 단계들까지의 물건 위치/액체 상태를 한꺼번에 재현한다 (팔은 실제 값을 따른다)
  function syncProps(done, steps) {
    settle(0, []);
    for (const st of steps.slice(0, done)) {
      for (const seg of scriptFor(st)) { setQ(seg.qs[seg.qs.length - 1]); root.updateMatrixWorld(true); seg.events.forEach(runEvent); }
    }
    for (const k of ["cuso4", "methyl"]) liq[k].level = liq[k].target;
    liq.mix = liq.mixTarget;
    queue.length = 0; play = null; stream.visible = false;
  }
  let lastCurrent = -2, prevIdle0 = false, prevState = "", first = true;
  settle(0, []);                                  // 서버 상태를 받기 전에도 물건을 제자리에 둔다
  function update(snap) {
    if (snap.real) {
      live = POSE_DEBUG || snap.joints;
      const cur = snap.current >= 0 ? snap.steps[snap.current] : null;
      tagAct.textContent = !cur ? "" : snap.state === "estop" ? "정지" : DOING[cur.action] + (cur.params.amount ? ` · ${cur.params.amount}` : "");
      return;
    }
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
