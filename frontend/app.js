import { createBench } from "./scene.js";
// 랩퍼 화면. 서버가 보내는 snapshot 전체로 매번 그린다.

const $ = (id) => document.getElementById(id);
const COLORS = { cuso4: "#2a66b8", methyl: "#e2572b" };
const CHIP = { connecting: "연결 중", disconnected: "연결 안 됨", ready: "준비 완료",
               running: "동작 중", estop: "비상정지", error: "오류" };

const bench = createBench($("bench"));
let snap = null;
let ws = null;

function send(msg) { if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg)); }

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (e) => { snap = JSON.parse(e.data); render(); };
  ws.onclose = () => {
    snap = null; ws = null;
    setHero("disconnected", "서버와 연결이 끊어졌습니다", "다시 연결하는 중입니다");
    for (const id of ["start", "reset"]) $(id).disabled = true;
    setTimeout(connect, 1500);
  };
}

function setHero(state, now, sub) {
  $("hero").dataset.s = state;
  $("chip").textContent = CHIP[state];
  $("now").textContent = now;
  $("msg").textContent = sub || "";
}

// ---------- 컨트롤 ----------
let built = "";
function buildControls() {
  const key = JSON.stringify([snap.reagents, snap.amount_options, snap.mode_options]);
  if (key === built) return;
  built = key;
  const amounts = $("amounts"); amounts.textContent = "";
  for (const r of snap.reagents) {
    const row = document.createElement("div"); row.className = "amount-row";
    const name = document.createElement("div"); name.className = "amount-name";
    const dot = document.createElement("span"); dot.className = "dot"; dot.style.background = COLORS[r.key];
    name.append(dot, r.name);
    const seg = document.createElement("div"); seg.className = "seg"; seg.dataset.reagent = r.key;
    for (const opt of snap.amount_options) {
      const b = document.createElement("button"); b.type = "button"; b.textContent = opt; b.dataset.v = opt;
      b.onclick = () => send({ type: "set", amounts: { [r.key]: opt } });
      seg.append(b);
    }
    row.append(name, seg); amounts.append(row);
  }
  const modes = $("modes"); modes.textContent = "";
  for (const m of snap.mode_options) {
    const b = document.createElement("button"); b.type = "button"; b.textContent = m.name; b.dataset.v = m.key;
    b.onclick = () => send({ type: "set", mode: m.key });
    modes.append(b);
  }
}

function renderControls() {
  buildControls();
  const editable = snap.state === "ready" || snap.state === "error";
  document.querySelectorAll(".seg").forEach((seg) => {
    for (const b of seg.children) {
      b.setAttribute("aria-pressed", String(snap.amounts[seg.dataset.reagent] === b.dataset.v));
      b.disabled = !editable;
    }
  });
  for (const b of $("modes").children) {
    b.setAttribute("aria-pressed", String(snap.mode === b.dataset.v));
    b.disabled = !editable;
  }
  $("start").disabled = snap.state !== "ready";
  $("reset").disabled = snap.state === "running" || snap.state === "connecting";
  $("reset").lastChild.textContent = snap.state === "disconnected" ? "다시 연결" : "초기화";
  $("estop").disabled = false;
  $("notice").hidden = !snap.real;
  const d = $("driver"); d.textContent = snap.driver; d.className = "driver" + (snap.real ? " real" : "");
}

// ---------- 시퀀스 ----------
function renderSteps() {
  const box = $("steps"); box.textContent = "";
  let group = "";
  snap.steps.forEach((s, i) => {
    if (s.group !== group) {
      group = s.group;
      const g = document.createElement("div"); g.className = "group"; g.textContent = group; box.append(g);
    }
    const row = document.createElement("div");
    const isNow = i === snap.current;
    row.className = "step" + (i < snap.done ? " done" : "") + (isNow ? " now" : "") +
                    (isNow && snap.state === "estop" ? " stopped" : "");
    const n = document.createElement("span"); n.className = "n"; n.textContent = i < snap.done ? "✓" : s.id;
    const t = document.createElement("span"); t.textContent = s.label;
    row.append(n, t); box.append(row);
  });
}

function renderHero() {
  const total = snap.steps.length, cur = snap.current >= 0 ? snap.steps[snap.current] : null;
  const finished = snap.state === "ready" && snap.current < 0 && snap.done >= total;
  let now = "", sub = "";
  switch (snap.state) {
    case "connecting": now = "로봇에 연결하는 중"; break;
    case "disconnected": now = "로봇에 연결되지 않았습니다"; sub = `${snap.message}. 다시 연결을 눌러 주세요`; break;
    case "ready":
      if (finished) { now = "혼합 완료"; sub = "비커를 확인하세요. 새로 시작하려면 초기화를 누르세요"; }
      else { now = "대기 중"; sub = "붓는 양과 섞는 방식을 정하고 혼합 시작을 누르세요"; }
      break;
    case "running": now = cur ? cur.label : "시작하는 중"; sub = cur ? `${cur.group} · ${cur.id}/${total}단계` : ""; break;
    case "estop": now = "비상정지"; sub = (cur ? `“${cur.label}” 도중에 멈췄습니다. ` : "") + "로봇 상태를 확인한 뒤 초기화를 눌러 해제하세요"; break;
    default: now = "동작이 중단되었습니다"; sub = snap.message;
  }
  setHero(snap.state, now, sub);
  $("pcount").textContent = snap.done; $("ptotal").textContent = total;
  $("pbar").style.width = `${(snap.done / total) * 100}%`;
}

function renderStepper() {
  const box = $("stepper"); box.textContent = "";
  const groups = [];
  snap.steps.forEach((s, i) => {
    let g = groups[groups.length - 1];
    if (!g || g.name !== s.group) { g = { name: s.group, items: [] }; groups.push(g); }
    g.items.push(i);
  });
  for (const g of groups) {
    const el = document.createElement("div"); el.className = "sg"; el.style.flex = String(g.items.length);
    const t = document.createElement("div"); t.className = "sg-title"; t.textContent = g.name;
    const row = document.createElement("div"); row.className = "sg-nodes";
    for (const i of g.items) {
      const n = document.createElement("div");
      n.className = "node" + (i < snap.done ? " done" : "") + (i === snap.current ? " now" : "") +
                    (i === snap.current && snap.state === "estop" ? " stopped" : "");
      n.title = `${snap.steps[i].id}. ${snap.steps[i].label}`;
      row.append(n);
    }
    el.append(t, row); box.append(el);
  }
}

function followCurrent() {
  const el = document.querySelector("#steps .step.now"); if (!el) return;
  const box = $("steps").parentElement, r = el.getBoundingClientRect(), br = box.getBoundingClientRect();
  if (r.top < br.top || r.bottom > br.bottom) box.scrollTop += r.top - br.top - box.clientHeight / 2;
}

function render() {
  renderHero();
  renderControls();
  renderStepper();
  renderSteps();
  followCurrent();
  bench.update(snap);
}

$("start").onclick = () => send({ type: "start" });
$("reset").onclick = () => send({ type: "reset" });
$("estop").onclick = () => send({ type: "estop" });
document.addEventListener("keydown", (e) => { if (e.key === "Escape") send({ type: "estop" }); });

setHero("connecting", "서버에 연결하는 중", "");
connect();
