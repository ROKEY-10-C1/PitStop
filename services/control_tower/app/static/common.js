// 모든 관제 페이지 공용: 머리줄(메뉴·장애 알림·수신 상태), 실시간 상태 받기, 그리기 도우미.
// 페이지는 <header id="top"></header>를 두고 CT.start(render)만 부른다. 메뉴·알림 모양은 여기 한 곳에서만 바꾼다.
const CT = (() => {
  // [파일, 메뉴 이름, 그룹]. 관리자·개발자 메뉴는 머리줄 전환으로 나눠 보인다(11개를 한 줄에 넣지 않는다)
  const PAGES = [
    ["index.html", "종합 관제", "admin"], ["production.html", "생산 실적", "admin"],
    ["quality.html", "품질 관리", "admin"], ["alarms.html", "장애 관리", "admin"],
    ["process.html", "공정 분석", "dev"], ["robot.html", "로봇 제어", "dev"], ["vision.html", "비전 분석", "dev"],
    ["precision.html", "정밀도 분석", "dev"], ["amr.html", "AMR 분석", "dev"], ["experiment.html", "실험 및 비교", "dev"],
    ["analysis.html", "데이터 분석", "dev"], ["diagnostics.html", "시스템 진단", "dev"],
  ];
  const SEV_TONE = { "안전 정지": "safety", "작업 중단": "fault", "정체": "stall", "경고": "stall", "정보": "none" };
  const TONE_VAR = { ok: "--ok", wait: "--wait", stall: "--stall", fault: "--fault", none: "--none", safety: "--safety" };
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const mmss = (s) => (s == null ? "—" : `${s < 0 ? "-" : ""}${Math.floor(Math.abs(s) / 60)}:${String(Math.floor(Math.abs(s) % 60)).padStart(2, "0")}`);
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  const clock = (wall) => {
    if (!wall) return "—";
    const d = new Date(wall * 1000), p = (n) => String(n).padStart(2, "0");
    return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
  };
  const here = location.pathname.split("/").pop() || "index.html";

  const group = (PAGES.find(([f]) => f === here) || PAGES[0])[2];

  function header() {
    const menu = PAGES.filter((p) => p[2] === group).map(([f, n]) => `<a href="${f}" class="${f === here ? "on" : ""}">${n}</a>`).join("");
    const sw = `<span class="mode"><a href="index.html" class="${group === "admin" ? "on" : ""}">관리자</a><a href="process.html" class="${group === "dev" ? "on" : ""}">개발자</a></span>`;
    $("top").className = "top";
    $("top").innerHTML = `<h1>CN7 중앙관제</h1>${sw}
      <nav class="menu" aria-label="메뉴">${menu}<a id="alertChip" class="chip" href="alarms.html" hidden></a></nav>
      <span class="muted">sim <span id="simT" class="num">—</span></span>
      <span id="rx" class="rx">미수신</span>`;
  }

  function top(s) {
    $("simT").textContent = s.received ? mmss(s.t) : "—";
    $("rx").textContent = s.received ? "수신 중" : "미수신";
    $("rx").className = "rx" + (s.received ? " on" : "");
    const chip = $("alertChip");
    if (!s.alerts || !s.alerts.length) { chip.hidden = true; return; }
    const a = s.alerts[0], v = `var(${TONE_VAR[SEV_TONE[a.severity] || "stall"]})`;
    chip.hidden = false;
    chip.style.color = v;
    chip.style.borderColor = v;
    chip.title = `${a.device} ${a.task} — ${a.cause} — ${a.todo}`;
    // 개발자 메뉴는 8개라 칸이 좁다: 심각도·경과만 보이고 장치·작업은 마우스를 올리면 보인다
    const detail = group === "dev" ? "" : `<span class="m">${esc(a.device)} ${esc(a.task)}</span>`;
    chip.innerHTML = `<span class="d"></span><b>${esc(a.severity)}</b>${detail}`
      + `<span class="num">${mmss(a.elapsed)}</span>${s.alerts.length > 1 ? `<span class="m">외 ${s.alerts.length - 1}</span>` : ""}`;
  }

  // 실시간 상태(/api/state)를 0.5 s마다 받아 머리줄과 페이지를 그린다
  function start(render, period = 500) {
    header();
    const loop = async () => {
      try {
        const s = await (await fetch("/api/state", { cache: "no-store" })).json();
        top(s);
        if (render) render(s);
      } catch (err) {
        $("rx").textContent = "서버 끊김";
        $("rx").className = "rx";
      }
      setTimeout(loop, period);
    };
    loop();
  }

  async function get(path) {
    const r = await fetch(path, { cache: "no-store" });
    return r.json();
  }

  async function post(path) {
    const r = await fetch(path, { method: "POST" });
    return r.json();
  }

  // 그리기 도우미: 칸 이름·심각도·데이터 없음 표시를 페이지마다 같게 만든다
  const pill = (text, tone) => `<span class="pill t-${tone}">${esc(text)}</span>`;
  const sev = (s) => pill(s, SEV_TONE[s] || "none");
  const empty = (text) => `<div class="empty">${esc(text)}</div>`;
  function table(head, rows, right = []) {
    const th = head.map((h, i) => `<th class="${right.includes(i) ? "r" : ""}">${esc(h)}</th>`).join("");
    const tb = rows.map((r) => `<tr>${r.map((c, i) => `<td class="${right.includes(i) ? "r num" : ""}">${c}</td>`).join("")}</tr>`).join("");
    return `<table class="tbl"><thead><tr>${th}</tr></thead><tbody>${tb}</tbody></table>`;
  }

  // 개발자 페이지 공용: 실행 고르기(DB runs). onPick(run_id)
  async function runPicker(el, onPick, filter = "ended") {
    const d = await get(`/api/runs?filter=${filter}`);
    if (d.error) { el.innerHTML = `<span class="muted">${esc(d.error)}</span>`; return; }
    el.innerHTML = `<select class="sel">${d.runs.map((r) => `<option value="${r.run_id}">#${r.run_no} · ${esc(r.started_at.slice(5, 16).replace("T", " "))} · ${esc(r.result_ko)}${r.total_s ? " · " + r.total_s.toFixed(0) + " s" : ""}</option>`).join("")}</select>`;
    const sel = el.querySelector("select");
    sel.onchange = () => onPick(sel.value);
    if (d.runs.length) onPick(d.runs[0].run_id);
    return sel;
  }

  return { $, esc, runPicker, PAGES, mmss, css, clock, start, get, post, pill, sev, table, empty, SEV_TONE, TONE_VAR };
})();
