// 모든 관제 페이지 공용: 머리줄(메뉴·장애 알림·수신 상태), 실시간 상태 받기, 그리기 도우미.
// 페이지는 <header id="top"></header>를 두고 CT.start(render)만 부른다. 메뉴·알림 모양은 여기 한 곳에서만 바꾼다.
const CT = (() => {
  const PAGES = [
    ["index.html", "종합 관제"], ["production.html", "생산 실적"],
    ["quality.html", "품질 관리"], ["alarms.html", "장애 관리"],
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

  function header() {
    const menu = PAGES.map(([f, n]) => `<a href="${f}" class="${f === here ? "on" : ""}">${n}</a>`).join("");
    $("top").className = "top";
    $("top").innerHTML = `<h1>CN7 중앙관제</h1>
      <nav class="menu" aria-label="메뉴">${menu}<a id="alertChip" class="chip" href="alarms.html" hidden></a></nav>
      <span class="muted">sim <span id="simT" class="num">—</span></span>
      <span id="rx" class="rx">미수신</span>`;
  }

  function top(s) {
    $("simT").textContent = mmss(s.t);
    $("rx").textContent = s.received ? "수신 중" : "미수신";
    $("rx").className = "rx" + (s.received ? " on" : "");
    const chip = $("alertChip");
    if (!s.alerts || !s.alerts.length) { chip.hidden = true; return; }
    const a = s.alerts[0], v = `var(${TONE_VAR[SEV_TONE[a.severity] || "stall"]})`;
    chip.hidden = false;
    chip.style.color = v;
    chip.style.borderColor = v;
    chip.title = `${a.cause} — ${a.todo}`;
    chip.innerHTML = `<span class="d"></span><b>${esc(a.severity)}</b><span class="m">${esc(a.device)} ${esc(a.task)}</span>`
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

  return { $, esc, mmss, css, clock, start, get, post, pill, sev, table, empty, SEV_TONE, TONE_VAR };
})();
