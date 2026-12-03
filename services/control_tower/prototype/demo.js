// Fixed fixtures shared by the views. Device times and run durations are simulation time.
const stages = ["입고 · B 도킹", "전륜 가조립", "전륜 체결 · 후륜 파지", "캐리지 이동 · 재장전", "후륜 가조립", "후륜 체결", "출고 · 충전"];
const runs = [
  { id: 44, time: "21:18", stages: [24, 35, 76, 52, 19, 60, 36], spindle: [5, 895, 0.37] },
  { id: 43, time: "21:07", stages: [25, 37, 82, 63, 21, 67, 41], spindle: [5, 910, 0.43] },
  { id: 42, time: "20:56", stages: [23, 35, 78, 55, 20, 62, 36], spindle: [4, 897, 0.35] },
  { id: 41, time: "20:42", stages: [25, 36, 79, 192], reason: "좌측 체결 캐리지 R 이동 응답 시간 초과" },
];

const devices = {
  sequencer: "공정 시퀀서",
  fasten_rail_left: "좌측 체결 캐리지",
  fasten_rail_right: "우측 체결 캐리지",
  amr: "AMR 1",
  bridge: "ROS 브리지",
};

const severityLabels = { info: "정보", warn: "경고", fault: "고장" };
const severityTones = { warn: "warn", fault: "fault" };
const scenarioData = {
  stalled: {
    title: "좌측 체결 캐리지의 R 이동 응답이 늦습니다",
    tone: "warn",
    status: "정체",
    phase: "후륜 준비",
    waiting: "좌측 체결 캐리지의 R 도착",
    elapsed: "03:12",
    baseline: "00:32",
    clock: "01:42:18",
    position: 4.76,
    alert: { device: "fasten_rail_left", title: "좌측 체결 캐리지 · 응답 지연", detail: "이동 완료가 수신되면 시퀀서가 후륜 가조립을 시작합니다." },
    states: [["sequencer", "wait", "대기", "좌측 체결 캐리지 R 도착", "03:12"], ["fasten_rail_left", "warn", "정체", "R 이동 응답 대기", "03:12"], ["fasten_rail_right", "ok", "완료", "R 도착", "—"], ["amr", "ok", "정차", "B 도킹 · 차체 유지", "—"]],
    events: [
      ["01:42:18", "sequencer", "info", "후륜 준비 유지 · 좌측 체결 캐리지 R 도착 대기"],
      ["01:39:38", "fasten_rail_left", "warn", "샘플 정체 기준 32 sim s 초과"],
      ["01:39:21", "fasten_rail_right", "info", "R 이동 완료 수신"],
      ["01:39:06", "fasten_rail_left", "info", "R:move · 이동 요청 발행"],
      ["01:35:10", "amr", "info", "B 도킹 완료"],
    ],
  },
  running: {
    title: "양쪽 체결 캐리지가 R에 도착했습니다",
    tone: "ok",
    status: "진행",
    phase: "후륜 가조립",
    waiting: "후륜 가조립 완료",
    elapsed: "00:12",
    clock: "01:39:33",
    position: 2.27,
    states: [["sequencer", "ok", "진행", "후륜 가조립", "00:12"], ["fasten_rail_left", "ok", "완료", "R 도착", "—"], ["fasten_rail_right", "ok", "완료", "R 도착", "—"], ["amr", "ok", "정차", "B 도킹 · 차체 유지", "—"]],
    events: [
      ["01:39:21", "sequencer", "info", "후륜 가조립 시작"],
      ["01:39:21", "fasten_rail_right", "info", "R 이동 완료 수신"],
      ["01:39:18", "fasten_rail_left", "info", "R 이동 완료 수신"],
      ["01:39:06", "fasten_rail_left", "info", "R:move · 이동 요청 발행"],
      ["01:35:10", "amr", "info", "B 도킹 완료"],
    ],
  },
  offline: {
    title: "ROS 2에서 새 상태를 받지 못하고 있습니다",
    tone: "offline",
    status: "미수신",
    phase: "마지막 관측 · 후륜 준비",
    clock: "01:39:21",
    position: 4.76,
    alert: { device: "bridge", title: "ROS 2 상태 미수신", detail: "아래 지도는 마지막 관측값입니다. 현재 공정 상태는 확인되지 않았습니다." },
    states: ["sequencer", "fasten_rail_left", "fasten_rail_right", "amr"].map(device => [device, "offline", "미수신", "—", "—"]),
    events: [
      ["—", "bridge", "warn", "상태 수신 끊김 · 시뮬레이션 시각 확인 불가"],
      ["01:39:21", "fasten_rail_right", "info", "R 이동 완료 수신"],
      ["01:39:06", "fasten_rail_left", "info", "R:move · 이동 요청 발행"],
      ["01:35:10", "amr", "info", "B 도킹 완료"],
    ],
  },
};

const $ = id => document.getElementById(id);
const pill = (label, tone = "") => `<span class="pill ${tone}">${label}</span>`;
const state = (label, tone) => `<span class="state ${tone}">${label}</span>`;
const runStatus = run => run.reason ? pill("중단", "fault") : pill("성공", "ok");
const duration = run => run.stages.reduce((total, seconds) => total + seconds, 0);
const allRunsMax = Math.max(...runs.map(duration));
const percent = (value, max) => value / max * 100;
const metric = (label, value, note) => `<div class="panel metric"><p>${label}</p><strong class="numeric">${value}</strong><small>${note}</small></div>`;
const bay = (label, slots) => `<div class="bay">${label}<small>${slots}</small></div>`;
const clockDuration = seconds => {
  const rounded = Math.round(seconds);
  return `${String(Math.floor(rounded / 60)).padStart(2, "0")}:${String(rounded % 60).padStart(2, "0")}`;
};

function renderScenario() {
  const sample = scenarioData[$("scenario").value];
  const offline = sample.tone === "offline";
  const elapsed = sample.elapsed ? ` · ${sample.waiting} 대기 <strong class="numeric">${sample.elapsed}</strong>` : "";
  const baseline = sample.baseline ? ` / 예시 기준 <span class="numeric">${sample.baseline}</span>` : "";
  const logLink = sample.alert ? `#events/${sample.alert.device}` : "#events";

  $("cell-status").className = `status-banner ${sample.tone}`;
  $("cell-status").innerHTML = `${pill(sample.status, sample.tone)}
    <div class="status-copy"><h2>${sample.title}</h2><p>${sample.phase}${elapsed}${baseline}</p></div>
    <a class="button" href="${logLink}">관련 로그 보기 →</a>`;
  $("alert-count").textContent = `활성 ${sample.alert ? 1 : 0}건`;
  $("alert-list").innerHTML = sample.alert
    ? `<div class="alert-card">${pill(offline ? "미수신" : "응답 지연", sample.tone)}<h3>${sample.alert.title}</h3><p>${sample.alert.detail}</p><a class="text-link" href="${logLink}">장치 로그 →</a></div>`
    : '<p class="alert-empty">활성 경보가 없습니다.</p>';
  $("connection-status").innerHTML = state(offline ? "미수신" : "수신 중", offline ? "offline" : "ok");
  $("node-count").textContent = offline ? "0 / 5" : "5 / 5";
  $("sim-clock").textContent = offline ? `${sample.clock} (마지막)` : sample.clock;
  $("map-caption").textContent = offline ? "B 도킹 · 마지막 관측" : "B 도킹 · 공정 구역";
  $("map").classList.toggle("offline", offline);

  const carriage = $("left-carriage");
  carriage.classList.toggle("warn", sample.tone === "warn");
  // The schematic places P0 at 36% and R at 53%. Interpolate the sample rail X between them.
  carriage.style.left = `${36 + (sample.position + 0.33) / (2.27 + 0.33) * 17}%`;
  carriage.textContent = sample.tone === "ok" ? "체결 R" : `체결 · ${sample.position.toFixed(2)} m`;
  carriage.title = `좌측 체결 캐리지, 샘플 X ${sample.position.toFixed(2)} m`;
  document.querySelector(".target-marker").hidden = sample.tone === "ok";
  $("devices").innerHTML = sample.states.map(([device, tone, status, task, age]) =>
    `<tr><td>${devices[device]}</td><td>${state(status, tone)}</td><td>${task}</td><td class="numeric">${age}</td></tr>`
  ).join("");
}

function renderKpis() {
  const successes = runs.filter(run => !run.reason);
  const average = successes.reduce((total, run) => total + duration(run), 0) / successes.length;
  $("kpis").innerHTML = [
    metric("종료한 사이클", `${runs.length}회`, `성공 ${successes.length} · 중단 ${runs.length - successes.length}`),
    metric("성공률", `${percent(successes.length, runs.length).toFixed(0)}%`, "종료한 사이클 기준"),
    metric("평균 사이클 시간", clockDuration(average), "성공 실행 · sim 분:초"),
    metric("최근 사이클 시간", clockDuration(duration(runs[0])), `실행 #${runs[0].id} · sim 분:초`),
  ].join("");
}

function selectRun(run) {
  for (const button of $("run-list").querySelectorAll("button")) {
    button.setAttribute("aria-pressed", Number(button.dataset.run) === run.id);
  }
  $("timeline-caption").textContent = `실행 #${run.id} · 시작 ${run.time} KST`;
  $("run-status").innerHTML = runStatus(run);

  const total = duration(run);
  let start = 0;
  const rows = stages.map((stage, index) => {
    const seconds = run.stages[index];
    const interrupted = Boolean(run.reason && index === run.stages.length - 1);
    const bar = seconds === undefined ? "" : `<span class="${interrupted ? "fault" : ""}" style="left:${percent(start, total)}%;width:${percent(seconds, total)}%"></span>`;
    start += seconds ?? 0;
    const time = seconds === undefined ? "미실행" : `${seconds} s`;
    return `<div class="timeline-row"><span>${stage}</span><span class="track" aria-hidden="true">${bar}</span><span class="numeric">${time}</span></div>`;
  });
  $("run-detail").innerHTML = `${run.reason ? `<p class="reason">중단 사유 · ${run.reason}</p>` : ""}
    ${rows.join("")}<div class="timeline-axis numeric"><span>0 sim s</span><span>${total} sim s</span></div>`;

  $("comparison").innerHTML = runs.map(candidate => `<div class="comparison-row ${candidate.id === run.id ? "current" : ""}">
    <span>#${candidate.id}</span><span class="track" aria-hidden="true"><span class="${candidate.reason ? "fault" : ""}" style="width:${percent(duration(candidate), allRunsMax)}%"></span></span>
    <span class="numeric">${clockDuration(duration(candidate))} · ${candidate.reason ? "중단" : "성공"}</span></div>`
  ).join("");

  if (run.spindle) {
    const [wheelCount, rotation, feedError] = run.spindle;
    $("joint-caption").textContent = `실행 #${run.id} · 5축 스핀들 샘플`;
    $("joint-summary").innerHTML = `<div class="joint-metrics">
      ${metric("회전 표본", `${wheelCount}건`, "체결 시도")}
      ${metric("최대 누적 회전", `${rotation}°`, "체결 시도 기준")}
      ${metric("최대 이송 오차", `${feedError.toFixed(2)} mm`, "명령 대비")}
    </div>`;
  } else {
    $("joint-caption").textContent = `실행 #${run.id} · 5축 스핀들 샘플`;
    $("joint-summary").innerHTML = '<p class="empty-detail">이 샘플에는 관절 기록이 없습니다.</p>';
  }
}

function renderRunList() {
  $("run-count").textContent = `${runs.length}건`;
  $("run-list").innerHTML = runs.map(run => `<button type="button" class="run-option" data-run="${run.id}" aria-pressed="false">
    <span><strong class="numeric">실행 #${run.id}</strong>${runStatus(run)}</span>
    <p><span class="numeric">${run.time}</span> KST · ${clockDuration(duration(run))} sim 분:초</p>
  </button>`).join("");
  $("run-list").addEventListener("click", event => {
    const button = event.target.closest("button[data-run]");
    if (button) selectRun(runs.find(run => run.id === Number(button.dataset.run)));
  });
  selectRun(runs[0]);
}

function renderEvents() {
  const sample = scenarioData[$("scenario").value];
  const deviceFilter = $("event-device").value;
  const levelFilter = $("event-level").value;
  const events = sample.events.filter(([, device, level]) =>
    (deviceFilter === "all" || deviceFilter === device) && (levelFilter === "all" || levelFilter === level)
  );
  $("events-caption").textContent = `${$("scenario").selectedOptions[0].textContent} 샘플의 최근 사건을 시뮬레이션 시각순으로 표시합니다.`;
  $("event-rows").innerHTML = events.map(([time, device, level, message]) =>
    `<tr><td class="numeric">${time}</td><td>${devices[device]}</td><td>${pill(severityLabels[level], severityTones[level])}</td><td>${message}</td></tr>`
  ).join("") || '<tr><td colspan="4">선택한 조건의 이벤트가 없습니다.</td></tr>';
}

function showPage() {
  const [route, device] = location.hash.slice(1).split("/");
  const page = ["developer", "events"].includes(route) ? route : "operator";
  for (const view of document.querySelectorAll("[data-view]")) {
    view.hidden = view.dataset.view !== page;
  }
  for (const link of document.querySelectorAll("nav a")) {
    if (link.hash === `#${page}`) link.setAttribute("aria-current", "page");
    else link.removeAttribute("aria-current");
  }
  if (page === "events") {
    $("event-device").value = Object.hasOwn(devices, device) ? device : "all";
    $("event-level").value = "all";
    renderEvents();
  }
  window.scrollTo(0, 0);
}

$("inbound").innerHTML = bay("입고", "1 · 2 · 3") + bay("충전", "1 · 2 · 3");
$("outbound").innerHTML = bay("출고", "1 · 2 · 3");
$("event-device").innerHTML = ['<option value="all">전체</option>', ...Object.entries(devices).map(([id, name]) =>
  `<option value="${id}">${name}</option>`
)].join("");
$("scenario").addEventListener("change", renderScenario);
$("event-level").addEventListener("change", renderEvents);
$("event-device").addEventListener("change", renderEvents);
window.addEventListener("hashchange", showPage);
renderKpis();
renderScenario();
renderRunList();
showPage();
