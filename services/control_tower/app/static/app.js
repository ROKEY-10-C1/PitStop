// 종합 관제: /api/state를 0.5 s마다 받아 그린다. 계산은 서버(model.py)에서 하고 여기서는 그리기만 한다.
const { $, esc, mmss, css, SEV_TONE, TONE_VAR } = CT;

// World x(앞 = +x)를 위→아래로: 위 5.9 m, 아래 -1.7 m
const W = 560, H = 400, LX = 70, RX = W - 70, CX = W / 2;
const yOf = (x) => 24 + ((5.9 - x) / 7.6) * (H - 48);

function card(id, c) {
  const el = $(id);
  if (!c) { el.innerHTML = ""; return; }
  const tone = c.tone || "none";
  const pct = c.limit && c.elapsed != null ? Math.min(100, (100 * c.elapsed) / c.limit) : 0;
  el.innerHTML = `<div class="h"><span>${esc(c.name)}</span><span class="num">경과 ${mmss(c.elapsed)}${c.limit ? " / 기준 " + mmss(c.limit) : ""}</span></div>
    <span class="st t-${tone}">${esc(c.state)}</span><span class="dt">${esc(c.detail)}</span>
    <div class="bar"><i style="width:${pct}%;background:var(${TONE_VAR[tone] || "--ok"})"></i></div>`;
}

function map(s) {
  const g = s.geometry, o = [];
  const armC = "#D2A76A", grey = "#8193AB";
  for (const rx of [LX, RX]) o.push(`<rect x="${rx - 4}" y="14" width="8" height="${H - 28}" rx="4" fill="#4A6080"/>`);
  o.push(`<text x="${LX}" y="${H - 2}" fill="${css("--muted")}" font-size="14" text-anchor="middle">좌측 레일</text>
          <text x="${RX}" y="${H - 2}" fill="${css("--muted")}" font-size="14" text-anchor="middle">우측 레일</text>`);
  for (const xm of [4, 2, 0]) o.push(`<text x="${LX + 62}" y="${yOf(xm) + 5}" fill="${css("--dim")}" font-size="14" text-anchor="middle">x ${xm} m</text>`);
  // 차: 실은 AMR의 x를 따른다
  const amr = (s.amrs || []).find((a) => a.amr === s.active_amr);
  let hubs = {};
  if (amr && amr.carrying) {
    const cx = amr.x, half = g.body_length / 2, top = yOf(cx + half), bot = yOf(cx - half);
    const front = cx + (g.front_hub_x - g.dock_x), rear = cx + (g.rear_hub_x - g.dock_x);
    hubs = { FL: [CX - 95, yOf(front)], FR: [CX + 95, yOf(front)], RL: [CX - 95, yOf(rear)], RR: [CX + 95, yOf(rear)] };
    o.push(`<rect x="${CX - 95}" y="${top}" width="190" height="${bot - top}" rx="40" fill="#7F93AE" stroke="#A9B9CE" stroke-width="2"/>
      <rect x="${CX - 62}" y="${yOf(cx + 0.35)}" width="124" height="${yOf(cx - 1.05) - yOf(cx + 0.35)}" rx="10" fill="#2E415C"/>
      <text x="${CX}" y="${yOf(cx + 0.35) + 30}" fill="${css("--text")}" font-size="16" font-weight="600" text-anchor="middle">${esc(s.order || "차량")}</text>
      <text x="${CX}" y="${yOf(cx + 0.35) + 54}" fill="${css("--ok")}" font-size="14" text-anchor="middle">${esc(amr.amr)} · ${esc(amr.step)}</text>
      <text x="${CX}" y="${top - 6}" fill="${css("--sub")}" font-size="14" text-anchor="middle">▲ 전방(전륜)</text>`);
    const wc = { picked: css("--none"), mounted: css("--wait"), fastened: css("--ok") };
    for (const [w, [hx, hy]] of Object.entries(hubs)) {
      const st = s.wheels[w];
      const c = wc[st] || "#5F7390";
      const fill = st === "mounted" || st === "fastened" ? c : "none";
      o.push(`<rect x="${hx - 11}" y="${hy - 24}" width="22" height="48" rx="5" fill="${fill}" stroke="${c}" stroke-width="3" ${st === "none" ? 'stroke-dasharray="4 4"' : ""}/>
        <text x="${CX + (hx < CX ? -60 : 60)}" y="${hy + 5}" fill="${css("--text")}" font-size="14" text-anchor="middle">${w}</text>`);
    }
  }
  // 캐리지: 실선 = 현재 x, 점선 = 목표
  const car = s.carriages || {};
  const items = [["rail_left", LX, -1, "장착"], ["frail_left", LX, -1, "체결"], ["rail_right", RX, 1, "장착"], ["frail_right", RX, 1, "체결"]];
  const alertDev = new Set((s.alerts || []).filter((a) => a.stall).map((a) => a.device));
  const devName = { rail_left: "좌측 장착 캐리지", frail_left: "좌측 체결 캐리지", rail_right: "우측 장착 캐리지", frail_right: "우측 체결 캐리지" };
  const pos = {};
  for (const [k, rx, side, label] of items) {
    const c = car[k];
    if (!c || c.x == null) continue;
    const y = yOf(c.x);
    pos[k] = [rx, y];
    // 같은 레일의 두 캐리지가 가까우면 라벨을 위(장착)·아래(체결)로 나눠 겹치지 않게 한다
    const mate = car[k === "rail_left" ? "frail_left" : k === "frail_left" ? "rail_left" : k === "rail_right" ? "frail_right" : "rail_right"];
    const near = mate && mate.x != null && Math.abs(yOf(mate.x) - y) < 36;
    // 화면에서 위에 있는 캐리지가 위 글자(y-4), 아래 캐리지가 아래 글자(y+16): 장착이 체결보다 아래에 있어도 겹치지 않는다
    const above = near && (yOf(mate.x) > y || (yOf(mate.x) === y && label === "장착"));
    const ly = near ? (above ? y - 4 : y + 16) : y + 5;
    const stalled = alertDev.has(devName[k]);
    const col = stalled ? css("--stall") : c.moving ? css("--wait") : grey;
    const tgt = c.moving ? (c.target || (c.pos === "F" ? "R" : c.pos === "R" ? "F" : null)) : null;
    if (tgt && g.carriage_x[tgt] != null) {
      const ty = yOf(g.carriage_x[tgt]);
      o.push(`<rect x="${rx - 18}" y="${ty - 18}" width="36" height="36" rx="6" fill="none" stroke="${col}" stroke-width="2" stroke-dasharray="5 4"/>
              <line x1="${rx}" y1="${y}" x2="${rx}" y2="${ty}" stroke="${col}" stroke-width="2" stroke-dasharray="4 4"/>`);
    }
    o.push(`<rect x="${rx - 16}" y="${y - 16}" width="32" height="32" rx="6" fill="${col}"/>
      <text x="${rx + side * 26}" y="${ly}" fill="${col === grey ? css("--sub") : col}" font-size="14" text-anchor="${side < 0 ? "end" : "start"}">${label} ${esc(c.pos || "")}${tgt ? " → " + tgt : ""}</text>`);
  }
  // 작업 중인 팔: 캐리지 → 바퀴
  for (const [slot, wheel] of Object.entries(s.working || {})) {
    const [kind, side] = slot.split("_");
    const from = pos[(kind === "mount" ? "rail_" : "frail_") + side];
    const to = hubs[wheel];
    if (!from || !to) continue;
    const tx = to[0] + (side === "left" ? -11 : 11);
    const ex = (from[0] + tx) / 2 + (side === "left" ? -10 : 10), ey = (from[1] + to[1]) / 2 - 30;
    o.push(`<polyline points="${from[0]},${from[1]} ${ex},${ey} ${tx},${to[1]}" fill="none" stroke="${armC}" stroke-width="7" stroke-linejoin="round"/>
            <circle cx="${ex}" cy="${ey}" r="7" fill="${armC}"/>`);
  }
  $("cell").innerHTML = o.join("");
  $("mapTitle").textContent = s.order ? `차량 ${s.order}` : "차량 없음";
  $("amrs").innerHTML = (s.amrs || []).map((a) => `<span><b>${esc(a.amr)}</b>${esc(a.step ?? "—")}${a.safety && a.safety !== "clear" ? ` · <span class="t-safety">안전 ${esc(a.safety)}</span>` : ""}</span>`).join("") || '<span class="muted">AMR 미수신</span>';
}

function render(s) {
  const ovTone = { "가동 중": "ok", "대기": "wait", "정체": "stall", "고장": "fault" }[s.overall] || "none";
  $("kOverall").textContent = s.received ? s.overall : "미수신";
  $("kOverall").className = "val t-" + (s.received ? ovTone : "none");
  $("kOverallSub").textContent = s.alerts.length ? `${s.alerts[0].device} · ${s.alerts[0].task}` : "이상 없음";
  $("kOrder").textContent = s.order || "—";
  $("kStage").textContent = s.order_stage ? { bring: "입고·작업", discharge: "출고" }[s.order_stage] || s.order_stage : "대기 주문 없음";
  $("kDone").textContent = `${s.kpi.done} 대`;
  $("kRate").textContent = s.kpi.rate == null ? "—" : `${s.kpi.rate} %`;
  $("kAlerts").textContent = `${s.kpi.alerts} 건`;
  $("kAlerts").className = "val" + (s.kpi.alerts ? " t-" + SEV_TONE[s.alerts[0].severity] : "");
  $("kAlertsSub").textContent = s.alerts.map((a) => a.severity).join(" · ") || "없음";
  for (const k of ["mount_left", "fasten_left", "mount_right", "fasten_right"]) card(k, s.cards[k]);
  map(s);
  $("chips").innerHTML = ["AMR", "장착", "체결"].map((k) =>
    `<div class="prow"><span>${k}</span>${(s.chips[k] || []).map((c) => `<span class="c ${c.state}">${esc(c.label)}</span>`).join("")}</div>`).join("");
  $("fRos").className = "dot " + (s.received ? "ok" : "none");
  $("fRos").textContent = s.received ? "ROS 2 수신" : "ROS 2 미수신";
  $("fHold").className = "dot " + (s.hold === "run" ? "ok" : "stall");
  $("fHold").textContent = s.hold === "run" ? "셀 운전" : `일시정지 ${s.hold}`;
  const e = s.events[0];
  $("fEvent").textContent = e ? `최근: ${e.slot ? e.slot + " · " : ""}${e.text}` : "최근 사건 없음";
}

CT.start(render);
