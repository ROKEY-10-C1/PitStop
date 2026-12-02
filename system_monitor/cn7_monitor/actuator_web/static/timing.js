'use strict';
views.timing=['공정 시간 분석','공정별 소요 시간과 선행 작업 때문에 기다린 시간을 구분해 비교합니다.'];
icons.timing='<circle cx="12" cy="13" r="8"/><path d="M12 8v5l3 2M9 2h6"/>';
const timingState={source:'local',choices:null,id:null,data:null,busy:false,error:'',reportKey:null,request:0};
function timingSeconds(value){return value==null?'미기록':num(value,3)+' 초';}
function timingCard(title,value,note){return `<article class="metric-card"><div class="metric-label">${title}</div><div class="metric-value">${value==null?'—':num(value,3)}${value==null?'':'<small>초</small>'}</div><p class="metric-foot">${note}</p></article>`;}
function timingPage(){
 queueMicrotask(ensureTiming);
 const t=timingState,d=t.data,s=d?.summary;
 return `<div class="chart-toolbar timing-controls"><label>기록 원본 <select id="timing-source"><option value="local" ${t.source==='local'?'selected':''}>저장 DB·MCAP · 오프라인</option><option value="database" ${t.source==='database'?'selected':''}>중앙 PostgreSQL DB · 온라인</option></select></label><select id="timing-run" aria-label="시간을 분석할 기록">${(t.choices||[]).map(c=>`<option value="${esc(c.id)}" ${c.id===t.id?'selected':''}>${esc(c.name)}</option>`).join('')||'<option value="">기록 선택</option>'}</select><button class="button secondary small" id="timing-refresh" ${t.busy?'disabled':''}>목록·분석 새로고침</button></div>
 <p class="muted">기본값은 <b>오프라인 보관본</b>입니다. 서버 연결 없이 저장된 공정 기록을 분석합니다. 중앙 DB 선택 시에만 <b>DB 조회</b> 탭의 주소로 접속합니다. MCAP은 <b>기록 가져오기</b>로 불러온 뒤 선택하세요. 같은 실행·관측 세션만 묶습니다.</p>
 ${t.error?`<div class="info-bar orange" role="alert">${esc(t.error)}</div>`:''}
 ${t.busy?'<p class="muted" role="status">실제 기록을 읽고 시간을 계산하는 중…</p>':''}
 ${!d?`<section class="card"><div class="empty"><h3>${t.busy?'기록 확인 중':t.choices?.length?'분석할 기록을 선택하세요':'분석할 기록이 없습니다'}</h3><p>시작·종료가 있는 실제 기록만 계산합니다. 미기록 시간을 0으로 채우지 않습니다.</p></div></section>`:`
 <div class="timing-cards">${timingCard('로봇 공정 총시간',s.observed_total_s,'첫 로봇 시작 → 마지막 로봇 종료 · 관측 범위')}${timingCard('명령 처리 시간',s.command_union_s,'병렬 구간 중복 제외 · 내부 대기 포함')}${timingCard('선행 작업 대기 · 병목',d.dependency?.total_s,d.dependency?.recorded?(d.dependency.complete?'대기 기록 수집 완료 · 중복 제외':'일부 관측값 · 전체 대기 시간 미확정'):'미측정 · 대기 시작·해제·선행 작업 기록 필요')}${timingCard('전체 실행 기록 시간',s.recorded_run_total_s,'DB 실행 범위 · AMR 충전 복귀까지 포함 가능')}</div>
 <p class="inline-note"><b>병목: 다음 작업이 준비됐지만 선행 작업이 끝나지 않아 기다린 시간.</b> 명령 사이 공백이나 가장 오래 걸린 공정을 병목으로 간주하지 않습니다.</p>
 <div class="info-bar"><b>${esc(d.name)}</b><br>${esc(d.scope)} · ${esc(d.basis)} · 관측 구간 ${d.interval_count}개${s.cell_work_s==null?'':`<br>참고: 도킹 → 언도크 ${timingSeconds(s.cell_work_s)}`}</div>
 ${timingGraphs(d)}
 <section class="card timing-section"><div class="card-head"><div><h3>공정별 걸린 시간</h3><p>구간 길이는 해당 공정의 첫 시작부터 마지막 종료까지입니다. 병렬 공정의 시간을 합쳐 전체 시간으로 쓰지 않습니다.</p></div></div><div class="table-wrap"><table><thead><tr><th>공정</th><th>구간 길이</th><th>좌측 처리</th><th>우측 처리</th><th>선행 작업 대기</th><th>기록 수</th></tr></thead><tbody>${d.processes.map(p=>`<tr><td>${esc(p.name)}</td><td><b>${timingSeconds(p.elapsed_s)}</b></td><td>${timingSeconds(p.left_s)}</td><td>${timingSeconds(p.right_s)}</td><td>${p.dependency_wait_s==null?'미측정':timingSeconds(p.dependency_wait_s)}</td><td>${p.count}</td></tr>`).join('')||'<tr><td colspan="6">시작·종료가 있는 단계 기록이 없습니다.</td></tr>'}</tbody></table></div></section>
 <section class="card timing-section"><div class="card-head"><div><h3>로봇별 명령 처리·공백 (참고)</h3><p>네 로봇을 같은 관측 범위에서 비교합니다. 한 번도 기록되지 않은 장치는 미기록입니다.</p></div></div><div class="table-wrap"><table><thead><tr><th>로봇</th><th>명령 처리</th><th>명령 공백 · 병목 아님</th><th>단계 수</th></tr></thead><tbody>${d.actors.map(a=>`<tr><td>${esc(a.name)}</td><td>${timingSeconds(a.command_s)}</td><td>${timingSeconds(a.gap_s)}</td><td>${a.count}</td></tr>`).join('')}</tbody></table></div><div class="card-body">${timingBars(d)}</div></section>
 <div class="timing-notes">${d.warnings.map(w=>`<p>• ${esc(w)}</p>`).join('')}</div>`}`;
}
function timingBars(data){
 const start=data.summary.start_s,end=data.summary.end_s;
 if(start==null)return '';
 const span=Math.max(.001,end-start),colors=['#328fbd','#3b9e89','#8b78bc','#d99c44'];
 return `<p class="muted">막대: 명령 처리 구간 / 빈 부분: 기록 공백 · 같은 가로 위치가 같은 시각입니다.</p>${data.actors.map((a,i)=>`<div class="timing-lane"><span>${esc(a.name)}</span><div class="timing-track">${a.intervals.slice(0,300).map(([x,y])=>`<i style="left:${Math.max(0,(x-start)/span*100)}%;width:${Math.max(.15,(y-x)/span*100)}%;background:${colors[i]}" title="${num(x,3)}~${num(y,3)}초"></i>`).join('')}</div></div>`).join('')}<p class="muted">관측 시각 ${num(start,3)} → ${num(end,3)}초 · 각 로봇 막대는 최대 300구간 표시</p>`;
}
function resetTiming(){resetTimingGraphs();timingState.request++;Object.assign(timingState,{choices:null,id:null,data:null,busy:false,error:'',reportKey:null});render();}
function ensureTiming(){
 if(state.view!=='timing'||timingState.busy)return;
 if(timingState.choices===null)return loadTimingChoices();
 if(timingState.id&&timingState.reportKey!==timingState.source+':'+timingState.id)return loadTimingReport();
}
async function loadTimingChoices(){
 const t=timingState,token=++t.request,source=t.source;t.busy=true;t.error='';render();
 try{const data=await api('timing/runs?source='+encodeURIComponent(source));if(token!==t.request)return;
 t.choices=data.choices;t.id=(data.choices.find(c=>c.has_timing)||data.choices[0])?.id||null;t.data=null;t.reportKey=null;
 }catch(e){if(token!==t.request)return;t.error=e.message;t.choices=[];t.id=null;t.data=null;}
 finally{if(token===t.request){t.busy=false;if(state.view==='timing')render();}}
}
async function loadTimingReport(){
 const t=timingState,token=++t.request,source=t.source,id=t.id;t.busy=true;t.error='';t.reportKey=source+':'+id;render();
 try{const data=await api('timing/report?source='+encodeURIComponent(source)+'&id='+encodeURIComponent(id));if(token!==t.request)return;t.data=data;}
 catch(e){if(token!==t.request)return;t.error=e.message;t.data=null;}
 finally{if(token===t.request){t.busy=false;if(state.view==='timing')render();}}
}
document.addEventListener('change',e=>{
 if(e.target.id==='timing-source'){timingState.source=e.target.value;resetTiming();}
 if(e.target.id==='timing-run'){timingGraphState.segment=null;timingState.request++;timingState.id=e.target.value;timingState.reportKey=null;timingState.data=null;timingState.busy=false;timingState.error='';render();}
});
document.addEventListener('click',e=>{if(e.target.closest('#timing-refresh'))resetTiming();});
