'use strict';
const timingGraphState={ids:null,reports:[],key:null,busy:false,error:'',metric:'elapsed_s',actor:'all',segment:null,request:0,listScroll:0};
const timingPalette=['#56b4e9','#0072b2','#e69f00','#d55e00','#cc79a7','#8e6bbf','#009e73','#80b918','#8797a4'];
const timingCategories=['전륜 타이어 파지·준비','전륜 장착','후륜 타이어 파지·준비','후륜 장착','전륜 체결','전륜 체결 후 너트 재장전','후륜 체결','후륜 체결 후 너트 재장전','레일 이동'];
const timingActors={mount_left:'좌측 장착',mount_right:'우측 장착',fasten_left:'좌측 체결',fasten_right:'우측 체결',rail_left:'좌측 레일',rail_right:'우측 레일'};
const timingSteps={prepare:'파지 준비',wait_tire:'타이어 대기',pick:'파지·들기',stage:'허브 바깥 대기',transfer:'허브 이동',align:'정렬',insert:'삽입',release:'해제·후퇴',home:'대기 자세 복귀',judge:'장착 확인',tighten:'체결',reload:'너트 재장전'};
function timingColor(name){const i=timingCategories.indexOf(name);return timingPalette[i<0?8:i];}
function timingSegments(data,actor='all'){
 const a=data.summary.start_s,b=data.summary.end_s;
 if(a==null||b==null||b<=a)return [];
 const rows=(data.work_intervals||[]).filter(r=>actor==='all'||r.actor===actor);
 const bounds=[...new Set([a,b,...rows.flatMap(r=>[Math.max(a,r.start),Math.min(b,r.end)]).filter(x=>x>=a&&x<=b)])].sort((x,y)=>x-y);
 return bounds.slice(0,-1).map((start,i)=>({start,end:bounds[i+1],rows:rows.filter(r=>r.start<bounds[i+1]&&r.end>start)}));
}
function timingProcessBlocks(d,actor='all'){
 const rows=(d.work_intervals||[]).filter(r=>actor==='all'||r.actor===actor),groups=new Map();
 for(const r of rows){if(!groups.has(r.category))groups.set(r.category,[]);groups.get(r.category).push(r);}
 const blocks=actor==='all'?(d.processes||[]).filter(p=>Number.isFinite(p.elapsed_s)&&p.elapsed_s>=0).map(p=>({name:p.name,duration:p.elapsed_s,start:p.start,rows:groups.get(p.name)||[]})):
 [...groups].map(([name,rs])=>({name,duration:Math.max(...rs.map(r=>r.end))-Math.min(...rs.map(r=>r.start)),start:Math.min(...rs.map(r=>r.start)),rows:rs}));
 return blocks.sort((a,b)=>(a.start??Infinity)-(b.start??Infinity));
}
function timingTimeline(d){
 const g=timingGraphState,parts=timingProcessBlocks(d,g.actor),span=parts.reduce((s,p)=>s+p.duration,0);
 const detail=g.segment==null?null:parts[g.segment];
 return `<section class="card timing-section"><div class="card-head"><div><h3>한 시뮬레이션의 작업 흐름</h3></div><select id="timing-actor" aria-label="작업 흐름 로봇">${Object.entries({all:'전체 로봇',...timingActors}).map(([k,v])=>`<option value="${k}" ${g.actor===k?'selected':''}>${v}</option>`).join('')}</select></div><div class="card-body">
 ${!parts.length?'<p class="muted">선택한 로봇의 공정 시간 기록이 없습니다.</p>':`<div class="timing-timeline timing-single-bar" aria-label="공정별 단일 누적 시간 막대">${parts.map((p,i)=>p.duration>0?`<button class="timing-segment" data-timing-segment="${i}" style="flex:${p.duration};background:${timingColor(p.name)}" aria-label="${esc(p.name)} ${num(p.duration,3)}초" title="${esc(p.name)} · ${num(p.duration,3)}초"></button>`:'').join('')}</div><div class="timing-scale"><span>0초</span><span>공정 시간 합계 ${num(span,3)}초</span></div>`}
 <div class="timing-legend">${parts.map(p=>`<span><i style="background:${timingColor(p.name)}"></i>${esc(p.name)} · ${num(p.duration,3)}초</span>`).join('')}</div>
 <p class="muted">공정 시작 순서로 시간을 이어 붙인 누적 막대입니다. 병렬 공정도 옆으로 나열하므로 실제 실행 경과 시간과 다를 수 있습니다. 미기록 시간은 채우지 않습니다.</p>
 ${detail?`<div class="timing-detail"><b>${esc(detail.name)} · ${num(detail.duration,3)}초</b>${detail.rows.map(r=>`<p>${esc(timingActors[r.actor]||r.actor)} · ${esc(timingSteps[r.step]||r.step)} — ${num(r.end-r.start,3)}초</p>`).join('')||'<p>세부 작업 기록은 없습니다.</p>'}</div>`:'<p class="muted">색 구간을 클릭하면 로봇·세부 작업·소요 시간을 확인합니다.</p>'}
 </div></section>`;
}
function timingCumulative(reports,metric){
 const runs=[...reports];
 const observed=[...new Set(runs.flatMap(r=>r.processes.filter(p=>p[metric]!=null).map(p=>p.name)))];
 const names=[...timingCategories.filter(n=>observed.includes(n)),...observed.filter(n=>!timingCategories.includes(n))];
 return {names,runs:runs.map(r=>{let sum=0;const points=names.map(name=>{
  const p=r.processes.find(p=>p.name===name),value=p?.[metric];
  const known=typeof value==='number'&&Number.isFinite(value)&&value>=0;
  if(known)sum+=value;
  return {name,value:known?value:null,total:sum,known};
 });return {...r,points,total:sum,incomplete:points.some(p=>!p.known)||Boolean(r.missing_processes?.length)};})};
}
function timingLineChart(reports,metric){
 const model=timingCumulative(reports,metric),{names,runs}=model;
 if(!names.length)return `<div class="empty"><h3>${metric==='dependency_wait_s'?'선행 작업 대기 시간 미측정':'공정 소요 시간 미기록'}</h3><p>측정되지 않은 시간은 0초로 채우지 않습니다.</p></div>`;
 const L=70,R=35,H=390,T=30,B=75,W=Math.max(850,L+R+names.length*115),max=Math.max(1,...runs.map(r=>r.total))*1.12;
 const x=i=>L+i*(W-L-R)/names.length,y=v=>T+(1-v/max)*(H-T-B);
 let svg=`<svg class="timing-line-chart timing-cumulative-chart" style="min-width:${W}px" viewBox="0 0 ${W} ${H}" role="img" aria-label="하나의 좌표축에서 시뮬레이션별 누적 시간 비교">`;
 svg+=`<text x="${L}" y="16">누적 시간 (초)</text>`;
 for(let i=0;i<=4;i++){const v=max*i/4;svg+=`<line x1="${L}" y1="${y(v)}" x2="${W-R}" y2="${y(v)}" stroke="#dce3df"/><text x="${L-9}" y="${y(v)+4}" text-anchor="end">${num(v,1)}</text>`;}
 for(let i=0;i<=names.length;i++)svg+=`<line x1="${x(i)}" y1="${T}" x2="${x(i)}" y2="${H-B}" stroke="#e9eeeb"/>`;
 names.forEach((n,i)=>{const lines=n.replace(' 타이어 파지·준비','|타이어 파지·준비').replace(' 체결 후 너트 재장전',' 체결 후|너트 재장전').split('|');svg+=`<text text-anchor="middle">${lines.map((s,k)=>`<tspan x="${(x(i)+x(i+1))/2}" y="${H-B+24+k*16}">${esc(s)}</tspan>`).join('')}</text>`;});
 runs.forEach((r,k)=>{const color=timingPalette[k%5];
  let path=`M${x(0)},${y(0)}`;
  r.points.forEach((p,i)=>{path+=` ${p.known?'L':'M'}${x(i+1)},${y(p.total)}`;});
  svg+=`<path class="timing-simulation-line" data-simulation="${esc(r.selection_id||r.name)}" d="${path}" fill="none" stroke="${color}" stroke-width="3"><title>${esc(r.name)}</title></path>`;
  r.points.forEach((p,i)=>{if(p.known)svg+=`<circle cx="${x(i+1)}" cy="${y(p.total)}" r="4.5" fill="${color}" tabindex="0"><title>${esc(r.name)} · ${esc(p.name)}: 구간 ${num(p.value,3)}초 / 누계 ${num(p.total,3)}초</title></circle>`;});
 });
 const legend=runs.map((r,k)=>`<span title="${esc(r.name)}"><i style="background:${timingPalette[k%5]}"></i>${esc(r.run_no!=null?'시뮬레이션 '+r.run_no:r.name)} · ${r.incomplete?'관측 누계':'합계'} ${num(r.total,3)}초</span>`).join('');
 return `<div class="timing-cumulative-scroll">${svg}</svg></div><div class="timing-legend">${legend}</div><p class="muted">한 그래프의 각 색상 선이 시뮬레이션 하나입니다. 점에 마우스를 올리면 해당 공정의 시간과 누계를 확인합니다. 0초는 수평, 미측정 구간은 선을 끊고 합산에서 제외합니다. 병렬 공정 시간을 더한 값이므로 실제 실행 경과 시간과는 다를 수 있습니다.</p>`;
}
function timingGraphs(d){
 const g=timingGraphState,t=timingState;
 if(g.ids===null)g.ids=recentAnalysisChoices(t.choices||[]).filter(c=>c.has_timing).slice(0,2).map(c=>c.id);
 queueMicrotask(ensureTimingComparison);
 queueMicrotask(()=>{const list=document.querySelector('.timing-run-checks');if(list)list.scrollTop=g.listScroll;});
 const waits=d.dependency?.intervals||[];
 return timingTimeline(d)+`<section class="card timing-section" id="timing-comparison"><div class="card-head"><div><h3>여러 시뮬레이션 비교 · 누적 시간</h3><p>가로: 공정 순서 · 세로: 누적 시간 · 색상 선: 시뮬레이션 · 최대 5개 · 선택 즉시 갱신</p></div><select id="timing-metric"><option value="elapsed_s" ${g.metric==='elapsed_s'?'selected':''}>공정별 소요 시간 누계</option><option value="dependency_wait_s" ${g.metric==='dependency_wait_s'?'selected':''}>선행 작업 대기 시간 누계</option></select></div><div class="card-body"><b>비교할 시뮬레이션 선택 (${g.ids.length}/5개)</b><div class="timing-run-checks">${(t.choices||[]).map(c=>`<label><input type="checkbox" data-timing-compare="${esc(c.id)}" ${g.ids.includes(c.id)?'checked':''} ${g.ids.length>=5&&!g.ids.includes(c.id)?'disabled':''}>${esc(c.name)}</label>`).join('')}</div>
 ${g.error?`<p role="alert">${esc(g.error)}</p>`:''}${g.busy?'<p class="muted">비교 기록 조회 중…</p>':!g.reports.length?'<p class="muted">비교할 기록을 선택하세요.</p>':timingLineChart(g.reports,g.metric)}<p class="muted">공정 소요 시간에는 내부 대기가 포함될 수 있습니다. 선행 작업 대기는 별도 기록이 있어야 분리됩니다.${g.reports.some(r=>r.dependency?.recorded&&!r.dependency?.complete)?' 대기 기록 일부만 수집된 실행은 관측된 값만 표시합니다.':''}</p></div></section>
 <section class="card timing-section"><div class="card-head"><div><h3>무엇을 기다렸는지 · 병목 원인</h3><p>다음 작업이 준비된 뒤, 선행 작업 완료를 기다린 구간입니다. 중복 대기는 전체 합계에서 한 번만 계산합니다.</p></div></div><div class="card-body">${waits.length?`<div class="table-wrap"><table><thead><tr><th>기다린 로봇·작업</th><th>기다린 선행 작업</th><th>대기 시간</th><th>시작 → 해제 (기록 시각)</th></tr></thead><tbody>${waits.map(w=>`<tr><td>${esc(timingActors[w.actor]||w.actor)} · ${esc(timingSteps[w.step]||w.step)}</td><td>${esc(typeof w.blocked_by==='object'?JSON.stringify(w.blocked_by):w.blocked_by)}</td><td>${timingSeconds(w.duration_s)}</td><td>${num(w.start,3)} → ${num(w.end,3)}초</td></tr>`).join('')}</tbody></table></div>`:'<p>미측정: 현재 기록에는 대기 시작·해제·선행 작업 정보가 없습니다. 어느 작업을 줄여야 하는지는 이 기록만으로 단정할 수 없습니다.</p>'}</div></section>`;
}
async function ensureTimingComparison(){
 const g=timingGraphState,t=timingState;if(state.view!=='timing'||g.ids===null)return;
 const key=JSON.stringify([t.source,g.ids]);if(g.key===key)return;
 g.key=key;const token=++g.request;g.error='';g.reports=[];
 if(!g.ids.length){g.busy=false;return;}g.busy=true;render();
 try{const result=await api('timing/compare',{source:t.source,ids:g.ids});if(token===g.request)g.reports=result.reports;}
 catch(e){if(token===g.request)g.error=e.message;}
 finally{if(token===g.request){g.busy=false;if(state.view==='timing')render();}}
}
function resetTimingGraphs(){Object.assign(timingGraphState,{ids:null,reports:[],key:null,busy:false,error:'',segment:null,listScroll:0,request:timingGraphState.request+1});}
document.addEventListener('change',e=>{
 const g=timingGraphState;
 if(e.target.id==='timing-actor'){g.actor=e.target.value;g.segment=null;render();}
 if(e.target.id==='timing-metric'){g.metric=e.target.value;render();}
 if(e.target.matches('[data-timing-compare]')){const id=e.target.dataset.timingCompare;
 g.listScroll=e.target.closest('.timing-run-checks').scrollTop;
 if(e.target.checked&&g.ids.length>=5){e.target.checked=false;g.error='최대 5개까지 비교할 수 있습니다.';render();return;}
 g.ids=e.target.checked?[...g.ids,id]:g.ids.filter(i=>i!==id);g.error='';render();}
});
document.addEventListener('click',e=>{const el=e.target.closest('[data-timing-segment]');if(el){timingGraphState.segment=Number(el.dataset.timingSegment);render();}});
