'use strict';
views.remote=['액추에이터 파라미터 실험 및 분석','외부 Isaac PC에서 기존 공정을 실제로 실행하고, ROS2 MCAP 측정 기록으로 비교합니다.'];
const remoteState={data:null,draft:null,loading:false,pending:false,error:'',robot:'fasten_left',seed:42,joint:'',parameter:'',value:'',idle:false,before:'',after:'',result:null,metric:'q_deg',analysisJoint:'joint_1',timer:null,token:0};
const remoteNames={mount_left:'좌측 장착 로봇',mount_right:'우측 장착 로봇',fasten_left:'좌측 체결 로봇',fasten_right:'우측 체결 로봇'};
const remoteParams={stiffness:'Stiffness',damping:'Damping',max_effort:'Maximum Effort',max_velocity:'Maximum Velocity'};
const remoteStages={connecting:'SSH 연결 중',initializing:'실제 Isaac 초기화 중',inspecting:'실제 설정 조회 중',running:'실제 시뮬레이션 실행 중',importing:'ROS2 MCAP 회수·분석 중',completed:'작업 완료',environment_checked:'SSH·환경 파일 확인',failed:'실패',cancelled:'중단됨'};
function remoteExperimentsPage(){
 queueMicrotask(ensureRemote);const r=remoteState,d=r.data||{},p=d.profile;
 const profile=p&&p.robot===r.robot&&p.seed===Number(r.seed)?p:null;
 const joints=profile?.joints||[];
 if(joints.length&&!joints.some(j=>j.name===r.joint))r.joint=joints[0].name;
 const selected=joints.find(j=>j.name===r.joint),params=selected?.parameters||[];
 if(params.length&&!params.some(p=>p.name===r.parameter))r.parameter=params.find(p=>p.writable)?.name||params[0].name;
 const parameter=params.find(p=>p.name===r.parameter);
 const task=(d.tasks||[]).find(t=>t.id===d.active)||(d.tasks||[]).at(-1),active=!!d.active;
 const baseline=(d.records||[]).some(i=>i.metadata?.manifest?.fingerprint===profile?.fingerprint&&!i.metadata?.manifest?.applied&&profile);
 const current=task?.manifest||task?.outcome?.manifest;
 const busy=r.pending||active;
 return `<div class="remote-status"><section class="card"><div class="card-body"><h3>${profile?'실제 관절 설정 조회 완료':d.environment?'SSH 연결·환경 파일 확인됨':'원격 PC 연결 미확인'}</h3><p class="muted">${d.environment?esc(d.environment.hostname)+' · '+esc(d.environment.repo):'네트워크 연결과 Isaac 실행 가능 여부를 각각 확인합니다.'}</p><p class="muted">${d.environment?.isaac_version?'설치 버전: '+esc(d.environment.isaac_version):'설치 버전 미확인 · Git 문서는 Isaac Sim 5.1 계열 기준'} · 실험 ROS Domain <b>101</b></p></div></section><section class="card"><div class="card-body"><h3>${task?esc(remoteStages[task.state]||task.state):'실험 대기'}</h3><p class="muted">${esc(task?.detail||'가상 실행 결과나 진행률을 생성하지 않습니다.')}</p>${task?.wall_elapsed_s!=null?`<p>실제 경과 ${num(task.wall_elapsed_s,1)}초</p>`:''}${task?.error?`<p class="form-error">${esc(task.error)}</p>`:''}${task?.cancel_error?`<p class="form-error">중단 전달 실패: ${esc(task.cancel_error)}</p>`:''}</div></section></div>
 ${r.error||d.config_error?`<div class="info-bar orange" role="alert">${esc(r.error||d.config_error)}</div>`:''}
 <section class="card timing-section"><div class="card-head"><div><h3>1. 원격 Isaac PC 연결</h3><p>기존 SSH 설정·키 인증을 사용합니다. 비밀번호와 임의 시스템 명령 입력은 제공하지 않습니다.</p></div><button class="button secondary small" data-remote-action="refresh">상태 새로고침</button></div><div class="card-body"><form id="remote-connection" class="form-grid">${[['host','SSH 접속 이름 또는 IP','10.10.0.2 · Git 문서상 후보, 접속 미확인'],['user','SSH 계정','비우면 기존 SSH 설정 사용'],['port','SSH 포트','22'],['repo','원격 cn7-map 경로','비우면 제한된 문서상 후보 경로만 검사'],['isaac_dir','원격 Isaac Sim 경로','비우면 ISAAC_SIM 또는 ~/isaacsim 검사']].map(([k,label,placeholder])=>`<label>${label}<input name="${k}" id="remote-config-${k}" value="${esc(r.draft?.[k]??'')}" placeholder="${esc(placeholder)}" ${busy?'disabled':''}></label>`).join('')}<div class="remote-actions"><button class="button secondary" ${busy?'disabled':''}>접속 설정 저장</button><button type="button" class="button primary" data-remote-action="probe" ${busy||!d.config?.host?'disabled':''}>SSH·실행 파일 확인</button></div></form><p class="muted">Git의 Isaac PC 후보는 10.10.0.2입니다. SSH 계정과 해당 PC의 저장소 경로는 문서에서 확정되지 않았습니다. 접속 정보는 이 PC의 설정 파일에만 저장합니다.</p></div></section>
 <section class="card timing-section"><div class="card-head"><div><h3>2. 실제 설정 조회 및 한 변수 실험</h3><p>기존 셀 시나리오·RS080N·제어기를 재사용합니다. 한 관절의 파라미터 하나만 변경합니다.</p></div></div><div class="card-body"><div class="form-grid"><label>실험 대상 로봇<select id="remote-robot" ${busy?'disabled':''}>${Object.entries(remoteNames).map(([key,label])=>`<option value="${key}" ${key===r.robot?'selected':''}>${label} · ${key}</option>`).join('')}</select></label><label>동일 조건 재현용 시드<input id="remote-seed" type="number" min="0" max="2147483647" step="1" value="${r.seed}" ${busy?'disabled':''}></label><label>기존 시나리오<input value="기존 통합 셀 · Headless · 최대 400 sim초" readonly></label><label>조회된 실제 관절<select id="remote-joint" ${!profile||busy?'disabled':''}>${joints.length?joints.map(j=>`<option value="${esc(j.name)}" ${j.name===r.joint?'selected':''}>${esc(j.name)} · DOF ${j.index}</option>`).join(''):'<option>실제 조회 후 선택 가능</option>'}</select></label></div>
 <label class="remote-idle"><input type="checkbox" id="remote-idle" ${r.idle?'checked':''}> 기존 공정 시뮬레이션을 종료했고 이 PC를 실험용으로 사용할 수 있습니다.</label><p class="muted">설정 조회도 Isaac을 잠깐 실행합니다. 같은 계정의 기존 Isaac 프로세스와 Domain 101의 /clock 발행자가 있으면 시작하지 않습니다.</p>
 <div class="remote-actions"><button class="button secondary" data-remote-action="inspect" ${busy||!r.idle||!d.environment?'disabled':''}>실제 관절 설정 조회</button><button class="button primary" data-remote-action="baseline" ${busy||!profile||!r.idle?'disabled':''}>기준 설정으로 실행</button><button class="button primary" data-remote-action="changed" ${busy||!profile||!r.idle||!baseline||!parameter?.writable||r.value===''?'disabled':''}>변경 설정으로 실행</button><button class="button secondary" data-remote-action="cancel" ${!active||!['initializing','running','inspecting'].includes(task?.state)?'disabled':''}>실험 중단</button></div>
 ${profile?`<p class="muted">실제 Prim: ${esc(profile.prim_path)} · 시드 ${profile.seed} · 코드 ${esc(profile.project_commit?.slice(0,8))}</p>`:'<p class="muted">실제 설정을 읽기 전에는 기본값이나 허용 범위를 만들어 표시하지 않습니다.</p>'}
 <div class="table-wrap"><table><thead><tr><th>파라미터</th><th>실제 기준값 · 읽기 전용</th><th>변경값</th><th>최근 작업 재조회</th><th>단위 · 출처</th></tr></thead><tbody>${params.map(p=>`<tr><td><label><input type="radio" name="remote-parameter" value="${p.name}" ${p.name===r.parameter?'checked':''} ${!p.writable||busy?'disabled':''}> ${remoteParams[p.name]||p.name}</label></td><td>${num(p.value,6)}</td><td>${p.name===r.parameter&&p.writable?`<input id="remote-change-value" type="number" min="0" step="any" value="${esc(r.value)}" placeholder="변경값 입력" ${busy?'disabled':''}>`:'—'}${p.writable?'':' · 변경 미지원'}</td><td>${num(current?.robot===r.robot?current?.parameters_after?.find(j=>j.name===r.joint)?.parameters.find(v=>v.name===p.name)?.value:null,6)}</td><td>${esc(p.unit)} · ${esc(p.source)} · ${esc(p.drive_type)}</td></tr>`).join('')||'<tr><td colspan="5">실제 설정 미조회 — Stiffness·Damping 등의 값을 임의로 채우지 않습니다.</td></tr>'}</tbody></table></div>
 ${current?.applied?`<div class="info-bar">실제 적용 재조회: ${esc(current.applied.joint)} · ${esc(remoteParams[current.applied.parameter])} ${num(current.applied.before,6)} → 요청 ${num(current.applied.requested,6)} / 읽은 값 ${num(current.applied.readback,6)}</div>`:''}<p class="muted">수정은 별도 실험 프로세스의 PhysX 런타임에만 적용합니다. 원본 USD를 저장하지 않고 종료 시 런타임을 폐기합니다. 초기 조건·코드·기준 설정이 조회 시점과 다르면 실행을 거부합니다.</p>
 </div></section>
 <section class="card timing-section"><div class="card-head"><div><h3>3. 실제 기준·변경 기록 비교</h3><p>완료한 원격 실험과 기존에 가져온 MCAP·JSON을 선택합니다. 기록이 없는 지표는 계산하지 않습니다.</p></div></div><div class="table-wrap joint-run-list"><table><thead><tr><th>기준</th><th>비교</th><th>기록</th><th>실험 조건</th></tr></thead><tbody>${(d.records||[]).map(i=>`<tr><td><input type="radio" name="remote-before" data-remote-record="before" value="${esc(i.id)}" ${i.id===r.before?'checked':''} ${i.id===r.after?'disabled':''}></td><td><input type="radio" name="remote-after" data-remote-record="after" value="${esc(i.id)}" ${i.id===r.after?'checked':''} ${i.id===r.before?'disabled':''}></td><td>${esc(i.name)}</td><td>${i.metadata?esc(i.metadata.manifest.robot)+' · 시드 '+i.metadata.seed+' · '+(i.metadata.manifest.applied?esc(remoteParams[i.metadata.manifest.applied.parameter])+' 변경':'기준 설정'):'기존 기록 · 초기 조건 별도 확인'}</td></tr>`).join('')||'<tr><td colspan="4">아직 실제 측정 기록이 없습니다.</td></tr>'}</tbody></table></div><div class="card-body"><div class="chart-toolbar"><label>분석 관절<select id="remote-analysis-joint">${(d.collection_joint_names?.[r.robot]||[]).map(n=>`<option ${n===r.analysisJoint?'selected':''}>${esc(n)}</option>`).join('')}</select></label><button class="button secondary" data-remote-action="compare" ${!r.before||!r.after||r.pending?'disabled':''}>선택 기록 비교</button></div>${remoteComparison(r.result)}</div></section>`;
}
function remoteComparison(d){
 if(!d)return '<p class="muted">비교할 두 실제 기록을 선택하세요. 목표 관절값이 없는 기록에서는 추종 오차·오버슈트·정착 시간을 계산하지 않습니다.</p>';
 const available={q_deg:['실제 관절각','°'],dq_deg_s:['실제 관절 속도','°/초'],derived_velocity_deg_s:['각도 기록에서 계산한 속도','°/초'],accel_deg_s2:['속도 기록에서 계산한 가속도','°/초²'],joint_torque_nm:['Effort · 의미 별도 확인','메시지 원시값']};
 const keys=Object.keys(available).filter(k=>d.series.every(s=>s.points.some(p=>Number.isFinite(p[k]))));
 if(!keys.includes(remoteState.metric))remoteState.metric=keys[0];
 return `<div class="info-bar ${d.same_initial_fingerprint?'':'orange'}">${d.same_initial_fingerprint?'초기 조건·기준 설정 지문이 일치합니다.':'초기 조건 일치 미확인 — 단일 파라미터 효과로 단정할 수 없습니다.'}</div>${keys.length?`<label>그래프<select id="remote-metric">${keys.map(k=>`<option value="${k}" ${k===remoteState.metric?'selected':''}>${available[k][0]}</option>`).join('')}</select></label>${remoteTrace(d.series,remoteState.metric,available[remoteState.metric][1])}`:'<p class="form-error">선택한 로봇·관절에 비교할 실제 시계열이 없습니다. 요약 DB 대신 관절 상태가 포함된 MCAP을 가져오세요.</p>'}
 <div class="table-wrap"><table><thead><tr><th>분석 지표</th><th>기준</th><th>비교</th><th>변화량</th><th>변화율</th><th>단위</th></tr></thead><tbody>${d.metrics.map(m=>`<tr><td>${m.name}</td><td>${num(m.before,4)}</td><td>${num(m.after,4)}</td><td>${num(m.delta,4)}</td><td>${m.percent==null?'계산 불가':num(m.percent,2)+'%'}</td><td>${m.unit}</td></tr>`).join('')}</tbody></table></div>${d.notes.map(n=>`<p class="muted">• ${esc(n)}</p>`).join('')}`;
}
function remoteTrace(series,key,unit){
 const values=series.flatMap(s=>s.points.filter(p=>Number.isFinite(p[key])).map(p=>p[key]));
 if(!values.length)return '';
 const W=900,H=310,L=65,T=20,R=25,B=45,lo=values.reduce((a,b)=>Math.min(a,b),Infinity),hi=values.reduce((a,b)=>Math.max(a,b),-Infinity),pad=Math.max((hi-lo)*.1,.01),min=lo-pad,max=hi+pad;
 const tmax=series.reduce((t,s)=>s.points.reduce((a,p)=>Math.max(a,p.t),t),.001),x=t=>L+t/tmax*(W-L-R),y=v=>T+(max-v)/(max-min)*(H-T-B);
 let svg=`<svg class="timing-line-chart" viewBox="0 0 ${W} ${H}" role="img" aria-label="실제 기준·변경 관절 시계열"><text x="${L}" y="12">${esc(unit)}</text>`;
 for(let i=0;i<=4;i++){const v=min+(max-min)*i/4;svg+=`<line x1="${L}" x2="${W-R}" y1="${y(v)}" y2="${y(v)}" stroke="#dce3df"/><text x="${L-7}" y="${y(v)+4}" text-anchor="end">${num(v,2)}</text><text x="${x(tmax*i/4)}" y="${H-12}" text-anchor="middle">${num(tmax*i/4,2)}초</text>`;}
 series.forEach((s,i)=>{let path='',last=null;for(const p of s.points){if(!Number.isFinite(p[key]))continue;path+=(last!=null&&p.t>last&&p.t-last<=.25?'L':'M')+x(p.t)+','+y(p[key])+' ';last=p.t;}svg+=`<path d="${path}" stroke="${i?'#d55e00':'#0072b2'}" stroke-width="2" fill="none"/>`;});
 return svg+'</svg><div class="timing-legend">'+series.map((s,i)=>`<span><i style="background:${i?'#d55e00':'#0072b2'}"></i>${esc(s.name)}</span>`).join('')+'</div>';
}
function ensureRemote(){if(remoteState.data===null&&!remoteState.loading)loadRemote();}
async function loadRemote(full=true){
 const r=remoteState;if(r.loading)return;r.loading=true;const token=++r.token;
 try{const d=await api('remote/status?records='+(full?'1':'0'));if(token!==r.token)return;const ended=r.data?.active&&!d.active;r.data={...d,records:d.records??r.data?.records??[]};r.draft??={...d.config};
  if(state.view==='remote'&&!document.activeElement?.matches('#content input,#content select'))render();
  clearTimeout(r.timer);if(d.active)r.timer=setTimeout(()=>loadRemote(false),1500);else if(ended)r.timer=setTimeout(()=>loadRemote(true),50);
 }catch(e){r.error=e.message;r.data??={};if(state.view==='remote')render();}finally{r.loading=false;}
}
async function remoteAction(action){
 const r=remoteState;r.pending=true;r.error='';render();
 try{
  if(action==='refresh'){await loadRemote();return;}
  if(action==='compare'){r.result=await api('remote/compare',{before:r.before,after:r.after,robot:r.robot,joint:r.analysisJoint});return;}
  if(action==='cancel'){await api('remote/cancel',{});return;}
  const payload={action:action==='baseline'||action==='changed'?'run':action,robot:r.robot,seed:Number(r.seed),idle_confirmed:r.idle};
  if(action==='changed')payload.change={joint:r.joint,parameter:r.parameter,value:Number(r.value)};
  await api('remote/start',payload);await loadRemote();
 }catch(e){r.error=e.message;}finally{r.pending=false;if(state.view==='remote')render();}
}
document.addEventListener('input',e=>{const r=remoteState;if(e.target.closest('#remote-connection')){r.draft??={};r.draft[e.target.name]=e.target.value;return;}if(e.target.id==='remote-change-value'){r.value=e.target.value;const button=document.querySelector('[data-remote-action=changed]');if(button&&r.data?.profile&&!r.data.active){const p=r.data.profile;button.disabled=!r.idle||!r.value||!(r.data.records||[]).some(i=>i.metadata?.manifest?.fingerprint===p.fingerprint&&!i.metadata?.manifest?.applied);}}if(e.target.id==='remote-seed')r.seed=e.target.value;});
document.addEventListener('change',e=>{const r=remoteState,id=e.target.id;
 if(id==='remote-robot'){r.robot=e.target.value;r.value='';r.result=null;render();}
 if(id==='remote-seed'){r.value='';render();}
 if(id==='remote-joint'){r.joint=e.target.value;r.value='';render();}
 if(e.target.name==='remote-parameter'){r.parameter=e.target.value;r.value='';render();}
 if(id==='remote-idle'){r.idle=e.target.checked;render();}
 if(e.target.dataset.remoteRecord){r[e.target.dataset.remoteRecord]=e.target.value;r.result=null;render();}
 if(id==='remote-analysis-joint'){r.analysisJoint=e.target.value;r.result=null;render();}
 if(id==='remote-metric'){r.metric=e.target.value;render();}
});
document.addEventListener('click',e=>{const button=e.target.closest('[data-remote-action]');if(button&&!button.disabled)remoteAction(button.dataset.remoteAction);});
document.addEventListener('submit',async e=>{if(e.target.id!=='remote-connection')return;e.preventDefault();const r=remoteState;r.error='';try{r.data=await api('remote/config',{...r.draft,port:Number(r.draft.port)});r.draft={...r.data.config};}catch(error){r.error=error.message;}render();});
