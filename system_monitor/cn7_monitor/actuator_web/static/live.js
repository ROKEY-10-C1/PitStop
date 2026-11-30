'use strict';
views.live=['ROS2 실시간 관측','수신한 관절 상태와 실제 피드백을 자동 갱신합니다. 설정 변경은 로봇에 전송되지 않습니다.'];
icons.live='<path d="M2 12h4l3-8 5 16 3-8h5"/>';
const liveState={slot:'fasten_left',joint:0,channel:0,metric:'dq_deg_s',busy:false,saved:null,last:null};
const liveNames={mount_left:'좌측 장착',mount_right:'우측 장착',fasten_left:'좌측 체결',fasten_right:'우측 체결'};
const liveMetrics={dq_deg_s:['관절 속도','도/초'],q_deg:['관절 각도','도'],joint_torque_nm:['관절 토크','N·m'],
 spindle_rpm:['너트 회전 속도','RPM'],force_n:['누르는 힘','N'],gap_mm:['허브 간격','mm'],
 radial_mm:['중심 어긋남','mm'],tilt_deg:['바퀴 기울기','도'],seat_error_mm:['너트 위치 오차','mm'],
 axis_error_deg:['중심축 오차','도'],nut_drift_mm:['후퇴 후 너트 위치 변화','mm'],turns:['너트 회전수','회전']};
if(new URLSearchParams(location.search).has('embedded')){
 document.body.classList.add('embedded');state.view='live';
 $('.sidebar-bottom b').textContent='ROS2 수신과 로컬 분석';
 $('.local-badge').textContent='READ ONLY';
 if(catalogue)render();
}
function livePage(){return `<div class="info-bar">실제 수신만 표시합니다. 명령과 대응 응답을 모두 관측한 로봇 단계는 <b>실험 기록</b>에 자동 저장합니다. 리모컨의 가상 신호는 수집하지 않습니다.</div>
 <div class="live-slots">${Object.entries(liveNames).map(([id,name])=>`<button class="button ${id===liveState.slot?'primary':'secondary'}" data-live-slot="${id}">${name}</button>`).join('')}</div>
 <section class="card"><div class="card-body"><div class="section-head"><h2 id="live-status">ROS2 수신 상태 확인 중</h2><span class="badge" id="live-age">미수신</span></div><p id="live-detail" class="muted"></p><p id="live-context"></p><p id="live-warning" class="form-error"></p><div class="live-metrics" id="live-metrics"></div></div></section>
 <div class="two-col live-charts"><section class="card"><div class="card-head"><h3>시간별 실제 측정값</h3><span class="badge orange">실제 수신</span></div><div class="card-body"><div class="chart-toolbar"><select id="live-metric">${Object.entries(liveMetrics).map(([id,[label]])=>`<option value="${id}" ${id===liveState.metric?'selected':''}>${label}</option>`).join('')}</select><select id="live-channel">${Array.from({length:6},(_,i)=>`<option value="${i}" ${i===liveState.joint?'selected':''}>관절 ${i+1}</option>`).join('')}</select></div><div class="legend"><span class="actual">실제값</span><span class="before">발행된 목표값이 있을 때만 비교</span></div><div id="live-chart"></div><p id="live-unit-note" class="chart-note"></p></div></section>
 <section class="card"><div class="card-head"><h3>수신과 저장 상태</h3></div><div class="card-body"><div id="live-diagnostics"></div><details><summary>수신한 관절 이름과 연결 확인</summary><pre id="live-joints"></pre></details><p class="chart-note">관절 이름이 설정과 다르면 배열 순서로 추측하지 않습니다. 모니터 탭 위의 수집 설정 파일에서 이름을 맞춘 뒤 다시 연결하세요.</p><p class="chart-note">현재 발행되지 않는 목표 관절값·적용 파라미터·너트 회전축 이름은 미수신입니다. 관절 토크를 누르는 힘으로 바꾸어 표시하지 않습니다.</p></div></section></div>`;}
function liveValue(fields,key,index){const f=fields[key];if(!f)return '미수신';const v=Array.isArray(f.value)?f.value[index]:f.value;return `${num(v,3)}<small>${f.stale?'마지막 관측':'수신값'} · ${num(f.age_s,1)}초 전</small>`;}
function drawLive(data){
 if(state.view!=='live'||!$('#live-status'))return;
 if(!data.available){$('#live-status').textContent='중앙 모니터 연결 필요';$('#live-detail').textContent=data.detail;return;}
 const s=data.selected,f=s.fields,connected=data.connection==='CONNECTED';
 $('#live-status').textContent=connected?(s.stale?'ROS2 연결됨 · 해당 로봇 수신 지연':'ROS2 실시간 관측 중'):(data.connection==='LOCAL_TEST'?'가상 신호 모드 · 실제 로그 수집 안 함':'ROS2 연결 대기');
 $('#live-age').textContent=s.age_s==null?'미수신':`${num(s.age_s,1)}초 전 · ${s.stale?'마지막 관측':'수신 중'}`;
 $('#live-detail').textContent=data.detail||'';
 $('#live-context').textContent=`${liveNames[s.slot]} · 바퀴 ${s.wheel||'식별 대기'} · 단계 ${s.phase} · ${s.status}`;
 $('#live-warning').textContent=s.warning||data.error||'';
 const cards=[['관절 '+(liveState.joint+1)+' 각도','q_deg','도'],['관절 '+(liveState.joint+1)+' 속도','dq_deg_s','도/초'],['누르는 힘','force_n','N'],['허브 간격','gap_mm','mm'],['바퀴 기울기','tilt_deg','도'],['너트 위치 오차','seat_error_mm','mm']];
 $('#live-metrics').innerHTML=cards.map(([name,key,unit])=>`<div class="live-metric"><span>${name} <em>${unit}</em></span><strong>${liveValue(f,key,liveState.joint)}</strong></div>`).join('');
 const key=liveState.metric,[label,unit]=liveMetrics[key],isJoint=['q_deg','dq_deg_s','joint_torque_nm'].includes(key),isSpindle=['spindle_rpm','turns'].includes(key);
 const index=isJoint?liveState.joint:liveState.channel,channel=$('#live-channel');
 channel.hidden=!(isJoint||isSpindle);
 if(channel.dataset.kind!==(isJoint?'joint':'spindle')){channel.dataset.kind=isJoint?'joint':'spindle';channel.innerHTML=Array.from({length:isJoint?6:5},(_,i)=>`<option value="${i}">${isJoint?'관절':'너트 축'} ${i+1}</option>`).join('');}
 channel.value=String(index);
 const value=(p,k)=>Array.isArray(p[k])?p[k][index]:(typeof p[k]==='number'?p[k]:null);
 const target={q_deg:'q_target_deg',dq_deg_s:'dq_target_deg_s',spindle_rpm:'spindle_target_rpm'}[key];
 const observed=data.points.filter(p=>value(p,key)!=null).map(p=>[p.t,value(p,key)]);
 const series=[{color:'#e68a48',points:observed}];
 if(target)series.unshift({color:'#7989b8',points:data.points.filter(p=>value(p,target)!=null).map(p=>[p.t,value(p,target)])});
 $('#live-chart').innerHTML=chart(series,{unit:label+' ('+unit+')',height:240});
 $('#live-unit-note').textContent=`최근 ${data.window_s}초 범위의 현재 바퀴 관측입니다. JointState rad→도, rad/s→도/초. 이벤트 수치는 발생 시점에만 표시하며 선 사이의 측정값은 만들지 않습니다.`;
 $('#live-diagnostics').innerHTML=`<div class="insight-line"><span>해당 로봇 수신</span><strong>${s.count}건</strong></div><div class="insight-line"><span>단계 기록 자동 저장</span><strong>${data.saved}건</strong></div><div class="insight-line"><span>수집 큐 / 누락 / 해석 거절</span><strong>${data.queue_size} / ${data.dropped} / ${data.rejected}</strong></div><p class="muted">관측 세션 ${esc(data.epoch.slice(0,8))} · 공정 식별 ${esc(data.identity?.join(' / ')||'미수신')}</p><p class="muted">누락 또는 중간 접속이 있는 관측을 전체 공정의 성공률이나 총시간으로 추정하지 않습니다.</p>`;
 $('#live-joints').textContent=s.joint_names.length?s.joint_names.join('\n'):'아직 관절 이름을 받지 못했습니다.';
}
async function pollLive(){
 if(liveState.busy||!['live','history'].includes(state.view))return;liveState.busy=true;
 try{const res=await fetch('/api/live?slot='+encodeURIComponent(liveState.slot));if(!res.ok)throw Error('실시간 API 오류');const data=await res.json();liveState.last=data;drawLive(data);
 if(data.available&&data.saved!==liveState.saved){const previous=liveState.saved;liveState.saved=data.saved;state.items=await api('items');if(previous!=null&&state.view==='history'&&!state.record)render();}
 }catch(e){if($('#live-status'))$('#live-status').textContent='분석 연결 확인 필요';}finally{liveState.busy=false;}
}
document.addEventListener('click',e=>{const button=e.target.closest('[data-live-slot]');if(button){liveState.slot=button.dataset.liveSlot;state.robot=liveState.slot.split('_')[0];render();pollLive();}const robot=e.target.closest('[data-robot]');if(robot&&state.view==='live'){liveState.slot=robot.dataset.robot+'_'+liveState.slot.split('_')[1];render();pollLive();}});
document.addEventListener('change',e=>{if(e.target.id==='live-metric'){liveState.metric=e.target.value;if(liveState.last)drawLive(liveState.last);}if(e.target.id==='live-channel'){if(['q_deg','dq_deg_s','joint_torque_nm'].includes(liveState.metric))liveState.joint=Number(e.target.value);else liveState.channel=Number(e.target.value);if(liveState.last)drawLive(liveState.last);}});
setInterval(pollLive,500);
