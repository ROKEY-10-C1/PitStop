'use strict';
if(new URLSearchParams(location.search).get('embedded')==='1')document.body.classList.add('embedded');
const $=(s,root=document)=>root.querySelector(s);
const esc=v=>String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const num=(v,d=2)=>v==null||!Number.isFinite(Number(v))?'—':Number(v).toLocaleString('ko-KR',{maximumFractionDigits:d});
const state={view:'timing',robot:'fasten'};
// Prefer execution time to file import order when cached fragments arrive later.
function recentAnalysisChoices(choices){
 const timestamp=c=>{const raw=c.started_at||c.start_time||c.created||(c.name||'').match(/\d{4}-\d{2}-\d{2}T[^\s·]+/)?.[0];const t=Date.parse(raw);return Number.isFinite(t)?t:null;};
 return [...choices].sort((a,b)=>{const x=timestamp(a),y=timestamp(b);return x===null||y===null?0:y-x;});
}
const views={},icons={compare:'<path d="M5 20V10m7 10V4m7 16V8M2 21h20"/>'};
let uploadFile,toastTimer,archiveInfo=null;
function archiveBanner(){return archiveInfo?.runs?`<div class="info-bar" id="offline-records-banner"><b>오프라인 보관 데이터 사용 가능</b> · 실행 ${archiveInfo.runs}개 / MCAP ${archiveInfo.mcap_files}개 / 관절 ${num(archiveInfo.joint_samples,0)}시점<br>저장 시각 ${esc(archiveInfo.captured_at||'미보관')} · 기본 분석은 저장본을 사용하며 서버·ROS2 연결이 필요하지 않습니다. 실시간 관측과 별개입니다.</div>`:'';}

async function api(path,payload){
 const response=await fetch('/api/'+path,payload===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(payload)});
 const data=await response.json();if(!response.ok)throw Error(data.error||'요청을 처리하지 못했습니다.');return data;
}
function toast(message){$('#toast').textContent=message;$('#toast').classList.add('show');clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('#toast').classList.remove('show'),3800);}
function render(){
 const labels={timing:'공정 시간 분석',joint_time:'관절 시간 비교',joint_load:'관절 부하 분석',remote:'원격 파라미터 실험'};
 $('#main-nav').innerHTML=['timing','joint_time','joint_load','remote'].map(id=>`<button class="nav-button ${state.view===id?'active':''}" data-view="${id}"><svg viewBox="0 0 24 24" aria-hidden="true">${icons[id]||icons.compare}</svg><span>${labels[id]}</span></button>`).join('');
 const view=views[state.view];
 $('#page-header').innerHTML=`<section class="page-heading"><div><span class="eyebrow">PROCESS & JOINT TIMING</span><h1>${view[0]}</h1>${state.view==='timing'?'':`<p>${view[1]}</p>`}</div><span class="chip">장착·체결 전체</span></section>`;
 $('#content').innerHTML=(state.view==='timing'?timingPage():state.view==='joint_time'?jointTimePage():state.view==='joint_load'?jointLoadPage():remoteExperimentsPage());
 $('#commit-footer').textContent='실제 기록 기반 · 로컬 분석';
}
document.addEventListener('click',e=>{
 const nav=e.target.closest('[data-view]');if(nav&&['timing','joint_time','joint_load','remote'].includes(nav.dataset.view)){state.view=nav.dataset.view;render();window.scrollTo({top:0});}
 const close=e.target.closest('[data-close]');if(close)document.getElementById(close.dataset.close)?.close();
});
function openImport(){uploadFile=null;$('#import-file').value='';$('#import-file').required=true;$('#file-name').textContent='기록 파일을 선택하거나 여기에 놓으세요';$('#import-error').textContent='';$('#import-dialog').showModal();}
$('#import-top').addEventListener('click',openImport);
function setFile(file){uploadFile=file;$('#file-name').textContent=file?.name||'기록 파일을 선택하세요';}
$('#import-file').addEventListener('change',e=>setFile(e.target.files[0]));
$('#dropzone').addEventListener('dragover',e=>{e.preventDefault();e.currentTarget.classList.add('drag');});
$('#dropzone').addEventListener('dragleave',e=>e.currentTarget.classList.remove('drag'));
$('#dropzone').addEventListener('drop',e=>{e.preventDefault();e.currentTarget.classList.remove('drag');setFile(e.dataTransfer.files[0]);$('#import-file').required=false;});
$('#import-form').addEventListener('submit',async e=>{
 e.preventDefault();const button=$('button[type=submit]',e.target);
 try{
  if(!uploadFile)throw Error('파일을 먼저 선택하세요.');
  const mcap=uploadFile.name.toLowerCase().endsWith('.mcap'),limit=mcap?128:8;
  if(uploadFile.size>limit*1024*1024)throw Error(`${limit} MB 이하의 파일을 선택하세요.`);
  button.disabled=true;button.textContent='읽고 분석하는 중…';
  const fields=Object.fromEntries(new FormData(e.target));
  if(mcap){
   const response=await fetch('/api/import-mcap?'+new URLSearchParams({...fields,filename:uploadFile.name}),{method:'POST',headers:{'Content-Type':'application/octet-stream'},body:uploadFile});
   const data=await response.json();if(!response.ok)throw Error(data.error||'MCAP을 읽지 못했습니다.');
  }else{
   const content=await uploadFile.text();let parsed;try{parsed=JSON.parse(content);}catch{}
   if(parsed?.execution_mode==='export_only')throw Error('설정 초안 대신 실제 측정 기록을 가져오세요.');
   await api('import',{...fields,filename:uploadFile.name,content});
  }
  $('#import-dialog').close();
  // Invalidate both lists so imports become available in either remaining page.
  timingState.request++;Object.assign(timingState,{choices:null,id:null,data:null,busy:false,error:'',reportKey:null});resetTimingGraphs();
  Object.assign(jointTimeState,{choices:null,before:null,after:null,result:null,key:null,error:'',busy:false,loadingChoices:false,request:jointTimeState.request+1});
  jointLoadState.request++;Object.assign(jointLoadState,{choices:null,result:null,trace:null,key:null,busy:false,loading:false,error:''});
  render();toast('기록을 가져왔습니다. 분석 목록을 갱신했습니다.');
 }catch(err){$('#import-error').textContent=err.message;}
 finally{button.disabled=false;button.textContent='기록 가져오기';}
});
document.addEventListener('DOMContentLoaded',()=>{render();api('archive/status').then(d=>{archiveInfo=d;render();}).catch(()=>{});});
