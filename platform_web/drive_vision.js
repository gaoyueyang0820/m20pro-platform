'use strict';

// Live inference is shared with the perception page. The driver always keeps
// raw video. Only an explicitly selected result opens a second, labelled view.
function driveVisionPanel(){
 return `<div id="drive-vision-summary" hidden></div>
  <section id="drive-vision-panel" aria-label="驾驶中识别" hidden>
   <div class="drive-detector">
    <div><strong>安全帽识别</strong><span id="drive-ppe-state"></span></div>
    <button type="button" class="btn small" data-ui="drive-ppe-start">开始识别</button>
    <button type="button" class="btn small" data-ui="drive-ppe-stop" hidden>停止识别</button>
   </div>
   <div class="drive-detector">
    <div><strong>人数统计</strong><span id="drive-count-state"></span></div>
    <select id="drive-count-camera" aria-label="人数统计视角" hidden><option value="front">前视</option><option value="rear">后视</option></select>
    <button type="button" class="btn small" data-ui="drive-count-start">开始统计</button>
    <button type="button" class="btn small" data-ui="drive-count-pause" hidden>暂停</button>
    <button type="button" class="btn small" data-ui="drive-count-stop" hidden>停止统计</button>
   </div>
   <p id="drive-vision-note" role="status" hidden></p>
   <div id="drive-results" hidden>
    <div id="drive-result-choices" role="group" aria-label="查看标注画面"></div>
   </div>
  </section>`;
}

function driveResultView(){
 return `<figure id="drive-marked" hidden>
  <figcaption><span id="drive-marked-title"></span><span id="drive-marked-state"></span></figcaption>
  <img id="drive-marked-frame" alt="识别标注，仅供复核" hidden>
 </figure>`;
}

function driveVisionState(snapshot,view,peopleChoice,ready){
 const p=snapshot.ppe||{},c=snapshot.people_counts||{};
 const names={front:'前视',rear:'后视',both:'双视角'};
 const ppeCams=['front','rear'].filter(cam=>p.cameras?.[cam]?.enabled??(p.enabled&&[cam,'both'].includes(p.camera)));
 const ppeActive=!!p.enabled||!!ppeCams.length;
 const countCam=c.enabled?c.camera:view==='both'?peopleChoice:view;
 const results=[];
 const counts=cam=>{
  const status=p.cameras?.[cam]||p;
  const fresh=ready&&status.fresh===true;
  if(!fresh)return names[cam]+' · '+(ready&&status.error||'等待新画面');
  results.push({id:'ppe-'+cam,label:names[cam]+'安全帽',cam});
  const byClass=status.counts||(p.camera===cam?p.counts:null);
  if(byClass&&Number.isFinite(byClass.Hardhat)&&Number.isFinite(byClass['NO-Hardhat']))
   return names[cam]+' · 安全帽 '+byClass.Hardhat+' · 疑似未戴 '+byClass['NO-Hardhat'];
  return names[cam]+' · '+(Number.isFinite(status.det_count)?status.det_count+' 个目标':'识别中');
 };
 const ppeText=ppeCams.map(counts).join('\n')||(ppeActive?'等待识别状态':p.error||names[view]);
 const counting=!!c.enabled,paused=counting&&c.paused;
 const current=ready&&counting&&!paused&&c.fresh===true&&Number.isFinite(c.current);
 if(current&&names[c.camera])results.push({id:'count-'+c.camera,cam:c.camera,label:names[c.camera]+'人数',session:c.session_started});
 const countText=counting?(names[c.camera]||'统计')+' · '+(paused?'已暂停':current?c.current+' 人'+(Number.isFinite(c.peak)?' · 峰值 '+c.peak:''):ready&&c.error||'等待新画面'):c.error||names[countCam];
 return {ppeActive,counting,paused,results,countCam,ppeText,countText,
  summary:[ppeActive?'安全帽识别 · '+ppeText:'',counting?'人数统计 · '+countText:''].filter(Boolean).join('　')};
}

const driveVision=(()=>{
 let marked=null;
 const pending=new Map();
 const button=id=>$('[data-ui="drive-'+id+'"]');
 function resetPreview(){
  if(marked){
   marked.controller?.abort();clearTimeout(marked.timer);clearTimeout(marked.expiry);
   if(marked.url)URL.revokeObjectURL(marked.url);
   marked=null;
  }
  const img=$('#drive-marked-frame');
  if(img){img.hidden=true;img.removeAttribute('src');}
  const box=$('#drive-marked');if(box)box.hidden=true;
 }
 function read(){
  const view=$('#patrol-viewport')?.dataset.view||'front';
  const ready=S.mode==='live'&&robotReporting();
  return {view,ready,...driveVisionState(S,view,$('#drive-count-camera').value,ready)};
 }
 function showPreview(result){
  resetPreview();
  const img=$('#drive-marked-frame'),scope=connectionKey(S);
  const session=marked={...result,after:-1};
  $('#drive-marked').hidden=false;
  text('drive-marked-title',result.label+'标注 · 仅供复核');
  text('drive-marked-state','等待读取');
  const current=()=>session===marked&&page==='motion'&&img.isConnected&&!document.hidden&&scope===connectionKey(S)&&
   read().results.some(r=>r.id===result.id&&r.session===result.session);
  const hide=()=>{
   if(marked!==session)return;
   img.hidden=true;img.removeAttribute('src');
   if(session.url)URL.revokeObjectURL(session.url);
   session.url=null;text('drive-marked-state','等待新画面');
  };
  const poll=async()=>{
   if(!current())return;
   const controller=session.controller=new AbortController();
   const timeout=setTimeout(()=>controller.abort(),2200),start=performance.now();
   let url;
   try{
    const path=result.id.startsWith('ppe-')?'/api/ppe/frame?camera='+result.cam+'&':
     '/api/people/frame?camera='+result.cam+'&'+(Number.isFinite(result.session)?'session_started='+result.session+'&':'');
    const response=await fetch(path+'after='+session.after,{cache:'no-store',signal:controller.signal});
    if(!current()||!response.ok)return;
    const rawAge=response.headers.get('X-Frame-Age'),seq=response.headers.get('X-Frame-Sequence');
    if(!rawAge?.trim()||!seq?.trim()||!Number.isSafeInteger(+seq)||+seq<0||+seq===session.after||!Number.isFinite(+rawAge)||+rawAge<0)return;
    const deadline=start+1000-Number(rawAge)*1000;
    const data=await response.blob();
    if(!current()||performance.now()>=deadline)return;
    url=URL.createObjectURL(data);const frame=new Image();frame.src=url;await frame.decode();
    if(!current()||performance.now()>=deadline)return;
    const old=session.url;session.url=url;img.src=url;img.hidden=false;url=null;
    if(old)URL.revokeObjectURL(old);
    session.after=Number(seq);
    text('drive-marked-state','检测画面');
    clearTimeout(session.expiry);session.expiry=setTimeout(hide,Math.max(0,deadline-performance.now()));
   }catch{if(current())hide();}
   finally{
    clearTimeout(timeout);if(url)URL.revokeObjectURL(url);
    if(current())session.timer=setTimeout(poll,session.url?120:450);
   }
  };
  poll();
 }
 function paint(){
  const panel=$('#drive-vision-panel');
  if(page!=='motion'||!panel){if(marked)resetPreview();return;}
  const state=read(),scope=connectionKey(S);
  const {view,ready,ppeActive,counting,countCam,paused,results}=state;
  const toggle=button('vision');
  toggle.setAttribute('aria-expanded',String(!panel.hidden));
  toggle.classList.toggle('on',ppeActive||counting);
  const summary=$('#drive-vision-summary');
  summary.hidden=!panel.hidden||!state.summary;
  text('drive-vision-summary',ready?state.summary:'识别状态待更新');
  if(panel.hidden||document.hidden){if(marked)resetPreview();return;}
  const personChoice=$('#drive-count-camera');
  personChoice.hidden=view!=='both'||counting;
  const busy=type=>pending.get(type)?.scope===scope;
  function control(id,show,disabled,label){
   const b=button(id);b.hidden=!show;b.disabled=disabled;
   if(label&&b.textContent!==label)b.textContent=label;
  }
  const cameraIssue=cam=>cameraUnavailableReason(cam)||'';
  const ppeIssue=(view==='both'?['front','rear']:[view]).map(cameraIssue).find(Boolean);
  const countIssue=cameraIssue(countCam);
  const unavailable=!ready||S.cameras?.available===false;
  personChoice.disabled=busy('count');
  control('ppe-start',!ppeActive,!S.ppe||unavailable||!!ppeIssue||busy('ppe'));
  control('ppe-stop',ppeActive,!stateFresh()||busy('ppe'));
  control('count-start',!counting,!S.people_counts||unavailable||!!countIssue||busy('count'));
  control('count-pause',counting,!stateFresh()||paused&&!ready||busy('count'),paused?'继续':'暂停');
  control('count-stop',counting,!stateFresh()||busy('count'));
  text('drive-ppe-state',busy('ppe')?'等待回报':state.ppeText);
  text('drive-count-state',busy('count')?'等待回报':state.countText);
  const note=S.mode==='demo'?'离线演示没有实时相机，连接机器人后可开启识别。':
    !ready?'等待机器人连接，识别结果暂不可用。':
    S.cameras?.available===false?'当前视频服务不可用。':
    !S.people_counts||!S.ppe?'部分识别服务不可用，请核对平台后台版本。':
    ppeIssue||countIssue||(ppeActive||counting?'切换视角或收起面板，识别仍在原相机运行。':'');
  text('drive-vision-note',note);$('#drive-vision-note').hidden=!note;
  if(marked&&!results.some(r=>r.id===marked.id&&r.session===marked.session))resetPreview();
  const choices=$('#drive-result-choices'),key=JSON.stringify([results,marked?.id]);
  $('#drive-results').hidden=!results.length;
  if(choices.dataset.key!==key){
   choices.dataset.key=key;
   const focus=choices.contains(document.activeElement)?document.activeElement.dataset.markedId:null;
   choices.innerHTML='<span>标注</span>'+results.map(r=>`<button type="button" data-marked-id="${r.id}" aria-controls="drive-marked" aria-pressed="${r.id===marked?.id}">${r.label}</button>`).join('');
   if(focus)choices.querySelector('[data-marked-id="'+focus+'"]')?.focus({preventScroll:true});
  }
 }
 async function command(kind,action){
  const host=$('#drive-vision-panel');
  if(page!=='motion'||!host||host.hidden||document.hidden)return;
  const scope=connectionKey(S),state=read(),ctl=button(kind+'-'+action);
  if(!ctl||ctl.hidden||ctl.disabled||!stateFresh()||pending.get(kind)?.scope===scope)return;
  const start=action==='start',op=action==='pause'&&state.paused?'resume':action;
  if((start||op==='resume')&&!state.ready)return;
  const path=kind==='ppe'?'/api/ppe/'+action:'/api/people';
  const payload=kind==='ppe'?(start?{camera:state.view}:{}):
   start?{action:op,camera:state.countCam,conf:S.people_counts?.conf??.3}:{action:op};
  const token={scope},controller=new AbortController(),timer=setTimeout(()=>controller.abort(),6000);
  pending.set(kind,token);paint();
  try{
   await api(path,payload,true,{signal:controller.signal});
   // A 500 ms poll may already be in flight. Never enable a second start
   // based on a snapshot that predates this command.
   if(scope===connectionKey(S)){
    const cutoff=stateReadId,until=performance.now()+2100;
    await fetchState();
    while(stateAppliedId<=cutoff&&scope===connectionKey(S)&&page==='motion'&&
          host.isConnected&&!document.hidden&&performance.now()<until){
     await new Promise(resolve=>setTimeout(resolve,100));
    }
   }
  }catch(e){
   if(scope===connectionKey(S))toast(e.name==='AbortError'?'等待识别回报超时，请核对当前状态':e.message,true);
  }finally{
   clearTimeout(timer);
   if(pending.get(kind)===token){pending.delete(kind);paint();}
  }
 }
 ui['drive-vision']=()=>{
  const panel=$('#drive-vision-panel');if(!panel)return;
  panel.hidden=!panel.hidden;paint();
  if(!panel.hidden&&matchMedia('(max-width:720px)').matches)panel.scrollIntoView({block:'nearest'});
 };
 for(const kind of ['ppe','count'])for(const op of kind==='ppe'?['start','stop']:['start','pause','stop']){
  ui['drive-'+kind+'-'+op]=()=>command(kind,op);
 }
 document.addEventListener('change',event=>{if(event.target.id==='drive-count-camera')paint();});
 document.addEventListener('click',event=>{
  const button=event.target.closest('[data-marked-id]');if(!button||page!=='motion')return;
  const result=read().results.find(r=>r.id===button.dataset.markedId);
  if(!result||marked?.id===result.id)resetPreview();else{
   showPreview(result);
   if(matchMedia('(max-width:720px)').matches)$('#drive-marked').scrollIntoView({block:'nearest'});
  }
  paint();
 });
 document.addEventListener('visibilitychange',paint);
 window.addEventListener('pagehide',resetPreview);
 return {paint,resetPreview};
})();
