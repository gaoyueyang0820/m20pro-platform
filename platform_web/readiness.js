'use strict';
// All movement entry points consult deviceRequirement at dispatch as well.
function readinessAction(item,style='small'){
 if(item.command)return cmd(item.label,item.command,style);
 if(item.action)return btn(item.label,item.action,style);
 return '';
}
// Visibility describes the current task. Execution permission still belongs to
// navigation_preparation and the server, including during a pending dispatch.
function tripControls(nav={},count=0,pending=false){
 const stopping=['cancelling','stopping'].includes(nav.status)||nav.execution_state==='stop_unconfirmed';
 const running=nav.status==='running'&&!stopping,paused=nav.status==='paused'&&!stopping;
 const active=running||paused||stopping;
 const draft=!active&&!pending&&count>0;
 return {active,stopping,running,paused,draft,pending:!!pending&&!active,
  feedback:active||['cancelled','completed','failed'].includes(nav.status)};
}
function paintTripControls(){
 if(!S||!['motion','tasks'].includes(page))return;
 const bar=page==='motion'?$('#nav-action-bar'):$('#task-controls');
 if(!bar)return;
 const pending=window.M20NavigationPreparation?.state;
 const trip=tripControls(S.nav,points.length,pending);
 const show={'pause-nav':trip.running,'resume-nav':trip.paused,'cancel-nav':trip.active,'cancel-preparation':trip.pending};
 for(const b of bar.querySelectorAll('[data-ui]')){
  b.hidden=!(show[b.dataset.ui]??trip.draft);
  if(b.dataset.ui==='cancel-nav'){
   b.textContent=trip.stopping?'再次请求停止':'结束任务';
   if(trip.stopping)b.disabled=false;
  }
  if(b.dataset.ui==='cancel-preparation')b.textContent=pending?.submitted?'撤销启动':'撤销准备';
 }
 bar.hidden=![...bar.children].some(b=>!b.hidden);
 if(page!=='motion')return;
 const status=$('#nav-status'),plan=$('#goal-plan-status'),feedback=$('#nav-feedback');
 $('#patrol-route').dataset.phase=trip.stopping?'stopping':trip.active?'active':trip.pending?'preparing':trip.draft?'draft':'empty';
 status.hidden=!trip.feedback&&!trip.pending;
 if(trip.pending)status.textContent='准备中';
 if(trip.stopping)status.textContent='等待停车确认';
 status.className='pill '+(trip.stopping||S.nav.status==='failed'?'amber':trip.active||trip.pending?'blue':'gray');
 $('.route-brief').hidden=!(trip.active||trip.draft||trip.pending&&points.length);
 feedback.hidden=!trip.feedback;
 plan.hidden=!(trip.draft&&navIntent==='goal'&&robotReporting())&&!(trip.active&&S.nav.plan?.goal_adjustment?.applied);
 $('#patrol-waypoints').hidden=!points.length;
 const enabled=taskCollectorOptions().length;
 text('collector-count',enabled?'已选 '+enabled+' 项':'');
 for(const key of ['goal-plan-diagnostics','goal-diagnostic-details']){
  const panel=$('#'+key);if(panel&&(!trip.draft||navIntent!=='goal'))panel.hidden=true;
 }
}
function paintRouteReadiness(){
 const host=$('#route-readiness');if(!host)return;
 const {active,pending}=tripControls(S.nav,points.length,window.M20NavigationPreparation?.state);
 let issue=deviceRequirement();
 if(!points.length&&mapId&&issue?.action==='goto-settings'){
  issue={...issue,title:'可先编辑路线，连接后执行'};
 }
 if(!issue&&!mapId)issue={title:'请选择导航地图',action:'focus-map-select',label:'去选择'};
 if(!issue&&!navigationMapCanPrepare())issue={title:'请核对当前活动地图',action:'goal-sync-active-map',label:'同步地图'};
 if(!issue&&!points.length)issue={title:'在地图上点选目的地',action:'focus-route-map',label:'去选点'};
 if(!issue&&!localizationReady())issue={title:'执行时将尝试恢复定位',action:'map-pose',label:'手动定位'};
 const hidden=!issue||active||pending;
 const key=JSON.stringify([issue,hidden]);
 if(host._key===key)return;
 host._key=key;host.hidden=hidden;
 if(hidden){host.replaceChildren();return;}
 host.classList.toggle('needs-action',!!deviceRequirement()||!navigationMapCanPrepare());
 host.innerHTML='<span>'+esc(issue.title)+'</span>'+readinessAction(issue);
}
ui['focus-route-map']=()=>$('#patrol-map')?.scrollIntoView({block:'start'});
function paintDeviceReadiness(){
 const online=robotReporting(),issue=deviceRequirement('manual');
 const command=deviceRequirement('command');
 for(const button of $$('[data-velocity]'))button.disabled=!!issue;
 for(const button of $$('[data-sdk-velocity]'))button.disabled=!sdkMotionAllowed();
 for(const button of $$('[data-action="stand"],[data-action="lie"]')){
  button.disabled=!!command&&command.command!==button.dataset.action;
  button.title=button.disabled?command.title:'';
 }
 if(page==='motion'){
  const reason=$('#motion-readiness');
  if(reason){
   reason.hidden=false;
   const b=S.basic;
   reason.textContent=issue?issue.title:S.mode==='demo'?'模拟遥控':'可以遥控'+(b.ControlUsageMode===2?' · 避障'+(['未启动','空闲','未触发','正在介入'][b.OOA]||'状态未知'):'');
  }
  const takeover=$('[data-ui="nav-takeover"]');
  if(takeover)takeover.disabled=!online||S.basic.HES!==0||!!S.background_operation||['cancelling','stopping'].includes(S.nav.status);
  paintRouteReadiness();
  const switching=!!command||motionTimer!==null;
  for(const button of $$('.drive-choices button'))button.disabled=switching;
  if(takeover)takeover.hidden=!['running','paused'].includes(S.nav?.status)&&S.basic.ControlUsageMode!==1;
 }
 const retry=!!S.nav?.station_pending;
 for(const resume of $$('[data-ui="resume-nav"]')){
  resume.disabled=S.nav?.status!=='paused'||!!deviceRequirement();
  resume.textContent=retry?'重试本点作业':page==='tasks'?'恢复当前任务':'继续';
 }
 if(!online){
  const message=stateFresh()?'机器人离线':'平台状态已失效';
  for(const id of ['health-motion','health-mode','health-gait','health-hes','health-charge','kpi-battery','kpi-temp','drive-mode-state','loc-value','sensor-udp'])text(id,'—');
  for(const id of ['overview-task','nav-feedback','task-current'])text(id,message+'，等待最新任务和停车反馈');
  text('nav-status','状态待更新');
  for(const el of $$('[data-ui="joint-arm"],[data-ui="preview-leg"],[data-ui="save-pose"],[data-ui="lift-leg"],[data-ui="lower-leg"],[data-joint-apply],[data-pose-apply]'))el.disabled=true;
  if(!stateFresh()){
   text('connection-pill','服务连接中断');$('#connection-pill').className='pill red';
   text('sidebar-mode','离线');$('#sidebar-dot').className='device-dot offline';
   text('footer-connection','平台状态已失效，等待重新连接');
   text('connection-summary','平台连接中断，正在重试');
   text('connection-state-pill','状态待更新');
  }
 }
 paintTripControls();
 paintNextStep();
}
