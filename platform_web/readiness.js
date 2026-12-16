'use strict';
// All movement entry points consult deviceRequirement at dispatch as well.
function readinessAction(item,style='small'){
 if(item.command)return cmd(item.label,item.command,style);
 if(item.action)return btn(item.label,item.action,style);
 return '';
}
function paintRouteReadiness(){
 const host=$('#route-readiness');if(!host)return;
 const list=[],issue=deviceRequirement();
 if(issue)list.push(issue);
 if(!points.length)list.push({title:'在地图上点选目的地'});
 if(!mapId)list.push({title:'请选择导航地图',action:'focus-map-select',label:'去选择'});
 else if(robotReporting()&&!navigationMapCanPrepare())list.push({title:'请核对当前活动地图',action:'goal-sync-active-map',label:'同步地图'});
 if(!issue&&!localizationReady())list.push({title:'执行时将尝试恢复定位',action:'map-pose',label:'手动定位'});
 const active=['running','paused','cancelling','stopping'].includes(S.nav?.status);
 const hidden=!list.length||active&&robotReporting();
 const key=JSON.stringify([list,hidden]);
 if(host._key===key)return;
 host._key=key;host.hidden=hidden;
 if(hidden){host.replaceChildren();return;}
 host.innerHTML='<div class="readiness-title">执行前检查</div><ul class="readiness-list">'+
  list.map(item=>`<li class="pending"><span>${esc(item.title)}</span>${readinessAction(item)||`<em>${esc(item.detail||'')}</em>`}</li>`).join('')+'</ul>';
}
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
   reason.hidden=!issue&&S.mode==='demo';
   const b=S.basic;
   const gait={4097:'标准基础',4098:'兼容高台',4099:'标准楼梯',12290:'敏捷平地',12291:'敏捷楼梯'}[b.Gait]||'步态待反馈';
   reason.textContent=issue?issue.title:'可以遥控 · '+gait+(b.ControlUsageMode===2?' · 避障'+(['未启动','空闲','未触发','正在介入'][b.OOA]||'状态未知'):'');
  }
  const takeover=$('[data-ui="nav-takeover"]');
  if(takeover)takeover.disabled=!online||S.basic.HES!==0||!!S.background_operation||['cancelling','stopping'].includes(S.nav.status);
  paintRouteReadiness();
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
 paintNextStep();
}
