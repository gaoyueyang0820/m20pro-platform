'use strict';
function overviewNextStep(){
 const issue=deviceRequirement(),nav=S.nav||{};
 if(!robotReporting()||S.basic?.HES!==0)return {tone:'block',...issue};
 if(S.previous_connection_stop&&previousStopPresentation(S.previous_connection_stop)){
  return {tone:'block',...previousStopPresentation(S.previous_connection_stop),action:'goto-tasks',label:'查看任务'};
 }
 if(['cancelling','stopping'].includes(nav.status)||nav.execution_state==='stop_unconfirmed'){
  const feedback=navigationPresentation(nav);
  return {tone:'block',title:feedback?.title||'等待停车确认',detail:feedback?.detail||'请核对现场状态。',action:'goto-tasks',label:'查看任务'};
 }
 if(issue)return {tone:'block',...issue};
 if(nav.status==='paused')return {tone:'live',title:nav.station_pending?'本点作业待重试':'任务已暂停',detail:'可以在任务中心查看进度、继续或结束。',action:'goto-tasks',label:'查看任务'};
 if(!S.maps?.some(m=>!m.archived&&(S.mode==='demo'||m.robot_map_name)))return {tone:'guide',title:'还没有导航地图',detail:'先创建地图或同步机器人上的地图。',action:'goto-maps',label:'查看地图'};
 if(!localizationReady())return {tone:'block',title:'等待有效定位',detail:'执行导航时会尝试恢复定位，也可以手动设定初始位置。',action:'map-pose',label:'去定位'};
 return {tone:'ready',title:'可以设置路线',detail:'在手动驾驶页选择地图和航点，然后执行导航或巡检。',action:'goto-motion',label:'去驾驶'};
}
function paintNextStep(){
 const host=$('#next-step');if(!host)return;
 const demo=robotReporting()&&S.mode==='demo',localized=localizationReady();
 text('kpi-loc',demo?'演示':localized?'正常':'未就绪');
 text('kpi-loc-note',demo?'演示数据':localized?'定位反馈正常':'等待有效定位');
 const step=overviewNextStep(),key=JSON.stringify(step);
 if(host._key===key)return;
 host._key=key;
 host.className='next-step '+step.tone;
 host.innerHTML=`<div class="next-step-body"><strong>${esc(step.title)}</strong><span>${esc(step.detail)}</span></div>`+readinessAction(step,step.tone==='ready'?'primary':'');
}
