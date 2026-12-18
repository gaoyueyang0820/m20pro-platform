'use strict';
// Presentation only: a running task or accepted command is not proof of motion.
// 停车结果未核实时，不能用终态代替停车反馈。
function navigationPresentation(nav){
 if(!nav)return null;
 const phase=nav.phase||'',state=nav.execution_state||'';
 if(state==='stop_unconfirmed'||phase==='cancel_unconfirmed'||phase==='cancel_rejected')return {label:'等待停车确认',title:'停止状态尚未确认',detail:nav.cancel_error||nav.error||'请核对连接与机器人状态，等待有效停车反馈。',severity:'error'};
 if(['cancelling','stopping'].includes(nav.status)||phase==='stopping')return {label:'等待停车确认',title:nav.stop_reason==='route_complete'?'目标已到达，正在确认停车':'正在确认停止导航',detail:nav.cancel_acknowledged?'已收到取消回执，等待导航空闲与实际停稳反馈。':nav.warning||(nav.engine==='platform'?'零速度已发送，等待新鲜的实际停稳反馈':'已请求停止，等待导航与实际停稳反馈。'),severity:'waiting'};
 if(nav.status==='paused'&&nav.station_pending)return {label:'已暂停',title:`航点 ${nav.station_pending.index+1} 作业待重试`,detail:(nav.station_pending.error||'采集未完成')+'。重试本点作业后再继续路线。',severity:'error'};
 if(nav.status==='running'&&phase==='resident_unknown')return {label:'状态待更新',title:'正在核对机载任务',detail:nav.message||'连接中断，等待机载任务状态。',severity:'waiting'};
 if(nav.status==='running'&&(phase==='validating'||phase==='preparing'))return {label:'准备中',title:'正在确认导航就绪',detail:nav.message||'正在核对地图、控制模式和步态，尚未下发目标',severity:'normal'};
 if(nav.status==='running'&&['station_action','station_parking'].includes(phase))return {label:'执行中',title:phase==='station_parking'?'正在确认航点停车':'正在执行到点作业',detail:nav.message||'等待本点作业完成。',severity:'normal'};
 if(nav.status==='paused'&&nav.stop_reason==='no_progress')return {label:'已暂停',title:'持续没有进展，已确认停止',detail:nav.warning||'请核对现场通路后继续或重新规划',severity:'waiting'};
 if(nav.status==='paused')return {label:'已暂停',title:'任务已暂停',detail:nav.warning||'可继续当前路线或结束任务。',severity:'waiting'};
 if(nav.status==='running'&&state==='waiting_progress')return {label:'执行中',title:'导航暂时没有继续前进',detail:nav.warning||nav.message||'任务仍在等待通路，平台正在核对实际位移',severity:'waiting'};
 if(nav.status==='running'&&(state==='awaiting_progress'||state==='starting'))return {label:'执行中',title:'目标已下发，等待机器人行动',detail:nav.message||'以位姿和任务反馈确认进展',severity:'normal'};
 if(nav.status==='failed')return {label:'已结束',title:phase==='validation_failed'||phase==='validation_timeout'||phase==='preparation_failed'?'导航尚未开始':'导航未完成',detail:nav.error||nav.message||'请查看具体反馈',severity:'error'};
 if(nav.status==='completed')return {label:'已结束',title:'全部航点已完成',detail:nav.stop_confirmed===true||nav.resident_mission?.stop_confirmed===true?'导航已结束，停止状态已确认':'导航任务已完成。',severity:'normal'};
 if(nav.status==='cancelled')return {label:'已结束',title:'任务已取消',detail:'没有继续执行的导航任务',severity:'normal'};
 if(nav.engine==='platform'&&nav.status==='running')return {label:'执行中',title:'平台自主寻路',detail:`${nav.message||'正在跟踪通路'} · 距目标 ${nav.distance_remaining??'—'} 米 · 已重规划 ${nav.replans||0} 次`,severity:'normal'};
 if(nav.status==='running'&&nav.engine==='resident')return {label:'执行中',title:nav.executor==='gos'?'GOS 机载寻路':nav.resident_mission?.phase==='returning'?'沿原路返回':'NOS 驻机任务',detail:nav.message||'等待机载反馈。',severity:'normal'};
 if(nav.status==='running')return {label:'执行中',title:'正在核对导航进度',detail:nav.warning||nav.message||'等待机器人回报当前航点。',severity:'normal'};
 return null;
}
function previousStopPresentation(notice){
 if(!notice||!['unconfirmed','request_confirmed','active_after_reconnect'].includes(notice.state))return null;
 return {title:'旧连接的停止状态尚未确认',detail:notice.message||'请核对旧设备或使用手柄停止；当前离线页面不能证明旧设备已经停稳'};
}
function navigationFeedback(nav){
 const view=navigationPresentation(nav);if(!view)return null;
 const escape=v=>String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
 return {label:view.label,html:`<div class="kv" aria-label="${escape(view.label)}"><span>完成航点</span><b>${Number(nav.completed)||0} / ${nav.route?.points?.length||0}</b></div><p class="nav-progress-title ${view.severity==='error'?'red':''}">${escape(view.title)}</p><p class="help nav-progress-warning ${view.severity==='error'?'red':''}">${escape(view.detail)}</p><button type="button" class="btn small" data-ui="native-nav-diagnostics">查看执行诊断</button>`};
}
if(typeof module!=='undefined'&&module.exports)module.exports={navigationPresentation,previousStopPresentation,navigationFeedback};
