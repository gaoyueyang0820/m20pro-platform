const test=require('node:test');
const assert=require('node:assert/strict');
const {navigationPresentation:p,previousStopPresentation:previous,navigationFeedback:feedback}=require('../platform_web/navigation_status.js');
test('accepted or preparing tasks are not labelled as moving',()=>{
 assert.equal(p({status:'running',phase:'preparing'}).label,'准备中');
 assert.match(p({status:'running',execution_state:'awaiting_progress'}).title,/等待机器人行动/);
});
test('zero-progress running task exposes actual waiting state',()=>{
 const r=p({status:'running',execution_state:'waiting_progress',warning:'12秒没有位移'});
 // 主状态收敛为「执行中」，但等待必须通过 title 与 severity 明确暴露
 assert.equal(r.label,'执行中');
 assert.match(r.title,/没有继续前进/);
 assert.equal(r.severity,'waiting');
 assert.equal(r.detail,'12秒没有位移');
});
test('missing or rejected cancel acknowledgement never says stopped',()=>{
 for(const phase of ['cancel_unconfirmed','cancel_rejected']){
  const r=p({status:'cancelling',phase});assert.equal(r.severity,'error');assert.doesNotMatch(r.title,/已停止/);
  assert.equal(r.label,'等待停车确认');
 }
});
test('onboard and desktop stop states never report completion without feedback',()=>{
 for(const executor of ['gos','nos',undefined]){
  const nav={status:'cancelling',phase:'cancel_unconfirmed',engine:executor?'resident':'native',executor,cancel_confirmed:true};
  assert.equal(p(nav).label,'等待停车确认');
  assert.doesNotMatch(feedback(nav).html,/已结束|已停稳/);
 }
 assert.doesNotMatch(p({status:'completed',cancel_confirmed:true}).detail,/停止状态已确认/);
});
test('a pending station job keeps the failed waypoint and reason visible',()=>{
 const nav={status:'paused',completed:1,station_pending:{index:1,error:'相机未就绪'}};
 assert.match(p(nav).title,/航点 2.*重试/);assert.match(feedback(nav).html,/相机未就绪/);
});
test('arrival awaiting cancellation differs from completed stop',()=>{
 assert.match(p({status:'cancelling',stop_reason:'route_complete'}).title,/确认停车/);
 assert.equal(p({status:'completed'}).label,'已结束');
 assert.equal(p({status:'completed'}).title,'全部航点已完成');
});
test('cancelled preparation does not retain stale preparing text',()=>{
 const r=p({status:'cancelled',phase:'stopped',message:'正在确认导航模式'});
 assert.equal(r.title,'任务已取消');assert.doesNotMatch(r.detail,/确认导航模式/);
});
test('navigation failures show the actual reason',()=>{
 const r=p({status:'failed',phase:'preparation_failed',error:'步态尚未确认'});
 assert.equal(r.title,'导航尚未开始');assert.equal(r.detail,'步态尚未确认');
});
test('switching to demo does not erase an unconfirmed old robot stop',()=>{
 assert.ok(previous({state:'unconfirmed'}));assert.ok(previous({state:'request_confirmed'}));assert.ok(previous({state:'active_after_reconnect'}));
 assert.equal(previous({state:'idle_confirmed'}),null);assert.equal(previous(null),null);
});
test('feedback card and map badge use the same actual state, not bare running',()=>{
 const r=feedback({status:'running',execution_state:'waiting_progress',warning:'<untrusted>',completed:0,route:{points:[{}]}});
 assert.equal(r.label,'执行中');assert.match(r.html,/执行中/);assert.match(r.html,/没有继续前进/);
 assert.match(r.html,/&lt;untrusted&gt;/);assert.match(r.html,/native-nav-diagnostics/);
});
test('platform executor reports trajectory progress and measured stop instead of native receipts',()=>{
 const n=p({engine:'platform',status:'running',execution_state:'moving',distance_remaining:2.3,replans:1,message:'侧移绕开障碍'});
 assert.equal(n.label,'执行中');assert.equal(n.title,'平台自主寻路');assert.match(n.detail,/2.3 米.*1 次/);assert.match(n.detail,/侧移/);
 const s=p({engine:'platform',status:'cancelling'});assert.match(s.detail,/实际停稳/);assert.doesNotMatch(s.detail,/对应回包/);
});

test('paused and failed trips cannot inherit a previous dispatch or progress message',()=>{
 const old={execution_state:'awaiting_progress',message:'目标已下发，等待实际进展'};
 const paused=p({...old,status:'paused'});
 assert.equal(paused.label,'已暂停');
 assert.match(paused.detail,/继续当前路线/);
 assert.doesNotMatch(paused.detail,/目标已下发/);
 assert.equal(p({...old,status:'failed',error:'地图不可用'}).detail,'地图不可用');
 assert.equal(p({...old,status:'cancelled'}).title,'任务已取消');
});
