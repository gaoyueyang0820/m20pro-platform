const {test}=require('node:test'),assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
function setup(gos,nos={},online=true){
 const messages={},calls=[],events={},constraint={html:'',hidden:true};
 const field=values=>({value:values[0],dataset:{},options:values.map(value=>({value,disabled:false}))});
 const engine=field(['gos','native']),policy=field(['stop','resident_stop','finish','return','finish_return']);
 const runButtons=[{dataset:{ui:'go-goal'},disabled:false},{dataset:{ui:'start-nav'},disabled:false}];
 const save={};
 const context=vm.createContext({page:'motion',navIntent:'goal',points:[{type:1}],S:{server_instance:'a',connection_generation:1,mode:'live',online,navigation_preparation:{client_intent_protocol:1},nav:{}},
  ui:{},window:{addEventListener(){}},location:{hash:'#motion'},goalSubmitting:false,goalReplanning:false,routeVersionConflict:()=>null,
  goalKey:()=>true,navigationMapReady:()=>true,paintGoalPlan(){},runRoute(){},captureRouteDraft(){},invalidateGoalPlan(){},refreshNavActions(){},drawMap(){},
  $:id=>({'#route-navigation-engine':engine,'#disconnect-policy':policy,
   '#route-constraint':{set hidden(v){constraint.hidden=v},get hidden(){return constraint.hidden},replaceChildren(){},set innerHTML(v){constraint.html=v}},
   '#policy-requirements':{hidden:true,replaceChildren(){},innerHTML:''},'[data-ui="save-route"]':save,
   '[data-ui="go-goal"]':runButtons[0],'[data-ui="start-nav"]':runButtons[1]})[id],
  taskCollectorOptions:()=>[],
  document:{addEventListener:(name,fn)=>events[name]=fn,querySelectorAll:()=>[runButtons[1]]},
  text:(id,value)=>messages[id]=value,navigationPresentation:()=>null,render(){},update(){},
  api:async p=>{calls.push(p);return {...nos,gos};}});
 const workflows=fs.readFileSync(path.join(__dirname,'../platform_web/workflows.js'),'utf8');
 vm.runInContext(workflows.slice(workflows.indexOf('function patrolNeedsGos'),workflows.indexOf('function navigationIntent')),context);
 vm.runInContext(workflows.slice(workflows.indexOf('function patrolButtonBlock'),workflows.indexOf('function navigationActions')),context);
 vm.runInContext(workflows.slice(workflows.indexOf('function routeOptions'),workflows.indexOf('saveRoute=async function')),context);
 vm.runInContext(fs.readFileSync(path.join(__dirname,'../platform_web/navigation_preparation.js'),'utf8'),context);
 vm.runInContext(fs.readFileSync(path.join(__dirname,'../platform_web/disconnect_policy.js'),'utf8'),context);
 return {context,messages,calls,engine,policy,runButtons,constraint,save,
  change:()=>context.paintGoalPlan(),click:ui=>context.ui[ui]()};
}
test('navigation separates GOS status from its disconnect policy',async()=>{
 const f=setup({available:true});f.context.render();await new Promise(setImmediate);
 assert.equal(f.messages['navigation-executor-status'],'GOS 机载寻路已就绪');
 assert.match(f.messages['disconnect-policy-help'],/中断 5 秒后.*请求停车/);
 assert.deepEqual(f.calls,['/api/nav/resident/capabilities']);
});
test('ball camera station action no longer rewrites the engine silently',()=>{
 const f=setup({available:true});f.engine.value='native';f.policy.value='finish';
 f.context.points=[{type:1,station_action:{camera:'ball'}}];f.context.render();
 // 用户的选择被保留，不再被静默改写
 assert.equal(f.engine.value,'native');
 assert.equal(f.engine.disabled,false);
 // 改为显式提示 + 暂停执行
 assert.equal(f.constraint.hidden,false);
 assert.match(f.constraint.html,/当前寻路方式与路线不匹配/);
 assert.match(f.constraint.html,/外接球机或仪表采集/);
 assert.ok(f.runButtons.every(button=>button.disabled),'执行入口必须被暂停');
});
test('confirming the required engine applies it explicitly and resumes execution',()=>{
 const f=setup({available:true});f.engine.value='native';
 f.context.points=[{type:1,station_action:{camera:'ball'}}];f.context.render();
 assert.ok(f.runButtons.every(button=>button.disabled));
 f.click('apply-required-engine','gos');
 assert.equal(f.engine.value,'gos','用户确认后显式切换为所需引擎');
 assert.equal(f.constraint.hidden,true);
 assert.ok(f.runButtons.every(button=>!button.disabled),'确认后执行入口恢复');
});
test('front camera station counting allows original navigation and stop on disconnect',()=>{
 const f=setup({available:true},{available:true,policies:['return']});
 f.engine.value='native';f.policy.value='return';
 f.context.points=[{type:1,station_action:{camera:'front',pan:'none'}}];
 f.context.render();
 assert.equal(f.engine.disabled,false);
 assert.equal(f.engine.value,'native');
 assert.equal(f.policy.disabled,false);
 assert.equal(f.policy.value,'return');
 assert.equal(f.save.disabled,true);
 assert.ok(f.runButtons.every(button=>button.disabled));
 assert.match(f.constraint.html,/改为电脑请求停车/);
 f.click('apply-required-stop');
 assert.equal(f.policy.value,'stop');
 assert.equal(f.save.disabled,false);
 assert.ok(f.runButtons.every(button=>!button.disabled));
 assert.match(f.messages['disconnect-policy-help'],/到点停稳后由电脑统计/);
});
test('front or rear people counts preserve native navigation and its disconnect policy',()=>{
 const f=setup({available:true},{available:true,policies:['return']});
 f.engine.value='native';f.policy.value='return';
 f.context.points=[{type:1}];
 const collector={kind:'people_count',camera:'front'};
 f.context.taskCollectorOptions=()=>[collector];
 f.context.render();
 assert.equal(f.engine.disabled,false);
 assert.equal(f.policy.value,'return');
 assert.match(f.messages['disconnect-policy-help'],/人数由电脑统计/);
 collector.camera='ball';f.context.update();
 assert.equal(f.engine.value,'native','球机采集不再静默改写引擎');
 assert.equal(f.constraint.hidden,false);
 collector.camera='rear';f.context.update();
 assert.equal(f.engine.value,'native');
 assert.equal(f.policy.value,'return');
});
test('unavailable GOS reports the service status',async()=>{
 const f=setup({available:false,message:'请连接 GOS'});f.context.render();await new Promise(setImmediate);
 assert.equal(f.messages['navigation-executor-status'],'请连接 GOS');
});
test('charging waypoints show the dedicated docking workflow',()=>{
 const f=setup({available:true});f.context.navIntent='route';f.context.points=[{type:3}];f.context.render();
 assert.match(f.messages['navigation-executor-status'],/自动回充/);
});
test('native continuation options stay selectable while the robot is offline',()=>{
 const f=setup({available:false},{},false);f.context.render();
 f.engine.value='native';f.change('route-navigation-engine');
 assert.equal(f.policy.disabled,false,'断联策略不再逐项禁用');
 f.policy.value='finish_return';f.change('disconnect-policy');f.context.update();
 assert.equal(f.policy.value,'finish_return');
 assert.deepEqual(f.calls,[]);
});
test('switching to GOS preserves a conflicting policy until explicitly resolved',async()=>{
 const f=setup({available:true},{available:true,policies:['stop','return']});
 f.context.render();await new Promise(setImmediate);
 f.engine.value='native';f.change('route-navigation-engine');
 f.policy.value='return';f.change('disconnect-policy');
 assert.match(f.messages['disconnect-policy-help'],/按所选方式执行/);
 f.policy.value='finish';f.change('disconnect-policy');
 assert.match(f.messages['disconnect-policy-help'],/可先保存路线/);
 f.engine.value='gos';f.change('route-navigation-engine');assert.equal(f.policy.value,'finish');
 assert.equal(f.save.disabled,true);
 f.click('apply-required-stop');assert.equal(f.policy.value,'stop');assert.equal(f.save.disabled,false);
});
test('ordinary native stop explains the loss of a computer link before dispatch',()=>{
 const f=setup({available:true});f.engine.value='native';f.context.render();
 assert.match(f.messages['disconnect-policy-help'],/电脑请求停车.*无法保证立即停车/);
 assert.match(f.messages['disconnect-policy-help'],/NOS 驻机停车.*GOS 机载寻路/);
 assert.doesNotMatch(f.messages['disconnect-policy-help'],/原地停下/);
});
test('the active trip always shows its own points, executor and policy even with a different draft',()=>{
 const f=setup({available:true});
 f.context.points=[];
 const nav=f.context.S.nav={status:'cancelling',execution_state:'stop_unconfirmed',stop_executor:'desktop',
  disconnect_policy:'stop',route:{points:[{}],options:{engine:'gos'}}};
 f.context.render();
 assert.match(f.messages['route-summary'],/当前任务 · 1 个航点 · 原厂导航 · 电脑请求停车/);
 assert.match(f.messages['disconnect-policy-help'],/无法保证立即停车/);
 assert.doesNotMatch(f.messages['disconnect-policy-help'],/GOS|5 秒/);
 assert.equal(f.engine.value,'gos');
 Object.assign(nav,{status:'paused',execution_state:'paused',engine:'resident',stop_executor:'nos',disconnect_policy:'return'});
 f.context.update();
 assert.match(f.messages['route-summary'],/1 个航点.*原路返回/);
 assert.match(f.messages['disconnect-policy-help'],/NOS/);
 f.engine.value='native';
 Object.assign(nav,{status:'running',stop_executor:'gos',disconnect_policy:'stop',pause_at_point:true});
 f.context.update();
 assert.match(f.messages['route-summary'],/GOS.*任务航点暂停/);
 assert.match(f.messages['disconnect-policy-help'],/中断 5 秒/);
 f.context.S.online=false;f.context.update();
 assert.match(f.messages['navigation-executor-status'],/任务状态待更新/);
 f.context.S.online=true;nav.status='completed';f.context.update();
 assert.match(f.messages['route-summary'],/编辑路线 · 0 个航点 · 原厂导航/);
});
test('missing execution feedback cannot borrow a disconnect guarantee from a draft or demo',()=>{
 const f=setup({available:true});
 f.context.S.nav={status:'running',route:{points:[{},{}]}};
 f.context.render();
 assert.match(f.messages['route-summary'],/2 个航点 · 断联策略待确认/);
 assert.doesNotMatch(f.messages['disconnect-policy-help'],/GOS|NOS/);
 f.context.S.mode='demo';f.context.update();
 assert.match(f.messages['route-summary'],/2 个航点 · 离线演示/);
 assert.doesNotMatch(f.messages['disconnect-policy-help'],/GOS|NOS/);
});
test('docking and collection conflicts hold in either order without overwriting the draft',()=>{
 for(const dockingFirst of [true,false]){
  const f=setup({available:true});f.engine.value='native';
  const rows=[{type:1,station_action:{camera:'front'}},{type:3}];if(dockingFirst)rows.reverse();
  f.context.points=rows;f.context.render();
  assert.ok(f.save.disabled);assert.ok(f.runButtons.every(button=>button.disabled));
  assert.match(f.constraint.html,/充电与采集需分别执行/);
  assert.deepEqual(f.context.points,rows);
 }
});
