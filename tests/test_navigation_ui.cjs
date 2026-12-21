// Browser state regressions. All API responses are local fixtures; no robot I/O.
const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
function fixture(){
 const nodes=new Map(),lines=[],writes=[],listeners={},requests=[],timers=[];
 const parent={insertBefore(child){if(child.innerHTML?.includes('point-navigation-engine'))nodes.set('#point-navigation-engine',{value:'platform',addEventListener(event,fn){this[event]=fn;}});}};
 const element=()=>({parentNode:parent,hidden:false,textContent:'',setAttribute(k,v){this[k]=v;},remove(){const i=lines.indexOf(this);if(i>=0)lines.splice(i,1);},querySelector(){return null;},append(child){lines.push(child);}});
 const button=element();button.dataset={ui:'go-goal'};let disabled=true;Object.defineProperty(button,'disabled',{get:()=>disabled,set:v=>{disabled=v;writes.push(v);}});
 nodes.set('[data-ui="go-goal"]',button);nodes.set('#main .page-heading',element());nodes.set('#map-navigation-flow',element());nodes.set('#nav-map',element());
 nodes.set('#goal-yaw-mode',{value:'auto'});nodes.set('#goal-yaw',{value:'0'});nodes.set('#goal-yaw-field',element());
 const map={id:'m1',robot_ip:'fixture',robot_map_name:'room',verified_for_robot:true,origin:[0,0],resolution:.1,height:100};
 let now=1000;
 const c=vm.createContext({console,page:'motion',navIntent:'goal',points:[{x:2,y:3}],mapId:'m1',S:{mode:'live',ip:'fixture',nav:{status:'idle'}},mapLibrary:{active:'room'},
  performance:{now:()=>now},ui:{},selectedMap:()=>map,mapFlowStatus:()=>'',drawMap:()=>{},renderPoints:()=>c.drawMap(),
  $:s=>nodes.get(s)||lines.find(n=>'#'+n.id===s),text:(id,value)=>{if(!nodes.has('#'+id))nodes.set('#'+id,element());nodes.get('#'+id).textContent=value;},
  document:{hidden:false,createElement:element,createElementNS:element,addEventListener:(event,fn)=>{(listeners[event]||=[]).push(fn);}},
  AbortController,clearTimeout:timer=>{if(timer)timer.cancelled=true;},render:()=>{},api:async(path,data)=>{requests.push({path,data});return plan(data);},fetchState:async()=>{},toast(){},setInterval(){},setTimeout:(fn,ms)=>{const timer={fn,ms,cancelled:false};timers.push(timer);return timer;}});
 const workspace=fs.readFileSync('platform_web/workspace.js','utf8');
 const start=workspace.includes('function navigationMapReady()')?'function navigationMapReady()':'function paintMapFlow()';
 vm.runInContext(workspace.slice(workspace.indexOf(start),workspace.indexOf('const previousPaintMapLibrary=')),c);
 const source=fs.readFileSync('platform_web/map_learning.js','utf8');vm.runInContext(source.slice(source.indexOf('let goalPlan=')),c);
 vm.runInContext("ui['clear-points']=()=>{points=[];renderPoints();};",c);
 return {c,map,nodes,lines,button,writes,listeners,requests,timers,advance:ms=>{now+=ms;},value:name=>vm.runInContext(name,c)};
}
function plan(data={}){return {plan_id:'test-plan',map_id:data.map_id||'m1',path:[{x:1,y:1},{x:data.x||2,y:data.y||3}],length_m:3,points:[{x:2,y:3}],goal:{x:2,y:3,yaw:0}};}

test('browser shortcuts and composition do not start global motion',()=>{
 const source=fs.readFileSync('platform_web/app.js','utf8'),listeners={},moves=[];
 const c=vm.createContext({document:{addEventListener:(name,handler)=>listeners[name]=handler},
  $:()=>({open:false}),keys:new Set(),page:'tasks',session:null,deviceRequirement:()=>null,
  startMotion:axes=>moves.push(Array.from(axes)),stopMotion:()=>moves.push([0,0,0])});
 vm.runInContext(source.slice(source.indexOf('function typingTarget('),source.indexOf('function blurStop(')),c);
 const event={key:'a',code:'KeyA',target:{closest:()=>null},preventDefault(){}};
 for(const modifier of ['metaKey','ctrlKey','altKey','shiftKey','isComposing'])listeners.keydown({...event,[modifier]:true});
 assert.deepEqual(moves,[]);
 listeners.keydown(event);listeners.keyup(event);
 assert.deepEqual(moves,[[0,1,0],[0,0,0]]);
});

test('single-goal preview and execution use the onboard planner',async()=>{
 for(const engine of ['native','gos']){
  const f=fixture();
  if(engine==='gos')f.nodes.set('#route-navigation-engine',{value:engine});
  await f.c.refreshGoalPlan();await f.c.ui['go-goal']();
  assert.equal(f.requests[0].data.engine,engine);
  assert.equal(f.requests.at(-1).path,'/api/nav/goal');assert.equal(f.requests.at(-1).data.engine,engine);
  assert.equal(f.nodes.has('#point-navigation-engine'),false);
 }
});

test('active platform navigation displays its updated route rather than the old preview',async()=>{
 const f=fixture();await f.c.refreshGoalPlan();f.c.S.nav={status:'running',engine:'platform',plan:{path:[{x:1,y:1},{x:4,y:6}]}};
 f.c.drawMap();assert.match(f.lines[0].points,/40,40/);
});

test('map refresh cannot enable the goal button before a valid plan exists',()=>{
 const f=fixture();for(let i=0;i<6;i++){f.c.paintGoalPlan();f.c.paintMapFlow();}
 assert.equal(f.button.disabled,true);assert.ok(!f.writes.includes(false));
});
test('map readiness and task state are included in the same button decision',async()=>{
 const f=fixture();await f.c.refreshGoalPlan();f.c.paintMapFlow();assert.equal(f.button.disabled,false);
 f.c.S.nav.status='running';f.c.paintGoalPlan();f.c.paintMapFlow();assert.equal(f.button.disabled,true);
 f.c.S.nav.status='idle';f.map.verified_for_robot=false;f.c.paintMapFlow();f.c.paintGoalPlan();assert.equal(f.button.disabled,true);
 f.map.verified_for_robot=true;f.advance(56000);f.c.paintMapFlow();assert.equal(f.button.disabled,true);
});
test('repeated status drawing keeps one preview; clearing removes it immediately',async()=>{
 const f=fixture();await f.c.refreshGoalPlan();for(let i=0;i<30;i++)f.c.drawMap();assert.equal(f.lines.length,1);
 f.c.ui['clear-points']();assert.equal(f.lines.length,0);assert.equal(f.button.disabled,true);assert.equal(f.value('goalPlan'),null);
 assert.match(f.nodes.get('#goal-plan-status').textContent,/选定目标|自动规划/);
});
test('clear then reselect the same point rejects a late plan from before the clear',async()=>{
 const f=fixture();let finish;f.c.api=()=>new Promise(r=>finish=r);const request=f.c.refreshGoalPlan();
 f.c.ui['clear-points']();f.c.points=[{x:2,y:3}];f.c.renderPoints();finish(plan());await request;
 assert.equal(f.value('goalPlan'),null);assert.equal(f.lines.length,0);assert.equal(f.button.disabled,true);
 f.c.api=async()=>plan();await f.c.refreshGoalPlan();assert.equal(f.button.disabled,false);assert.equal(f.lines.length,1);
});
test('late planning failure cannot contaminate a cleared or reselected goal',async()=>{
 const f=fixture();let reject;f.c.api=()=>new Promise((r,j)=>reject=j);const request=f.c.refreshGoalPlan();
 f.c.ui['clear-points']();f.c.points=[{x:2,y:3}];f.c.renderPoints();reject(Error('obsolete error'));await request;
 assert.equal(f.value('goalPlanError'),'');assert.equal(f.value('goalPlanBusy'),false);
});
test('clearing a draft never resurrects the server route or cancels a running task',async()=>{
 const f=fixture();await f.c.refreshGoalPlan();f.c.S.nav={status:'running',route:{temporary:true,map_id:'m1'},plan:plan()};
 f.c.ui['clear-points']();for(let i=0;i<5;i++)f.c.drawMap();
 assert.equal(f.lines.length,0);assert.equal(f.c.S.nav.status,'running');assert.ok(f.requests.every(r=>r.path==='/api/nav/plan'));
});
test('changing map, yaw, or navigation mode removes stale preview',async()=>{
 for(const change of ['map','yaw','mode']){
  const f=fixture();await f.c.refreshGoalPlan();
  if(change==='map'){f.c.mapId='m2';f.c.points=[];f.c.renderPoints();}
  if(change==='yaw'){f.nodes.get('#goal-yaw-mode').value='manual';for(const fn of f.listeners.change)fn({target:{id:'goal-yaw-mode'}});}
  if(change==='mode'){f.c.navIntent='route';f.c.points=[];f.c.renderPoints();}
  f.c.drawMap();assert.equal(f.lines.length,0,change);assert.equal(f.value('goalPlan'),null,change);
 }
});
test('goal submission stays disabled during the request and ignores a duplicate click',async()=>{
 const f=fixture();await f.c.refreshGoalPlan();let finish,count=0;
 f.c.api=()=>{count++;return new Promise(r=>finish=r);};
 const submit=f.c.ui['go-goal']();f.c.paintMapFlow();f.c.paintGoalPlan();assert.equal(f.button.disabled,true);
 await f.c.ui['go-goal']();assert.equal(count,1);finish({message:'fixture accepted'});await submit;
});

test('replan without a target cannot cancel an existing task',async()=>{
 const f=fixture();f.c.points=[];f.c.S.nav.status='running';f.c.fetchState=async()=>{f.c.S.nav.status='cancelled';};
 await assert.rejects(f.c.ui['goal-replan'](),/目标/);assert.equal(f.requests.length,0);
});
test('clearing a hanging preview releases its request and an older completion cannot unlock the next preview',async()=>{
 const f=fixture();let finishOld,finishNew,oldSignal;
 f.c.api=(path,data,quiet,options)=>{oldSignal=options?.signal;return new Promise(r=>finishOld=r);};
 const old=f.c.refreshGoalPlan();f.c.ui['clear-points']();assert.equal(oldSignal?.aborted,true);assert.equal(f.value('goalPlanBusy'),false);
 f.c.points=[{x:7,y:3}];f.c.renderPoints();f.c.api=()=>new Promise(r=>finishNew=r);const current=f.c.refreshGoalPlan();
 finishOld(plan());await old;assert.equal(f.value('goalPlanBusy'),true);assert.equal(f.value('goalPlan'),null);
 finishNew(plan({x:7,y:3}));await current;assert.equal(f.value('goalPlanBusy'),false);assert.equal(f.button.disabled,false);
});
test('planning timeout reports a retryable reason and releases the busy state',async()=>{
 const f=fixture();f.c.api=(path,data,quiet,options)=>new Promise((resolve,reject)=>options?.signal.addEventListener('abort',()=>reject(Object.assign(Error('abort'),{name:'AbortError'}))));
 const request=f.c.refreshGoalPlan();const timeout=f.timers.find(t=>t.ms===15000);assert.ok(timeout,'bounded planning request');timeout.fn();await request;
 assert.equal(f.value('goalPlanBusy'),false);assert.match(f.value('goalPlanError'),/超时.*重新规划/);assert.equal(f.button.disabled,true);
});
test('replan does not switch to a different target while waiting for cancellation',async()=>{
 const f=fixture();let finish;f.c.S.nav.status='running';f.c.fetchState=()=>new Promise(r=>finish=()=>{f.c.S.nav.status='cancelled';r();});
 const request=f.c.ui['goal-replan']();await new Promise(setImmediate);
 f.c.points=[{x:8,y:2}];f.c.renderPoints();finish();await request;
 assert.deepEqual(f.requests.map(r=>r.path),['/api/nav/cancel']);
});

function driveFixture(){
 const source=fs.readFileSync('platform_web/app.js','utf8');
 const calls=[],timers=[],events={},intervals=[];
 let now=1000;
 const c=vm.createContext({console,performance:{now:()=>now},crypto:require('node:crypto').webcrypto,
  S:null,session:null,page:'overview',first:false,window:{},document:{hidden:false,addEventListener:(name,handler)=>events[name]=handler},
  $:()=>({open:false}),$$:()=>[],update(){},render(){},toast(){},
  setTimeout:(fn,ms)=>{const timer={fn,ms};timers.push(timer);return timer;},clearTimeout(){},
  setInterval:fn=>{intervals.push(fn);return intervals.length;},clearInterval(){},
  api:async(path,payload)=>calls.push({path,payload})});
 for(const [start,end] of [['let stateUnavailable=','const modeName='],['function invalidatePlatformState','async function fetchState'],
   ['const velocityClientId=','const ui={'],['function typingTarget','window.addEventListener(\'blur\'']]){
  vm.runInContext(source.slice(source.indexOf(start),source.indexOf(end,source.indexOf(start))),c);
 }
 vm.runInContext(fs.readFileSync('platform_web/navigation_status.js','utf8'),c);
 vm.runInContext(fs.readFileSync('platform_web/next_step.js','utf8'),c);
 const event={key:'w',code:'KeyW',target:{closest:()=>null},preventDefault(){}};
 const sample={server_instance:'demo-server',connection_generation:1,mode:'live',online:true,basic_age_s:0,
  nav:{status:'idle'},basic:{HES:0,MotionState:17,ControlUsageMode:0,Sleep:0},pose:{Location:0},maps:[{robot_map_name:'fixture'}]};
 const apply=(id,extra={})=>c.applyPlatformState({...structuredClone(sample),...extra},id,now);
 return {c,apply,calls,timers,intervals,sample,press:repeat=>events.keydown({...event,repeat}),release:()=>events.keyup(event),advance:ms=>{now+=ms;}};
}
test('all pages reject nonzero axes on uncertain, stale, sleeping, SDK and emergency states',()=>{
 const f=driveFixture();
 const b=f.sample.basic;
 const rows=[{online:false},{basic:{...b,HES:1}},{basic:{...b,HES:null}},{basic:{...b,Sleep:1}},
  {basic:{...b,MotionState:4}},{sdk:{armed:true}},{sdk_mode:'sdk'},{sdk:{vendor_running:true}},
  {nav:{status:'cancelling'}},{estopped:true},{basic_age_s:2},{basic_age_s:null},{basic_age_s:-1}];
 rows.forEach((values,i)=>{
  f.apply(i+1,values);f.press(false);
  assert.ok(f.c.deviceRequirement('manual'));assert.notEqual(f.c.overviewNextStep().tone,'ready');
  assert.equal(f.calls.length,0);
 });
 f.apply(30,{basic:{...b,HES:1},estopped:true});
 assert.equal(f.c.overviewNextStep().command,undefined);
 f.apply(31,{estopped:true});assert.equal(f.c.overviewNextStep().command,'stand');
});
test('a held key expires with basic telemetry, sends a newer zero and cannot restart on repeat',()=>{
 const f=driveFixture();
 f.apply(1,{basic_age_s:1.8});f.press(false);f.advance(201);
 f.intervals[0]();f.apply(2);f.press(true);f.release();
 assert.deepEqual(f.calls.map(r=>r.payload.forward),[.5,0]);
 const [go,zero]=f.calls.map(r=>r.payload);
 assert.equal(go.velocity_client_id,zero.velocity_client_id);assert.match(go.velocity_client_id,/^[a-f0-9]{32}$/);
 assert.equal(go.connection_generation,1);assert.equal(go.server_instance,'demo-server');
 assert.ok(zero.velocity_seq>go.velocity_seq);
 f.press(false);f.c.invalidatePlatformState(3);
 assert.deepEqual(f.calls.map(r=>r.payload.forward),[.5,0,.5,0]);
});
test('old platform replies and timer callbacks cannot overwrite a newer device or revive a failed read',()=>{
 const f=driveFixture();f.apply(1);f.press(false);
 f.apply(3,{connection_generation:2});f.timers[0].fn();
 assert.equal(f.c.stateFresh(),true);assert.equal(f.c.S.connection_generation,2);
 assert.equal(f.apply(2),false);assert.equal(f.c.S.connection_generation,2);
 f.c.invalidatePlatformState(5);assert.equal(f.apply(4),false);
 assert.equal(f.c.stateFresh(),false);
 assert.deepEqual(f.calls.map(r=>[r.payload.forward,r.payload.connection_generation]),[[.5,1],[0,1]]);
});
test('a device switch that blocks rendering beyond the telemetry deadline expires before control returns',()=>{
 const f=driveFixture();f.apply(1);
 f.c.render=()=>f.advance(2001);
 assert.equal(f.apply(2,{connection_generation:2}),false);
 assert.equal(f.c.stateFresh(),false);
 f.press(false);
 assert.equal(f.calls.length,0);
 assert.equal(f.apply(3,{connection_generation:2}),true);
 assert.equal(f.c.stateFresh(),true);
});
test('a late failed velocity response cannot stop a subsequent intentional press',async()=>{
 const f=driveFixture();f.apply(1);let fail;
 f.c.api=(path,payload)=>{f.calls.push({path,payload});return f.calls.length===1?new Promise((_,reject)=>{fail=reject;}):Promise.resolve();};
 f.press(false);f.release();f.press(false);fail(Error('obsolete failure'));await new Promise(setImmediate);
 assert.deepEqual(f.calls.map(row=>row.payload.forward),[.5,0,.5]);
});
test('route drafts keep each map and saved route separate, including automatic and specified heading',()=>{
 const source=fs.readFileSync('platform_web/workflows.js','utf8'),fields={'#route-name':{value:'未保存路线'},'#route-advanced':{open:true}};
 const collector={kind:'people_count',camera:'front',interval_s:7};
 const options={engine:'gos',collectors:[collector],pause_at_point:true,disconnect_policy:'stop',explicit_execution:true};
 const c=vm.createContext({structuredClone,S:{maps:[{id:'m1',fingerprint:'first'},{id:'m2'}],routes:[
  {id:'stored',map_id:'m1',name:'已有路线',points:[{x:1,y:2,yaw:0,type:1}],options}]},connectionKey:()=>1,
  mapId:null,routeId:null,points:[],invalidateGoalPlan(){},toast(){},$:id=>fields[id],
  routeOptions:()=>options,taskCollectorOptions:()=>[collector],selectedMap:()=>c.S.maps.find(m=>m.id===c.mapId)});
 vm.runInContext(source.slice(source.indexOf('const routeDrafts='),source.indexOf('function taskCollectionSettings')),c);
 vm.runInContext(source.slice(source.indexOf('function patrolNeedsGos'),source.indexOf('function navigationIntent')),c);
 assert.equal(c.yawFromEditor('auto','0'),null);assert.equal(c.yawFromEditor('manual','0'),0);
 assert.ok(Number.isNaN(c.yawFromEditor('manual','')));assert.ok(Number.isNaN(c.yawFromEditor('manual','181')));
 for(const degrees of [90,-179,0,180])assert.equal(+c.yawDegrees(c.yawFromEditor('manual',String(degrees))),degrees);
 c.selectRouteDraft('m1');c.points.push({x:3,y:1,yaw:null,type:0},{x:4,y:1,yaw:Math.PI/2,type:1});
 const draft=c.routePayload();
 c.selectRouteDraft('m2');assert.equal(c.points.length,0);
 c.selectRouteDraft('m1','stored');assert.equal(c.points[0].yaw,0);c.points[0].yaw=null;
 c.selectRouteDraft('m1');assert.deepEqual(c.routePayload(),draft);
 c.selectRouteDraft('m1','stored');assert.equal(c.points[0].yaw,null);assert.equal(c.S.routes[0].points[0].yaw,0);
 c.S.maps[0].fingerprint='replacement';assert.throws(()=>c.routePayload(),/重新核对/);
 c.mountRouteDraft();assert.equal(c.points.length,0);
});
