'use strict';
(function(){
 let capabilities=null,capabilityKey='',loading=false,checked=0;
 const connection=()=>[S?.server_instance,S?.connection_generation,S?.mode,S?.ip,S?.online].join('|');
 const REQUIREMENTS=[
  {id:'route-arrival',value:'continue',label:'自动接续'},
  {id:'nav-mode',value:'1',label:'自主导航'},
  {id:'nav-speed',value:'1',label:'低速'},
  {id:'nav-gait',value:'flat',label:'敏捷平地'},
  {id:'nav-manner',value:'0',label:'前进'}
 ];
 function paintMarkup(id,markup){
  const host=$('#'+id);if(!host||host._markup===markup)return;
  host._markup=markup;host.hidden=!markup;host.innerHTML=markup;
 }
 function paintConstraint(issue,engine){
  let markup='';
  if(issue){
   const button=issue.engine?`<button type="button" class="btn small" data-ui="apply-required-engine" data-engine="${issue.engine}">切换为${patrolEngineNames[issue.engine]}</button>`:
    issue.policy?`<button type="button" class="btn small" data-ui="apply-required-stop">改为${patrolPolicyName(engine)}</button>`:'';
   markup=`<div class="constraint-body"><strong>${issue.engine?'当前寻路方式与路线不匹配':'请先调整路线设置'}</strong><span>${issue.message}</span></div>${button}`;
  }
  paintMarkup('route-constraint',markup);
 }
 function paintRequirements(show){
  const rows=REQUIREMENTS.map(item=>({...item,met:($('#'+item.id)?.value||item.value)===item.value}));
  const incomplete=rows.some(row=>!row.met);
  paintMarkup('policy-requirements',show?'<div class="requirements-title">NOS 驻机任务设置</div>'+
   '<ul class="requirements-list">'+rows.map(row=>`<li class="${row.met?'met':'pending'}">${row.label}</li>`).join('')+'</ul>'+
   (incomplete?'<button type="button" class="btn small" data-ui="apply-policy-preset">一键设为所需设置</button>':''):'');
 }
 // An active task can come from another tab, a saved route, or a
 // reconciliation after restart. The editor is never its source of truth.
 function taskBrief(nav){
  const count=nav.route?.points?.length,executor=nav.stop_executor||nav.executor;
  const policy=nav.disconnect_policy,parts=['当前任务',count?count+' 个航点':'航点待确认'];
  const stale=S.online!==true||typeof stateFresh==='function'&&!stateFresh();
  let status='',help='';
  if(S.mode==='demo'){
   parts.push('离线演示');
   status='仅模拟任务进度，不连接机器人。';
  }else if(executor==='gos'){
   parts.push(patrolEngineNames.gos,patrolPolicyName('gos'));
   help='电脑心跳中断 5 秒后，GOS 机载服务请求停车。';
  }else if(executor==='nos'&&['resident_stop','finish','return','finish_return'].includes(policy)){
   parts.push(patrolEngineNames.native,patrolPolicyName('native',policy));
   help='电脑断联后，NOS 驻机服务按本次任务的策略执行。';
  }else if(executor==='desktop'||nav.engine==='platform'){
   parts.push(nav.engine==='platform'?patrolEngineNames.platform:patrolEngineNames.native,patrolPolicyName('native'));
   help='电脑请求停车。电脑与机器人断联时，无法保证立即停车。';
  }else{
   parts.push('断联策略待确认');
   help='请核对任务状态，断联时无法确认停车。';
  }
  if(nav.pause_at_point===true)parts.push('任务航点暂停');
  if(stale||nav.phase==='resident_unknown')status='任务状态待更新，请核对连接和停车反馈。';
  else if(['validating','resident_starting'].includes(nav.phase))status='正在核对任务，等待执行确认。';
  const collectors=nav.route?.options?.collectors;
  if(S.mode==='live'&&executor!=='gos'&&collectors?.some(c=>c.kind==='people_count'&&['front','rear'].includes(c.camera)))
   help+=' 电脑端人数统计在断联期间暂停。';
  return {summary:parts.join(' · '),status,help};
 }
 function paint(){
  if(page!=='motion')return;
  const current=capabilityKey===connection()?capabilities:null,gos=current?.gos;
  const engineChoice=$('#route-navigation-engine'),policyChoice=$('#disconnect-policy');
  if(!engineChoice||!policyChoice)return;
  const engine=engineChoice.value,policy=policyChoice.value;
  const options=routeOptions(),issue=routeVersionConflict()||patrolConflict(points,options);
  const docking=points.some(p=>p.type===3);
  const stations=points.some(p=>p.station_action);
  const active=['running','cancelling','stopping'].includes(S?.nav?.status)||S?.nav?.execution_state==='stop_unconfirmed';
  const task=active||S?.nav?.status==='paused'?taskBrief(S.nav):null;
  engineChoice.disabled=active;policyChoice.disabled=active;
  const stop=Array.from(policyChoice.options).find(o=>o.value==='stop');
  if(stop)stop.textContent=patrolPolicyName(engine);
  paintConstraint(issue,engine);
  paintRequirements(policy!=='stop'&&!issue?.engine&&!issue?.policy);
  const status=S?.mode==='demo'?'离线演示 · 不连接机器人':
   S?.online!==true?'等待连接机器人':docking?'含充电航点 · 原厂自动回充':
   engine==='native'?'':gos?.available?'GOS 机载寻路已就绪':gos?.message||'正在核对 GOS 机载寻路服务';
  text('route-summary',task?.summary??((S.nav?.route?'编辑路线 · ':'')+patrolBrief(points,options)));
  text('navigation-executor-status',task?.status??(S.mode==='demo'||!S.online?'':status));
  const policyDetails=$('#trip-policy');
  if(policyDetails){
   const actual=S.nav||{},owner=actual.stop_executor||actual.executor;
   const source=task?owner||(actual.engine==='platform'?'desktop':'unknown'):
    engine==='gos'?'gos':policy==='stop'||issue?.policy?'desktop':'nos';
   policyDetails.hidden=S.mode==='demo'&&!!task;
   const summary={desktop:'电脑断联时无法保证立即停车',gos:'心跳中断 5 秒后由 GOS 请求停车',
    nos:'断联后由 NOS 执行所选策略',unknown:'断联策略待确认'};
   text('route-risk',summary[source]||summary.unknown);
  }
  let help='';
  if(engine==='gos')help='电脑心跳中断 5 秒后，GOS 机载服务请求停车。';
  else if(policy==='stop')help='电脑请求停车。电脑与机器人断联时，无法保证立即停车。可选 NOS 驻机停车或 GOS 机载寻路。';
  else if(!issue||issue.preset)help=current?.available===true&&current.policies?.includes(policy)?
    '电脑断联后，NOS 驻机服务按所选方式执行。':
    '可先保存路线。执行前需要支持所选策略的 NOS 驻机导航服务。';
  if(engine==='native'&&stations&&!patrolNeedsGos(points))help+=' 到点停稳后由电脑统计人数。';
  if(engine==='native'&&options.collectors.length&&!patrolNeedsGos([],options.collectors))help+=' 人数由电脑统计，断联期间暂停。';
  text('disconnect-policy-help',((task?.help??help)+' 离开网页不会自动结束任务。').trim());
  const save=$('[data-ui="save-route"]');
  if(save){save.disabled=!!issue||!points.length;save.title=issue?.message||'';}
 }
 async function refresh(){
  if(page!=='motion'||S?.mode!=='live'||S?.online!==true)return;
  const current=connection();if(current!==capabilityKey){capabilities=null;checked=0;}
  if(loading||Date.now()-checked<30000)return;
  loading=true;capabilityKey=current;
  try{const result=await api('/api/nav/resident/capabilities',undefined,true);if(current===connection())capabilities=result;}
  catch(_){if(current===connection())capabilities={gos:{message:'GOS 机载寻路服务暂不可用'}};}
  finally{loading=false;checked=Date.now();paint();}
 }
 function recheck(){
  captureRouteDraft();invalidateGoalPlan();refreshNavActions();paintGoalPlan();drawMap();
 }
 ui['apply-required-engine']=()=>{
  const issue=patrolConflict(points,routeOptions());
  if(issue?.engine){$('#route-navigation-engine').value=issue.engine;recheck();}
 };
 ui['apply-required-stop']=()=>{$('#disconnect-policy').value='stop';recheck();};
 ui['apply-policy-preset']=()=>{
  for(const item of REQUIREMENTS){const el=$('#'+item.id);if(el)el.value=item.value;}
  recheck();
 };
 const previousPaint=paintGoalPlan;
 paintGoalPlan=function(...args){previousPaint.apply(this,args);paint();};
 const previousRender=render;render=function(...args){previousRender.apply(this,args);paint();refresh();};
 const previousUpdate=update;update=function(...args){previousUpdate.apply(this,args);paint();refresh();};
})();
