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
 function paint(){
  if(page!=='motion')return;
  const current=capabilityKey===connection()?capabilities:null,gos=current?.gos;
  const engineChoice=$('#route-navigation-engine'),policyChoice=$('#disconnect-policy');
  if(!engineChoice||!policyChoice)return;
  const engine=engineChoice.value,policy=policyChoice.value;
  const options=routeOptions(),issue=routeVersionConflict()||patrolConflict(points,options);
  const docking=points.some(p=>p.type===3);
  const stations=points.some(p=>p.station_action);
  const active=['running','cancelling','stopping'].includes(S?.nav?.status);
  engineChoice.disabled=active;policyChoice.disabled=active;
  const stop=Array.from(policyChoice.options).find(o=>o.value==='stop');
  if(stop)stop.textContent=patrolPolicyName(engine);
  paintConstraint(issue,engine);
  paintRequirements(policy!=='stop'&&!issue?.engine&&!issue?.policy);
  const status=S?.mode==='demo'?'离线演示 · 不连接机器人':
   S?.online!==true?'等待连接机器人':docking?'含充电航点 · 原厂自动回充':
   engine==='native'?'':gos?.available?'GOS 机载寻路已就绪':gos?.message||'正在核对 GOS 机载寻路服务';
  text('route-summary',patrolBrief(points,options));
  text('navigation-executor-status',status);
  let help='';
  if(engine==='gos')help='电脑心跳中断 5 秒后，GOS 机载服务请求停车。';
  else if(policy==='stop')help='电脑请求停车。电脑与机器人断联时，无法保证立即停车。可选 NOS 驻机停车或 GOS 机载寻路。';
  else if(!issue||issue.preset)help=current?.available===true&&current.policies?.includes(policy)?
    '电脑断联后，NOS 驻机服务按所选方式执行。':
    '可先保存路线。执行前需要支持所选策略的 NOS 驻机导航服务。';
  if(engine==='native'&&stations&&!patrolNeedsGos(points))help+=' 到点停稳后由电脑统计人数。';
  if(engine==='native'&&options.collectors.length&&!patrolNeedsGos([],options.collectors))help+=' 人数由电脑统计，断联期间暂停。';
  text('disconnect-policy-help',help+' 离开网页不会自动结束任务。');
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
