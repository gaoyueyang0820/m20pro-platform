'use strict';

// 页面标题与副标题只在 app.js 的 pages 注册表中定义一次，此处不再覆盖。
overview=function(){
 return heading(btn('导出状态','export','','download'))+
 `<div id="next-step" class="next-step"></div>
  <div class="kpi-grid">
   <div class="card kpi"><div class="kpi-label">${icon('battery')}电量</div><div class="kpi-value" id="kpi-battery">—</div><div class="kpi-note" id="kpi-battery-note">前侧 / 后侧电池</div></div>
   <div class="card kpi"><div class="kpi-label">${icon('maps')}定位</div><div class="kpi-value" id="kpi-loc">—</div><div class="kpi-note" id="kpi-loc-note">机器人是否知道自己在哪</div></div>
   <div class="card kpi"><div class="kpi-label">${icon('temp')}最高关节温度</div><div class="kpi-value" id="kpi-temp">—</div><div class="kpi-note" id="kpi-temp-note">反馈温度 · 持续更新</div></div>
  </div>
  <div class="section-gap">${card('当前任务','<div id="overview-task"></div>','tasks',btn('任务中心','goto-tasks','small ghost','arrow'))}</div>
  <div class="section-gap">${card('运行状态',`<div class="card-pad"><div class="health-row">${kv('运动状态','—','health-motion')}${kv('使用模式','—','health-mode')}${kv('当前步态','—','health-gait')}${kv('硬急停','—','health-hes')}${kv('充电状态','—','health-charge')}</div><div class="quick-actions">${cmd('站立','stand')}${cmd('趴下','lie')}${cmd('停止运动','stop','danger')}</div></div>`,'sensors')}</div>
  <div class="section-gap">${card('机器人数字视图',stage()+`<div class="source-note" id="overview-source"></div>`,'joints','<span class="pill gray" id="model-pill">等待机身回报</span>')}</div>
  <div class="equal-split section-gap">
   ${card('最近动态','<div class="log-scroll" id="overview-logs"></div>','clock')}
   ${card('计算单元温度',`<canvas id="temp-chart" class="mini-chart" style="width:100%;height:120px;display:block"></canvas><div class="chart-legend"><span>最近 60 秒</span><span><span class="dot"></span>最高主机温度 / °C</span></div>`,'cpu')}
  </div>`;
};
ui['work-sensors']=()=>navigate('sensors');ui['work-diagnostics']=()=>navigate('diagnostics');
let operationHideTimer=null;
const detailedOperation=setOperation;
setOperation=function(label,progress,message,status){
 detailedOperation(label,progress,message,status);clearTimeout(operationHideTimer);
 const panel=$('#hub-operation');if(panel&&!panel.querySelector('[data-ui="hide-operation"]')){
  const close=document.createElement('button');close.type='button';close.className='operation-close';close.dataset.ui='hide-operation';close.textContent='×';close.title='关闭操作提示';panel.append(close);
 }
 if(status==='completed'||!status&&progress>=1)operationHideTimer=setTimeout(()=>panel?.setAttribute('hidden',''),1800);
};
ui['hide-operation']=()=>$('#hub-operation')?.setAttribute('hidden','');

const fullConnectionCenter=connectionCenter;
connectionCenter=function(){
 fullConnectionCenter();if(!connections)return;
 const content=$('#connection-content'),form=$('#connections-profile-form');if(!content||!form)return;
 const share=$('#sharing-panel');
 const hostCard=(role,title,description)=>{
  const target=connections.targets?.[role];
  let actions='';
  if(role==='aos')actions='<button type="button" class="text-button" data-pair-role="aos">重新配对</button>';
  else if(target&&!target.enabled)actions='<button type="button" class="text-button" data-ui="open-connection-advanced">在高级管理中启用</button>';
  else if(target&&!target.deployed)actions=`<button type="button" class="text-button" data-quick-setup="${role}">完成首次连接</button>`;
  else if(target)actions=`<div class="button-row"><button type="button" class="text-button" data-connection-role="${role}" data-connection-operation="connect">连接</button><button type="button" class="text-button" data-connection-role="${role}" data-connection-operation="disconnect">断开</button><button type="button" class="text-button" data-service-role="${role}" data-service-operation="status">服务状态</button></div>`;
  return `<div><strong>${title}<small>${description}</small></strong><span id="quick-host-${role}">等待读取</span>${actions}</div>`;
 };
 const quick=document.createElement('section');quick.className='card quick-connect';
 quick.innerHTML=`<div class="card-pad"><h2>连接机器人 <span class="pill gray" id="connection-state-pill">读取连接状态</span></h2><div class="connection-state" id="connection-summary" hidden></div><div class="quick-connect-form">${field('机器人地址','quick-aos-ip',connections.aos_ip)}${btn('自动查找','discover-robot','','refresh')}${btn('连接机器人','hub-connect','primary','link')}${btn('离线体验','hub-demo')}<button type="button" class="btn small ghost" data-ui="hub-disconnect" id="connection-disconnect" hidden>断开</button></div><p class="help">电脑与机器人接入同一 Wi-Fi。连接后平台自动维护已启用的主机通道；首次安装需要设备密码，密码只用于本次安装。</p></div>`;
 const hosts=document.createElement('section');hosts.className='card section-gap';
 hosts.innerHTML=`<div class="card-header"><h2 class="card-title">主机状态</h2><span class="help">按已启用的通道维护后台连接</span></div><div class="card-pad"><div class="quick-hosts">${hostCard('aos','AOS','运动控制 · UDP 直连')}${hostCard('nos','NOS','建图、定位与导航')}${hostCard('gos','GOS','用户扩展程序')}</div><p class="help">AOS 由 UDP 直连，无需后台通道；NOS / GOS 完成首次安装后可单独连接，服务需单独启动。</p></div>`;
 const advanced=document.createElement('details');advanced.className='connection-advanced optional-services';advanced.id='connection-advanced';
 advanced.innerHTML='<summary>高级管理：账号、服务与网络设置</summary><p class="help card-pad">机器人地址与连接方式见页面上方。这里保存主机账号、运行环境脚本与端口，修改后下次连接生效。</p>';advanced.append(form);
 if(typeof form.querySelectorAll==='function'){
  for(const duplicate of form.querySelectorAll('[data-ui="hub-connect"],[data-ui="hub-demo"]'))duplicate.remove();
  for(const primary of form.querySelectorAll('.btn.primary'))primary.classList.remove('primary');
 }
 content.replaceChildren(quick);
 if(share){const sharing=document.createElement('details');sharing.className='sharing-fold card';sharing.innerHTML='<summary>同一 Wi-Fi 的其他电脑如何使用</summary>';sharing.append(share);content.append(sharing);}
 content.append(hosts);content.append(advanced);
 $('#quick-aos-ip').addEventListener('input',event=>{$('#hub-aos-ip').value=event.target.value;});
 paintQuickConnections();
};
ui['open-connection-advanced']=()=>{const advanced=$('#connection-advanced');if(!advanced)return;advanced.open=true;advanced.scrollIntoView({behavior:'smooth',block:'start'});};
function paintQuickConnections(){
 if(page!=='settings')return;
 const discover=$('[data-ui="discover-robot"]');if(discover)discover.disabled=typeof connectionDiscoveryBusy!=='undefined'&&connectionDiscoveryBusy;
 const demo=S.mode==='demo',online=!!S.online,ip=S.ip||connections?.aos_ip||'机器人地址待配置';
 text('quick-host-aos',demo?'离线演示':online?'已连接':'等待回包');
 for(const role of ['nos','gos'])text('quick-host-'+role,demo?'未连接实机':connectionNames[connections?.targets?.[role]?.state?.status]||'尚未连接');
 const summary=$('#connection-summary');
 if(summary){summary.hidden=false;summary.textContent=demo?'离线演示 · 未连接实机，遥测与地图均为模拟数据。':online?('已连接 '+ip+' · UDP 状态正常；运动控制需在驾驶页重新开启。'):('等待回包 · '+ip+'：请检查电脑与机器人是否在同一网络。');}
 const pill=$('#connection-state-pill');
 if(pill){pill.textContent=demo?'离线演示':online?'已连接':'等待回包';pill.className='pill '+(demo?'amber':online?'green':'gray');}
 const disconnect=$('#connection-disconnect');if(disconnect)disconnect.hidden=demo;
 const panel=$('#sharing-panel');if(panel&&!panel.closest('.sharing-fold')){
  const fold=document.createElement('details');fold.className='sharing-fold card';fold.innerHTML='<summary>同一 Wi-Fi 的其他电脑如何使用</summary>';panel.before(fold);fold.append(panel);
 }
}
const dailyConnectionLoad=loadConnections;
loadConnections=async function(paint=false){await dailyConnectionLoad(paint);if(page==='settings'&&!$('#quick-aos-ip')&&connections)connectionCenter();paintQuickConnections();};
settings=function(){
 return heading(btn('导出工作区','export','','download')+btn('设备维护','maintenance-modal','small','settings'))+
  operationPanel()+'<div id="connection-content"></div><div class="section-gap">'+iotAccessCard('物联网平台')+'</div>';
};

const detailedMapsPage=mapsPage;
let mappingView='cloud';
mapsPage=function(){
 const holder=document.createElement('div');holder.innerHTML=detailedMapsPage();
 const cloud=holder.querySelector('#cloud-view')?.closest('.card')?.outerHTML||'';
 const files=holder.querySelector('#hub-upload-form')?.closest('.card')?.outerHTML||'';
 const gridTools=holder.querySelector('#grid-tools');
 if(gridTools){gridTools.querySelector('#nos-map-name')?.closest('.card')?.remove();gridTools.open=false;}
 const grid=gridTools?.outerHTML||'';
 return heading(btn('同步活动地图','sync-map','','refresh')+btn('去建图','goto-autonomy','','maps'))+operationPanel()+
 `<section class="card mapping-phase-card"><div><span id="mapping-phase" class="mapping-phase idle">等待状态</span><strong id="mapping-phase-message">正在读取建图状态</strong><small id="mapping-phase-extra"></small><button type="button" class="btn small" data-ui="map-fusion-retry" hidden>重试融合</button></div></section>
  <div class="mapping-layout">
   <aside class="mapping-sidebar">
    ${card('我的地图','<div class="map-library-toolbar"><input id="map-library-search" type="search" placeholder="搜索地图名称或编号" aria-label="搜索地图"><div><span id="map-library-count" class="help"></span><button class="text-button" data-ui="map-library-trash">回收站</button></div></div><div id="map-batch-bar" class="map-batch-bar" hidden></div><div id="remote-map-list" class="compact-map-library"></div><p id="map-disk" class="help card-pad"></p>','maps',`<div class="button-row"><span id="map-library-source" class="pill ${S.mode==='demo'?'amber':'gray'}">${S.mode==='demo'?'演示 NOS':'NOS'}</span>${btn('编辑地图','map-library-edit','small')}</div>`)}
    ${mapLearningVersions()}
    <section class="card card-pad selected-map-work"><div><strong id="selected-map-info">请选择一张地图</strong><p class="help">选择地图后可用于导航、导出或继续补扫。</p></div>${select('栅格','remote-grid-id',[[0,'栅格 0']])}<div class="button-row">${btn('用于导航','map-use-navigation','primary','navigation')}</div><h4 class="field-heading">导出与维护</h4><div class="button-row">${btn('导出地图包','export-selected-map','')}${btn('补扫与版本','map-project','')}</div></section>
   </aside>
   <div class="mapping-visuals">
    <div class="mapping-view-toolbar">
     <div class="segmented">${[['cloud','三维点云'],['grid','二维地图'],['scan','俯视扫描'],['both','对照查看']].map(([key,label])=>`<button class="${mappingView===key?'active':''}" data-scan-view="${key}" aria-pressed="${mappingView===key}">${label}</button>`).join('')}</div>
     <div class="mapping-view-actions">
      <span id="scan-receive-state">选择已保存地图，或在建图时接收实时点云</span>
      ${btn('刷新地图','map-library-refresh','small','refresh')}
     </div>
    </div>
    <div id="mapping-views" class="mapping-views show-${mappingView}"><div class="mapping-cloud">${cloud}</div><section class="card mapping-scan" id="map-scan-section"><div class="card-header"><h2 class="card-title">${icon('sensors')}雷达俯视扫描</h2><span id="scan-frame" class="pill gray">等待数据</span></div><div class="scan-canvas-wrap"><canvas id="mapping-scan"></canvas><p id="scan-empty">开始接收点云后显示 XY 俯视投影</p></div><p class="help card-pad">雷达扫描俯视投影</p></section><section class="card mapping-grid"><div class="card-header"><h2 class="card-title">${icon('maps')}二维栅格地图</h2><span id="map-grid-name" class="pill gray"></span></div><div class="map-grid-preview"><img id="map-grid-image" alt="选中地图的二维栅格" hidden><p id="map-grid-message" class="help" role="status">请从地图库选择地图</p></div></section></div>
   </div>
  </div>
  <details class="card map-file-tools" id="map-file-tools"><summary>地图包导入、电脑文件与详细定位工具</summary><div class="map-file-tools-content">${files}${grid}<div class="button-row">${btn('地图文件详情','map-details','small')}${btn('本机 drmap 帮助','map-vendor-help','small')}</div></div></details>
  <details class="card mapping-log-fold"><summary>查看建图日志</summary><div id="mapping-progress" class="card-pad"></div></details>`;
};
ui['map-files-open']=()=>{$('#map-file-tools').open=true;$('#map-file-tools').scrollIntoView({behavior:'smooth'});};
function paintMappingGrid(){
 if(page!=='maps'||mappingView!=='grid')return;
 const image=$('#map-grid-image'),message=$('#map-grid-message');
 if(!image||!message)return;
 const map=mapLibrary.maps.find(row=>row.name===selectedRemote);
 const grid=$('#remote-grid-id')?.value||'0';
 text('map-grid-name',map?`${map.display_name||map.name} · 栅格 ${grid}`:'');
 if(!map||!map.grids.includes(Number(grid))){
  image.hidden=true;delete image.dataset.previewKey;image.removeAttribute('src');
  message.hidden=false;message.textContent=map?'该地图没有可查看的二维栅格':'请从地图库选择地图';return;
 }
 const key=JSON.stringify([navigationMapScope(),map.name,grid,map.modified]);
 if(image.dataset.previewKey===key)return;
 image.dataset.previewKey=key;image.hidden=true;message.hidden=false;message.textContent='正在加载二维地图…';
 image.onload=()=>{if(image.dataset.previewKey===key){image.hidden=false;message.hidden=true;}};
 image.onerror=()=>{if(image.dataset.previewKey===key)message.textContent='二维地图加载失败，请切换视图后重试';};
 image.src='/api/maps/library/preview?'+new URLSearchParams({name:map.name,grid_id:grid});
}
let buildState=null,scanSequence=null,workflowBuildRequest=null;
let scanReceivedAt=0;
const workflowShowCloud=showCloud;
showCloud=function(data,fit=true){scanReceivedAt=Date.now();workflowShowCloud(data,fit);};
loadBuildStatus=async function(){
 const scope=navigationMapScope(),sourcePage=page;
 if(workflowBuildRequest?.scope===scope)return;
 const token={scope};workflowBuildRequest=token;buildLoading=true;const current=()=>workflowBuildRequest===token&&scope===navigationMapScope();
 try{
  const r=await api('/api/maps/build/status',undefined,true);if(!current())return;buildState=r;
  const phase=r.phase||'unconfirmed',labels={idle:'未开始',starting:'启动中',collecting:'正在采集',saving:'停止并保存中',saved:'已保存',interrupted:'采集中断 · 数据保留',empty:'已停止 · 无地图产物',external_collecting:'外部建图任务',unconfirmed:'状态待核对',error:'需要处理'};
  const pill=$('#mapping-phase');if(pill){pill.textContent=(r.demo?'演示 · ':'')+(labels[phase]||phase);pill.className='mapping-phase '+phase;}
  text('mapping-phase-message',r.message||'暂未收到采集状态，请检查 NOS 连接');
  text('mapping-phase-extra',r.result_maps?.length?'结果地图：'+r.result_maps.join('、'):r.fusion?'本轮融合：'+r.fusion.keyframes+' 帧 · 回环 '+r.fusion.loop_constraints+' 个 · 配准误差 '+r.fusion.quality.rmse_m+' m':r.in_progress&&r.mapping?.context?.base?'正在补扫：'+r.mapping.context.base:r.in_progress&&r.mapping?.name?'正在创建：'+r.mapping.name:r.demo?'演示采集 · 无真实雷达数据':'等待采集状态');
  const start=$('[data-ui="hub-mapping-start"]'),stop=$('[data-ui="hub-mapping-stop"]');if(start)start.disabled=!!r.in_progress;if(stop)stop.disabled=!r.in_progress;
  const retry=$('[data-ui="map-fusion-retry"]');if(retry)retry.hidden=!r.can_retry_fusion||!!r.in_progress;
  html('mapping-progress',['mapping','stop_mapping'].map((key,i)=>`<strong>${i?'保存日志':'启动日志'}</strong><pre class="pre">${esc(r[key]?.output||r[key]?.message||'暂无日志')}</pre>`).join(''));
  if(r.phase==='saved'&&r.result_maps?.length&&lastBuildEnd!==scope+'|'+r.result_maps.join(',')){
   const previousSelection=selectedRemote;await loadMapLibrary();if(!current()||page!==sourcePage||previousSelection&&selectedRemote!==previousSelection)return;
   if(!mapLibrary.maps.some(m=>m.name===r.result_maps[0]))return;
   lastBuildEnd=scope+'|'+r.result_maps.join(',');selectedRemote=r.result_maps[0];paintMapLibrary();liveCloudTopic=null;
   if(r.fusion&&mapLibrary.active===selectedRemote){try{const synced=await syncNavigationMap(selectedRemote,r.fusion.grid_id||0);if(!current()||!synced||page!==sourcePage)return;points=[];routeId=null;}catch(e){if(!current())return;toast('新版本已保存，导航栅格暂未同步：'+e.message,true);}}
   if(current()&&page==='maps')previewCloud('map',selectedRemote).catch(e=>{if(current())toast('地图已保存，点云预览暂不可用：'+e.message,true);});
  }
 }catch(e){if(current()){text('mapping-phase-message','暂时无法读取建图状态：'+e.message);text('mapping-phase','状态不可读');}}
 finally{if(workflowBuildRequest===token){workflowBuildRequest=null;buildLoading=false;}}
};
ui['map-build-status']=loadBuildStatus;
ui['map-fusion-retry']=async()=>{
 await job('/api/maps/library/build',{action:'retry_fusion'},'重试融合');await loadBuildStatus();
};
ui['hub-mapping-start']=async()=>{
 await job('/api/maps/start-here',{name:$('#hub-map-name').value},'停稳并启动建图');await loadBuildStatus();
 if(S.mode==='live'){if($('#live-cloud-topic'))$('#live-cloud-topic').value='/SLAM_ALIGNED_POINTS';ui['cloud-live']().catch(()=>{});}toast(S.mode==='demo'?'演示建图已开始':'启动已提交，请观察采集状态与点云');
};
ui['hub-mapping-stop']=async()=>{
 await job('/api/maps/library/build',{action:'stop'},'停止并保存地图');await loadBuildStatus();await loadMapLibrary();toast(S.mode==='demo'?'演示保存完成':'保存已提交，请等待“已保存”状态');
};
function drawScan(){
 if(cloudSource?.kind==='live'){
  const age=(cloudData?.age||0)+(Date.now()-scanReceivedAt)/1000,fresh=cloudData?.fresh&&age<3;
  text('scan-frame',fresh?'实时扫描':'点云已过期');text('scan-receive-state',fresh?'实时点云 · '+(cloudData.frame_id||'坐标系待提供')+' · '+age.toFixed(1)+' 秒前':'等待新点云，当前保留最后一帧');
 }
 const canvas=$('#mapping-scan');if(!canvas||!canvas.clientWidth||!canvas.clientHeight||!cloudData?.points?.length)return;
 const key=cloudData;if(scanSequence===key&&canvas.width===Math.round(canvas.clientWidth*(devicePixelRatio||1)))return;scanSequence=key;
 const ratio=Math.min(devicePixelRatio||1,2),w=canvas.clientWidth||600,h=canvas.clientHeight||360;canvas.width=w*ratio;canvas.height=h*ratio;
 const ctx=canvas.getContext('2d');ctx.scale(ratio,ratio);ctx.fillStyle='#13272e';ctx.fillRect(0,0,w,h);
 const [lo,hi]=cloudData.bounds,s=Math.min((w-40)/Math.max(.1,hi[0]-lo[0]),(h-40)/Math.max(.1,hi[1]-lo[1]));
 const ox=(w-(hi[0]-lo[0])*s)/2,oy=(h-(hi[1]-lo[1])*s)/2;
 ctx.fillStyle='#68d6b2';const stride=Math.max(1,Math.ceil(cloudData.points.length/20000));
 for(let i=0;i<cloudData.points.length;i+=stride){const p=cloudData.points[i];ctx.fillRect(ox+(p[0]-lo[0])*s,h-oy-(p[1]-lo[1])*s,1.6,1.6);}
 $('#scan-empty').hidden=true;
 if(cloudSource?.kind!=='live'){text('scan-frame','已保存地图');text('scan-receive-state','当前显示已保存的点云地图');}
}

let navIntent='goal';
function logicalMapKey(map){return JSON.stringify([map.robot_ip||null,map.robot_map_name||map.name,map.grid_id||0,map.origin,map.resolution,map.width,map.height,map.fingerprint,!!map.demo]);}
mapSelect=function(){
 const groups=new Map();for(const map of S.maps){const key=logicalMapKey(map),old=groups.get(key);if(!old||map.id===mapId||old.id!==mapId&&map.verified_for_robot&&!old.verified_for_robot)groups.set(key,map);}
 return `<div class="field"><label for="map-select">当前编辑地图</label><select id="map-select">${[...groups.values()].map(m=>`<option value="${esc(m.id)}" ${m.id===mapId?'selected':''}>${esc(m.name)}${m.demo?' [演示]':S.mode==='demo'?' [离线缓存]':m.verified_for_robot?' · 已同步':' · 需核对'}</option>`).join('')}</select></div>`;
};
renderRoutes=function(){
 const list=$('#route-list');if(!list)return;
 const selected=selectedMap(),key=selected&&logicalMapKey(selected);
 const routes=S.routes.filter(r=>{const m=S.maps.find(m=>m.id===r.map_id);return m&&(page!=='motion'||logicalMapKey(m)===key);});
 const fold=$('#patrol-saved');
 if(fold){
  fold.hidden=!routes.length;
  text('saved-count',routes.length+' 条');
  if(!routes.length)fold.open=false;
 }
 const markup=routes.map(r=>`<div class="route-row">
  <div><strong title="${esc(r.name)}">${esc(r.name)}</strong><small>${esc(patrolBrief(r.points,r.options,true))}${page==='tasks'?' · '+esc(S.maps.find(m=>m.id===r.map_id)?.name):''}</small></div>
  <div><button class="btn small" data-route-load="${esc(r.id)}">编辑</button>
   <button class="btn small" data-route-run="${esc(r.id)}">执行</button>
   <button class="btn small ghost route-delete" data-route-delete="${esc(r.id)}" aria-label="删除路线 ${esc(r.name)}">删除</button></div>
 </div>`).join('')||(fold?'':'<p class="idle-task">还没有保存的路线</p>');
 if(list._routeMarkup!==markup){list.innerHTML=markup;list._routeMarkup=markup;}
 for(const b of list.querySelectorAll('[data-route-delete]'))b.disabled=['running','cancelling','stopping'].includes(S.nav.status);
};
function confirmRouteDelete(id){
 const route=S.routes.find(r=>r.id===id);
 if(!route)throw Error('路线已变化，请重新选择');
 const scope=connectionKey(S),identity=JSON.stringify([scope,route]);
 const name=route.name,map=S.maps.find(m=>m.id===route.map_id)?.name;
 modal('删除已保存的路线',`<p>将永久删除「${esc(name)}」（${esc(map||'地图待核对')}，${route.points.length} 个航点）。删除后无法恢复，历史任务不受影响。</p>`,
  [{label:'删除路线',ui:'confirm-route-delete',style:'danger'}]);
 const dialog=$('#modal');
 ui['confirm-route-delete']=async()=>{
  const button=$('[data-ui="confirm-route-delete"]');
  if(!dialog.open||!button||button.disabled)return;
  if(!stateFresh()||identity!==JSON.stringify([connectionKey(S),S.routes.find(r=>r.id===id)])){
   dialog.close();throw Error('连接或路线已变化，请重新选择');
  }
  button.disabled=true;
  try{
   await api('/api/route/delete',{id});
   if(button.isConnected)dialog.close();
   if(connectionKey(S)!==scope)return;
   for(const [key,draft] of routeDrafts)if(draft.id===id)routeDrafts.delete(key);
   const editing=routeId===id;
   if(editing){
    routeId=null;routeDraft=null;points=[];
    invalidateGoalPlan();
    if(page==='motion')render();
   }
   await fetchState();
   toast('已删除路线「'+name+'」');
  }finally{button.disabled=false;}
 };
}
// View changes only replace the observation surface. The route draft stays mounted.
const patrolViewByMode={demo:'front',live:'front'};
let initialRouteSection={collection:'patrol-collection',route:'patrol-editor'}[new URLSearchParams(location.search).get('panel')];
function patrolObservation(signal=''){
 const views=[['front','前视'],['rear','后视'],['both','双视角']];
 return `<section class="patrol-observation" id="patrol-live" aria-label="现场视图">
  <header class="patrol-panel-head"><h2>${icon('vision')}现场视图</h2>
   <div class="patrol-feed-status">${signal}</div></header>
  <div id="patrol-viewport"></div>
  <div class="patrol-view-bar" role="group" aria-label="观察视角">
   ${views.map(([view,label])=>`<button type="button" data-patrol-view="${view}">${label}</button>`).join('')}
   <div class="patrol-view-actions">
    <button type="button" data-ui="drive-camera-retry" aria-label="重连画面" title="重连画面">${icon('refresh')}</button>
    <button type="button" data-ui="drive-vision" aria-expanded="false" aria-controls="drive-vision-panel">${icon('vision')}视觉识别</button>
   </div>
  </div></section>`;
}
function showPatrolView(view){
 const viewport=$('#patrol-viewport');
 if(!viewport||viewport.dataset.view===view)return;
 for(const cam of ['front','rear'])cameraClose(cam);
 viewport.dataset.view=view;
 for(const button of $$('[data-patrol-view]'))button.setAttribute('aria-pressed',String(button.dataset.patrolView===view));
 const cameras=activeDriveCameras();
 const message=S.mode==='demo'?'离线演示 · 未接入相机':S.online?'正在连接相机…':'等待机器人连接';
 viewport.innerHTML=cameras.map(cam=>{
  const label=cam==='rear'?'后视':'前视';
  return `<div class="camera-feed"><img id="camera-${cam}" alt="${label}相机" hidden>
   <div id="placeholder-${cam}" class="camera-placeholder">${icon('vision')}<strong>${message}</strong></div>
   <div class="camera-hud"><span>${label}</span><span id="cam-${cam}-tag">${S.mode==='demo'?'无视频流':'等待画面'}</span></div></div>`;
 }).join('');
 if(S.mode==='live')for(const cam of cameras)cameraOpen(cam);
 driveVision.paint();
}
function navigationMapCard(){
 return `<section class="patrol-map" id="patrol-map">
  <header class="patrol-panel-head"><h2>${icon('maps')}路线地图</h2>
   <div class="patrol-map-tools"><button type="button" data-console-section="patrol-editor">路线设置</button>
   <button type="button" data-ui="patrol-expand-map" aria-pressed="false" aria-controls="patrol-map-stage">展开地图</button></div></header>
  <div class="navigation-map-stage" id="patrol-map-stage">${mapStage()}</div></section>`;
}
function paintPatrolDeck(){
 const deck=$('.patrol-deck'),expanded=deck.classList.contains('map-expanded');
 const toggle=deck.querySelector('[data-ui="patrol-expand-map"]');
 toggle.textContent=expanded?'收起地图':'展开地图';
 toggle.setAttribute('aria-pressed',String(expanded));
 showPatrolView(patrolViewByMode[S.mode]);
}
ui['patrol-expand-map']=()=>{
 $('.patrol-deck').classList.toggle('map-expanded');
 paintPatrolDeck();$('#patrol-map').scrollIntoView({block:'start'});
};
document.addEventListener('click',event=>{
 if(event.target.closest('[data-route-load]')&&page==='motion'){
  $('#patrol-route')?.scrollIntoView({block:'start'});
 }
 const jump=event.target.closest('[data-console-section]');
 if(jump&&page==='motion'){
  const target=document.getElementById(jump.dataset.consoleSection);
  target?.scrollIntoView({block:'start'});
  if(target){target.tabIndex=-1;target.focus({preventScroll:true});}
 }
 const choice=event.target.closest('[data-patrol-view]');
 if(!choice)return;
 patrolViewByMode[S.mode]=choice.dataset.patrolView;
 showPatrolView(choice.dataset.patrolView);
});
// 采集项开关变化时展开/收起其配置，并刷新执行入口的状态。
function paintCollectionScene(){
 if(!$('#task-collection-settings'))return;
 refreshNavActions();
}
document.addEventListener('change',event=>{
 const toggle=event.target.closest('[data-collector-enable]');
 if(!toggle||page!=='motion')return;
 const row=toggle.closest('[data-collector]');
 if(row)row.querySelector('[data-collector-options]').hidden=!toggle.checked;
 paintCollectionScene();paintGoalPlan();
});
// A tab owns its editable routes. Keep the geometry and options together even
// while another page replaces the controls. Never copy points to a new grid.
const routeDrafts=new Map();
let routeDraft=null;
function routeDraftKey(id=mapId,route=routeId){
 const map=S.maps.find(m=>m.id===id);
 return JSON.stringify([connectionKey(S),id,route,map?.grid_id,map?.origin,map?.resolution,map?.width,map?.height,map?.grid_fingerprint||map?.fingerprint]);
}
function forgetRouteDrafts(message){
 if(routeDrafts.size&&[...routeDrafts.values()].some(d=>d.points.length||d.edited))toast(message,true);
 routeDrafts.clear();routeDraft=null;
}
function selectRouteDraft(id,route=null){
 const key=routeDraftKey(id,route);
 const saved=S.routes.find(r=>r.id===route&&r.map_id===id);
 const options=structuredClone(patrolExecutionOptions(saved?.points||[],saved?.options));
 if(!routeDrafts.has(key)){
  routeDrafts.set(key,{key,map_id:id,id:route,name:saved?.name||'新路线',points:structuredClone(saved?.points||[]),fingerprint:saved?.fingerprint||S.maps.find(m=>m.id===id)?.fingerprint,
   options,collectionFields:options.collectors||[],edited:false,advanced:false});
 }
 routeDraft=routeDrafts.get(key);
 mapId=id;routeId=route;points=routeDraft.points;
 invalidateGoalPlan();
}
function mountRouteDraft(){
 const id=selectedMap()?.id??null;
 if(routeDraft?.key===routeDraftKey(id))return;
 if(routeDraft?.map_id===id&&routeDraft.id===routeId){
  toast('地图版本已变化，请重新核对航点',true);
  routeId=null;
 }
 if(routeDraft?.map_id!==id)routeId=null;
 selectRouteDraft(id,routeId);
}
function captureRouteDraft(){
 if(!routeDraft||!$('#route-name')||routeDraft.key!==routeDraftKey())return;
 routeDraft.name=$('#route-name').value;
 routeDraft.options=routeOptions();
 routeDraft.collectionFields=taskCollectorOptions(true);
 routeDraft.points=points;
 routeDraft.advanced=$('#route-advanced').open;
 routeDraft.edited=true;
}
function routePayload(){
 captureRouteDraft();
 if(!routeDraft||routeDraft.key!==routeDraftKey())throw Error('设备或地图已变化，请重新核对路线');
 const {name,map_id,options,points:rows,fingerprint}=routeDraft;
 const conflict=routeVersionConflict()||patrolConflict(rows,options);
 if(conflict)throw Error(conflict.message);
 if(!rows.length)throw Error('请先在地图上添加航点');
 return structuredClone({name:name||'新路线',map_id,points:rows,options,...(fingerprint?{fingerprint}:{})});
}
function routeVersionConflict(){
 if(!routeDraft)return null;
 const current=S.maps.find(m=>m.id===mapId)?.fingerprint;
 if(routeDraft.key!==routeDraftKey()||current&&routeDraft.fingerprint&&current!==routeDraft.fingerprint)
  return {message:'地图版本已变化，请重新选择地图并核对航点。'};
 return null;
}
function yawFromEditor(mode,input){
 if(mode!=='manual')return null;
 const value=input?.trim()===''?NaN:Number(input);
 return Number.isFinite(value)&&Math.abs(value)<=180?value*Math.PI/180:NaN;
}
function yawDegrees(yaw){return Number.isFinite(yaw)?String(+(yaw*180/Math.PI).toFixed(8)):'';}
function paintTerminalYaw(){
 const mode=$('#goal-yaw-mode'),angle=$('#goal-yaw');
 if(!mode||!angle)return;
 const yaw=points.at(-1)?.yaw??null;
 mode.value=yaw===null?'auto':'manual';angle.value=yaw===null?'0':yawDegrees(yaw);
 $('#goal-yaw-field').hidden=yaw===null;
}
function updateYaw(event){
 if(page!=='motion')return;
 const field=event.target;
 const terminal=['goal-yaw','goal-yaw-mode'].includes(field.id);
 if(!terminal&&!field.matches('[data-heading],[data-heading-mode]'))return;
 const index=terminal?points.length-1:+(field.dataset.heading??field.dataset.headingMode);
 const mode=terminal?$('#goal-yaw-mode'):$('[data-heading-mode="'+index+'"]');
 const input=terminal?$('#goal-yaw'):$('[data-heading="'+index+'"]');
 if(terminal)$('#goal-yaw-field').hidden=mode.value!=='manual';
 else input.closest('label').hidden=mode.value!=='manual';
 if(!points[index])return;
 points[index].yaw=yawFromEditor(mode.value,input.value);
 invalidateGoalPlan();captureRouteDraft();paintWaypointSummaries();paintGoalPlan();drawMap();
}
function taskCollectionSettings() {
 const saved=routeDraft?.collectionFields||[];
 const types=S.task_collectors||[];
 if(!types.length)return '';
 return `<section id="task-collection-settings" aria-label="沿途采集">
 <div id="collection-config" class="collector-list">${types.map(type=>{
  const current=saved.find(item=>item.kind===type.kind);
  const enabled=routeDraft.options.collectors?.some(item=>item.kind===type.kind);
  const fields=type.fields.map(field=>{
   if(field.device_picker){
    const ids=current?.[field.key]||(current?.device_id?[current.device_id]:[]);
    return iotPicker(ids,`data-collector-field="${esc(field.key)}"`,field.label);
   }
   const value=current?.[field.key]??'';
   const input=field.choices
    ? `<select data-collector-field="${esc(field.key)}">${Object.entries(field.choices).map(([key,label])=>
       `<option value="${esc(key)}" ${key===value?'selected':''}>${esc(label)}</option>`).join('')}</select>`
    : `<input data-collector-field="${esc(field.key)}" inputmode="numeric" pattern="${esc(field.pattern)}" value="${esc(value)}">`;
   return `<label class="field">${esc(field.label)}${input}</label>`;
  }).join('');
  return `<div class="collector-row" data-collector="${esc(type.kind)}">
   <label class="collector-switch"><input type="checkbox" data-collector-enable ${enabled?'checked':''}><span class="collector-switch-title">${esc(type.title)}</span></label>
   <div data-collector-options class="form-grid collector-options" ${enabled?'':'hidden'}>${fields}
    <label class="field">采集间隔（秒）<input data-collector-interval type="number"
     min="${type.min_interval_s}" max="${type.max_interval_s}" step="1" value="${current?.interval_s??type.interval_s}"></label>
   </div></div>`;
 }).join('')}</div>
 </section>`;
}

function taskCollectorOptions(includeDisabled=false) {
 if(!$('#task-collection-settings'))return routeDraft?.options.collectors||[];
 return $$('#task-collection-settings [data-collector]')
  .filter(row=>includeDisabled||row.querySelector('[data-collector-enable]').checked)
  .map(row=>({kind:row.dataset.collector,interval_s:+row.querySelector('[data-collector-interval]').value,
              ...Object.fromEntries([...row.querySelectorAll('[data-collector-field]')].map(field=>[field.dataset.collectorField,field.hasAttribute('data-iot-selection')?iotSelected(field):field.value]))}));
}

function patrolNeedsGos(rows,collectors=[]){
 return rows.some(({station_action:a})=>a&&(!['front','rear'].includes(a.camera)||a.pan&&a.pan!=='none'||a.iot_device_id||a.iot_device_ids?.length))||
  collectors.some(spec=>spec.kind!=='people_count'||!['front','rear'].includes(spec.camera));
}
const patrolEngineNames={native:'原厂导航',gos:'GOS 机载寻路',platform:'电脑寻路'};
function patrolPolicyName(engine,policy='stop'){
 return ({stop:engine==='gos'?'GOS 机载请求停车':'电脑请求停车',resident_stop:'NOS 驻机停车',finish:'完成路线',return:'原路返回',finish_return:'完成后原路返回'})[policy]||'未知策略';
}
function patrolConflict(rows,options){
 const {engine='native',disconnect_policy:policy='stop',collectors=[]}=options;
 const docking=rows.some(p=>p.type===3),stations=rows.some(p=>p.station_action);
 const invalid=rows.findIndex(p=>p.yaw!=null&&(!Number.isFinite(p.yaw)||Math.abs(p.yaw)>Math.PI));
 if(invalid!==-1)return {message:'请填写航点 '+(invalid+1)+' 的朝向，范围为 −180° 至 180°。'};
 if(docking&&(stations||collectors.length))return {message:'充电与采集需分别执行，请移除充电航点或取消采集。'};
 const required=docking?'native':patrolNeedsGos(rows,collectors)?'gos':'';
 if(required&&required!==engine)return {message:required==='native'?'充电航点需要原厂导航。':'外接球机或仪表采集需要 GOS 机载寻路。',engine:required};
 if(policy!=='stop'&&(docking||stations||engine!=='native'))return {message:(docking?'含充电航点的路线':stations?'到点采集':patrolEngineNames[engine])+'不支持当前断联策略。',policy:true};
 if(policy!=='stop'&&(options.pause_at_point||(options.nav_mode??1)!==1||(options.speed??1)!==1||(options.gait??'flat')!=='flat'||(options.manner??0)!==0))
  return {message:'NOS 驻机任务需要自动接续、自主导航、低速、敏捷平地和前进。',preset:true};
 if(engine==='native'&&options.nav_mode===1&&((options.speed??1)!==1||(options.gait??'flat')!=='flat'))
  return {message:'原厂自主导航仅支持低速和敏捷平地，请调整行走参数。'};
 return null;
}
// Legacy records may still contain unconfirmed engine and policy fields.
// Match navigation_request when listing, editing and executing a saved route.
function patrolExecutionOptions(rows,options={}){
 const explicit=options?.explicit_execution===true;
 const engine=explicit&&options.engine|| (patrolNeedsGos(rows,options?.collectors)?'gos':'native');
 const disconnect_policy=explicit&&options.disconnect_policy||'stop';
 return {...options,engine,disconnect_policy};
}
function patrolBrief(rows,options={},saved=false){
 options=patrolExecutionOptions(rows,options);
 const collectors=options.collectors||[],stations=rows.filter(p=>p.station_action).length;
 const engine=options.engine;
 const names=collectors.map(c=>c.kind==='people_count'?({front:'前视人数',rear:'后视人数',ball:'球机人数'})[c.camera]||'人数统计':'物联网读数');
 return [rows.length+' 个航点',patrolEngineNames[engine]||'原厂导航',patrolPolicyName(engine,options.disconnect_policy),
  options.pause_at_point?'任务航点暂停':'自动接续',stations?'到点采集 '+stations+' 处':'',...names,
  saved&&engine!=='gos'&&options.disconnect_policy==='stop'?'断联无法保证立即停车':''].filter(Boolean).join(' · ');
}
function navigationIntent(){
 const options=routeOptions();
 return points.length>1||points.some(point=>point.type!==1||point.station_action)||
        points.length===1&&(options.collectors.length||options.disconnect_policy!=='stop'||options.nav_mode!==1||options.manner!==0||options.gait!=='flat'||options.speed!==1)?'route':'goal';
}
function patrolButtonBlock(){
 return (routeVersionConflict()||patrolConflict(points,routeOptions()))?.message||'';
}
function navigationActions(single){
 const run=single?btn('执行导航','go-goal','primary','play'):btn(points.length>1?'执行巡检':'执行导航','start-nav','primary','play');
 const replan=single&&points.length?btn('重新规划','goal-replan','small'):'';
 return btn('撤销一点','undo-waypoint','small ghost','',!points.length)+replan+btn('保存路线','save-route','','file')+run+
  btn('暂停','pause-nav','','',S.nav.status!=='running')+btn('继续','resume-nav','','',S.nav.status!=='paused')+
  btn('结束任务','cancel-nav')+btn('撤销准备','cancel-preparation');
}
function routeInspector(){
 return `<section class="patrol-editor card" id="patrol-editor" aria-label="路线设置">
  <div class="card-header"><h2 class="card-title">${icon('settings')}路线设置</h2><span id="point-count" class="help"></span></div>
  <div class="patrol-fields">
   <section id="patrol-waypoints" aria-labelledby="waypoint-heading">
    <h3 id="waypoint-heading" class="sr-only">航点顺序</h3>
    <p id="goal-position" class="help"></p><ol id="waypoints"></ol>
   </section>
   <details id="patrol-collection" class="route-advanced" ${routeDraft.options.collectors?.length?'open':''}>
    <summary>沿途采集 <span id="collector-count" class="help"></span></summary>
    ${taskCollectionSettings()||'<p class="help">暂无可选采集项</p>'}
   </details>
   <details id="route-advanced" class="route-advanced">
    <summary>高级设置</summary>
    <p class="help">以下参数已按推荐值预设，一般不需要改动。</p>
    <div class="route-options">
     ${select('寻路方式','route-navigation-engine',[['native','原厂导航'],['gos','GOS 机载寻路']])}
     ${select('电脑断联后','disconnect-policy',[['stop','电脑请求停车'],['resident_stop','NOS 驻机停车'],['finish','完成路线'],['return','原路返回'],['finish_return','完成后原路返回']])}
     ${select('到达任务航点后','route-arrival',[['continue','自动接续'],['pause','暂停等待继续']])}
     ${select('终点朝向','goal-yaw-mode',[['auto','自动朝向'],['manual','指定朝向']])}
     <div id="goal-yaw-field" hidden><label class="field">终点朝向 / 度<input id="goal-yaw" type="number" min="-180" max="180" step="any" value="0" required></label></div>
    </div>
    <details id="dock-route-settings" class="route-advanced" open ${points.some(p=>p.type===3)?'':'hidden'}><summary>机器人行走参数</summary><div class="form-grid">${select('走法','nav-mode',[[1,'自己规划路线'],[0,'走直线']])}${select('速度','nav-speed',[[1,'慢速'],[0,'常速'],[2,'快速']])}${select('步态','nav-gait',[['flat','平地'],['stair','楼梯']])}${select('方向','nav-manner',[[0,'前进'],[1,'倒退']])}</div></details>
   </details>
  </div>
 </section>
 `;
}
function compactDrivePanel(){
 const modes=[['normal',0,'常规 / 手动'],['aux',2,'辅助 / 避障'],['nav',1,'自主导航']];
 const gaits=[['basic','标准基础'],['standard_stair','标准楼梯'],['flat','敏捷平地'],['stair','敏捷楼梯'],['platform','兼容高台']];
 const directions=[['左转','↶','0,0,1'],['前进','↑','1,0,0'],['右转','↷','0,0,-1'],
  ['左移','←','0,1,0'],['停止','停',null],['右移','→','0,-1,0'],null,['后退','↓','-1,0,0'],null];
 return `<section class="patrol-drive card" id="patrol-remote">
  <header class="patrol-panel-head"><h2>${icon('motion')}手动遥控</h2>
   <span id="motion-readiness" class="patrol-readiness"></span>${btn('接管驾驶','nav-takeover','small')}</header>
  <div class="patrol-drive-body">
   <div class="dpad" role="group" aria-label="按住移动，松开停止">
    ${directions.map(d=>d?`<button type="button" ${d[2]?`data-velocity="${d[2]}"`:'class="center" data-ui="motion-stop"'} aria-label="${d[0]}" title="${d[0]}">${d[1]}</button>`:'<span></span>').join('')}
   </div>
   <div class="patrol-drive-options">
    <div class="patrol-drive-buttons">${cmd('站立','stand','small')}${cmd('趴下','lie','small')}</div>
    <label class="patrol-speed" for="motion-speed">遥控幅度 <output id="speed-label" for="motion-speed">0.50</output></label>
    <input class="range" id="motion-speed" type="range" min="0.05" max="0.7" step="0.05" value="0.5">
    <small>WASD 平移 · Q/E 转向 · 松开停止</small>
   </div>
  </div>
  <details class="drive-selection">
   <summary>模式与步态 <span id="drive-mode-state"></span></summary>
   <fieldset><legend>使用模式</legend><div class="drive-choices">
    ${modes.map(([key,id,label])=>`<button type="button" class="btn small" data-action="mode_${key}" data-mode="${id}">${label}</button>`).join('')}
   </div></fieldset>
   <fieldset><legend>步态 <small>切换前先停止运动</small></legend><div class="drive-choices">
    ${gaits.map(([key,label])=>cmd(label,'gait_'+key,'small')).join('')}
   </div></fieldset>
  </details>
 </section>`;
}
function routeEditorPage(){
 const single=navigationIntent()==='goal',drive=driveConsolePanels();
 return heading()+operationPanel()+`
  <div class="patrol-console">
   <div class="patrol-deck drive-columns">
    <div class="drive-live-stack">${patrolObservation(drive.signal)}${driveVisionPanel()}</div>
    <div class="drive-control-stack">${compactDrivePanel()}${driveResultView()}</div>
    <div class="drive-map">
     <div class="drive-map-card">
      ${navigationMapCard()}
      <div class="patrol-map-pick">${mapSelect().replace('当前编辑地图','导航地图')}${field('路线名称','route-name',routeDraft.name)}</div>
     </div>
     <details id="patrol-saved" class="card" hidden>
      <summary>${icon('tasks')}已保存路线 <span class="help" id="saved-count"></span></summary>
      <div id="route-list" class="saved-rows"></div>
     </details>
    </div>
    <div class="drive-plan">
     <section class="patrol-execution card" id="patrol-route">
      <div class="card-header"><h2 class="card-title">${icon('navigation')}行程</h2>
       <span class="pill blue" id="nav-status" role="status" hidden></span>
       ${btn('任务中心','goto-tasks','ghost small','arrow')}
      </div>
      <div class="trip-content">
       <div id="route-readiness" class="route-readiness" hidden></div>
       <div class="route-brief" hidden>
        <strong id="route-summary"></strong>
        <p id="navigation-executor-status" class="help" role="status"></p>
        <details id="trip-policy"><summary id="route-risk">断联策略</summary><p id="disconnect-policy-help" class="help"></p></details>
       </div>
       <div id="route-constraint" class="route-constraint" role="alert" hidden></div>
       <div id="policy-requirements" class="policy-requirements" hidden></div>
       <p id="goal-plan-status" class="patrol-plan-status" hidden></p>
       <p id="navigation-preparation-status" role="status" hidden></p>
       <div class="route-action-bar" id="nav-action-bar" hidden>${navigationActions(single)}</div>
       <div id="nav-feedback" hidden></div>
       <details id="trip-results" hidden><summary>航点与采集详情</summary><div id="patrol-station-results"></div></details>
      </div>
     </section>
     ${routeInspector()}
     ${mapLearningSwitch()}
    </div>
   </div>
  </div>`;
}
function refreshNavActions(){
 const bar=$('#nav-action-bar');if(!bar)return;
 navIntent=navigationIntent();
 const single=navIntent==='goal';
 bar.innerHTML=navigationActions(single);
 const status=$('#goal-plan-status');if(status)status.hidden=!points.length;if(status&&!single)status.textContent='开始前将重新核对地图、定位和航点。';
 if(!single){$('#goal-diagnostic-details')?.setAttribute('hidden','');$('#goal-plan-diagnostics')?.setAttribute('hidden','');}
 paintRouteReadiness();paintTripControls();
}
motion=function(){
 mapTool='waypoint';
 return routeEditorPage();
};
ui['nav-takeover']=async()=>{await job('/api/nav/manual',{},'暂停路线并切换手动');await fetchState();toast('已切换手动，按住方向键移动');};
ui['undo-waypoint']=()=>{points.pop();renderPoints();};
function routeOptions(){
 return {nav_mode:+($('#nav-mode')?.value??1),speed:+($('#nav-speed')?.value??1),gait:$('#nav-gait')?.value||'flat',manner:+($('#nav-manner')?.value??0),
  pause_at_point:$('#route-arrival')?.value==='pause',collectors:taskCollectorOptions(),
  engine:$('#route-navigation-engine')?.value||'native',
  disconnect_policy:$('#disconnect-policy')?.value||'stop',explicit_execution:true};
}
saveRoute=async function(){
 const draft=routeDraft,payload=routePayload();
 const r=await api('/api/route/save',{id:routeId,...payload});
 if(routeDraft===draft&&draft.key===routeDraftKey()){
  routeDrafts.delete(draft.key);routeId=r.route.id;
  draft.id=routeId;draft.key=routeDraftKey();routeDrafts.set(draft.key,draft);
 }
 await fetchState();return r.route;
};
runRoute=async function(id){
 const r=S.routes.find(r=>r.id===id),options=$('#nav-mode')&&r?.id===routeId?routeOptions():r?.options||{nav_mode:1,speed:1,gait:'flat',manner:0,pause_at_point:false};
 await api('/api/nav/start',{id,...options});await fetchState();toast(S.mode==='demo'?'演示路线已开始':'路线已提交，等待导航反馈');
};
const classicRenderPoints=renderPoints;
function stationFields(index, point) {
 const action = point.station_action || {};
 const camera = action.camera || 'none';
 const options = [['none','不统计'],['front','前视相机'],['rear','后视相机'],['ball','外接球机']];
 const devices=action.iot_device_ids||(action.iot_device_id?[action.iot_device_id]:[]);
 const row = document.createElement('div');
 row.className = 'stack waypoint-station';
 row.innerHTML = `<label class="field">到点人数统计<select data-station-point="${index}" data-station-key="camera">
   ${options.map(([value,label])=>`<option value="${value}" ${value===camera?'selected':''}>${label}</option>`).join('')}
 </select></label>
   <label class="field station-pan" ${camera==='ball'?'':'hidden'}>云台动作
     <select data-station-point="${index}" data-station-key="pan">
       <option value="none">当前位置</option><option value="left" ${action.pan==='left'?'selected':''}>短转向左</option>
       <option value="right" ${action.pan==='right'?'selected':''}>短转向右</option>
     </select>
   </label>
   ${iotPicker(devices,`data-station-point="${index}" data-station-key="iot_device_ids"`,'到点读取设备')}`;
 row.addEventListener('change', event=>{
  if (!event.target.dataset.stationKey) return;
  const camera=row.querySelector('[data-station-key="camera"]').value;
  const pan=row.querySelector('[data-station-key="pan"]');
  const devices=iotSelected(row.querySelector('[data-iot-selection]'));
  if(camera!=='ball')pan.value='none';
  row.querySelector('.station-pan').hidden=camera!=='ball';
  if(camera==='none'&&!devices.length)delete point.station_action;
  else point.station_action={camera,pan:pan.value,iot_device_ids:devices};
 });
 return row;
}

function waypointSummary(point){
 const type={1:'任务',0:'过渡',3:'充电'}[point.type]||'任务';
 const action=point.station_action||{};
 const summary=[type,point.yaw==null?'自动朝向':Number.isFinite(point.yaw)?yawDegrees(point.yaw)+'°':'朝向待填写'];
 if(action.camera&&action.camera!=='none')summary.push(({front:'前视计数',rear:'后视计数',ball:'球机作业'})[action.camera]);
 if(action.iot_device_ids?.length)summary.push(`读取 ${action.iot_device_ids.length} 台设备`);
 if(point.type===0&&point.station_action)summary.push('停稳采集后继续');
 return summary.join(' · ');
}
function paintWaypointSummaries(){
 for(const row of $$('#waypoints .route-stop')){
  const point=points[+row.dataset.stopIndex];
  if(point)row.querySelector('.route-stop-label small').textContent=waypointSummary(point);
 }
}
function paintWaypointEditor(){
 const host=$('#waypoints');if(!host)return;
 const expanded=new Set([...host.querySelectorAll('.route-stop[data-expanded="true"]')].map(row=>+row.dataset.stopIndex));
 const rows=points.map((point,index)=>{
  const row=document.createElement('li');row.className='route-stop';row.dataset.stopIndex=index;row.draggable=true;
  const isOpen=expanded.has(index);
  row.dataset.expanded=String(isOpen);
  const manual=point.yaw!=null;
  row.innerHTML=`<div class="route-stop-main">
    <span class="route-stop-order" aria-hidden="true">${index+1}</span>
    <div class="route-stop-label"><strong>航点 ${index+1}</strong><small>${esc(waypointSummary(point))}</small></div>
    <div class="route-stop-actions">
      <button type="button" class="icon-button" data-move-point="${index}" data-direction="-1" ${index===0?'disabled':''} aria-label="上移航点 ${index+1}">↑</button>
      <button type="button" class="icon-button" data-move-point="${index}" data-direction="1" ${index===points.length-1?'disabled':''} aria-label="下移航点 ${index+1}">↓</button>
      <button type="button" class="btn small ghost" data-toggle-stop="${index}" aria-expanded="${isOpen}">${isOpen?'收起':'到点任务'}</button>
      <button type="button" class="btn small" data-remove-point="${index}" aria-label="删除航点 ${index+1}">删除</button>
    </div>
   </div>
   <div class="route-stop-detail" ${isOpen?'':'hidden'}>
    <label class="field">航点类型<select data-point="${index}" data-key="type">
     ${[[1,'任务'],[0,'过渡'],[3,'充电']].map(([value,label])=>`<option value="${value}" ${value===point.type?'selected':''}>${label}</option>`).join('')}
    </select></label>
    ${index===points.length-1?'<p class="help">终点朝向可在下方高级设置中调整。</p>':`
     <label class="field">航点朝向<select data-heading-mode="${index}">
      <option value="auto">自动朝向</option><option value="manual" ${manual?'selected':''}>指定朝向</option>
     </select></label>
     <label class="field" ${manual?'':'hidden'}>朝向 / 度<input data-heading="${index}" type="number" min="-180" max="180" step="any" value="${manual?yawDegrees(point.yaw):'0'}"></label>`}
   </div>`;
  row.querySelector('.route-stop-detail').append(stationFields(index,point));
  return row;
 });
 host.replaceChildren(...rows);
 $('#patrol-waypoints').hidden=!points.length;
}
// 航点排序：上移/下移，并保持当前展开的航点不丢失。
function movePoint(index,direction){
 const target=index+direction;
 if(target<0||target>=points.length)return;
 const [moved]=points.splice(index,1);
 points.splice(target,0,moved);
 const host=$('#waypoints');
 const expanded=new Set([...host.querySelectorAll('.route-stop[data-expanded="true"]')].map(row=>+row.dataset.stopIndex));
 const next=new Set();
 for(const value of expanded)next.add(value===index?target:value===target?index:value);
 paintWaypointEditor();paintTerminalYaw();captureRouteDraft();invalidateGoalPlan();
 for(const row of host.querySelectorAll('.route-stop')){
  const open=next.has(+row.dataset.stopIndex),toggle=row.querySelector('[data-toggle-stop]');
  row.dataset.expanded=String(open);row.querySelector('.route-stop-detail').hidden=!open;
  toggle.textContent=open?'收起':'到点任务';toggle.setAttribute('aria-expanded',String(open));
 }
 drawMap();
}
renderPoints=function(){
 if(routeDraft&&routeDraft.key===routeDraftKey())routeDraft.points=points;
 if(page!=='motion')return classicRenderPoints();
 paintTerminalYaw();
 refreshNavActions();text('point-count',points.length?points.length+' 个航点':'');
 paintWaypointEditor();drawMap();
};
for(const event of ['input','change']){
 document.addEventListener(event,updateYaw);
 document.addEventListener(event,e=>{
  if(page!=='motion'||!e.target.matches('#route-name,#route-advanced select,[data-point],[data-station-key],#task-collection-settings input,#task-collection-settings select'))return;
  captureRouteDraft();
  if(event==='change'){
   invalidateGoalPlan();paintWaypointSummaries();refreshNavActions();paintGoalPlan();drawMap();
  }
 });
}
// 航点行交互：展开到点任务、上下移动排序、拖拽排序。
document.addEventListener('click',event=>{
 if(page!=='motion')return;
 const toggle=event.target.closest('[data-toggle-stop]');
 if(toggle){
  const row=toggle.closest('.route-stop');if(!row)return;
  const open=row.dataset.expanded!=='true';
  row.dataset.expanded=String(open);
  row.querySelector('.route-stop-detail').hidden=!open;
  toggle.textContent=open?'收起':'到点任务';
  toggle.setAttribute('aria-expanded',String(open));
  return;
 }
 const move=event.target.closest('[data-move-point]');
 if(move){movePoint(+move.dataset.movePoint,+move.dataset.direction);refreshNavActions();paintGoalPlan();}
});
document.addEventListener('dragstart',event=>{
 const row=event.target.closest?.('.route-stop');if(!row||page!=='motion')return;
 event.dataTransfer.effectAllowed='move';
 event.dataTransfer.setData('text/plain',row.dataset.stopIndex);
 row.classList.add('dragging');
});
document.addEventListener('dragend',event=>{event.target.closest?.('.route-stop')?.classList.remove('dragging');});
document.addEventListener('dragover',event=>{if(page==='motion'&&event.target.closest?.('.route-stop'))event.preventDefault();});
document.addEventListener('drop',event=>{
 if(page!=='motion')return;
 const target=event.target.closest?.('.route-stop');if(!target)return;
 event.preventDefault();
 const from=+event.dataTransfer.getData('text/plain'),to=+target.dataset.stopIndex;
 if(!Number.isInteger(from)||from===to||!points[from])return;
 const [moved]=points.splice(from,1);points.splice(to,0,moved);
 renderPoints();refreshNavActions();paintGoalPlan();
});

const dayRender=render,dayUpdate=update;
const detailedTaskSummary=taskSummary;
function collectionHistoryPanel(){
 return `<details id="collection-history" class="card card-pad section-gap">
  <summary>历史采集</summary>
  <p class="help" id="collection-history-status" role="status"></p>
  <div id="collection-history-rows"></div>
  <div class="button-row section-gap">
   ${btn('上一页','collection-history-prev','small','',true)}
   ${btn('下一页','collection-history-next','small','',true)}
   ${btn('刷新','collection-history-refresh','small','refresh')}
  </div></details>`;
}
function collectionHistoryRow(row){
 const time=Number.isFinite(row.started)?new Date(row.started*1000).toLocaleString('zh-CN',{hour12:false}):'时间未知';
 const source=row.local?'电脑采集':'机载采集';
 const status={running:'执行中',paused:'已暂停',cancelled:'已取消',failed:'未完成',completed:'已完成',interrupted:'已中断',partial:'部分完成',recovered:'已恢复'}[row.status]||'状态待核对';
 const counts=[Number.isInteger(row.samples)?row.samples+' 条记录':'',row.failures?'失败 '+Number(row.failures)+' 次':'',row.reason].filter(Boolean).join(' · ');
 return `<div class="route-row"><div><strong>${esc(row.name||'未命名路线')} · ${status}</strong>
   <small>${time} · ${source} · ${row.available?'记录可用':'记录暂不可用'}</small>
   ${counts?`<small>${esc(counts)}</small>`:''}
   <small>执行编号 ${esc(row.run_id)}</small></div>
   <button type="button" class="btn small" data-collection-download="${esc(row.run_id)}" ${row.available?'':'disabled'}>下载采集记录</button></div>`;
}
async function loadCollectionHistory(offset=0){
 const panel=$('#collection-history');if(!panel?.open)return;
 const scope=connectionKey(S),limit=50;
 const id=panel.requestId=(panel.requestId||0)+1;
 const current=()=>panel.isConnected&&panel.open&&id===panel.requestId&&scope===connectionKey(S);
 const prev=$('[data-ui="collection-history-prev"]'),next=$('[data-ui="collection-history-next"]');
 prev.disabled=true;next.disabled=true;
 text('collection-history-status','正在读取采集记录…');
 try{
  const result=await api('/api/tasks/collections?limit='+limit+'&offset='+offset,undefined,true);
  if(!current())return;
  if(!Array.isArray(result.rows)||result.next_offset!==null&&(!Number.isSafeInteger(result.next_offset)||result.next_offset<=offset))throw Error('采集记录分页无效');
  panel.offset=offset;
  prev.dataset.offset=String(Math.max(0,offset-limit));prev.disabled=offset===0;
  next.dataset.offset=String(result.next_offset);next.disabled=result.next_offset===null;
  html('collection-history-rows',result.rows.map(collectionHistoryRow).join(''));
  text('collection-history-status',result.rows.length?`第 ${offset+1}–${offset+result.rows.length} 条记录`:offset?'本页暂无采集记录':'暂无采集记录');
 }catch(error){
  if(!current())return;
  html('collection-history-rows','');
  text('collection-history-status','无法读取历史采集，请刷新重试。'+error.message);
 }
}
ui['collection-history-prev']=()=>loadCollectionHistory(+$('[data-ui="collection-history-prev"]').dataset.offset);
ui['collection-history-next']=()=>loadCollectionHistory(+$('[data-ui="collection-history-next"]').dataset.offset);
ui['collection-history-refresh']=()=>loadCollectionHistory($('#collection-history')?.offset||0);
function collectionDownloadButton(task) {
 const id=task?.collection_run?.id;
 return id&&task.collection?.some(row=>row.samples||row.failures)
  ? `<button type="button" class="btn small" data-collection-download="${esc(id)}">下载采集记录</button>` : '';
}
function collectionResults(task) {
 const rows=task?.collection||[];
 if(!rows.length)return '';
 const types=S.task_collectors||[];
 const content=rows.map(row=>{
  const label=types.find(type=>type.kind===row.spec?.kind)?.title||'采集项';
  const values=row.latest?.values;
  const devices=row.latest?.devices||[];
  const summary=row.spec?.kind==='people_count'&&values
   ? `最近一帧 ${esc(values.people)} 人 · 峰值 ${esc(row.peak_people)} 人`
   : devices.length?`本轮 ${devices.length} 台设备`:Object.entries(values||{}).slice(0,4).map(([key,value])=>esc(key)+' '+esc(value)).join(' · ');
  const state={waiting:'等待行进',collecting:'采集中',ended:'已结束',error:'采集异常'}[row.state]||'等待采集';
  return `<div class="route-row"><div><strong>${esc(label)} · ${state}</strong>
   <small>${summary||'等待首条读数'} · ${esc(row.samples)} 条记录</small>
   ${iotReadings(devices)}${row.error?`<small>${esc(row.error)}</small>`:''}</div></div>`;
 }).join('');
 return card('沿途采集',`<div class="card-pad">${content}${collectionDownloadButton(task)}</div>`,'vision');
}

function waypointReports(task){
 const reports=task?.waypoint_reports?.length?task.waypoint_reports:task?.plan?.waypoint_reports;
 if(!reports?.length)return '';
 const distance=value=>Number.isFinite(value)?fmt(value,2)+' m':'—';
 const angle=value=>Number.isFinite(value)?fmt(value*180/Math.PI,1)+'°':'—';
 const pose=p=>p?`(${fmt(p.x,2)}, ${fmt(p.y,2)}) m · ${angle(p.yaw)}`:'待反馈';
 const rows=reports.map(r=>{
  const status={planned:'已规划',reached:'已到达',out_of_tolerance:'超出允许偏差',unreachable:'无法到达'}[r.status]||'待核对';
  return `<div class="waypoint-report"><strong>航点 ${esc(r.index+1)} · ${status}</strong>
   <small>原目标 ${pose(r.requested)}</small>
   <small>计划 ${pose(r.planned)} · 偏移 ${distance(r.offset_m)} / ${angle(r.yaw_offset_rad)}</small>
   <small>实测 ${pose(r.actual)} · 偏移 ${distance(r.actual_offset_m)} / ${angle(r.actual_yaw_offset_rad)}</small>
   <small>允许偏差 ${distance(r.tolerance_m)} / ${angle(r.yaw_tolerance_rad)}</small>
   ${r.reason?`<small>${esc(r.reason)}</small>`:''}</div>`;
 }).join('');
 return card('航点位置与偏移',`<div class="card-pad">${rows}</div>`,'navigation');
}
function patrolResults(nav) {
 const rows = nav?.station_results || [];
 const details=waypointReports(nav)+collectionResults(nav);
 if (!rows.length) return details;
 const content = rows.map(row=>{
  const camera = {front:'前视',rear:'后视',ball:'外接球机'}[row.camera] || '相机';
  const readings = Object.entries(row.measurements || {}).map(([name,value])=>esc(name)+' '+esc(value)).join(' · ');
  const counted=Number.isFinite(row.people)&&!row.error;
  const result=row.error?'人数统计未完成':counted?esc(row.people)+' 人':'设备读数';
  return `<div class="route-row"><div><strong>航点 ${esc(row.index+1)}${Number.isInteger(row.attempt)?' · 第 '+row.attempt+' 次':''} · ${result}</strong>
    ${counted?`<small>${camera} · 最高同帧人数${readings?' · '+readings:''}</small>`:''}
    ${iotReadings(row.devices||[])}
    ${row.error||row.iot_error?`<small>${esc(row.error||row.iot_error)}</small>`:''}</div></div>`;
 }).join('');
 return card('到点作业',`<div class="card-pad">${content}</div>`,'vision')+details;
}

taskSummary=function(){
 const nav=S?.nav,display=typeof navigationPresentation==='function'?navigationPresentation(nav):null;
 if(!display)return detailedTaskSummary()+patrolResults(nav);
 const progress=nav.route?.points?`<small>完成航点 ${Number(nav.completed)||0} / ${nav.route.points.length}</small>`:'';
 return `<div class="task-summary"><strong>${esc(display.title)}</strong><p>${esc(display.detail)}</p>${progress}${nav.executor==='gos'?'':btn('查看执行诊断','native-nav-diagnostics','small','code')}</div>`+patrolResults(nav);
};
render=function(){
 if(page==='motion'||page==='maps')mountRouteDraft();
 delete document.body.dataset.page;document.body.dataset.currentPage=page;dayRender();
 if(page==='tasks'){
  const panel=$('#collection-history');
  panel.addEventListener('toggle',()=>{if(panel.open)loadCollectionHistory();});
 }
 if(page==='motion'){
  paintPatrolDeck();paintCollectionScene();
  if(initialRouteSection){
   document.getElementById(initialRouteSection)?.scrollIntoView({block:'start'});
   initialRouteSection=null;
  }
  const options=routeDraft.options;
  for(const [id,key,fallback] of [['nav-mode','nav_mode',1],['nav-speed','speed',1],['nav-gait','gait','flat'],['nav-manner','manner',0]])if($('#'+id))$('#'+id).value=String(options[key]??fallback);
  if($('#route-arrival'))$('#route-arrival').value=options.pause_at_point?'pause':'continue';
  if($('#route-navigation-engine'))$('#route-navigation-engine').value=options.engine==='gos'?'gos':'native';
  if($('#disconnect-policy'))$('#disconnect-policy').value=options.disconnect_policy||'stop';
  const advanced=$('#route-advanced');
  advanced.open=routeDraft.advanced;
  advanced.ontoggle=()=>{if(advanced.isConnected)routeDraft.advanced=advanced.open;};
  paintTerminalYaw();
  refreshNavActions();paintGoalPlan();
 }
 if(page==='maps'){scanSequence=null;drawScan();}
};
update=function(){
 dayUpdate();paintQuickConnections();if(page==='maps')drawScan();
 const stopNotice=typeof previousStopPresentation==='function'?previousStopPresentation(S?.previous_connection_stop):null;
 let stopBanner=$('#previous-stop-warning');
 if(stopNotice){if(!stopBanner){stopBanner=document.createElement('div');stopBanner.id='previous-stop-warning';stopBanner.className='alert danger section-gap';stopBanner.setAttribute('role','status');$('#main .page-heading')?.after(stopBanner);}stopBanner.textContent=stopNotice.title+'：'+stopNotice.detail;}
 else stopBanner?.remove();
 if(page==='motion'){
  const results=patrolResults(S.nav);
  html('patrol-station-results',results);
  $('#trip-results').hidden=!results;
 }
 const pause=$('[data-ui="pause-nav"]'),cancel=$('[data-ui="cancel-nav"]');
 if(pause)pause.disabled=S?.nav.status!=='running';
 if(cancel)cancel.disabled=!['running','paused','cancelling','stopping'].includes(S.nav?.status);
};
document.addEventListener('change',event=>{
 if(event.target.closest('#task-collection-settings'))paintCollectionScene();
});
document.addEventListener('click',async event=>{
 const results=event.target.closest('[data-patrol-results]');
 if(results){
  const task=(S.task_history||[]).find(item=>String(item.started)===results.dataset.patrolResults);
  if(task)modal('巡检结果',patrolResults(task));
  return;
 }
 const button=event.target.closest('[data-collection-download]');
 if(!button||button.disabled)return;
 button.disabled=true;
 const run_id=button.dataset.collectionDownload,rows=[],scope=connectionKey(S);
 try{
  let offset=0;
  while(offset!==null){
   const page=await api('/api/tasks/collection?run_id='+encodeURIComponent(run_id)+'&offset='+offset,undefined,true);
   if(scope!==connectionKey(S))throw Error('设备连接已变化，请重新选择采集记录');
   rows.push(...page.rows);
   if(page.next_offset!==null&&(!Number.isInteger(page.next_offset)||page.next_offset<=offset))throw Error('采集记录页码无效');
   offset=page.next_offset;
  }
  if(!rows.length)toast('该任务暂无采样数据，已导出空记录');
  const url=URL.createObjectURL(new Blob([JSON.stringify({run_id,rows},null,2)],{type:'application/json'}));
  const link=document.createElement('a');
  link.href=url;link.download='巡检采集-'+run_id.slice(0,8)+'.json';link.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
 }catch(error){toast(error.message,true);}
 finally{button.disabled=false;}
});
document.addEventListener('click',async event=>{
 const setup=event.target.closest('[data-quick-setup]');if(setup){$('#connection-advanced').open=true;setupWizard(setup.dataset.quickSetup).catch(error=>toast(error.message,true));}
 const view=event.target.closest('[data-scan-view]');if(view){
  const previous=mappingView;mappingView=view.dataset.scanView;
  $('#mapping-views').className='mapping-views show-'+mappingView;
  $$('[data-scan-view]').forEach(button=>{button.classList.toggle('active',button===view);button.setAttribute('aria-pressed',String(button===view));});
  if(mappingView==='grid'){delete $('#map-grid-image').dataset.previewKey;paintMappingGrid();}
  else if(previous==='grid'&&selectedRemote&&mappingView!=='scan')await previewCloud('map',selectedRemote);
  scanSequence=null;drawScan();
 }
});
document.addEventListener('change',event=>{if(event.target.id==='remote-grid-id')paintMappingGrid();});

// One entry from driving, navigation and the map library.
let workflowStartMapIntent=null,workflowExtensionIntent=null;
function workflowMapDialogCurrent(token){return token&&token.scope===navigationMapScope()&&token.page===page&&(token.dialog===null||typeof mapDialogGeneration==='undefined'||token.dialog===mapDialogGeneration);}
function workflowMapDialogToken(){return {scope:navigationMapScope(),page,dialog:typeof mapDialogGeneration==='number'?mapDialogGeneration:null};}
function freshMapName(){return 'm20-map-'+new Date().toLocaleString('sv-SE',{hour12:false}).replace(/[^0-9]/g,'');}
ui['start-map-here']=async()=>{
 if(S.mapping){navigate('maps');return;}
 const scope=navigationMapScope();if(workflowStartMapIntent?.scope===scope)return;
 const token={scope,page};workflowStartMapIntent=token;
 const current=()=>workflowStartMapIntent===token&&scope===navigationMapScope();
 try{
  const result=await job('/api/maps/start-here',{name:freshMapName()},'停稳并开始建图',current);
  if(!result||!current()||page!==token.page)return;
  navigate('maps');await loadBuildStatus();
  if(current()&&page==='maps'&&S.mode==='live'){if($('#live-cloud-topic'))$('#live-cloud-topic').value='/SLAM_ALIGNED_POINTS';ui['cloud-live']().catch(()=>{});}
 }finally{if(workflowStartMapIntent===token)workflowStartMapIntent=null;}
};
ui['extend-map']=async()=>{
 const scope=navigationMapScope(),sourcePage=page,selectedBefore=selectedRemote;await loadMapLibrary();if(scope!==navigationMapScope()||page!==sourcePage||selectedBefore&&selectedRemote!==selectedBefore)return;
 const base=page==='motion'?selectedMap()?.robot_map_name:selectedRemote||mapLibrary.active;
 let ready=S.mode==='demo',message='';
 if(!ready){try{const capability=await api('/api/maps/project?name='+encodeURIComponent(base||mapLibrary.active),undefined,true);ready=capability.extension_ready===true&&capability.pipeline_version>=2;message=capability.capability_message||'当前 NOS 服务尚不支持原图续建，请更新服务。';}catch(e){message='机器人续建组件暂未就绪：'+e.message;}}
 if(scope!==navigationMapScope()||page!==sourcePage)return;
 if(!ready){modal('原图续建暂不可用',`<p>${esc(message)}</p><p>请在高级连接设置中更新 NOS 服务后重试。</p>`,[{label:'打开连接中心',ui:'goto-connections'}]);return;}
 modal('在原图上续建与优化',select('要续建的地图','extension-base',mapLibrary.maps.map(m=>[m.name,m.name]))+'<div class="extension-note"><strong>保留旧区域，只补扫新增或需要改善的区域</strong><p>选择要更新的地图，从已知区域开始补扫。完成后点击“停止并保存”，生成包含旧区域的新版本。</p></div><p class="help">暂停行走不会结束采集。扫描无法对齐时会保留采集数据，原地图保持不变。</p>',[{label:'开始续建',ui:'extension-start'}]);
 if(base)$('#extension-base').value=base;workflowExtensionIntent=workflowMapDialogToken();
};
ui['extension-start']=async()=>{
 const token=workflowExtensionIntent;if(!workflowMapDialogCurrent(token))throw Error('连接或确认窗口已变化，请重新选择续建地图');workflowExtensionIntent=null;
 const base=$('#extension-base').value;const grid=page==='motion'?(selectedMap()?.grid_id||0):+($('#remote-grid-id')?.value||0);$('#modal').close();
 const result=await job('/api/maps/extend-here',{base,grid_id:grid},'停稳并开始原图续建',()=>token.scope===navigationMapScope());if(!result||token.scope!==navigationMapScope())return;navigate('maps');await loadBuildStatus();if(token.scope===navigationMapScope()&&S.mode==='live'){if($('#live-cloud-topic'))$('#live-cloud-topic').value='/SLAM_ALIGNED_POINTS';ui['cloud-live']().catch(()=>{});}
};
const workflowMotionUpdate=update;
update=function(){workflowMotionUpdate();const names={4097:'标准基础',4098:'兼容高台',4099:'标准楼梯',12290:'敏捷平地',12291:'敏捷楼梯'};
 text('drive-mode-state',(['手动','导航','避障'][S?.basic.ControlUsageMode]||'等待反馈')+' · '+(names[S?.basic.Gait]||'步态待反馈'));
 for(const [key,value] of Object.entries({basic:4097,platform:4098,standard_stair:4099,flat:12290,stair:12291}))$('[data-action="gait_'+key+'"]')?.classList.toggle('active',S?.basic.Gait===value);
 paintDeviceReadiness();
 if(page==='motion')driveVision.paint();
};

ui['map-project']=async()=>{
 const name=selectedRemote||mapLibrary.active;if(!name)throw Error('请先选择地图');
 const data=await api('/api/maps/project?name='+encodeURIComponent(name)),project=data.project;
 const rows=(project.sessions||[]).map((r,i)=>`<div class="card card-pad section-gap"><strong>第 ${i+1} 轮补扫 · ${esc(r.map)}</strong><p>${esc(r.keyframes)} 帧 · 本轮回环 ${esc(r.loop_constraints)} 个 · 新覆盖 ${esc(r.new_known_cells)} 个栅格</p><p class="help">配准重叠 ${fmt((r.quality?.overlap||0)*100,1)}% · 匹配残差 ${fmt(r.quality?.rmse_m,3)} m</p></div>`).join('');
 modal('补扫与地图版本',`<p>当前版本：${esc(project.revision)} · 初始地图：${esc(project.root_map)}</p>${rows||'<p class="help">尚无补扫版本。</p>'}<p class="help">旧版本保留在地图库中，可随时切换使用。匹配残差用于核对新旧扫描对齐情况，不是地图绝对精度。</p>`);
};

ui['native-nav-diagnostics']=async()=>{
 if(S.nav?.engine==='platform'){
  const n=S.nav,c=n.controller||{};
  modal('平台寻路执行诊断',`<p>${esc(n.message||'等待轨迹')}</p><p>距目标 ${esc(n.distance_remaining??'—')} 米 · 重规划 ${n.replans||0} 次<br>可用轨迹 ${c.valid_candidates??'—'} / ${c.candidate_count??'—'} · 计算 ${c.compute_ms??'—'} ms</p><p class="help">归一化指令不是实际速度，预测增益不是实机标定。${S.mode==='demo'?'当前为本地演示。':''}</p><details open><summary>完整诊断字段</summary><pre>${esc(JSON.stringify({controller:c,progress:n.progress_detail,plan:n.plan?.diagnostics},null,2))}</pre></details>`);return;
 }
 const r=await api('/api/nos/navigation-diagnostics',undefined,true);const n=r.current;modal('导航执行诊断',`<p>${esc(r.message||'等待诊断')}</p>${n?`<p>原厂模式：${esc(n.mode||'—')}<br>全局路径：${n.path_points} 点<br>日志输出：前进 ${fmt(n.command.forward,3)} / 侧移 ${fmt(n.command.side,3)} / 转向 ${fmt(n.command.yaw,3)}<br>原厂报告的停障距离：${fmt(n.reported_stop_distance_m,2)} m</p><p class="help">${esc(r.boundary||'')} ${r.fresh===false?'日志当前未更新，不能当成实时状态。':''}</p>`:''}<details open><summary>完整诊断字段</summary><pre>${esc(JSON.stringify(r,null,2))}</pre></details>`);
};
