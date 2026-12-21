'use strict';

let navSyncBusy=false,navSyncOwner=null;
const originalMotionPage=motion;
function driveConsolePanels(){
 const layout=document.createElement('div');layout.innerHTML=originalMotionPage();
 const cards=[...layout.querySelectorAll('.card')];
 const take=title=>cards.find(c=>c.querySelector('h2')?.textContent.includes(title))?.outerHTML||'';
 const network=`<span id="drive-network-signal" class="drive-network-signal" data-level="0" title="机器狗接入 Wi‑Fi 时在机身网卡测得的信号强度"><span class="drive-network-bars" aria-hidden="true"><i></i><i></i><i></i><i></i></span><span class="drive-network-reading">${S.mode==='demo'?'演示 · 无实测信号':'读取机器狗 Wi‑Fi…'}</span></span>`;
 return {
  signal:network,
  lighting:take('照明与方向'),
  power:take('电源与充电')
 };
}

let driveNetworkPoll=null;
const driveNetworkScope=()=>JSON.stringify([S?.server_instance,S?.connection_generation,S?.mode,S?.ip]);
function stopDriveNetworkPoll(){
 driveNetworkPoll?.controller?.abort();
 driveNetworkPoll=null;
}
function paintDriveNetworkSignal(badge,status,dbm){
 const valid=status==='wifi'&&Number.isInteger(dbm)&&dbm>=-127&&dbm<0;
 badge.dataset.level=String(!valid?0:dbm>=-55?4:dbm>=-67?3:dbm>=-75?2:1);
 badge.querySelector('.drive-network-reading').textContent=valid?`机器狗 Wi‑Fi −${-dbm} dBm`:
  ({offline:'机器狗离线',disconnected:'机器狗未连接 Wi‑Fi',platform_offline:'平台连接中断',loading:'读取机器狗 Wi‑Fi…'}[status]||'机器狗 Wi‑Fi 信号不可用');
}
async function refreshDriveNetworkSignal(){
 const badge=page==='motion'&&$('#drive-network-signal');
 if(!badge||S?.mode!=='live'||document.hidden){stopDriveNetworkPoll();return;}
 if(stateUnavailable||!S.online){
  stopDriveNetworkPoll();
  paintDriveNetworkSignal(badge,stateUnavailable?'platform_offline':'offline');
  return;
 }
 const scope=driveNetworkScope();
 if(driveNetworkPoll?.badge!==badge||driveNetworkPoll.scope!==scope){
  stopDriveNetworkPoll();
  paintDriveNetworkSignal(badge,'loading');
  driveNetworkPoll={badge,scope,next:0,controller:null};
 }
 const poll=driveNetworkPoll,now=performance.now();
 if(poll.controller||now<poll.next)return;
 poll.next=now+5000;
 const controller=poll.controller=new AbortController(),timer=setTimeout(()=>controller.abort(),3500);
 let reading;
 try{reading=await api('/api/network/signal',undefined,true,{signal:controller.signal});}catch{}
 finally{clearTimeout(timer);poll.controller=null;}
 if(poll!==driveNetworkPoll||!badge.isConnected||driveNetworkScope()!==scope||!S.online||stateUnavailable)return;
 if(reading?.source!=='robot_aos')reading=null;
 paintDriveNetworkSignal(badge,reading?.status,reading?.rssi_dbm);
}
document.addEventListener('visibilitychange',refreshDriveNetworkSignal);

const cameraSessions=new Map();
function cameraUnavailableReason(cam){
 if(S?.mode==='live'&&(S.online===false||typeof stateFresh==='function'&&!stateFresh()))return '等待机器人连接';
 if(S?.basic?.Sleep===1)return '机器人已休眠，相机未开启；请唤醒后再查看画面';
 if(S?.device?.DevEnable?.Video?.[cam==='front'?'Front':'Back']===0)return (cam==='front'?'前视':'后视')+'相机回报关闭；请先恢复相机开启状态';
 return '';
}
// The image itself starts hidden. Test its container so an unopened frame can load,
// while CSS-hidden views, collapsed panels and background tabs do not pull frames.
function previewVisible(image){return !document.hidden&&!!image?.isConnected&&!!image.parentElement?.getClientRects().length;}
function syncCameraVisibility(){
 for(const [cam,state] of cameraSessions){
  const visible=previewVisible($('#camera-'+cam))&&!cameraUnavailableReason(cam);
  if(!visible&&!state.suspended){state.revision++;state.controller?.abort();}
  state.suspended=!visible;
 }
}
document.addEventListener('visibilitychange',syncCameraVisibility);
document.addEventListener('click',event=>{if(event.target.closest('[data-vision-tab]'))syncCameraVisibility();});
function cameraClose(cam){
 const state=cameraSessions.get(cam);if(state){state.closed=true;clearInterval(state.timer);state.controller?.abort();if(state.url)URL.revokeObjectURL(state.url);cameraSessions.delete(cam);}
 const image=$('#camera-'+cam);if(image){image.removeAttribute('src');for(const key of ['requested','overlay','received','roundTrip','sourceAge','fps'])delete image.dataset[key];image.hidden=true;image.classList.remove('camera-stale');}
 $('#placeholder-'+cam)?.removeAttribute('hidden');$('#camera-notice-'+cam)?.remove();
}
function activeDriveCameras(){
 const view=$('#patrol-viewport')?.dataset.view;
 return view==='both'?['front','rear']:['front','rear'].includes(view)?[view]:[];
}
cameraOpen=function(cam){
 if(S.mode==='demo')return;
 const image=$('#camera-'+cam);if(!image)return;
 cameraClose(cam);image.dataset.requested='true';
 const hasOverlay=()=>$('#ppe-overlay')?.checked&&(S.ppe.cameras?.[cam]?.enabled??(S.ppe.enabled&&S.ppe.camera===cam));
 const overlay=hasOverlay();
 if(overlay)image.dataset.overlay='true';
 const notice=document.createElement('div');notice.id='camera-notice-'+cam;notice.className='camera-notice';notice.hidden=true;notice.setAttribute('role','status');image.parentElement.append(notice);
 const state={closed:false,sequence:-1,failures:0,url:null,times:[],error:'',revision:0,suspended:!previewVisible(image)};cameraSessions.set(cam,state);
 state.timer=setInterval(()=>{if(!document.hidden)paintCameraStatus();},1000);
 const poll=async()=>{
  while(!state.closed&&image.isConnected){
   if(Boolean(overlay)!==Boolean(hasOverlay())){cameraOpen(cam);return;}
   if(!previewVisible(image)||cameraUnavailableReason(cam)){await new Promise(r=>setTimeout(r,250));continue;}
   state.suspended=false;
   const revision=state.revision;
   state.controller=new AbortController();const timer=setTimeout(()=>state.controller.abort(),state.sequence<0?5500:2500),started=performance.now();let pendingURL=null;
   try{
    const response=await fetch((overlay?'/api/ppe/frame?camera=':'/api/camera/frame?camera=')+cam+'&after='+state.sequence,{cache:'no-store',signal:state.controller.signal});
    if(!response.ok){const err=await response.json();throw Error(err.err||'视频暂时不可用');}
    const blob=await response.blob();if(state.closed)break;
    if(revision!==state.revision||!previewVisible(image)||cameraUnavailableReason(cam))continue;
    // Decode offscreen; a pending or broken image must never replace the visible frame.
    pendingURL=URL.createObjectURL(blob);const decoded=new Image();decoded.src=pendingURL;await decoded.decode();
    if(state.closed)break;
    if(revision!==state.revision||!previewVisible(image)||cameraUnavailableReason(cam))continue;
    const now=performance.now(),old=state.url;state.url=pendingURL;pendingURL=null;
    image.src=state.url;image.hidden=false;if(old)URL.revokeObjectURL(old);
    state.sequence=+response.headers.get('X-Frame-Sequence');state.failures=0;state.error='';
    state.times=state.times.filter(t=>now-t<2000);state.times.push(now);
    image.dataset.fps=state.times.length>4&&now-state.times[0]>=500?((state.times.length-1)*1000/(now-state.times[0])).toFixed(1):'—';
    image.dataset.received=String(now);image.dataset.roundTrip=String(Math.round(now-started));
    const age=response.headers.get('X-Frame-Age');
    image.dataset.sourceAge=String(age&&Number.isFinite(+age)&&+age>=0?Number(age)*1000:Infinity);
    paintCameraStatus();
   }catch(e){
    if(pendingURL){URL.revokeObjectURL(pendingURL);pendingURL=null;}
    if(state.closed)break;
    if(revision!==state.revision||!previewVisible(image)||cameraUnavailableReason(cam))continue;
    state.failures++;state.error=e.name==='AbortError'?'连接超时，正在重试':e.message;paintCameraStatus();
    await new Promise(r=>setTimeout(r,Math.min(1200,200*state.failures)));
   }finally{clearTimeout(timer);if(pendingURL)URL.revokeObjectURL(pendingURL);}
   // The server waits for a new frame; no extra sleep or queued frame requests.
  }
 };
 poll();
};
for(const cam of ['front','rear'])ui['camera-close-'+cam]=()=>cameraClose(cam);
ui['drive-camera-retry']=async()=>{
 if(S.mode!=='live')return;
 const scope=typeof connectionKey==='function'?connectionKey(S):null;
 for(const cam of activeDriveCameras()){if(cameraUnavailableReason(cam))continue;await api('/api/camera/reconnect',{camera:cam},true);
  if(page!=='motion'||scope!==null&&scope!==connectionKey(S))return;
  if(activeDriveCameras().includes(cam))cameraOpen(cam);}
};
function paintCameraStatus(){
 if(!['motion','vision'].includes(page)||!S)return;
 syncCameraVisibility();
 const retry=$('[data-ui="drive-camera-retry"]');if(retry){
  const cameras=activeDriveCameras();
  retry.disabled=S.mode==='demo'||!cameras.length||cameras.every(cam=>!!cameraUnavailableReason(cam));
  retry.title=S.mode==='demo'?'演示模式未连接相机':!cameras.length?'选择相机视角后可重连':retry.disabled?'相机未开启':'重新建立所选相机连接';
 }
 let live=0;
 for(const cam of ['front','rear']){
  const image=$('#camera-'+cam),status=S.cameras?.[cam],session=cameraSessions.get(cam);if(!image||!session)continue;
  const received=Number(image.dataset.received||0),overlay=image.dataset.overlay==='true';
  const hasFrame=received>0&&image.naturalWidth>0;
  const age=hasFrame?performance.now()-received+Number(image.dataset.sourceAge||0):Infinity;
  const unavailable=cameraUnavailableReason(cam),fresh=hasFrame&&age>=0&&age<1000&&!unavailable;if(fresh)live++;
  image.classList.toggle('camera-stale',hasFrame&&!fresh);
  const placeholder=$('#placeholder-'+cam);if(placeholder)placeholder.hidden=hasFrame;
  const message=S.mode==='live'&&!S.online?'机器人未连接 · 等待开机或连接网络':unavailable|| (S.cameras?.available===false?'请安装视频依赖后重启平台':session.error||status?.error||'正在连接相机…');
  const label=placeholder?.querySelector('strong');if(label)label.textContent=message;
  const notice=$('#camera-notice-'+cam);if(notice){notice.hidden=!hasFrame||fresh;if(!notice.hidden)notice.textContent='画面已暂停 · 等待恢复 · '+message;}
  const fps=Number(image.dataset.fps),latency=Number(image.dataset.roundTrip);
  const tag=fresh?(overlay?'YOLO · ':'')+(Number.isFinite(fps)?Math.round(fps)+' 帧/秒':'—')+' · 取图 '+(Number.isFinite(latency)?Math.round(latency/10)*10+' ms':'—'):hasFrame?'画面暂停':'等待画面';
  text('cam-'+cam+'-tag',tag);
  text('cam-'+cam+'-note',fresh?status?.width+' × '+status?.height:message);
 }
 text('drive-video-state',S.mode==='demo'?'演示模式 · 未连接真实相机':!S.online?'机器人未连接 · 等待开机':live===2?'前后视角实时画面':live?(activeDriveCameras()[0]==='rear'?'后视':'前视')+'实时画面':'等待相机画面');
}

function cachedMapFor(name,gridId=0){return S?.maps.find(m=>m.robot_map_name===name&&(m.grid_id||0)===gridId&&m.robot_ip===S.ip);}
function mapFlowStatus(){
 const map=page==='motion'?selectedMap():cachedMapFor(selectedRemote,+($('#remote-grid-id')?.value||0));
 const name=page==='motion'?map?.robot_map_name:selectedRemote;
 const demo=S.mode==='demo';const active=demo?(!!map?.demo||!!name):mapLibrary.active===name;
 const synced=!!map?.verified_for_robot&&map.robot_ip===S.ip&&active;
 const localized=active&&localizationReady();
 const step=(n,title,detail,ok)=>`<div class="map-flow-step ${ok?'complete':''}"><span>${ok?'✓':n}</span><div><strong>${title}</strong><small>${esc(detail)}</small></div></div>`;
 return `<div class="map-flow">${step(1,demo?'演示地图':'机器人活动地图',demo?name||map?.name||mapLibrary.active:mapLibrary.active||'正在读取地图',active)}${step(2,'导航地图',demo?'演示地图':synced?'已同步':active?'开始时自动同步':'请显示机器人当前地图',demo||synced)}${step(3,'定位状态',demo?'演示位置':localized?'定位已就绪':active?'开始时自动恢复定位':'等待当前地图',localized)}<div class="map-flow-action">${demo||synced||page==='motion'&&active?'':btn(page==='motion'?'显示当前地图':'用于导航',page==='motion'?'goal-sync-active-map':'map-use-navigation','primary small')}</div></div>`;
}
function navigationMapReady(){
 const map=selectedMap();return S.mode==='demo'||!!(map?.verified_for_robot&&map.robot_ip===S.ip&&map.robot_map_name===mapLibrary.active);
}
function navigationMapCanPrepare(map=selectedMap()){
 return S.mode==='demo'||!!(map?.robot_map_name&&!map.demo&&!map.archived&&
  (mapLibrary.active?map.robot_map_name===mapLibrary.active:map.robot_ip===S.ip));
}
function paintMapFlow(){
 if(!['maps','motion'].includes(page)||!$('#main .page-heading'))return;
 // 驾驶页的三步流程条已由出发前就绪检查取代，不再插入。
 let el=$('#map-navigation-flow');if(!el){if(page==='motion')return;el=document.createElement('div');el.id='map-navigation-flow';$('#main .page-heading')?.after(el);}
 const markup=mapFlowStatus();if(el._flowMarkup!==markup){el.innerHTML=markup;el._flowMarkup=markup;}
 if(page==='motion'){
  const ready=navigationMapCanPrepare(),start=$('[data-ui="start-nav"]');if(start){start.disabled=!ready||S.mapping||S.autonomy?.active||['running','cancelling'].includes(S.nav?.status);start.title=ready?'自动准备并执行巡检路线':'请显示机器人当前地图后设置路线';}
  // Single-goal readiness also depends on the plan and task state. One owner
  // must apply all conditions, including on asynchronous map-library refreshes.
  if(typeof paintGoalPlan==='function')paintGoalPlan();
 }
}
const previousPaintMapLibrary=paintMapLibrary;
paintMapLibrary=function(){
 previousPaintMapLibrary();paintMapFlow();
 for(const button of $$('.map-library-item')){
  const map=mapLibrary.maps.find(m=>m.name===button.dataset.remoteMap);if(!map)continue;
  let badge=button.querySelector('.map-state-label');if(!badge){badge=document.createElement('b');badge.className='map-state-label';button.append(badge);}
  const synced=cachedMapFor(map.name);
  badge.textContent=map.active?(synced?.verified_for_robot?'活动 · 已同步':'活动 · 待同步'):map.requires_alignment_review?'融合候选 · 待核对':'未启用';
 }
};
function navigationMapScope(){return typeof mapScope==='function'?mapScope():JSON.stringify([S?.mode,S?.ip,S?.server_instance,S?.connection_generation]);}
let navigationMapSyncGeneration=0;
async function syncNavigationMap(name,gridId=0){
 const scope=navigationMapScope(),generation=++navigationMapSyncGeneration,previousId=mapId;
 const current=()=>scope===navigationMapScope()&&generation===navigationMapSyncGeneration&&(mapId===previousId||mapId===null);
 const result=await api('/api/maps/library/sync',{name,grid_id:gridId},true);if(!current())return null;
 await fetchState();if(!current())return null;await loadMapLibrary();if(!current())return null;
 mapId=result.map.id;return result;
}
ui['map-use-navigation']=async()=>{
 const name=page==='motion'?selectedMap()?.robot_map_name:selectedRemote;
 if(!name)throw Error('请先选择机器人地图');
 if(mapLibrary.active!==name){selectedRemote=name;return ui['apply-selected-map']();}
 const previousId=mapId,scope=navigationMapScope();const synced=await syncNavigationMap(name,page==='maps'?+$('#remote-grid-id').value:selectedMap()?.grid_id||0);if(!synced||scope!==navigationMapScope())return;
 if(previousId!==mapId){points=[];routeId=null;}navigate('motion');toast('活动地图已同步，请核对机器人位置后设置航点');
};
ui['apply-selected-map']=()=>{
 if(!selectedRemote)throw Error('请先选择地图');
 const grid=+($('#remote-grid-id')?.value||0),name=selectedRemote;
 const review=mapLibrary.maps.find(m=>m.name===name)?.requires_alignment_review;
 modal('启用地图并同步导航',`${review?'<p>启用前请检查墙线与通道是否对齐。</p>':''}<p>将机器人活动地图切换为 <strong>${esc(name)}</strong>，重启定位并自动同步栅格 ${grid}。完成后请核对机器人在地图中的位置与朝向。</p>`,[{label:'切换并同步',ui:'hub-confirm-apply'}]);
 ui['hub-confirm-apply']=async()=>{
  $('#modal').close();const result=await job('/api/maps/library/apply',{name,grid_id:grid},'切换地图并同步导航');
  if(mapId!==result.map.id){points=[];routeId=null;}mapId=result.map.id;await fetchState();await loadMapLibrary();render();toast('活动地图和导航栅格已同步，可进入导航设置路线');
 };
};
const workspaceRender=render,workspaceUpdate=update;
render=function(){
 if(typeof driveVision!=='undefined')driveVision.resetPreview();
 for(const cam of ['front','rear'])cameraClose(cam);
 workspaceRender();
 if(page==='motion'){
  const scope=navigationMapScope(),selectedBefore=mapId;
  loadMapLibrary().then(async()=>{
  if(page!=='motion'||scope!==navigationMapScope()||selectedBefore!==mapId)return;
  const current=selectedMap();
  if(!points.length&&!routeId&&!mapLibrary.maps.some(m=>m.name===current?.robot_map_name)){
   const active=cachedMapFor(mapLibrary.active);if(active&&active.id!==mapId){points=[];routeId=null;if(typeof invalidateGoalPlan==='function')invalidateGoalPlan();mapId=active.id;render();return;}
  }
  if(navSyncOwner?.scope!==scope){navSyncBusy=false;navSyncOwner=null;}
  if(window.M20NavigationPreparation?.state){paintMapFlow();return;}
  if(page==='motion'&&!navSyncBusy&&current?.robot_map_name===mapLibrary.active&&current?.robot_ip===S.ip&&!current?.verified_for_robot&&S.mode==='live'){
   const token={scope};navSyncOwner=token;navSyncBusy=true;paintMapFlow();
   try{const previous=mapId;await syncNavigationMap(mapLibrary.active,current.grid_id||0);if(scope===navigationMapScope()&&page==='motion'&&previous!==mapId)render();}
   catch(e){if(scope===navigationMapScope())toast('地图暂未同步，开始时将自动重试',true);}
   finally{if(navSyncOwner===token){navSyncBusy=false;navSyncOwner=null;}}
  }paintMapFlow();
 }).catch(()=>{});
 }
 paintMapFlow();
};
update=function(){workspaceUpdate();refreshDriveNetworkSignal();paintCameraStatus();paintMapFlow();};
setInterval(()=>{
 if(document.hidden)return;
 if(page==='motion')refreshDriveNetworkSignal();
 if(['maps','motion'].includes(page))loadMapLibrary().catch(()=>{});
},5000);
