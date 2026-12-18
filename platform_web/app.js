'use strict';
let authPending=true;
const $=s=>document.querySelector(s), $$=s=>[...document.querySelectorAll(s)];
const esc=v=>String(v??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const fmt=(v,n=1)=>v==null||!Number.isFinite(Number(v))?'—':Number(v).toFixed(n);
const paths={home:'M3 10l9-7 9 7v10a1 1 0 0 1-1 1h-5v-7H9v7H4a1 1 0 0 1-1-1z',overview:'M3 3h7v7H3zM14 3h7v7h-7zM3 14h7v7H3zM14 14h7v7h-7z',motion:'M8 5h8l5 12a3 3 0 0 1-5 3l-3-3h-2l-3 3a3 3 0 0 1-5-3L8 5zM7 12h5M9.5 9.5v5M16 11h.1M18 14h.1',joints:'M5 4a2 2 0 1 0 0 .1M5 6l6 5M12 10a2 2 0 1 0 0 .1M13 13l4 5M18 17a2 2 0 1 0 0 .1M3 21h18',navigation:'M12 3l8 17-8-5-8 5 8-17zM12 3v12',maps:'M3 5l6-2 6 2 6-2v16l-6 2-6-2-6 2V5zM9 3v16M15 5v16',tasks:'M8 4h8v4H8zM7 6H4v15h16V6h-3M8 12h8M8 16h6',training:'M4 20V9M9 20V4M14 20v-7M19 20V7M2 21h20',sensors:'M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6M7 5a9 9 0 0 0 0 14M17 5a9 9 0 0 1 0 14M4 2a13 13 0 0 0 0 20M20 2a13 13 0 0 1 0 20',vision:'M3 7h4l2-3h6l2 3h4v13H3V7zM12 10a4 4 0 1 0 0 8 4 4 0 0 0 0-8',diagnostics:'M12 3L2 21h20L12 3zM12 9v5M12 17v.1',settings:'M12 8a4 4 0 1 0 0 8 4 4 0 0 0 0-8M9 3h6l1 4 4 1v7l-4 2-1 4H9l-1-4-4-2V8l4-1 1-4z',battery:'M3 7h16v10H3zM21 10v4M6 10h6',link:'M9 8l3-3a4 4 0 0 1 6 6l-3 3M15 16l-3 3a4 4 0 0 1-6-6l3-3M8 16l8-8',arrow:'M7 17L17 7M7 7h10v10',plus:'M12 5v14M5 12h14',check:'M5 12l4 4L19 6',refresh:'M20 7v5h-5M4 17v-5h5M5 8a7 7 0 0 1 13-2l2 4M19 16a7 7 0 0 1-13 2l-2-4',code:'M8 7l-5 5 5 5M16 7l5 5-5 5M14 4l-4 16',download:'M12 3v12M7 10l5 5 5-5M4 17v4h16v-4',play:'M7 4l14 8-14 8V4z',stop:'M5 5h14v14H5z',spark:'M12 2l3 7 7 3-7 3-3 7-3-7-7-3 7-3z',close:'M6 6l12 12M18 6L6 18',cpu:'M6 6h12v12H6zM9 9h6v6H9zM9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4',temp:'M10 14V5a2 2 0 0 1 4 0v9a4 4 0 1 1-4 0M12 8v10',clock:'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18M12 7v6l4 2',file:'M5 3h9l5 5v13H5V3zM14 3v6h5M9 13h6M9 17h4'};
const icon=(n)=>`<svg class="icon" viewBox="0 0 24 24" aria-hidden="true"><path d="${paths[n]||paths.overview}"/></svg>`;
const pages={overview:['概览','OVERVIEW','设备连接、运行状态与当前任务的统一视图。'],motion:['手动驾驶','DRIVE CONSOLE','手动遥控、地图导航与多点巡检。'],joints:['关节与单腿控制','JOINT & LEG CONTROL','16 个关节实时反馈，独立关节调整与单腿动作。'],navigation:['导航与路线','NAVIGATION & ROUTES','在地图上选择航点，规划并执行巡检路线。'],maps:['建图与地图','MAPPING','建图采集、地图库与点云。'],tasks:['任务中心','MISSION CONTROL','查看路线执行进度、保存的任务与完成记录。'],training:['训练与策略','TRAINING & POLICY','从 Isaac Lab 训练、仿真评估到 ONNX 导出。'],sensors:['设备与传感器','DEVICES & TELEMETRY','电池、计算单元、IMU、雷达与 GNSS 的运行状态。'],vision:['视觉识别','VISION & YOLO','前后相机、目标识别与告警。'],diagnostics:['故障与日志','DIAGNOSTICS & LOGS','从错误码找到异常部件，结合原始回包排查问题。'],settings:['连接中心','CONNECTION CENTER','连接机器人，查看主机状态并管理设备。']};
const modules=[
 {id:'overview',name:'概览',icon:'home',pages:['overview']},
 {id:'ops',name:'作业台',icon:'overview',pages:['motion','maps','autonomy']},{id:'perception',name:'感知',icon:'vision',pages:['vision','sensors']},{id:'missions',name:'任务',icon:'tasks',pages:['tasks']},{id:'diagnostics',name:'诊断',icon:'diagnostics',pages:['diagnostics']},{id:'engineering',name:'开发',icon:'code',pages:['sdk','joints','training']},{id:'system',name:'系统',icon:'settings',pages:['settings']}];
function currentModule(){return modules.find(m=>m.pages.includes(page))||modules[0];}
// Keep existing route bookmarks on the combined driving workspace.
function canonicalPage(id){return id==='navigation'?'motion':id;}
if(location.hash==='#navigation')history.replaceState(history.state,'','#motion');
let S=null,page=pages[location.hash.slice(1)]?location.hash.slice(1):'overview', viewer=null, selectedLeg='FL', session=null, drafts={}, mapId=null, routeId=null, points=[], mapZoom=1, mapTool='waypoint', catalog=[], trainState={jobs:[]}, first=true, stateBusy=false, trainBusy=false, faultSearch='';
let visionTab='ppe';
let stateUnavailable=true,stateDeadline=0,stateExpiryTimer=null,stateReadId=0,stateAppliedId=0;
const STATE_MAX_AGE_MS=2000;
const connectionKey=s=>JSON.stringify([s?.server_instance,s?.connection_generation,s?.mode,s?.ip]);
function stateFresh(){return !stateUnavailable&&performance.now()<stateDeadline;}
function robotReporting(){return stateFresh()&&S?.online===true;}
function localizationReady(){
 if(!robotReporting())return false;
 if(S.mode==='demo')return true;
 const health=S.pose_view?.health;
 return S.pose?.Location===0&&(!health||Number.isFinite(health.pose_age_s)&&health.pose_age_s>=0&&health.pose_age_s<2);
}
// Report the first actionable reason. Navigation can prepare its own control
// mode and localization. Manual axes require the current mode to allow them.
function deviceRequirement(kind='navigation'){
 if(!stateFresh())return {title:'平台状态已失效',detail:'正在重新连接，等待最新设备状态。'};
 if(S?.online!==true)return {title:'机器人未连接',detail:'核对机器人网络和连接设置。',action:'goto-settings',label:'去连接'};
 const b=S.basic||{},sdk=S.sdk||{},nav=S.nav||{};
 if(b.HES!==0)return {title:b.HES===1?'硬急停已触发':'硬急停状态未知',detail:'请在现场核对实体急停和机身状态。'};
 if(b.Sleep)return {title:'机器人已休眠',detail:'唤醒后等待状态更新。',action:'wake',label:'唤醒'};
 if(sdk.armed||session)return {title:'关节控制会话进行中',detail:'先结束关节控制。',action:'goto-joints',label:'查看关节控制'};
 const sdkMode=S.sdk_mode?.state??S.sdk_mode;
 if(kind!=='sdk'&&(sdk.vendor_running||['sdk','awaiting_handset_exit'].includes(sdkMode)))
  return {title:'SDK 正在使用控制权',detail:'完成 SDK 退出流程后再使用日常控制。',action:'goto-sdk',label:'查看 SDK'};
 if(['running','cancelling','stopping'].includes(nav.status)||nav.execution_state==='stop_unconfirmed')
  return {title:nav.status==='running'?'导航任务执行中':'等待停车确认',detail:'请先查看当前任务和停车反馈。',action:'goto-tasks',label:'查看任务'};
 if(S.autonomy?.active)return {title:'自主作业进行中',detail:'请先暂停或结束自主作业。',action:'goto-autonomy',label:'查看自主作业'};
 if(S.background_operation)return {title:'设备正在处理其他操作',detail:'请等待操作完成。'};
 if(S.estopped||b.MotionState===2)return {title:'软急停已锁定',detail:'现场确认可起立后，点击站立并等待机身反馈。',command:'stand',label:'站立'};
 if(kind==='sdk')return null;
 if(b.MotionState!==17){
  if([0,3,4].includes(b.MotionState))return {title:'机器人尚未站立',detail:'确认现场可起立后，点击站立。',command:'stand',label:'站立'};
  return {title:'等待机身就绪',detail:'请核对运动状态。'};
 }
 if(kind==='manual'&&![0,2].includes(b.ControlUsageMode))return {title:'请先切换手动或辅助模式',detail:'导航模式下不能直接遥控。'};
 if(kind==='navigation'&&S.mapping)return {title:'正在建图',detail:'先结束建图采集。',action:'goto-autonomy',label:'查看建图'};
 return null;
}
const modeName=()=>S?.mode==='demo'?'演示模式':'实机连接';
const btn=(t,ui,style='',ic='',disabled=false)=>`<button type="button" class="btn ${style}" data-ui="${ui}"${disabled?' disabled':''}>${ic?icon(ic):''}${t}</button>`;
const cmd=(t,a,style='')=>`<button type="button" class="btn ${style}" data-action="${a}">${t}</button>`;
const heading=(actions='')=>`<div class="page-heading"><div><div class="eyebrow">${pages[page][1]}</div><h1>${pages[page][0]}</h1><p>${pages[page][2]}</p></div><div class="heading-actions">${actions}</div></div>`;
const card=(title,body,ic='',right='')=>`<section class="card"><div class="card-header"><h2 class="card-title">${icon(ic||'overview')}${title}</h2>${right}</div>${body}</section>`;
const kv=(k,v,id='')=>`<div class="kv"><span>${k}</span><b ${id?`id="${id}"`:''}>${v}</b></div>`;
const field=(label,id,value='',type='text',help='')=>`<div class="field"><label for="${id}">${label}</label><input id="${id}" type="${type}" value="${esc(value)}">${help?`<span class="help">${help}</span>`:''}</div>`;
const select=(label,id,options)=>`<div class="field"><label for="${id}">${label}</label><select id="${id}">${options.map(([v,t])=>`<option value="${v}">${t}</option>`).join('')}</select></div>`;
const alert=(t,kind='info')=>`<div class="alert ${kind}">${icon('diagnostics')}<span>${t}</span></div>`;
const empty=(title,text,ic='tasks')=>`<div class="empty">${icon(ic)}<strong>${title}</strong><span>${text}</span></div>`;
function toast(t,error=false){const d=document.createElement('div');d.className='toast'+(error?' error':'');d.textContent=t;$('#toasts').append(d);setTimeout(()=>d.remove(),error?6500:3500);}
async function api(path,data,quiet=false,options={}){try{const r=await fetch(path,{signal:options.signal,method:data===undefined?'GET':'POST',headers:data===undefined?{}:{'Content-Type':'application/json'},body:data===undefined?undefined:JSON.stringify(data)});const v=await r.json();if(!r.ok||v.ok===false){const error=Error(v.err||'请求失败');if(v.navigation&&typeof v.navigation==='object'&&!Array.isArray(v.navigation))error.navigation=v.navigation;throw error;}return v;}catch(e){if(!quiet)toast(e.message,true);throw e;}}
function modal(title,html,actions=[]){stopMotion();$('#modal-content').innerHTML=`<h2>${esc(title)}</h2>${html}<div class="dialog-actions">${btn('关闭','modal-close')}${actions.map(a=>btn(a.label,a.ui,a.style||'primary')).join('')}</div>`;if(!$('#modal').open)$('#modal').showModal();}
function invalidatePlatformState(id){
 if(id<stateAppliedId)return;
 stateAppliedId=id;
 stateUnavailable=true;
 clearTimeout(stateExpiryTimer);
 blurStop();
 if(S){
  window.M20NavigationPreparation?.cancelBeforeDispatch('状态已失效，已取消后续自动开始');
  if(typeof clearAutoVision==='function')clearAutoVision();
  if(typeof invalidateGoalPlan==='function')invalidateGoalPlan();
  update();
 }
}
function applyPlatformState(data,id,started){
 if(id<stateAppliedId)return false;
 const age=data?.basic_age_s;
 const validAge=age===undefined||Number.isFinite(age)&&age>=0;
 const deadline=started+STATE_MAX_AGE_MS-(data?.online?(validAge?(age||0)*1000:STATE_MAX_AGE_MS):0);
 if(performance.now()>=deadline||!data?.basic||!data.nav||!['live','demo'].includes(data.mode)){
  invalidatePlatformState(id);
  return false;
 }
 const changed=S&&connectionKey(S)!==connectionKey(data);
 if(changed){
  stopMotion();
  session=null;
  if(typeof clearAutoVision==='function')clearAutoVision();
  window.M20NavigationPreparation?.cancel('连接已变化，已取消后续自动开始');
  if(typeof invalidateGoalPlan==='function')invalidateGoalPlan();
  if(typeof forgetRouteDrafts==='function')forgetRouteDrafts('设备连接已变化，请重新核对地图和航点');
  mapId=null;routeId=null;points=[];
 }
 S=data;stateUnavailable=false;stateAppliedId=id;stateDeadline=deadline;
 clearTimeout(stateExpiryTimer);
 stateExpiryTimer=setTimeout(()=>invalidatePlatformState(id),Math.max(0,deadline-performance.now()));
 if(motionTimer&&deviceRequirement('manual'))stopMotion();
 if(session&&(!robotReporting()||S.basic.HES!==0||S.estopped||S.basic.Sleep))blurStop();
 if(typeof sdkMotionAllowed==='function'&&!sdkMotionAllowed())sdkVelocityStop();
 if(first){first=false;renderNav();render();}
 else if(changed)render();
 if(performance.now()>=deadline){invalidatePlatformState(id);return false;}
 update();
 return true;
}
async function fetchState(){
 if(authPending||stateBusy)return;
 stateBusy=true;
 const id=++stateReadId,started=performance.now(),controller=new AbortController();
 const timer=setTimeout(()=>controller.abort(),STATE_MAX_AGE_MS);
 try{
  const data=await api('/api/platform',undefined,true,{signal:controller.signal});
  applyPlatformState(data,id,started);
 }catch(e){
  invalidatePlatformState(id);
 }finally{clearTimeout(timer);stateBusy=false;}
}
function renderNav(){
 const mod=currentModule(),rail=$('#rail-nav'),tabs=$('#module-tabs');
 const items=mod.pages.filter(k=>pages[k]),showTabs=items.length>1;
 if(rail){
  rail.innerHTML=modules.map(m=>`<button type="button" class="rail-item ${m.id===mod.id?'active':''}" data-module="${m.id}" title="${m.name}" aria-label="${m.name}" aria-current="${m.id===mod.id?'page':'false'}">${icon(m.icon)}<span>${m.name}</span></button>`).join('');
  const current=rail.querySelector('.active');
  if(current){
   const box=rail.getBoundingClientRect(),entry=current.getBoundingClientRect();
   if(entry.bottom>box.bottom)rail.scrollTop+=entry.bottom-box.bottom;
   if(entry.top<box.top)rail.scrollTop-=box.top-entry.top;
  }
 }
 if(tabs){
  tabs.parentElement.hidden=!showTabs;
  tabs.innerHTML=showTabs?items.map(k=>`<button type="button" class="module-tab ${page===k?'active':''}" data-page="${k}" role="tab" aria-selected="${page===k}" tabindex="${page===k?0:-1}" aria-controls="main">${icon(k)}<span>${pages[k][0]}</span></button>`).join(''):'';
 }
 const shortcuts=$('#drive-shortcuts');if(shortcuts)shortcuts.hidden=page!=='motion';
 for(const el of $$('.breadcrumbs #crumb-module,.breadcrumbs .crumb-sep'))el.hidden=!showTabs;
}
document.addEventListener('keydown',event=>{
 const tab=event.target.closest?.('#module-tabs [role="tab"]');
 if(!tab||event.altKey||event.ctrlKey||event.metaKey||event.shiftKey)return;
 const tabs=[...$$('#module-tabs [role="tab"]')],i=tabs.indexOf(tab);
 const target={ArrowLeft:(i+tabs.length-1)%tabs.length,ArrowRight:(i+1)%tabs.length,Home:0,End:tabs.length-1}[event.key];
 if(target==null)return;
 event.preventDefault();navigate(tabs[target].dataset.page);
 $('#module-tabs [aria-selected="true"]')?.focus({preventScroll:true});
});
function navigate(p){p=canonicalPage(p);if(!pages[p])return;if(page==='joints'&&session){api('/api/joints/stop',{},true).catch(()=>{});session=null;}stopMotion();page=p;location.hash=p;window.scrollTo(0,0);renderNav();render();}
function stage(large=false){return `<div class="robot-stage ${large?'large':''}"><div class="robot-canvas" id="robot-view"></div><div class="model-loading" id="model-loading">正在加载机器人模型…</div><div class="stage-meta"><strong>M20 Pro</strong><small>四轮足式机器人</small></div><div class="stage-controls">${btn('复位视角','reset-view','small')}${page==='joints'?btn('查看反馈','clear-preview','small'):''}</div><div class="stage-bottom"><span>${icon('refresh')} 拖动旋转 · 滚轮缩放</span></div><span class="source-pill" id="model-source">参考模型</span><span class="preview-badge" id="preview-badge" hidden>目标姿态预览 · 尚未执行</span></div>`;}
function overview(){return heading(btn('导出状态','export','','download')+btn('连接设备','connect-modal','primary','link'))+`<div class="cards kpi-grid"><div class="card kpi"><div class="kpi-label">${icon('link')}设备连接</div><div class="kpi-value" id="kpi-online">在线<small>DEMO</small></div><div class="kpi-note"><span class="dot"></span><span id="kpi-ip">本地演示环境</span></div></div><div class="card kpi"><div class="kpi-label">${icon('battery')}双电池电量</div><div class="kpi-value" id="kpi-battery">—</div><div class="kpi-note" id="kpi-battery-note">前侧 / 后侧电池</div><svg class="kpi-graph" viewBox="0 0 100 40"><path d="M1 31L15 24 28 27 40 17 53 20 66 13 81 15 99 6" fill="none" stroke="#70bfa5" stroke-width="1.5"/></svg></div><div class="card kpi"><div class="kpi-label">${icon('joints')}关节状态</div><div class="kpi-value" id="kpi-joints">—</div><div class="kpi-note">16 个电机 · 四条腿</div></div><div class="card kpi"><div class="kpi-label">${icon('temp')}最高关节温度</div><div class="kpi-value" id="kpi-temp">—</div><div class="kpi-note" id="kpi-temp-note">反馈温度 · 持续更新</div></div></div><div class="overview-main">${card('机器人数字视图',stage()+`<div class="source-note" id="overview-source">演示数据 · 三维姿态随模拟关节变化。</div>`,'joints','<span class="pill" id="model-pill">模拟反馈</span>')}${card('运行状态',`<div class="health-list">${kv('运动状态','—','health-motion')}${kv('使用模式','—','health-mode')}${kv('当前步态','—','health-gait')}${kv('地图定位','—','health-loc')}${kv('硬急停','—','health-hes')}${kv('充电状态','—','health-charge')}</div><div class="quick-actions">${cmd('站立','stand')}${cmd('趴下','lie')}${btn('前往遥控','goto-motion','','motion')}${cmd('停止运动','stop','danger')}</div>`,'sensors','<span class="dot"></span>')}</div><div class="overview-bottom">${card('计算单元温度',`<canvas id="temp-chart" class="mini-chart"></canvas><div class="chart-legend"><span>最近 60 秒</span><span><span class="dot"></span>最高主机温度 / °C</span></div>`,'cpu')}${card('当前任务',`<div id="overview-task"></div>`,'tasks',btn('任务中心','goto-tasks','small ghost','arrow'))}${card('最近动态','<div class="log-scroll" id="overview-logs"></div>','clock')}</div>`+'';}
function motion(){return heading(cmd('停止运动','stop','danger'))+`<div class="split"><div class="stack">${card('照明与方向',`<div class="card-pad"><div class="form-grid"><div><div class="small-heading">前照明</div>${cmd('打开','light_front_on')}${cmd('关闭','light_front_off')}</div><div><div class="small-heading">后照明</div>${cmd('打开','light_back_on')}${cmd('关闭','light_back_off')}</div></div><div class="divider"></div><div class="small-heading">互动动作</div><div class="button-row">${cmd('灯语问好','greet')}${cmd('点头','greet_nod')}${cmd('起伏','greet_bob')}</div><p class="help">灯语持续 4 秒。点头与起伏需要设备固件支持，请先站稳；无响应时可使用灯语。按停止或手动驾驶可中断。</p><p class="help" id="greeting-status" role="status"></p><div class="divider"></div><div class="segmented"><button data-action="dir_forward" id="dir-forward">头朝前</button><button data-action="dir_backward" id="dir-backward">尾朝前</button></div><p class="help">选择机头或机尾作为手动前进方向。自主行走请使用头朝前。</p></div>`,'vision')}</div><div class="stack">${card('手动遥控',`<div class="joystick-wrap"><div class="dpad"><span></span><button data-velocity="1,0,0" aria-label="向前">↑</button><span></span><button data-velocity="0,1,0" aria-label="向左平移">←</button><button class="center" data-ui="motion-stop">STOP</button><button data-velocity="0,-1,0" aria-label="向右平移">→</button><button data-velocity="0,0,1" aria-label="左转">↶</button><button data-velocity="-1,0,0" aria-label="后退">↓</button><button data-velocity="0,0,-1" aria-label="右转">↷</button></div></div><div class="keys"><kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> 平移 · <kbd>Q</kbd><kbd>E</kbd> 转向<br>保持按住才会移动，离开页面即停止。</div><div class="card-pad"><div class="range-label"><span>遥控幅度</span><b id="speed-label">0.50</b></div><input id="motion-speed" class="range" type="range" min="0.05" max="0.7" step="0.05" value="0.5"><div class="divider"></div>${kv('X / Y / Yaw','—','velocity-readout')}${kv('控制状态','—','motion-readiness')}</div>`,'navigation')}${card('电源与充电',`<div class="card-pad"><div class="form-grid">${btn('开始进桩','charge-in')}${btn('正常退桩','charge-out')}${btn('休眠','sleep')}${btn('唤醒','wake')}</div><p class="help">进桩需已到充电桩前且安装充电选件。休眠需先趴下。</p></div>`,'battery')}</div></div>`;}
function joints(){
 const legNames={FL:'左前腿',FR:'右前腿',HL:'左后腿',HR:'右后腿'},demo=S?.mode==='demo',sdkReady=demo||!!S?.sdk?.connected,jointSession=typeof session!=='undefined'?session:null,armed=!!jointSession&&!!S?.sdk?.armed,navBusy=['running','cancelling'].includes(S?.nav?.status),armDisabled=!!jointSession||!sdkReady||navBusy||!!S?.estopped,freshReady=demo||!!S?.sdk?.fresh;
 return heading(btn('停止关节动作','joint-stop','danger','stop'))+
 alert('独立关节动作没有站立平衡保护，请使用吊架或仿真。拖动滑块预览目标姿态，点击“执行”控制关节。')+
 `<div class="split"><div class="stack">${card('M20 三维关节视图',stage(true),'joints','<span class="pill" id="joint-source">演示反馈</span>')}${card('姿态库',`<div class="card-pad">${btn('保存当前姿态','save-pose','wide','file',!freshReady)}</div><div id="pose-list"></div>`,'file')}</div>${card('独立关节控制',`<div class="card-pad">
  <label class="check"><input id="rig-confirmed" type="checkbox"><span>机器人已在吊架上（或仿真中），关节校准已完成。</span></label>
  ${btn('开启关节控制','joint-arm','primary wide','link',armDisabled)}
  <p class="help">开启后建立短时独占控制会话；离开页面或窗口失焦将自动停止。</p>
  <div class="divider"></div>
  <div class="small-heading">单关节</div>
  <div class="segmented" id="leg-tabs">${Object.keys(legNames).map(l=>`<button class="${selectedLeg===l?'active':''}" data-leg="${l}">${l}<small style="display:block;font-size:12px;margin-top:4px">${legNames[l]}</small></button>`).join('')}</div>
  <div id="joint-sliders"></div>
  <p class="help">拖动滑块预览目标姿态；开启关节控制后可逐关节执行。</p>
  <div class="divider"></div>
  <div class="small-heading">单腿动作</div>
  ${field('动作时长 / s','joint-duration',2,'number','单关节执行与单腿动作共用的下发时长。')}
  <div class="range-label"><label for="leg-height">机身 Z 方向抬升高度</label><b id="leg-height-label">4 cm</b></div>
  <input id="leg-height" class="range" type="range" min="1" max="8" step="1" value="4">
  <div class="button-row">${btn('预览抬腿','preview-leg','','joints',!freshReady)}${btn('执行抬腿','lift-leg','','play',!armed)}${btn('恢复落腿','lower-leg','','',!armed)}</div>
  <div class="divider"></div>
  <div class="small-heading">会话</div>
  <p class="help" id="joint-session-note">尚未开启关节控制。离开页面或窗口失焦会停止动作。</p>
  <div class="section-gap">${btn('结束控制','joint-stop','danger wide','stop')}</div>
 </div>`,'settings')}</div><div class="section-gap">${card('16 关节反馈',`<div class="table-wrap"><table><thead><tr><th>索引 / 关节</th><th>角度 / rad</th><th>速度 / rad·s⁻¹</th><th>扭矩 / Nm</th><th>温度 / °C</th><th>数据来源</th></tr></thead><tbody id="joint-table"></tbody></table></div>`,'sensors','<span class="label">硬件顺序 · 每腿 4 电机</span>')}</div>`;
}
function selectedMap(){return S?.maps.find(m=>m.id===mapId)||S?.maps[0];}
function mapStage(){const m=selectedMap();if(!m)return empty('尚未导入地图','同步机器人当前地图，或导入 PGM/YAML 地图文件。','maps');mapId=m.id;return `<div class="map-canvas"><svg id="nav-map" viewBox="0 0 ${m.width} ${m.height}" preserveAspectRatio="xMidYMid meet"><image href="${esc(m.image)}" width="${m.width}" height="${m.height}"/><g id="map-overlay"></g></svg><div class="map-tools">${btn('添加航点','map-waypoint','small')}${btn('设定初始位置','map-pose','small')}${btn('清空航点','clear-points','small')}</div><div class="map-zoom">${btn('+','map-zoom-in','small')}${btn('−','map-zoom-out','small')}${btn('适应','map-fit','small')}</div><div class="map-caption">${m.demo?'演示地图 · ':''}选择目标后查看路线，点击开始执行</div></div><div class="map-status"><span><span class="dot"></span>${esc(m.name)}</span><span><b>${m.resolution}</b> m/px · map 坐标系</span><span id="map-robot-pos">—</span></div>`;}
function mapSelect(){return `<div class="field"><label for="map-select">活动编辑地图</label><select id="map-select">${S.maps.map(m=>`<option value="${esc(m.id)}" ${m.id===mapId?'selected':''}>${esc(m.name)}${m.demo?' [演示]':''}</option>`).join('')}</select></div>`;}
function navPage(){if(!points.length&&S.mode==='demo'&&!routeId)points=[{x:-5,y:0,yaw:0,type:1},{x:0,y:0,yaw:0,type:1},{x:8,y:0,yaw:1.57,type:1}];return heading(btn('任务中心','goto-tasks','','tasks')+btn('保存路线','save-route','primary','file'))+`<div class="nav-layout"><div class="stack">${card('巡检地图',mapStage(),'maps','<span class="pill blue" id="nav-status">待命</span>')}${card('已保存路线','<div id="route-list"></div>','tasks')}</div><div class="stack">${card('路线编辑',`<div class="card-pad">${mapSelect()}${field('路线名称','route-name',routeId?(S.routes.find(r=>r.id===routeId)?.name||'新巡检路线'):'新巡检路线')}<div class="range-label"><span>目标航点</span><b id="point-count">${points.length} 个点</b></div><div id="waypoints" class="waypoints"></div><p class="help">点击地图添加。X/Y 单位为 m，Yaw 为 rad。充电航点到点后执行进桩。</p><div class="form-grid">${select('导航方式','nav-mode',[[0,'分段直线'],[1,'自主导航']])}${select('导航速度','nav-speed',[[1,'低速'],[0,'正常'],[2,'高速']])}${select('路径步态','nav-gait',[['flat','敏捷平地'],['stair','敏捷楼梯']])}${select('运动朝向','nav-manner',[[0,'前进'],[1,'倒退']])}</div><div class="divider"></div>${btn('开始执行路线','start-nav','primary wide','play')}<div class="form-grid section-gap">${btn('暂停','pause-nav')}${btn('继续','resume-nav')}${btn('取消任务','cancel-nav')}</div></div>`,'navigation')}${card('任务反馈','<div id="nav-feedback" class="card-pad"></div>','sensors')}</div></div>`;}
function mapsPage(){return heading(btn('同步 NOS 活动地图','sync-map','','refresh'))+`<div class="nav-layout"><div class="stack">${card('地图与定位',mapStage(),'maps')}${card('定位初始化',`<div class="card-pad"><p class="help">点击地图填写当前位置，再设置朝向并提交。</p><div class="form-grid">${field('X / m','loc-x',0,'number')}${field('Y / m','loc-y',0,'number')}${field('Z / m','loc-z',0,'number')}${field('Yaw / rad','loc-yaw',0,'number')}</div><div class="section-gap">${btn('提交定位初始化','localize','primary')}${btn('查看定位原始数据','raw-data','','code')}</div></div>`,'navigation')}</div><div class="stack">${card('导入栅格地图',`<form class="card-pad" id="map-import-form">${mapSelect()}${field('地图名称','map-name','新地图')}<div class="field"><label for="pgm-file">栅格图 / .pgm</label><input id="pgm-file" type="file" accept=".pgm" required></div><div class="field"><label for="yaml-file">ROS 地图配置 / .yaml（可选）</label><input id="yaml-file" type="file" accept=".yaml,.yml"></div><div class="form-grid">${field('分辨率 / m·px⁻¹','map-res',.1,'number')}${field('原点 X / m','map-x',0,'number')}${field('原点 Y / m','map-y',0,'number')}</div><button class="btn primary wide section-gap" type="submit">导入地图</button><p class="help">支持 P5/P2、8 位灰度、最多 400 万像素；原点 yaw 需为 0。实机执行前需与 NOS 活动地图核对。</p></form>`,'file')}${card('NOS 建图管理',`<div class="card-pad">${field('新地图名称','nos-map-name','m20-map')}<div class="form-grid">${btn('开始建图','mapping-start')}${btn('停止并保存','mapping-stop')}${btn('打包活动地图','mapping-pack')}${btn('查询服务','nos-status')}${btn('服务日志','nos-logs')}</div><div class="divider"></div>${field('切换到已有地图目录名','nos-apply-name','','text')}${btn('应用地图并重启定位','mapping-apply','wide')}<div id="nos-output" class="help nos-output">需要连接 NOS 代理。后台使用厂商 drmap 命令。</div></div>`,'settings')}</div></div>`;}
function taskSummary(){const n=S.nav;if(!n.route)return '<p class="idle-task">暂无执行中的任务</p>';return `<div class="task-metric"><strong>${Math.round(n.progress*100)}<small>%</small></strong><div><b style="font-size:12px">${esc(n.route.name)}</b><div class="task-meta">${statusText(n.status)} · ${n.completed||0}/${n.route.points.length} 航点</div></div></div><div class="task-progress"><div class="progress"><span style="width:${n.progress*100}%"></span></div>${n.error?`<p class="help red">${esc(n.error)}</p>`:''}</div>`;}
// 术语表：同一概念全站只用一种叫法，改文案时改这里。
const TERMS={
 waypoint:'航点',route:'路线',savedRoutes:'已保存路线',
 runGoal:'执行导航',runRoute:'执行巡检',saveRoute:'保存路线'
};
// 任务通用文案。导航的停车确认和到点作业由 navigationPresentation 统一处理。
const TASK_STATES={idle:'待命',preparing:'准备中',running:'执行中',paused:'已暂停',ended:'已结束'};
// 已结束的原因，作为「已结束」的副文案
const TASK_END_REASONS={completed:'全部航点已完成',cancelled:'已取消',failed:'任务未完成',stopped:'已停止'};
function taskStateKey(s){return ({idle:'idle',running:'running',paused:'paused',cancelling:'running',stopping:'running',preparing:'preparing',cancelled:'ended',completed:'ended',failed:'ended',stopped:'ended'})[s]||'idle';}
function statusText(s){return TASK_STATES[taskStateKey(s)];}
function statusDetail(s){return TASK_END_REASONS[s]||'';}
function tasks(){
 const current=card('当前任务',`<div id="task-current"></div>
  <div class="task-controls" id="task-controls" hidden>
    ${btn('暂停','pause-nav')}${btn('继续','resume-nav')}${btn('结束任务','cancel-nav')}
    ${btn('撤销准备','cancel-preparation')}
  </div>`,'tasks');
 const saved=card('已保存路线','<div id="route-list" class="saved-rows"></div>','maps');
 const history=card('任务记录',`<div class="table-wrap"><table>
   <thead><tr><th>任务名称</th><th>完成航点</th><th>状态</th><th>开始时间</th></tr></thead>
   <tbody id="task-history"></tbody></table></div>
   <div id="task-history-pagination" class="task-history-pagination" hidden><span class="help" id="task-history-range"></span>
   ${btn('上一页','task-history-prev','small')}${btn('下一页','task-history-next','small')}</div>`,'clock');
 return heading(btn('去规划路线','goto-navigation','primary','plus'))+
  current+'<div class="section-gap">'+saved+'</div>'+collectionHistoryPanel()+
  '<div class="section-gap">'+history+'</div><div class="section-gap">'+iotAccessCard('物联网设备')+'</div>';
}
function training(){
 const demo=S?.mode==='demo',trainReady=demo||!!S?.config?.train,running=typeof trainState!=='undefined'&&!!trainState?.jobs?.some(j=>j.status==='running'),startLabel=demo?'启动演示任务':'启动工作站任务';
 return heading(btn('刷新任务','train-refresh','','refresh'))+
 alert(demo?'演示训练 · 曲线为模拟数据，不生成可部署策略。':'训练在已连接的 NVIDIA 工作站运行，可在此配置任务并查看进度。')+
 `<div class="split"><div class="stack">${card('任务配置',`<form id="training-form" class="card-pad training-form">
  <div class="small-heading">训练任务</div>
  ${select('操作类型','train-kind',[['train','训练策略'],['play','仿真评估 / 回放'],['export','导出 ONNX']])}
  ${select('M20 任务','train-task',[['rough','Rough · 复杂地形'],['flat','Flat · 平地']])}
  ${btn('预览启动命令','train-preview','wide','code',!trainReady)}
  <p class="help">预览按当前任务与参数生成启动命令，不提交训练任务。</p>
  <div class="small-heading">参数</div>
  <div class="form-grid">${field('并行环境数','train-envs',64,'number')}${field('随机种子','train-seed',42,'number')}</div>
  ${field('最大训练迭代','train-iterations',5000,'number')}
  <div class="small-heading">检查点</div>
  ${field('检查点路径','train-checkpoint','','text','评估或导出需填写当前工作区的检查点，或训练工程内的 .pt 路径。')}
  ${btn('查看检查点','checkpoints','','file',!trainReady)}
  <div class="divider"></div>
  <button class="btn primary wide" type="submit"${trainReady&&!running?'':' disabled'}>${icon('play')} ${startLabel}</button>
  <p class="help">${trainReady?'确认任务与参数后启动；训练进度、曲线与日志随任务状态更新。':'训练工作站代理未配置，请在连接与设置中完成配置后启动。'}</p>
  <div class="divider"></div>
  <div class="small-heading">停止任务</div>
  ${btn('停止当前任务','train-stop','danger wide','stop',!running)}
  <p class="help">停止当前任务后仍保留已生成的检查点。</p>
 </form>`,'settings')}</div><div class="stack">${card('训练指标',`<div class="card-pad"><div style="display:flex;justify-content:space-between"><div><span class="muted" style="font-size:12px">Mean reward</span><div style="font-size:30px;margin-top:8px" class="mono" id="train-reward">—</div></div><span class="pill" id="train-status">未启动</span></div><canvas id="reward-chart" class="chart-large"></canvas><div class="task-meta"><span id="train-iteration">Iteration —</span><span>RSL-RL / PPO · ${demo?'DEMO':'WORKSTATION'}</span></div></div>`,'training')}${card('训练控制台','<pre id="train-logs" class="terminal">设置任务参数后启动训练。</pre>','code')}${card('任务记录','<div id="train-jobs"></div>','clock')}</div></div>`;
}
function sensors(){
 const sensor=(n,t,id,ic)=>`<section class="card sensor-card"><div class="sensor-icon">${icon(ic)}</div><h3>${n}</h3><div class="sensor-topic">${t}</div><div id="${id}" class="sensor-value">—</div></section>`;
 return heading(btn('原始回包','raw-data','','code')+btn('导出遥测','export','primary','download'))+
 `<p class="help">遥测按电源、姿态与定位、计算单元、数据接入分组。离线时保留最后一次有效回包，实时性以数据接入状态为准。</p>
 <div class="section-gap"><div class="small-heading">电源</div><div class="equal-split">${sensor('后侧电池','BatteryList[0]','battery0-value','battery')}${sensor('前侧电池','BatteryList[1]','battery1-value','battery')}</div></div>
 <div class="section-gap"><div class="small-heading">姿态与定位</div><div class="equal-split">${sensor('IMU / 机身姿态','/IMU · /IMU_DATA','imu-value','sensors')}${sensor('前后激光雷达','/LIDAR/POINTS','lidar-value','sensors')}${sensor('GNSS 卫星定位','/GPS','gps-value','navigation')}${sensor('地图定位','/ODOM · basic_server 1007:2','loc-value','maps')}</div></div>
 <div class="equal-split section-gap">${card('计算单元','<div id="host-list" class="card-pad"></div>','cpu')}${card('数据接入',`<div class="card-pad">${kv('basic_server / UDP','—','sensor-udp')}${kv('SDK / 校准后关节','—','sensor-sdk')}${kv('原始 IMU / 点云','需 ROS2 数据源')}<p class="help">连接 NOS 后可查看原始 IMU 与点云。关节实时姿态需要已校准的 SDK 数据。</p></div>`,'link')}</div>
 ${bodySettingsSection()}`;
}
// 机身设置：照明、互动动作与充电桩控制，低频操作，独立于驾驶主路径。
function bodySettingsSection(){
 if(typeof driveConsolePanels!=='function')return '';
 const panels=driveConsolePanels();
 return `<div class="section-gap"><div class="small-heading">机身设置</div><div class="equal-split">${panels.lighting}${panels.power}</div></div>`;
}
function vision(){
 const tab=visionTab||'ppe';
 const tabButton=(key,label)=>`<button type="button" data-vision-tab="${key}" class="${tab===key?'active':''}" role="tab" aria-selected="${tab===key}">${label}</button>`;
 const cameras=['front','rear'].map((cam,i)=>card(i?'后置相机':'前置相机',`<div class="camera-feed"><div class="camera-placeholder" id="placeholder-${cam}">${icon('vision')}<strong>${S.mode==='demo'?'演示模式 · 未连接相机':'点击下方“打开画面”连接实时视频'}</strong><small>${i?'后置':'前置'}实时画面</small></div><img id="camera-${cam}" alt="" hidden><div class="camera-hud"><span>${i?'后视':'前视'}</span><span id="cam-${cam}-tag">未打开</span></div></div><div class="camera-info"><span id="cam-${cam}-note">${S.mode==='demo'?'演示环境不生成摄像头画面':'原始视频 / 检测叠加可切换'}</span><div>${btn('打开画面','camera-'+cam,'small')}${btn('关闭','camera-close-'+cam,'small ghost')}</div></div>`,'vision','<span class="pill gray">RTSP / 8554</span>')).join('');
 return heading(btn('手动驾驶','goto-motion','','motion'))+
 `<div class="vision-workspace">
   <div class="vision-tabs" role="tablist" aria-label="识别工具">${tabButton('ppe','安全帽与告警')}${tabButton('people','人数统计')}${tabButton('models','模型与检查')}</div>
   <div class="vision-pane" data-vision-pane="ppe" ${tab==='ppe'?'':'hidden'}>
    <div class="vision-toolbar card">
     ${select('识别视角','ppe-camera',[['front','前视'],['rear','后视'],['both','前后双视角']])}
     ${btn('启动安全帽识别','ppe-start','primary','play')}${btn('停止安全帽识别','ppe-stop','','stop')}
     <label class="check"><input id="ppe-overlay" type="checkbox" checked><span>显示检测框</span></label>
     <p class="help" id="ppe-camera-status" role="status"></p>
    </div>
    <div class="camera-grid" ${tab==='ppe'?'':'hidden'}>${cameras}</div>
    <div class="equal-split">${card('识别状态',`<div class="card-pad">${kv('检测器状态','—','ppe-state')}${kv('推理耗时','—','ppe-ms')}${kv('目标数量','—','ppe-count')}${kv('置信度阈值','—','ppe-conf')}<div class="divider"></div><p class="help">识别人员、安全帽和防护用品。未戴安全帽目标持续出现时告警；头部不可见时不判定。</p><p class="help" id="ppe-error"></p></div>`,'settings')}${card('识别告警记录','<div id="ppe-events"></div>','diagnostics')}</div>
   </div>
   <div class="vision-pane" data-vision-pane="people" ${tab==='people'?'':'hidden'}></div>
   <div class="vision-pane" data-vision-pane="models" ${tab==='models'?'':'hidden'}></div>
  </div>`;
}
function diagnostics(){
 const demo=S?.mode==='demo',search=typeof faultSearch==='string'?faultSearch:'',searchValue=search?(typeof esc==='function'?esc(search):search):'';
 return heading(btn('原始协议数据','raw-data','','code')+btn('导出诊断包','export','primary','download'))+
 `<div class="small-heading">当前故障告警</div><div id="active-faults"></div>
 <div class="diagnostics-layout">${card('错误码检索',`<div class="card-pad"><input class="search" id="fault-search" aria-label="检索错误码或故障名称" placeholder="搜索名称、0x8001 或十进制…" value="${searchValue}" style="width:100%"></div><div id="error-catalog" style="max-height:425px;overflow:auto"></div>`,'diagnostics','<span class="badge-count" id="catalog-count">—</span>')}${card('操作与系统日志','<div class="log-scroll" id="diagnostic-logs" style="max-height:485px"></div>','code')}</div>
 <div class="section-gap">${card('故障演练与历史',`<div class="card-pad"><details open class="compatibility-tools"><summary>故障演练（仅演示模式）</summary><p class="help">故障演练仅用于演示模式，模拟注入或清除不作用于实机；实机故障以设备反馈为准。</p><div class="form-grid">${select('演示错误','inject-code',[[32769,'0x8001 · 电机温度预警'],[32786,'0x8012 · 关节通信超时'],[33026,'0x8102 · 低电量预警'],[41747,'0xA313 · 定位持续异常']])}${field('部件位图 / 十进制','inject-component',33,'number')}</div><div class="section-gap">${btn('注入演示故障','inject-fault','','',!demo)}${btn('清除演示故障','clear-demo','','',!demo)}</div></details></div><div id="fault-history"></div>`,'refresh')}</div>`;
}
function settings(){return heading(btn('设备维护','maintenance-modal','','settings')+btn('导出工作区','export','','download'))+`<div class="settings-grid"><div class="stack">${card('机器人连接',`<form id="connection-form" class="card-pad">${select('运行模式','connect-mode',[['demo','本地演示 · 不发送机器人数据'],['live','实机 · basic_server UDP']])}<div class="form-grid">${field('AOS IP 地址','robot-ip',S.ip||'10.21.31.103')}${field('UDP 端口','robot-port',30000,'number')}</div><button type="submit" class="btn primary wide section-gap">${icon('link')} 应用连接</button><p class="help">填写机器人地址后连接，状态会自动更新。</p></form>`,'link')}${card('扩展通道',`<form id="settings-form" class="card-pad">${field('SDK 关节代理','sdk-url',S.config.sdk,'url','推荐 SSH 隧道：http://127.0.0.1:8091')}${field('NVIDIA 训练工作站代理','train-url',S.config.train,'url','推荐 SSH 隧道：http://127.0.0.1:8092')}${field('NOS 地图与服务代理','nos-url',S.config.nos,'url','推荐 SSH 隧道：http://127.0.0.1:8093')}<button class="btn primary wide" type="submit">保存本次连接设置</button><p class="help">代理令牌通过服务端 M20_BRIDGE_TOKEN 配置，不存入浏览器。URL 本次会话有效，可通过 M20_SDK_URL / M20_TRAIN_URL / M20_NOS_URL 固定。</p></form>`,'settings')}</div><div class="stack">${card('功能接入一览',`<div class="card-pad" id="capability-list"></div>`,'tasks')}${card('运行说明',`<div class="card-pad"><p class="help">连接后可使用驾驶、导航、建图和视觉功能。SDK 与训练服务在各自页面配置。</p>${kv('日常运动','basic_server：RL 状态 17')}${kv('关节控制','独立 SDK 代理 / 校准坐标')}${kv('强化学习','Isaac Lab + RSL-RL / NVIDIA')}${kv('三维模型','本地 M20 URDF + STL')}<div class="divider"></div><a href="/docs" target="_blank" rel="noopener">查看平台 API 文档 ${icon('arrow')}</a><p class="help">连接与维护步骤见使用文档。硬急停请使用机器人上的实体按钮。</p></div>`,'file')}</div></div>`;}
function render(){
 // The overview has no connection-specific form. Repaint telemetry without
 // tearing down and recreating the URDF renderer on every connection change.
 drafts={};
 if(page==='overview'&&viewer&&$('#overview-source')&&$('#robot-view canvas')){
  update();
  return;
 }
 if(viewer){viewer.dispose();viewer=null;}
 $('#breadcrumb').textContent=pages[page][0];const crumbModule=document.getElementById('crumb-module');if(crumbModule)crumbModule.textContent=currentModule().name;$('#main').innerHTML=({overview,motion,joints,navigation:navPage,maps:mapsPage,tasks,training,sensors,vision,diagnostics,settings,sdk:sdkPage,autonomy:autonomyPage})[page]();if(page==='settings'&&$('#connect-mode'))$('#connect-mode').value=S.mode;if(page==='joints')renderJointSliders();const ppeCamera=$('#ppe-camera');if(ppeCamera&&S.ppe.enabled)ppeCamera.value=S.ppe.camera;if(['motion','maps'].includes(page)){renderPoints();drawMap();}if(['overview','joints'].includes(page))setupViewer();if(page==='diagnostics')renderCatalog();if(page==='training')fetchTraining();update();}
function paintRobotAttitude(){
 const overview=page==='overview'||page==='motion';
 const demo=!stateUnavailable&&S.mode==='demo';
 const attitude=stateUnavailable?null:S.body_attitude;
 const posture=stateUnavailable?null:S.body_posture;
 const sdk=!stateUnavailable&&!demo&&S.sdk.connected&&S.sdk.fresh&&S.joints.some(j=>j.fresh&&Number.isFinite(j.position));
 if(overview){
  const motionNames={0:'空闲',1:'站立',2:'关节阻尼 / 软急停',3:'开机阻尼',4:'已趴下',17:'站立 / 行走'};
  const measured=Boolean(attitude||posture);
  const status=stateUnavailable?'平台连接中断':S.online?'等待机身回报':'机器人离线';
  const pill=$('#model-pill');
  if(pill)pill.className='pill'+(demo?' amber':measured?'':' gray');
  text('model-pill',demo?'演示姿态':motionNames[posture?.motion_state]||(measured?'实时姿态':status));
  text('model-source',demo?'演示数据':measured?'机身实时回报':'参考模型');
  const readout=[];
  if(Number.isFinite(posture?.height))readout.push('机身高度 '+fmt(posture.height,2)+' m');
  if(attitude)readout.push(
   '横滚 '+fmt(attitude.roll*180/Math.PI,1)+'°',
   '俯仰 '+fmt(attitude.pitch*180/Math.PI,1)+'°',
   '偏航 '+fmt(attitude.yaw*180/Math.PI,1)+'°'
  );
  if(!readout.length)readout.push(measured?'等待机身角度与高度':status);
  readout.push(sdk?'关节 · SDK 实测':demo?'模拟关节':measured?'腿部关节示意':'参考模型');
  text('overview-source',readout.join(' · '));
  const joints=stateUnavailable||demo&&posture?.motion_state===4?S.joints.map(({name,index})=>({name,index})):S.joints;
  viewer?.update(joints,null,attitude,posture);
 }else{
  text('model-source',demo?'演示关节反馈':sdk?'SDK 实时关节':'关节示意');
  viewer?.update(S.joints,selectedLeg);
 }
}
function setupViewer(){const el=$('#robot-view');if(!el)return;if(!window.createRobotViewer){setTimeout(()=>{if(el.isConnected)setupViewer();},100);return;}try{el.addEventListener('modelready',()=>{$('#model-loading')?.setAttribute('hidden','');paintRobotAttitude();});el.addEventListener('modelerror',()=>{const l=$('#model-loading');if(l)l.textContent='模型加载失败，请刷新页面或检查模型文件';});viewer=window.createRobotViewer(el);}catch(e){$('#model-loading').textContent='三维显示需要 WebGL，请启用浏览器硬件加速。';}}
function text(id,v){const el=document.getElementById(id);if(!el||el.textContent===v)return;el.textContent=v;}
function html(id,v){const el=document.getElementById(id);if(el&&el.innerHTML!==v)el.innerHTML=v;}
function update(){if(!S)return;const demo=S.mode==='demo',b=S.basic,d=S.device,m=S.motion,bat=d.BatteryList||[],fresh=S.joints.filter(j=>j.fresh).length,temps=S.joints.map(j=>j.temperature).filter(v=>v!=null);const motionNames={0:'空闲',1:'站立过渡',2:'阻尼 / 软急停',3:'开机阻尼',4:'趴下',17:'RL 控制'},gaitNames={4097:'标准基础',4098:'标准高台',4099:'标准楼梯',12290:'敏捷平地',12291:'敏捷楼梯'};text('sidebar-mode',demo?'演示':S.online?'在线':'离线');const sidebarDot=document.getElementById('sidebar-dot');if(sidebarDot)sidebarDot.className='device-dot '+(demo?'demo':S.online?'online':'offline');text('connection-pill',demo?'演示模式':S.online?'实机在线':'实机离线');$('#connection-pill').className='pill'+(demo?' amber':S.online?'':' red');html('footer-connection',`<span class="dot" style="background:${demo?'#c7a059':S.online?'#53c29c':'#d67369'}"></span>${demo?'本地演示环境 · 全部遥测为模拟':esc(S.ip)+' · '+(S.online?'正在接收状态':'等待有效状态')}`);html('kpi-online',(S.online?'在线':'离线')+`<small>${demo?'DEMO':'UDP'}</small>`);text('kpi-ip',demo?'本地演示环境':S.ip||'未连接');html('kpi-battery',bat.length?Math.min(...bat.map(v=>v.BatteryLevel??0)).toFixed(0)+'<small>%</small>':'—');text('kpi-battery-note',bat.length?`后侧 ${fmt(bat[0]?.BatteryLevel,0)}% / 前侧 ${fmt(bat[1]?.BatteryLevel,0)}%`:'等待电池回报');html('kpi-joints',fresh?`${fresh}<small>/ 16 ${demo?'模拟':'SDK'}反馈</small>`:'—<small>等待 SDK</small>');html('kpi-temp',temps.length?fmt(Math.max(...temps),1)+'<small>°C</small>':'—');text('health-motion',motionNames[b.MotionState]||'未知');text('health-mode',['常规模式','导航模式','辅助避障'][b.ControlUsageMode]||'未知');text('health-gait',gaitNames[b.Gait]||'未知');text('health-loc',S.pose.Location===0?'定位正常':S.pose.Location===1?'定位丢失':'等待反馈');text('health-hes',b.HES===0?'未触发':b.HES===1?'已触发':'未知');text('health-charge',['空闲','进桩中','充电中','退桩中','异常','在桩未充电'][b.Charge]||'未知');text('joint-source',demo?'演示 / 模拟关节':S.sdk.connected&&S.sdk.fresh?'SDK / 已校准':'SDK 未连接');paintRobotAttitude();html('overview-task',taskSummary());html('task-current',taskSummary());if(page==='motion'&&typeof navigationFeedback==='function'){
 const display=navigationFeedback(S.nav);
 text('nav-status',display?.label||statusText(S.nav.status));
 html('nav-feedback',display?.html||'');
}html('overview-logs',logs(S.audit.slice(0,4)));html('diagnostic-logs',logs(S.audit));renderRoutes();renderPoses();renderTaskHistory();chart('temp-chart',S.history.map(h=>h.temp),'#5aaa94');text('velocity-readout',S.velocity.map(v=>fmt(v,2)).join(' / '));text('motion-readiness',S.estopped?'软急停已锁定':S.online?'链路在线':'离线');$$('[data-mode]').forEach(el=>el.classList.toggle('active',+el.dataset.mode===b.ControlUsageMode));$('#dir-forward')?.classList.toggle('active',!S.reverse);$('#dir-backward')?.classList.toggle('active',S.reverse);if(page==='joints'){text('joint-session-note',session&&S.sdk.armed?'控制会话已开启 · 保持此窗口活跃，失联自动停止':'控制会话未开启或已超时，请重新开启。');if(!S.sdk.armed)session=null;const jointArmed=!!session&&!!S.sdk.armed;for(const id of ['lift-leg','lower-leg']){const b=document.querySelector(`[data-ui="${id}"]`);if(b)b.disabled=!jointArmed;}document.querySelectorAll('[data-joint-apply]').forEach(b=>{b.disabled=!jointArmed;});const armButton=document.querySelector('[data-ui="joint-arm"]');if(armButton)armButton.disabled=!!session||(S.mode!=='demo'&&!S.sdk.connected)||S.estopped||['running','cancelling'].includes(S.nav.status);const previewButton=document.querySelector('[data-ui="preview-leg"]');if(previewButton)previewButton.disabled=S.mode!=='demo'&&!S.sdk.fresh;const savePoseButton=document.querySelector('[data-ui="save-pose"]');if(savePoseButton)savePoseButton.disabled=S.mode!=='demo'&&!S.sdk.fresh;for(const j of S.joints){text('joint-feedback-'+j.index,`实测 ${fmt(j.position,3)} rad · ${fmt(j.temperature)} °C`);}html('joint-table',S.joints.map(j=>`<tr><td><span class="mono">${String(j.index).padStart(2,'0')}</span> · ${j.leg}.${j.part}</td><td class="mono">${fmt(j.position,3)}</td><td class="mono">${fmt(j.velocity,3)}</td><td class="mono">${fmt(j.torque,2)}</td><td class="mono">${fmt(j.temperature)}</td><td><span class="pill ${j.fresh?'':'gray'}">${j.source==='demo'?'演示':j.source==='sdk_calibrated'?'SDK 校准':'未接入'}</span></td></tr>`).join(''));}if(['motion','maps'].includes(page))drawMap();if(page==='sensors'){html('imu-value',`${fmt(m.Roll,3)}<small> R</small> / ${fmt(m.Pitch,3)}<small> P</small><p class="help">融合姿态 / rad，非原始 IMU 流</p>`);html('lidar-value',`${d.DevEnable?.Lidar?.Front===1?'前开':'前 —'} / ${d.DevEnable?.Lidar?.Back===1?'后开':'后 —'}<p class="help">电源状态，非点云有效性证明</p>`);html('gps-value',`${d.GPS?.NumSatellites??'—'}<small> 颗卫星</small><p class="help">Fix ${d.GPS?.FixQuality??'—'} · HDOP ${fmt(d.GPS?.HDOP,2)}</p>`);for(let i=0;i<2;i++)html('battery'+i+'-value',`${fmt(bat[i]?.BatteryLevel,0)}<small> %</small><p class="help">${fmt(bat[i]?.Voltage)} V · ${fmt(bat[i]?.battery_temperature)} °C</p>`);html('loc-value',`${S.pose.Location===0?'正常':'未就绪'}<p class="help">X ${fmt(S.pose.PosX,2)} · Y ${fmt(S.pose.PosY,2)} · Yaw ${fmt(S.pose.Yaw,2)}</p>`);html('host-list',Object.entries(d.CPU||{}).map(([n,v])=>kv(n,`${fmt(v.Temperature)} °C`)).join('')||empty('尚无主机状态','等待设备回包'));text('sensor-udp',demo?'演示数据':S.online?'已连接':'未连接');text('sensor-sdk',demo?'演示数据':S.sdk.connected?'已连接':'未连接');}if(page==='vision'){const p=S.ppe;text('ppe-state',p.enabled?'识别中':p.model_loaded?'模型已加载':'未启动');text('ppe-camera-status',p.cameras?Object.entries(p.cameras).map(([camera,state])=>
 (camera==='front'?'前置':'后置')+' '+(state.error||(!state.enabled?'未启动':state.fresh?'识别中':'等待画面'))).join(' · '):'');text('ppe-ms',fmt(p.last_infer_ms)+' ms');text('ppe-count',p.det_count??'—');text('ppe-conf',p.conf??'—');text('ppe-error',p.error||'');html('ppe-events',(p.events||[]).map(e=>`<div class="fault-item"><h3><span class="pill red">${e.camera==='front'?'前置':e.camera==='rear'?'后置':'YOLO'}</span>${esc(e.cn||e.type||'安全告警')}</h3><p>${esc(e.time||e.t||'')} · ${esc(e.conf??'')}</p></div>`).join('')||empty('暂无识别告警',demo?'连接相机和模型后可开始识别。':'检测违规持续达到阈值后，告警会显示在这里。','vision'));}if(page==='diagnostics'){html('active-faults',S.faults.length?S.faults.map(f=>alert(`<strong>${esc(f.hex)} · ${esc(f.title)}</strong> ${esc(f.affected.join(' / '))}<br>${esc(f.hint)}`,f.level==='error'?'danger':'')).join(''):alert(S.mode==='demo'?'演示设备当前没有激活故障。':'当前回包未显示激活故障；仍需结合连接状态与数据时效。','success'));html('fault-history',S.events.slice(0,20).map(f=>`<div class="fault-item"><h3>${esc(f.hex)} · ${esc(f.title)}</h3><p>${new Date(f.at*1000).toLocaleString('zh-CN',{hour12:false})} · ${esc(f.affected.join(' / '))}</p></div>`).join(''));}if(page==='settings')html('capability-list',[['日常运动、步态、灯光','motion',S.online?'已就绪':'等待连接'],['导航与充电','navigation',demo?'演示可用':'UDP 已实现 / 需实机验证'],['关节与单腿控制','joints',demo?'演示可用':S.sdk.connected?'SDK 已连接':'需要 SDK 代理'],['建图与地图管理','maps',demo?'本地导入可用':S.config.nos?'NOS 已配置':'需要 NOS 代理'],['训练、评估、导出','training',demo?'合成曲线演示':S.config.train?'工作站已配置':'需要训练代理'],['相机与 YOLO','vision',S.ppe.enabled?'检测中':'保留原检测器 / 按需启用'],['错误码与原始协议','diagnostics','已实现']].map(([n,ic,s])=>`<div class="capability-row">${icon(ic)}${n}<span class="pill ${s.includes('需要')?'gray':''}">${s}</span></div>`).join(''));}
let taskHistoryPage=0;
function renderTaskHistory(){
 const table=$('#task-history');if(!table)return;
 const history=(S.task_history||[]).slice().reverse(),size=5;
 const last=Math.max(0,Math.ceil(history.length/size)-1);
 taskHistoryPage=Math.min(last,Math.max(0,taskHistoryPage));
 const start=taskHistoryPage*size;
 const rows=history.slice(start,start+size).map(task=>`<tr><td>${esc(task.route?.name)}${patrolHistory(task)}</td>
  <td>${task.completed}/${task.route?.points?.length??'—'}</td><td>${statusDetail(task.status)||statusText(task.status)}</td>
  <td class="mono">${new Date(task.started*1000).toLocaleString('zh-CN',{hour12:false})}</td></tr>`).join('');
 html('task-history',rows||'<tr><td colspan="4">尚无任务记录</td></tr>');
 $('#task-history-pagination').hidden=history.length<=size;
 text('task-history-range',`第 ${start+1}–${Math.min(start+size,history.length)} 条 · 共 ${history.length} 条`);
 $('[data-ui="task-history-prev"]').disabled=taskHistoryPage===0;
 $('[data-ui="task-history-next"]').disabled=taskHistoryPage===last;
}
function patrolHistory(task){
 const results=task.station_results||[];
 const labels=results.map(row=>'航点 '+(row.index+1)+' '+(row.error?'采集失败':Number.isFinite(row.people)?row.people+' 人':'设备读数'));
 for(const row of task.collection||[]){
  const title=S.task_collectors?.find(type=>type.kind===row.spec?.kind)?.title||'沿途采集';
  labels.push(title+' '+row.samples+' 条'+(row.peak_people!=null?' · 峰值 '+row.peak_people+' 人':''));
 }
 const summary=labels.length?'<small class="help">'+esc(labels.join(' · '))+'</small>':'';
 const report=results.length||task.waypoint_reports?.length||task.plan?.waypoint_reports?.length
  ?`<button type="button" class="btn small" data-patrol-results="${esc(task.started)}">查看作业详情</button>`:'';
 return summary+report+(typeof collectionDownloadButton==='function'?collectionDownloadButton(task):'');
}
function logs(rows){return rows.map(l=>`<div class="log-row"><time>${esc(l.t)}</time><span>${esc(l.text)}</span></div>`).join('')||empty('暂无记录','操作记录将在这里显示。','clock');}
function renderJointSliders(){const armed=(typeof session!=='undefined'&&!!session)&&!!S?.sdk?.armed,js=S.joints.filter(j=>j.leg===selectedLeg);html('joint-sliders',js.map(j=>{const wheel=j.part==='Wheel',value=wheel?0:j.position??0;return `<div class="joint-control"><div class="joint-title"><span>${j.part}<small>${['侧摆','髋关节','膝关节','足轮'][j.index%4]}</small></span><span class="pill gray">${wheel?'速度':'位置'}</span></div><div class="joint-adjust"><input aria-label="${j.leg} ${j.part} 目标值" class="range joint-range" data-index="${j.index}" type="range" min="${wheel?-2:j.minimum}" max="${wheel?2:j.maximum}" step="0.01" value="${value}"><input aria-label="${j.leg} ${j.part} 数值" class="joint-number" data-index="${j.index}" type="number" min="${wheel?-2:j.minimum}" max="${wheel?2:j.maximum}" step="0.01" value="${fmt(value,2)}"><button class="btn small" data-joint-apply="${j.index}"${armed?'':' disabled'}>执行</button></div><div class="joint-readout"><span id="joint-feedback-${j.index}">实测 ${fmt(j.position,3)} rad</span><span>${wheel?'rad/s':'rad'}</span></div></div>`;}).join(''));}
function renderPoses(){const armed=(typeof session!=='undefined'&&!!session)&&!!S?.sdk?.armed;html('pose-list',S.poses.map(p=>`<div class="route-row"><div><strong>${esc(p.name)}</strong><small>已保存 16 个关节角度</small></div><div><button class="btn small" data-pose-preview="${esc(p.id)}">预览</button><button class="btn small" data-pose-apply="${esc(p.id)}"${armed?'':' disabled'}>执行</button></div></div>`).join('')||empty('还没有保存姿态','调整关节后，保存当前反馈以便复用。','joints'));}
function renderRoutes(){html('route-list',S.routes.filter(r=>S.maps.some(m=>m.id===r.map_id)).map(r=>`<div class="route-row"><div><strong>${esc(r.name)}</strong><small>${r.points.length} 个航点 · ${esc(S.maps.find(m=>m.id===r.map_id)?.name||'未知地图')}</small></div><div><button class="btn small" data-route-load="${esc(r.id)}">编辑</button><button class="btn small" data-route-run="${esc(r.id)}">执行</button><button class="btn small ghost" data-route-delete="${esc(r.id)}" aria-label="删除路线">×</button></div></div>`).join('')||empty('创建第一条巡检路线','点击地图添加航点，再保存路线。','navigation'));}
function renderPoints(){text('point-count',points.length+' 个点');html('waypoints',points.map((p,i)=>`<div class="waypoint"><span class="point-number">${i+1}</span><input aria-label="航点 ${i+1} X" data-point="${i}" data-key="x" value="${fmt(p.x,2)}" type="number" step="0.1"><input aria-label="航点 ${i+1} Y" data-point="${i}" data-key="y" value="${fmt(p.y,2)}" type="number" step="0.1"><input aria-label="航点 ${i+1} yaw" data-point="${i}" data-key="yaw" value="${fmt(p.yaw,2)}" type="number" step="0.1"><select aria-label="航点类型" data-point="${i}" data-key="type"><option value="1" ${p.type===1?'selected':''}>任务</option><option value="0" ${p.type===0?'selected':''}>过渡</option><option value="3" ${p.type===3?'selected':''}>充电</option></select><button class="icon-button" data-remove-point="${i}" aria-label="删除航点">×</button></div>`).join(''));if(page==='motion'&&typeof refreshNavActions==='function')refreshNavActions();drawMap();}
function drawMap(){const svg=$('#nav-map'),m=selectedMap();if(!svg||!m)return;const xy=p=>[(p.x-m.origin[0])/m.resolution,m.height-(p.y-m.origin[1])/m.resolution];const list=points.map(xy);let content=`<polyline points="${list.map(p=>p.join(',')).join(' ')}" fill="none" stroke="#009d7b" stroke-width="1.15" stroke-dasharray="3 2"/>`;for(let i=0;i<list.length;i++){const[x,y]=list[i];content+=`<circle cx="${x}" cy="${y}" r="4.7" fill="white" stroke="#009d7b" stroke-width="1.1"/><text x="${x}" y="${y+1.5}" text-anchor="middle" font-size="4.5" font-family="sans-serif" fill="#008c70">${i+1}</text>`;}const pp=!robotReporting()?{pose:null,message:'等待最新定位'}:typeof mapPosePresentation==='function'?mapPosePresentation(S):{pose:S.pose.Location===0||S.mode==='demo'?S.pose:null,message:'定位未就绪'},pv=pp.pose;if(pv&&pv.PosX!=null&&(S.mode==='demo'?m.demo:m.verified_for_robot)){const[x,y]=xy({x:pv.PosX,y:pv.PosY});content+=`<g transform="translate(${x},${y}) rotate(${-pv.Yaw*180/Math.PI})"><circle r="9" fill="#199f8420"/><circle r="4.5" fill="#008b73" stroke="white" stroke-width="1.2"/><path d="M2.5 -2.5L7 0 2.5 2.5" fill="white"/></g>`;}html('map-overlay',content);text('map-robot-pos',pv?`X ${fmt(pv.PosX,2)} · Y ${fmt(pv.PosY,2)}${pp.warning?' · '+pp.message:''}`:pp.message||'定位未就绪，当前位置不可用');const w=m.width/mapZoom,h=m.height/mapZoom;svg.setAttribute('viewBox',`${(m.width-w)/2} ${(m.height-h)/2} ${w} ${h}`);}
function chart(id,values,color='#009879'){const c=document.getElementById(id);if(!c)return;const w=c.clientWidth,h=c.clientHeight;if(!w||!h)return;const dpr=Math.min(devicePixelRatio,2);c.width=w*dpr;c.height=h*dpr;const ctx=c.getContext('2d');ctx.scale(dpr,dpr);const left=34,right=18,top=20,bottom=24;const vals=values.filter(Number.isFinite);let min=vals.length?Math.min(...vals):0,max=vals.length?Math.max(...vals):1;if(max-min<1){min-=.5;max+=.5;}const pad=(max-min)*.15;min-=pad;max+=pad;ctx.font='12px monospace';ctx.fillStyle='#9eaeb5';for(let i=0;i<4;i++){const y=top+(h-top-bottom)*i/3;ctx.strokeStyle='#edf2f4';ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(w-right,y);ctx.stroke();ctx.fillText((max-(max-min)*i/3).toFixed(1),3,y+3);}if(vals.length<2){ctx.fillText('等待指标数据',w/2-33,h/2);return;}const coords=vals.map((v,i)=>[left+(w-left-right)*i/(vals.length-1),h-bottom-(v-min)/(max-min)*(h-top-bottom)]);ctx.beginPath();coords.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.strokeStyle=color;ctx.lineWidth=1.8;ctx.stroke();ctx.lineTo(w-right,h-bottom);ctx.lineTo(left,h-bottom);ctx.closePath();const grad=ctx.createLinearGradient(0,top,0,h-bottom);grad.addColorStop(0,color+'24');grad.addColorStop(1,color+'00');ctx.fillStyle=grad;ctx.fill();}
async function fetchTraining(){if(trainBusy)return;trainBusy=true;try{trainState=await api('/api/train/status',undefined,true);updateTraining();}catch(e){text('train-logs','训练代理未连接。请在连接设置中配置 NVIDIA 工作站代理。');}finally{trainBusy=false;}}
function updateTraining(){
 const start=$('#training-form [type="submit"]');
 if(start)start.disabled=(S.mode!=='demo'&&!S.config?.train)||trainState.jobs.some(job=>['running','stopping'].includes(job.status));
 const j=trainState.jobs[0],stopButton=document.querySelector('[data-ui="train-stop"]');if(stopButton)stopButton.disabled=!trainState.jobs.some(job=>job.status==='running');text('train-reward',fmt(j?.reward,3));text('train-status',j?(j.status==='stopping'?'正在停止':j.status==='failed'?'训练失败':statusText(j.status)):'未启动');text('train-iteration','Iteration '+(j?.iteration??'—')+' / '+(j?.config?.iterations??'—'));if(j)text('train-logs',j.logs.join('\n'));chart('reward-chart',j?.metrics?.map(m=>m.reward)||[]);html('train-jobs',trainState.jobs.map(j=>`<div class="route-row"><div><strong>${esc(j.config.kind)} / M20 ${esc(j.config.task)}</strong><small>${esc(j.id)} · ${new Date(j.started*1000).toLocaleTimeString('zh-CN',{hour12:false})} · ${j.demo?'合成数据演示':'工作站进程'}</small></div><span class="pill ${j.status==='failed'?'red':''}">${j.status==='stopping'?'正在停止':j.status==='failed'?'训练失败':statusText(j.status)}</span></div>`).join('')||empty('尚未创建训练任务','先预览配置，再启动任务。','training'));}
function trainConfig(){return{kind:$('#train-kind').value,task:$('#train-task').value,envs:+$('#train-envs').value,seed:+$('#train-seed').value,iterations:+$('#train-iterations').value,checkpoint:$('#train-checkpoint').value};}
function renderCatalog(){const q=faultSearch.trim().toLowerCase(),results=catalog.filter(f=>!q||(f.hex+' '+f.code+' '+f.title+' '+f.group).toLowerCase().includes(q));text('catalog-count',results.length+' 项');html('error-catalog',results.slice(0,100).map(f=>`<div class="fault-item"><h3><span class="mono">${esc(f.hex)}</span><span>${esc(f.title)}</span></h3><p>${esc(f.group)} · 十进制 ${f.code}<br>${esc(f.hint)}</p></div>`).join('')||empty('没有匹配的错误码','试试十六进制、十进制或中文关键词。','diagnostics'));}
async function saveRoute(){const result=await api('/api/route/save',{id:routeId,name:$('#route-name')?.value||'新巡检路线',map_id:mapId,points});routeId=result.route.id;await fetchState();return result.route;}
function preview(values){viewer?.preview(values);$('#preview-badge')?.removeAttribute('hidden');viewer?.update(S.joints,selectedLeg);}
async function previewLeg(){const r=await api('/api/joints/preview',{leg:selectedLeg,height:+$('#leg-height').value/100});preview(r.positions);}
async function jointOp(op,extra={}){const res=await api('/api/joints/'+op,{session,duration:+($('#joint-duration')?.value||2),...extra});if(op!=='lease')toast(S.mode==='demo'?'演示关节动作已提交':'SDK 动作已接受，请观察反馈');return res;}
function connectionModal(){modal('连接 M20 Pro',`<p>当前为${modeName()}。实机请确认控制电脑与 AOS 位于可访问的网络。</p>${select('运行模式','dialog-connect-mode',[['demo','本地演示'],['live','实机 UDP']])}${field('AOS IP','dialog-ip',S.ip||'10.21.31.103')}${field('UDP 端口','dialog-port',30000,'number')}`,[{label:'应用连接',ui:'apply-dialog-connect'}]);$('#dialog-connect-mode').value=S.mode;}
function readFileBase64(file){return new Promise((resolve,reject)=>{const f=new FileReader();f.onload=()=>resolve(f.result.split(',')[1]);f.onerror=reject;f.readAsDataURL(file);});}
function exportJSON(value,name){const blob=new Blob([JSON.stringify(value,null,2)],{type:'application/json'}),url=URL.createObjectURL(blob),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),2000);}
const velocityClientId=Array.from(crypto.getRandomValues(new Uint32Array(4)),n=>n.toString(16).padStart(8,'0')).join('');
let velocitySeq=0,moving=[0,0,0],motionTimer=null,keys=new Set(),motionRun=0,motionPointer=null;
function velocityPayload([forward,side,yaw]){
 return {forward,side,yaw,velocity_client_id:velocityClientId,velocity_seq:++velocitySeq,
  server_instance:S?.server_instance,connection_generation:S?.connection_generation};
}
function sendMotion(){
 if(document.hidden||deviceRequirement('manual')){stopMotion();return;}
 const run=motionRun;
 api('/api/velocity',velocityPayload(moving),true).catch(e=>{
  if(run!==motionRun)return;
  stopMotion();toast(e.message,true);
 });
}
function startMotion(v){
 if(document.hidden||deviceRequirement('manual')){stopMotion();return;}
 const speed=+($('#motion-speed')?.value||.5);
 moving=v.map(n=>n*speed);
 if(!motionTimer){motionRun++;motionTimer=setInterval(sendMotion,100);sendMotion();}
}
function stopMotion(){
 motionPointer=null;keys.clear();motionRun++;
 if(motionTimer){
  clearInterval(motionTimer);motionTimer=null;moving=[0,0,0];
  api('/api/velocity',velocityPayload(moving),true).catch(()=>{});
 }
 if(typeof sdkVelocityStop==='function')sdkVelocityStop();
 $$('.pressed').forEach(e=>e.classList.remove('pressed'));
}
const ui={
 'modal-close':()=>$('#modal').close(), 'goto-motion':()=>navigate('motion'),'goto-autonomy':()=>navigate('autonomy'),'goto-tasks':()=>navigate('tasks'),'goto-navigation':()=>navigate('motion'),
 'goto-settings':()=>navigate('settings'),'goto-sdk':()=>navigate('sdk'),'goto-maps':()=>navigate('maps'),
 'focus-map-select':()=>$('#map-select')?.focus(),
 'connect-modal':connectionModal,'apply-dialog-connect':async()=>{await api('/api/connect',{mode:$('#dialog-connect-mode').value,ip:$('#dialog-ip').value,port:+$('#dialog-port').value});session=null;$('#modal').close();await fetchState();toast('连接配置已应用');},
 'reset-view':()=>viewer?.reset(),'clear-preview':()=>{viewer?.preview(null);$('#preview-badge')?.setAttribute('hidden','');},
 'joint-arm':async()=>{const r=await api('/api/joints/arm',{rig_confirmed:$('#rig-confirmed').checked});session=r.session;toast('关节控制会话已开启');await fetchState();},
 'joint-stop':async()=>{await api('/api/joints/stop',{});session=null;ui['clear-preview']();toast('已发送关节停止请求');await fetchState();},
 'save-pose':()=>modal('保存当前姿态',field('姿态名称','pose-name','新姿态'),[{label:'保存反馈姿态',ui:'confirm-save-pose'}]),
 'confirm-save-pose':async()=>{await api('/api/pose/save',{name:$('#pose-name').value});$('#modal').close();await fetchState();toast('姿态已保存');},
 'preview-leg':()=>previewLeg(),'lift-leg':async()=>{await jointOp('leg',{leg:selectedLeg,height:+$('#leg-height').value/100});ui['clear-preview']();},'lower-leg':()=>jointOp('lower'),
 'save-route':async()=>{await saveRoute();toast('路线已保存');},'start-nav':async()=>{await api('/api/nav/start',{route:{name:$('#route-name')?.value||'临时巡检',map_id:mapId,points,options:routeOptions()}});await fetchState();},
 'task-history-prev':()=>{taskHistoryPage--;renderTaskHistory();},'task-history-next':()=>{taskHistoryPage++;renderTaskHistory();},
 'pause-nav':()=>api('/api/nav/pause',{}),'resume-nav':()=>{const issue=deviceRequirement();if(issue)throw Error(issue.title);return api('/api/nav/resume',{});},'cancel-nav':()=>api('/api/nav/cancel',{}),
 'clear-points':()=>{points=[];renderPoints();},'map-waypoint':()=>{mapTool='waypoint';toast('点击地图添加航点');},'map-pose':()=>{if(page!=='maps')navigate('maps');mapTool='pose';for(const id of ['map-file-tools','grid-tools']){const el=$('#'+id);if(el)el.open=true;}const target=$('#grid-tools');target?.scrollIntoView({behavior:'smooth',block:'start'});target?.querySelector('summary')?.focus({preventScroll:true});toast('点击地图填写初始位置，再确认朝向并提交');},
 'map-zoom-in':()=>{mapZoom=Math.min(4,mapZoom*1.3);drawMap();},'map-zoom-out':()=>{mapZoom=Math.max(.6,mapZoom/1.3);drawMap();},'map-fit':()=>{mapZoom=1;drawMap();},
 'localize':async()=>{const source=navigationMapScope(),target=mapId;const q={PosX:+$('#loc-x').value,PosY:+$('#loc-y').value,PosZ:+$('#loc-z').value,Yaw:+$('#loc-yaw').value};modal('确认定位初始化',`<p>将机器人在地图中的位置设为 X=${q.PosX} m、Y=${q.PosY} m、Yaw=${q.Yaw} rad。请确认这些数值与真实位置一致。</p>`,[{label:'确认发送',ui:'confirm-localize'}]);ui['confirm-localize']=async()=>{if(!robotReporting()||source!==navigationMapScope()||target!==mapId)throw Error('连接或地图已变化，请重新核对定位');await api('/api/localize',q);$('#modal').close();toast('定位请求已发送，请等待状态收敛');};},
 'charge-in':()=>confirmAction('开始进桩','机器人需已位于充电桩前，确认充电装置可用。','/api/charge',{charge:1}),
 'charge-out':()=>confirmAction('正常退桩','确认退桩路径可用。','/api/charge',{charge:0}),
 'sleep':()=>api('/api/sleep',{sleep:true}),'wake':()=>api('/api/sleep',{sleep:false}),
 'maintenance-modal':()=>maintenanceModal(),
 'raw-data':()=>modal('原始协议与 SDK 数据',`<pre class="pre">${esc(JSON.stringify({raw:S.raw,sdk:S.sdk,pose:S.pose},null,2))}</pre>`),
 'export':async()=>exportJSON(await api('/api/export'),'m20-diagnostics-'+new Date().toISOString().slice(0,10)+'.json'),
 'train-preview':async()=>{const r=await api('/api/train/preview',trainConfig());modal('训练命令预览',`<p>执行目录：${esc(r.root)}<br>运行环境：${esc(r.mode)}。</p><pre class="pre">${esc(r.command)}</pre>`);},
 'train-refresh':fetchTraining,'train-stop':async()=>{const j=trainState.jobs.find(j=>j.status==='running');if(!j)throw Error('没有运行中的训练任务');await api('/api/train/stop',{id:j.id});toast('已请求停止训练任务');await fetchTraining();},
 'checkpoints':async()=>{const r=await api('/api/train/checkpoints');modal('训练检查点',r.checkpoints.length?`<pre class="pre">${esc(r.checkpoints.map(p=>p.path+'  '+(p.size/1024/1024).toFixed(1)+' MB').join('\n'))}</pre>`:'<p>当前训练工程内没有找到 model_*.pt 文件。演示任务不生成有效策略。</p>');},
 'sync-map':async()=>{const r=await api('/api/maps/sync',{});mapId=r.map.id;await fetchState();render();toast('已同步并核对 NOS 活动地图');},
 'nos-status':()=>nosAction(null), 'nos-logs':async()=>{const r=await api('/api/nos/logs');modal('NOS 服务日志',`<pre class="pre">${esc(r.output)}</pre>`);}, 'mapping-start':()=>nosAction('mapping'),'mapping-stop':()=>nosAction('stop_mapping'),'mapping-pack':()=>nosAction('pack'),
 'mapping-apply':()=>confirmAction('应用地图','此操作会切换 NOS 活动地图并重启定位服务。请先停止导航。','/api/nos/action',{action:'apply',name:$('#nos-apply-name').value}),
 'ppe-start':async()=>{
  const choice=$('#ppe-camera').value;
  const result=await api('/api/ppe/start',{camera:choice});
  toast(result.message||'已请求启动识别');await fetchState();
  for(const camera of choice==='both'?['front','rear']:[choice])cameraOpen(camera);
 },
 'ppe-stop':async()=>{await api('/api/ppe/stop',{});toast('YOLO 检测已停止');},
 'inject-fault':async()=>{await api('/api/faults/inject',{code:+$('#inject-code').value,component:+$('#inject-component').value});await fetchState();toast('已注入演示故障');},
 'clear-demo':async()=>{await api('/api/faults/clear-demo',{});await fetchState();},
 'motion-stop':()=>{stopMotion();return api('/api/cmd',{action:'stop'});}
};
function maintenanceModal(){modal('设备维护',`<div class="segmented"><button data-ui="maint-led" class="active">自定义灯语</button><button data-ui="maint-sleep">自动休眠</button><button data-ui="maint-time">时间同步</button></div><div id="maintenance-body" class="section-gap"></div>`);ui['maint-led']();}
ui['maint-led']=()=>{html('maintenance-body',select('灯光模式','led-type',[[0,'常亮'],[1,'填充流水'],[2,'移动流水'],[4,'呼吸'],[5,'闪烁']])+`<div class="form-grid">${select('头灯颜色','led-front',[[2,'绿色'],[1,'白色'],[3,'蓝色'],[0,'黑色']])}${select('尾灯颜色','led-rear',[[2,'绿色'],[1,'白色'],[3,'蓝色'],[0,'黑色']])}</div>`+field('变化周期 / s','led-cycle',2,'number')+btn('应用灯语','apply-led','primary')+btn('恢复默认灯语','default-led'));};
ui['apply-led']=()=>api('/api/maintenance',{action:'led',type:+$('#led-type').value,front:+$('#led-front').value,rear:+$('#led-rear').value,cycle:+$('#led-cycle').value}).then(()=>toast('灯语请求已发送'));
ui['default-led']=()=>api('/api/maintenance',{action:'led',enabled:false}).then(()=>toast('已发送恢复默认灯语请求'));
ui['maint-sleep']=()=>html('maintenance-body',field('自动休眠等待 / 分钟（5–30）','sleep-minutes',5,'number')+btn('启用自动休眠','auto-sleep-on','primary')+btn('关闭自动休眠','auto-sleep-off'));
ui['auto-sleep-on']=()=>api('/api/sleep',{auto:true,minutes:+$('#sleep-minutes').value}).then(()=>toast('自动休眠配置已发送'));
ui['auto-sleep-off']=()=>api('/api/sleep',{auto:false}).then(()=>toast('禁用自动休眠请求已发送'));
ui['maint-time']=()=>html('maintenance-body',field('GPS 同步间隔 / 小时','gps-interval',12,'number')+btn('启用 GPS 同步','gps-time-on','primary')+btn('禁用 GPS 同步','gps-time-off')+'<div class="divider"></div>'+field('外部时间 / 机器人当地时间','external-time',new Date().toLocaleString('sv-SE',{timeZone:'Asia/Shanghai',hour12:false}))+btn('同步外部时间','set-time'));
ui['gps-time-on']=()=>api('/api/maintenance',{action:'gps-time',enabled:true,interval:+$('#gps-interval').value}).then(()=>toast('GPS 时间同步请求已发送'));
ui['gps-time-off']=()=>api('/api/maintenance',{action:'gps-time',enabled:false}).then(()=>toast('禁用 GPS 同步请求已发送'));
ui['set-time']=()=>confirmAction('同步机器人系统时间','会影响整机时间与日志时间戳。请确认所有运动与数据采集已停止。','/api/maintenance',{action:'external-time',time:$('#external-time').value});
function confirmAction(title,body,path,data){modal(title,`<p>${esc(body)}</p>`,[{label:'确认执行',ui:'confirm-generic'}]);ui['confirm-generic']=async()=>{const r=await api(path,data);$('#modal').close();toast(r.message||'请求已提交，请核对状态反馈');await fetchState();};}
async function runRoute(id){const options={id,nav_mode:+($('#nav-mode')?.value||0),speed:+($('#nav-speed')?.value||1),gait:$('#nav-gait')?.value||'flat',manner:+($('#nav-manner')?.value||0)};await api('/api/nav/start',options);toast(S.mode==='demo'?'演示巡检任务已开始':'路线已提交');await fetchState();}
async function nosAction(action){text('nos-output','正在请求 NOS…');try{const r=action?await api('/api/nos/action',{action,name:$('#nos-map-name').value}):await api('/api/nos/status');text('nos-output',JSON.stringify(r,null,2));}catch(e){text('nos-output',e.message);}}
function ppeCameraActive(camera){
 return S.ppe.cameras?.[camera]?.enabled??(S.ppe.enabled&&S.ppe.camera===camera);
}
function cameraOpen(cam){if(S.mode==='demo'){toast('当前为演示模式，没有实机视频流',true);return;}const image=$('#camera-'+cam),over=$('#ppe-overlay')?.checked&&ppeCameraActive(cam);image.hidden=false;image.alt=cam==='front'?'前置相机实时画面':'后置相机实时画面';image.onerror=()=>{$('#placeholder-'+cam).hidden=false;image.hidden=true;toast('视频连接失败，请检查 OpenCV、RTSP 与摄像头状态',true);};image.onload=()=>{$('#placeholder-'+cam).hidden=true;text('cam-'+cam+'-tag',over?'YOLO LIVE':'LIVE');};image.src=over?'/video/ppe?camera='+cam+'&t='+Date.now():'/video/'+cam+'?t='+Date.now();}
for(const cam of ['front','rear']){ui['camera-'+cam]=()=>cameraOpen(cam);ui['camera-close-'+cam]=()=>{const img=$('#camera-'+cam);img.removeAttribute('src');img.hidden=true;$('#placeholder-'+cam).hidden=false;text('cam-'+cam+'-tag','STANDBY');};}
document.addEventListener('click',async e=>{try{const moduleButton=e.target.closest('[data-module]');if(moduleButton){const found=modules.find(m=>m.id===moduleButton.dataset.module),target=found&&found.pages.find(k=>pages[k]);if(target){navigate(target);$('#rail-nav .active')?.focus({preventScroll:true});return;}}const nav=e.target.closest('[data-page]');if(nav){
 const tab=nav.matches('.module-tab');
 if(tab&&page===nav.dataset.page)return;
 navigate(nav.dataset.page);if(tab)$('#module-tabs [aria-selected="true"]')?.focus({preventScroll:true});return;
}const el=e.target.closest('button');if(!el||el.disabled)return;if(el.dataset.action){if(!['stop','estop'].includes(el.dataset.action)){const issue=deviceRequirement('command');if(issue&&issue.command!==el.dataset.action&&!el.dataset.action.startsWith('light_')&&(!robotReporting()||S.basic?.HES!==0||['stand','lie'].includes(el.dataset.action)))throw Error(issue.title);}stopMotion();const r=await api('/api/cmd',{action:el.dataset.action});toast(el.dataset.action==='estop'?'软急停请求已发出，请核对机身状态':r?.message||(S.mode==='demo'?'演示操作完成':'命令已发送，等待状态确认'));await fetchState();return;}if(el.dataset.ui&&ui[el.dataset.ui])return await ui[el.dataset.ui]();if(el.dataset.leg){selectedLeg=el.dataset.leg;drafts={};$$('[data-leg]').forEach(b=>b.classList.toggle('active',b.dataset.leg===selectedLeg));ui['clear-preview']();renderJointSliders();return;}if(el.dataset.jointApply!==undefined){const i=+el.dataset.jointApply,value=+($(`.joint-number[data-index="${i}"]`).value);await jointOp('set',{index:i,value});ui['clear-preview']();return;}if(el.dataset.removePoint!==undefined){points.splice(+el.dataset.removePoint,1);renderPoints();return;}if(el.dataset.routeLoad){const r=S.routes.find(r=>r.id===el.dataset.routeLoad);if(!r)throw Error('路线已变化，请重新选择');selectRouteDraft(r.map_id,r.id);if(page!=='motion')navigate('motion');else render();return;}if(el.dataset.routeRun)return await runRoute(el.dataset.routeRun);if(el.dataset.routeDelete)return confirmRouteDelete(el.dataset.routeDelete);if(el.dataset.posePreview){preview(S.poses.find(p=>p.id===el.dataset.posePreview).positions);return;}if(el.dataset.poseApply){await jointOp('pose',{positions:S.poses.find(p=>p.id===el.dataset.poseApply).positions});return;}}catch(e){if(!e.message.startsWith('代理')&&!$('.toast.error'))toast(e.message,true);}});
document.addEventListener('input',e=>{const t=e.target;if(t.id==='motion-speed')text('speed-label',fmt(t.value,2));if(t.id==='leg-height')text('leg-height-label',t.value+' cm');if(t.id==='fault-search'){faultSearch=t.value;renderCatalog();}if(t.matches('.joint-range,.joint-number')){const i=+t.dataset.index,v=+t.value;$$(`[data-index="${i}"]`).forEach(el=>{if(el!==t)el.value=v;});drafts[i]=v;const poses=S.joints.map(j=>drafts[j.index]??j.position??0);if(i%4!==3)preview(poses);}});
document.addEventListener('change',async e=>{try{const t=e.target;if(t.id==='map-select'){selectRouteDraft(t.value,null);render();}if(t.dataset.point!==undefined){points[+t.dataset.point][t.dataset.key]=+t.value;drawMap();}if(t.id==='yaml-file'&&t.files[0]){const str=await t.files[0].text(),r=str.match(/^resolution:\s*([\d.eE+-]+)/m),o=str.match(/^origin:\s*\[([^\]]+)\]/m);if(r)$('#map-res').value=r[1];if(o){const vals=o[1].split(',').map(Number);if(Math.abs(vals[2]||0)>.00001)throw Error('地图原点 yaw 需为 0');$('#map-x').value=vals[0];$('#map-y').value=vals[1];}}if(t.id==='ppe-overlay'&&S.ppe.enabled){for(const camera of ['front','rear'])if(ppeCameraActive(camera))cameraOpen(camera);}}catch(e){toast(e.message,true);}});
document.addEventListener('submit',async e=>{e.preventDefault();try{if(e.target.id==='connection-form'){await api('/api/connect',{mode:$('#connect-mode').value,ip:$('#robot-ip').value,port:+$('#robot-port').value});session=null;await fetchState();toast('连接配置已应用');}if(e.target.id==='settings-form'){await api('/api/settings',{sdk:$('#sdk-url').value,train:$('#train-url').value,nos:$('#nos-url').value});await fetchState();toast('本次连接设置已保存');}if(e.target.id==='training-form'){await api('/api/train/start',trainConfig());await fetchTraining();toast(S.mode==='demo'?'演示任务已启动，曲线为合成数据':'训练任务已提交到工作站');}if(e.target.id==='map-import-form'){const file=$('#pgm-file').files[0];if(!file)throw Error('请选择 PGM 地图');if(file.size>12e6)throw Error('地图文件不能超过 12 MB');const r=await api('/api/maps/import',{name:$('#map-name').value,pgm:await readFileBase64(file),resolution:+$('#map-res').value,origin:[+$('#map-x').value,+$('#map-y').value,0]});mapId=r.map.id;await fetchState();render();toast('地图已导入');}if(e.target.id==='auth-form'){await api('/api/auth',{token:$('#auth-token').value});$('#auth-token').value='';authPending=false;$('#modal').close();await fetchState();catalog=(await api('/api/catalog',undefined,true)).errors;}}catch(e){if(!$('.toast.error'))toast(e.message,true);}});
document.addEventListener('click',e=>{
 const tab=e.target.closest('[data-vision-tab]');if(!tab)return;
 visionTab=tab.dataset.visionTab;
 $$('[data-vision-tab]').forEach(b=>{const active=b===tab;b.classList.toggle('active',active);b.setAttribute('aria-selected',String(active));});
 $$('[data-vision-pane]').forEach(p=>{p.hidden=p.dataset.visionPane!==visionTab;});
 const cameras=document.querySelector('.camera-grid');if(cameras)cameras.hidden=visionTab!=='ppe';
 if(visionTab==='people'&&typeof paintPeople==='function')paintPeople();
 if(visionTab!=='people'&&typeof closePeoplePreview==='function')closePeoplePreview();
});
// A second finger or a camera control must not release a held direction.
// Losing the captured pointer, leaving the tab and stale telemetry still stop it.
document.addEventListener('pointerdown',e=>{
 const b=e.target.closest('[data-velocity],[data-sdk-velocity]');
 if(!b||b.disabled||e.button!==0||motionPointer!==null)return;
 const sdk=b.hasAttribute('data-sdk-velocity');
 if(sdk?!sdkMotionAllowed():deviceRequirement('manual'))return;
 e.preventDefault();
 if(keys.size)stopMotion();
 b.setPointerCapture(e.pointerId);
 motionPointer=e.pointerId;b.classList.add('pressed');
 const v=(sdk?b.dataset.sdkVelocity:b.dataset.velocity).split(',').map(Number);
 if(sdk)sdkVelocityStart(v);else startMotion(v);
});
for(const name of ['pointerup','pointercancel','lostpointercapture']){
 document.addEventListener(name,e=>{if(motionPointer===e.pointerId)stopMotion();},true);
}
document.addEventListener('click',e=>{const svg=e.target.closest('#nav-map');if(!svg||e.target.closest('.map-tools'))return;const m=selectedMap(),p=svg.createSVGPoint();p.x=e.clientX;p.y=e.clientY;const v=p.matrixTransform(svg.getScreenCTM().inverse());if(!(v.x>=0&&v.x<m.width&&v.y>0&&v.y<=m.height))return;const x=m.origin[0]+v.x*m.resolution,y=m.origin[1]+(m.height-v.y)*m.resolution;if(mapTool==='pose'){if($('#loc-x')){$('#loc-x').value=x.toFixed(2);$('#loc-y').value=y.toFixed(2);toast('初始位置已填入，请确认 Yaw 后提交');}}else{const yaw=page==='motion'?yawFromEditor($('#goal-yaw-mode').value,$('#goal-yaw').value):null;points.push({x,y,yaw,type:1});renderPoints();}});
function typingTarget(target){if(!target||typeof target.closest!=='function')return false;if(target.closest('textarea,[contenteditable="true"]'))return true;return target.tagName==='INPUT'&&['text','search','password','email','url','tel','number'].includes(target.type);}
let jointsKeyNoticeAt=0;
document.addEventListener('keydown',e=>{
 if(e.defaultPrevented||e.metaKey||e.ctrlKey||e.altKey||e.shiftKey||e.isComposing)return;
 if(e.code==='Space'&&!typingTarget(e.target)){e.preventDefault();stopMotion();api('/api/cmd',{action:'stop'}).catch(()=>{});if(session){api('/api/joints/stop',{},true).catch(()=>{});session=null;}return;}
 if(typingTarget(e.target)||$('#modal').open||e.repeat||typeof motionPointer!=='undefined'&&motionPointer!==null)return;const key=e.key.toLowerCase();if(!['w','a','s','d','q','e'].includes(key))return;e.preventDefault();
 if(page==='joints'&&session){if(!jointsKeyNoticeAt||Date.now()-jointsKeyNoticeAt>4000){jointsKeyNoticeAt=Date.now();toast('关节控制会话进行中，先结束关节控制再使用方向键');}return;}
 if(page==='sdk'?!sdkMotionAllowed():deviceRequirement('manual'))return;
 if(e.target.matches?.('input,select')&&e.target.blur)e.target.blur();keys.add(key);const v=[+keys.has('w')-+keys.has('s'),+keys.has('a')-+keys.has('d'),+keys.has('q')-+keys.has('e')];
 if(page==='sdk'&&typeof sdkVelocityStart==='function')return sdkVelocityStart(v);
 startMotion(v);});
document.addEventListener('keyup',e=>{const key=e.key.toLowerCase();if(!keys.has(key))return;keys.delete(key);const v=[+keys.has('w')-+keys.has('s'),+keys.has('a')-+keys.has('d'),+keys.has('q')-+keys.has('e')];if(page==='sdk'&&typeof sdkVelocityStop==='function'){if(!keys.size)sdkVelocityStop();else sdkVelocityStart(v);return;}if(!keys.size)return stopMotion();startMotion(v);});
function blurStop(){stopMotion();if(session){api('/api/joints/stop',{},true).catch(()=>{});session=null;}}
window.addEventListener('blur',blurStop);document.addEventListener('visibilitychange',()=>{if(document.hidden)blurStop();});
window.addEventListener('pagehide',blurStop);
window.addEventListener('beforeunload',()=>{
 const stop=(path,payload)=>navigator.sendBeacon(path,new Blob([JSON.stringify(payload)],{type:'application/json'}));
 if(session)stop('/api/joints/stop',{});
 if(motionTimer)stop('/api/velocity',velocityPayload([0,0,0]));
 if(typeof sdkMotionTimer!=='undefined'&&sdkMotionTimer)stop('/api/sdk/policy/velocity',velocityPayload([0,0,0]));
});
window.addEventListener('hashchange',()=>{const p=canonicalPage(location.hash.slice(1)||'overview');if(location.hash==='#navigation')history.replaceState(history.state,'','#motion');if(pages[p]&&p!==page)navigate(p);});
window.addEventListener('resize',()=>{if(S)update();updateTraining();});
setInterval(()=>{text('live-clock',new Date().toLocaleString('zh-CN',{timeZone:'Asia/Shanghai',hour12:false}));},1000);
setInterval(()=>{if(!document.hidden)fetchState();},500);
setInterval(()=>{if(page==='training'&&!document.hidden)fetchTraining();},1500);
setInterval(()=>{
 const current=session;
 if(page==='joints'&&current&&!document.hidden&&robotReporting())api('/api/joints/lease',{session:current},true).catch(()=>{if(session===current)session=null;});
},200);
document.addEventListener('DOMContentLoaded',async()=>{try{const auth=await api('/api/auth');if(auth.required&&!auth.authenticated){modal('登录机器人操作平台',`<form id="auth-form">${field('平台访问口令','auth-token','','password')}<button class="btn primary wide" type="submit">登录</button></form>`);return;}else{authPending=false;await fetchState();}const cat=await api('/api/catalog',undefined,true);catalog=cat.errors;if(page==='diagnostics')renderCatalog();}catch(e){toast('无法连接平台服务，请检查启动终端。',true);}});

// Always show the outcome of the asynchronous sequence, not only acceptance.
const greetingOriginalUpdate=update;
function greetingStatusText(g){if(!g)return '';if(g.state==='lighting')return '灯语进行中'+(g.demo?' · 演示':'');if(g.state==='motion')return (g.motion==='nod'?'点头':'起伏')+'进行中'+(g.demo?' · 演示':'');if(g.state==='completed')return '问候已结束';if(g.state==='idle')return '站稳后选择动作';return g.message||'问候已停止';}
update=function(...args){greetingOriginalUpdate.apply(this,args);if(S?.greeting)text('greeting-status',greetingStatusText(S.greeting));};
