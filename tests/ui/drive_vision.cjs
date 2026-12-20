// Playwright regression for isolated --demo servers only. All writes and
// camera requests are intercepted here, including the synthetic motion data.
const assert=require('node:assert/strict');
const path=require('node:path');
const fs=require('node:fs/promises');

module.exports=async function checkDriveVision(browser,port,opts={}){
 assert.ok(Number.isInteger(port)&&port>0&&port<=65535);
 const base='http://127.0.0.1:'+port;
 const context=await browser.newContext({viewport:{width:1149,height:612},serviceWorkers:'block',locale:'zh-CN',reducedMotion:'reduce'});
 const capture=opts.capture||async function(){};
 try{
  const initial=await context.request.get(base+'/api/platform',{maxRedirects:0});
  const demo=await initial.json();
  assert.ok(demo.demo_workspace&&demo.mode==='demo');
  const sample=await fs.readFile(path.join(__dirname,'../../models/samples/persons.jpg'));
  const posts=[],errors=[],frames={front:0,rear:0,ppe:0,count:0};
  const disabled={enabled:false,fresh:false};
  let rev=0,offline=false,age='0.01',seq=0,delay=0;
  let ppe={...disabled},counts={...disabled,camera:'front',conf:.35},nav=demo.nav;
  const p=await context.newPage();
  p.setDefaultTimeout(15000);
  p.on('pageerror',err=>errors.push(err.message));
  const feed={fresh:true,width:810,height:1080,perception_ready:true};
  const snapshot=()=>({...demo,mode:'live',online:!offline,basic_age_s:offline?null:0,
   basic:{...demo.basic,HES:0,MotionState:17,ControlUsageMode:0,Sleep:0},
   pose:{...demo.pose,Location:0},sdk:{...demo.sdk,armed:false,vendor_running:false},sdk_mode:'normal',
   device:{},cameras:{front:feed,rear:feed,available:true},nav,ppe,people_counts:counts,revision:rev});
  const setPPE=camera=>{
   const byCam=cam=>[cam,'both'].includes(camera)?{enabled:true,fresh:true,det_count:8,
    counts:{Hardhat:0,'NO-Hardhat':2}}:disabled;
   ppe={enabled:true,camera,fresh:true,counts:{Hardhat:0,'NO-Hardhat':2},cameras:{front:byCam('front'),rear:byCam('rear')}};
  };
  await context.route('**/*',async route=>{
   const req=route.request(),u=new URL(req.url()),key=u.pathname;
   if(u.origin!==base)return route.abort();
   if(req.method()!=='GET'){
    const data=req.postDataJSON()||{};posts.push({key,data});
    if(key==='/api/ppe/start')setPPE(data.camera);
    if(key==='/api/ppe/stop')ppe={...disabled};
    if(key==='/api/people'){
     if(data.action==='start')counts={...counts,enabled:true,paused:false,fresh:true,camera:data.camera,current:3,peak:3,session_started:1};
     if(data.action==='stop')counts={...counts,enabled:false,fresh:false,current:null};
     if(data.action==='pause')counts={...counts,paused:true,fresh:false,current:null};
     if(data.action==='resume')counts={...counts,paused:false,fresh:true,current:3};
    }
    if(key==='/api/nav/plan')return route.fulfill({json:{ok:true,plan_id:'preview',points:[],path:[],goal:data,plan_on_start:true}});
    return route.fulfill({json:{ok:true}});
   }
   if(key==='/api/platform')return route.fulfill({json:snapshot()});
   if(key==='/api/network/signal')return route.fulfill({json:{ok:true,source:'robot_aos',status:'wifi',rssi_dbm:-48}});
   if(key==='/api/nav/resident/capabilities')return route.fulfill({json:{ok:true,available:false}});
   if(['/api/camera/frame','/api/ppe/frame','/api/people/frame'].includes(key)){
    const source=key==='/api/people/frame'?'count':key==='/api/ppe/frame'?'ppe':u.searchParams.get('camera');
    const marked=['count','ppe'].includes(source);
    if(source==='count'&&(u.searchParams.get('camera')!==counts.camera||u.searchParams.get('session_started')!==String(counts.session_started)))errors.push('wrong counter source');
    frames[source]++;
    await new Promise(r=>setTimeout(r,marked?delay+45:115));
    return route.fulfill({contentType:'image/jpeg',headers:{'X-Frame-Sequence':String(++seq),'X-Frame-Age':marked?age:'0.02'},
     body:marked&&opts[source]?opts[source]:sample});
   }
   return route.continue();
  });
  const ui=id=>p.locator('[data-ui="'+id+'"]');
  const next=async()=>{await p.waitForFunction(r=>S.revision===r&&stateFresh(),++rev);};
  const commands=()=>posts.filter(x=>x.key==='/api/velocity').map(x=>x.data);
  await p.goto(base+'/#motion');
  await p.waitForFunction(()=>typeof S!=='undefined'&&S?.mode==='live'&&stateFresh()&&!deviceRequirement('manual')&&$('#camera-front')?.naturalWidth>0);
  await p.locator('#route-name').fill('识别操作测试');
  await p.locator('#route-name').blur();
  await p.evaluate(()=>{points.push({x:-1,y:-1,yaw:null,type:1},{x:2,y:-1,yaw:0,type:1});renderPoints()});
  const draft=await p.evaluate(()=>routePayload());
  const raw=await p.locator('#camera-front').elementHandle();
  await p.keyboard.down('w');
  await p.waitForTimeout(230);
  await ui('drive-vision').click();
  await ui('drive-ppe-start').click();
  await p.waitForSelector('[data-ui="drive-ppe-stop"]');
  await ui('drive-count-start').click();
  await p.waitForSelector('[data-ui="drive-count-pause"]');
  assert.equal(await p.evaluate(()=>location.hash),'#motion');
  assert.deepEqual(await p.evaluate(()=>routePayload()),draft);
  assert.ok(commands().length>=2);
  assert.ok(commands().every(v=>v.forward===.5),'unrelated pointer releases must not stop the held key');
  assert.equal(posts.find(x=>x.key==='/api/ppe/start').data.camera,'front');
  assert.deepEqual(posts.find(x=>x.key==='/api/people').data,{action:'start',camera:'front',conf:.35});
  await p.keyboard.up('w');await p.waitForTimeout(250);
  assert.equal(commands().at(-1).forward,0);
  assert.ok(commands().at(-1).velocity_seq>commands()[0].velocity_seq);
  assert.match(await p.locator('#drive-count-state').innerText(),/前视.*3 人/);
  const frame=p.locator('#drive-marked-frame');
  const marked=id=>p.locator('[data-marked-id="'+id+'"]');
  await marked('ppe-front').click();await frame.waitFor({state:'visible'});
  const [settings,result]=await Promise.all([p.locator('#drive-vision-panel').boundingBox(),p.locator('#drive-marked').boundingBox()]);
  assert.ok(Math.abs(settings.y-result.y)<=1&&Math.abs(settings.height-result.height)<=1);
  assert.ok(await frame.evaluate(el=>el.clientHeight>0&&el.clientWidth>0));
  assert.ok(await raw.evaluate(img=>img.isConnected&&img.naturalWidth>0&&!img.hidden&&!img.dataset.overlay));
  await capture(p,'vision-on');
  age='1.8';
  await frame.waitFor({state:'hidden',timeout:3600});
  assert.ok(await raw.isVisible());
  age='0.04';await frame.waitFor({state:'visible'});
  await marked('count-front').click();await frame.waitFor({state:'visible'});
  await ui('drive-count-pause').click();await p.waitForFunction(()=>S.people_counts.paused);
  await frame.waitFor({state:'hidden'});
  assert.doesNotMatch(await p.locator('#drive-count-state').innerText(),/3 人/);
  await ui('drive-count-pause').click();await p.waitForFunction(()=>S.people_counts.fresh);
  const before=posts.length;
  await p.locator('[data-patrol-view="rear"]').click();
  await p.waitForFunction(()=>$('#camera-rear')?.naturalWidth>0);
  assert.match(await p.locator('#drive-ppe-state').innerText(),/前视/);
  await ui('drive-vision').click();
  assert.ok(await p.locator('#drive-vision-summary').isVisible());
  assert.equal(posts.length,before,'switch or collapse cannot send control requests');
  await ui('drive-vision').click();
  await ui('drive-count-stop').click();await ui('drive-ppe-stop').click();
  await p.waitForFunction(()=>!S.people_counts.enabled&&!S.ppe.enabled);
  await p.locator('[data-patrol-view="both"]').click();
  await p.locator('#drive-count-camera').selectOption('rear');
  await ui('drive-count-start').click();await ui('drive-ppe-start').click();
  await p.waitForFunction(()=>S.people_counts.camera==='rear'&&S.people_counts.enabled&&S.ppe.camera==='both');
  await p.waitForFunction(()=>$('#camera-front')?.naturalWidth>0&&$('#camera-rear')?.naturalWidth>0);
  assert.equal(await p.locator('[data-marked-id]').count(),3);
  for(const w of [1149,741,390,320]){
   await p.setViewportSize({width:w,height:w<700?844:612});
   await p.evaluate(()=>window.scrollTo(0,0));
   await p.waitForTimeout(230);
   if(w>720){
    const [camera,controls,panel]=await Promise.all(['#patrol-live','#patrol-remote','#drive-vision-panel'].map(id=>p.locator(id).boundingBox()));
    assert.ok(Math.abs(camera.height-controls.height)<=1&&Math.abs(camera.y-controls.y)<=1);
    assert.ok(panel.y>=camera.y+camera.height&&Math.abs(panel.width-(controls.x+controls.width-camera.x))<=1);
   }
   assert.ok(await p.evaluate(()=>document.documentElement.scrollWidth===innerWidth&&
     [...document.querySelectorAll('#drive-vision-panel button,#patrol-live [data-patrol-view]')].filter(b=>!b.hidden)
      .every(b=>b.getBoundingClientRect().right<=innerWidth)));
   const controls=await p.locator('.patrol-drive .dpad').boundingBox();
   assert.ok(controls.y>0&&controls.y+controls.height<=(w<700?814:582),'controls above status bar at '+w+'px');
   await capture(p,'dual-'+w);
  }
  await p.setViewportSize({width:1149,height:612});
  delay=450;
  await marked('count-rear').click();
  nav={status:'running',route:{points:[{},{}]},completed:1,stop_executor:'desktop',execution_state:'waiting_progress',warning:'等待通路'};
  await next();
  await ui('drive-vision').click();
  await p.waitForTimeout(580);
  assert.ok(!await frame.isVisible());
  assert.ok(await ui('pause-nav').isVisible()&&await ui('cancel-nav').isVisible());
  assert.ok(!await ui('resume-nav').isVisible()&&!await ui('start-nav').isVisible());
  assert.match(await p.locator('#nav-feedback').innerText(),/1 \/ 2/);
  await ui('drive-vision').click();
  await ui('drive-ppe-stop').click();await ui('drive-count-stop').click();
  await p.waitForFunction(()=>!S.people_counts.enabled&&!S.ppe.enabled);
  assert.ok(await ui('pause-nav').isVisible());
  assert.equal(posts.filter(x=>['/api/nav/start','/api/nav/pause','/api/nav/cancel','/api/nav/resume','/api/cmd'].includes(x.key)).length,0);
  nav=demo.nav;await next();
  const dpad=p.locator('[data-velocity="1,0,0"]');
  await dpad.scrollIntoViewIfNeeded();const box=await dpad.boundingBox();
  await p.mouse.move(box.x+8,box.y+8);await p.mouse.down();await p.waitForTimeout(180);
  await p.evaluate(()=>document.querySelector('[data-ui="drive-vision"]').dispatchEvent(new PointerEvent('pointerup',{pointerId:53,bubbles:true})));
  await p.waitForTimeout(130);assert.ok(commands().at(-1).forward>0);
  await p.mouse.up();await p.waitForTimeout(150);assert.equal(commands().at(-1).forward,0);
  await p.keyboard.down('w');await p.waitForTimeout(200);
  offline=true;await next();await p.waitForTimeout(100);
  assert.equal(commands().at(-1).forward,0);
  const stopped=commands().length;
  offline=false;await next();await p.keyboard.up('w');await p.waitForTimeout(250);
  assert.equal(commands().length,stopped);
  assert.deepEqual(errors,[]);
  return {frames,actions:posts.map(r=>r.key),warnings:errors,ok:true};
 }finally{await context.close();}
};
