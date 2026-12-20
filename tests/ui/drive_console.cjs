// Optional browser regression. The caller supplies an existing Playwright
// Browser and an isolated loopback --demo port. No installation or launch.
const assert=require('node:assert/strict');

module.exports=async function checkDriveConsole(browser,port){
 assert.ok(Number.isInteger(port)&&port>0&&port<=65535,'explicit local demo port required');
 const base='http://127.0.0.1:'+port;
 const context=await browser.newContext({serviceWorkers:'block',locale:'zh-CN',reducedMotion:'reduce',viewport:{width:1440,height:900}});
 try{
  const response=await context.request.get(base+'/api/platform',{maxRedirects:0});
  assert.equal(response.status(),200);
  const demo=await response.json();
  assert.equal(demo.mode,'demo','use a separate demo workspace');
  const posts=[],errors=[];
  let changes={},offline=false,n=0;
  await context.route('**/*',async route=>{
   const req=route.request(),url=new URL(req.url());
   if(url.origin!==base)return route.abort();
   if(req.method()!=='GET'){
    const body=req.postDataJSON()||{};
    posts.push({path:url.pathname,body});
    if(url.pathname==='/api/route/save')return route.fulfill({json:{ok:true,route:{...body,id:'mock-route'}}});
    if(url.pathname==='/api/nav/plan')return route.fulfill({json:{ok:true,plan_id:'preview',goal:{...body,yaw:body.yaw??0},path:[],points:[],plan_on_start:true}});
    return route.fulfill({json:{ok:true}});
   }
   if(url.pathname==='/api/platform')return offline?route.abort():route.fulfill({json:{...demo,...changes}});
   if(url.pathname==='/api/tasks/collections'){
    const next=url.searchParams.get('offset')==='50';
    return route.fulfill({json:{ok:true,rows:[next?{run_id:'absent',status:'interrupted',available:false}:
     {run_id:'recorded',status:'cancelled',available:true,local:true,samples:2}],next_offset:next?null:50}});
   }
   if(url.pathname==='/api/tasks/collection'){
    const offset=Number(url.searchParams.get('offset'));
    return route.fulfill({json:{ok:true,rows:[{index:offset}],next_offset:offset===0?1:null}});
   }
   return route.continue();
  });
  const p=await context.newPage();
  p.on('pageerror',error=>errors.push(error.message));
  const ui=id=>p.locator('[data-ui="'+id+'"]');
  const last=path=>posts.filter(r=>r.path===path).at(-1)?.body;
  const state=async overrides=>{
   changes={...overrides,test_revision:++n};
   await p.waitForFunction(id=>S.test_revision===id&&stateFresh(),n);
  };
  const visit=async id=>{
   await p.evaluate(id=>{location.hash=id;},id);
   await p.waitForFunction(id=>page===id&&document.querySelector('main h1'),id);
  };
  const add=async(x,y)=>{
   const svg=p.locator('#nav-map');
   await svg.scrollIntoViewIfNeeded();
   const point=await svg.evaluate((el,[x,y])=>{
    const m=selectedMap(),v=el.createSVGPoint();
    v.x=m.width*x;v.y=m.height*y;
    const result=v.matrixTransform(el.getScreenCTM());
    return [result.x,result.y];
   },[x,y]);
   await p.mouse.click(...point);
  };
  await p.goto(base+'/#motion');
  await p.waitForSelector('#nav-map');
  await p.setViewportSize({width:1149,height:613});
  const rowBounds=()=>p.evaluate(()=>{
   const camera=document.querySelector('#patrol-live').getBoundingClientRect();
   const controls=document.querySelector('#patrol-remote').getBoundingClientRect();
   return [Math.abs(camera.top-controls.top),Math.abs(camera.bottom-controls.bottom)];
  });
  await p.locator('.drive-selection>summary').click();
  assert.ok((await rowBounds()).every(d=>d<=1),'the camera should match the expanded driving controls');
  await p.locator('.drive-selection>summary').click();
  await p.locator('[data-console-section="patrol-map"]').click();
  // A click must not change the screen position or scale of an existing
  // map point as the neighboring editor grows and shrinks.
  const transform=()=>p.locator('#nav-map').evaluate(svg=>{
   const matrix=svg.getScreenCTM();
   return [matrix.a,matrix.d,matrix.e,matrix.f];
  });
  const initial=await transform();
  await add(.4,.5);
  await p.waitForFunction(()=>points.length===1);
  assert.deepEqual(await transform(),initial);
  await add(.55,.5);
  await p.waitForFunction(()=>points.length===2);
  assert.deepEqual(await transform(),initial);
  await ui('undo-waypoint').click();
  await p.waitForFunction(()=>points.length===1);
  assert.deepEqual(await transform(),initial);
  await p.locator('#route-advanced>summary').click();
  await p.locator('#goal-yaw-mode').selectOption('manual');
  await p.locator('#goal-yaw').fill('90');
  await p.locator('#goal-yaw').press('Tab');
  await p.waitForFunction(()=>goalPlan?.goal?.yaw===Math.PI/2);
  assert.equal(last('/api/nav/plan').yaw,Math.PI/2);
  await ui('save-route').click();
  await p.waitForFunction(()=>routeId==='mock-route');
  assert.equal(last('/api/route/save').points[0].yaw,Math.PI/2);
  await add(.55,.5);
  await p.locator('#goal-yaw').fill('-179');
  await p.locator('#route-name').fill('跨页草稿');
  await p.locator('#route-navigation-engine').selectOption('gos');
  await p.locator('#route-arrival').selectOption('pause');
  await p.locator('#patrol-collection>summary').click();
  // In a short two-column window a long editor must leave both the map
  // tools and the route name reachable, even at the bottom of the page.
  const mapPanel=p.locator('.drive-map'),planPanel=p.locator('.drive-plan');
  const sizes=await p.evaluate(()=>{
   const rect=s=>document.querySelector(s).getBoundingClientRect();
   return {widths:['.drive-map','.drive-plan'].map(s=>rect(s).width),
    switches:[...document.querySelectorAll('#collection-config .collector-switch')].map(s=>s.getBoundingClientRect().top)};
  });
  assert.ok(Math.abs(sizes.widths[0]-sizes.widths[1])<=1);
  assert.equal(sizes.switches.length,2);
  assert.ok(Math.abs(sizes.switches[0]-sizes.switches[1])<=1);
  await p.locator('[data-collector="people_count"] [data-collector-enable]').check();
  const payload=()=>p.evaluate(()=>routePayload());
  const draft=await payload();
  assert.equal(draft.points.length,2);
  assert.equal(draft.points[1].yaw,-179*Math.PI/180);
  assert.equal(draft.options.collectors.length,1);
  await p.evaluate(()=>window.scrollTo(0,document.documentElement.scrollHeight));
  const pinned=await mapPanel.boundingBox(),plan=await planPanel.boundingBox();
  const header=await p.locator('.module-bar').boundingBox(),footer=await p.locator('.statusbar').boundingBox();
  assert.ok(pinned.y>=header.y+header.height&&pinned.y+pinned.height<=footer.y);
  assert.ok(Math.abs(pinned.y+pinned.height-plan.y-plan.height)<=1);
  assert.ok(await p.locator('#nav-map').evaluate(el=>{
   const r=el.getBoundingClientRect();
   return el.contains(document.elementFromPoint(r.x+r.width/2,r.y+r.height/2));
  }));
  await ui('patrol-expand-map').click();
  assert.ok((await mapPanel.boundingBox()).width>pinned.width*1.8);
  await ui('patrol-expand-map').click();
  await p.setViewportSize({width:390,height:844});
  const narrow=await mapPanel.boundingBox();
  assert.ok((await planPanel.boundingBox()).y>=narrow.y+narrow.height);
  assert.equal(await mapPanel.evaluate(el=>getComputedStyle(el).position),'static');
  await p.setViewportSize({width:1440,height:900});
  assert.deepEqual(await payload(),draft);
  await visit('tasks');await visit('maps');await visit('settings');await visit('motion');
  assert.deepEqual(await payload(),draft);
  await Promise.all([p.waitForResponse(r=>new URL(r.url()).pathname==='/api/nav/start'),ui('start-nav').click()]);
  assert.deepEqual(last('/api/nav/start').route,draft);
  await p.locator('#route-navigation-engine').selectOption('native');
  await p.locator('#disconnect-policy').selectOption('return');
  await p.locator('[data-toggle-stop="0"]').click();
  await p.locator('[data-station-point="0"][data-station-key="camera"]').selectOption('front');
  assert.ok(await ui('save-route').isDisabled());
  assert.ok(await ui('start-nav').isDisabled());
  await ui('apply-required-stop').click();
  assert.equal(await p.locator('#disconnect-policy').inputValue(),'stop');
  assert.match(await p.locator('#route-risk').innerText(),/无法保证立即停车/);
  await p.locator('#route-risk').click();
  assert.match(await p.locator('#disconnect-policy-help').innerText(),/无法保证立即停车/);
  await p.locator('#route-risk').click();
  await state({nav:{status:'cancelling',execution_state:'stop_unconfirmed',route:{points:[{}]}}});
  assert.match(await p.locator('#route-summary').innerText(),/当前任务 · 1 个航点 · 离线演示/);
  assert.match(await p.locator('#nav-feedback').innerText(),/0 \/ 1/);
  await state({});
  assert.match(await p.locator('#route-summary').innerText(),/2 个航点/);
  await ui('map-pose').click();
  assert.equal(await p.evaluate(()=>page==='maps'&&$('#map-file-tools').open&&$('#grid-tools').open&&mapTool==='pose'),true);
  await visit('overview');
  await p.waitForSelector('#robot-view canvas',{state:'attached'});
  const model=await p.locator('#robot-view canvas').elementHandle();
  await state({connection_generation:demo.connection_generation+1,basic:{...demo.basic,HES:1,MotionState:4}});
  assert.ok(await model.evaluate(el=>el.isConnected&&el===document.querySelector('#robot-view canvas')));
  assert.match(await p.locator('#next-step').innerText(),/硬急停.*触发/);
  assert.equal(await p.locator('#next-step button').count(),0);
  await state({estopped:true});
  assert.equal(await p.locator('#next-step [data-action]').getAttribute('data-action'),'stand');
  await state({});
  const velocity=()=>posts.filter(r=>r.path==='/api/velocity').map(r=>r.body);
  await p.keyboard.down('w');offline=true;
  await p.waitForFunction(()=>stateUnavailable);
  await p.keyboard.up('w');
  assert.equal(velocity()[0].forward,.5);
  assert.equal(velocity().at(-1).forward,0);
  assert.ok(velocity().at(-1).velocity_seq>velocity()[0].velocity_seq);
  const count=velocity().length;
  await p.keyboard.press('w');
  offline=false;await state({});
  assert.equal(velocity().length,count);
  await visit('tasks');
  await state({nav:{status:'paused',station_pending:{index:0,error:'等待相机'},route:{points:[{}]}}});
  assert.equal(await ui('resume-nav').innerText(),'重试本点作业');
  await state({nav:{status:'cancelling',execution_state:'stop_unconfirmed',route:{points:[{}]}}});
  assert.match(await p.locator('#task-current').innerText(),/停止状态尚未确认/);
  await p.locator('#collection-history>summary').click();
  await p.waitForSelector('[data-collection-download="recorded"]');
  await ui('collection-history-next').click();
  await p.waitForSelector('[data-collection-download="absent"]');
  assert.ok(await p.locator('[data-collection-download="absent"]').isDisabled());
  await state({});await visit('maps');
  for(const width of [320,390,768,1024,1280,1440]){
   await p.setViewportSize({width,height:850});
   assert.ok(await p.locator('#module-tabs').evaluate(tabs=>{
    const box=tabs.getBoundingClientRect();
    return [...tabs.querySelectorAll('button')].every(b=>{
     const r=b.getBoundingClientRect();
     return r.left>=box.left-1&&r.right<=box.right+1&&r.right<=innerWidth;
    });
   }),'all workspace tabs must remain visible at '+width+' px');
   const manage=ui('map-library-edit');
   await manage.scrollIntoViewIfNeeded();
   assert.ok(await manage.evaluate(b=>{
    const r=b.getBoundingClientRect();
    return document.documentElement.scrollWidth<=innerWidth&&r.right<=b.closest('section').getBoundingClientRect().right&&
      document.elementFromPoint(r.right-2,r.top+r.height/2)===b;
   }),'map controls must be reachable at '+width+'px');
   const background=ui('cloud-background');
   await background.scrollIntoViewIfNeeded();
   await background.click();
   assert.equal(await background.innerText(),'深色背景');
   assert.ok(await p.locator('.cloud-stage').evaluate(stage=>{
    const overlay=stage.querySelector('.cloud-overlay'),a=overlay.getBoundingClientRect();
    const b=stage.querySelector('.cloud-toolbox').getBoundingClientRect();
    return stage.querySelector('#cloud-view').dataset.light==='true'&&
      getComputedStyle(overlay).color==='rgb(19, 59, 67)'&&
      (a.right<=b.left||a.top>=b.bottom)&&b.right<=innerWidth;
   }),'point-cloud text and controls must stay separate at '+width+'px');
   await background.click();
   assert.equal(await background.innerText(),'浅色背景');
  }
  assert.deepEqual(errors,[]);
 }finally{await context.close();}
};
