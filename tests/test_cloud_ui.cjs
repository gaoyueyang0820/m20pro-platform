const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const source=fs.readFileSync('platform_web/hub.js','utf8');
function fixture(){
 const shown=[],jobs=[],listeners={};
 const c=vm.createContext({page:'maps',S:{mode:'demo',ip:'fixture'},cloudSource:null,cloudViewer:{pose(){}},cloudViewGeneration:0,
  ui:{},showCloud:d=>shown.push(d),text(){},$:s=>({value:'/fixture'}),
  job:(path,data)=>new Promise((resolve,reject)=>jobs.push({data,resolve,reject})),api:async path=>({name:path}),
  document:{addEventListener:(name,fn)=>{(listeners[name]||=[]).push(fn);}}});
 vm.runInContext(source.slice(source.indexOf('async function previewCloud('),source.indexOf("ui['map-library-refresh']")),c);
 vm.runInContext(source.slice(source.indexOf('let liveCloudTopic='),source.indexOf('const oldSensorsPage=')),c);
 return {c,shown,jobs};
}
const turn=()=>new Promise(setImmediate);
test('slower earlier map cannot overwrite the last selected map',async()=>{
 const f=fixture();const first=f.c.previewCloud('map','first'),second=f.c.previewCloud('map','second');
 f.jobs[1].resolve({cloud_id:'second'});await second;f.jobs[0].resolve({cloud_id:'first'});await first;
 assert.deepEqual(f.shown.map(x=>x.name),['/api/cloud/data/second']);assert.equal(f.c.cloudSource.key,'second');
});
test('leaving maps while reading a preview prevents a late display',async()=>{
 const f=fixture();const pending=f.c.previewCloud('map','first');f.c.page='motion';f.jobs[0].resolve({cloud_id:'first'});await pending;assert.equal(f.shown.length,0);
});
test('stopping live viewing invalidates a pending saved-map preview',async()=>{
 const f=fixture();const pending=f.c.previewCloud('map','first');f.c.ui['cloud-live-stop']();f.jobs[0].resolve({cloud_id:'first'});await pending;assert.equal(f.shown.length,0);
});
test('late failure for an obsolete map does not report an error over the latest map',async()=>{
 const f=fixture();const first=f.c.previewCloud('map','first'),second=f.c.previewCloud('map','second');
 f.jobs[1].resolve({cloud_id:'second'});await second;f.jobs[0].reject(Error('old map unavailable'));await first;assert.equal(f.shown.length,1);
});
test('switching runtime mode rejects an old map result',async()=>{
 const f=fixture();const pending=f.c.previewCloud('map','first');f.c.S.mode='live';f.jobs[0].resolve({cloud_id:'first'});await pending;assert.equal(f.shown.length,0);
});

test('obsolete background job stops polling and cannot publish operation status',async()=>{
 let current=true,resolve,calls=0;const progress=[];
 const c=vm.createContext({api:()=>{calls++;return new Promise(r=>resolve=r);},setOperation:(...args)=>progress.push(args),setTimeout});
 vm.runInContext(source.slice(source.indexOf('async function waitJob('),source.indexOf('async function job(')),c);
 const pending=c.waitJob({job_id:'old'},'fixture',()=>current,true);current=false;
 resolve({jobs:{status:'completed',result:{cloud_id:'old'},progress:1}});assert.equal(await pending,null);assert.equal(calls,1);assert.equal(progress.length,0);
});
test('current background job still returns its result and reports progress',async()=>{
 const progress=[];const c=vm.createContext({api:async()=>({jobs:{status:'completed',result:{cloud_id:'new'},progress:1,message:'ready'}}),setOperation:(...args)=>progress.push(args),setTimeout});
 vm.runInContext(source.slice(source.indexOf('async function waitJob('),source.indexOf('async function job(')),c);
 const result=await c.waitJob({job_id:'new'},'fixture');assert.equal(result.cloud_id,'new');assert.equal(progress.length,1);
});
test('a failed background operation replaces the last percentage with its final state',async()=>{
 const labels={},bar={parentElement:{hidden:false},style:{}};
 const c=vm.createContext({$:selector=>selector==='#hub-op-bar'?bar:undefined,
  text:(id,value)=>labels[id]=value,setTimeout,
  api:async()=>({jobs:{status:'failed',progress:.1,error:'设备暂不可达'}})});
 vm.runInContext(source.slice(source.indexOf('function setOperation('),source.indexOf('async function job(')),c);
 await assert.rejects(c.waitJob({job_id:'failed'},'更新连接服务'),/设备暂不可达/);
 assert.equal(labels['hub-op-percent'],'失败');
 assert.equal(labels['hub-op-message'],'设备暂不可达');
 assert.equal(bar.parentElement.hidden,true);
 c.setOperation('更新连接服务',.1,'正在连接','running');
 assert.equal(labels['hub-op-percent'],'10%');
 assert.equal(bar.parentElement.hidden,false);
});
test('API forwards abort signal and keeps cancelled read errors quiet',async()=>{
 const app=fs.readFileSync('platform_web/app.js','utf8');const begin=app.indexOf('async function api(');const code=app.slice(begin,app.indexOf('\n',begin));let signal,toastCount=0;
 const c=vm.createContext({fetch:async(path,options)=>{signal=options.signal;return {ok:true,json:async()=>({ok:true})};},toast:()=>toastCount++});vm.runInContext(code,c);
 const controller=new AbortController();await c.api('/fixture',{},true,{signal:controller.signal});assert.equal(signal,controller.signal);
 c.fetch=async()=>{throw Object.assign(Error('aborted'),{name:'AbortError'});};await assert.rejects(c.api('/fixture',{},true,{signal:controller.signal}));assert.equal(toastCount,0);
});
test('WebGL views draw on demand, hide without losing updates and release all observers',()=>{
 const script=fs.readFileSync('platform_web/viewer-src.js','utf8');
 const frames=new Map(),sizes=[],listeners=new Map(),calls=[];
 let id=0,resize,viewport,disconnected=0,animate=false;
 const target={
  addEventListener(name,fn){listeners.set(name,fn);},
  removeEventListener(name,fn){assert.equal(listeners.get(name),fn);listeners.delete(name);}
 };
 const effects=vm.createContext({
  document:{hidden:false,...target},
  IntersectionObserver:class{constructor(fn){viewport=visible=>fn([{isIntersecting:visible}]);}observe(){}disconnect(){disconnected++;}},
  ResizeObserver:class{constructor(fn){resize=fn;}observe(){}disconnect(){disconnected++;}},
  requestAnimationFrame(fn){frames.set(++id,fn);return id;},
  cancelAnimationFrame(n){frames.delete(n);}
 });
 vm.runInContext(script.slice(script.indexOf('function viewFrames('),script.indexOf('window.createRobotViewer =')),effects);
 const element={clientWidth:900,clientHeight:450};
 const camera={updateProjectionMatrix(){}};
 const control={...target,update(){}};
 const scheduler=effects.viewFrames(element,{domElement:target,setSize:(...size)=>sizes.push(size)},camera,control,t=>{calls.push(t);return animate;});
 function tick(n){assert.equal(frames.size,1);const [i,fn]=[...frames][0];frames.delete(i);fn(n);}
 scheduler.request();resize();assert.equal(frames.size,0);
 viewport(true);scheduler.request();resize();listeners.get('change')();tick(1);
 assert.deepEqual(sizes,[[900,450]]);assert.equal(camera.aspect,2);assert.equal(frames.size,0);
 listeners.get('change')();animate=true;tick(2);animate=false;tick(3);
 scheduler.request();viewport(false);tick(4);
 element.clientWidth=320;resize();scheduler.request();assert.equal(frames.size,0);
 viewport(true);tick(5);assert.deepEqual(sizes,[[900,450],[320,450]]);
 effects.document.hidden=true;listeners.get('visibilitychange')();scheduler.request();assert.equal(frames.size,0);
 effects.document.hidden=false;listeners.get('visibilitychange')();tick(6);
 listeners.get('webglcontextrestored')();tick(7);
 assert.deepEqual(calls,[1,2,3,5,6,7]);
 scheduler.request();scheduler.dispose();viewport(true);resize();scheduler.request();
 assert.equal(frames.size,0);assert.equal(listeners.size,0);assert.equal(disconnected,2);
});
