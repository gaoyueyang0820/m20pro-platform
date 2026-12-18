// The view model is independent of camera transport, sockets and robot commands.
const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');

function source(name,start,end){
 const s=fs.readFileSync('platform_web/'+name+'.js','utf8');
 const a=s.indexOf(start),b=s.indexOf(end,a+1);
 assert.ok(a>=0&&b>a);
 return s.slice(a,b);
}
const ctx=vm.createContext({});
vm.runInContext(source('drive_vision','function driveVisionState','const driveVision='),ctx);
vm.runInContext(source('readiness','function tripControls','function paintTripControls'),ctx);
const live={enabled:true,fresh:true,det_count:2,counts:{Hardhat:1,'NO-Hardhat':1}};
const stale={...live,fresh:false,error:'等待关键帧'};
const count={enabled:true,fresh:true,camera:'rear',session_started:42,current:3,peak:4};
const state=(ppe,people_counts=count,ready=true)=>ctx.driveVisionState({ppe,people_counts},'both','front',ready);
const sources=s=>Array.from(s.results,r=>r.id);

test('dual PPE sources and a separate rear counter keep independent result labels',()=>{
 const s=state({enabled:true,camera:'both',cameras:{front:live,rear:live}});
 assert.deepEqual(sources(s),['ppe-front','ppe-rear','count-rear']);
 assert.deepEqual(s.ppeText.split('\n'),['前视 · 安全帽 1 · 疑似未戴 1','后视 · 安全帽 1 · 疑似未戴 1']);
 assert.match(s.countText,/后视.*3 人.*峰值 4/);
 assert.equal(s.results[2].session,42);
});
test('a delayed camera cannot inherit results from the other camera',()=>{
 const s=state({camera:'both',enabled:true,cameras:{front:stale,rear:live}});
 assert.deepEqual(sources(s),['ppe-rear','count-rear']);
 assert.match(s.ppeText,/前视 · 等待关键帧/);
 assert.doesNotMatch(s.ppeText.split('后视')[0],/疑似未戴/);
});
test('paused and stale counters never turn an old reading into a current count',()=>{
 for(const people of [{...count,paused:true},{...count,fresh:false},{...count,current:null}]){
  const s=state({},people);assert.doesNotMatch(s.countText,/3 人/);assert.deepEqual(sources(s),[]);
 }
 const zero=state({},{...count,current:0});
 assert.match(zero.countText,/0 人/);assert.deepEqual(sources(zero),['count-rear']);
});
test('offline telemetry makes all previous live annotations unavailable',()=>{
 const s=state({...live,camera:'front'},count,false);
 assert.deepEqual(sources(s),[]);assert.doesNotMatch(s.summary,/疑似未戴|3 人/);
});
test('current camera selection applies only to an idle detector',()=>{
 assert.equal(ctx.driveVisionState({},'rear','front',true).countCam,'rear');
 assert.equal(ctx.driveVisionState({},'both','rear',true).countCam,'rear');
 assert.equal(ctx.driveVisionState({people_counts:count},'front','front',true).countCam,'rear');
 assert.equal(ctx.driveVisionState({},'front','front',true).summary,'');
});
test('an empty trip or a running trip does not offer draft execution actions',()=>{
 assert.equal(ctx.tripControls({status:'idle'},0).draft,false);
 assert.equal(ctx.tripControls({status:'idle'},1).draft,true);
 for(const status of ['running','paused','stopping','cancelling']){
  const s=ctx.tripControls({status},3);
  assert.equal(s.active,true);assert.equal(s.draft,false);assert.equal(s.feedback,true);
 }
 const preparing=ctx.tripControls({status:'idle'},3,{phase:'checking'});
 assert.ok(preparing.pending&&!preparing.draft&&!preparing.active);
});
test('unconfirmed stop dominates paused or terminal metadata and preparation buttons',()=>{
 for(const status of ['paused','completed','cancelled']){
  const s=ctx.tripControls({status,execution_state:'stop_unconfirmed'},2,true);
  assert.ok(s.stopping&&s.feedback&&!s.pending&&!s.paused&&!s.draft);
 }
});
