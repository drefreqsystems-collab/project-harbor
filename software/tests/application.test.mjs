import test from 'node:test';
import assert from 'node:assert/strict';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { calculate, surveyInput } from '../dist/domain.js';
import { Store } from '../dist/store.js';
import { surveyRunLink, LINK_WINDOW_MS } from '../dist/survey-runs.js';

export const fixture = {vesselId:'BARGE-SAMPLE-001',direction:'discharge',unit:'tonne',sample:true,source:'simulated',sourceTimestamp:'2026-09-04T00:00:00Z',assumptionsConfirmed:true,vesselDataRevision:'synthetic-v1',initial:{correctedDisplacement:5000,nonCargoWeight:1000},final:{correctedDisplacement:3800,nonCargoWeight:900}};

test('known discharge calculation and loading sign',()=>{
  assert.equal(calculate(surveyInput(fixture)).cargoQuantity,1100);
  assert.equal(calculate(surveyInput({...fixture,direction:'loading',initial:fixture.final,final:fixture.initial})).cargoQuantity,1100);
  const reversed=calculate(surveyInput({...fixture,direction:'loading'}));
  assert.equal(reversed.cargoQuantity,-1100); assert.equal(reversed.reviewStatus,'needs_review');
});

test('reject invalid units, nonfinite masses, absent confirmation and disguised simulation',()=>{
  for(const patch of [{unit:'ton'},{assumptionsConfirmed:false},{sample:false},{source:'unknown'},{direction:'auto'},{initial:{...fixture.initial,correctedDisplacement:NaN}},{initial:{...fixture.initial,correctedDisplacement:Infinity}},{final:{correctedDisplacement:1,nonCargoWeight:2}},{initial:{correctedDisplacement:5000}},{unknown:1}]) assert.throws(()=>surveyInput({...fixture,...patch}));
  assert.throws(()=>surveyInput({...fixture,sourceTimestamp:'2026-02-30T00:00:00Z'}),/real calendar/);
});

test('immutable revisions, explicit calculation, idempotence and persistence',()=>{
  const root=mkdtempSync(join(tmpdir(),'freq-store-')); let store=new Store(join(root,'db.sqlite'));
  try {
    const input={id:'saved',...fixture}; const survey=store.create(input);
    assert.deepEqual(store.create(input),survey);
    assert.throws(()=>store.create({...input,direction:'loading'}),/different/);
    const report=store.calculate('saved',{}); assert.equal(report.cargoQuantity,1100);
    assert.deepEqual(store.calculate('saved',{}),report);
    store.revise('saved',{...fixture,expectedRevision:1,final:{correctedDisplacement:3700,nonCargoWeight:900}});
    assert.throws(()=>store.report('saved'),/not been calculated/);
    assert.throws(()=>store.revise('saved',{...fixture,expectedRevision:1}),/changed/);
    assert.equal(store.calculate('saved',{}).cargoQuantity,1200);
    assert.equal(store.report('saved',1).cargoQuantity,1100);
    store.close();store=new Store(join(root,'db.sqlite'));
    assert.deepEqual(store.report('saved',1),report);
    assert.equal(store.survey('saved').revision,2);
    assert.equal(store.report('saved').cargoQuantity,1200);
    assert.equal(store.report('saved').reviewStatus,'awaiting_review');
  } finally {store.close();rmSync(root,{recursive:true,force:true});}
});

test('events enforce job identity and immutable dedup; stale measurements remain stale',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'job1',...fixture});
    const event={eventId:'event1',jobId:'job1',vesselId:fixture.vesselId,source:'simulated',sourceTimestamp:fixture.sourceTimestamp,kind:'measurement',payload:{observation:'initial',...fixture.initial,unit:'tonne',assumptionsConfirmed:true}};
    assert.equal(store.addEvent(event).duplicate,false);
    assert.equal(store.addEvent(event).duplicate,true);
    assert.throws(()=>store.addEvent({...event,payload:{...event.payload,correctedDisplacement:4999}}),/reused/);
    assert.throws(()=>store.addEvent({...event,eventId:'bad',vesselId:'wrong'}),/match/);
    assert.equal(store.events().length,1);
    store.addEvent({...event,eventId:'status',kind:'site_status',sourceTimestamp:new Date().toISOString(),payload:{status:'link-restored'}});
    assert.equal(store.status().measurementFreshness,'stale');
    assert.equal(store.status().lastMeasurement.eventId,'event1');
  } finally {store.close();}
});

test('weather restriction suspends work and never invents flights or clearance',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'job1',...fixture});
    assert.equal(store.addJob({id:'flight1',jobId:'job1'}).status,'suspended');
    assert.throws(()=>store.setPolicy({eventId:'bad',restricted:false,operatorClearance:false,sourceTimestamp:fixture.sourceTimestamp}),/clearance/);
    store.setPolicy({eventId:'clear',restricted:false,operatorClearance:true,sourceTimestamp:fixture.sourceTimestamp});
    assert.equal(store.addJob({id:'flight2',jobId:'job1'}).status,'queued');
    store.setPolicy({eventId:'storm',restricted:true,operatorClearance:false,sourceTimestamp:'2026-09-04T00:01:00Z'});
    assert.ok(store.jobs().every(j=>j.status==='suspended'));
    assert.throws(()=>store.setPolicy({eventId:'old',restricted:false,operatorClearance:true,sourceTimestamp:fixture.sourceTimestamp}),/Older/);
  } finally {store.close();}
});

test('source and observation enums reject coercible non-string values',()=>{
  for (const value of [['simulated'], {toString:()=> 'simulated'}, 1, null]) {
    assert.throws(()=>surveyInput({...fixture,source:value,sample:false}),/source/);
  }
  const store=new Store(':memory:');
  try {
    store.create({id:'typed',...fixture});
    const event={eventId:'typed-event',jobId:'typed',vesselId:fixture.vesselId,source:'simulated',sourceTimestamp:fixture.sourceTimestamp,kind:'measurement',payload:{observation:['initial'],...fixture.initial,unit:'tonne',assumptionsConfirmed:true}};
    assert.throws(()=>store.addEvent(event),/observation/);
    assert.throws(()=>store.addEvent({...event,source:['simulated'],payload:{...event.payload,observation:'initial'}}),/source/);
    assert.equal(store.events().length,0);
  } finally {store.close();}
});

test('latest status uses chronological timestamps including optional fractional seconds',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'ordered',...fixture});
    for (const kind of ['measurement','site_status']) {
      const payload=kind==='measurement'?{observation:'initial',...fixture.initial,unit:'tonne',assumptionsConfirmed:true}:{status:'test'};
      for(const [suffix,time] of [['new','2026-09-04T00:00:00.999Z'],['old','2026-09-04T00:00:00Z']]) {
        store.addEvent({eventId:kind+'-'+suffix,jobId:'ordered',vesselId:fixture.vesselId,source:'simulated',sourceTimestamp:time,kind,payload});
      }
    }
    assert.equal(store.status().lastMeasurement.eventId,'measurement-new');
    assert.equal(store.status().lastSiteStatus.eventId,'site_status-new');
  } finally {store.close();}
});

test('identical event replay preserves original receipt after survey provenance revision',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'replayed',...fixture});
    const event={eventId:'replayed-event',jobId:'replayed',vesselId:fixture.vesselId,source:'simulated',sourceTimestamp:fixture.sourceTimestamp,kind:'measurement',payload:{observation:'initial',...fixture.initial,unit:'tonne',assumptionsConfirmed:true}};
    const receipt=store.addEvent(event);
    store.revise('replayed',{...fixture,expectedRevision:1,source:'manual',sample:false});
    assert.deepEqual(store.addEvent(event),{...receipt,duplicate:true});
    assert.throws(()=>store.addEvent({...event,eventId:'new-simulated-event'}),/sample survey/);
    assert.equal(store.events().length,1);
  } finally {store.close();}
});

async function launch(db) {
  const child=spawn(process.execPath,['--experimental-sqlite','dist/server.js'],{cwd:new URL('..',import.meta.url),env:{...process.env,FREQ_PORT:'0',FREQ_DB_PATH:db},stdio:['ignore','pipe','pipe']});
  let pending=''; let stderr=''; child.stderr.on('data',b=>stderr+=b);
  const result=await new Promise((resolve,reject)=>{
    const timer=setTimeout(()=>{child.kill();reject(new Error('Startup timeout '+stderr));},10000);
    child.once('exit',code=>{clearTimeout(timer);reject(new Error('Startup exit '+code+' '+stderr));});
    child.stdout.on('data',b=>{pending+=b;for(const line of pending.split('\n'))try{const msg=JSON.parse(line);if(msg.event==='listening'){clearTimeout(timer);resolve({child,url:`http://127.0.0.1:${msg.address.port}`});}}catch{}});
  }); return result;
}
async function stop(child) {const end=once(child,'exit'); child.kill('SIGTERM');await end;}

test('real API cold restart retrieves same report; browser mutation protected',async()=>{
  const root=mkdtempSync(join(tmpdir(),'freq-api-'));let live;
  try {
    live=await launch(join(root,'db.sqlite'));
    const post=async(path,data,headers={})=>fetch(live.url+path,{method:'POST',headers:{'content-type':'application/json',...headers},body:JSON.stringify(data)});
    assert.equal((await post('/v1/surveys',{id:'persist',...fixture},{origin:'https://example.com'})).status,403);
    assert.equal((await post('/v1/surveys',{id:'persist',...fixture})).status,201);
    const result=await (await post('/v1/surveys/persist/calculate',{})).json();
    assert.equal(result.report.cargoQuantity,1100);
    const html=await(await fetch(live.url+'/reports/persist')).text();assert.ok(html.includes('1100'));assert.ok(html.includes('SAMPLE DATA'));
    await stop(live.child);live=await launch(join(root,'db.sqlite'));
    assert.deepEqual(await(await fetch(live.url+'/v1/surveys/persist/report')).json(),result);
    assert.equal((await(await fetch(live.url+'/v1/surveys/persist')).json()).survey.initial.correctedDisplacement,5000);
  } finally {if(live?.child.exitCode===null)await stop(live.child);rmSync(root,{recursive:true,force:true});}
});

test('a sensor scan opens the six-phase sequence and phases register once, in order',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'op-job',...fixture,sample:false,source:'sensor'});
    const base={jobId:'op-job',vesselId:fixture.vesselId,source:'sensor',sourceTimestamp:'2026-09-06T12:00:00Z'};
    const scan={...base,eventId:'scan-1',kind:'lidar_scan',payload:{operationId:'op-1',cargoId:'cargo-1',phaseId:'source_scan_ready',
      scanSchemaVersion:'freq-lidar-v1',sourceBounds:{minX:-1200,minY:200,minZ:0,maxX:1200,maxY:520,maxZ:400},pointCount:2048,surfaceTopZCm:311.4}};
    // A later phase cannot stand without the scan that opens the operation.
    assert.throws(()=>store.addEvent({...base,eventId:'early',kind:'cargo_phase',payload:{operationId:'op-1',cargoId:'cargo-1',phaseId:'crane_target_accepted',detail:'target accepted'}}),/first phase/i);
    assert.equal(store.addEvent(scan).duplicate,false);
    assert.equal(store.addEvent(scan).duplicate,true);
    // Order is enforced: no skipping, no repeating, no reset to phase one.
    assert.throws(()=>store.addEvent({...base,eventId:'skip',kind:'cargo_phase',payload:{operationId:'op-1',cargoId:'cargo-1',phaseId:'cargo_settled',detail:'skipped ahead'}}),/out of order/);
    assert.throws(()=>store.addEvent({...base,eventId:'again',kind:'lidar_scan',payload:scan.payload}),/out of order/);
    const rest=['crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'];
    rest.forEach((phaseId,index)=>store.addEvent({...base,eventId:`phase-${index}`,kind:'cargo_phase',payload:{operationId:'op-1',cargoId:'cargo-1',phaseId,detail:`${phaseId} observed`}}));
    assert.throws(()=>store.addEvent({...base,eventId:'seventh',kind:'cargo_phase',payload:{operationId:'op-1',cargoId:'cargo-1',phaseId:'empty_return_ready',detail:'extra'}}),/all six phases/);
    const registered=store.events('op-job').filter(e=>e.kind==='lidar_scan'||e.kind==='cargo_phase');
    assert.deepEqual(registered.map(e=>e.payload.phaseId),['source_scan_ready',...rest]);
    assert.equal(new Set(registered.map(e=>e.payload.cargoId)).size,1);
  } finally {store.close();}
});

test('scan and phase events reject unsupported origin, empty scans, bad bounds and swapped cargo',()=>{
  const store=new Store(':memory:');
  try {
    store.create({id:'reject-job',...fixture,sample:false,source:'sensor'});
    const base={jobId:'reject-job',vesselId:fixture.vesselId,source:'sensor',sourceTimestamp:'2026-09-06T12:00:00Z'};
    const payload={operationId:'op-2',cargoId:'cargo-2',phaseId:'source_scan_ready',scanSchemaVersion:'freq-lidar-v1',
      sourceBounds:{minX:-1200,minY:200,minZ:0,maxX:1200,maxY:520,maxZ:400},pointCount:2048,surfaceTopZCm:311.4};
    assert.throws(()=>store.addEvent({...base,eventId:'s1',source:'imported',kind:'lidar_scan',payload}),/source "sensor"/);
    assert.throws(()=>store.addEvent({...base,eventId:'s2',kind:'lidar_scan',payload:{...payload,pointCount:0}}),/measured points/);
    assert.throws(()=>store.addEvent({...base,eventId:'s3',kind:'lidar_scan',payload:{...payload,sourceBounds:{...payload.sourceBounds,maxZ:-5}}}),/maximum cannot be below/);
    assert.throws(()=>store.addEvent({...base,eventId:'s4',kind:'lidar_scan',payload:{...payload,phaseId:'cargo_settled'}}),/source_scan_ready/);
    assert.throws(()=>store.addEvent({...base,eventId:'s5',kind:'lidar_scan',payload:{...payload,tonnes:1100}}),/Unknown field/);
    store.addEvent({...base,eventId:'s6',kind:'lidar_scan',payload});
    assert.throws(()=>store.addEvent({...base,eventId:'s7',kind:'cargo_phase',payload:{operationId:'op-2',cargoId:'other-cargo',phaseId:'crane_target_accepted',detail:'swapped identity'}}),/cargo identity/);
  } finally {store.close();}
});

// Isolated contract fixtures only; never sent to the live presentation database.
function pointScan(patch={}) {
  return {eventId:'points-scan',jobId:'points-job',vesselId:fixture.vesselId,source:'sensor',sourceTimestamp:'2026-09-09T12:00:00Z',kind:'lidar_scan',
    payload:{operationId:'points-operation',cargoId:'points-cargo',phaseId:'source_scan_ready',scanSchemaVersion:'freq-lidar-v1',
      sourceBounds:{minX:-10,minY:20,minZ:0,maxX:10,maxY:50,maxZ:40},pointCount:2,surfaceTopZCm:31.14,
      pointsCm:[[-10,20,0],[10,50,31.14]],...patch}};
}

test('measured point coordinates persist unchanged; identical replay retains its receipt',()=>{
  const dir=mkdtempSync(join(tmpdir(),'freq-lidar-persistence-'));let store=new Store(join(dir,'db.sqlite'));
  try{
    store.create({id:'points-job',...fixture,sample:false,source:'sensor'});
    const scan=pointScan(),receipt=store.addEvent(scan);
    assert.deepEqual(receipt.event.payload.pointsCm,scan.payload.pointsCm);
    assert.deepEqual(store.addEvent(scan),{...receipt,duplicate:true});
    assert.throws(()=>store.addEvent(pointScan({pointsCm:[[-10,20,0],[10,50,32]]})),/different data/);
    store.close();store=new Store(join(dir,'db.sqlite'));
    assert.deepEqual(store.event(scan.eventId),receipt.event);
    assert.deepEqual(store.lidarStatus().scan,receipt.event);
    assert.equal(store.db.prepare('SELECT COUNT(*) AS n FROM reports').get().n,0);
  }finally{store.close();rmSync(dir,{recursive:true,force:true});}
});

test('LiDAR rejects malformed, nonfinite, mismatched, excessive and out-of-bounds returns without storing them',()=>{
  const store=new Store(':memory:');
  try{
    store.create({id:'points-job',...fixture,sample:false,source:'sensor'});
    for(const pointsCm of [null,{},'points',undefined,[],[[0,20,1]],[[0,20],[0,20,1]],[[0,20,1,2],[0,20,1]],[[0,'20',1],[0,20,1]],[[0,null,1],[0,20,1]],[[NaN,20,1],[0,20,1]],[[0,Infinity,1],[0,20,1]],[[0,20,-Infinity],[0,20,1]],[[0,19.98,1],[0,20,1]],[[10.02,20,1],[0,20,1]],[[0,20,40.02],[0,20,1]]]){
      assert.throws(()=>store.addEvent(pointScan({pointsCm})),/pointsCm/);
    }
    const excessive=Array.from({length:65537},()=>[0,20,1]);
    assert.throws(()=>store.addEvent(pointScan({pointsCm:excessive,pointCount:excessive.length})),/65536/);
    assert.equal(store.events().length,0);
    const withinTolerance=[[-10.005,20,0],[10,50.005,40.005]];
    assert.deepEqual(store.addEvent(pointScan({pointsCm:withinTolerance})).event.payload.pointsCm,withinTolerance);
  }finally{store.close();}
});

test('LiDAR display reads only one matching operation and ages source time rather than late receipt time',()=>{
  const store=new Store(':memory:'),now=Date.parse('2026-09-09T12:00:00Z');
  try{
    assert.equal(store.lidarStatus(undefined,now).scanFreshness,'unavailable');
    assert.ok(store.lidarStatus(undefined,now).phases.every(phase=>phase.status==='pending'));
    store.create({id:'points-job',...fixture,sample:false,source:'sensor'});
    const scan=pointScan();store.addEvent(scan);
    assert.equal(store.lidarStatus(undefined,now+30000).scanFreshness,'fresh');
    assert.equal(store.lidarStatus(undefined,now+30001).scanFreshness,'stale');
    assert.equal(store.lidarStatus(undefined,now-1).scanFreshness,'future');
    const rest=['crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'];
    rest.forEach((phaseId,index)=>store.addEvent({...scan,eventId:'points-phase-'+index,kind:'cargo_phase',payload:{operationId:scan.payload.operationId,cargoId:scan.payload.cargoId,phaseId,detail:'test fixture'}}));
    let status=store.lidarStatus('points-job',now);
    assert.equal(status.phases.filter(phase=>phase.status==='recorded').length,6);assert.equal(status.operationState,'complete');
    assert.deepEqual(status.phases.map(phase=>phase.eventId),['points-scan',...rest.map((_,i)=>'points-phase-'+i)]);
    store.create({id:'different-job',...fixture,sample:false,source:'sensor'});
    // Equal operation names in different jobs must never share acknowledgements.
    store.addEvent({...scan,eventId:'different-scan',jobId:'different-job',sourceTimestamp:'2026-09-09T12:00:01Z'});
    assert.equal(store.lidarStatus(undefined,now+1000).phases.filter(phase=>phase.status==='recorded').length,1);
    assert.equal(store.lidarStatus('points-job',now+1000).operationState,'complete');
    const legacy=pointScan({operationId:'older-operation'});delete legacy.payload.pointsCm;
    store.addEvent({...legacy,eventId:'old-scan',sourceTimestamp:'2026-09-08T12:00:00Z'});
    assert.equal(store.lidarStatus('points-job',now).scan.eventId,'points-scan');
    store.addEvent({...legacy,eventId:'new-legacy-scan',payload:{...legacy.payload,operationId:'newer-operation'},sourceTimestamp:'2026-09-09T12:00:02Z'});
    status=store.lidarStatus(undefined,now+2000);
    assert.equal(status.scan.eventId,'new-legacy-scan');assert.equal(status.pointsAvailable,false);
    assert.equal(status.operationState,'in_progress');
    assert.throws(()=>store.lidarStatus('missing-job'),/not found/);
  }finally{store.close();}
});

test('live LiDAR API round trip accepts maximum point payload and survives service restart',async()=>{
  const root=mkdtempSync(join(tmpdir(),'freq-lidar-api-'));let live;
  try{
    live=await launch(join(root,'db.sqlite'));
    const post=async(path,data)=>fetch(live.url+path,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(data)});
    assert.equal((await post('/v1/surveys',{id:'points-job',...fixture,sample:false,source:'sensor'})).status,201);
    const invalid=await post('/v1/events',pointScan({pointsCm:[[0,20,1]]}));assert.equal(invalid.status,400);
    assert.equal((await(await fetch(live.url+'/v1/lidar/status')).json()).scan,null);
    const scan=pointScan({pointCount:65536,pointsCm:Array.from({length:65536},(_,i)=>[i/10000,20,30.125])});
    const response=await post('/v1/events',scan);assert.equal(response.status,200);const receipt=await response.json();
    const status=await(await fetch(live.url+'/v1/lidar/status?jobId=points-job')).json();
    assert.deepEqual(status.scan,receipt.event);assert.equal(status.pointsAvailable,true);
    assert.equal(status.phases[0].eventId,scan.eventId);assert.ok(status.phases.slice(1).every(phase=>phase.status==='pending'));
    assert.equal((await fetch(live.url+'/v1/lidar/status?jobId=missing-job')).status,404);
    const page=await fetch(live.url+'/lidar');assert.equal(page.status,200);assert.match(page.headers.get('content-security-policy'),/connect-src 'self'/);
    const html=await page.text();assert.match(html,/Cargo measured by LiDAR/);assert.match(html,/Unreal simulation/);
    // Parse the shipped browser program as JavaScript, independently of TypeScript's template parsing.
    const {Script}=await import('node:vm');new Script(html.match(/<script>([\s\S]*?)<\/script>/)[1]);
    await stop(live.child);live=await launch(join(root,'db.sqlite'));
    assert.deepEqual((await(await fetch(live.url+'/v1/lidar/status')).json()).scan,receipt.event);
    assert.equal((await(await fetch(live.url+'/health')).json()).schemaVersion,3);
  }finally{if(live?.child.exitCode===null)await stop(live.child);rmSync(root,{recursive:true,force:true});}
});

test('a connected run with nothing new to record reads idle; a silent simulation reads disconnected',async()=>{
  // Fresh activity, and a quiet stretch while the simulation still answers (the November 8 audit read 32,427 ms as disconnected).
  assert.deepEqual(surveyRunLink(2000,1000),{connection:'connected',freshness:'fresh'});
  assert.deepEqual(surveyRunLink(32427,1500),{connection:'connected',freshness:'idle'});
  // A simulation that stopped answering is disconnected: never hidden, never turned into an update.
  assert.deepEqual(surveyRunLink(32427,LINK_WINDOW_MS+1),{connection:'disconnected',freshness:'disconnected'});
  assert.deepEqual(surveyRunLink(LINK_WINDOW_MS+1,LINK_WINDOW_MS+1),{connection:'disconnected',freshness:'disconnected'});
  // An older sender that never names its run keeps the observation-age reading.
  assert.deepEqual(surveyRunLink(9000,null),{connection:'connected',freshness:'stale'});
  assert.deepEqual(surveyRunLink(32427,null),{connection:'unknown',freshness:'disconnected'});
  assert.deepEqual(surveyRunLink(-5,1000),{connection:'connected',freshness:'future'});
  // The health check records the run; a malformed run id is ignored and the check still answers.
  const root=mkdtempSync(join(tmpdir(),'freq-link-'));let live;
  try {
    const store=new Store(join(root,'db.sqlite'));
    assert.equal(store.surveyRuns.touch('survey-20261108T174924-13539207',1000),true);
    assert.equal(store.surveyRuns.touch('bad id/../x',1000),false);
    store.close();
    live=await launch(join(root,'db.sqlite'));
    for (const query of ['?runId=survey-20261108T174924-13539207','?runId=bad%20id%2F..','']) {
      const reply=await fetch(live.url+'/health'+query);
      assert.equal(reply.status,200);assert.equal((await reply.json()).status,'ok');
    }
  } finally {if(live?.child.exitCode===null)await stop(live.child);rmSync(root,{recursive:true,force:true});}
});
