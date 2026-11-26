import test from 'node:test';
import assert from 'node:assert/strict';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { DatabaseSync } from 'node:sqlite';
import { Store } from '../dist/store.js';
import { harborColumns, harborObservation } from '../dist/harbor.js';

// Contract test fixture only. Never posted to the live harbor database.
function event(patch={}){return {eventId:'test-event-1',kind:'harbor_observation',source:'simulated',sourceTimestamp:new Date().toISOString(),siteId:'FREQUENCY-WaterReset',sessionId:'test-session',sequence:1,payload:{version:1,map:'UEDPIE_0_L_FrequencyHarbor_WaterReset',simulationId:'test-simulation',state:'simulation_running',worldSeconds:12.5,calibrationHold:1,sourceBarge:{id:'source',positionCm:[0,0,0],inventoryCount:2},receiverBarge:{id:'receiver',positionCm:[6000,0,0],inventoryCount:0},grab:{id:'grab',positionCm:[1,2,3],leftJawDegrees:-48,rightJawDegrees:48},cargo:{count:2,moving:1,columns:harborColumns,rows:[['body1',[1,2,3],2.2,false,false,true],['body2',[4,5,6],0,false,false,true]]}},...patch};}

test('harbor observations persist without survey inputs, reports or measurement events',()=>{
  const s=new Store(':memory:');try{const e=event(),r=s.harbor.add(e);assert.deepEqual(r.event,{...e,receivedAt:r.event.receivedAt});assert.equal(s.listSurveys().length,0);assert.equal(s.events().length,0);assert.equal(s.db.prepare('SELECT COUNT(*) AS n FROM reports').get().n,0);assert.deepEqual(s.harbor.event(e.eventId),r.event);}finally{s.close();}
});
test('harbor replay is immutable and retains the original receipt',()=>{
  const s=new Store(':memory:');try{const e=event(),r=s.harbor.add(e);assert.deepEqual(s.harbor.add(e),{...r,duplicate:true});assert.throws(()=>s.harbor.add({...e,sourceTimestamp:'2026-01-01T00:00:00Z'}),/conflicts/);assert.throws(()=>s.harbor.add({...e,eventId:'other'}),/sequence/);assert.throws(()=>s.harbor.event('missing'),e=>e.code==='EVENT_NOT_FOUND');}finally{s.close();}
});
test('reject field-source disguise, invented survey values, incomplete identities and inconsistent counts',()=>{
  for(const patch of [{source:'sensor'},{kind:'measurement'},{siteId:'another-harbor'},{sequence:0},{sequence:1.1},{sequence:Number.MAX_SAFE_INTEGER+1},{sourceTimestamp:'2026-02-30T00:00:00Z'}])assert.throws(()=>harborObservation(event(patch)));
  const e=event();for(const patch of [{rawDraft:1},{correctedDisplacement:1100},{sourceBarge:null},{simulationId:null},{worldSeconds:null},{state:['simulation_running']},{cargo:{...e.payload.cargo,count:3}},{cargo:{...e.payload.cargo,moving:0}},{cargo:{...e.payload.cargo,rows:[e.payload.cargo.rows[0],e.payload.cargo.rows[0]]}},{cargo:{...e.payload.cargo,columns:['invented_units']}}])assert.throws(()=>harborObservation({...e,payload:{...e.payload,...patch}}));
  assert.equal(harborObservation(event({sequence:100001})).sequence,100001);
});
test('source age expires running state; fresh stopped and paused observations are connected but not live',()=>{
  const s=new Store(':memory:');try{const e=event(),t=Date.parse(e.sourceTimestamp);s.harbor.add(e);assert.equal(s.harbor.status(t).live,true);assert.equal(s.harbor.status(t+6000).connection,'stale');assert.equal(s.harbor.status(t+16000).connection,'disconnected');assert.equal(s.harbor.status(t+16000).live,false);
    const stopped={...e,eventId:'stopped',sequence:2,sourceTimestamp:new Date(t+1).toISOString(),payload:{...e.payload,state:'simulation_stopped',simulationId:null,worldSeconds:null}};s.harbor.add(stopped);assert.equal(s.harbor.status(t+1).live,false);assert.equal(s.harbor.status(t+1).connection,'connected');s.harbor.add({...e,eventId:'paused',sequence:3,sourceTimestamp:new Date(t+2).toISOString(),payload:{...e.payload,state:'simulation_paused'}});assert.equal(s.harbor.status(t+2).live,false);
    assert.throws(()=>s.harbor.add({...e,eventId:'future',sequence:4,sourceTimestamp:new Date(Date.now()+10000).toISOString()}),/future/);
  }finally{s.close();}
});
test('late backlog and optional fractional timestamp strings cannot replace newer source state',()=>{
  const s=new Store(':memory:');try{const e=event();s.harbor.add({...e,sourceTimestamp:'2026-01-01T00:00:00.900Z'});s.harbor.add({...e,eventId:'older',sequence:2,sourceTimestamp:'2026-01-01T00:00:00Z'});assert.equal(s.harbor.status().event.eventId,e.eventId);assert.equal(s.harbor.event('older').sourceTimestamp,'2026-01-01T00:00:00Z');assert.equal(s.harbor.status().live,false);}finally{s.close();}
});
test('schema-one database upgrades additively; source and receipt survive restart',()=>{
  const dir=mkdtempSync(join(tmpdir(),'freq-harbor-persistence-')),path=join(dir,'db.sqlite');let s;
  try{const db=new DatabaseSync(path);db.exec('PRAGMA user_version=1; CREATE TABLE retained_marker (value TEXT); INSERT INTO retained_marker VALUES (\'keep\')');db.close();s=new Store(path);const r=s.harbor.add(event());s.close();s=new Store(path);assert.deepEqual(s.harbor.event(r.event.eventId),r.event);assert.equal(s.db.prepare('SELECT value FROM retained_marker').get().value,'keep');assert.equal(s.db.prepare('PRAGMA user_version').get().user_version,3);}finally{s?.close();rmSync(dir,{recursive:true,force:true});}
});

function grainEvent(patch={}){const e=event();return {...e,eventId:'grain-event-1',payload:{...e.payload,version:2,sourceBarge:{id:'source',positionCm:[0,0,0],inventoryCount:622450},receiverBarge:{id:'receiver',positionCm:[6000,0,0],inventoryCount:40157},cargo:null,
  custody:{bodyCount:662607,sourceTonnes:1172.4,inTransitTonnes:0,receiverTonnes:75.6,deliveredTransfers:4},
  fleet:[{actorId:'support_tug',role:'tug',jobId:'survey_support',state:'working',description:'Tug: bow winch facing the receiving barge while cargo loads',reason:null,positionCm:[-6300,-3097,-78]},
    {actorId:'terminal_semi',role:'terminal_semi',jobId:'warehouse_loading',state:'working',description:'Terminal semi one: doorway 2, 3 of 3 loads confirmed; closing up: closing the rear doors (maintenance drums)',reason:null,positionCm:[-185,7000,120]}],...patch}};}
test('version 2 carries grain custody by mass and the fleet jobs without a body row per grain',()=>{
  const s=new Store(':memory:');try{const e=grainEvent(),r=s.harbor.add(e);assert.equal(r.event.payload.version,2);assert.equal(r.event.payload.custody.receiverTonnes,75.6);assert.equal(r.event.payload.fleet[1].state,'working');assert.deepEqual(s.harbor.event(e.eventId),r.event);assert.equal(s.harbor.status(Date.parse(e.sourceTimestamp)).live,true);}finally{s.close();}
  const v1=event();assert.throws(()=>harborObservation({...v1,payload:{...v1.payload,fleet:[]}}),/Unknown field/);assert.throws(()=>harborObservation({...v1,payload:{...v1.payload,sourceBarge:{id:'source',positionCm:[0,0,0],inventoryCount:622450}}}));
  const e=grainEvent(),tug=e.payload.fleet[0];
  for(const patch of [{fleet:undefined},{custody:undefined},{custody:null},{fleet:[tug,tug]},{fleet:[{...tug,state:'idle'}]},{fleet:[{...tug,speedCmPerSec:0}]},{fleet:Array.from({length:25},(_,i)=>({...tug,actorId:'machine_'+i}))},{custody:{...e.payload.custody,receiverTonnes:-1}},{custody:{...e.payload.custody,deliveredTransfers:1.5}},{fleet:[{...tug,description:''}]}])
    assert.throws(()=>harborObservation({...e,payload:Object.fromEntries(Object.entries({...e.payload,...patch}).filter(([,v])=>v!==undefined))}));
  assert.equal(harborObservation({...e,payload:{...e.payload,state:'simulation_stopped',simulationId:null,worldSeconds:null,custody:null,fleet:[]}}).payload.fleet.length,0);
});

async function start(database){
  const child=spawn(process.execPath,['--experimental-sqlite','dist/server.js'],{cwd:new URL('..',import.meta.url),env:{...process.env,FREQ_PORT:'0',FREQ_DB_PATH:database},stdio:['ignore','pipe','pipe']});
  let out='';const address=await new Promise((resolve,reject)=>{const timeout=setTimeout(()=>{child.kill();reject(Error('Server startup timed out'));},10000);child.once('error',reject);child.stdout.on('data',c=>{out+=c;const line=out.split('\n').find(l=>l.includes('"listening"'));if(line){clearTimeout(timeout);resolve(JSON.parse(line).address.port);}});});
  return {base:'http://127.0.0.1:'+address,stop:async()=>{child.kill('SIGTERM');await once(child,'exit');}};
}
test('real API stores and retrieves actual-contract events across restart without creating a survey',async()=>{
  const dir=mkdtempSync(join(tmpdir(),'freq-harbor-http-'));let server;try{server=await start(join(dir,'db.sqlite'));const post=async value=>fetch(server.base+'/v1/harbor/observations',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(value)});const e=event();assert.equal((await fetch(server.base+'/v1/harbor/observations/'+e.eventId)).status,404);const response=await post(e);assert.equal(response.status,200);const receipt=await response.json();assert.equal((await post(e)).status,200);assert.equal((await post({...e,source:'sensor',eventId:'invalid',sequence:2})).status,400);assert.equal((await fetch(server.base+'/harbor')).status,200);assert.deepEqual((await (await fetch(server.base+'/v1/surveys')).json()).surveys,[]);await server.stop();server=await start(join(dir,'db.sqlite'));assert.deepEqual((await (await fetch(server.base+'/v1/harbor/observations/'+e.eventId)).json()).event,receipt.event);assert.equal((await (await fetch(server.base+'/v1/harbor/status')).json()).storedObservations,1);}finally{await server?.stop();rmSync(dir,{recursive:true,force:true});}
});
