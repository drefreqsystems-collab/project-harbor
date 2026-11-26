import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtempSync,rmSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {spawn} from 'node:child_process';
import {once} from 'node:events';
import {DatabaseSync} from 'node:sqlite';
import {Store} from '../dist/store.js';
import {surveyRunObservation} from '../dist/survey-runs.js';
import {DRAFT_STATIONS,SURVEY_PHASES} from '../dist/survey-run-contract.js';

// Explicit isolated contract fixtures; never written to a live service/database.
function observation(sequence=1,phase='pre_survey',phaseStatus='running',patch={}){
  const observedAt=new Date(Date.now()-1000+sequence).toISOString();
  return {eventId:'isolated-survey-'+sequence,schemaVersion:1,source:'unreal_simulation',vesselId:'isolated-vessel',sequence,observedAt,scanStartedAt:observedAt,scanCompletedAt:observedAt,phase,phaseStatus,blockers:[],
    modelDefinition:{description:'Isolated simulation fixture; effective lightship calibrated to its saved baseline, not field specifications.',densitySource:'Explicit isolated fresh-water fixture',lightshipCenterLocalCm:[0,0,0],otherWeightCenterLocalCm:[0,0,100],fore:{interiorMinLocalCm:[-1500,-500,0],interiorMaxLocalCm:[-500,500,1000],maximumFlowM3PerSec:2},aft:{interiorMinLocalCm:[500,-500,0],interiorMaxLocalCm:[1500,500,1000],maximumFlowM3PerSec:2},holdCapacityM3:200,holdFillMethod:'Isolated measured occupied hold volume / cavity capacity'},
    hullPose:{positionCm:[123.456789,0,200],rotationDeg:[0,35,0]},
    surveyResult:phase==='final_survey'&&phaseStatus==='complete'?{baselineDisplacedTonnes:90,finalDisplacedTonnes:90,ballastChangeTonnes:0,otherWeightChangeTonnes:0,calculatedCargoChangeTonnes:0,physicalCargoChangeTonnes:0,differenceTonnes:0}:null,
    measurementBasis:'Current drafts are calculated from hull geometry and water; initial/final LiDAR readings retain their original sampledAt values.',
    draftStations:DRAFT_STATIONS.map(stationId=>({stationId,draftM:3,waterZCm:200,keelWorldCm:[0,0,-100],sensorOriginCm:[0,0,400],hullReturnCm:[0,0,-100],sampledAt:observedAt,valid:true,reason:null})),
    measurements:{meanDraftM:3,listDeg:0,trimM:0,sourceCargoTonnes:90,inTransitCargoTonnes:10,receiverCargoTonnes:0,cargoChangeTonnes:0,holdFillPercent:0},
    model:{waterDensityKgM3:1000,lightshipTonnes:40,otherWeightTonnes:10,hydrostaticsMethod:'isolated rectangular hull test fixture',valid:true,reason:null},
    ballast:{fore:{capacityM3:100,contentM3:20,flowM3PerSec:0,centerOfMassCm:[-100,0,0]},aft:{capacityM3:100,contentM3:20,flowM3PerSec:0,centerOfMassCm:[100,0,0]}},...patch};
}
function throughTrim(store){let sequence=1;const history=Date.now()-60000;const record=(phase,status)=>{const input=observation(sequence++,phase,status),time=new Date(history+sequence).toISOString();input.observedAt=input.scanStartedAt=input.scanCompletedAt=time;input.draftStations=input.draftStations.map(s=>({...s,sampledAt:time}));store.surveyRuns.add('isolated-run',input);};for(const phase of SURVEY_PHASES.slice(0,-1)){record(phase,'running');record(phase,'complete');}record('final_survey','running');return sequence;}

test('survey retry retains exact values and receipts across restart; event and sequence conflicts reject',()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-run-'));let store=new Store(join(dir,'test.sqlite'));
  try{
    const input=observation(),receipt=store.surveyRuns.add('isolated-run',input);
    assert.deepEqual(receipt.observation,{...input,runId:'isolated-run',receivedAt:receipt.observation.receivedAt});
    assert.deepEqual(store.surveyRuns.add('isolated-run',input),{...receipt,duplicate:true});
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...input,blockers:['changed']}),e=>e.code==='EVENT_CONFLICT');
    assert.throws(()=>store.surveyRuns.add('other-run',input),e=>e.code==='EVENT_CONFLICT');
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...input,eventId:'different-event'}),e=>e.code==='SEQUENCE_CONFLICT');
    store.close();store=new Store(join(dir,'test.sqlite'));
    assert.deepEqual(store.surveyRuns.observation('isolated-run',input.eventId),receipt.observation);
    assert.equal(store.surveyRuns.read('isolated-run').observationCount,1);
    assert.deepEqual(store.surveyRuns.add('isolated-run',input),{...receipt,duplicate:true});
    assert.equal(store.events().length,0);assert.equal(store.listSurveys().length,0);
  }finally{store.close();rmSync(dir,{recursive:true,force:true});}
});

test('strict simulation observation contract rejects absent, malformed and contradictory readings',()=>{
  const good=observation();assert.deepEqual(surveyRunObservation(good),good);
  for(const patch of [{source:'sensor'},{source:'simulated'},{schemaVersion:2},{sequence:1.2},{sequence:0},{phase:'source_scan_ready'},{phaseStatus:'accepted'},{phaseStatus:['running']},{blockers:null},{phaseStatus:'fault'},{phaseStatus:'complete',blockers:['not ready']},{draftStations:good.draftStations.slice(1)},{observedAt:new Date(Date.now()+20000).toISOString()}])assert.throws(()=>surveyRunObservation({...good,...patch}));
  for(const key of Object.keys(good.measurements)){const copy=structuredClone(good);delete copy.measurements[key];assert.throws(()=>surveyRunObservation(copy),/required/);}
  for(const key of ['modelDefinition','hullPose','surveyResult','measurementBasis']){const copy=structuredClone(good);delete copy[key];assert.throws(()=>surveyRunObservation(copy),/required/);}
  for(const patch of [{hullPose:{...good.hullPose,rotationDeg:[0,NaN,0]}},{hullPose:{positionCm:null,rotationDeg:[0,0,0]}},{hullPose:{...good.hullPose,rotationDeg:[0,0]}},{measurementBasis:''},{modelDefinition:{...good.modelDefinition,holdCapacityM3:0}},{modelDefinition:{...good.modelDefinition,densitySource:null}},{modelDefinition:{...good.modelDefinition,lightshipCenterLocalCm:[0,Infinity,0]}},{modelDefinition:{...good.modelDefinition,fore:{...good.modelDefinition.fore,maximumFlowM3PerSec:-1}}},{modelDefinition:{...good.modelDefinition,aft:{...good.modelDefinition.aft,interiorMaxLocalCm:good.modelDefinition.aft.interiorMinLocalCm}}}])assert.throws(()=>surveyRunObservation({...good,...patch}));
  for(const value of [NaN,Infinity,'3',undefined])assert.throws(()=>surveyRunObservation({...good,measurements:{...good.measurements,meanDraftM:value}}));
  assert.throws(()=>surveyRunObservation({...good,draftStations:[good.draftStations[1],...good.draftStations.slice(1)]}),/fore_port/);
  assert.throws(()=>surveyRunObservation({...good,draftStations:Array(6)}));
  assert.throws(()=>surveyRunObservation({...good,draftStations:good.draftStations.map(s=>({...s,draftM:null}))}),/valid draft station/);
  assert.throws(()=>surveyRunObservation({...good,model:{...good.model,hydrostaticsMethod:null}}),/valid model/);
  assert.throws(()=>surveyRunObservation({...good,ballast:{...good.ballast,fore:{...good.ballast.fore,contentM3:101}}}),/exceed/);
  assert.throws(()=>surveyRunObservation({...good,draftStations:good.draftStations.map(s=>({...s,sampledAt:new Date(Date.parse(good.observedAt)+1).toISOString()}))}),/after/);
});

test('wave separation preserves signed measured values and rejects inconsistent or incomplete pairs',()=>{
  const original=observation(),withStation=patch=>({...original,draftStations:original.draftStations.map((station,index)=>index===0?{...station,...patch}:station)});
  assert.equal(Object.hasOwn(surveyRunObservation(original).draftStations[0],'waterSurfaceZCm'),false);
  assert.equal(Object.hasOwn(surveyRunObservation(original).draftStations[0],'waveHeightCm'),false);
  for(const wave of [25.125,-73.75,0]){
    const input=withStation({waterSurfaceZCm:200+wave,waveHeightCm:wave}),parsed=surveyRunObservation(JSON.parse(JSON.stringify(input)));
    assert.deepEqual(parsed,input);assert.equal(parsed.draftStations[0].waterZCm,200);assert.equal(parsed.draftStations[0].draftM,3);
  }
  for(const patch of [{waterSurfaceZCm:null,waveHeightCm:null},{waterSurfaceZCm:null},{waveHeightCm:null}])assert.deepEqual(surveyRunObservation(withStation(patch)),withStation(patch));
  for(const patch of [{waterSurfaceZCm:225,waveHeightCm:24},{waterSurfaceZCm:225},{waveHeightCm:25},{waterSurfaceZCm:null,waveHeightCm:25},{waterSurfaceZCm:225,waveHeightCm:null},{waterZCm:null,waterSurfaceZCm:225,waveHeightCm:25},{waterSurfaceZCm:NaN,waveHeightCm:25},{waterSurfaceZCm:225,waveHeightCm:Infinity},{waterSurfaceZCm:undefined,waveHeightCm:null},{waterSurfaceZCm:'225',waveHeightCm:25}])assert.throws(()=>surveyRunObservation(withStation(patch)));
  const tolerated=withStation({waterSurfaceZCm:225,waveHeightCm:25.005});assert.deepEqual(surveyRunObservation(tolerated),tolerated,'Numerical tolerance does not rewrite original numbers');
  assert.throws(()=>surveyRunObservation(withStation({waterSurfaceZCm:225,waveHeightCm:25.011})),/0.01 cm/);
});

test('missing observations persist as explicit nulls and named blockers, never zero or completion',()=>{
  const store=new Store(':memory:');try{
    const input=observation(1,'pre_survey','waiting');
    input.modelDefinition=input.hullPose=input.surveyResult=input.measurementBasis=null;
    for(const key of Object.keys(input.measurements))input.measurements[key]=null;
    input.draftStations=input.draftStations.map(s=>({...s,draftM:null,waterZCm:null,keelWorldCm:null,sensorOriginCm:null,hullReturnCm:null,sampledAt:null,valid:false,reason:'Waiting for actual sensor return'}));
    input.model={waterDensityKgM3:null,lightshipTonnes:null,otherWeightTonnes:null,hydrostaticsMethod:null,valid:false,reason:'Hull model unavailable'};
    input.ballast={fore:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null},aft:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null}};
    input.blockers=['Waiting for six draft stations and hull data'];store.surveyRuns.add('isolated-run',input);
    const state=store.surveyRuns.read('isolated-run');assert.deepEqual(state.latest.measurements,input.measurements);
    assert.equal(state.phases[0].phaseStatus,'waiting');assert.ok(state.phases.slice(1).every(p=>p.phaseStatus===null));
    assert.equal(state.latest.draftStations[0].reason,'Waiting for actual sensor return');
    for(const key of ['modelDefinition','hullPose','surveyResult','measurementBasis'])assert.equal(state.latest[key],null);
    assert.equal(state.ballastSummary[0].noAdjustmentRecorded,null);
  }finally{store.close();}
});

test('cargo session association is optional and nullable but only stores the native prefix verbatim',()=>{
  const store=new Store(':memory:');try{
    assert.equal(Object.hasOwn(surveyRunObservation(observation()),'cargoSessionPrefix'),false);
    assert.equal(surveyRunObservation({...observation(),cargoSessionPrefix:null}).cargoSessionPrefix,null);
    for(const cargoSessionPrefix of ['',false,123,undefined,'a'.repeat(161)])assert.throws(()=>surveyRunObservation({...observation(),cargoSessionPrefix}));
    const input={...observation(),cargoSessionPrefix:'waterreset-native-exact-session-'};
    const receipt=store.surveyRuns.add('isolated-run',input);assert.equal(receipt.observation.cargoSessionPrefix,input.cargoSessionPrefix);assert.equal(store.surveyRuns.read('isolated-run').latest.cargoSessionPrefix,input.cargoSessionPrefix);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...input,cargoSessionPrefix:'waterreset-another-session-'}),e=>e.code==='EVENT_CONFLICT');
  }finally{store.close();}
});

test('simulated cargo uses the durable native run, receiver and prefix without creating a sample survey',()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-native-cargo-')),path=join(dir,'test.sqlite');let store=new Store(path);
  try{
    store.surveyRuns.add('isolated-run',observation(1,'pre_survey','running',{cargoSessionPrefix:'native-cargo-'}));
    const scan={eventId:'native-scan',jobId:'isolated-run',vesselId:'isolated-vessel',source:'simulated',sourceTimestamp:new Date().toISOString(),kind:'lidar_scan',payload:{operationId:'native-cargo-transfer-1',cargoId:'original-physical-cargo',phaseId:'source_scan_ready',scanSchemaVersion:'freq-lidar-v1',sourceBounds:{minX:0,minY:0,minZ:0,maxX:10,maxY:10,maxZ:10},pointCount:2,pointsCm:[[1,2,3],[4,5,6]],surfaceTopZCm:6}};
    assert.throws(()=>store.addEvent({...scan,jobId:'absent-run'}),e=>e.code==='SURVEY_RUN_NOT_FOUND');
    assert.throws(()=>store.addEvent({...scan,vesselId:'another-vessel'}),/vessel does not match/);
    assert.throws(()=>store.addEvent({...scan,payload:{...scan.payload,operationId:'another-run-transfer-1'}}),/does not belong/);
    for(const source of ['manual','imported'])assert.throws(()=>store.addEvent({...scan,source}),/source "sensor" or "simulated"/);
    assert.throws(()=>store.addEvent({...scan,source:'sensor'}),e=>e.code==='SURVEY_NOT_FOUND','A native simulation run cannot silently become a field-sensor survey');
    const receipt=store.addEvent(scan);
    assert.deepEqual(receipt.event,{...scan,receivedAt:receipt.event.receivedAt});
    assert.deepEqual(store.addEvent(scan),{...receipt,duplicate:true});
    const phases=['crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'];
    const phase=phaseId=>({...scan,eventId:'native-'+phaseId,kind:'cargo_phase',payload:{operationId:scan.payload.operationId,cargoId:scan.payload.cargoId,phaseId,detail:'Isolated physical transition contract fixture'}});
    assert.throws(()=>store.addEvent(phase('receiver_release')),/out of order/);
    assert.throws(()=>store.addEvent({...phase(phases[0]),payload:{...phase(phases[0]).payload,cargoId:'replacement-cargo'}}),/cargo identity/);
    for(const phaseId of phases)store.addEvent(phase(phaseId));
    assert.equal(store.events('isolated-run').length,6);
    assert.equal(store.lidarStatus('isolated-run').operationState,'complete');
    assert.equal(store.lidarStatus('isolated-run').scan.source,'simulated');
    assert.equal(store.surveyRuns.totals('isolated-run').cargoTransfer.completedCount,1,'Run-owned receipts count even when event IDs do not share the cargo prefix');
    assert.equal(store.listSurveys().length,0,'No corrected-displacement fixture was created');
    assert.throws(()=>store.addEvent({...scan,payload:{...scan.payload,surfaceTopZCm:7}}),e=>e.code==='EVENT_CONFLICT');
    const retained=store.events('isolated-run');store.close();store=new Store(path);
    assert.deepEqual(store.events('isolated-run'),retained);
    assert.equal(store.surveyRuns.totals('isolated-run').cargoTransfer.completedCount,1);
    assert.deepEqual(store.addEvent(scan),{...receipt,duplicate:true});
    assert.deepEqual(store.lidarStatus('isolated-run').scan.payload.pointsCm,scan.payload.pointsCm);
    assert.equal(store.listSurveys().length,0);
  }finally{store.close();rmSync(dir,{recursive:true,force:true});}
});

test('run sequence, vessel and all six phase completions stay ordered without skipped or reopened phases',()=>{
  const store=new Store(':memory:');try{
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(2)),e=>e.code==='SEQUENCE_ORDER');
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(1,'crane_position')),/begin with pre_survey/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(1,'pre_survey','complete')),/observed before/);
    store.surveyRuns.add('isolated-run',observation(1));
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(2,'ballast_adjustment')),/previous survey phase/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(2,'crane_position')),/skip/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(2,'pre_survey','running',{vesselId:'other-vessel'})),/vessel identity/);
    store.surveyRuns.add('isolated-run',observation(2,'pre_survey','complete'));
    assert.throws(()=>store.surveyRuns.add('isolated-run',observation(3)),/reopen/);
    assert.equal(store.surveyRuns.read('isolated-run').observationCount,2);
  }finally{store.close();}
});

test('final completion requires all prior completions and valid data from one completed six-station scan window',()=>{
  const store=new Store(':memory:');try{
    const sequence=throughTrim(store),final=observation(sequence,'final_survey','complete');
    for(const key of ['modelDefinition','hullPose','surveyResult','measurementBasis'])assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,[key]:null}),new RegExp('requires '+key));
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,measurements:{...final.measurements,cargoChangeTonnes:null}}),/requires all measurements/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,model:{...final.model,valid:false,reason:'Calibration unavailable'}}),/valid model/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,ballast:{...final.ballast,fore:{...final.ballast.fore,capacityM3:null}}}),/requires all measurements/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,scanStartedAt:null,scanCompletedAt:null}),/completed six-station scan window/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,draftStations:final.draftStations.map(s=>({...s,sampledAt:new Date(Date.parse(final.observedAt)-6000).toISOString()}))}),/scan window/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,scanStartedAt:new Date(Date.parse(final.observedAt)-120000).toISOString()}),/after trim correction/);
    // One drone visits the six stations sequentially. Original sample times can
    // span more than five seconds and must stay inside the real completed sweep.
    final.scanStartedAt=new Date(Date.parse(final.observedAt)-30000).toISOString();
    final.draftStations=final.draftStations.map((station,index)=>({...station,sampledAt:new Date(Date.parse(final.scanStartedAt)+index*5000).toISOString()}));
    const receipt=store.surveyRuns.add('isolated-run',final);const state=store.surveyRuns.read('isolated-run');
    assert.deepEqual(receipt.observation.draftStations.map(s=>s.sampledAt),final.draftStations.map(s=>s.sampledAt));
    assert.equal(state.observationCount,12);assert.deepEqual(state.phases.map(p=>p.phase),SURVEY_PHASES);assert.ok(state.phases.every(p=>p.phaseStatus==='complete'));
    assert.equal(store.events().length,0);assert.equal(store.db.prepare('SELECT COUNT(*) AS n FROM reports').get().n,0);
  }finally{store.close();}
});

test('final reconciliation subtracts ballast and other weight, preserves discrepancy, and rejects arithmetic mismatch',()=>{
  const store=new Store(':memory:');try{
    const sequence=throughTrim(store),final=observation(sequence,'final_survey','complete');
    final.surveyResult={baselineDisplacedTonnes:100,finalDisplacedTonnes:162,ballastChangeTonnes:10,otherWeightChangeTonnes:2,calculatedCargoChangeTonnes:50,physicalCargoChangeTonnes:49.5,differenceTonnes:0.5};
    assert.throws(()=>surveyRunObservation({...observation(),surveyResult:final.surveyResult}),/remain null/);
    assert.throws(()=>surveyRunObservation({...final,phaseStatus:'running'}),/remain null/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,surveyResult:{...final.surveyResult,calculatedCargoChangeTonnes:62}}),/arithmetic/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,surveyResult:{...final.surveyResult,differenceTonnes:-0.5}}),/arithmetic/);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,surveyResult:{...final.surveyResult,physicalCargoChangeTonnes:null}}),/must be supplied/);
    const receipt=store.surveyRuns.add('isolated-run',final);
    assert.deepEqual(receipt.observation.surveyResult,final.surveyResult);
    assert.deepEqual(store.surveyRuns.add('isolated-run',final),{...receipt,duplicate:true});
    assert.deepEqual(store.surveyRuns.read('isolated-run').latest.modelDefinition,final.modelDefinition);
    assert.throws(()=>store.surveyRuns.add('isolated-run',{...final,hullPose:{...final.hullPose,positionCm:[123,0,0]}}),e=>e.code==='EVENT_CONFLICT');
    // Discharge, ballast drain and other-weight removal are signed changes.
    const discharge={baselineDisplacedTonnes:162,finalDisplacedTonnes:100,ballastChangeTonnes:-10,otherWeightChangeTonnes:-2,calculatedCargoChangeTonnes:-50,physicalCargoChangeTonnes:-49.5,differenceTonnes:-0.5};
    assert.deepEqual(surveyRunObservation({...final,surveyResult:discharge}).surveyResult,discharge);
  }finally{store.close();}
});

test('ballast summary explains only persisted unchanged contents and zero flows, not a cancelled transfer',()=>{
  const store=new Store(':memory:');try{
    store.surveyRuns.add('isolated-run',observation(1));store.surveyRuns.add('isolated-run',observation(2,'pre_survey','complete'));
    store.surveyRuns.add('isolated-run',observation(3,'ballast_adjustment'));
    assert.equal(store.surveyRuns.read('isolated-run').ballastSummary[0].noAdjustmentRecorded,null);
    store.surveyRuns.add('isolated-run',observation(4,'ballast_adjustment'));
    assert.equal(store.surveyRuns.read('isolated-run').ballastSummary[0].noAdjustmentRecorded,true);
    const moved=observation(5,'ballast_adjustment');moved.ballast.fore.contentM3=19;moved.ballast.fore.flowM3PerSec=-1;moved.ballast.aft.contentM3=21;moved.ballast.aft.flowM3PerSec=1;store.surveyRuns.add('isolated-run',moved);
    store.surveyRuns.add('isolated-run',observation(6,'ballast_adjustment','complete'));
    const summary=store.surveyRuns.read('isolated-run').ballastSummary[0];assert.equal(summary.noAdjustmentRecorded,false);assert.equal(summary.tanks.fore.changeM3,0);assert.equal(summary.tanks.fore.contentUnchanged,false);assert.equal(summary.tanks.fore.flowAlwaysZero,false);
  }finally{store.close();}
});

test('ballast completion summary retains actual trim/list and does not complete running, faulted or missing measurements',()=>{
  const store=new Store(':memory:');try{
    store.surveyRuns.add('isolated-run',observation(1));store.surveyRuns.add('isolated-run',observation(2,'pre_survey','complete'));
    store.surveyRuns.add('isolated-run',observation(3,'ballast_adjustment'));store.surveyRuns.add('isolated-run',observation(4,'ballast_adjustment'));
    let summary=store.surveyRuns.read('isolated-run').ballastSummary[0];assert.equal(summary.phaseStatus,'running');assert.equal(summary.completion,null);assert.equal(summary.noAdjustmentRecorded,true);
    store.surveyRuns.add('isolated-run',observation(5,'ballast_adjustment','fault',{blockers:['Native measured limit fault']}));
    summary=store.surveyRuns.read('isolated-run').ballastSummary[0];assert.equal(summary.phaseStatus,'fault');assert.equal(summary.completion,null);assert.equal(summary.noAdjustmentRecorded,true);
    const final=observation(6,'ballast_adjustment','complete');final.measurements.trimM=0.012345;final.measurements.listDeg=-0.123456;
    const receipt=store.surveyRuns.add('isolated-run',final);summary=store.surveyRuns.read('isolated-run').ballastSummary[0];
    assert.equal(summary.phaseStatus,'complete');assert.equal(summary.noAdjustmentRecorded,true);assert.deepEqual(summary.completion,{eventId:final.eventId,sequence:6,observedAt:final.observedAt,trimM:0.012345,listDeg:-0.123456});assert.equal(summary.tanks.fore.finalContentM3,20);assert.equal(summary.tanks.aft.finalContentM3,20);
    const later=observation(7,'ballast_adjustment','complete');later.measurements.trimM=0.019;store.surveyRuns.add('isolated-run',later);
    assert.deepEqual(store.surveyRuns.read('isolated-run').ballastSummary[0].completion,summary.completion,'Later heartbeat does not replace the actual first completion readings');
    assert.deepEqual(store.surveyRuns.observation('isolated-run',final.eventId),receipt.observation);
    store.surveyRuns.add('isolated-run',observation(8,'crane_position'));store.surveyRuns.add('isolated-run',observation(9,'crane_position','complete'));store.surveyRuns.add('isolated-run',observation(10,'cargo_load'));store.surveyRuns.add('isolated-run',observation(11,'cargo_load','complete'));store.surveyRuns.add('isolated-run',observation(12,'trim_correction'));
    const missing=observation(13,'trim_correction','complete');missing.measurements.trimM=null;missing.measurements.listDeg=null;store.surveyRuns.add('isolated-run',missing);
    const historical=store.surveyRuns.read('isolated-run').ballastSummary[1];assert.equal(historical.phaseStatus,'complete');assert.equal(historical.completion.trimM,null);assert.equal(historical.completion.listDeg,null);assert.equal(historical.noAdjustmentRecorded,true);
  }finally{store.close();}
});

test('pre-extension original receipts remain readable and exactly retryable without rewriting missing fields',()=>{
  const store=new Store(':memory:');try{
    const original=observation();for(const key of ['modelDefinition','hullPose','surveyResult','measurementBasis'])delete original[key];
    const sorted=value=>Array.isArray(value)?value.map(sorted):value&&typeof value==='object'?Object.fromEntries(Object.keys(value).sort().map(key=>[key,sorted(value[key])])):value;
    const receivedAt='2026-09-09T00:00:00.000Z';store.db.prepare('INSERT INTO survey_run_observations VALUES (?,?,?,?,?,?,?,?)').run(original.eventId,'legacy-run',original.sequence,original.phase,original.phaseStatus,original.observedAt,JSON.stringify(sorted(original)),receivedAt);
    assert.deepEqual(store.surveyRuns.add('legacy-run',original),{observation:{...original,runId:'legacy-run',receivedAt},duplicate:true});
    assert.equal(Object.hasOwn(store.surveyRuns.read('legacy-run').latest,'modelDefinition'),false);
    assert.throws(()=>store.surveyRuns.add('new-run',{...original,eventId:'new-missing-fields'}),/required/);
  }finally{store.close();}
});

test('latest run and freshness use original observation time, including a delayed earlier run',()=>{
  const store=new Store(':memory:');try{
    const input=observation(),t=Date.parse(input.observedAt);store.surveyRuns.add('newer-run',input);
    const old=observation(1,'pre_survey','running',{eventId:'older-run-event',observedAt:new Date(t-10000).toISOString()});old.scanStartedAt=old.scanCompletedAt=old.observedAt;old.draftStations=old.draftStations.map(s=>({...s,sampledAt:old.observedAt}));store.surveyRuns.add('older-run',old);
    assert.equal(store.surveyRuns.latest(t).runId,'newer-run');assert.equal(store.surveyRuns.latest(t).freshness,'fresh');
    assert.equal(store.surveyRuns.read('newer-run',t+5001).freshness,'stale');assert.equal(store.surveyRuns.read('newer-run',t+15001).freshness,'disconnected');assert.equal(store.surveyRuns.read('newer-run',t-1).freshness,'future');
    assert.equal(store.surveyRuns.list().length,2);assert.throws(()=>store.surveyRuns.read('missing'),e=>e.code==='SURVEY_RUN_NOT_FOUND');
  }finally{store.close();}
});

test('schema-three migration preserves an existing schema-two cargo event exactly',()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-migration-')),path=join(dir,'test.sqlite');let store;
  try{const db=new DatabaseSync(path);db.exec('PRAGMA user_version=2; CREATE TABLE events (id TEXT PRIMARY KEY,job_id TEXT NOT NULL,body TEXT NOT NULL,received_at TEXT NOT NULL)');db.prepare('INSERT INTO events VALUES (?,?,?,?)').run('retained','old-job',JSON.stringify({eventId:'retained',kind:'lidar_scan',payload:{pointCount:266}}),'2026-09-07T00:00:00Z');db.close();
    store=new Store(path);assert.equal(store.db.prepare('PRAGMA user_version').get().user_version,3);assert.deepEqual(store.event('retained'),{eventId:'retained',kind:'lidar_scan',payload:{pointCount:266},receivedAt:'2026-09-07T00:00:00Z'});assert.equal(store.surveyRuns.list().length,0);
  }finally{store?.close();rmSync(dir,{recursive:true,force:true});}
});

async function launch(db){const child=spawn(process.execPath,['--experimental-sqlite','dist/server.js'],{cwd:new URL('..',import.meta.url),env:{...process.env,FREQ_PORT:'0',FREQ_DB_PATH:db},stdio:['ignore','pipe','pipe']});let output='';const port=await new Promise((resolve,reject)=>{const timer=setTimeout(()=>{child.kill();reject(Error('API startup timed out'));},10000);child.once('error',reject);child.stdout.on('data',chunk=>{output+=chunk;const line=output.split('\n').find(line=>line.includes('"listening"'));if(line){clearTimeout(timer);resolve(JSON.parse(line).address.port);}});});return {url:'http://127.0.0.1:'+port,child,stop:async()=>{const done=once(child,'exit');child.kill('SIGTERM');await done;}};}
test('real survey-run HTTP route preserves water reference and signed waves through retry, readback and restart',async()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-http-'));let live;
  try{live=await launch(join(dir,'test.sqlite'));const input=observation(),path='/v1/survey-runs/isolated-run/observations';
    input.measurementBasis='Quasi-static drafts use the actual mean water reference. Instantaneous surface and signed native wave height remain separate; LiDAR times are retained.';
    input.draftStations=input.draftStations.map((station,index)=>({...station,waterSurfaceZCm:station.waterZCm+(index%2===0?25.125:-73.75),waveHeightCm:index%2===0?25.125:-73.75}));
    assert.equal((await fetch(live.url+'/v1/survey-runs/latest')).status,404);
    const post=async value=>fetch(live.url+path,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(value)});
    let response=await post(input);assert.equal(response.status,200);const receipt=await response.json();
    response=await post(input);assert.deepEqual(await response.json(),{...receipt,duplicate:true});
    assert.equal((await post({...input,blockers:['conflict']})).status,409);
    assert.deepEqual((await(await fetch(live.url+'/v1/survey-runs/isolated-run')).json()).latest,receipt.observation);
    assert.equal((await(await fetch(live.url+'/v1/events')).json()).events.length,0);
    await live.stop();live=await launch(join(dir,'test.sqlite'));
    assert.deepEqual((await(await fetch(live.url+path+'/'+input.eventId)).json()).observation,receipt.observation);
    assert.equal((await(await fetch(live.url+'/v1/survey-runs')).json()).runs.length,1);
    assert.equal((await(await fetch(live.url+'/health')).json()).schemaVersion,3);
  }finally{if(live?.child.exitCode===null)await live.stop();rmSync(dir,{recursive:true,force:true});}
});

test('optional sensor block records the drone job exactly and rejects contradictions',()=>{
  const good=observation(1,'pre_survey','running');
  assert.doesNotThrow(()=>surveyRunObservation(good),'older senders without a sensor block remain valid');
  assert.doesNotThrow(()=>surveyRunObservation({...good,sensor:null}));
  const sensor={role:'hull_station',state:'in_transit',stationId:'mid_port',stationIndex:3,stationCount:6,positionCm:[0,-850,1590],targetCm:[-4300,1680,990],speedCmPerSec:300,description:'Drone flying to station 3 of 6 (mid_port)'};
  const accepted=surveyRunObservation({...good,sensor});
  assert.deepEqual(accepted.sensor,sensor,'the recorded sensor block is retained verbatim');
  assert.doesNotThrow(()=>surveyRunObservation({...good,sensor:{...sensor,role:'cargo_scan',state:'holding_at_origin',stationId:null,stationIndex:null,targetCm:null,description:'Drone holding at the cargo scan position between transfers'}}));
  const stationHold={...sensor,role:'standby',state:'holding_position',stationId:null,stationIndex:null,targetCm:null,speedCmPerSec:0,description:'Drone standing by at completed hull station 6 of 6 (aft starboard)'};
  assert.deepEqual(surveyRunObservation({...good,sensor:stationHold}).sensor,stationHold,'completed-station standby remains distinct from cargo-origin standby');
  assert.doesNotThrow(()=>surveyRunObservation({...good,sensor:{...sensor,state:'unavailable',stationId:null,stationIndex:null,positionCm:null,targetCm:null,speedCmPerSec:null,description:'Scanner drone unavailable'}}));
  for(const patch of [{role:'pilot'},{state:'flying'},{stationCount:5},{stationId:'bow'},{stationIndex:4},{stationId:null},{stationIndex:null},{targetCm:null},{positionCm:null},{description:''},{speedCmPerSec:-1},{extra:true}])assert.throws(()=>surveyRunObservation({...good,sensor:{...sensor,...patch}}),'sensor patch must reject: '+JSON.stringify(patch));
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-sensor-'));const store=new Store(join(dir,'test.sqlite'));
  try{
    const receipt=store.surveyRuns.add('isolated-sensor-run',{...good,sensor});
    assert.deepEqual(store.surveyRuns.read('isolated-sensor-run').latest.sensor,sensor,'the stored latest observation carries the sensor block');
    store.surveyRuns.add('isolated-station-hold',{...good,eventId:'completed-station-hold',sensor:stationHold});
    assert.deepEqual(store.surveyRuns.read('isolated-station-hold').latest.sensor,stationHold,'the new additive state and actual position are stored verbatim');
  } finally {store.close();rmSync(dir,{recursive:true,force:true});}
});

function supportTruck(patch={}){
  return {actorId:'service_truck_dispatch',role:'service_truck',state:'moving',positionCm:[-5700.125,11438.8,120.9],targetCm:[-4700,11438.8,120.9],speedCmPerSec:125.125,reason:null,description:'Survey support moving to station',...patch};
}

test('optional supporting actors retain legacy unknowns and reject contradictory or duplicate actor states',()=>{
  const good=observation();
  assert.equal(Object.hasOwn(surveyRunObservation(good),'supportingActors'),false);
  for(const supportingActors of [null,[]])assert.deepEqual(surveyRunObservation({...good,supportingActors}).supportingActors,supportingActors);
  const actor=supportTruck();assert.deepEqual(surveyRunObservation({...good,supportingActors:[actor]}).supportingActors,[actor]);
  for(const patch of [{actorId:''},{role:'access_gate'},{state:'departed'},{positionCm:null},{targetCm:null},{speedCmPerSec:null},{speedCmPerSec:-1},{speedCmPerSec:Infinity},{reason:''},{description:''},{extra:true},{state:'waiting'},{state:'blocked'},{state:'unavailable'},{state:'complete'},{state:'complete',targetCm:null}]){
    assert.throws(()=>surveyRunObservation({...good,supportingActors:[{...actor,...patch}]}),'reject actor patch '+JSON.stringify(patch));
  }
  const unavailable=supportTruck({state:'unavailable',positionCm:null,targetCm:null,speedCmPerSec:null,reason:'Service truck geometry unavailable',description:'Survey support unavailable'});
  assert.deepEqual(surveyRunObservation({...good,supportingActors:[unavailable]}).supportingActors,[unavailable]);
  assert.throws(()=>surveyRunObservation({...good,supportingActors:[{...unavailable,speedCmPerSec:0}]}));
  for(const state of ['waiting','blocked'])assert.doesNotThrow(()=>surveyRunObservation({...good,supportingActors:[supportTruck({state,speedCmPerSec:0,reason:'Route clearance pending'})]}));
  assert.doesNotThrow(()=>surveyRunObservation({...good,supportingActors:[supportTruck({state:'returning'})]}));
  assert.doesNotThrow(()=>surveyRunObservation({...good,supportingActors:[supportTruck({state:'complete',targetCm:null,speedCmPerSec:0})]}));
  for(const supportingActors of [undefined,{},[actor,actor],Array.from({length:25},(_,i)=>({...actor,actorId:'truck_'+i}))])assert.throws(()=>surveyRunObservation({...good,supportingActors}));
  // The September 21 landside fleet: nineteen actors (three trucks, four semis, ten forklifts, the maintenance-stand machine, the tug) are accepted; the cap is 24.
  assert.equal(surveyRunObservation({...good,supportingActors:Array.from({length:19},(_,i)=>({...actor,actorId:'fleet_'+i}))}).supportingActors.length,19);
  assert.equal(surveyRunObservation({...good,supportingActors:Array.from({length:24},(_,i)=>({...actor,actorId:'fleet_'+i}))}).supportingActors.length,24);
  const absent={...actor};delete absent.reason;assert.throws(()=>surveyRunObservation({...good,supportingActors:[absent]}));
});

test('real HTTP actor changes persist under the same survey job through retry and restart without advancing survey phases',async()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-supporting-actor-http-'));let live;
  try{
    live=await launch(join(dir,'test.sqlite'));
    const route='/v1/survey-runs/isolated-actor-run/observations',receipts=[];
    const actors=[
      supportTruck({state:'waiting',targetCm:null,speedCmPerSec:0,reason:'Waiting for Pre-Survey dispatch'}),
      supportTruck(),
      supportTruck({state:'working',positionCm:[-4700,11438.8,120.9],targetCm:null,speedCmPerSec:0,description:'Survey support on station'}),
      supportTruck({state:'returning',positionCm:[-4900.5,11438.8,120.9],targetCm:[-5700.125,11438.8,120.9],description:'Survey support returning to dispatch'}),
      supportTruck({state:'complete',targetCm:null,speedCmPerSec:0,description:'Survey support back at dispatch'})
    ];
    for(const [index,actor] of actors.entries()){
      const input=observation(index+1,'pre_survey','running',{cargoSessionPrefix:'isolated-actor-cargo-',supportingActors:[actor]});
      const post=body=>fetch(live.url+route,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});
      const response=await post(input);assert.equal(response.status,200);const receipt=await response.json();receipts.push(receipt);
      assert.deepEqual(receipt.observation.supportingActors,[actor]);assert.equal(receipt.observation.cargoSessionPrefix,input.cargoSessionPrefix);
      assert.equal(receipt.observation.runId,'isolated-actor-run');assert.equal(receipt.observation.observedAt,input.observedAt);assert.ok(receipt.observation.receivedAt);
      assert.deepEqual(await(await post(input)).json(),{...receipt,duplicate:true});
      assert.equal((await post({...input,supportingActors:[{...actor,description:'Conflicting rewrite'}]})).status,409);
    }
    await live.stop();live=await launch(join(dir,'test.sqlite'));
    for(const receipt of receipts)assert.deepEqual((await(await fetch(live.url+route+'/'+receipt.observation.eventId)).json()).observation,receipt.observation);
    const stored=await(await fetch(live.url+'/v1/survey-runs/isolated-actor-run')).json();
    assert.equal(stored.observationCount,actors.length);assert.deepEqual(stored.latest.supportingActors,[actors.at(-1)]);
    assert.equal(stored.latest.phase,'pre_survey');assert.equal(stored.latest.phaseStatus,'running');assert.ok(stored.phases.slice(1).every(phase=>phase.phaseStatus===null));
    assert.equal((await(await fetch(live.url+'/v1/events')).json()).events.length,0);
  }finally{if(live?.child.exitCode===null)await live.stop();rmSync(dir,{recursive:true,force:true});}
});

test('expanded fleet fields preserve absent data and require bounded unique identities and finite headings',()=>{
  const good=observation();
  const roles=['service_truck','terminal_semi','forklift','tug'];
  for(const role of roles){
    const actor=supportTruck({role,headingDeg:-450.25,jobId:'quay_supply_01',loadIds:['warehouse_load_01'],completedLoadIds:[]});
    assert.deepEqual(surveyRunObservation({...good,supportingActors:[actor]}).supportingActors,[actor]);
  }
  const legacy=surveyRunObservation({...good,supportingActors:[supportTruck()]}).supportingActors[0];
  for(const field of ['headingDeg','jobId','loadIds','completedLoadIds'])assert.equal(Object.hasOwn(legacy,field),false);
  assert.doesNotThrow(()=>surveyRunObservation({...good,supportingActors:[supportTruck({headingDeg:null,jobId:null,loadIds:[],completedLoadIds:[]})]}));
  for(const patch of [{headingDeg:Infinity},{headingDeg:NaN},{headingDeg:'90'},{headingDeg:undefined},{jobId:''},{jobId:'wrong id'},{jobId:'x'.repeat(121)},{jobId:undefined},{loadIds:null},{loadIds:['same','same']},{loadIds:['bad id']},{loadIds:[null]},{loadIds:Array.from({length:65},(_,i)=>'load_'+i)},{completedLoadIds:['same','same']},{completedLoadIds:['']},{completedLoadIds:undefined},{completedLoadIds:Array.from({length:65},(_,i)=>'load_'+i)}]){
    assert.throws(()=>surveyRunObservation({...good,supportingActors:[supportTruck(patch)]}),'reject expanded field '+JSON.stringify(patch));
  }
});

test('all thirteen vehicle assignments and explicit load handoffs survive HTTP receipts and restart without inferred delivery',async()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-fleet-http-'));let live;
  try{
    live=await launch(join(dir,'test.sqlite'));
    const roles=['service_truck','service_truck','service_truck','terminal_semi',...Array(8).fill('forklift'),'tug'];
    const actors=roles.map((role,index)=>supportTruck({actorId:role+'_'+index,role,state:'complete',targetCm:null,speedCmPerSec:0,description:'At destination awaiting the recorded material handoff',headingDeg:12.345+index,jobId:'supply_job_'+index,loadIds:role==='tug'?[]:['warehouse_supply_'+index],completedLoadIds:[]}));
    const route='/v1/survey-runs/isolated-fleet-run/observations';
    const post=body=>fetch(live.url+route,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});
    const first=observation(1,'pre_survey','running',{supportingActors:actors});
    const response=await post(first);assert.equal(response.status,200);const receipt=await response.json();
    assert.deepEqual(receipt.observation.supportingActors,actors);
    assert.ok(receipt.observation.supportingActors.every(actor=>actor.completedLoadIds.length===0),'Neither arrival wording nor complete state infers delivered identities');
    const handoff=structuredClone(actors);handoff[0].completedLoadIds=[...handoff[0].loadIds];handoff[0].loadIds=[];handoff[0].description='Quay supply deposited; handling machine clear';
    const second=observation(2,'pre_survey','running',{supportingActors:handoff});
    const delivered=await post(second);assert.equal(delivered.status,200);const handoffReceipt=await delivered.json();
    assert.deepEqual(await(await post(second)).json(),{...handoffReceipt,duplicate:true});
    assert.equal((await post({...second,supportingActors:actors})).status,409,'An explicit handoff receipt cannot be rewritten under its event identity');
    await live.stop();live=await launch(join(dir,'test.sqlite'));
    const historical=await(await fetch(live.url+route+'/'+receipt.observation.eventId)).json();assert.deepEqual(historical.observation.supportingActors,actors);
    const current=await(await fetch(live.url+'/v1/survey-runs/isolated-fleet-run')).json();assert.deepEqual(current.latest.supportingActors,handoff);
    assert.equal(current.latest.phase,'pre_survey');assert.equal(current.latest.phaseStatus,'running');assert.ok(current.phases.slice(1).every(phase=>phase.phaseStatus===null));
    assert.equal((await(await fetch(live.url+'/v1/events')).json()).events.length,0,'Material handoff snapshots do not synthesize accepted barge cargo events');
  }finally{if(live?.child.exitCode===null)await live.stop();rmSync(dir,{recursive:true,force:true});}
});

// 2026-11-19: a terminal semi can carry the simulated weights its loader recorded as the forks came clear of each
// pallet. The three fields are optional, so every older sender and stored run reads exactly as before.
function loadedSemi(patch={}){
  return supportTruck({actorId:'terminal_semi_two',role:'terminal_semi',state:'waiting',targetCm:null,speedCmPerSec:0,reason:'Awaiting forklift 5; stage reverse; 2 of 3 loads confirmed',
    description:'Terminal semi 2: doorway 0, 2 of 3 loads confirmed; awaiting loading completion (survey equipment cases)',headingDeg:90,jobId:'semi_loading_two',
    loadIds:['FreqWarehouseTwoSupplies_Pallet','FreqWarehouseTwoSideSupplies_0_Pallet'],completedLoadIds:['FreqWarehouseTwoSupplies_Pallet','FreqWarehouseTwoSideSupplies_0_Pallet'],...patch});
}
test('simulated pallet weights are optional, nonnegative, and agree with their stated total and average',()=>{
  const good=observation(),accept=actor=>surveyRunObservation({...good,supportingActors:[actor]}).supportingActors[0];
  const locked=loadedSemi({palletWeightsKg:[138,138,138],totalWeightKg:414,averagePalletWeightKg:138});
  assert.deepEqual(accept(locked),locked,'Three weights with their total and average are kept exactly as sent');
  const legacy=accept(loadedSemi());
  for(const field of ['palletWeightsKg','totalWeightKg','averagePalletWeightKg'])assert.equal(Object.hasOwn(legacy,field),false,'An older sender gains no '+field);
  assert.deepEqual(accept(loadedSemi({palletWeightsKg:[]})).palletWeightsKg,[],'Nothing weighed yet is an empty list, with no total');
  assert.deepEqual(accept(loadedSemi({palletWeightsKg:[218]})).palletWeightsKg,[218],'A weight list may stand without a total');
  assert.doesNotThrow(()=>accept(loadedSemi({palletWeightsKg:[218,218],totalWeightKg:436,averagePalletWeightKg:218})),'A running total while loading is accepted');
  assert.doesNotThrow(()=>accept(loadedSemi({palletWeightsKg:[138.333,138.333,138.334],totalWeightKg:415,averagePalletWeightKg:138.333})),'Figures rounded to the gram agree');
  assert.doesNotThrow(()=>accept(loadedSemi({palletWeightsKg:[0],totalWeightKg:0,averagePalletWeightKg:0})),'Zero is a weight; a missing weight is omitted instead');
  assert.doesNotThrow(()=>accept(supportTruck({role:'forklift',palletWeightsKg:[138]})),'The fields are on the supporting actor, whatever its role');
  for(const patch of [
    {palletWeightsKg:null},{palletWeightsKg:138},{palletWeightsKg:'138'},{palletWeightsKg:[-1]},{palletWeightsKg:[NaN]},{palletWeightsKg:[Infinity]},{palletWeightsKg:['138']},{palletWeightsKg:[null]},
    {palletWeightsKg:[1000001]},{palletWeightsKg:Array.from({length:65},()=>138)},{palletWeightsKg:undefined},
    {totalWeightKg:414},{averagePalletWeightKg:138},{palletWeightsKg:[],totalWeightKg:0},{palletWeightsKg:[],averagePalletWeightKg:0},
    {palletWeightsKg:[138,138,138],totalWeightKg:null},{palletWeightsKg:[138,138,138],totalWeightKg:'414'},{palletWeightsKg:[138,138,138],totalWeightKg:-414},{palletWeightsKg:[138,138,138],totalWeightKg:NaN},
    {palletWeightsKg:[138,138,138],totalWeightKg:413.9},{palletWeightsKg:[138,138,138],totalWeightKg:276},{palletWeightsKg:[138,138,138],totalWeightKg:414,averagePalletWeightKg:414},
    {palletWeightsKg:[138,138,138],averagePalletWeightKg:137.9},{palletWeightsKg:[138,138,138],averagePalletWeightKg:null}]){
    assert.throws(()=>accept(loadedSemi(patch)),{code:'INVALID_INPUT'},'reject weight fields '+JSON.stringify(patch));
  }
});

test("a trailer's pallet weights survive HTTP receipts and restart, pallet by pallet, without changing the handoff count",async()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-weight-http-'));let live;
  try{
    live=await launch(join(dir,'test.sqlite'));
    const route='/v1/survey-runs/isolated-weight-run/observations';
    const post=body=>fetch(live.url+route,{method:'POST',headers:{'content-type':'application/json'},body:JSON.stringify(body)});
    // Pallet 3's forks have just come clear: three weights and the locked figures, while only two handoffs are confirmed.
    const placed=loadedSemi({palletWeightsKg:[138,138,138],totalWeightKg:414,averagePalletWeightKg:138});
    const steps=[loadedSemi({palletWeightsKg:[],loadIds:[],completedLoadIds:[],reason:'Awaiting forklift 5; stage approach; 0 of 3 loads confirmed'}),
      loadedSemi({palletWeightsKg:[138],totalWeightKg:138,averagePalletWeightKg:138,loadIds:[],completedLoadIds:[],reason:'Awaiting forklift 5; stage reverse; 0 of 3 loads confirmed'}),placed];
    const receipts=[];
    for(const [index,actor] of steps.entries()){
      const response=await post(observation(index+1,'pre_survey','running',{supportingActors:[actor]}));assert.equal(response.status,200);
      const receipt=await response.json();assert.deepEqual(receipt.observation.supportingActors,[actor]);receipts.push(receipt);
    }
    assert.equal(placed.completedLoadIds.length,2,'The weight is recorded before the third handoff is counted');
    const rejected=await post(observation(4,'pre_survey','running',{supportingActors:[loadedSemi({palletWeightsKg:[138,138,138],totalWeightKg:400,averagePalletWeightKg:138})]}));
    assert.equal(rejected.status,400,'A total that disagrees with its pallets is refused');assert.match((await rejected.json()).error.message,/does not match its palletWeightsKg/);
    await live.stop();live=await launch(join(dir,'test.sqlite'));
    const first=await(await fetch(live.url+route+'/'+receipts[0].observation.eventId)).json();assert.deepEqual(first.observation.supportingActors,[steps[0]]);
    const current=await(await fetch(live.url+'/v1/survey-runs/isolated-weight-run')).json();
    assert.deepEqual(current.latest.supportingActors,[placed],'The latest record keeps the three weights, the total and the average after restart');
    assert.equal(current.observationCount,3,'The refused record was not stored');
  }finally{if(live?.child.exitCode===null)await live.stop();rmSync(dir,{recursive:true,force:true});}
});
