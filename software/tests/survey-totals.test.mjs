import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtempSync,rmSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {cargoTransferTiming,sixPhaseFinalTotal,REQUIRED_TRANSFER_COUNT} from '../dist/survey-totals.js';
import {Store} from '../dist/store.js';
import {DRAFT_STATIONS,SURVEY_PHASES} from '../dist/survey-run-contract.js';

const STEP_MS=6000;
function transferEvents(index,startMs,stepCount=6,prefix='waterreset-20260920T000000-'){
  const phases=['source_scan_ready','crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'];
  const id=String(index).padStart(3,'0');
  const operationId=`${prefix}${id}`;
  return phases.slice(0,stepCount).map((phaseId,step)=>{
    const event={eventId:`${operationId}-${phaseId}`,jobId:'review-963',vesselId:'isolated-vessel',source:'sensor',
      kind:step===0?'lidar_scan':'cargo_phase',
      sourceTimestamp:new Date(startMs+step*STEP_MS).toISOString(),
      payload:{operationId,phaseId,cargoId:operationId}};
    if(step===0){
      event.payload.scanSchemaVersion='freq-lidar-v1';
      event.payload.sourceBounds={minX:-100,maxX:100,minY:-100,maxY:100,minZ:0,maxZ:50};
      event.payload.pointCount=1;
      event.payload.pointsCm=[[0,0,25]];
      event.payload.surfaceTopZCm=25;
    }else{
      event.payload.detail=`Isolated fixture ${phaseId} receipt.`;
    }
    return event;
  });
}
function scanJobEvents(runStartMs,prefix='waterreset-20260920T000000-'){
  // Scan events precede each transfer and share the prefix.
  return transferEvents(0,runStartMs-STEP_MS,1,prefix);
}

test('cargo transfer timing computes per step, per transfer and the twelve from stored timestamps',()=>{
  const start=Date.parse('2026-09-20T00:00:00.000Z');
  const transferSpan=5*STEP_MS,gap=14000,stride=transferSpan+gap;
  const events=[];
  for(let index=0;index<12;index++)events.push(...transferEvents(index,start+index*stride));
  const timing=cargoTransferTiming(events);
  assert.equal(timing.basis,'stored transfer-step source timestamps');
  assert.equal(timing.timeLabel,'simulated run time');
  assert.deepEqual(timing.manualReference,{hours:4,label:'stated manual reference · never a measurement'});
  assert.equal(timing.completedCount,12);
  assert.equal(timing.reachedRequired,true);
  assert.equal(timing.requiredTransferCount,REQUIRED_TRANSFER_COUNT);
  // Per transfer: first step to last step.
  assert.equal(timing.transfers[0].elapsedMs,transferSpan);
  assert.equal(timing.transfers[4].elapsedMs,transferSpan);
  // Per step: elapsedFromPrevious within the transfer, null for the first step.
  assert.equal(timing.transfers[0].steps[0].elapsedFromPreviousMs,null);
  assert.equal(timing.transfers[0].steps[3].elapsedFromPreviousMs,STEP_MS);
  // Twelve total: first transfer start to twelfth transfer end.
  const expectedTwelve=11*stride+transferSpan;
  assert.equal(timing.requiredTotalMs,expectedTwelve);
  assert.equal(timing.completedTotalMs,expectedTwelve);
  assert.equal(timing.transfers[2].gapFromPreviousMs,gap);
  assert.ok(timing.transfers.every(t=>t.complete));
  // Simulated-run-time totals are independent of the manual reference figure.
  assert.notEqual(timing.requiredTotalMs,4*3600*1000);
});

test('a sitting below twelve reports honest counts and no twelve total',()=>{
  const start=Date.parse('2026-09-20T01:00:00.000Z');
  const events=[];
  for(let index=0;index<8;index++)events.push(...transferEvents(index,start+index*50000));
  const timing=cargoTransferTiming(events);
  assert.equal(timing.completedCount,8);
  assert.equal(timing.reachedRequired,false);
  assert.equal(timing.requiredTotalMs,null);
  assert.ok(timing.completedTotalMs>0);
  assert.equal(timing.transfers.length,8);
});

test('in-progress and partial transfers are excluded from completed timing without fabrication',()=>{
  const start=Date.parse('2026-09-20T02:00:00.000Z');
  const events=[...transferEvents(0,start),...transferEvents(1,start+60000,3),...transferEvents(2,start+120000,5)];
  const timing=cargoTransferTiming(events);
  assert.equal(timing.completedCount,1);
  assert.equal(timing.inProgressCount,2);
  assert.equal(timing.reachedRequired,false);
  assert.equal(timing.requiredTotalMs,null);
  const partial=timing.transfers.find(t=>t.operationId.endsWith('001'));
  assert.equal(partial.complete,false);
  assert.deepEqual(partial.missingStepPhases,['receiver_release','cargo_settled','empty_return_ready']);
  assert.equal(partial.recordedStepCount,3);
  // Out-of-order arrival does not change the stored-timestamp result.
  const shuffled=cargoTransferTiming([...events].reverse());
  assert.deepEqual(shuffled.requiredTotalMs,timing.requiredTotalMs);
  assert.deepEqual(shuffled.transfers[0].steps,timing.transfers[0].steps);
});

function finalTotalFixture(){
  const t0=Date.parse('2026-09-20T03:00:00.000Z');
  const phase=(index,durationMs=60000)=>({phase:SURVEY_PHASES[index],
    startedAt:new Date(t0+index*300000).toISOString(),
    completedAt:new Date(t0+index*300000+durationMs).toISOString()});
  const readings=(meanDraft,list,trim,fill,cargo,receiver)=>({observedAt:new Date(t0).toISOString(),
    measurements:{meanDraftM:meanDraft,listDeg:list,trimM:trim,sourceCargoTonnes:90,inTransitCargoTonnes:0,
      receiverCargoTonnes:receiver,cargoChangeTonnes:cargo,holdFillPercent:fill},
    ballast:{fore:{contentM3:20},aft:{contentM3:24}}});
  // The baseline reading is the completed Pre-Survey scan, one minute after the phase started; the
  // draft calculation (27.42 t) differs from the physical cargo mass (27.5 t) as a real survey can.
  return {initial:{...readings(3,0,0.2,0,0,0),observedAt:new Date(t0+60000).toISOString()},
    final:{...readings(3.42,0.1,0.05,62,27.5,27.5),observedAt:new Date(t0+1800000).toISOString(),
      surveyResult:{baselineDisplacedTonnes:90,finalDisplacedTonnes:117.42,ballastChangeTonnes:0,
        otherWeightChangeTonnes:0,calculatedCargoChangeTonnes:27.42,physicalCargoChangeTonnes:27.5,differenceTonnes:-0.08}},
    phases:SURVEY_PHASES.map((unused,index)=>phase(index))};
}

test('six-phase final total derives readings, units and phase timing from stored records',()=>{
  const total=sixPhaseFinalTotal(finalTotalFixture());
  assert.equal(total.available,true);
  assert.equal(total.timeLabel,'simulated run time');
  assert.deepEqual(total.readings.meanDraftM,{initial:3,final:3.42,unit:'m'});
  assert.deepEqual(total.readings.listDeg,{initial:0,final:0.1,unit:'°'});
  assert.deepEqual(total.readings.trimM,{initial:0.2,final:0.05,unit:'m'});
  assert.deepEqual(total.readings.holdFillPercent,{initial:0,final:62,unit:'%'});
  assert.deepEqual(total.readings.ballastContentM3,{fore:{initial:20,final:20},aft:{initial:24,final:24},unit:'m³'});
  assert.deepEqual(total.readings.cargoChangeTonnes,{initial:0,final:27.5,unit:'t'});
  // Cargo from drafts is the Final Survey displacement calculation, never the physical mass.
  assert.equal(total.cargoFromDraftsTonnes,27.42);
  assert.equal(total.physicalCargoChange.physicalCargoChangeTonnes,27.5);
  assert.equal(total.physicalCargoChange.differenceTonnes,-0.08);
  assert.equal(total.phaseElapsedMs.length,6);
  assert.ok(total.phaseElapsedMs.every(p=>p.elapsedMs===60000));
  // The overall spans all six phases: Pre-Survey start to Final Survey completion, not from the baseline reading.
  assert.equal(total.startedAt,'2026-09-20T03:00:00.000Z');
  assert.equal(total.baselineObservedAt,'2026-09-20T03:01:00.000Z');
  assert.equal(total.overallElapsedMs,1800000);
});

test('missing values and an unfinished final survey stay unavailable without fabrication',()=>{
  assert.deepEqual(sixPhaseFinalTotal({initial:null,final:null,phases:[]}),
    {available:false,reason:'Final Survey has not completed on stored records.',timeLabel:'simulated run time'});
  const fixture=finalTotalFixture();
  const sparse=sixPhaseFinalTotal({...fixture,
    final:{...fixture.final,measurements:{...fixture.final.measurements,meanDraftM:null,holdFillPercent:null},surveyResult:null}});
  assert.equal(sparse.available,true);
  assert.equal(sparse.readings.meanDraftM.final,null);
  assert.equal(sparse.readings.holdFillPercent.final,null);
  // Without a stored draft calculation there is no draft cargo figure; the physical mass is never substituted.
  assert.equal(sparse.cargoFromDraftsTonnes,null);
  assert.equal(sparse.physicalCargoChange, null);
  const missing=sixPhaseFinalTotal({...fixture,final:{...fixture.final,measurements:{...fixture.final.measurements,cargoChangeTonnes:null}}});
  assert.equal(missing.readings.cargoChangeTonnes.final,null);
  assert.equal(missing.cargoFromDraftsTonnes,27.42);
  // No stored phase start: the overall stays unknown rather than starting at the baseline reading.
  const unstarted=sixPhaseFinalTotal({...fixture,phases:fixture.phases.map(phase=>({...phase,startedAt:null}))});
  assert.equal(unstarted.overallElapsedMs,null);
  assert.equal(unstarted.startedAt,null);
});

function surveyFixture(vesselId='isolated-vessel'){
  return {id:'review-963',vesselId,direction:'loading',unit:'tonne',sample:true,source:'simulated',
    sourceTimestamp:new Date().toISOString(),assumptionsConfirmed:true,vesselDataRevision:'test',
    initial:{correctedDisplacement:90,nonCargoWeight:50},final:{correctedDisplacement:117.5,nonCargoWeight:50}};
}
function observationFixture(sequence,phase,phaseStatus,observedAt,prefix='waterreset-20260920T000000-'){
  const base={eventId:`survey-run-${String(sequence).padStart(6,'0')}`,schemaVersion:1,source:'unreal_simulation',
    vesselId:'isolated-vessel',sequence,observedAt,scanStartedAt:observedAt,scanCompletedAt:observedAt,phase,phaseStatus,blockers:[],
    cargoSessionPrefix:prefix,
    modelDefinition:{description:'Isolated presentation fixture.',densitySource:'Explicit isolated fresh-water fixture',
      lightshipCenterLocalCm:[0,0,0],otherWeightCenterLocalCm:[0,0,100],
      fore:{interiorMinLocalCm:[-1500,-500,0],interiorMaxLocalCm:[-500,500,1000],maximumFlowM3PerSec:2},
      aft:{interiorMinLocalCm:[500,-500,0],interiorMaxLocalCm:[1500,500,1000],maximumFlowM3PerSec:2},
      holdCapacityM3:200,holdFillMethod:'Isolated measured occupied hold volume / cavity capacity'},
    hullPose:{positionCm:[123.456789,0,200],rotationDeg:[0,35,0]},
    surveyResult:phase==='final_survey'&&phaseStatus==='complete'?{baselineDisplacedTonnes:90,finalDisplacedTonnes:117.5,
      ballastChangeTonnes:0,otherWeightChangeTonnes:0,calculatedCargoChangeTonnes:27.5,physicalCargoChangeTonnes:27.5,differenceTonnes:0}:null,
    measurementBasis:'Isolated fixture basis.',
    draftStations:DRAFT_STATIONS.map(stationId=>({stationId,draftM:3,waterZCm:200,keelWorldCm:[0,0,-100],
      sensorOriginCm:[0,0,400],hullReturnCm:[0,0,-100],sampledAt:observedAt,valid:true,reason:null})),
    measurements:{meanDraftM:3,listDeg:0,trimM:0,sourceCargoTonnes:90,inTransitCargoTonnes:0,receiverCargoTonnes:0,
      cargoChangeTonnes:0,holdFillPercent:0},
    model:{waterDensityKgM3:1000,lightshipTonnes:40,otherWeightTonnes:10,hydrostaticsMethod:'isolated rectangular hull test fixture',valid:true,reason:null},
    ballast:{fore:{capacityM3:100,contentM3:20,flowM3PerSec:0,centerOfMassCm:[-100,0,0]},
      aft:{capacityM3:100,contentM3:20,flowM3PerSec:0,centerOfMassCm:[100,0,0]}}};
  return base;
}

test('store totals survive an application restart and honest twelve gating, from stored records only',()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-totals-'));
  let store=new Store(join(dir,'totals.sqlite'));
  try{
    store.create(surveyFixture());
    const start=Date.now()-3600000;
    // Six transfers of stored cargo events plus the run's survey observations through Final Survey.
    const events=[];
    for(let index=0;index<6;index++)events.push(...transferEvents(index,start+index*60000));
    for(const event of events)store.addEvent(event);
    let sequence=1;const record=(phase,status,offset)=>{const observedAt=new Date(start+offset).toISOString();
      const input=observationFixture(sequence,phase,status,observedAt);
      input.measurements={...input.measurements,receiverCargoTonnes:sequence*4,cargoChangeTonnes:sequence*4};
      if(phase==='final_survey'&&status==='complete'){input.measurements={...input.measurements,receiverCargoTonnes:27.5,cargoChangeTonnes:27.5,holdFillPercent:62};
        input.surveyResult={...input.surveyResult,finalDisplacedTonnes:117.42,calculatedCargoChangeTonnes:27.42,differenceTonnes:-0.08};}
      input.draftStations=input.draftStations.map(s=>({...s,sampledAt:observedAt}));
      input.ballast={fore:{...input.ballast.fore},aft:{...input.ballast.aft}};
      store.surveyRuns.add('presentation-run',input);sequence++;};
    for(const phase of SURVEY_PHASES.slice(0,-1)){record(phase,'running',sequence*1000);record(phase,'complete',sequence*1000+500);}
    record('final_survey','running',sequence*1000);record('final_survey','complete',sequence*1000+500);
    const before=store.surveyRuns.totals('presentation-run');
    assert.equal(before.cargoTransfer.completedCount,6);
    assert.equal(before.cargoTransfer.reachedRequired,false);
    assert.equal(before.cargoTransfer.requiredTotalMs,null);
    assert.equal(before.sixPhaseFinal.available,true);
    assert.equal(before.sixPhaseFinal.readings.receiverCargoTonnes.final,27.5);
    assert.equal(before.sixPhaseFinal.cargoFromDraftsTonnes,27.42);
    assert.equal(before.sixPhaseFinal.physicalCargoChange.physicalCargoChangeTonnes,27.5);
    // Sequence 1 (Pre-Survey running) opens the overall; sequence 2 (Pre-Survey complete) is the baseline;
    // sequence 12 (first Final Survey completion) closes it.
    assert.equal(before.sixPhaseFinal.startedAt,new Date(start+1000).toISOString());
    assert.equal(before.sixPhaseFinal.baselineObservedAt,new Date(start+2500).toISOString());
    assert.equal(before.sixPhaseFinal.overallElapsedMs,11500);
    store.close();
    store=new Store(join(dir,'totals.sqlite'));
    const after=store.surveyRuns.totals('presentation-run');
    assert.deepEqual(after.cargoTransfer.transfers.map(t=>[t.operationId,t.elapsedMs]),
      before.cargoTransfer.transfers.map(t=>[t.operationId,t.elapsedMs]));
    assert.deepEqual(after.sixPhaseFinal.readings,before.sixPhaseFinal.readings);
    assert.deepEqual(after.sixPhaseFinal.phaseElapsedMs,before.sixPhaseFinal.phaseElapsedMs);
    // A second store sees the same totals; no in-memory state participates.
    const other=new Store(join(dir,'totals.sqlite'));
    try{assert.deepEqual(other.surveyRuns.totals('presentation-run').cargoTransfer.completedCount,6);}
    finally{other.close();}
    // The memo recomputes when the run grows: a new observation must appear in the totals.
    const grown=observationFixture(13,'final_survey','complete',new Date(Date.now()-2000).toISOString());
    grown.eventId='survey-run-000013';grown.sequence=13;grown.measurements={...grown.measurements,receiverCargoTonnes:31,cargoChangeTonnes:31,holdFillPercent:64};
    grown.draftStations=grown.draftStations.map(s=>({...s,sampledAt:grown.observedAt}));
    store.surveyRuns.add('presentation-run',grown);
    const afterGrowth=store.surveyRuns.totals('presentation-run');
    assert.equal(afterGrowth.sixPhaseFinal.readings.receiverCargoTonnes.final,31);
    assert.equal(afterGrowth.observationCount,13);
    // Later completion records may refine the readings but must not inflate the
    // survey's timing: the final total stops at the survey's own completion.
    assert.equal(afterGrowth.sixPhaseFinal.overallElapsedMs,before.sixPhaseFinal.overallElapsedMs);
    assert.deepEqual(afterGrowth.sixPhaseFinal.phaseElapsedMs,before.sixPhaseFinal.phaseElapsedMs);
    // Cached repeats stay consistent and cheap: same aggregates, fresh envelope.
    const repeat=store.surveyRuns.totals('presentation-run');
    assert.deepEqual(repeat.sixPhaseFinal.readings,afterGrowth.sixPhaseFinal.readings);
    assert.equal(repeat.cargoTransfer.completedCount,6);
    assert.throws(()=>store.surveyRuns.totals('unknown-run'),e=>e.code==='SURVEY_RUN_NOT_FOUND');
  }finally{store.close();rmSync(dir,{recursive:true,force:true});}
});

test('scan job events join the run only through the recorded session prefix',async t=>{
  const start=Date.parse('2026-09-20T06:00:00.000Z');
  const events=[...scanJobEvents(start),...transferEvents(0,start)];
  const timing=cargoTransferTiming(events);
  // The one-step scan job event is not a transfer; the real transfer is complete.
  assert.equal(timing.completedCount,1);
  assert.equal(timing.transfers[0].recordedStepCount,6);
  assert.equal(timing.ignoredEvents,undefined);
});
