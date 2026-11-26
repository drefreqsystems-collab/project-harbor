import test from 'node:test';
import assert from 'node:assert/strict';
import { Script, createContext } from 'node:vm';
import { lidarPage } from '../dist/lidar-page.js';
import { Store } from '../dist/store.js';

test('scanner display retains the stored cloud without fake motion through idle, outage and recovery',async()=>{
  const store=new Store(':memory:');
  try{
    const now=Date.parse('2026-09-09T12:00:00Z');
    store.create({id:'test-job',vesselId:'test-vessel',direction:'discharge',unit:'tonne',sample:false,source:'sensor',sourceTimestamp:new Date(now).toISOString(),assumptionsConfirmed:true,vesselDataRevision:'isolated-test-only',initial:{correctedDisplacement:1,nonCargoWeight:0},final:{correctedDisplacement:1,nonCargoWeight:0}});
    const draws=[],timers=[],elements=new Map();
    const context2d={fillStyle:'',scale(){},fillRect(...args){draws.push({color:this.fillStyle,args});},fillText(){},beginPath(){},moveTo(){},lineTo(){},stroke(){},save(){},translate(){},rotate(){},restore(){}};
    class Element{
      constructor(){this.textContent='';this.className='';this.children=[];this.attributes={};this.listeners={};}
      append(...children){this.children.push(...children);}
      replaceChildren(...children){this.children=[...children];}
      setAttribute(name,value){this.attributes[name]=value;}
      addEventListener(name,callback){this.listeners[name]=callback;}
      getBoundingClientRect(){return {width:800,height:420};}
      getContext(){return context2d;}
    }
    const document={getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},createElement(){return new Element();}};
    let data=store.lidarStatus(undefined,now),offline=false,surveyData=null,surveyOffline=false;
    const sandbox=createContext({document,window:{devicePixelRatio:1,addEventListener(){}},location:{search:'?jobId=test-job'},URLSearchParams,AbortSignal,setTimeout(callback){timers.push(callback);},async fetch(url){if(url==='/v1/survey-runs/latest'){if(surveyOffline)throw Error('Survey API disconnected test');return surveyData?{ok:true,status:200,json:async()=>structuredClone(surveyData)}:{ok:false,status:404};}assert.equal(url,'/v1/lidar/status?jobId=test-job');if(offline)throw Error('Disconnected test');return {ok:true,json:async()=>structuredClone(data)};}});
    const script=lidarPage.match(/<script>([\s\S]*?)<\/script>/)[1];new Script(script).runInContext(sandbox);
    const flush=()=>new Promise(resolve=>setImmediate(resolve));await flush();
    const el=id=>document.getElementById(id),pointsDrawn=()=>draws.filter(d=>d.color.startsWith('rgb(')).length;
    assert.equal(el('connection').textContent,'Software API connected');assert.match(el('notice').textContent,/No scan has been recorded/);assert.equal(pointsDrawn(),0);
    assert.equal(el('cloud').attributes['aria-label'],'Waiting for stored cargo measurements.');
    assert.equal(el('surveyConnection').textContent,'No survey run recorded');
    assert.equal(el('phases').children.length,6);
    assert.deepEqual(el('phases').children.map(row=>row.children[1].children[0].textContent),['Scan the cargo','Confirm the pickup','Lift the cargo','Release into the barge','Confirm cargo settled','Ready for next transfer']);
    assert.match(lidarPage,/<h1>Six-phase harbor survey<\/h1>/);assert.match(lidarPage,/<h2>Cargo transfer timing<\/h2>/);
    const scan={eventId:'test-scan',jobId:'test-job',vesselId:'test-vessel',source:'sensor',sourceTimestamp:new Date(now).toISOString(),kind:'lidar_scan',payload:{operationId:'test-operation',cargoId:'test-cargo',phaseId:'source_scan_ready',scanSchemaVersion:'freq-lidar-v1',sourceBounds:{minX:0,minY:0,minZ:0,maxX:100,maxY:100,maxZ:100},pointCount:2,pointsCm:[[10,20,30],[40,50,60]],surfaceTopZCm:60}};
    store.addEvent(scan);data=store.lidarStatus(undefined,now);await timers.shift()();
    assert.equal(pointsDrawn(),2);assert.equal(el('phaseCount').textContent,'1 / 6');assert.equal(el('cargo').textContent,'test-cargo');
    assert.deepEqual(el('phases').children.map(row=>row.children[0].textContent),['1','2','3','4','5','6']);
    const recordedDraws=pointsDrawn();data=store.lidarStatus(undefined,now+31000);await timers.shift()();
    assert.equal(pointsDrawn(),recordedDraws);assert.match(el('freshness').textContent,/Previous scan/);assert.match(el('notice').textContent,/no scanning motion/);
    offline=true;await timers.shift()();assert.equal(el('connection').textContent,'Software API disconnected');assert.match(el('notice').textContent,/previous records, not a live update/);assert.equal(el('cargo').textContent,'test-cargo');assert.equal(pointsDrawn(),recordedDraws);
    offline=false;store.addEvent({...scan,eventId:'test-next-scan',sourceTimestamp:new Date(now+40000).toISOString(),payload:{...scan.payload,operationId:'test-next-operation',cargoId:'test-next-cargo',pointsCm:[[20,30,40],[50,60,70]]}});data=store.lidarStatus(undefined,now+40000);await timers.shift()();
    assert.equal(el('connection').textContent,'Software API connected');assert.equal(el('cargo').textContent,'test-next-cargo');assert.equal(pointsDrawn(),recordedDraws+2);
    el('side').listeners.click();assert.equal(el('side').attributes['aria-pressed'],'true');assert.match(el('cloud').attributes['aria-label'],/side XZ/);
    const surveyTime=new Date().toISOString();const stationIds=['fore_port','fore_starboard','mid_port','mid_starboard','aft_port','aft_starboard'];
    const survey={eventId:'test-survey',schemaVersion:1,source:'unreal_simulation',vesselId:'test-vessel',sequence:1,observedAt:surveyTime,scanStartedAt:surveyTime,scanCompletedAt:null,phase:'pre_survey',phaseStatus:'running',blockers:['Waiting for actual station readings'],draftStations:stationIds.map(stationId=>({stationId,draftM:null,waterZCm:null,keelWorldCm:null,sensorOriginCm:null,hullReturnCm:null,sampledAt:null,valid:false,reason:'No sensor return'})),measurements:{meanDraftM:null,listDeg:0,trimM:null,sourceCargoTonnes:null,inTransitCargoTonnes:null,receiverCargoTonnes:null,cargoChangeTonnes:null,holdFillPercent:null},model:{waterDensityKgM3:null,lightshipTonnes:null,otherWeightTonnes:null,hydrostaticsMethod:null,valid:false,reason:'Hull data unavailable'},ballast:{fore:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null},aft:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null}}};
    Object.assign(survey,{modelDefinition:null,hullPose:null,surveyResult:null,measurementBasis:null});
    store.surveyRuns.add('test-survey-run',survey);surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();
    assert.equal(el('surveyPhase0').textContent,'Recorded: running');assert.equal(el('surveyPhase1').textContent,'Not recorded');
    assert.equal(el('currentPhase').textContent,'1. Pre-Survey · running');assert.match(el('surveyQuality').textContent,/0\/6 valid recorded LiDAR stations · Model: Hull data unavailable/);assert.equal(el('surveyResultPanel').hidden,true);
    assert.equal(el('surveyValues').children[0].children[1].textContent,'—');assert.equal(el('surveyValues').children[1].children[1].textContent,'0 °');
    assert.equal(el('draftStations').children[0].children[5].textContent,'No sensor return');assert.equal(el('draftStations').children[0].children[3].textContent,'—');assert.equal(el('draftStations').children[0].children[4].textContent,'—');
    assert.equal(el('surveyRun').textContent,'test-survey-run');assert.match(el('surveyBlockers').textContent,/Waiting for actual/);
    assert.equal(el('supportingActorState').textContent,'Supporting actors: state not recorded by this sender');
    assert.equal(el('modelDescription').textContent,'Model definition unavailable');assert.equal(el('hullPosition').textContent,'unavailable');assert.match(el('surveyResultNote').textContent,/Pending valid Final Survey/);assert.equal(el('surveyResultValues').children[0].children[1].textContent,'—');
    assert.equal(el('cargo').textContent,'—');assert.equal(el('phaseCount').textContent,'0 / 6');assert.equal(el('notice').textContent,'Waiting for cargo measurements from this survey.');assert.equal(el('cloud').attributes['aria-label'],'Waiting for cargo measurements from this survey.');assert.equal(draws.at(-1).color,'#081a23','Missing association clears the previously drawn cloud');
    const configured={...survey,blockers:[],scanCompletedAt:surveyTime,cargoSessionPrefix:'waterreset-test-session-',
      supportingActors:[{actorId:'service_truck_dispatch',role:'service_truck',state:'working',positionCm:[-4700,11438.8,120.9],targetCm:null,speedCmPerSec:0,reason:null,description:'Survey support on station'}],
      modelDefinition:{description:'Isolated simulation inputs; lightship calibrated to saved baseline.',densitySource:'Isolated explicit fresh water',lightshipCenterLocalCm:[0,0,100],otherWeightCenterLocalCm:[10,20,30],fore:{interiorMinLocalCm:[-200,-100,0],interiorMaxLocalCm:[-100,100,100],maximumFlowM3PerSec:0.25},aft:{interiorMinLocalCm:[100,-100,0],interiorMaxLocalCm:[200,100,100],maximumFlowM3PerSec:0.25},holdCapacityM3:200,holdFillMethod:'Occupied volume / measured hold capacity'},
      hullPose:{positionCm:[100,200,300],rotationDeg:[1,35,-2]},measurementBasis:'Current drafts use hull geometry and water. Retained LiDAR stations keep their original sample times.',
      draftStations:stationIds.map(stationId=>({stationId,draftM:3,waterZCm:200,keelWorldCm:[0,0,-100],sensorOriginCm:[0,0,400],hullReturnCm:[0,0,-100],sampledAt:surveyTime,valid:true,reason:null})),measurements:{meanDraftM:3,listDeg:0,trimM:0,sourceCargoTonnes:50,inTransitCargoTonnes:0,receiverCargoTonnes:49.5,cargoChangeTonnes:49.5,holdFillPercent:25},model:{waterDensityKgM3:1000,lightshipTonnes:40,otherWeightTonnes:10,hydrostaticsMethod:'Isolated box test',valid:true,reason:null},ballast:{fore:{capacityM3:2,contentM3:1,flowM3PerSec:0,centerOfMassCm:[-150,0,25]},aft:{capacityM3:2,contentM3:1,flowM3PerSec:0,centerOfMassCm:[150,0,25]}}};
    configured.draftStations=configured.draftStations.map((station,index)=>{const wave=[25.5,-12.25,null,80,0,-1][index];return {...station,waterSurfaceZCm:wave===null?null:station.waterZCm+wave,waveHeightCm:wave};});
    let sequence=2;const record=(phase,phaseStatus)=>{store.surveyRuns.add('test-survey-run',{...configured,eventId:'test-survey-'+sequence,sequence:sequence++,phase,phaseStatus,blockers:phaseStatus==='fault'?['Native ballast fault fixture']:[],measurements:phase==='ballast_adjustment'&&phaseStatus==='complete'?{...configured.measurements,trimM:0.012345,listDeg:-0.123456}:configured.measurements,surveyResult:phase==='final_survey'&&phaseStatus==='complete'?{baselineDisplacedTonnes:100,finalDisplacedTonnes:162,ballastChangeTonnes:10,otherWeightChangeTonnes:2,calculatedCargoChangeTonnes:50,physicalCargoChangeTonnes:49.5,differenceTonnes:0.5}:null});};
    record('pre_survey','complete');record('ballast_adjustment','running');record('ballast_adjustment','running');surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();assert.match(el('ballastAdjustmentNote').textContent,/Running; completion not recorded/);assert.doesNotMatch(el('ballastAdjustmentNote').textContent,/Completed at|unnecessary/);
    record('ballast_adjustment','fault');surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();assert.match(el('ballastAdjustmentNote').textContent,/Fault recorded; completion not recorded/);assert.doesNotMatch(el('ballastAdjustmentNote').textContent,/Completed at|unnecessary/);
    record('ballast_adjustment','complete');record('crane_position','running');record('crane_position','complete');
    record('cargo_load','running');surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();
    assert.match(el('cargoLoadNote').textContent,/complete process continues until the source is empty/);
    assert.match(el('cargoLoadNote').textContent,/demonstration sitting wraps after about 10 to 15 transfers/);
    record('cargo_load','complete');surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();
    assert.match(el('cargoLoadNote').textContent,/Cargo Load complete/);assert.match(el('cargoLoadNote').textContent,/hoist fully raised/);
    for(const phase of ['trim_correction','final_survey']){record(phase,'running');record(phase,'complete');}
    surveyData=store.surveyRuns.read('test-survey-run');await timers.shift()();
    assert.match(el('measurementBasis').textContent,/hull geometry and water/);assert.equal(el('modelDescription').textContent,configured.modelDefinition.description);assert.equal(el('holdCapacity').textContent,'200 m³');assert.equal(el('hullPosition').textContent,'[100, 200, 300]');assert.equal(el('hullRotation').textContent,'[1, 35, -2]');assert.equal(el('tankDefinitions').children[0].children[3].textContent,'0.25');
    assert.equal(el('draftStations').children[0].children[2].textContent,'200');assert.equal(el('draftStations').children[0].children[3].textContent,'225.5');assert.equal(el('draftStations').children[0].children[4].textContent,'25.5');assert.equal(el('draftStations').children[1].children[4].textContent,'-12.25');assert.equal(el('draftStations').children[2].children[4].textContent,'—');assert.equal(el('draftStations').children[4].children[4].textContent,'0');
    assert.match(el('ballastAdjustmentNote').textContent,/Completed at 0.012 m trim and -0.123 ° list; tank contents stayed at 1 m³ fore and 1 m³ aft/);assert.match(el('ballastAdjustmentNote').textContent,/every reported flow was zero across 4 phase observations/);assert.match(el('trimCorrectionNote').textContent,/Completed at 0 m trim and 0 ° list/);assert.match(el('trimCorrectionNote').textContent,/every reported flow was zero/);
    surveyData.ballastSummary[1].completion.trimM=null;surveyData.ballastSummary[1].completion.listDeg=null;await timers.shift()();assert.match(el('trimCorrectionNote').textContent,/Completed at unavailable trim and unavailable list/);surveyData=store.surveyRuns.read('test-survey-run');
    assert.equal(el('surveyResultValues').children[4].children[1].textContent,'50 t');assert.equal(el('surveyResultValues').children[6].children[1].textContent,'0.5 t');assert.match(el('surveyResultNote').textContent,/Any difference from physical cargo remains visible/);
    assert.equal(el('currentPhase').textContent,'6. Final Survey · complete');assert.equal(el('surveyResultPanel').hidden,false);assert.equal(el('finalCalculated').textContent,'50 t');assert.equal(el('finalPhysical').textContent,'49.5 t');assert.equal(el('finalDifference').textContent,'0.5 t');
    assert.equal(el('cargo').textContent,'—');assert.equal(el('notice').textContent,'Waiting for cargo measurements from this survey.');assert.equal(el('plotNote').textContent,'Waiting for cargo measurements from this survey.');assert.equal(el('receiptLink').href,'/v1/survey-runs/latest');
    const associated={...scan,eventId:'matching-run-scan',jobId:'test-survey-run',source:'simulated',sourceTimestamp:surveyTime,payload:{...scan.payload,operationId:'waterreset-test-session-operation-1',cargoId:'matching-run-cargo'}};
    store.addEvent(associated);data=store.lidarStatus(undefined,Date.parse(surveyTime));await timers.shift()();assert.equal(el('cargo').textContent,'matching-run-cargo');assert.equal(el('phaseCount').textContent,'1 / 6');assert.equal(el('receiptLink').href,'/v1/events/matching-run-scan');assert.match(el('cloud').attributes['aria-label'],/^2 stored sensor returns/);
    assert.equal(el('source').textContent,'simulated · Unreal simulation');
    store.addEvent({...scan,eventId:'other-run-scan',sourceTimestamp:new Date(Date.parse(surveyTime)+1).toISOString(),payload:{...scan.payload,operationId:'waterreset-different-session-operation-1',cargoId:'other-run-cargo'}});data=store.lidarStatus(undefined,Date.parse(surveyTime)+1);await timers.shift()();assert.equal(el('cargo').textContent,'—');assert.equal(el('phaseCount').textContent,'0 / 6');assert.match(el('freshness').textContent,/Waiting for this survey run/);
    assert.equal(el('cloud').attributes['aria-label'],'Waiting for cargo measurements from this survey.');assert.equal(draws.at(-1).color,'#081a23','Mismatched run clears drawing and measurement label');assert.doesNotMatch(el('notice').textContent,/test-survey-run/);assert.doesNotMatch(el('plotNote').textContent,/test-survey-run/);assert.equal(el('surveyRun').textContent,'test-survey-run','The exact run identity remains in expandable proof');
    const actorText=()=>el('supportingActorList').children.map(row=>row.children.map(child=>child.textContent).join(' · ')).join('\n');
    surveyData=store.surveyRuns.read('test-survey-run',Date.parse(surveyTime));await timers.shift()();assert.equal(el('supportingActorState').textContent,'Current recorded actor state: 1 vehicle');assert.match(actorText(),/Service truck 1 · Working · Survey support on station/);
    assert.doesNotMatch(actorText(),/Heading|Carrying|Completed service|Confirmed load|Assignment/,'Missing optional fields stay unreported');
    const actor=surveyData.latest.supportingActors[0];Object.assign(actor,{state:'blocked',speedCmPerSec:0,reason:'Vehicle crossing the service route',description:'Survey support waiting for clearance'});await timers.shift()();assert.match(actorText(),/Route blocked.*Reason: Vehicle crossing the service route/);assert.equal(el('currentPhase').textContent,'6. Final Survey · complete','Actor status does not change survey phase labels');
    Object.assign(actor,{state:'complete',targetCm:null,speedCmPerSec:0,reason:null,description:'Survey support back at parking'});await timers.shift()();assert.match(actorText(),/Complete.*Survey support back at parking/);assert.doesNotMatch(actorText(),/Dispatch complete/i);
    surveyData=store.surveyRuns.read('test-survey-run',Date.parse(surveyTime)+6000);await timers.shift()();assert.equal(el('surveyConnection').textContent,'No new survey activity for 6 seconds','A quiet stretch states its length and no failure');
    surveyData=store.surveyRuns.read('test-survey-run',Date.parse(surveyTime)+61000);await timers.shift()();assert.equal(el('surveyConnection').textContent,'No new survey activity for 1 minute');
    surveyData=store.surveyRuns.read('test-survey-run',Date.parse(surveyTime)+16000);await timers.shift()();assert.equal(el('surveyConnection').textContent,'No new survey activity for 16 seconds');assert.match(el('surveyNote').textContent,/previous native/);assert.match(el('surveyNote').textContent,/only real activity/);assert.match(el('supportingActorState').textContent,/^Previous recorded actor state:/);assert.match(actorText(),/Survey support on station/);
    surveyOffline=true;await timers.shift()();assert.equal(el('surveyConnection').textContent,'Survey API disconnected');assert.match(el('surveyNote').textContent,/previous records, not live/);assert.equal(el('connection').textContent,'Software API connected');assert.equal(el('surveyResultValues').children[6].children[1].textContent,'0.5 t');
    assert.match(el('supportingActorState').textContent,/^Previous recorded actor state:/);
    surveyOffline=false;delete surveyData.latest.supportingActors;await timers.shift()();assert.equal(el('supportingActorState').textContent,'Supporting actors: state not recorded by this sender','An older sender cannot inherit the previous actor state');
    surveyData.latest.supportingActors=[];await timers.shift()();assert.equal(el('supportingActorState').textContent,'Supporting actors: none reported in this observation');
    assert.equal(el('supportingActorList').children.length,0,'Empty observations clear all prior actor rows');
    const roles=['service_truck','service_truck','service_truck','terminal_semi',...Array(8).fill('forklift'),'tug'];
    surveyData.latest.supportingActors=roles.map((role,index)=>({actorId:'internal_actor_'+index,role,state:'complete',positionCm:[100,200,120],targetCm:null,speedCmPerSec:0,reason:null,description:'Recorded vehicle job '+(index+1),headingDeg:45.125,jobId:'internal_job_'+index,loadIds:['internal_load_'+index],completedLoadIds:[]}));
    await timers.shift()();assert.equal(el('supportingActorList').children.length,13,'All three trucks, semi, eight forklifts and tug have a visible row');
    assert.match(actorText(),/Service truck 3 · Complete/);assert.doesNotMatch(actorText(),/Service truck 4/);assert.match(actorText(),/Terminal semi · Complete/);assert.match(actorText(),/Forklift 8 · Complete/);assert.match(actorText(),/Tug · Complete/);assert.match(actorText(),/Heading: 45.125 °/);
    assert.match(actorText(),/Carrying: 1 load · Confirmed load handoffs: 0/,'A complete state cannot manufacture a load delivery receipt');
    assert.match(actorText(),/Carrying: 1 load · Completed service stops in this round: 0/,'A truck service stop is not described as a cargo handoff');
    assert.doesNotMatch(actorText(),/internal_|Dispatch complete/i,'Product rows show native descriptions and readable facts rather than implementation IDs');
    Object.assign(surveyData.latest.supportingActors[0],{description:'Quay supply deposited; handler clear',loadIds:[],completedLoadIds:['internal_load_0']});await timers.shift()();
    assert.match(actorText(),/Quay supply deposited; handler clear.*Carrying: 0 loads · Completed service stops in this round: 1/);
    assert.equal(el('currentPhase').textContent,'6. Final Survey · complete','Fleet load receipts do not modify the accepted survey phase');
    surveyData.latest.sensor={role:'standby',state:'holding_position',stationId:null,stationIndex:null,stationCount:6,positionCm:[-8296.983,-944.023,983.562],targetCm:null,speedCmPerSec:0,description:'Drone standing by at completed hull station 6 of 6 (aft starboard)'};
    surveyData.latest.surveyResult.differenceTonnes=0.00015179626812766855;
    sandbox.renderSurvey(surveyData);
    assert.match(el('sensorState').textContent,/completed hull station 6 of 6 \(aft starboard\).*\[-8,296\.983, -944\.023, 983\.562\] cm/);
    assert.doesNotMatch(el('sensorState').textContent,/cargo scan position/,'The stored completed-station description remains truthful');
    assert.equal(el('finalDifference').textContent,'0.000152 t','A nonzero calculation difference does not render as zero');
    assert.equal(el('surveyResultValues').children[6].children[1].textContent,'0.000152 t');
  }finally{store.close();}
});

test('a page pinned to a native run retains its stored scan when another run has newer cargo',async()=>{
  const store=new Store(':memory:');
  try{
    const now=Date.now(),oldTime=new Date(now-45000).toISOString(),newTime=new Date(now-1000).toISOString();
    const stationIds=['fore_port','fore_starboard','mid_port','mid_starboard','aft_port','aft_starboard'];
    const record=(runId,prefix,time)=>store.surveyRuns.add(runId,{eventId:runId+'-observation',schemaVersion:1,source:'unreal_simulation',vesselId:'actual-receiver',sequence:1,observedAt:time,scanStartedAt:null,scanCompletedAt:null,phase:'pre_survey',phaseStatus:'waiting',blockers:['Isolated native run fixture awaiting scan'],cargoSessionPrefix:prefix,modelDefinition:null,hullPose:null,surveyResult:null,measurementBasis:null,
      draftStations:stationIds.map(stationId=>({stationId,draftM:null,waterZCm:null,keelWorldCm:null,sensorOriginCm:null,hullReturnCm:null,sampledAt:null,valid:false,reason:'No fixture scan'})),
      measurements:{meanDraftM:null,listDeg:null,trimM:null,sourceCargoTonnes:null,inTransitCargoTonnes:null,receiverCargoTonnes:null,cargoChangeTonnes:null,holdFillPercent:null},
      model:{waterDensityKgM3:null,lightshipTonnes:null,otherWeightTonnes:null,hydrostaticsMethod:null,valid:false,reason:'Isolated fixture'},
      ballast:{fore:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null},aft:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null}}});
    const scan=(runId,prefix,time)=>({eventId:runId+'-scan',jobId:runId,vesselId:'actual-receiver',source:'simulated',sourceTimestamp:time,kind:'lidar_scan',payload:{operationId:prefix+'transfer-1',cargoId:runId+'-cargo',phaseId:'source_scan_ready',scanSchemaVersion:'freq-lidar-v1',sourceBounds:{minX:0,minY:0,minZ:0,maxX:10,maxY:10,maxZ:10},pointCount:1,pointsCm:[[1,2,3]],surfaceTopZCm:3}});
    record('selected-run','selected-prefix-',oldTime);store.addEvent(scan('selected-run','selected-prefix-',oldTime));
    record('newer-run','newer-prefix-',newTime);store.addEvent(scan('newer-run','newer-prefix-',newTime));
    assert.equal(store.lidarStatus(undefined,now).scan.jobId,'newer-run');
    const elements=new Map(),timers=[],requests=[];
    const context2d={fillStyle:'',scale(){},fillRect(){},fillText(){},beginPath(){},moveTo(){},lineTo(){},stroke(){},save(){},translate(){},rotate(){},restore(){}};
    class Element{constructor(){this.textContent='';this.children=[];this.attributes={};this.listeners={};}append(...children){this.children.push(...children);}replaceChildren(...children){this.children=[...children];}setAttribute(name,value){this.attributes[name]=value;}addEventListener(name,cb){this.listeners[name]=cb;}getBoundingClientRect(){return {width:800,height:420};}getContext(){return context2d;}}
    const document={getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},createElement(){return new Element();}};
    const sandbox=createContext({document,window:{devicePixelRatio:1,addEventListener(){}},location:{search:'?runId=selected-run'},URLSearchParams,AbortSignal,setTimeout(cb){timers.push(cb);},async fetch(url){requests.push(url);let result;if(url==='/v1/survey-runs/selected-run')result=store.surveyRuns.read('selected-run',now);else if(url==='/v1/survey-runs/selected-run/totals')result=store.surveyRuns.totals('selected-run',now);else{assert.equal(url,'/v1/lidar/status?jobId=selected-run');result=store.lidarStatus('selected-run',now);}return {ok:true,status:200,json:async()=>structuredClone(result)};}});
    new Script(lidarPage.match(/<script>([\s\S]*?)<\/script>/)[1]).runInContext(sandbox);await new Promise(resolve=>setImmediate(resolve));
    const el=id=>document.getElementById(id);
    assert.equal(el('cargo').textContent,'selected-run-cargo');assert.equal(el('receiptLink').href,'/v1/events/selected-run-scan');assert.equal(el('source').textContent,'simulated · Unreal simulation');assert.match(el('freshness').textContent,/Previous scan/);
    await timers.shift()();assert.equal(el('cargo').textContent,'selected-run-cargo');assert.ok(requests.filter(url=>url==='/v1/lidar/status?jobId=selected-run').length===2);assert.ok(!requests.includes('/v1/lidar/status'));
  }finally{store.close();}
});

test('survey overview names broader phases and reads its own records independently of cargo transfer events',()=>{
  const overview=lidarPage.match(/<ol id="surveySequence"[^>]*>([\s\S]*?)<\/ol>/)?.[1];assert.ok(overview);
  assert.deepEqual([...overview.matchAll(/<h3>([^<]+)<\/h3>/g)].map(match=>match[1]),['Pre-Survey','Ballast Adjustment','Crane Position','Cargo Load','Trim Correction','Final Survey']);
  assert.deepEqual([...overview.matchAll(/class="survey-number">([1-6])<\/span>/g)].map(match=>match[1]),['1','2','3','4','5','6']);
  assert.match(lidarPage,/Cargo transfer records below do not establish survey phase completion/);
  assert.match(lidarPage,/demonstration sitting of about 10 to 15 transfers/);
  assert.match(lidarPage,/complete process that continues until the source is empty/);
  assert.match(lidarPage,/Transfer steps recorded/);assert.doesNotMatch(lidarPage,/Survey steps recorded/);
  const script=lidarPage.match(/<script>([\s\S]*?)<\/script>/)[1];
  assert.match(script,/\/v1\/survey-runs\//);
  assert.match(script,/phaseStatus\?'Recorded: '/);
  assert.match(lidarPage,/Clamshell aligns with the measured pickup position/);assert.doesNotMatch(lidarPage,/hook descends/);
  assert.match(lidarPage,/Loading until empty, stopped, or this sitting's transfer count/);
  const html=lidarPage.slice(0,lidarPage.indexOf('<script>'));
  const firstEvidence=html.indexOf('<details id="stationEvidence"');
  for(const id of ['currentPhase','surveyValues','surveyAge','surveyQuality','surveyBlockers','supportingActorState','cloud','phases','notice'])assert.ok(html.indexOf('id="'+id+'"')<firstEvidence,id+' stays visible before raw evidence');
  for(const id of ['stationEvidence','ballastEvidence','modelEvidence','receiptEvidence'])assert.match(html,new RegExp('<details id="'+id+'"><summary>[^<]+</summary>'));
  assert.ok(html.indexOf('id="draftStations"')>firstEvidence);assert.ok(html.indexOf('id="modelDescription"')>firstEvidence);assert.ok(html.indexOf('id="surveyRun"')>firstEvidence);
  const ids=[...html.matchAll(/\bid="([^"]+)"/g)].map(match=>match[1]);assert.equal(new Set(ids).size,ids.length,'All rearranged readouts retain one unique target');
  assert.match(html,/<section id="surveyResultPanel" hidden/);assert.match(html,/<summary>Calculation inputs and formula<\/summary>/);
  for(const label of ['Mean water / reference Z · cm','Instantaneous surface Z · cm','Signed wave height · cm'])assert.ok(html.includes('<th>'+label+'</th>'));
  assert.match(html,/Historical records retain their original measurement basis/);
});

test('the final total shows the draft calculation beside physical mass and the six-phase overall; fleet rows keep native numbers',async()=>{
  const {sixPhaseFinalTotal}=await import('../dist/survey-totals.js');
  const {SURVEY_PHASES}=await import('../dist/survey-run-contract.js');
  class Element{
    constructor(){this.textContent='';this.className='';this.children=[];this.attributes={};this.listeners={};}
    append(...children){this.children.push(...children);}
    replaceChildren(...children){this.children=[...children];}
    setAttribute(name,value){this.attributes[name]=value;}
    addEventListener(name,callback){this.listeners[name]=callback;}
    getBoundingClientRect(){return {width:800,height:420};}
    getContext(){return {scale(){},fillRect(){},fillText(){},beginPath(){},moveTo(){},lineTo(){},stroke(){},save(){},translate(){},rotate(){},restore(){}};}
  }
  const elements=new Map();
  const document={getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},createElement(){return new Element();}};
  const sandbox=createContext({document,window:{devicePixelRatio:1,addEventListener(){}},location:{search:''},URLSearchParams,AbortSignal,
    setTimeout(){},async fetch(){throw Error('Offline page test');}});
  new Script(lidarPage.match(/<script>([\s\S]*?)<\/script>/)[1]).runInContext(sandbox);
  await new Promise(resolve=>setImmediate(resolve));
  const el=id=>document.getElementById(id);
  const t0=Date.parse('2026-09-20T03:00:00.000Z');
  const readings=(observedAt,cargo)=>({observedAt:new Date(observedAt).toISOString(),
    measurements:{meanDraftM:3,listDeg:0,trimM:0,holdFillPercent:0,receiverCargoTonnes:cargo,cargoChangeTonnes:cargo},
    ballast:{fore:{contentM3:20},aft:{contentM3:24}}});
  const finalTotal=sixPhaseFinalTotal({initial:readings(t0+60000,0),
    final:{...readings(t0+1800000,27.5),surveyResult:{baselineDisplacedTonnes:90,finalDisplacedTonnes:117.42,ballastChangeTonnes:0,
      otherWeightChangeTonnes:0,calculatedCargoChangeTonnes:27.42,physicalCargoChangeTonnes:27.5,differenceTonnes:-0.08}},
    phases:SURVEY_PHASES.map((phase,index)=>({phase,startedAt:new Date(t0+index*300000).toISOString(),completedAt:new Date(t0+index*300000+60000).toISOString()}))});
  sandbox.renderTotals({runId:'page-run',cargoTransfer:null,cargoTransferReason:'No transfers in this page test.',sixPhaseFinal:finalTotal});
  assert.equal(el('ftCargoDrafts').textContent,'27.42 t','Cargo from drafts is the draft calculation');
  assert.equal(el('ftCargoPhysical').textContent,'27.5 t · difference -0.08 t');
  finalTotal.physicalCargoChange.differenceTonnes=0.00015179626812766855;
  sandbox.renderTotals({runId:'page-run',cargoTransfer:null,sixPhaseFinal:finalTotal});
  assert.equal(el('ftCargoPhysical').textContent,'27.5 t · difference 0.000152 t');
  finalTotal.physicalCargoChange.differenceTonnes=-0.00000001;
  sandbox.renderTotals({runId:'page-run',cargoTransfer:null,sixPhaseFinal:finalTotal});
  assert.equal(el('ftCargoPhysical').textContent,'27.5 t · difference -1.000e-8 t','Even a smaller nonzero difference keeps its sign');
  assert.match(el('ftOverall').textContent,/^Overall · simulated run time: 30 min 00 s \(Pre-Survey start .+ to Final Survey completion .+\)\.$/);
  const actor=(actorId,headingDeg)=>({actorId,role:'forklift',state:'complete',positionCm:[0,0,0],targetCm:null,speedCmPerSec:0,reason:null,
    description:actorId.replace('forklift_','Forklift ')+': yard shuttle, done',headingDeg,jobId:'job',loadIds:[],completedLoadIds:[]});
  sandbox.renderSupportingActors({supportingActors:[actor('forklift_0',-0),actor('forklift_1',-0.0001)]},true);
  const rows=el('supportingActorList').children.map(row=>row.children.map(node=>node.textContent).join(' | '));
  assert.match(rows[0],/^Forklift 0 · Complete \| Forklift 0: yard shuttle/,'The heading uses the forklift\'s own number');
  assert.match(rows[1],/^Forklift 1 · Complete \| Forklift 1: yard shuttle/);
  assert.ok(rows.every(row=>row.includes('Heading: 0 °')&&!row.includes('-0 °')),'A zero heading never reads as -0');
});

// 2026-11-19: a terminal semi's card shows the simulated weights its loader recorded, pallet by pallet, with the
// average and the total, labelled as simulated. A sender that records no weights gets no weight line at all.
test('terminal semi rows show simulated pallet weights, their average and total, and nothing for a sender without them',async()=>{
  class Element{
    constructor(){this.textContent='';this.className='';this.children=[];this.attributes={};this.listeners={};}
    append(...children){this.children.push(...children);}
    replaceChildren(...children){this.children=[...children];}
    setAttribute(name,value){this.attributes[name]=value;}
    addEventListener(name,callback){this.listeners[name]=callback;}
    getBoundingClientRect(){return {width:800,height:420};}
    getContext(){return {scale(){},fillRect(){},fillText(){},beginPath(){},moveTo(){},lineTo(){},stroke(){},save(){},translate(){},rotate(){},restore(){}};}
  }
  const elements=new Map();
  const document={getElementById(id){if(!elements.has(id))elements.set(id,new Element());return elements.get(id);},createElement(){return new Element();}};
  const sandbox=createContext({document,window:{devicePixelRatio:1,addEventListener(){}},location:{search:''},URLSearchParams,AbortSignal,
    setTimeout(){},async fetch(){throw Error('Offline page test');}});
  new Script(lidarPage.match(/<script>([\s\S]*?)<\/script>/)[1]).runInContext(sandbox);
  await new Promise(resolve=>setImmediate(resolve));
  const semi=(number,patch={})=>({actorId:'terminal_semi_'+number,role:'terminal_semi',state:'waiting',positionCm:[0,0,0],targetCm:null,speedCmPerSec:0,
    reason:'Awaiting forklift 5; stage reverse; 2 of 3 loads confirmed',description:'Terminal semi '+number+': doorway 0, 2 of 3 loads confirmed; awaiting loading completion (survey equipment cases)',
    headingDeg:90,jobId:'semi_loading',loadIds:['a','b'],completedLoadIds:['a','b'],...patch});
  sandbox.renderSupportingActors({supportingActors:[
    semi(1,{palletWeightsKg:[]}),
    semi(2,{palletWeightsKg:[138],totalWeightKg:138,averagePalletWeightKg:138}),
    semi(3,{palletWeightsKg:[138,138,138],totalWeightKg:414,averagePalletWeightKg:138}),
    semi(4,{palletWeightsKg:[218,138.25,354.5],totalWeightKg:710.75,averagePalletWeightKg:236.917}),
    semi(5)]},true);
  const rows=document.getElementById('supportingActorList').children;
  const lines=row=>row.children.filter(node=>node.className.includes('actor-weights')).map(node=>node.textContent);
  assert.deepEqual(lines(rows[0]),['Simulated pallet weights: none weighed yet'],'An empty list says nothing is weighed and states no total');
  assert.deepEqual(lines(rows[1]),['Simulated pallet weights, in the order weighed: 138 kg','1 pallet weighed · average 138 kg · total 138 kg']);
  assert.deepEqual(lines(rows[2]),['Simulated pallet weights, in the order weighed: 138 kg · 138 kg · 138 kg','3 pallets weighed · average 138 kg · total 414 kg'],
    'Per-pallet weights, the average and the total are shown in kg and labelled simulated');
  assert.equal(lines(rows[3])[0],'Simulated pallet weights, in the order weighed: 218 kg · 138.3 kg · 354.5 kg','A fraction keeps one decimal');
  assert.match(lines(rows[3])[1],/^3 pallets weighed · average 236\.9 kg · total 710\.8 kg$/);
  assert.deepEqual(lines(rows[4]),[],'A sender that records no weights gets no weight line');
  assert.ok(rows[2].children.some(node=>node.className==='actor-weights actor-weight-total'),'The summary line carries its own class');
  assert.match(rows[2].children.map(node=>node.textContent).join(' | '),/Confirmed load handoffs: 2/,'The handoff count is unchanged beside the weights');
  assert.match(lidarPage,/\.actor-list \.actor-weights\{/,'The weight lines are styled with the fleet list');
});
