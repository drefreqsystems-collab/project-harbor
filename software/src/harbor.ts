import { AppError, fail, id, keys, object, stable, text, timestamp } from './domain.js';
import type { DatabaseSync } from 'node:sqlite';

export const harborColumns = ['id','position_cm','speed_cm_per_s','source_departed','receiver_settled','physics_active'];
const states = ['simulation_running','simulation_paused','simulation_stopped','participants_unavailable','world_unavailable','wrong_map','observer_stopped'];
function number(value: unknown, name: string, min = -1e12, max = 1e12): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < min || value > max) fail(`${name} is outside its finite numeric range.`);
  return value;
}
function count(value: unknown, name: string, max = 100000) {
  const n = number(value,name,0,max); if (!Number.isInteger(n)) fail(`${name} must be an integer.`); return n;
}
function vector(value: unknown) {
  if (!Array.isArray(value) || value.length !== 3) fail('Position needs three coordinates in centimetres.');
  return value.map(n => number(n,'positionCm'));
}
function barge(value: unknown, max = 100000) {
  if (value === null) return null;
  const b=object(value); keys(b,['id','positionCm','inventoryCount']);
  return {id:id(b.id),positionCm:vector(b.positionCm),inventoryCount:count(b.inventoryCount,'inventoryCount',max)};
}
// Version 2 (part two step 4, 2026-11-03): the SC1 grain crane moves hundreds of thousands of grains, so its cargo is
// the crane's measured custody by mass instead of one row per body, and the harbor fleet's actual jobs travel with it.
const fleetStates = ['working','moving','returning','blocked','waiting','complete','unavailable'];
function custody(value: unknown) {
  if (value === null) return null;
  const c=object(value); keys(c,['bodyCount','sourceTonnes','inTransitTonnes','receiverTonnes','deliveredTransfers']);
  return {bodyCount:count(c.bodyCount,'bodyCount',10000000),sourceTonnes:number(c.sourceTonnes,'sourceTonnes',0,1e6),
    inTransitTonnes:number(c.inTransitTonnes,'inTransitTonnes',0,1e6),receiverTonnes:number(c.receiverTonnes,'receiverTonnes',0,1e6),
    deliveredTransfers:count(c.deliveredTransfers,'deliveredTransfers',1000)};
}
function fleet(value: unknown) {
  if (!Array.isArray(value) || value.length > 24) fail('The harbor fleet is a list of at most 24 machines.');
  const seen=new Set<string>();
  return value.map(item=>{
    const f=object(item); keys(f,['actorId','role','jobId','state','description','reason','positionCm']);
    const actorId=id(f.actorId,'actorId'); if(seen.has(actorId))fail('Fleet identities must be unique.'); seen.add(actorId);
    if(typeof f.state!=='string'||!fleetStates.includes(f.state))fail('Unknown fleet job state.');
    return {actorId,role:id(f.role,'role'),jobId:id(f.jobId,'jobId'),state:f.state,description:text(f.description,'description',240),
      reason:f.reason===null?null:text(f.reason,'reason',240),positionCm:f.positionCm===null?null:vector(f.positionCm)};
  });
}
export function harborObservation(value: unknown) {
  const e=object(value); keys(e,['eventId','kind','source','sourceTimestamp','siteId','sessionId','sequence','payload']);
  if(e.kind!=='harbor_observation' || e.source!=='simulated' || e.siteId!=='FREQUENCY-WaterReset') fail('Only simulation-sourced WaterReset harbor observations belong here.');
  const p=object(e.payload), v2=p.version===2;
  keys(p,['version','map','simulationId','state','worldSeconds','calibrationHold','sourceBarge','receiverBarge','grab','cargo',...(v2?['custody','fleet']:[])]);
  if((p.version!==1&&!v2) || !states.includes(String(p.state)) || typeof p.state!=='string') fail('Unknown harbor observation version or state.');
  if(v2&&(!('custody' in p)||!('fleet' in p))) fail('Version 2 observations carry the measured custody and the fleet.');
  const running=p.state==='simulation_running'||p.state==='simulation_paused';
  const simulationId=p.simulationId===null?null:id(p.simulationId);
  if(running && simulationId===null) fail('A running world needs a simulation identity.');
  const worldSeconds=p.worldSeconds===null?null:number(p.worldSeconds,'worldSeconds',0);
  if(running && worldSeconds===null) fail('A running world needs its actual simulation time.');
  let grab=null;
  if(p.grab!==null){const g=object(p.grab);keys(g,['id','positionCm','leftJawDegrees','rightJawDegrees']);grab={id:id(g.id),positionCm:vector(g.positionCm),leftJawDegrees:number(g.leftJawDegrees,'leftJawDegrees',-360,360),rightJawDegrees:number(g.rightJawDegrees,'rightJawDegrees',-360,360)};}
  let cargo=null;
  if(p.cargo!==null){
    const c=object(p.cargo);keys(c,['count','moving','columns','rows']);
    if(stable(c.columns)!==stable(harborColumns)||!Array.isArray(c.rows)||c.rows.length>10000) fail('Cargo rows need the declared identity, units and state columns.');
    const seen=new Set<string>();
    const rows=c.rows.map(row=>{
      if(!Array.isArray(row)||row.length!==6) fail('Invalid cargo row.');
      const identity=id(row[0]);if(seen.has(identity))fail('Cargo identities must be unique.');seen.add(identity);
      if(row.slice(3).some(x=>typeof x!=='boolean'))fail('Cargo state flags must be booleans.');
      return [identity,vector(row[1]),row[2]===null?null:number(row[2],'speed_cm_per_s',0),...row.slice(3)];
    });
    const total=count(c.count,'cargo count'),moving=count(c.moving,'moving count');
    if(total!==rows.length||moving!==rows.filter(r=>typeof r[2]==='number'&&r[2]>1).length)fail('Cargo counts disagree with the observed bodies.');
    cargo={count:total,moving,columns:harborColumns,rows};
  }
  const sourceBarge=barge(p.sourceBarge,v2?10000000:100000),receiverBarge=barge(p.receiverBarge,v2?10000000:100000);
  const measured=v2?custody(p.custody):null;
  if(running&&(!sourceBarge||!receiverBarge||!grab||(!cargo&&!measured)))fail('Running observations need all existing harbor participants.');
  const sequence=number(e.sequence,'sequence',1,Number.MAX_SAFE_INTEGER);if(!Number.isSafeInteger(sequence))fail('Sequence must be a positive safe integer.');
  const common={map:text(p.map,'map',240),simulationId,state:p.state,worldSeconds,calibrationHold:p.calibrationHold===null?null:number(p.calibrationHold,'calibrationHold',0,1),sourceBarge,receiverBarge,grab,cargo};
  return {eventId:id(e.eventId),kind:'harbor_observation',source:'simulated',sourceTimestamp:timestamp(e.sourceTimestamp),siteId:e.siteId,sessionId:id(e.sessionId),sequence,
    payload:v2?{version:2,...common,custody:measured,fleet:fleet(p.fleet)}:{version:1,...common}};
}

export class HarborStore {
  constructor(private db:DatabaseSync){}
  add(value:unknown){
    const event=harborObservation(value);
    if(Date.parse(event.sourceTimestamp)>Date.now()+2000)fail('A future observation cannot establish a live harbor connection.');
    const existing=this.db.prepare('SELECT body,received_at FROM harbor_observations WHERE id=?').get(event.eventId);
    if(existing){if(stable(JSON.parse(String(existing.body)))!==stable(event))throw new AppError(409,'EVENT_CONFLICT','Harbor event identity conflicts with its original observation.');return {event:{...event,receivedAt:existing.received_at},duplicate:true};}
    const sameSequence=this.db.prepare('SELECT id FROM harbor_observations WHERE session_id=? AND sequence=?').get(event.sessionId,event.sequence);
    if(sameSequence)throw new AppError(409,'EVENT_CONFLICT','This native session sequence already belongs to another event.');
    const receivedAt=new Date().toISOString();
    this.db.prepare('INSERT INTO harbor_observations VALUES (?,?,?,?,?,?)').run(event.eventId,event.sessionId,event.sequence,new Date(event.sourceTimestamp).toISOString(),JSON.stringify(event),receivedAt);
    return {event:{...event,receivedAt},duplicate:false};
  }
  event(eventId:string){
    const row=this.db.prepare('SELECT body,received_at FROM harbor_observations WHERE id=?').get(id(eventId));
    if(!row)throw new AppError(404,'EVENT_NOT_FOUND','Harbor observation not found.');
    return {...JSON.parse(String(row.body)),receivedAt:row.received_at};
  }
  status(now=Date.now()){
    const row=this.db.prepare('SELECT body,received_at FROM harbor_observations ORDER BY source_timestamp DESC, sequence DESC LIMIT 1').get();
    const event=row?{...JSON.parse(String(row.body)),receivedAt:row.received_at}:null;
    const age=event?now-Date.parse(event.sourceTimestamp):null;
    const connection=age===null?'unavailable':age<0?'stale':age>15000?'disconnected':age>5000?'stale':'connected';
    return {connection,live:connection==='connected'&&event?.payload.state==='simulation_running',observedAgeMs:age,serverTime:new Date(now).toISOString(),event,
      scope:'Actual Unreal world observations; simulation-sourced, not field measurements.',
      unavailable:['raw draft readings','vessel hydrostatic tables','water density and non-cargo weights','field timing and cost baselines','draft-survey cargo quantity'],
      storedObservations:Number(this.db.prepare('SELECT COUNT(*) AS n FROM harbor_observations').get()!.n)};
  }
}
