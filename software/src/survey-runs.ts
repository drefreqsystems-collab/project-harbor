import type { DatabaseSync } from 'node:sqlite';
import { AppError, distance, fail, id, keys, object, stable, text, timestamp } from './domain.js';
import { DRAFT_STATIONS, SENSOR_ROLES, SENSOR_STATES, SUPPORTING_ACTOR_ROLES, SUPPORTING_ACTOR_STATES, SURVEY_PHASES, type StoredSurveyRunObservation, type SurveyRunObservation, MAX_SUPPORTING_ACTORS } from './survey-run-contract.js';
import { cargoTransferTiming, sixPhaseFinalTotal, type CargoTransferTiming, type SixPhaseFinalTotal } from './survey-totals.js';

function fields(value: unknown, names: string[], path: string, optional: string[] = []) {
  const result = object(value); keys(result,[...names,...optional]);
  for (const name of names) if (!Object.hasOwn(result,name)) fail(`${path}.${name} is required; use null for an unavailable reading.`);
  return result;
}
function numeric(value: unknown, name: string, min: number, max: number): number | null {
  if (value === null) return null;
  if (typeof value !== 'number' || !Number.isFinite(value) || value < min || value > max) fail(`${name} must be null or a finite number from ${min} through ${max}.`);
  return value;
}
function vector(value: unknown, name: string) {
  if (value === null) return;
  if (!Array.isArray(value) || value.length !== 3) fail(`${name} must be null or a three-coordinate vector in cm.`);
  for (const coordinate of value) distance(coordinate,name);
}
function validity(value: Record<string,unknown>, name: string) {
  if (typeof value.valid !== 'boolean') fail(`${name}.valid must be a boolean.`);
  if (value.valid && value.reason !== null) fail(`${name}.reason must be null when valid.`);
  if (!value.valid) text(value.reason,`${name}.reason`,240);
}
function completeFields(value: Record<string,unknown>, excluded: string[], name: string) {
  if (Object.entries(value).some(([key,item]) => !excluded.includes(key) && item === null)) fail(`${name} requires all measurements and provenance; unavailable values cannot establish completion.`);
}
function requiredNumber(value: unknown, name: string, min: number, max: number) {
  const result = numeric(value,name,min,max);
  if (result === null) fail(`${name} must be supplied when its object is present.`);
  return result;
}
function requiredVector(value: unknown, name: string) {
  vector(value,name);if (value === null) fail(`${name} must be supplied when its object is present.`);
  return value as [number,number,number];
}
/** A simulated mass in kg: a finite nonnegative number. A missing weight is omitted, never sent as null or zero. */
function weightKg(value: unknown, name: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < 0 || value > 1e6) fail(`${name} must be a finite nonnegative weight in kg, at most 1000000.`);
  return value;
}
function arithmetic(actual: number, expected: number, name: string) {
  const tolerance = 0.000001 + 1e-9 * Math.max(Math.abs(actual),Math.abs(expected));
  if (Math.abs(actual-expected) > tolerance) fail(`${name} arithmetic does not match its supplied inputs.`);
}

export function surveyRunObservation(value: unknown, now = Date.now()): SurveyRunObservation {
  const input = fields(value,['eventId','schemaVersion','source','vesselId','sequence','observedAt','scanStartedAt','scanCompletedAt','phase','phaseStatus','blockers','modelDefinition','hullPose','surveyResult','measurementBasis','draftStations','measurements','model','ballast'],'observation',['cargoSessionPrefix','sensor','supportingActors']);
  if (Object.hasOwn(input,'cargoSessionPrefix') && input.cargoSessionPrefix !== null) text(input.cargoSessionPrefix,'cargoSessionPrefix',160);
  if (Object.hasOwn(input,'sensor') && input.sensor !== null) {
    const sensor = fields(input.sensor,['role','state','stationId','stationIndex','stationCount','positionCm','targetCm','speedCmPerSec','description'],'sensor');
    if (!(SENSOR_ROLES as readonly unknown[]).includes(sensor.role)) fail('Unknown sensor role.');
    if (!(SENSOR_STATES as readonly unknown[]).includes(sensor.state)) fail('Unknown sensor state.');
    if (sensor.stationCount !== 6) fail('sensor.stationCount must be 6.');
    if (sensor.stationId !== null && !(DRAFT_STATIONS as readonly unknown[]).includes(sensor.stationId)) fail('Unknown sensor stationId.');
    const stationIndex = numeric(sensor.stationIndex,'sensor.stationIndex',1,6);
    if ((sensor.stationId === null) !== (stationIndex === null)) fail('sensor.stationId and sensor.stationIndex must be recorded together.');
    if (stationIndex !== null && !Number.isInteger(stationIndex)) fail('sensor.stationIndex must be an integer.');
    if (stationIndex !== null && DRAFT_STATIONS[stationIndex-1] !== sensor.stationId) fail('sensor.stationIndex must match sensor.stationId in DRAFT_STATIONS order.');
    vector(sensor.positionCm,'sensor.positionCm'); vector(sensor.targetCm,'sensor.targetCm');
    numeric(sensor.speedCmPerSec,'sensor.speedCmPerSec',0,1e6);
    text(sensor.description,'sensor.description',240);
    if (sensor.state === 'in_transit' && sensor.targetCm === null) fail('An in-transit sensor must record its targetCm.');
    if (sensor.state !== 'unavailable' && sensor.positionCm === null) fail('An available sensor must record its positionCm.');
  }
  if (Object.hasOwn(input,'supportingActors') && input.supportingActors !== null) {
    if (!Array.isArray(input.supportingActors) || input.supportingActors.length > MAX_SUPPORTING_ACTORS) fail(`supportingActors must be null or an array of at most ${MAX_SUPPORTING_ACTORS} actor observations.`);
    const actorIds = new Set<string>();
    for (const value of input.supportingActors) {
      const actor = fields(value,['actorId','role','state','positionCm','targetCm','speedCmPerSec','reason','description'],'supportingActor',['headingDeg','jobId','loadIds','completedLoadIds','palletWeightsKg','totalWeightKg','averagePalletWeightKg']);
      const actorId = id(actor.actorId,'supportingActor.actorId');
      if (actorIds.has(actorId)) fail('A supporting actor can appear only once in an observation.');
      actorIds.add(actorId);
      if (!(SUPPORTING_ACTOR_ROLES as readonly unknown[]).includes(actor.role)) fail('Unknown supporting actor role.');
      if (!(SUPPORTING_ACTOR_STATES as readonly unknown[]).includes(actor.state)) fail('Unknown supporting actor state.');
      vector(actor.positionCm,'supportingActor.positionCm');vector(actor.targetCm,'supportingActor.targetCm');
      numeric(actor.speedCmPerSec,'supportingActor.speedCmPerSec',0,1e6);
      text(actor.description,'supportingActor.description',240);
      if (actor.reason !== null) text(actor.reason,'supportingActor.reason',240);
      if (['waiting','blocked','unavailable'].includes(String(actor.state)) && actor.reason === null) fail('A waiting, blocked or unavailable supporting actor must name its reason.');
      if (actor.state !== 'unavailable' && actor.positionCm === null) fail('An available supporting actor must record its actual positionCm.');
      if (actor.positionCm === null && actor.speedCmPerSec !== null) fail('A supporting actor without a position cannot claim a measured speed.');
      const moving = actor.state === 'moving' || actor.state === 'returning';
      if (moving && (actor.targetCm === null || actor.speedCmPerSec === null)) fail('A moving supporting actor must record its targetCm and speedCmPerSec.');
      if (actor.state === 'complete' && (actor.targetCm !== null || actor.speedCmPerSec !== 0)) fail('A completed supporting actor must have no remaining target and zero speed.');
      if (Object.hasOwn(actor,'headingDeg') && actor.headingDeg !== null
        && (typeof actor.headingDeg !== 'number' || !Number.isFinite(actor.headingDeg))) fail('supportingActor.headingDeg must be null or a finite number in degrees.');
      if (Object.hasOwn(actor,'jobId') && actor.jobId !== null) id(actor.jobId,'supportingActor.jobId');
      for (const field of ['loadIds','completedLoadIds']) {
        if (!Object.hasOwn(actor,field)) continue;
        const values = actor[field];
        if (!Array.isArray(values) || values.length > 64) fail(`supportingActor.${field} must be an array of at most 64 load identities.`);
        const loadIds = new Set<string>();
        for (const value of values) {
          const loadId = id(value,`supportingActor.${field}`);
          if (loadIds.has(loadId)) fail(`supportingActor.${field} cannot repeat a load identity.`);
          loadIds.add(loadId);
        }
      }
      // Simulated load weights (2026-11-19): optional, so older senders and stored runs are unchanged. Each is a finite
      // nonnegative mass in kg. A total or an average is a statement about the listed weights, so it needs a nonempty
      // list and must agree with it; the sender rounds each figure to the gram, which the tolerance allows for.
      const weights = actor.palletWeightsKg;
      if (Object.hasOwn(actor,'palletWeightsKg')) {
        if (!Array.isArray(weights) || weights.length > 64) fail('supportingActor.palletWeightsKg must be an array of at most 64 weights in kg.');
        for (const weight of weights) weightKg(weight,'supportingActor.palletWeightsKg');
      }
      for (const field of ['totalWeightKg','averagePalletWeightKg']) {
        if (!Object.hasOwn(actor,field)) continue;
        const stated = weightKg(actor[field],`supportingActor.${field}`);
        if (!Array.isArray(weights) || !weights.length) fail(`supportingActor.${field} needs the nonempty palletWeightsKg it summarizes.`);
        const sum = (weights as number[]).reduce((total,weight) => total + weight,0);
        const expected = field === 'totalWeightKg' ? sum : sum / weights.length;
        if (Math.abs(stated - expected) > 0.0005 * (weights.length + 1) + 1e-9 * Math.max(stated,expected)) fail(`supportingActor.${field} does not match its palletWeightsKg.`);
      }
    }
  }
  id(input.eventId,'eventId'); id(input.vesselId,'vesselId');
  if (input.schemaVersion !== 1 || input.source !== 'unreal_simulation') fail('Survey observations require schemaVersion 1 and source unreal_simulation.');
  if (typeof input.sequence !== 'number' || !Number.isSafeInteger(input.sequence) || input.sequence < 1) fail('sequence must be a positive safe integer.');
  const observedAt = timestamp(input.observedAt), observedMs = Date.parse(observedAt);
  if (observedMs > now + 10000) fail('observedAt cannot be more than ten seconds in the future.');
  const scanStart = input.scanStartedAt === null ? null : Date.parse(timestamp(input.scanStartedAt));
  const scanEnd = input.scanCompletedAt === null ? null : Date.parse(timestamp(input.scanCompletedAt));
  if (scanStart !== null && scanStart > observedMs) fail('scanStartedAt cannot be after observedAt.');
  if (scanEnd !== null && (scanStart === null || scanEnd < scanStart || scanEnd > observedMs)) fail('A completed scan needs scanStartedAt <= scanCompletedAt <= observedAt.');
  if (!(SURVEY_PHASES as readonly unknown[]).includes(input.phase)) fail('Unknown survey phase.');
  if (!['waiting','running','complete','fault'].includes(String(input.phaseStatus)) || typeof input.phaseStatus !== 'string') fail('Unknown phaseStatus.');
  if (!Array.isArray(input.blockers) || input.blockers.length > 32) fail('blockers must be an array of at most 32 explanations.');
  for (const blocker of input.blockers) text(blocker,'blocker',240);
  if (input.phaseStatus === 'complete' && input.blockers.length !== 0) fail('A completed phase cannot have blockers.');
  if (input.phaseStatus === 'fault' && input.blockers.length === 0) fail('A fault must name its blocker.');
  if (input.measurementBasis !== null) text(input.measurementBasis,'measurementBasis',2000);
  if (input.modelDefinition !== null) {
    const definition = fields(input.modelDefinition,['description','densitySource','lightshipCenterLocalCm','otherWeightCenterLocalCm','fore','aft','holdCapacityM3','holdFillMethod'],'modelDefinition');
    for (const name of ['description','densitySource','holdFillMethod']) text(definition[name],`modelDefinition.${name}`,2000);
    for (const name of ['lightshipCenterLocalCm','otherWeightCenterLocalCm']) requiredVector(definition[name],`modelDefinition.${name}`);
    if (requiredNumber(definition.holdCapacityM3,'modelDefinition.holdCapacityM3',0,1e9) === 0) fail('modelDefinition.holdCapacityM3 must be positive.');
    for (const name of ['fore','aft']) {
      const tank = fields(definition[name],['interiorMinLocalCm','interiorMaxLocalCm','maximumFlowM3PerSec'],`modelDefinition.${name}`);
      const min = requiredVector(tank.interiorMinLocalCm,`${name}.interiorMinLocalCm`),max = requiredVector(tank.interiorMaxLocalCm,`${name}.interiorMaxLocalCm`);
      if (min.some((coordinate,index)=>coordinate>=max[index]!)) fail(`${name} interior bounds must have positive dimensions on all three axes.`);
      requiredNumber(tank.maximumFlowM3PerSec,`${name}.maximumFlowM3PerSec`,0,1e6);
    }
  }
  if (input.hullPose !== null) {
    const pose = fields(input.hullPose,['positionCm','rotationDeg'],'hullPose');
    requiredVector(pose.positionCm,'hullPose.positionCm');
    if (!Array.isArray(pose.rotationDeg) || pose.rotationDeg.length !== 3) fail('hullPose.rotationDeg must be [pitch,yaw,roll] in degrees.');
    for (const angle of pose.rotationDeg) requiredNumber(angle,'hullPose.rotationDeg',-1e7,1e7);
  }
  if (input.surveyResult !== null) {
    if (input.phase !== 'final_survey' || input.phaseStatus !== 'complete') fail('surveyResult must remain null until final_survey complete.');
    const result = fields(input.surveyResult,['baselineDisplacedTonnes','finalDisplacedTonnes','ballastChangeTonnes','otherWeightChangeTonnes','calculatedCargoChangeTonnes','physicalCargoChangeTonnes','differenceTonnes'],'surveyResult');
    for (const name of Object.keys(result)) requiredNumber(result[name],`surveyResult.${name}`,name==='baselineDisplacedTonnes'||name==='finalDisplacedTonnes'?0:-1e9,1e9);
    arithmetic(result.calculatedCargoChangeTonnes as number,(result.finalDisplacedTonnes as number)-(result.baselineDisplacedTonnes as number)-(result.ballastChangeTonnes as number)-(result.otherWeightChangeTonnes as number),'surveyResult.calculatedCargoChangeTonnes');
    arithmetic(result.differenceTonnes as number,(result.calculatedCargoChangeTonnes as number)-(result.physicalCargoChangeTonnes as number),'surveyResult.differenceTonnes');
  }
  if (!Array.isArray(input.draftStations) || input.draftStations.length !== 6) fail('Exactly six named draft stations are required.');
  for (let index = 0; index < DRAFT_STATIONS.length; index++) {
    const value = input.draftStations[index];
    const station = fields(value,['stationId','draftM','waterZCm','keelWorldCm','sensorOriginCm','hullReturnCm','sampledAt','valid','reason'],'draftStation',['waterSurfaceZCm','waveHeightCm']);
    if (station.stationId !== DRAFT_STATIONS[index]) fail(`Draft station ${index+1} must be ${DRAFT_STATIONS[index]}.`);
    numeric(station.draftM,'draftM',0,1000); numeric(station.waterZCm,'waterZCm',-1e7,1e7);
    const surface = Object.hasOwn(station,'waterSurfaceZCm') ? numeric(station.waterSurfaceZCm,'waterSurfaceZCm',-1e7,1e7) : null;
    const wave = Object.hasOwn(station,'waveHeightCm') ? numeric(station.waveHeightCm,'waveHeightCm',-2e7,2e7) : null;
    if (surface !== null || wave !== null) {
      if (surface === null || wave === null || station.waterZCm === null) fail('Wave separation requires waterSurfaceZCm, waveHeightCm and reference waterZCm together.');
      if (Math.abs((surface-(station.waterZCm as number))-wave) > 0.01) fail('waterSurfaceZCm minus reference waterZCm must equal waveHeightCm within 0.01 cm.');
    }
    for (const name of ['keelWorldCm','sensorOriginCm','hullReturnCm']) vector(station[name],name);
    if (station.sampledAt !== null && Date.parse(timestamp(station.sampledAt)) > observedMs) fail('Station sampledAt cannot be after observedAt.');
    if (scanEnd !== null && station.sampledAt !== null && (Date.parse(String(station.sampledAt)) < scanStart! || Date.parse(String(station.sampledAt)) > scanEnd)) fail('Station sampledAt must lie within the completed scan window.');
    validity(station,'draftStation');
    if (station.valid) completeFields(station,['reason','waterSurfaceZCm','waveHeightCm'],'A valid draft station');
  }
  const measurements = fields(input.measurements,['meanDraftM','listDeg','trimM','sourceCargoTonnes','inTransitCargoTonnes','receiverCargoTonnes','cargoChangeTonnes','holdFillPercent'],'measurements');
  numeric(measurements.meanDraftM,'meanDraftM',0,1000); numeric(measurements.listDeg,'listDeg',-180,180);numeric(measurements.trimM,'trimM',-1000,1000);
  for (const name of ['sourceCargoTonnes','inTransitCargoTonnes','receiverCargoTonnes']) numeric(measurements[name],name,0,1e9);
  numeric(measurements.cargoChangeTonnes,'cargoChangeTonnes',-1e9,1e9);numeric(measurements.holdFillPercent,'holdFillPercent',0,100);
  const model = fields(input.model,['waterDensityKgM3','lightshipTonnes','otherWeightTonnes','hydrostaticsMethod','valid','reason'],'model');
  numeric(model.waterDensityKgM3,'waterDensityKgM3',100,5000);numeric(model.lightshipTonnes,'lightshipTonnes',0,1e9);numeric(model.otherWeightTonnes,'otherWeightTonnes',0,1e9);
  if (model.hydrostaticsMethod !== null) text(model.hydrostaticsMethod,'hydrostaticsMethod',240);
  validity(model,'model');if (model.valid) completeFields(model,['reason'],'A valid model');
  const ballast = fields(input.ballast,['fore','aft'],'ballast');
  for (const name of ['fore','aft']) {
    const tank = fields(ballast[name],['capacityM3','contentM3','flowM3PerSec','centerOfMassCm'],`ballast.${name}`);
    const capacity = numeric(tank.capacityM3,'capacityM3',0,1e9), content = numeric(tank.contentM3,'contentM3',0,1e9);
    numeric(tank.flowM3PerSec,'flowM3PerSec',-1e6,1e6);vector(tank.centerOfMassCm,'centerOfMassCm');
    if (capacity !== null && content !== null && content > capacity) fail('Tank contentM3 cannot exceed capacityM3.');
  }
  if (input.phase === 'final_survey' && input.phaseStatus === 'complete') {
    for (const name of ['modelDefinition','hullPose','surveyResult','measurementBasis']) if (input[name] === null) fail(`Final survey completion requires ${name}.`);
    if (!model.valid || input.draftStations.some(station => !station.valid)) fail('Final survey completion requires valid model data and all six valid draft stations.');
    completeFields(measurements,[],'Final survey');
    for (const name of ['fore','aft']) completeFields(ballast[name] as Record<string,unknown>,[],`Final survey ${name} tank`);
    if (scanStart === null || scanEnd === null) fail('Final survey completion requires the actual completed six-station scan window.');
  }
  // Validation must not synthesize, round or replace native measurements.
  return input as unknown as SurveyRunObservation;
}

function stored(row: any): StoredSurveyRunObservation | null {
  return row ? {...JSON.parse(String(row.body)),runId:String(row.run_id),receivedAt:String(row.received_at)} : null;
}
/** How long a run counts as connected after its simulation last answered (a health check naming the run, or a stored observation). */
export const LINK_WINDOW_MS = 15000;
/**
 * The run's link and freshness, judged apart (project owner, 2026-11-08). The survey registers only real activity, so a
 * connected simulation with nothing new to record is "idle", never "disconnected". "disconnected" means the simulation
 * has stopped answering: no health check naming this run and no observation within the window. When the simulation has
 * not named the run since this service started (an older sender), the link is "unknown" and freshness keeps the
 * observation-age reading it always had.
 */
export function surveyRunLink(sourceAgeMs: number, contactAgeMs: number | null) {
  const recentObservation = sourceAgeMs >= 0 && sourceAgeMs <= LINK_WINDOW_MS;
  const recentContact = contactAgeMs !== null && contactAgeMs >= 0 && contactAgeMs <= LINK_WINDOW_MS;
  const connection = recentContact || recentObservation ? 'connected' : contactAgeMs === null ? 'unknown' : 'disconnected';
  const freshness = sourceAgeMs < 0 ? 'future' : sourceAgeMs <= 5000 ? 'fresh'
    : recentContact ? 'idle' : sourceAgeMs <= LINK_WINDOW_MS ? 'stale' : 'disconnected';
  return { connection, freshness };
}
export class SurveyRunStore {
  constructor(private db: DatabaseSync) {}
  /** When the simulation last named each run in a health check (memory only; it re-establishes within seconds of a restart). */
  private contact = new Map<string, number>();
  /** A health check from the simulation recording runId. An invalid id is ignored, never an error for the health check. */
  touch(runId: string, now = Date.now()) {
    if (!/^[A-Za-z0-9._:-]{1,128}$/.test(runId)) return false;
    this.contact.set(runId, now);
    return true;
  }
  // Per-run totals memo: recomputes only when the run or its cargo events grew.
  private totalsCache = new Map<string, {observationCount: number; cargoEventCount: number;
    cargoTransfer: CargoTransferTiming | null; cargoTransferReason: string | null; sixPhaseFinal: SixPhaseFinalTotal}>();
  add(runId: string, value: unknown) {
    id(runId,'runId');if (runId === 'latest') fail('latest is reserved for the latest-run route.');
    const candidate = object(value);id(candidate.eventId,'eventId');const body = stable(candidate);
    this.db.exec('BEGIN IMMEDIATE');
    try {
      const priorId = this.db.prepare('SELECT * FROM survey_run_observations WHERE event_id=?').get(candidate.eventId as string);
      if (priorId) {
        if (priorId.run_id !== runId || priorId.body !== body) throw new AppError(409,'EVENT_CONFLICT','Survey event ID conflicts with its stored run or observation.');
        this.db.exec('COMMIT');return {observation:stored(priorId)!,duplicate:true};
      }
      // Exact retries retain original receipts, including records accepted before
      // additive contract fields existed. Only new observations use current validation.
      const input = surveyRunObservation(value);
      const priorSequence = this.db.prepare('SELECT event_id FROM survey_run_observations WHERE run_id=? AND sequence=?').get(runId,input.sequence);
      if (priorSequence) throw new AppError(409,'SEQUENCE_CONFLICT','This survey run sequence is already recorded with a different event.');
      const previous = stored(this.db.prepare('SELECT * FROM survey_run_observations WHERE run_id=? ORDER BY sequence DESC LIMIT 1').get(runId));
      if (input.sequence !== (previous?.sequence ?? 0) + 1) throw new AppError(409,'SEQUENCE_ORDER','Survey observations must arrive in contiguous sequence order starting at one.');
      if (previous && input.vesselId !== previous.vesselId) fail('A survey run cannot change vessel identity.');
      if (previous && Date.parse(input.observedAt) < Date.parse(previous.observedAt)) fail('Survey observedAt cannot move backwards.');
      const phaseIndex = SURVEY_PHASES.indexOf(input.phase), previousIndex = previous ? SURVEY_PHASES.indexOf(previous.phase) : -1;
      if (!previous && phaseIndex !== 0) fail('A survey run must begin with pre_survey.');
      if (previous && (phaseIndex < previousIndex || phaseIndex > previousIndex + 1)) fail('Survey phase order cannot skip or reverse phases.');
      const firstInPhase = !previous || previous.phase !== input.phase;
      if (firstInPhase && input.phaseStatus === 'complete') fail('A phase must be observed before its completion can be recorded.');
      if (previous && firstInPhase && previous.phaseStatus !== 'complete') fail('The previous survey phase must complete before advancing.');
      if (previous && !firstInPhase && previous.phaseStatus === 'complete' && input.phaseStatus !== 'complete') fail('A completed survey phase cannot reopen.');
      if (input.phase === 'final_survey' && input.phaseStatus === 'complete') {
        const completed = this.db.prepare("SELECT DISTINCT phase FROM survey_run_observations WHERE run_id=? AND phase_status='complete'").all(runId).map(row=>row.phase);
        if (SURVEY_PHASES.slice(0,-1).some(phase=>!completed.includes(phase))) fail('Final survey requires a recorded completion for every prior phase.');
        const trim = this.db.prepare("SELECT observed_at FROM survey_run_observations WHERE run_id=? AND phase='trim_correction' AND phase_status='complete' ORDER BY sequence DESC LIMIT 1").get(runId)!;
        if (Date.parse(input.scanStartedAt!) < Date.parse(String(trim.observed_at))) fail('The final draft scan must start after trim correction completes; an earlier baseline scan cannot establish the final survey.');
      }
      const receivedAt = new Date().toISOString();
      this.db.prepare('INSERT INTO survey_run_observations VALUES (?,?,?,?,?,?,?,?)').run(input.eventId,runId,input.sequence,input.phase,input.phaseStatus,input.observedAt,body,receivedAt);
      this.db.exec('COMMIT');return {observation:{...input,runId,receivedAt},duplicate:false};
    } catch (error) { this.db.exec('ROLLBACK');throw error; }
  }
  read(runId: string, now = Date.now()) {
    id(runId,'runId');
    const latest = stored(this.db.prepare('SELECT * FROM survey_run_observations WHERE run_id=? ORDER BY sequence DESC LIMIT 1').get(runId));
    if (!latest) throw new AppError(404,'SURVEY_RUN_NOT_FOUND','No observation has been stored for this survey run.');
    const phases = SURVEY_PHASES.map(phase => {
      const observation = stored(this.db.prepare('SELECT * FROM survey_run_observations WHERE run_id=? AND phase=? ORDER BY sequence DESC LIMIT 1').get(runId,phase));
      return {phase,phaseStatus:observation?.phaseStatus ?? null,eventId:observation?.eventId ?? null,sequence:observation?.sequence ?? null,
        observedAt:observation?.observedAt ?? null,receivedAt:observation?.receivedAt ?? null,blockers:observation?.blockers ?? []};
    });
    const sourceAgeMs = now - Date.parse(latest.observedAt);
    const ballastSummary = ['ballast_adjustment','trim_correction'].map(phase => {
      const observations = this.db.prepare('SELECT * FROM survey_run_observations WHERE run_id=? AND phase=? ORDER BY sequence').all(runId,phase).map(row=>stored(row)!);
      const first = observations[0],last = observations.at(-1);
      const completed = last?.phaseStatus==='complete' ? observations.find(observation=>observation.phaseStatus==='complete') : undefined;
      const completion = completed ? {eventId:completed.eventId,sequence:completed.sequence,observedAt:completed.observedAt,
        trimM:completed.measurements.trimM??null,listDeg:completed.measurements.listDeg??null} : null;
      const tanks = Object.fromEntries((['fore','aft'] as const).map(name=>{
        const initialContentM3 = first?.ballast[name].contentM3 ?? null,finalContentM3 = last?.ballast[name].contentM3 ?? null;
        const contents = observations.map(item=>item.ballast[name].contentM3),flows = observations.map(item=>item.ballast[name].flowM3PerSec);
        return [name,{initialContentM3,finalContentM3,changeM3:initialContentM3===null||finalContentM3===null?null:finalContentM3-initialContentM3,
          contentUnchanged:contents.length<2||contents.some(item=>item===null)?null:contents.every(item=>item===initialContentM3),
          flowAlwaysZero:flows.length===0||flows.some(item=>item===null)?null:flows.every(item=>item===0)}];
      }));
      const noAdjustmentRecorded = observations.length<2 || Object.values(tanks).some(tank=>tank.contentUnchanged===null||tank.flowAlwaysZero===null)
        ? null : Object.values(tanks).every(tank=>tank.contentUnchanged && tank.flowAlwaysZero);
      return {phase,phaseStatus:last?.phaseStatus??null,completion,observationCount:observations.length,firstObservedAt:first?.observedAt??null,lastObservedAt:last?.observedAt??null,noAdjustmentRecorded,tanks};
    });
    const contactAt = this.contact.get(runId);
    const contactAgeMs = contactAt === undefined ? null : now - contactAt;
    const link = surveyRunLink(sourceAgeMs,contactAgeMs);
    return {runId,vesselId:latest.vesselId,latest,phases,ballastSummary,
      observationCount:Number(this.db.prepare('SELECT COUNT(*) AS n FROM survey_run_observations WHERE run_id=?').get(runId)!.n),sourceAgeMs,
      freshness:link.freshness,connection:link.connection,contactAgeMs,checkedAt:new Date(now).toISOString()};
  }
  latest(now = Date.now()) {
    const row = this.db.prepare('SELECT run_id FROM survey_run_observations ORDER BY julianday(observed_at) DESC,rowid DESC LIMIT 1').get();
    if (!row) throw new AppError(404,'SURVEY_RUN_NOT_FOUND','No survey run has been recorded.');
    return this.read(String(row.run_id),now);
  }
  list() {
    return this.db.prepare('SELECT run_id,COUNT(*) AS observation_count,MAX(sequence) AS last_sequence,MAX(julianday(observed_at)) AS source_time FROM survey_run_observations GROUP BY run_id ORDER BY source_time DESC LIMIT 100').all()
      .map(row=>({runId:row.run_id,observationCount:row.observation_count,lastSequence:row.last_sequence}));
  }
  observation(runId: string, eventId: string) {
    id(runId,'runId');id(eventId,'eventId');
    const result = stored(this.db.prepare('SELECT * FROM survey_run_observations WHERE run_id=? AND event_id=?').get(runId,eventId));
    if (!result) throw new AppError(404,'SURVEY_OBSERVATION_NOT_FOUND','Survey observation not found.');return result;
  }
  /** Presentation totals from this run's stored records only; pure computation, no live source.
   * Recomputes only when the run or its cargo events grew: a full aggregate over a long run
   * otherwise costs ~1 s per call, and the in-world board polls every second. */
  totals(runId: string, now = Date.now()) {
    id(runId,'runId');
    const summary = this.read(runId,now);
    const observationCount = (this.db.prepare('SELECT COUNT(*) AS n FROM survey_run_observations WHERE run_id=?').get(runId) as {n:number}).n;
    const prefix = typeof summary.latest.cargoSessionPrefix==='string' ? summary.latest.cargoSessionPrefix : null;
    // New simulation receipts are owned by their native run ID. Preserve the
    // event-prefix association of immutable historical sensor records.
    const cargoWhere = "((job_id=? AND json_extract(body,'$.source')='simulated') OR (json_extract(body,'$.source')='sensor' AND substr(id,1,length(?))=?)) AND json_extract(body,'$.kind') IN ('lidar_scan','cargo_phase')";
    const cargoEventCount = prefix
      ? (this.db.prepare('SELECT COUNT(*) AS n FROM events WHERE '+cargoWhere).get(runId,prefix,prefix) as {n:number}).n
      : 0;
    const cached = this.totalsCache.get(runId);
    const cachedAggregates = cached && cached.observationCount===observationCount && cached.cargoEventCount===cargoEventCount ? cached : null;
    let cargoTransfer: CargoTransferTiming | null;
    let cargoTransferReason: string | null = 'No cargo session prefix recorded by this run.';
    let sixPhaseFinal: SixPhaseFinalTotal;
    if (cachedAggregates) {
      cargoTransfer = cachedAggregates.cargoTransfer;
      cargoTransferReason = cachedAggregates.cargoTransferReason;
      sixPhaseFinal = cachedAggregates.sixPhaseFinal;
    } else {
      // Indexed single-row reads: never materialize the whole run for one aggregate.
      const fetchRow = (sql: string) => {
        const result = this.db.prepare(sql).get(runId) as any|undefined;
        return result ? stored(result)! : null;
      };
      const initial = fetchRow("SELECT * FROM survey_run_observations WHERE run_id=? AND phase='pre_survey' AND phase_status='complete' ORDER BY sequence DESC LIMIT 1")
        ?? fetchRow('SELECT * FROM survey_run_observations WHERE run_id=? ORDER BY sequence LIMIT 1');
      const finalComplete = fetchRow("SELECT * FROM survey_run_observations WHERE run_id=? AND phase='final_survey' AND phase_status='complete' ORDER BY sequence DESC LIMIT 1");
      // Readings follow the latest stored completion record; the timing stops at the
      // survey's own completion so a running session cannot inflate the final total.
      const finalCompletion = fetchRow("SELECT * FROM survey_run_observations WHERE run_id=? AND phase='final_survey' AND phase_status='complete' ORDER BY sequence ASC LIMIT 1");
      const phaseRows = new Map(this.db.prepare(
        "SELECT phase, MIN(sequence) AS firstSeq, MIN(CASE WHEN phase_status='complete' THEN sequence END) AS completeSeq FROM survey_run_observations WHERE run_id=? GROUP BY phase")
        .all(runId).map((row:any)=>[row.phase as string,row]));
      const observedAt = (sequence:number|null|undefined) => {
        if (sequence===null||sequence===undefined) return null;
        const found = this.db.prepare('SELECT observed_at FROM survey_run_observations WHERE run_id=? AND sequence=?').get(runId,sequence) as {observed_at:string}|undefined;
        return found?.observed_at ?? null; };
      const phases = SURVEY_PHASES.map(phase => {
        const phaseRow = phaseRows.get(phase) as {firstSeq:number,completeSeq:number|null}|undefined;
        return { phase, startedAt: observedAt(phaseRow?.firstSeq), completedAt: observedAt(phaseRow?.completeSeq) };
      });
      if (prefix) {
        const rows = this.db.prepare('SELECT body FROM events WHERE '+cargoWhere).all(runId,prefix,prefix) as {body:string}[];
        cargoTransfer = cargoTransferTiming(rows.map(row=>JSON.parse(String(row.body))));
        cargoTransferReason = null;
      } else {
        cargoTransfer = null;
      }
      sixPhaseFinal = sixPhaseFinalTotal({
        initial: initial ? { observedAt: initial.observedAt, measurements: initial.measurements, ballast: initial.ballast } : null,
        final: finalComplete ? { observedAt: (finalCompletion ?? finalComplete).observedAt, measurements: finalComplete.measurements,
          ballast: finalComplete.ballast, surveyResult: finalComplete.surveyResult } : null,
        phases });
      this.totalsCache.set(runId, { observationCount, cargoEventCount, cargoTransfer, cargoTransferReason, sixPhaseFinal });
    }
    return { runId, vesselId: summary.vesselId, freshness: summary.freshness, connection: summary.connection, contactAgeMs: summary.contactAgeMs, sourceAgeMs: summary.sourceAgeMs,
      observationCount: summary.observationCount, cargoSessionPrefix: prefix, cargoTransfer,
      ...(cargoTransferReason ? { cargoTransferReason } : {}), sixPhaseFinal, checkedAt: new Date(now).toISOString() };
  }
}
