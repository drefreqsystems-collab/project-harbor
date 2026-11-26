import { DatabaseSync } from 'node:sqlite';
import { mkdirSync } from 'node:fs';
import { dirname } from 'node:path';
import { randomUUID } from 'node:crypto';
import { HarborStore } from './harbor.js';
import { lidarPoints, lidarStatus } from './lidar.js';
import { SurveyRunStore } from './survey-runs.js';
import { AppError, bounds, calculate, CARGO_PHASES, count, distance, fail, hash, id, keys, object, observation, phase, revision, source, stable, surveyInput, text, timestamp } from './domain.js';

export class Store {
  db: DatabaseSync;
  harbor: HarborStore;
  surveyRuns: SurveyRunStore;
  constructor(path: string) {
    if (path !== ':memory:') mkdirSync(dirname(path), { recursive: true });
    this.db = new DatabaseSync(path);
    this.db.exec(`PRAGMA foreign_keys=ON; PRAGMA journal_mode=WAL; PRAGMA synchronous=FULL; PRAGMA busy_timeout=5000;`);
    const version = this.db.prepare('PRAGMA user_version').get() as { user_version: number };
    if (version.user_version > 3) { this.db.close(); throw new Error('Database schema is newer than this application.'); }
    this.db.exec(`BEGIN;
      CREATE TABLE IF NOT EXISTS surveys (id TEXT NOT NULL,revision INTEGER NOT NULL,input TEXT NOT NULL,created_at TEXT NOT NULL,PRIMARY KEY(id,revision));
      CREATE TABLE IF NOT EXISTS reports (id TEXT PRIMARY KEY,survey_id TEXT NOT NULL,revision INTEGER NOT NULL,body TEXT NOT NULL,UNIQUE(survey_id,revision),FOREIGN KEY(survey_id,revision) REFERENCES surveys(id,revision));
      CREATE TABLE IF NOT EXISTS events (id TEXT PRIMARY KEY,job_id TEXT NOT NULL,body TEXT NOT NULL,received_at TEXT NOT NULL);
      CREATE INDEX IF NOT EXISTS events_job ON events(job_id);
      CREATE TABLE IF NOT EXISTS policy_events (id TEXT PRIMARY KEY,body TEXT NOT NULL);
      CREATE TABLE IF NOT EXISTS policy (singleton INTEGER PRIMARY KEY CHECK(singleton=1),body TEXT NOT NULL);
      CREATE TABLE IF NOT EXISTS flight_jobs (id TEXT PRIMARY KEY,job_id TEXT NOT NULL,body TEXT NOT NULL);
      COMMIT;`);
    if(version.user_version<2)this.db.exec(`BEGIN;
      CREATE TABLE harbor_observations (id TEXT PRIMARY KEY,session_id TEXT NOT NULL,sequence INTEGER NOT NULL,source_timestamp TEXT NOT NULL,body TEXT NOT NULL,received_at TEXT NOT NULL,UNIQUE(session_id,sequence));
      CREATE INDEX harbor_observations_time ON harbor_observations(source_timestamp DESC,sequence DESC);
      PRAGMA user_version=2; COMMIT;`);
    this.harbor=new HarborStore(this.db);
    if(version.user_version<3)this.db.exec(`BEGIN;
      CREATE TABLE survey_run_observations (event_id TEXT PRIMARY KEY,run_id TEXT NOT NULL,sequence INTEGER NOT NULL,phase TEXT NOT NULL,phase_status TEXT NOT NULL,observed_at TEXT NOT NULL,body TEXT NOT NULL,received_at TEXT NOT NULL,UNIQUE(run_id,sequence));
      CREATE INDEX survey_runs_source_time ON survey_run_observations(observed_at DESC);
      CREATE INDEX survey_runs_phase ON survey_run_observations(run_id,phase,sequence DESC);
      PRAGMA user_version=3; COMMIT;`);
    // Additive schema-3 index: retain the original timestamps and the older
    // release's storage contract. Lexical observed_at order is incorrect for
    // optional fractions/offsets and cannot serve latest()'s ordering. An ASC index
    // also orders its implicit rowid ASC, so a reverse scan serves both DESC
    // terms (including same-instant ties) without scanning/sorting the bodies.
    this.db.exec('CREATE INDEX IF NOT EXISTS survey_runs_chronological_time ON survey_run_observations(julianday(observed_at))');
    this.surveyRuns=new SurveyRunStore(this.db);
  }
  close() { this.db.close(); }
  transaction<T>(fn: () => T): T {
    this.db.exec('BEGIN IMMEDIATE');
    try { const result = fn(); this.db.exec('COMMIT'); return result; }
    catch (error) { this.db.exec('ROLLBACK'); throw error; }
  }
  survey(surveyId: string, rev?: number) {
    id(surveyId);
    const row = (rev === undefined ? this.db.prepare('SELECT * FROM surveys WHERE id=? ORDER BY revision DESC LIMIT 1').get(surveyId)
      : this.db.prepare('SELECT * FROM surveys WHERE id=? AND revision=?').get(surveyId, revision(rev))) as any;
    if (!row) throw new AppError(404, 'SURVEY_NOT_FOUND', 'Survey or revision not found.');
    return { id: row.id, revision: row.revision, ...JSON.parse(row.input), createdAt: row.created_at };
  }
  listSurveys() {
    return this.db.prepare('SELECT id,MAX(revision) AS revision FROM surveys GROUP BY id ORDER BY id').all().map(row => this.survey(String(row.id), Number(row.revision)));
  }
  create(value: unknown) {
    const body = object(value); const { id: proposed, ...fields } = body;
    const surveyId = proposed === undefined ? `survey-${randomUUID()}` : id(proposed);
    const input = surveyInput(fields);
    const existing = this.db.prepare('SELECT input FROM surveys WHERE id=? AND revision=1').get(surveyId);
    if (existing) {
      if (stable(input) !== stable(JSON.parse(String(existing.input)))) throw new AppError(409,'SURVEY_CONFLICT','Survey ID already has different inputs.');
      return this.survey(surveyId, 1);
    }
    this.db.prepare('INSERT INTO surveys VALUES (?,?,?,?)').run(surveyId,1,JSON.stringify(input),new Date().toISOString());
    return this.survey(surveyId,1);
  }
  revise(surveyId: string, value: unknown) {
    const body = object(value); const { expectedRevision, ...fields } = body;
    const expected = revision(expectedRevision); const input = surveyInput(fields);
    return this.transaction(() => {
      const current = this.survey(surveyId);
      if (current.revision !== expected) throw new AppError(409,'REVISION_CONFLICT','Survey changed; reload before revising.');
      if (current.vesselId !== input.vesselId) fail('A survey revision cannot change vessel identity.');
      this.db.prepare('INSERT INTO surveys VALUES (?,?,?,?)').run(surveyId,expected+1,JSON.stringify(input),new Date().toISOString());
      return this.survey(surveyId,expected+1);
    });
  }
  calculate(surveyId: string, value: unknown) {
    const body = object(value); keys(body, ['inputRevision']);
    const survey = this.survey(surveyId, body.inputRevision === undefined ? undefined : revision(body.inputRevision));
    const existing = this.db.prepare('SELECT body FROM reports WHERE survey_id=? AND revision=?').get(surveyId,survey.revision);
    if (existing) return JSON.parse(String(existing.body));
    const { id: unusedId, revision: inputRevision, createdAt: unusedTime, ...inputs } = survey;
    const report = { id:`report-${hash({surveyId,inputRevision}).slice(0,24)}`,surveyId,inputRevision,
      calculationVersion:'corrected-displacement-v1',mode:'corrected-displacement-reconciliation',...calculate(inputs),
      sample:inputs.sample, inputs, createdAt:new Date().toISOString() };
    this.db.prepare('INSERT INTO reports VALUES (?,?,?,?)').run(report.id,surveyId,inputRevision,JSON.stringify(report));
    return report;
  }
  report(surveyId: string, rev?: number) {
    const survey = this.survey(surveyId,rev);
    const row = this.db.prepare('SELECT body FROM reports WHERE survey_id=? AND revision=?').get(surveyId,survey.revision);
    if (!row) throw new AppError(404,'REPORT_NOT_FOUND','This survey revision has not been calculated.');
    return JSON.parse(String(row.body));
  }
  private nativeCargoContext(runId: string) {
    id(runId,'jobId');
    const row=this.db.prepare('SELECT body FROM survey_run_observations WHERE run_id=? ORDER BY sequence DESC LIMIT 1').get(runId);
    return row ? JSON.parse(String(row.body)) : null;
  }
  private requireEventJob(jobId: string) {
    if (!this.nativeCargoContext(jobId)) this.survey(jobId);
  }
  addEvent(value: unknown) {
    const body = object(value); keys(body,['eventId','jobId','vesselId','source','sourceTimestamp','kind','payload']);
    const eventId = id(body.eventId,'eventId'), jobId = id(body.jobId,'jobId');
    const vesselId = id(body.vesselId,'vesselId');
    const inputSource = source(body.source);
    const sourceTimestamp = timestamp(body.sourceTimestamp);
    const payload = object(body.payload);
    if (body.kind === 'measurement') {
      keys(payload,['observation','correctedDisplacement','nonCargoWeight','unit','assumptionsConfirmed']);
      if (payload.observation !== 'initial' && payload.observation !== 'final') fail('Unknown observation stage.');
      if (payload.unit !== 'tonne' || payload.assumptionsConfirmed !== true) fail('Measurement needs metric tonnes and confirmed corrections.');
      observation({correctedDisplacement:payload.correctedDisplacement,nonCargoWeight:payload.nonCargoWeight});
    } else if (body.kind === 'site_status') {
      keys(payload,['status']); text(payload.status,'status',240);
    } else if (body.kind === 'lidar_scan') {
      // Measured returns keep their sensor or simulation origin. Geometry only: point counts and
      // bounds are never converted into draft-survey tonnage here.
      keys(payload,['operationId','cargoId','phaseId','scanSchemaVersion','sourceBounds','pointCount','surfaceTopZCm','pointsCm']);
      id(payload.operationId,'operationId'); id(payload.cargoId,'cargoId');
      if (phase(payload.phaseId) !== 'source_scan_ready') fail('A LiDAR scan registers the source_scan_ready phase.');
      text(payload.scanSchemaVersion,'scanSchemaVersion',40);
      const sourceBounds = bounds(payload.sourceBounds);
      const pointCount = count(payload.pointCount,'pointCount');
      if (pointCount === 0) fail('A LiDAR scan must return measured points.');
      if (Object.hasOwn(payload,'pointsCm')) lidarPoints(payload.pointsCm,pointCount,sourceBounds);
      distance(payload.surfaceTopZCm,'surfaceTopZCm');
      if (inputSource !== 'sensor' && inputSource !== 'simulated') fail('A LiDAR scan requires source "sensor" or "simulated".');
    } else if (body.kind === 'cargo_phase') {
      keys(payload,['operationId','cargoId','phaseId','detail']);
      id(payload.operationId,'operationId'); id(payload.cargoId,'cargoId');
      phase(payload.phaseId); text(payload.detail,'detail',240);
      if (inputSource !== 'sensor' && inputSource !== 'simulated') fail('A cargo phase requires source "sensor" or "simulated".');
    } else fail('Unknown event kind.');
    const event = {eventId,jobId,vesselId,source:inputSource,sourceTimestamp,kind:body.kind,payload};
    const existing = this.db.prepare('SELECT * FROM events WHERE id=?').get(eventId);
    if (existing) {
      if (stable(JSON.parse(String(existing.body))) !== stable(event)) throw new AppError(409,'EVENT_CONFLICT','Event ID was reused with different data.');
      return {event:{...event,receivedAt:existing.received_at},duplicate:true};
    }
    const cargoEvent = body.kind === 'lidar_scan' || body.kind === 'cargo_phase';
    if (cargoEvent && inputSource === 'simulated') {
      // A native observation is durable before cargo control starts. It owns
      // the receiver and cargo prefix; this path creates no sample survey.
      const native = this.nativeCargoContext(jobId);
      if (!native) throw new AppError(404,'SURVEY_RUN_NOT_FOUND','Simulated cargo requires an existing native survey run.');
      if (native.source !== 'unreal_simulation' || native.vesselId !== vesselId) fail('Simulated cargo vessel does not match the native survey run.');
      if (typeof native.cargoSessionPrefix !== 'string' || !native.cargoSessionPrefix.length
          || !String(payload.operationId).startsWith(native.cargoSessionPrefix)) fail('Cargo operation does not belong to this native survey run.');
    } else {
      const survey = this.survey(jobId);
      if (survey.vesselId !== vesselId) fail('Event vessel does not match the survey.');
      if (inputSource === 'simulated' && !survey.sample) fail('Simulated events require a sample survey.');
    }
    if (body.kind === 'lidar_scan' || body.kind === 'cargo_phase') {
      // One operation registers the six phases once each, in order. The first
      // phase belongs to the sensor scan, so no later phase can stand without it.
      const operationId = String(payload.operationId);
      const prior = this.events(jobId).filter(e => (e.kind === 'lidar_scan' || e.kind === 'cargo_phase') && e.payload.operationId === operationId);
      const expected = CARGO_PHASES[prior.length];
      if (!expected) fail('This operation already registered all six phases.');
      if (prior.length === 0 && body.kind !== 'lidar_scan') fail('The first phase must be registered by the LiDAR source scan.');
      if (payload.phaseId !== expected) fail(`Phase out of order: this operation expects ${expected}.`);
      if (prior.length > 0 && prior[0].payload.cargoId !== payload.cargoId) fail('Phase cargo identity does not match this operation.');
    }
    const receivedAt = new Date().toISOString();
    this.db.prepare('INSERT INTO events VALUES (?,?,?,?)').run(eventId,jobId,JSON.stringify(event),receivedAt);
    return {event:{...event,receivedAt},duplicate:false};
  }
  events(jobId?: string) {
    if(jobId !== undefined) this.requireEventJob(jobId);
    const rows = jobId ? this.db.prepare('SELECT * FROM events WHERE job_id=? ORDER BY rowid').all(jobId) : this.db.prepare('SELECT * FROM events ORDER BY rowid').all();
    return rows.map(row => ({...JSON.parse(String(row.body)),receivedAt:row.received_at}));
  }
  lidarStatus(jobId?: string, now = Date.now()) {
    if (jobId !== undefined) this.requireEventJob(jobId);
    const native = jobId !== undefined ? this.nativeCargoContext(jobId) : null;
    return lidarStatus(this.db,jobId,now,typeof native?.cargoSessionPrefix==='string' ? native.cargoSessionPrefix : undefined);
  }
  event(eventId: string) {
    const row = this.db.prepare('SELECT * FROM events WHERE id=?').get(id(eventId));
    if (!row) throw new AppError(404,'EVENT_NOT_FOUND','Event not found.');
    return {...JSON.parse(String(row.body)),receivedAt:row.received_at};
  }
  policy() {
    const row = this.db.prepare('SELECT body FROM policy WHERE singleton=1').get();
    return row ? JSON.parse(String(row.body)) : {restricted:true,operatorClearance:false,updatedAt:null,safeResponse:'suspend_new_assignments'};
  }
  setPolicy(value: unknown) {
    const body = object(value); keys(body,['eventId','restricted','operatorClearance','sourceTimestamp']);
    const eventId = id(body.eventId); timestamp(body.sourceTimestamp);
    if (typeof body.restricted !== 'boolean' || typeof body.operatorClearance !== 'boolean') fail('Restriction and clearance must be booleans.');
    if (!body.restricted && !body.operatorClearance) fail('Explicit simulated operator clearance is required to resume.');
    return this.transaction(() => {
      const exists = this.db.prepare('SELECT body FROM policy_events WHERE id=?').get(eventId);
      if (exists) {
        if (stable(JSON.parse(String(exists.body))) !== stable(body)) throw new AppError(409,'EVENT_CONFLICT','Policy event conflict.');
        return this.policy();
      }
      const current = this.policy();
      if (current.sourceTimestamp && Date.parse(String(body.sourceTimestamp)) < Date.parse(current.sourceTimestamp)) throw new AppError(409,'STALE_POLICY','Older policy cannot replace current policy.');
      const policy = {restricted:body.restricted,operatorClearance:body.operatorClearance,sourceTimestamp:body.sourceTimestamp,updatedAt:new Date().toISOString(),safeResponse:'suspend_new_assignments'};
      this.db.prepare('INSERT INTO policy_events VALUES (?,?)').run(eventId,JSON.stringify(body));
      this.db.prepare('INSERT OR REPLACE INTO policy VALUES (1,?)').run(JSON.stringify(policy));
      if (body.restricted) {
        for (const job of this.jobs()) if (job.status === 'queued') {
          job.status = 'suspended'; this.db.prepare('UPDATE flight_jobs SET body=? WHERE id=?').run(JSON.stringify(job),job.id);
        }
      }
      return policy;
    });
  }
  addJob(value: unknown) {
    const body = object(value); keys(body,['id','jobId']); const jobId = id(body.jobId,'jobId'), jobIdKey = id(body.id);
    this.survey(jobId); const existing = this.db.prepare('SELECT body FROM flight_jobs WHERE id=?').get(jobIdKey);
    if (existing) {
      const job = JSON.parse(String(existing.body));
      if (job.jobId !== jobId) throw new AppError(409,'JOB_CONFLICT','Flight job belongs to another survey.');
      return job;
    }
    const policy = this.policy();
    const job = {id:jobIdKey,jobId,status:policy.restricted || !policy.operatorClearance ? 'suspended':'queued',createdAt:new Date().toISOString(),simulated:true};
    this.db.prepare('INSERT INTO flight_jobs VALUES (?,?,?)').run(job.id,jobId,JSON.stringify(job));
    return job;
  }
  jobs() { return this.db.prepare('SELECT body FROM flight_jobs ORDER BY rowid').all().map(row => JSON.parse(String(row.body))); }
  status() {
    const measurement = this.db.prepare("SELECT body,received_at FROM events WHERE json_extract(body,'$.kind')='measurement' ORDER BY julianday(json_extract(body,'$.sourceTimestamp')) DESC, rowid DESC LIMIT 1").get();
    const site = this.db.prepare("SELECT body,received_at FROM events WHERE json_extract(body,'$.kind')='site_status' ORDER BY julianday(json_extract(body,'$.sourceTimestamp')) DESC, rowid DESC LIMIT 1").get();
    const lastMeasurement = measurement ? {...JSON.parse(String(measurement.body)),receivedAt:measurement.received_at}:null;
    const age = lastMeasurement ? Date.now()-Date.parse(lastMeasurement.sourceTimestamp):null;
    return {lastMeasurement,lastSiteStatus:site ? {...JSON.parse(String(site.body)),receivedAt:site.received_at}:null,
      measurementAgeMs:age,measurementFreshness:age === null ? 'unavailable':age < 0 || age > 30000 ? 'stale':'fresh',flightPolicy:this.policy()};
  }
}
