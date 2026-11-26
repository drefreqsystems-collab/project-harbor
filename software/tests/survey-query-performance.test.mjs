import test from 'node:test';
import assert from 'node:assert/strict';
import {mkdtempSync,rmSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {DatabaseSync} from 'node:sqlite';
import {Store} from '../dist/store.js';
import {surveyRunObservation} from '../dist/survey-runs.js';
import {stable} from '../dist/domain.js';

const latestSql='SELECT run_id FROM survey_run_observations ORDER BY julianday(observed_at) DESC,rowid DESC LIMIT 1';
const indexName='survey_runs_chronological_time';
const stations=['fore_port','fore_starboard','mid_port','mid_starboard','aft_port','aft_starboard'];
// Valid explicitly simulated test observations; all databases are temporary.
function observation(eventId,observedAt,sequence=1) {
  return {eventId,schemaVersion:1,source:'unreal_simulation',vesselId:'isolated-vessel',sequence,observedAt,
    scanStartedAt:null,scanCompletedAt:null,phase:'pre_survey',phaseStatus:'waiting',blockers:['Waiting for isolated test readings'],
    modelDefinition:null,hullPose:null,surveyResult:null,measurementBasis:'Isolated performance fixture. '.repeat(60),
    draftStations:stations.map(stationId=>({stationId,draftM:null,waterZCm:null,keelWorldCm:null,sensorOriginCm:null,hullReturnCm:null,sampledAt:null,valid:false,reason:'No test reading'})),
    measurements:{meanDraftM:null,listDeg:null,trimM:null,sourceCargoTonnes:null,inTransitCargoTonnes:null,receiverCargoTonnes:null,cargoChangeTonnes:null,holdFillPercent:null},
    model:{waterDensityKgM3:null,lightshipTonnes:null,otherWeightTonnes:null,hydrostaticsMethod:null,valid:false,reason:'No test model'},
    ballast:{fore:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null},aft:{capacityM3:null,contentM3:null,flowM3PerSec:null,centerOfMassCm:null}}};
}
function assertIndexed(db) {
  const plan=db.prepare('EXPLAIN QUERY PLAN '+latestSql).all().map(row=>row.detail);
  assert.ok(plan.some(detail=>detail.includes('USING INDEX '+indexName)),JSON.stringify(plan));
  assert.ok(plan.every(detail=>!detail.includes('TEMP B-TREE')),JSON.stringify(plan));
}

test('latest-run index retains source-time offsets, fractional seconds and receipt tie order across restart',()=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-latest-')),path=join(dir,'test.sqlite');let store;
  try {
    store=new Store(path);
    assert.throws(()=>store.surveyRuns.latest(),error=>error.code==='SURVEY_RUN_NOT_FOUND');
    const cases=[
      ['later-utc','2026-01-01T00:30:00.100Z'],
      ['no-fraction-older','2026-01-01T00:30:00Z'],
      ['lexically-later-but-older','2026-01-01T02:00:00+02:00'],
      ['same-instant-later-receipt','2025-12-31T19:30:00.100-05:00'],
      ['fractionally-newer','2026-01-01T00:30:00.101Z'],
      ['old-backfill','2026-01-01T00:00:00.999Z']
    ];
    const expected=['later-utc','later-utc','later-utc','same-instant-later-receipt','fractionally-newer','fractionally-newer'];
    const receipts=[];
    for (const [i,[runId,time]] of cases.entries()) {
      const input=observation(runId,time);
      if(time.endsWith('Z'))receipts.push(store.surveyRuns.add(runId,input));
      else {
        // New API inputs remain UTC-only. Offset rows exercise preservation of
        // existing SQLite history, not a broadened ingestion contract.
        assert.throws(()=>surveyRunObservation(input),/ISO UTC/);
        const receivedAt='2026-01-02T00:00:00Z';
        store.db.prepare('INSERT INTO survey_run_observations VALUES (?,?,?,?,?,?,?,?)').run(input.eventId,runId,1,input.phase,input.phaseStatus,time,stable(input),receivedAt);
        receipts.push({observation:{...input,runId,receivedAt},duplicate:false});
      }
      assert.equal(store.surveyRuns.latest().runId,expected[i]);
      assert.equal(store.surveyRuns.observation(runId,runId).observedAt,time);
    }
    assertIndexed(store.db);
    // Simulate an existing schema-3 database predating this additive index.
    store.db.exec('DROP INDEX '+indexName);
    const before=store.db.prepare('SELECT rowid,* FROM survey_run_observations ORDER BY rowid').all();
    store.close();store=new Store(path);
    assert.equal(store.db.prepare('PRAGMA user_version').get().user_version,3);
    assert.deepEqual(store.db.prepare('SELECT rowid,* FROM survey_run_observations ORDER BY rowid').all(),before);
    assertIndexed(store.db);
    assert.equal(store.surveyRuns.latest().runId,'fractionally-newer');
    for(const [i,[runId,time]] of cases.entries())assert.deepEqual(store.surveyRuns.add(runId,observation(runId,time)),{...receipts[i],duplicate:true});
    store.close();store=new Store(path);assertIndexed(store.db);
  } finally {store?.close();rmSync(dir,{recursive:true,force:true});}
});

test('full latest-run response stays identical while history lookup avoids the body scan and sort',t=>{
  const dir=mkdtempSync(join(tmpdir(),'frequency-survey-query-')),path=join(dir,'test.sqlite');let store;
  try {
    store=new Store(path);store.db.exec('DROP INDEX '+indexName);
    const input=observation('isolated-history','2026-01-01T00:00:00Z');surveyRunObservation(input);
    const insert=store.db.prepare('INSERT INTO survey_run_observations VALUES (?,?,?,?,?,?,?,?)');
    const rowCount=25000;
    store.db.exec('BEGIN');
    for(let i=1;i<=rowCount;i++) {
      const item={...input,eventId:'isolated-history-'+i,sequence:i,observedAt:new Date(Date.parse(input.observedAt)+i).toISOString()};
      insert.run(item.eventId,'isolated-history',i,item.phase,item.phaseStatus,item.observedAt,JSON.stringify(item),item.observedAt);
    }
    store.db.exec('COMMIT');
    store.surveyRuns.add('isolated-current',observation('isolated-current','2026-02-01T00:00:00Z'));
    const now=Date.parse('2026-02-01T00:00:01Z');
    const beforeStart=performance.now(),before=store.surveyRuns.latest(now),beforeMs=performance.now()-beforeStart;
    const beforePlan=store.db.prepare('EXPLAIN QUERY PLAN '+latestSql).all().map(row=>row.detail);
    assert.ok(beforePlan.some(detail=>detail.includes('TEMP B-TREE')));
    store.close();
    const migrateStart=performance.now();store=new Store(path);const indexBuildMs=performance.now()-migrateStart;
    const afterStart=performance.now(),after=store.surveyRuns.latest(now),afterMs=performance.now()-afterStart;
    assert.deepEqual(after,before);assertIndexed(store.db);
    const summary={historicalObservations:rowCount,bodyBytes:JSON.stringify(input).length,beforeMs,afterMs,indexBuildMs};
    t.diagnostic(JSON.stringify(summary));
    // A raw schema-3 client can still append and the database maintains the
    // index without application-side caches or summary backfills.
    store.close();store=undefined;
    const legacy=new DatabaseSync(path);
    try {
      const appended=observation('legacy-append','2026-03-01T00:00:00Z');
      legacy.prepare('INSERT INTO survey_run_observations VALUES (?,?,?,?,?,?,?,?)').run(appended.eventId,'legacy-append',1,appended.phase,appended.phaseStatus,appended.observedAt,JSON.stringify(appended),appended.observedAt);
    } finally {legacy.close();}
    store=new Store(path);assert.equal(store.surveyRuns.latest().runId,'legacy-append');assertIndexed(store.db);
  } finally {store?.close();rmSync(dir,{recursive:true,force:true});}
});
