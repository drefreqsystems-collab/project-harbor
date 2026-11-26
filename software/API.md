# FREQUENCY draft-survey API v1

Implementation contract for this build; verify /health before claiming availability. Base URL http://127.0.0.1:9630. JSON requests/responses. Errors: {error:{code,message}} with 400 validation, 404 absent, 409 conflicting revision/event, 413 large body. No report approval or physical machinery/flight commands are exposed.

GET /health returns {service:"frequency-draft-survey",version:"0.1.0",status:"ok",schemaVersion:3}.

GET /v1/status returns {lastMeasurement:event|null,lastSiteStatus:event|null,measurementFreshness:"fresh"|"stale"|"unavailable",measurementAgeMs:number|null,flightPolicy:object}. Freshness uses sourceTimestamp with a 30-second window; site-status updates cannot make an old measurement fresh. Future-dated measurements are not fresh. GET /reports/:surveyId?revision=N renders the persisted report as HTML for human review.

POST /v1/surveys accepts {id?,vesselId,direction:"discharge"|"loading",unit:"tonne",sample:boolean,source:"manual"|"imported"|"simulated"|"sensor",sourceTimestamp:ISO8601,assumptionsConfirmed:true,vesselDataRevision:string,initial:{correctedDisplacement:number,nonCargoWeight:number},final:{correctedDisplacement:number,nonCargoWeight:number}}. Nonnegative finite masses; displacement must be >= nonCargoWeight. Returns 201 {survey:{id,revision:1,...inputs,createdAt}}. Same id and identical input is idempotent; conflicting input is 409. Invalid or unknown fields rejected.

GET /v1/surveys/:id returns {survey:...}. POST /v1/surveys/:id/revisions accepts a complete survey input without id plus expectedRevision:number; append immutable revision (409 if stale), return {survey:...}.

POST /v1/surveys/:id/calculate accepts {inputRevision?:number}; defaults latest. Returns {report:{id,surveyId,inputRevision,calculationVersion:"corrected-displacement-v1",mode:"corrected-displacement-reconciliation",unit:"tonne",cargoQuantity:number,initialNet:number,finalNet:number,reviewStatus:"awaiting_review"|"needs_review",sample:boolean,inputs:originalInput,warnings:string[],createdAt}}. Negative cargoQuantity is retained, reviewStatus needs_review, not silently made positive. Calculation is persisted and repeated calculation of the same revision returns same report.

GET /v1/surveys/:id/report?revision=N returns {report:...}; default latest input revision's report; 404 if that revision has not been calculated. GET /v1/surveys lists {surveys:[latest revisions]}.

Known sample: vesselId BARGE-SAMPLE-001, direction discharge, unit tonne, sample true, source simulated, assumptionsConfirmed true, vesselDataRevision synthetic-v1, initial 5000/1000, final 3800/900. Expected 1100 tonnes discharged. No claim of raw-draft processing or field calibration.

POST /v1/events accepts {eventId,jobId:surveyId,vesselId,source:"simulated"|"manual"|"imported"|"sensor",sourceTimestamp:ISO8601,kind:"measurement"|"site_status",payload:object}. Measurement payload is {observation:"initial"|"final",correctedDisplacement:number,nonCargoWeight:number,unit:"tonne",assumptionsConfirmed:true}; site_status payload is {status:string}. Job must exist, vessel must match. Returns {event:{...input,receivedAt},duplicate:boolean}. Identical event replay returns original record; conflicting replay 409. This event ledger does not silently revise approved inputs. GET /v1/events?jobId=... returns {events:[...]}; no jobId returns all. GET /v1/events/:id returns {event:...}.

GET /v1/flight-policy returns {restricted:boolean,operatorClearance:boolean,updatedAt:string|null}. POST /v1/flight-policy accepts {eventId,restricted:boolean,operatorClearance:boolean,sourceTimestamp:ISO8601}. Restrictions persist through restart. Removing restriction requires operatorClearance true. Defaults restricted true, operatorClearance false. POST /v1/flight-jobs accepts {id,jobId:surveyId}; returns {job:{id,jobId,status:"suspended"|"queued",createdAt}}. Existing queued jobs become suspended on restriction. Identical job IDs are idempotent; mismatched survey conflicts. GET /v1/flight-jobs returns {jobs:[...]}. These are simulated work assignments, never aircraft control. No live drone permission is implied.

Environment: FREQ_PORT defaults 9630; FREQ_DB_PATH defaults var/frequency.sqlite relative to the service directory. Launch: npm run build, then npm start. Tests may launch node --experimental-sqlite dist/server.js with isolated port/database. Bind only 127.0.0.1. There is no authentication for this local-only initial service; do not expose or tunnel it. State-changing browser requests must not be accepted cross-origin.
# Ongoing harbor observations

The same application also implements an actual-only simulation observation
path. It creates no survey, displacement fixture, calculation or report.
Current local surface: `http://127.0.0.1:9633/harbor`. The dedicated database is
`var/harbor-live/frequency.sqlite`; existing survey/test databases are separate.

- `POST /v1/harbor/observations` persists an immutable native observation and
  returns `{event, duplicate}`. A matching retry retains the original receipt;
  conflicting event IDs or session sequences return 409.
- `GET /v1/harbor/observations/:eventId` returns `{event}`; missing IDs return
  404 with `EVENT_NOT_FOUND`, supporting the existing outbox's reconciliation.
- `GET /v1/harbor/status` returns the newest source observation, its original
  and received timestamps, source age, connection state, live flag and count.
- `GET /harbor` displays those API records and refreshes once per second.

An observation has `eventId`, `kind: harbor_observation`, `source: simulated`,
`sourceTimestamp`, `siteId: FREQUENCY-WaterReset`, native `sessionId`, a positive
safe `sequence`, and `payload`. Payload version 1 includes the observed map,
simulation identity/state, world seconds, calibration hold, source/receiver
identities and controller inventory counts, grab position/jaw angles, and
the actual cargo identity roster. Cargo columns declare position in cm,
speed in cm/s, source-departure and receiver-settlement flags, and physics state.
Actor/component names stay stable across simulation worlds; session and
simulation IDs distinguish process lifetime and separate play worlds.

Source freshness uses original observation time, including when older queued
records arrive after recovery. After five seconds the record is stale, and
after fifteen seconds the native connection is disconnected. A fresh stopped
or paused simulation remains connected but has `live: false`. Failed page API
requests mark the display disconnected and its prior values explicitly not
live. Unavailable participants and missing survey/field inputs stay unavailable.
These observations are simulation-sourced, not field measurements or physical
cargo acceptance. Inventory counts are not draft-survey tonnage.

Harbor observations use an additive SQLite schema-2 table, separate from survey
events. The endpoint body limit is 1 MiB. Existing survey APIs and calculation
semantics are preserved below.

## Cargo sensor scans and the six-phase survey

POST /v1/events also accepts kind "lidar_scan" and kind "cargo_phase". Both accept source "sensor" or
"simulated"; manual/imported origins are rejected. A lidar_scan payload is {operationId,cargoId,phaseId:"source_scan_ready",scanSchemaVersion,
sourceBounds:{minX,minY,minZ,maxX,maxY,maxZ},pointCount,surfaceTopZCm,pointsCm?}. Bounds are world-space centimetres and
must have each maximum at or above its minimum; pointCount must be above zero. A cargo_phase payload is
{operationId,cargoId,phaseId,detail}.

`pointsCm`, when supplied, is an array of actual measured world-space returns:
`[xCm,yCm,zCm][]`. Each return must contain exactly three finite numeric
coordinates; the number of returns must equal `pointCount` and cannot exceed
65,536. Every coordinate must lie within the corresponding `sourceBounds`
minimum/maximum, allowing 0.01 cm for numerical boundary error. Accepted values
are retained exactly; the service never generates, rounds, clamps, or replaces
points. A malformed, mismatched or out-of-bounds array is rejected before
storage. Legacy scans without `pointsCm` remain accepted and visibly report
that their point coordinates were not supplied. `POST /v1/events` has an 8 MiB
body limit to accommodate the bounded array. Other endpoint limits are unchanged.

Current Unreal cargo records use `source: "simulated"`, `jobId` equal to the
durable native survey run ID and `vesselId` equal to its actual receiving vessel.
Before acceptance, that run must already have a stored `unreal_simulation`
observation with the same vessel and a nonempty `cargoSessionPrefix` matching
the operation ID. Missing runs, different receivers and unrelated prefixes are
rejected. This route creates no sample survey or calculation. Event/job LiDAR
reads accept the same native run ID. Native simulation records cannot use the
conventional `sensor` route without a separate existing survey.

Conventional sensor records retain the existing survey/vessel contract. Older
Unreal records labeled `sensor` retain their original payload and receipt;
historical records are not rewritten. A scan or phase is never field validation
or a completed draft calculation merely because it was stored.

The six phases are source_scan_ready, crane_target_accepted, loaded_lift_started, receiver_release, cargo_settled,
empty_return_ready. Within one operationId they register once each, in that order: the first must be the LiDAR
scan, later phases cannot skip ahead or reset, a seventh is refused, and cargoId must stay the same identity
through the operation. Event ID idempotency and 409 on conflicting replay work as they do for other kinds.

Scan geometry is not tonnage. A point count, bound, or surface height is never converted into corrected
displacement or cargo quantity, and these events do not create or revise a draft survey calculation.

### Live scanner display

- `GET /lidar` serves the local read-only point-cloud and six-phase display.
  Optional `?jobId=...` selects an existing survey job; omission selects the
  selected native survey run's source scan when a run is recorded. `?runId=...`
  pins survey, cargo and totals to that run even after a newer run produces a scan.
  Native run reads include original legacy sensor events by their recorded
  cargo prefix. It refreshes the API once per second.
- `GET /v1/lidar/status?jobId=...` returns `{scan, phases, scanAgeMs,
  scanFreshness, freshnessWindowMs, pointsAvailable, operationState,
  lastEventSourceTimestamp, lastEventReceivedAt, checkedAt}`. `scan` is the
  original persisted event with its original `receivedAt`, or `null`.
- The six `phases` entries are in canonical order, each with `phaseId`,
  `status: "recorded" | "pending"`, and its stored `eventId`, `sourceTimestamp`
  and `receivedAt` (all null for pending). Only the selected scan's matching
  job and operation contribute acknowledgements. Unknown jobs return 404.
- `scanFreshness` is `fresh` for source ages from zero through 30,000 ms,
  `stale` after that, `future` when the source clock is ahead, or `unavailable`
  without a scan. Late receipt of older scans does not replace newer source
  state or make an old scan fresh. `operationState` is `in_progress`, `complete`
  (six stored acknowledgements), or `unavailable`.

The page renders only stored `pointsCm`, with selectable XY and XZ projections
and colour by measured Z. The cloud stays still until another source scan is
stored. The page distinguishes API connectivity, scan freshness and phase
registration; a reachable API never proves an actively scanning sensor. Failed
reads display disconnected and mark retained records as previous, not live.
No survey inputs, tonnage, artificial point clouds, scan motion or physical
acceptance are inferred from these records. Schema 3 adds the separate survey-run
observations below; the LiDAR event contract and existing stored records are unchanged.

## Native six-phase survey runs

The exact TypeScript input contract is `src/survey-run-contract.ts`. This is a
separate record path from the six cargo transfer events. No transfer event,
server status, scan point count or receipt completes a survey phase automatically.

- `POST /v1/survey-runs/:runId/observations` accepts `SurveyRunObservation` and
  returns `{observation:{...input,runId,receivedAt},duplicate}`. The endpoint
  retains the complete native payload and original receipt. Its body limit is
  256 KiB. It does not require or create a corrected-displacement survey record.
- `GET /v1/survey-runs/:runId` returns `{runId,vesselId,latest,phases,ballastSummary,
  observationCount,sourceAgeMs,freshness,checkedAt}`. `latest` is the entire
  stored observation. The six ordered phase entries contain `phase`,
  `phaseStatus`, `eventId`, `sequence`, `observedAt`, `receivedAt`, and `blockers`.
  An unobserved phase has null state/receipt fields and an empty blocker array;
  it is displayed as not recorded.
- `GET /v1/survey-runs/latest` selects the run with the newest original
  observation time, then returns the same shape. `latest` is reserved and
  cannot be used as a new run ID. No run returns 404 `SURVEY_RUN_NOT_FOUND`.
- `GET /v1/survey-runs` returns `{runs:[{runId,observationCount,lastSequence}]}`
  for the latest 100 runs.
- `GET /v1/survey-runs/:runId/observations/:eventId` returns `{observation}`
  for durable outbox reconciliation. Missing observation returns 404.

Every input field except `cargoSessionPrefix`, `sensor`, and `supportingActors` is required. Unavailable measurement values must be explicit
`null`, never absent fields or substituted zeroes. Top-level fields include
`eventId`, `schemaVersion:1`, `source:"unreal_simulation"`, `vesselId`, a positive
safe-integer `sequence`, `observedAt`, `scanStartedAt`, `scanCompletedAt`,
`phase`, `phaseStatus`, `blockers`, `draftStations`, `measurements`, `model`,
`ballast`, `modelDefinition`, `hullPose`, `surveyResult`, and `measurementBasis`.
The last four fields are required nullable fields, including before they are
available. Times use ISO UTC timestamps. Observations more than ten seconds
ahead of the local clock are rejected; older queued records retain their times.

`sensor?:SurveySensorState|null` is optional for older senders. When present it records
the scanner drone's job at that observation exactly as the runtime reported it:
`role` (`hull_station`, `cargo_scan`, `standby`), `state` (`in_transit`,
`measuring_station`, `returning_to_origin`, `holding_at_origin`, `sweeping`,
`fault`, `unavailable`), `stationId`/`stationIndex` (recorded together only while
working a draft station, in `DRAFT_STATIONS` order), `stationCount:6`,
`positionCm` (actual drone position; required unless unavailable), `targetCm`
(required while in transit), `speedCmPerSec` and a plain `description`. The
service never infers or fills the drone's state; `/lidar` shows the description.

`supportingActors?:SurveySupportingActorState[]|null` optionally records supporting
actors at that same observation time. Every entry has `actorId`, `role`
(`service_truck`, `terminal_semi`, `forklift`, or `tug`), `state` (`waiting`, `moving`, `working`, `returning`, `complete`,
`blocked`, `unavailable`), `positionCm`, `targetCm`, `speedCmPerSec`, `reason`, and
`description`. Actor IDs must be unique within the observation, with at most 24
entries (the current landside fleet reports nineteen: three service trucks,
four terminal semis and twelve forklifts; the separate tug makes twenty).
Positions and targets use world centimetres without rounding. Position
is required unless unavailable; an unknown position requires unknown speed.
Moving and returning require an actual target and numeric speed. Waiting,
blocked and unavailable require a reason. Complete requires a null remaining
target and zero speed. The native `description` names the actual job; a generic
state never establishes an unseen load handoff or crew action.

Each actor can additionally supply `headingDeg?:number|null` (finite native
heading in degrees, retained without normalization), `jobId?:string|null`,
`loadIds?:string[]`, and `completedLoadIds?:string[]`. IDs are 1–120 ASCII
letters, digits, underscores or hyphens and start with a letter or digit.
Each load array is limited to 64 distinct identities. `loadIds` names currently
carried material; `completedLoadIds` names explicitly recorded physical
destination handoffs. Neither arrival nor `state:complete` adds a delivered
identity. Separate actors may mention the same load during its recorded handoff;
identities must be unique within each individual array. Missing optional fields
stay omitted. Explicit null heading/job remains unknown, and empty load arrays
are retained as reported; the application does not fill historical gaps.

Simulated load weights (added 2026-11-19; the Unreal harbor sends them on its
`terminal_semi` actors). An actor can additionally supply
`palletWeightsKg?:number[]`, `totalWeightKg?:number` and
`averagePalletWeightKg?:number`, all in kilograms. `palletWeightsKg` lists the
weights the trailer's loader recorded, in the order it weighed them: one entry
the moment its forks came clear of a pallet, before that handoff is counted in
`completedLoadIds`. Each weight is a finite number from 0 through 1000000, at
most 64 per list. A pallet that was not weighed has no entry, so an empty list
means nothing weighed yet and a missing list means the sender does not report
weights. `totalWeightKg` and `averagePalletWeightKg` are optional statements
about that list: each needs a nonempty `palletWeightsKg` and must equal its sum
or its mean, allowing for rounding of every figure to the gram
(0.0005 kg × (entries + 1)). A total that disagrees with its pallets is refused
with `INVALID_INPUT`; the application stores what was sent and never computes or
fills a weight. These are masses of bodies in the simulation, not scale
readings: `/lidar` shows them on each terminal semi as "Simulated pallet
weights" with the pallets weighed, their average and their total.

The record inherits the native survey run, vessel, cargo-session association,
source timestamp and receipt timestamp. The service stores the exact actor
snapshots with their observation receipts; it neither derives transitions nor
advances survey/cargo phases when an actor completes. Missing or null actor data
remains unrecorded; an empty array reports no actors, not route clearance.
`/lidar` displays every actor's exact native job description and reason, reported
heading, assignment presence, carried-load count and physical-delivery receipt
count in separate readable rows. Exact actor/job/load identities stay in the
observation evidence rather than product labels. The page labels stale or
disconnected readings as previous, and does not carry actor state forward when
a later sender omits it. This additive field requires no database migration.

`cargoSessionPrefix?:string|null` is the optional compatibility field connecting
the native run to its cargo operations. A supplied string must be nonempty and
at most 160 characters. The exact native value is retained; the service never
constructs a prefix from run ID, timestamp, or vessel. When a native run is
selected (explicit `runId` or the available latest native run), `/lidar` displays
cargo scan/transfer records only if the scan's `payload.operationId` starts with
the supplied prefix. Missing linkage or a different session clears the cloud,
identities and transfer ledger to waiting for this run. The survey is read
before the cargo display, preventing a transient cross-run cloud. No native
run selected/available preserves the standalone cargo view.

`GET /v1/lidar/status` remains unchanged: optional `jobId`, newest source scan,
then that operation's own receipts. It has no operation/session history selector.
If that latest scan belongs elsewhere, the selected survey view waits instead
of searching for or promoting an older operation. Raw history is available
through `/v1/events?jobId=...`, and exact receipts through `/v1/events/:id`.

Phases are exactly `pre_survey`, `ballast_adjustment`, `crane_position`,
`cargo_load`, `trim_correction`, `final_survey`. Status is `waiting`, `running`,
`complete`, or `fault`. New observations are accepted in contiguous sequence
order starting at 1. Run vessel identity cannot change, time cannot move
backward, phases cannot skip or reverse, and a phase first appears as
waiting/running/fault before its completion. The previous phase must complete
before advancing. A completed phase may receive further complete observations
but cannot reopen. Completion requires an empty blocker list; fault requires
a blocker explanation. Repeated identical event IDs preserve the exact original
receipt; conflicting event IDs or run/sequence reuse return 409. Missing
sequence predecessors return 409 `SEQUENCE_ORDER` for an ordered sender retry.
Exact original payloads accepted before the four added contract fields remain
readable and retryable with their original receipt; no migration inserts nulls
or changes their body. New observations must supply all current contract fields.

`draftStations` contains exactly these six station IDs in this order:
`fore_port`, `fore_starboard`, `mid_port`, `mid_starboard`, `aft_port`,
`aft_starboard`. Each retains nullable `draftM`, `waterZCm`, `keelWorldCm`,
`sensorOriginCm`, `hullReturnCm`, and `sampledAt`, plus boolean `valid` and
nullable `reason`. Coordinates are finite `[x,y,z]` vectors in world cm. A valid
station requires every reading and `reason:null`; an invalid station requires
a nonempty reason. No station time may exceed `observedAt`.

Two optional nullable station fields preserve native wave separation:
`waterSurfaceZCm` is the instantaneous surface Z and `waveHeightCm` is its
signed height above the `waterZCm` reference. New native observations use the
water body's actual mean reference plane as `waterZCm` for quasi-static draft
and hydrostatic calculations; `measurementBasis` identifies that choice.
Historical `waterZCm` values and their basis are never changed or reinterpreted.
Absent or null wave fields stay unavailable and do not invalidate an otherwise
valid station. If either new value is non-null, both and `waterZCm` must be
finite numbers, and `abs((waterSurfaceZCm - waterZCm) - waveHeightCm) <= 0.01 cm`.
The service validates that relationship without altering the supplied values.
The expandable station table labels the reference, instantaneous surface and
signed wave readings separately; these simulation values make no field-accuracy
claim. Existing final survey arithmetic and completion gates are unchanged.

`measurements` contains nullable `meanDraftM`, `listDeg`, `trimM`,
`sourceCargoTonnes`, `inTransitCargoTonnes`, `receiverCargoTonnes`,
`cargoChangeTonnes`, and `holdFillPercent`. Metres, degrees, metric tonnes and
percent are explicit; zero is retained only when the sender actually supplies
zero. The service stores these native quantities without deriving cargo mass
from LiDAR points or replacing existing corrected-displacement calculations.

`model` contains nullable `waterDensityKgM3`, `lightshipTonnes`,
`otherWeightTonnes`, and `hydrostaticsMethod`, plus `valid` and `reason`. Valid
models require all provenance fields and `reason:null`; invalid models require
an explanation. `ballast.fore` and `ballast.aft` each carry nullable
`capacityM3`, `contentM3`, signed `flowM3PerSec`, and `centerOfMassCm`.
Known content cannot exceed known capacity. Missing tanks remain unavailable.

`modelDefinition`, when present, contains nonempty `description`, `densitySource`,
and `holdFillMethod`; finite `lightshipCenterLocalCm` and
`otherWeightCenterLocalCm` vectors; positive `holdCapacityM3`; and `fore`/`aft`
objects containing `interiorMinLocalCm`, `interiorMaxLocalCm`, and nonnegative
`maximumFlowM3PerSec`. Tank bounds must have positive extent on each local axis.
The description identifies this record's model source and its specific simulation
assumptions. Structural models derive modeled lightship from hull structure and
declared material inputs; historical saved-immersion models retain their original
baseline-fit description. The service does not infer or relabel the model source,
and neither mode represents vessel field specifications. All nested fields are required and non-null when the object is
present. `hullPose` similarly requires finite `positionCm:[x,y,z]` in world cm
and `rotationDeg:[pitch,yaw,roll]` in Unreal degrees. `measurementBasis` is a
nonempty explanation of the current geometry/water calculated drafts and the
retained initial/final LiDAR readings with their actual station sample times.

`surveyResult` remains null except on `final_survey` with `phaseStatus:complete`.
It contains seven finite, non-null metric-tonne values:
`baselineDisplacedTonnes`, `finalDisplacedTonnes`, `ballastChangeTonnes`,
`otherWeightChangeTonnes`, `calculatedCargoChangeTonnes`,
`physicalCargoChangeTonnes`, and `differenceTonnes`. Displacements cannot be
negative; changes are signed. The service checks these supplied relationships:

```
calculatedCargoChangeTonnes = finalDisplacedTonnes - baselineDisplacedTonnes
                           - ballastChangeTonnes - otherWeightChangeTonnes
differenceTonnes = calculatedCargoChangeTonnes - physicalCargoChangeTonnes
```

Each comparison permits `0.000001 t + 1e-9 * max(abs(actual), abs(expected))`;
the service does not round, recalculate, replace, or force the difference to
zero. Checking arithmetic does not certify the runtime's physical inputs.

The read-only `ballastSummary` has one entry per `ballast_adjustment` and
`trim_correction`, with `phase`, nullable `phaseStatus`, `completion`, `observationCount`, `firstObservedAt`,
`lastObservedAt`, nullable `noAdjustmentRecorded`, and `tanks.fore`/`tanks.aft`.
Each tank summary includes nullable `initialContentM3`, `finalContentM3`,
`changeM3`, `contentUnchanged`, and `flowAlwaysZero`. `noAdjustmentRecorded`
is true only with at least two phase observations, known contents/flows in
every observation, unchanged contents throughout and every reported flow zero.
It is null when records are insufficient and false when the complete records
show change or flow. An outward-and-return transfer is not labelled unchanged
just because its final content matches the first. This summary describes the
stored samples, not motion between them or a machinery command.

`completion` is null unless the phase's latest recorded state is complete.
For a completed phase it preserves the **first completion observation's**
`eventId`, `sequence`, `observedAt`, nullable `trimM` and nullable `listDeg`.
Later heartbeats or later phases do not replace those measured completion
values. The display combines them with unchanged tank contents and all-zero
recorded flows when that evidence exists. Running/faulted phases remain labelled
running/faulted with completion not recorded. Historical missing trim/list stay
unavailable; the service infers no tolerance, necessity or physical explanation.

`scanStartedAt` and `scanCompletedAt` describe the actual six-station draft scan
window, not the cargo source scan. They are nullable while unavailable/in
progress. A completed window requires `scanStartedAt <= scanCompletedAt <=
observedAt`; every supplied station sample time must lie inside that window.
Final survey completion requires all prior phase completions, six valid
stations, a valid model, all eight measured values, both complete tank readings,
non-null `modelDefinition`, `hullPose`, `measurementBasis`, and `surveyResult`,
and a completed scan window starting at or after recorded trim-correction
completion. A sequential drone scan may span longer than five seconds. Original
station sample times are preserved; an old baseline scan cannot be reused as
the final scan.

Freshness uses the latest observation's original time: fresh through five
seconds, stale through fifteen seconds, disconnected afterward, or future
when ahead of the current clock. Freshness does not certify measurement or
physical validity. `/lidar?runId=...` selects a survey run; omission selects
latest. The page reads survey data independently of cargo transfer receipts,
shows source age, the actual scan window, six station readings, ballast/model
provenance and blockers, configured assumptions, hull pose, and the final cargo
reconciliation. Numeric values are readouts of stored data, not machinery
controls. The page explains zero-flow unchanged ballast only from the persisted
phase summaries and marks retained values as previous after API failure.

### Schema-3 deployment

This build adds only `survey_run_observations` and its indexes; existing survey,
report, cargo event and harbor tables are retained. Before promoting the staged
release, finish the current native run, retain its readback, stop the existing
port-9630 listener, and make a consistent SQLite backup of `var/frequency.sqlite`
with the SQLite backup API/command. Launch the frozen release using the same
`FREQ_DB_PATH` and `FREQ_PORT=9630`. Verify health schema 3, the original cargo
receipt, and the new run routes. No alternate writable presentation database is
created. Older schema-2 releases cannot open schema 3; rollback requires the
retained pre-migration backup and its compatible release, preserving any newer
records separately. Staging does not authorize a live process restart.
