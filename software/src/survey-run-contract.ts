/** Native runtime contract. All measurements describe the Unreal simulation, never a field survey. */
export const SURVEY_PHASES = ['pre_survey','ballast_adjustment','crane_position','cargo_load','trim_correction','final_survey'] as const;
export const DRAFT_STATIONS = ['fore_port','fore_starboard','mid_port','mid_starboard','aft_port','aft_starboard'] as const;
export type SurveyPhase = typeof SURVEY_PHASES[number];
export type SurveyPhaseStatus = 'waiting' | 'running' | 'complete' | 'fault';
export type PointCm = [number,number,number];

export interface DraftStationReading {
  stationId: typeof DRAFT_STATIONS[number];
  draftM: number | null;
  /** Water reference plane for current native records; consult measurementBasis for historical records. */
  waterZCm: number | null;
  /** Optional compatibility fields. Actual instantaneous surface and signed height above waterZCm. */
  waterSurfaceZCm?: number | null;
  waveHeightCm?: number | null;
  keelWorldCm: PointCm | null;
  sensorOriginCm: PointCm | null;
  hullReturnCm: PointCm | null;
  sampledAt: string | null;
  valid: boolean;
  reason: string | null;
}
export interface BallastTankReading {
  capacityM3: number | null;
  contentM3: number | null;
  flowM3PerSec: number | null;
  centerOfMassCm: PointCm | null;
}
export interface SimulationTankDefinition {
  interiorMinLocalCm: PointCm;
  interiorMaxLocalCm: PointCm;
  maximumFlowM3PerSec: number;
}
export interface SurveyModelDefinition {
  /** This record's model source and assumptions, such as structural plate modeling or a historical saved-baseline fit; not field specifications. */
  description: string;
  densitySource: string;
  lightshipCenterLocalCm: PointCm;
  otherWeightCenterLocalCm: PointCm;
  fore: SimulationTankDefinition;
  aft: SimulationTankDefinition;
  holdCapacityM3: number;
  holdFillMethod: string;
}
export interface SurveyResult {
  baselineDisplacedTonnes: number;
  finalDisplacedTonnes: number;
  ballastChangeTonnes: number;
  otherWeightChangeTonnes: number;
  /** Final displacement minus baseline displacement, ballast change and other-weight change. */
  calculatedCargoChangeTonnes: number;
  physicalCargoChangeTonnes: number;
  /** Calculated minus physical cargo change; a nonzero discrepancy is retained. */
  differenceTonnes: number;
}
/** Task 03: the scanner drone's current job, recorded by the runtime with each observation. */
export const SENSOR_ROLES = ['hull_station','cargo_scan','standby'] as const;
export type SensorRole = typeof SENSOR_ROLES[number];
export const SENSOR_STATES = ['in_transit','measuring_station','returning_to_origin','holding_at_origin','holding_position','sweeping','fault','unavailable'] as const;
export type SensorState = typeof SENSOR_STATES[number];
export interface SurveySensorState {
  role: SensorRole;
  state: SensorState;
  /** Present only while the drone works a hull draft station. */
  stationId: typeof DRAFT_STATIONS[number] | null;
  /** 1-based; present only while the drone works a hull draft station. */
  stationIndex: number | null;
  stationCount: 6;
  /** Actual drone world position in cm; null when the drone is unavailable. */
  positionCm: PointCm | null;
  /** Flight target while in transit; otherwise null. */
  targetCm: PointCm | null;
  speedCmPerSec: number | null;
  /** Plain-language job description shown on both displays. */
  description: string;
}

export const SUPPORTING_ACTOR_STATES = ['waiting','moving','working','returning','complete','blocked','unavailable'] as const;
export type SupportingActorState = typeof SUPPORTING_ACTOR_STATES[number];
export const SUPPORTING_ACTOR_ROLES = ['service_truck','terminal_semi','forklift','tug'] as const;
/** Landside fleet after the warehouse apron package (September 21, 2026): three service trucks, four
 *  terminal semis, ten working forklifts, the machine on the maintenance stand and the tug report
 *  nineteen actors per observation; the cap leaves room without accepting unbounded lists. */
export const MAX_SUPPORTING_ACTORS = 24;
/** Actual supporting actor state at this observation's source time and in this survey run. */
export interface SurveySupportingActorState {
  actorId: string;
  role: typeof SUPPORTING_ACTOR_ROLES[number];
  state: SupportingActorState;
  positionCm: PointCm | null;
  /** Actual route destination while moving or returning; otherwise null. */
  targetCm: PointCm | null;
  speedCmPerSec: number | null;
  /** Required for waiting, blocked or unavailable; otherwise null or a reported explanation. */
  reason: string | null;
  /** Native job wording; generic states never establish an unseen physical handoff. */
  description: string;
  /** Optional for older senders; actual chassis/vessel heading in degrees. */
  headingDeg?: number | null;
  /** Native assignment identity, separate from this record's survey run identity. */
  jobId?: string | null;
  /** Explicit identities currently carried; omitted means unreported, not empty. */
  loadIds?: string[];
  /** Explicit physical destination handoffs, never derived from arrival or completion. */
  completedLoadIds?: string[];
  /** Optional (2026-11-19; terminal semis). Simulated load weights in kg, in the order the loader recorded them as its
   *  forks came clear of each pallet. A load that was not weighed has no entry: omitted means unreported, and an empty
   *  list means nothing weighed yet. These are masses of bodies in the Unreal simulation, never scale readings. */
  palletWeightsKg?: number[];
  /** Optional. Sum of palletWeightsKg in kg. Stated only with a nonempty palletWeightsKg, and must agree with it. */
  totalWeightKg?: number;
  /** Optional. Mean of palletWeightsKg in kg. Stated only with a nonempty palletWeightsKg, and must agree with it. */
  averagePalletWeightKg?: number;
}

export interface SurveyRunObservation {
  eventId: string;
  schemaVersion: 1;
  source: 'unreal_simulation';
  vesselId: string;
  /** Starts at 1; each new observation is exactly the previous sequence + 1. */
  sequence: number;
  observedAt: string;
  /** Actual six-station draft scan window; preserve each original station sampledAt.
   * A final-complete window must start at or after recorded trim correction completion. */
  scanStartedAt: string | null;
  scanCompletedAt: string | null;
  phase: SurveyPhase;
  phaseStatus: SurveyPhaseStatus;
  blockers: string[];
  /** Optional for older senders. Exact native cargo operation prefix; never inferred by the service. */
  cargoSessionPrefix?: string | null;
  /** Optional for older senders. The drone's recorded job at this observation; never inferred by the service. */
  sensor?: SurveySensorState | null;
  /** Optional for older senders. Missing/null means unrecorded, never completed or clear. */
  supportingActors?: SurveySupportingActorState[] | null;
  modelDefinition: SurveyModelDefinition | null;
  /** World position in cm; Unreal rotation order is [pitch, yaw, roll] in degrees. */
  hullPose: {positionCm: PointCm; rotationDeg: [number,number,number]} | null;
  /** Null until final_survey complete. */
  surveyResult: SurveyResult | null;
  /** Explain geometry/water calculated current drafts and retained LiDAR station sample times. */
  measurementBasis: string | null;
  /** Exactly these six stations, each once, in DRAFT_STATIONS order. */
  draftStations: DraftStationReading[];
  measurements: {
    meanDraftM: number | null;
    listDeg: number | null;
    trimM: number | null;
    sourceCargoTonnes: number | null;
    inTransitCargoTonnes: number | null;
    receiverCargoTonnes: number | null;
    cargoChangeTonnes: number | null;
    holdFillPercent: number | null;
  };
  model: {
    waterDensityKgM3: number | null;
    lightshipTonnes: number | null;
    otherWeightTonnes: number | null;
    hydrostaticsMethod: string | null;
    valid: boolean;
    reason: string | null;
  };
  ballast: {fore: BallastTankReading; aft: BallastTankReading};
}
export interface StoredSurveyRunObservation extends SurveyRunObservation {runId: string; receivedAt: string}

/** POST /v1/survey-runs/:runId/observations -> {observation,duplicate}.
 * GET /v1/survey-runs/:runId -> {runId,vesselId,latest,phases,observationCount,sourceAgeMs,freshness}.
 * GET /v1/survey-runs/latest -> same shape (404 before any run).
 * Event-ID retry returns the exact original observation/receipt; conflicts return 409.
 * Run/sequence retry is idempotent only with identical event ID and body.
 * A phase first appears as waiting/running/fault, then complete; advancing requires
 * the preceding phase complete. A phase cannot be skipped or reopened after complete.
 * All object fields are required, including explicit nulls for unavailable readings.
 * valid:true requires all corresponding values and reason:null; valid:false requires
 * a nonempty reason. Final completion needs valid six-station/model/tank data and
 * all eight measurement values and non-null modelDefinition, hullPose, surveyResult,
 * measurementBasis; source age does not replace the actual scan window. Reconciliation
 * arithmetic tolerates 0.000001 t + 1e-9 of the compared magnitude; numbers are never replaced.
 */
