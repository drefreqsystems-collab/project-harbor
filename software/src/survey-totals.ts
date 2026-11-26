// Independent presentation totals computed from stored same-run records.
// Pure functions: no database, UI or Unreal imports, so tests exercise them
// directly and an application restart cannot change any result.

/** Stated manual reference for one sitting. Never a measurement or target. */
export const MANUAL_SITTING_REFERENCE_HOURS = 4;
/** The demonstration sitting's transfer count for the timing total. */
export const REQUIRED_TRANSFER_COUNT = 12;
export const TRANSFER_STEP_PHASES = [
  'source_scan_ready','crane_target_accepted','loaded_lift_started',
  'receiver_release','cargo_settled','empty_return_ready'] as const;

export interface StoredTransferEvent {
  kind: unknown;
  sourceTimestamp: unknown;
  payload: { operationId?: unknown; phaseId?: unknown };
}

export interface TransferStepTiming {
  phaseId: string;
  at: string;
  /** Milliseconds from the transfer's previous stored step; null for the first step. */
  elapsedFromPreviousMs: number | null;
}

export interface TransferTiming {
  operationId: string;
  index: number;
  startAt: string;
  endAt: string;
  elapsedMs: number;
  gapFromPreviousMs: number | null;
  complete: boolean;
  recordedStepCount: number;
  missingStepPhases: string[];
  steps: TransferStepTiming[];
}

export interface CargoTransferTiming {
  basis: 'stored transfer-step source timestamps';
  timeLabel: 'simulated run time';
  manualReference: { hours: number; label: 'stated manual reference · never a measurement' };
  requiredTransferCount: number;
  completedCount: number;
  inProgressCount: number;
  reachedRequired: boolean;
  /** Milliseconds from the first required-transfer start to the required-transfer end; null until the count is reached. */
  requiredTotalMs: number | null;
  completedTotalMs: number | null;
  transfers: TransferTiming[];
}

function parseMs(value: unknown): number | null {
  if (typeof value !== 'string') return null;
  const ms = Date.parse(value);
  return Number.isFinite(ms) ? ms : null;
}

/** Timing for every transfer operation found in stored events, ordered by first step time. */
export function cargoTransferTiming(events: readonly StoredTransferEvent[]): CargoTransferTiming {
  const grouped = new Map<string, { times: Map<string, number> }>();
  let ignored = 0;
  for (const event of events ?? []) {
    if (!event || (event.kind !== 'lidar_scan' && event.kind !== 'cargo_phase')) continue;
    const operationId = event.payload?.operationId;
    const phaseId = event.payload?.phaseId;
    const ms = parseMs(event.sourceTimestamp);
    if (typeof operationId !== 'string' || typeof phaseId !== 'string' || ms === null) { ignored += 1; continue; }
    let transfer = grouped.get(operationId);
    if (!transfer) { transfer = { times: new Map() }; grouped.set(operationId, transfer); }
    const existing = transfer.times.get(phaseId);
    if (existing === undefined || ms < existing) transfer.times.set(phaseId, ms);
  }
  const transfers: TransferTiming[] = [];
  for (const [operationId, transfer] of grouped) {
    const steps: TransferStepTiming[] = TRANSFER_STEP_PHASES
      .filter(phaseId => transfer.times.has(phaseId))
      .map(phaseId => ({ phaseId, at: new Date(transfer.times.get(phaseId)!).toISOString(), elapsedFromPreviousMs: null }));
    if (!steps.length) { ignored += 1; continue; }
    for (let index = 1; index < steps.length; index++) {
      steps[index].elapsedFromPreviousMs = transfer.times.get(steps[index].phaseId)! - transfer.times.get(steps[index - 1].phaseId)!;
    }
    const missingStepPhases = TRANSFER_STEP_PHASES.filter(phaseId => !transfer.times.has(phaseId));
    const startAt = steps[0].at, endAt = steps[steps.length - 1].at;
    transfers.push({ operationId, index: 0, startAt, endAt,
      elapsedMs: parseMs(endAt)! - parseMs(startAt)!,
      gapFromPreviousMs: null, complete: missingStepPhases.length === 0,
      recordedStepCount: steps.length, missingStepPhases, steps });
  }
  transfers.sort((a, b) => Date.parse(a.startAt) - Date.parse(b.startAt) || a.operationId.localeCompare(b.operationId));
  for (let index = 0; index < transfers.length; index++) {
    transfers[index].index = index + 1;
    transfers[index].gapFromPreviousMs = index === 0 ? null
      : Date.parse(transfers[index].startAt) - Date.parse(transfers[index - 1].endAt);
  }
  const complete = transfers.filter(transfer => transfer.complete);
  const reachedRequired = complete.length >= REQUIRED_TRANSFER_COUNT;
  const twelve = reachedRequired ? complete.slice(0, REQUIRED_TRANSFER_COUNT) : [];
  return {
    basis: 'stored transfer-step source timestamps',
    timeLabel: 'simulated run time',
    manualReference: { hours: MANUAL_SITTING_REFERENCE_HOURS, label: 'stated manual reference · never a measurement' },
    requiredTransferCount: REQUIRED_TRANSFER_COUNT,
    completedCount: complete.length,
    inProgressCount: transfers.length - complete.length,
    reachedRequired,
    requiredTotalMs: twelve.length ? Date.parse(twelve[twelve.length - 1].endAt) - Date.parse(twelve[0].startAt) : null,
    completedTotalMs: complete.length ? Date.parse(complete[complete.length - 1].endAt) - Date.parse(complete[0].startAt) : null,
    transfers, ...(ignored ? { ignoredEvents: ignored } : {}) } as CargoTransferTiming;
}

export interface PhaseTimingInput { phase: string; startedAt: string | null; completedAt: string | null }
export interface SurveyReadingsInput {
  observedAt: string | null;
  measurements: Record<string, number | null>;
  ballast: Record<string, { contentM3: number | null }>;
  surveyResult?: unknown;
}

export interface SixPhaseFinalTotal {
  available: boolean;
  reason?: string;
  timeLabel: 'simulated run time';
  readings?: {
    meanDraftM: { initial: number | null; final: number | null; unit: 'm' };
    listDeg: { initial: number | null; final: number | null; unit: '°' };
    trimM: { initial: number | null; final: number | null; unit: 'm' };
    holdFillPercent: { initial: number | null; final: number | null; unit: '%' };
    ballastContentM3: { fore: { initial: number | null; final: number | null }; aft: { initial: number | null; final: number | null }; unit: 'm³' };
    cargoChangeTonnes: { initial: number | null; final: number | null; unit: 't' };
    receiverCargoTonnes: { initial: number | null; final: number | null; unit: 't' };
  };
  cargoFromDraftsTonnes?: number | null;
  physicalCargoChange?: Record<string, number | null> | null;
  phaseElapsedMs?: { phase: string; startedAt: string | null; completedAt: string | null; elapsedMs: number | null }[];
  overallElapsedMs?: number | null;
  startedAt?: string | null;
  completedAt?: string | null;
  baselineObservedAt?: string | null;
}

/** Final-total readings for one run; unavailable until Final Survey completes on stored records. */
export function sixPhaseFinalTotal(input: {
  initial: SurveyReadingsInput | null;
  final: SurveyReadingsInput | null;
  phases: readonly PhaseTimingInput[];
}): SixPhaseFinalTotal {
  const { initial, final: finalReading, phases } = input ?? {};
  if (!finalReading || !initial) {
    return { available: false, reason: 'Final Survey has not completed on stored records.', timeLabel: 'simulated run time' };
  }
  const pick = (readings: SurveyReadingsInput, key: string): number | null =>
    Object.hasOwn(readings.measurements, key) && typeof readings.measurements[key] === 'number' ? readings.measurements[key] as number : null;
  const tank = (readings: SurveyReadingsInput, name: 'fore' | 'aft'): number | null => {
    const tankRecord = readings.ballast?.[name];
    return tankRecord && typeof tankRecord.contentM3 === 'number' ? tankRecord.contentM3 : null;
  };
  const phaseElapsedMs = (phases ?? []).map(phase => {
    const startMs = parseMs(phase.startedAt), endMs = parseMs(phase.completedAt);
    return { phase: phase.phase, startedAt: phase.startedAt, completedAt: phase.completedAt,
      elapsedMs: startMs !== null && endMs !== null && endMs >= startMs ? endMs - startMs : null };
  });
  const resultRecord = finalReading.surveyResult && typeof finalReading.surveyResult === 'object'
    ? finalReading.surveyResult as Record<string, unknown> : null;
  const numericField = (record: Record<string, unknown> | null, key: string): number | null =>
    record && typeof record[key] === 'number' && Number.isFinite(record[key] as number) ? record[key] as number : null;
  const physicalCargoChange = resultRecord ? Object.fromEntries(
    ['baselineDisplacedTonnes','finalDisplacedTonnes','ballastChangeTonnes','otherWeightChangeTonnes',
     'calculatedCargoChangeTonnes','physicalCargoChangeTonnes','differenceTonnes']
    .map(key => [key, numericField(resultRecord, key)])) : null;
  // Baseline readings come from the completed Pre-Survey scan, but the overall time spans all six
  // phases: from the run's first stored phase observation (Pre-Survey start) to the survey's completion.
  let firstStart: { at: string; ms: number } | null = null;
  for (const phase of phaseElapsedMs) {
    const ms = parseMs(phase.startedAt);
    if (ms !== null && (firstStart === null || ms < firstStart.ms)) firstStart = { at: phase.startedAt as string, ms };
  }
  const overallStart = firstStart?.ms ?? null, overallEnd = parseMs(finalReading.observedAt);
  return {
    available: true, timeLabel: 'simulated run time',
    readings: {
      meanDraftM: { initial: pick(initial, 'meanDraftM'), final: pick(finalReading, 'meanDraftM'), unit: 'm' },
      listDeg: { initial: pick(initial, 'listDeg'), final: pick(finalReading, 'listDeg'), unit: '°' },
      trimM: { initial: pick(initial, 'trimM'), final: pick(finalReading, 'trimM'), unit: 'm' },
      holdFillPercent: { initial: pick(initial, 'holdFillPercent'), final: pick(finalReading, 'holdFillPercent'), unit: '%' },
      ballastContentM3: { fore: { initial: tank(initial, 'fore'), final: tank(finalReading, 'fore') },
        aft: { initial: tank(initial, 'aft'), final: tank(finalReading, 'aft') }, unit: 'm³' },
      cargoChangeTonnes: { initial: pick(initial, 'cargoChangeTonnes'), final: pick(finalReading, 'cargoChangeTonnes'), unit: 't' },
      receiverCargoTonnes: { initial: pick(initial, 'receiverCargoTonnes'), final: pick(finalReading, 'receiverCargoTonnes'), unit: 't' } },
    // Cargo from drafts is the Final Survey's displacement calculation; the physical mass stays beside it.
    cargoFromDraftsTonnes: numericField(resultRecord, 'calculatedCargoChangeTonnes'),
    physicalCargoChange,
    phaseElapsedMs,
    overallElapsedMs: overallStart !== null && overallEnd !== null && overallEnd >= overallStart ? overallEnd - overallStart : null,
    startedAt: firstStart?.at ?? null, completedAt: finalReading.observedAt, baselineObservedAt: initial.observedAt };
}
