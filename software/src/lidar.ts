import type { DatabaseSync } from 'node:sqlite';
import { CARGO_PHASES, distance, fail } from './domain.js';

export const MAX_LIDAR_POINTS = 65536;
export const LIDAR_BOUNDS_TOLERANCE_CM = 0.01;

/** Validate supplied returns; never generate, clamp, round, or replace a point. */
export function lidarPoints(value: unknown, pointCount: number, sourceBounds: Record<string, number>) {
  if (!Array.isArray(value) || value.length > MAX_LIDAR_POINTS) fail('pointsCm must be an array of at most 65536 measured returns.');
  if (value.length !== pointCount) fail('pointsCm length must equal pointCount.');
  for (const point of value) {
    if (!Array.isArray(point) || point.length !== 3) fail('Each pointsCm return must contain exactly three finite coordinates.');
    for (let axis = 0; axis < 3; axis++) {
      const coordinate = distance(point[axis],`pointsCm coordinate ${axis}`);
      const name = ['X','Y','Z'][axis];
      if (coordinate < sourceBounds['min'+name] - LIDAR_BOUNDS_TOLERANCE_CM || coordinate > sourceBounds['max'+name] + LIDAR_BOUNDS_TOLERANCE_CM) {
        fail('pointsCm return lies outside sourceBounds.');
      }
    }
  }
}

function storedEvent(row: any) {
  return row ? {...JSON.parse(String(row.body)),receivedAt:String(row.received_at)} : null;
}

/** A bounded read of the latest source scan and only its own persisted acknowledgements. */
export function lidarStatus(db: DatabaseSync, jobId: string | undefined, now: number, legacyPrefix?: string) {
  const filter = jobId === undefined ? '' : legacyPrefix
    ? " AND (job_id=? OR (json_extract(body,'$.source')='sensor' AND substr(id,1,length(?))=?))"
    : ' AND job_id=?';
  const args = jobId === undefined ? [] : legacyPrefix ? [jobId,legacyPrefix,legacyPrefix] : [jobId];
  const scan = storedEvent(db.prepare(`SELECT body,received_at FROM events
    WHERE json_extract(body,'$.kind')='lidar_scan'${filter}
    ORDER BY julianday(json_extract(body,'$.sourceTimestamp')) DESC,rowid DESC LIMIT 1`).get(...args));
  const operationEvents = scan ? db.prepare(`SELECT body,received_at FROM events WHERE job_id=?
    AND json_extract(body,'$.kind') IN ('lidar_scan','cargo_phase')
    AND json_extract(body,'$.payload.operationId')=? ORDER BY rowid`).all(scan.jobId,scan.payload.operationId).map(storedEvent) : [];
  const phases = CARGO_PHASES.map(phaseId => {
    const event = operationEvents.find(event => event.payload.phaseId === phaseId);
    return {phaseId,status:event ? 'recorded' : 'pending',eventId:event?.eventId ?? null,
      sourceTimestamp:event?.sourceTimestamp ?? null,receivedAt:event?.receivedAt ?? null};
  });
  const scanAgeMs = scan ? now - Date.parse(scan.sourceTimestamp) : null;
  const scanFreshness = scanAgeMs === null ? 'unavailable' : scanAgeMs < 0 ? 'future' : scanAgeMs <= 30000 ? 'fresh' : 'stale';
  const lastEvent = operationEvents.at(-1) ?? null;
  return {scan,phases,scanAgeMs,scanFreshness,freshnessWindowMs:30000,
    pointsAvailable:Array.isArray(scan?.payload.pointsCm),
    operationState:!scan ? 'unavailable' : phases.every(p => p.status === 'recorded') ? 'complete' : 'in_progress',
    lastEventSourceTimestamp:lastEvent?.sourceTimestamp ?? null,lastEventReceivedAt:lastEvent?.receivedAt ?? null,
    checkedAt:new Date(now).toISOString()};
}
