import { createHash } from 'node:crypto';

export class AppError extends Error {
  constructor(public status: number, public code: string, message: string) { super(message); }
}
export function fail(message: string): never { throw new AppError(400, 'INVALID_INPUT', message); }
export function object(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) fail('Expected an object.');
  return value as Record<string, unknown>;
}
export function keys(value: Record<string, unknown>, allowed: string[]) {
  for (const key of Object.keys(value)) if (!allowed.includes(key)) fail(`Unknown field: ${key}`);
}
export function text(value: unknown, name: string, max = 160): string {
  if (typeof value !== 'string' || !value.trim() || value.length > max) fail(`${name} must be a nonempty string of at most ${max} characters.`);
  return value;
}
export function id(value: unknown, name = 'id') {
  const result = text(value, name, 120);
  if (!/^[A-Za-z0-9][A-Za-z0-9_-]*$/.test(result)) fail(`${name} contains unsupported characters.`);
  return result;
}
export function timestamp(value: unknown) {
  const result = text(value, 'sourceTimestamp', 40);
  if (!/^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(\.\d{1,3})?Z$/.test(result) || !Number.isFinite(Date.parse(result))) fail('sourceTimestamp must be an ISO UTC timestamp.');
  if (new Date(result).toISOString().slice(0,19) !== result.slice(0,19)) fail('sourceTimestamp is not a real calendar date/time.');
  return result;
}
export function mass(value: unknown, name: string) {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < 0 || value > 1e9) fail(`${name} must be a finite nonnegative mass no greater than 1e9 tonnes.`);
  return value;
}
export function revision(value: unknown): number {
  if (typeof value !== 'number' || !Number.isSafeInteger(value) || value < 1) fail('Revision must be a positive integer.');
  return value;
}
export function source(value: unknown): string {
  if (typeof value !== 'string' || !['manual', 'imported', 'simulated', 'sensor'].includes(value)) fail('Unknown measurement source.');
  return value;
}
/** The six cargo survey phases, in the only order they may be registered. */
export const CARGO_PHASES = ['source_scan_ready','crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'] as const;
export function phase(value: unknown): string {
  if (typeof value !== 'string' || !(CARGO_PHASES as readonly string[]).includes(value)) fail('Unknown cargo survey phase.');
  return value;
}
export function distance(value: unknown, name: string) {
  if (typeof value !== 'number' || !Number.isFinite(value) || Math.abs(value) > 1e7) fail(`${name} must be a finite distance in centimetres.`);
  return value;
}
export function count(value: unknown, name: string) {
  if (typeof value !== 'number' || !Number.isSafeInteger(value) || value < 0) fail(`${name} must be a nonnegative whole number.`);
  return value;
}
/** World-space box the sensor actually measured. This is geometry, never a tonnage. */
export function bounds(value: unknown) {
  const input = object(value); keys(input, ['minX','minY','minZ','maxX','maxY','maxZ']);
  const out: Record<string, number> = {};
  for (const key of ['minX','minY','minZ','maxX','maxY','maxZ']) out[key] = distance(input[key], key);
  if (out.maxX < out.minX || out.maxY < out.minY || out.maxZ < out.minZ) fail('sourceBounds maximum cannot be below its minimum.');
  return out;
}
export function observation(value: unknown) {
  const input = object(value); keys(input, ['correctedDisplacement', 'nonCargoWeight']);
  const correctedDisplacement = mass(input.correctedDisplacement, 'correctedDisplacement');
  const nonCargoWeight = mass(input.nonCargoWeight, 'nonCargoWeight');
  if (nonCargoWeight > correctedDisplacement) fail('nonCargoWeight cannot exceed correctedDisplacement.');
  return { correctedDisplacement, nonCargoWeight };
}
export function surveyInput(value: unknown) {
  const input = object(value);
  keys(input, ['vesselId','direction','unit','sample','source','sourceTimestamp','assumptionsConfirmed','vesselDataRevision','initial','final']);
  if (input.direction !== 'loading' && input.direction !== 'discharge') fail('direction must be loading or discharge.');
  if (input.unit !== 'tonne') fail('Only explicit metric tonne units are supported.');
  if (typeof input.sample !== 'boolean') fail('sample must be true or false.');
  if (input.assumptionsConfirmed !== true) fail('Corrected displacements and unchanged unlisted weights must be confirmed.');
  const inputSource = source(input.source);
  if (inputSource === 'simulated' && !input.sample) fail('Simulated records must be marked as sample.');
  return { vesselId: id(input.vesselId, 'vesselId'), direction: input.direction, unit: 'tonne' as const,
    sample: input.sample, source: inputSource, sourceTimestamp: timestamp(input.sourceTimestamp),
    assumptionsConfirmed: true, vesselDataRevision: text(input.vesselDataRevision, 'vesselDataRevision'),
    initial: observation(input.initial), final: observation(input.final) };
}
export type SurveyInput = ReturnType<typeof surveyInput>;
export function calculate(input: SurveyInput) {
  const initialNet = input.initial.correctedDisplacement - input.initial.nonCargoWeight;
  const finalNet = input.final.correctedDisplacement - input.final.nonCargoWeight;
  const cargoQuantity = input.direction === 'discharge' ? initialNet - finalNet : finalNet - initialNet;
  const warnings = ['Corrected-displacement reconciliation only; raw draft readings and hydrostatic corrections are not computed.', 'Assumes unlisted weights remain unchanged. Responsible survey review is required.'];
  if (input.sample) warnings.push('Synthetic/sample data. Not evidence of field accuracy or commercial savings.');
  if (cargoQuantity < 0) warnings.push('Negative quantity conflicts with the selected direction. Review the inputs; the sign has been preserved.');
  return { initialNet, finalNet, cargoQuantity, unit: 'tonne', reviewStatus: cargoQuantity < 0 ? 'needs_review' : 'awaiting_review', warnings };
}
export function stable(value: unknown): string {
  if (value === null || typeof value !== 'object') return JSON.stringify(value);
  if (Array.isArray(value)) return '[' + value.map(stable).join(',') + ']';
  return '{' + Object.keys(value).sort().map(k => JSON.stringify(k) + ':' + stable((value as Record<string,unknown>)[k])).join(',') + '}';
}
export function hash(value: unknown) { return createHash('sha256').update(stable(value)).digest('hex'); }
