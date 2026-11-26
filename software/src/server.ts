import { createServer, type IncomingMessage, type ServerResponse } from 'node:http';
import { fileURLToPath } from 'node:url';
import { resolve, dirname } from 'node:path';
import { Store } from './store.js';
import { AppError, revision } from './domain.js';
import { harborPage } from './harbor-page.js';
import { lidarPage } from './lidar-page.js';

const root = resolve(dirname(fileURLToPath(import.meta.url)), '..');
const port = Number(process.env.FREQ_PORT ?? 9630);
if (!Number.isInteger(port) || port < 0 || port > 65535) throw new Error('Invalid FREQ_PORT.');
const store = new Store(process.env.FREQ_DB_PATH ?? resolve(root,'var/frequency.sqlite'));
async function body(req: IncomingMessage, limit=262144) {
  let size=0; const buffers:Buffer[]=[];
  for await (const chunk of req) {
    size += chunk.length;
    if(size > limit) throw new AppError(413,'BODY_TOO_LARGE','Request exceeds this endpoint’s body limit.');
    buffers.push(chunk);
  }
  try { return JSON.parse(Buffer.concat(buffers).toString('utf8') || '{}'); }
  catch { throw new AppError(400,'INVALID_JSON','Malformed JSON.'); }
}
function send(res: ServerResponse, status: number, value: unknown) {
  res.writeHead(status, {'Content-Type':'application/json; charset=utf-8','Cache-Control':'no-store','X-Content-Type-Options':'nosniff'});
  res.end(JSON.stringify(value));
}
function escape(value: unknown) { return String(value).replace(/[&<>"']/g,c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]!)); }
function reportPage(report: any) {
  return `<!doctype html><html lang="en"><meta charset="utf-8"><title>FREQUENCY survey report</title><style>body{font:17px system-ui;max-width:850px;margin:50px auto;padding:0 24px;color:#152b35}h1{font-size:30px}pre{white-space:pre-wrap;background:#f3f5f5;padding:20px}li{margin:10px 0}</style><h1>FREQUENCY Systems</h1><h2>Survey report for review</h2><p>${escape(report.surveyId)} · revision ${report.inputRevision} · ${escape(report.reviewStatus)}</p><p><strong>${escape(report.cargoQuantity)} metric tonnes ${escape(report.inputs.direction === 'loading' ? 'loaded':'discharged')}</strong></p><p>${report.sample ? 'SAMPLE DATA — not a field survey.':'Entered survey data — review required.'}</p><ul>${report.warnings.map((w:string)=>`<li>${escape(w)}</li>`).join('')}</ul><h3>Saved inputs and result</h3><pre>${escape(JSON.stringify(report,null,2))}</pre></html>`;
}
const server = createServer(async(req,res) => {
  try {
    const host = req.headers.host ?? '';
    if (!/^127\.0\.0\.1(?::\d+)?$/.test(host) && !/^localhost(?::\d+)?$/.test(host)) throw new AppError(403,'HOST_REJECTED','Local requests only.');
    const url = new URL(req.url ?? '/',`http://${host}`);
    if (req.method !== 'GET') {
      if (req.headers.origin && req.headers.origin !== `http://${host}`) throw new AppError(403,'ORIGIN_REJECTED','Cross-origin mutation is disabled.');
      if (!req.headers['content-type']?.startsWith('application/json')) throw new AppError(415,'JSON_REQUIRED','Send application/json.');
    }
    const parts = url.pathname.split('/').filter(Boolean).map(decodeURIComponent);
    if (req.method === 'GET' && url.pathname === '/health') {
      // A simulation names the survey run it is recording, so the run reads connected while it has nothing new to record.
      const runId = url.searchParams.get('runId');
      if (runId) store.surveyRuns.touch(runId);
      return send(res,200,{service:'frequency-draft-survey',version:'0.1.0',status:'ok',schemaVersion:3});
    }
    if (req.method === 'GET' && url.pathname === '/lidar') {
      res.writeHead(200,{'Content-Type':'text/html; charset=utf-8','Cache-Control':'no-store','X-Content-Type-Options':'nosniff','Content-Security-Policy':"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'"});return res.end(lidarPage);
    }
    if (req.method === 'GET' && url.pathname === '/harbor') {
      res.writeHead(200,{'Content-Type':'text/html; charset=utf-8','Cache-Control':'no-store','Content-Security-Policy':"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'"});return res.end(harborPage);
    }
    if (req.method === 'GET' && url.pathname === '/') return send(res,200,{service:'frequency-draft-survey',message:'Use Frequency Operations or /v1/surveys. Human-readable reports are at /reports/:surveyId.'});
    if (req.method === 'GET' && parts[0] === 'reports' && parts.length === 2) {
      const report = store.report(parts[1],url.searchParams.has('revision') ? revision(Number(url.searchParams.get('revision'))):undefined);
      res.writeHead(200,{'Content-Type':'text/html; charset=utf-8','Cache-Control':'no-store','Content-Security-Policy':"default-src 'none'; style-src 'unsafe-inline'; frame-ancestors 'none'"}); return res.end(reportPage(report));
    }
    if (parts[0] !== 'v1') throw new AppError(404,'NOT_FOUND','Route not found.');
    if (parts[1] === 'survey-runs') {
      if (parts.length === 2 && req.method === 'GET') return send(res,200,{runs:store.surveyRuns.list()});
      if (parts.length === 3 && req.method === 'GET') return send(res,200,parts[2] === 'latest' ? store.surveyRuns.latest() : store.surveyRuns.read(parts[2]));
      if (parts.length === 4 && parts[3] === 'totals' && req.method === 'GET') {
        const runId = parts[2] === 'latest' ? store.surveyRuns.latest().runId : parts[2];
        return send(res,200,store.surveyRuns.totals(runId));
      }
      if (parts.length === 4 && parts[3] === 'observations' && req.method === 'POST') return send(res,200,store.surveyRuns.add(parts[2],await body(req)));
      if (parts.length === 5 && parts[3] === 'observations' && req.method === 'GET') return send(res,200,{observation:store.surveyRuns.observation(parts[2],parts[4])});
    }
    if (parts[1] === 'lidar' && parts.length === 3 && parts[2] === 'status' && req.method === 'GET') return send(res,200,store.lidarStatus(url.searchParams.get('jobId') ?? undefined));
    if (parts[1] === 'harbor') {
      if(parts.length===3&&parts[2]==='status'&&req.method==='GET')return send(res,200,store.harbor.status());
      if(parts.length===3&&parts[2]==='observations'&&req.method==='POST')return send(res,200,store.harbor.add(await body(req,1048576)));
      if(parts.length===4&&parts[2]==='observations'&&req.method==='GET')return send(res,200,{event:store.harbor.event(parts[3])});
    }
    if (parts[1] === 'status' && parts.length === 2 && req.method === 'GET') return send(res,200,store.status());
    if (parts[1] === 'surveys') {
      if (parts.length === 2 && req.method === 'GET') return send(res,200,{surveys:store.listSurveys()});
      if (parts.length === 2 && req.method === 'POST') return send(res,201,{survey:store.create(await body(req))});
      if (parts.length === 3 && req.method === 'GET') return send(res,200,{survey:store.survey(parts[2])});
      if (parts.length === 4 && parts[3] === 'revisions' && req.method === 'POST') return send(res,201,{survey:store.revise(parts[2],await body(req))});
      if (parts.length === 4 && parts[3] === 'calculate' && req.method === 'POST') return send(res,200,{report:store.calculate(parts[2],await body(req))});
      if (parts.length === 4 && parts[3] === 'report' && req.method === 'GET') return send(res,200,{report:store.report(parts[2],url.searchParams.has('revision') ? revision(Number(url.searchParams.get('revision'))):undefined)});
    }
    if (parts[1] === 'events') {
      if (parts.length === 2 && req.method === 'POST') return send(res,200,store.addEvent(await body(req,8388608)));
      if (parts.length === 2 && req.method === 'GET') return send(res,200,{events:store.events(url.searchParams.get('jobId') ?? undefined)});
      if (parts.length === 3 && req.method === 'GET') return send(res,200,{event:store.event(parts[2])});
    }
    if (parts[1] === 'flight-policy' && parts.length === 2) {
      if (req.method === 'GET') return send(res,200,store.policy());
      if (req.method === 'POST') return send(res,200,store.setPolicy(await body(req)));
    }
    if (parts[1] === 'flight-jobs' && parts.length === 2) {
      if (req.method === 'GET') return send(res,200,{jobs:store.jobs()});
      if (req.method === 'POST') return send(res,201,{job:store.addJob(await body(req))});
    }
    throw new AppError(404,'NOT_FOUND','Route not found.');
  } catch(error) {
    const e = error instanceof AppError ? error : new AppError(500,'INTERNAL_ERROR','Request failed; no success was recorded.');
    if (!(error instanceof AppError)) console.error(error);
    if (!res.headersSent) send(res,e.status,{error:{code:e.code,message:e.message}}); else res.end();
  }
});
server.requestTimeout=15000; server.headersTimeout=10000;
server.listen(port,'127.0.0.1',() => console.log(JSON.stringify({event:'listening',address:server.address(),database:process.env.FREQ_DB_PATH ?? resolve(root,'var/frequency.sqlite')})));
function shutdown() { server.close(() => {store.close();process.exit(0);}); server.closeIdleConnections(); }
process.on('SIGTERM',shutdown); process.on('SIGINT',shutdown);
