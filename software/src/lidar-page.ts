export const lidarPage = `<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>FREQUENCY · Six-phase harbor survey</title>
<style>
:root{color-scheme:dark;font:15px system-ui,sans-serif;background:#07151d;color:#e6f0f3}*{box-sizing:border-box}body{margin:0 auto;padding:26px;max-width:1500px}header{display:flex;justify-content:space-between;align-items:center;gap:20px;padding-bottom:22px;border-bottom:1px solid #26404c}header strong{letter-spacing:.16em;font-size:13px}a{color:#77d3e1}h1{font-size:clamp(27px,3vw,40px);font-weight:550;margin:26px 0 6px;letter-spacing:-.03em}h2{font-size:17px;font-weight:550;margin:0}p{color:#9cb3bf;line-height:1.5}.sub{margin:0 0 24px}.badge{padding:8px 13px;border:1px solid #56707c;border-radius:24px;font-size:13px;color:#bdcdd4}.connected{color:#7be3bd;border-color:#326958}.disconnected{color:#efc582;border-color:#8a6b3b}.cards{display:grid;grid-template-columns:repeat(4,1fr);gap:12px;margin-bottom:18px}.card,section{border:1px solid #263e4b;background:#0c202a;border-radius:10px}.card{padding:16px}.label{display:block;color:#9cb3bf;font-size:12px}.value{display:block;font-size:22px;font-weight:550;margin:8px 0;font-variant-numeric:tabular-nums}.meta{color:#88a2b0;font-size:12px;overflow-wrap:anywhere}.layout{display:grid;grid-template-columns:minmax(0,1.8fr) minmax(330px,1fr);gap:18px}section{overflow:hidden;margin-bottom:18px}.section-head{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:19px;border-bottom:1px solid #263e4b}.buttons{display:flex;gap:6px}button{border:1px solid #41606e;background:transparent;color:#acc3ce;padding:6px 10px;border-radius:5px;cursor:pointer;font:inherit;font-size:12px}button[aria-pressed=true]{background:#153c49;color:#9eeaf2;border-color:#64bcc8}button:focus-visible{outline:2px solid #b4ecf3;outline-offset:2px}.plot{position:relative;height:420px;background:#081a23}canvas{display:block;width:100%;height:100%}.plot-note{min-height:56px;padding:13px 19px;color:#9ab1bc;font-size:13px;border-top:1px solid #263e4b;line-height:1.5}#phases{list-style:none;margin:0;padding:5px 19px 12px}#phases li{display:grid;grid-template-columns:24px 1fr;gap:12px;padding:15px 0;border-bottom:1px solid #203946}#phases li:last-child{border-bottom:0}.phase-mark{border:1px solid #49626e;color:#829eac;border-radius:50%;width:24px;height:24px;text-align:center;line-height:22px;font-size:12px}.recorded .phase-mark{color:#80e0c2;border-color:#40866f}.phase-title{display:block;font-size:14px}.phase-detail{display:block;color:#8ba7b4;font-size:12px;margin-top:5px}.recorded .phase-detail{color:#8cc9b8}.identity{padding:19px}dl{margin:0;display:grid;grid-template-columns:115px 1fr;gap:11px;font-size:13px}dt{color:#8ba6b4}dd{margin:0;overflow-wrap:anywhere}#notice{padding:12px 0;margin:0;font-size:13px;min-height:44px}.footer{font-size:13px;color:#8ca6b3;max-width:970px}.legend{display:flex;align-items:center;gap:8px;font-size:11px;color:#8da8b5}.ramp{width:75px;height:4px;background:linear-gradient(90deg,#2597bf,#8eecd0)}@media(max-width:950px){.layout{grid-template-columns:1fr}.plot{height:390px}}@media(max-width:560px){body{padding:16px}.cards{grid-template-columns:1fr 1fr}.card{padding:12px}.value{font-size:19px}header{align-items:flex-start;flex-direction:column}.section-head{flex-wrap:wrap}dl{grid-template-columns:90px 1fr}.plot{height:310px}}
.survey-sequence{list-style:none;display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:0;margin:0;padding:0 19px}.survey-sequence li{padding:20px 14px 18px;border-right:1px solid #263e4b}.survey-sequence li:first-child{padding-left:0}.survey-sequence li:last-child{border-right:0;padding-right:0}.survey-number{display:inline-flex;align-items:center;justify-content:center;width:28px;height:28px;border:1px solid #56707c;border-radius:50%;font-size:13px;color:#bdcdd4}.survey-sequence h3{font-size:15px;font-weight:550;margin:12px 0 8px}.survey-sequence p{font-size:12px;margin:0;line-height:1.5}.survey-note{margin:0;padding:13px 19px;border-top:1px solid #263e4b;font-size:13px;color:#b6c8d0}@media(max-width:950px){.survey-sequence{grid-template-columns:repeat(3,minmax(0,1fr))}.survey-sequence li:nth-child(3){border-right:0}.survey-sequence li:nth-child(4){padding-left:0}}@media(max-width:560px){.survey-sequence{grid-template-columns:1fr 1fr}.survey-sequence li{padding:16px 10px!important;border-right:0}.survey-sequence h3{font-size:14px}}
.survey-sequence .survey-state{margin-top:12px;font-weight:550;color:#c0d2db}.survey-sequence .survey-state.complete{color:#91d8c1}.survey-sequence .survey-state.fault{color:#efc582}.survey-values{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:1px;background:#263e4b}.survey-values>div{background:#0c202a;padding:16px 19px}.survey-values strong{display:block;margin-top:8px;font-size:21px;font-weight:550;font-variant-numeric:tabular-nums}.survey-table{overflow:auto;padding:0 19px 15px}.survey-table table{width:100%;border-collapse:collapse;font-size:12px}.survey-table th,.survey-table td{padding:12px 10px;text-align:left;border-bottom:1px solid #263e4b;vertical-align:top;min-width:90px}.survey-table th{color:#9ab3c0;font-weight:500}.survey-table .positions{min-width:260px;max-width:340px;color:#9ab3c0;line-height:1.5}@media(max-width:650px){.survey-values{grid-template-columns:1fr 1fr}}
details{border:1px solid #263e4b;border-radius:8px;background:#0c202a;margin:0 0 14px}summary{cursor:pointer;padding:15px 19px;font-size:14px;font-weight:550;color:#c5dce6}summary:focus-visible{outline:2px solid #b4ecf3;outline-offset:-3px}details[open]>summary{border-bottom:1px solid #263e4b}.current-phase{display:flex;align-items:baseline;gap:12px;flex-wrap:wrap}.current-phase strong{font-size:21px;font-weight:550}.current-phase .fault{color:#efc582}.source-status{display:flex;gap:16px;flex-wrap:wrap;margin:0;padding:10px 19px;color:#9cb3bf;font-size:12px}.source-status span{color:#b6c8d0}.result-summary{grid-template-columns:repeat(3,minmax(0,1fr))}.evidence-grid{display:grid;grid-template-columns:1fr 1fr;gap:18px}.compact-note{padding:10px 19px}.survey-sequence li{padding-top:14px;padding-bottom:14px}.survey-sequence h3{margin-top:9px;margin-bottom:6px}.survey-sequence .survey-state{margin-top:8px}.survey-values>div{padding-top:12px;padding-bottom:12px}.survey-values strong{margin-top:5px}.section-head{padding-top:14px;padding-bottom:14px}#surveyResultPanel[hidden]{display:none}@media(max-width:650px){.evidence-grid{grid-template-columns:1fr}.result-summary{grid-template-columns:1fr}.current-phase strong{font-size:19px}}
.actor-list{list-style:none;display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:0 20px;padding:0 19px;margin:0}.actor-list>li{padding:12px 0;border-top:1px solid #263e4b}.actor-list strong{font-size:14px;font-weight:550}.actor-list p{margin:5px 0;font-size:13px}.actor-list .actor-records{font-size:12px;color:#9cb3bf}.actor-list .actor-weights{font-size:13px;color:#cfe0e8;font-variant-numeric:tabular-nums}.actor-list .actor-weight-total{font-size:14px;font-weight:550;color:#e6f0f3}@media(max-width:950px){.actor-list{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:560px){.actor-list{grid-template-columns:1fr}}
</style></head><body>
<header><strong>FREQUENCY SYSTEMS</strong><span class="badge" id="connection" role="status">Connecting to software</span></header>
<h1>Six-phase harbor survey</h1><p class="sub">LiDAR measures the hull and cargo. The crane transfers it. The software records the result.<br><small>Unreal simulation · WaterReset</small></p>
<section aria-labelledby="surveyTitle"><div class="section-head"><h2 id="surveyTitle">Six-phase survey</h2><span class="meta" id="surveyConnection">Waiting for survey observations</span></div>
<ol id="surveySequence" class="survey-sequence" aria-label="Six-phase survey sequence">
<li><span class="survey-number">1</span><h3>Pre-Survey</h3><p>Baseline empty-hull draft at six stations.</p><p class="survey-state" id="surveyPhase0">Not recorded</p></li>
<li><span class="survey-number">2</span><h3>Ballast Adjustment</h3><p>Fore/aft ballast to even keel.</p><p class="survey-state" id="surveyPhase1">Not recorded</p></li>
<li><span class="survey-number">3</span><h3>Crane Position</h3><p>Clamshell aligns with the measured pickup position.</p><p class="survey-state" id="surveyPhase2">Not recorded</p></li>
<li><span class="survey-number">4</span><h3>Cargo Load</h3><p>Loading until empty, stopped, or this sitting's transfer count.</p><p class="survey-state" id="surveyPhase3">Not recorded</p></li>
<li><span class="survey-number">5</span><h3>Trim Correction</h3><p>Fore/aft trim balance.</p><p class="survey-state" id="surveyPhase4">Not recorded</p></li>
<li><span class="survey-number">6</span><h3>Final Survey</h3><p>Final LiDAR draft measurement.</p><p class="survey-state" id="surveyPhase5">Not recorded</p></li>
</ol><p class="survey-note" id="cargoLoadNote">Cargo Load has two results: a demonstration sitting of about 10 to 15 transfers, and the complete process that continues until the source is empty or loading is stopped. Both then run Trim Correction and Final Survey with the crane parked at the start, hoist fully raised.</p>
<p class="survey-note" id="surveyNote" role="status">No survey observations have been received. Cargo transfer steps below do not establish survey phase completion.</p></section>
<section aria-label="Current survey readings"><div class="section-head"><div class="current-phase"><h2>Current phase</h2><strong id="currentPhase" role="status">Waiting for survey data</strong></div><span class="meta">Unreal simulation · runtime readings</span></div>
<div class="survey-values" id="surveyValues"></div><p class="source-status">Survey source age: <span id="surveyAge">—</span><span id="surveyQuality">LiDAR stations and model data unavailable</span></p><p class="survey-note compact-note" id="surveyBlockers">Waiting for native survey data</p><p class="source-status" id="sensorState">Scanner drone: state not recorded yet</p><p class="source-status" id="supportingActorState">Supporting actors: state not recorded yet</p><ul class="actor-list" id="supportingActorList" aria-label="Harbor vehicle jobs"></ul></section>
<section id="surveyResultPanel" hidden aria-label="Final survey result"><div class="section-head"><h2>Final cargo result</h2><span class="meta">Recorded simulation calculation · metric tonnes</span></div><div class="survey-values result-summary"><div><span class="label">Calculated cargo change</span><strong id="finalCalculated">—</strong></div><div><span class="label">Physical cargo change</span><strong id="finalPhysical">—</strong></div><div><span class="label">Difference</span><strong id="finalDifference">—</strong></div></div><p class="survey-note" id="surveyResultNote">Pending valid Final Survey.</p><details><summary>Calculation inputs and formula</summary><div class="survey-values" id="surveyResultValues"></div><p class="survey-note">Cargo change = final displacement − baseline displacement − ballast change − other weight change. Difference = calculated cargo change − physical cargo change.</p></details></section>
<section id="transferTimingPanel" aria-label="Cargo transfer timing"><div class="section-head"><h2>Cargo transfer timing</h2><span class="meta">Stored transfer-step timestamps · simulated run time</span></div>
<div class="survey-values result-summary"><div><span class="label">Transfers complete</span><strong id="transferCount">—</strong></div><div><span class="label">Twelve-transfer total · simulated run time</span><strong id="transferTwelveTotal">—</strong></div><div><span class="label">Completed-sitting total · simulated run time</span><strong id="transferCompletedTotal">—</strong></div></div>
<p class="survey-note" id="transferNote">Waiting for this survey run's stored transfer records.</p>
<details id="transferDetail" open><summary>Per-transfer records</summary><div class="survey-table"><table><thead><tr><th>#</th><th>Operation</th><th>Steps stored</th><th>Start · source time</th><th>Elapsed · simulated run time</th></tr></thead><tbody id="transferRows"></tbody></table></div><p class="survey-note">Elapsed is the first stored step to the last stored step of each transfer. Per-step gaps and any incomplete transfer are visible in the receipts; nothing is extrapolated. The four-hour figure for one manual sitting is a stated reference, never a measurement.</p></details></section>
<section id="finalTotalPanel" hidden aria-label="Six-phase survey final total"><div class="section-head"><h2>Six-phase survey final total</h2><span class="meta">Stored same-run records · simulated run time</span></div>
<div class="survey-values"><div><span class="label">Mean draft · initial → final</span><strong id="ftMeanDraft">—</strong></div><div><span class="label">List · initial → final</span><strong id="ftList">—</strong></div><div><span class="label">Trim · initial → final</span><strong id="ftTrim">—</strong></div><div><span class="label">Hold fill · initial → final</span><strong id="ftHold">—</strong></div><div><span class="label">Ballast fore · before → after</span><strong id="ftBallastFore">—</strong></div><div><span class="label">Ballast aft · before → after</span><strong id="ftBallastAft">—</strong></div><div><span class="label">Cargo change from drafts</span><strong id="ftCargoDrafts">—</strong></div><div><span class="label">Physical cargo change</span><strong id="ftCargoPhysical">—</strong></div></div>
<p class="survey-note" id="ftNote">Pending Final Survey completion on stored records.</p>
<details id="ftDetail" open><summary>Elapsed time per phase and overall · simulated run time</summary><div class="survey-table"><table><thead><tr><th>Phase</th><th>Started · source time</th><th>Completed · source time</th><th>Elapsed · simulated run time</th></tr></thead><tbody id="ftPhaseRows"></tbody></table></div><p class="survey-note" id="ftOverall">—</p></details></section>
<div class="cards">
<div class="card"><span class="label">Measured cargo points</span><strong class="value" id="pointCount">—</strong><span class="meta" id="pointAvailability">Waiting for a scan</span></div>
<div class="card"><span class="label">Last scan source age</span><strong class="value" id="scanAge">—</strong><span class="meta" id="freshness">No recorded scan</span></div>
<div class="card"><span class="label">Transfer steps recorded</span><strong class="value" id="phaseCount">0 / 6</strong><span class="meta" id="operationState">Waiting for an operation</span></div>
<div class="card"><span class="label">Measured surface elevation</span><strong class="value" id="surface">—</strong><span class="meta">World Z · centimetres</span></div>
</div>
<p id="notice" role="status">Waiting for stored LiDAR records. No point cloud is generated by this display.</p>
<div class="layout"><div>
<section><div class="section-head"><h2>Cargo measured by LiDAR</h2><div class="buttons" role="group" aria-label="Point cloud projection"><button id="top" aria-pressed="true">Top · XY</button><button id="side" aria-pressed="false">Side · XZ</button></div></div>
<div class="plot"><canvas id="cloud" role="img" aria-label="No stored LiDAR point coordinates yet"></canvas></div>
<div class="plot-note"><span id="plotNote">Waiting for a measured source scan.</span><div class="legend"><span>Lower Z</span><span class="ramp"></span><span>Higher Z · actual measured returns</span></div></div></section>
</div><div>
<section><div class="section-head"><h2>Cargo transfer steps</h2></div><ol id="phases"></ol></section>
</div></div>
<details id="stationEvidence"><summary>LiDAR station measurements and original sample times</summary><p class="survey-note" id="measurementBasis">Measurement basis unavailable</p><p class="survey-note">New native draft readings use the mean water reference plane. Instantaneous surface and signed wave height are separate readings. Historical records retain their original measurement basis; missing wave values stay unavailable.</p><div class="survey-table"><table><thead><tr><th>Station</th><th>Draft · m</th><th>Mean water / reference Z · cm</th><th>Instantaneous surface Z · cm</th><th>Signed wave height · cm</th><th>Reading status</th><th>Sample time</th><th>Measured positions · cm</th></tr></thead><tbody id="draftStations"></tbody></table></div></details>
<details id="ballastEvidence"><summary>Ballast readings and adjustment records</summary><div class="identity"><dl id="surveyModel"></dl></div><div class="survey-table"><table><thead><tr><th>Tank</th><th>Capacity · m³</th><th>Content · m³</th><th>Flow · m³/s</th><th>Center of mass · cm</th></tr></thead><tbody id="surveyTanks"></tbody></table></div><p class="survey-note" id="ballastAdjustmentNote">Ballast Adjustment: no adjustment history recorded.</p><p class="survey-note" id="trimCorrectionNote">Trim Correction: no adjustment history recorded.</p></details>
<details id="modelEvidence"><summary>Simulation assumptions, tank geometry and hull pose</summary><p class="survey-note">Configured model inputs · not vessel field specifications</p><p class="survey-note" id="modelDescription">Model definition unavailable</p><div class="identity"><dl><dt>Water density source</dt><dd id="densitySource">—</dd><dt>Lightship center · local cm</dt><dd id="lightshipCenter">—</dd><dt>Other weight center · local cm</dt><dd id="otherWeightCenter">—</dd><dt>Hold capacity</dt><dd id="holdCapacity">—</dd><dt>Hold fill method</dt><dd id="holdFillMethod">—</dd><dt>Hull position · world cm</dt><dd id="hullPosition">—</dd><dt>Hull rotation · pitch, yaw, roll °</dt><dd id="hullRotation">—</dd></dl></div><div class="survey-table"><table><thead><tr><th>Tank</th><th>Interior minimum · local cm</th><th>Interior maximum · local cm</th><th>Maximum flow · m³/s</th></tr></thead><tbody id="tankDefinitions"></tbody></table></div></details>
<details id="receiptEvidence"><summary>Run identities and source receipts</summary><div class="evidence-grid"><div class="identity"><dl><dt>Survey run</dt><dd id="surveyRun">—</dd><dt>Survey vessel</dt><dd id="surveyVessel">—</dd><dt>Survey source</dt><dd id="surveySourceTime">—</dd><dt>Draft scan start</dt><dd id="surveyScanStart">—</dd><dt>Draft scan end</dt><dd id="surveyScanEnd">—</dd><dt>Survey stored</dt><dd id="surveyReceived">—</dd></dl></div><div class="identity"><dl><dt>Job</dt><dd id="job">—</dd><dt>Operation</dt><dd id="operation">—</dd><dt>Cargo</dt><dd id="cargo">—</dd><dt>Vessel</dt><dd id="vessel">—</dd><dt>Scan schema</dt><dd id="schema">—</dd><dt>Event source</dt><dd id="source">—</dd><dt>Scan source</dt><dd id="sourceTime">—</dd><dt>Scan stored</dt><dd id="receivedTime">—</dd><dt>Latest transfer</dt><dd id="phaseTime">—</dd><dt>Scan event</dt><dd id="event">—</dd><dt>Software read</dt><dd id="readTime">—</dd></dl></div></div><p class="survey-note"><a id="receiptLink" href="/v1/lidar/status">Open the stored scan and transfer receipts</a></p></details>
<p class="footer">The point cloud changes only when another recorded scan arrives. Transfer records confirm software storage; physical motion is verified in the live harbor. Drafts and cargo calculations describe the configured simulation, not field-certified tonnage.</p>
<script>
'use strict';
const $=id=>document.getElementById(id);
const names=['Scan the cargo','Confirm the pickup','Lift the cargo','Release into the barge','Confirm cargo settled','Ready for next transfer'];
const phaseIds=['source_scan_ready','crane_target_accepted','loaded_lift_started','receiver_release','cargo_settled','empty_return_ready'];
const requestedJob=new URLSearchParams(location.search).get('jobId');
const requestedRun=new URLSearchParams(location.search).get('runId');
const initialJob=requestedJob??requestedRun;
const endpoint='/v1/lidar/status'+(initialJob!==null?'?jobId='+encodeURIComponent(initialJob):'');
const surveyEndpoint='/v1/survey-runs/'+(requestedRun===null?'latest':encodeURIComponent(requestedRun));
$('receiptLink').href=endpoint;
const rows=phaseIds.map((phaseId,index)=>{
  const li=document.createElement('li'),mark=document.createElement('span'),content=document.createElement('div'),title=document.createElement('span'),detail=document.createElement('span');
  mark.className='phase-mark';mark.textContent=String(index+1);title.className='phase-title';title.textContent=names[index];detail.className='phase-detail';detail.textContent='Pending · no stored acknowledgement';
  content.append(title,detail);li.append(mark,content);$('phases').append(li);return {li,mark,detail};
});
let current=null,projection='top',lastDrawnEvent=null;
const time=value=>value?new Date(value).toLocaleString(): '—';
const count=(n,unit)=>n+' '+unit+(n===1?'':'s');
const age=value=>value===null?'—':value<0?'Future clock':value<1000?'< 1 second':value<60000?count(Math.floor(value/1000),'second'):value<3600000?count(Math.floor(value/60000),'minute'):count(Math.floor(value/3600000),'hour');
function draw(){
  const canvas=$('cloud'),box=canvas.getBoundingClientRect(),ratio=window.devicePixelRatio||1;
  canvas.width=Math.round(box.width*ratio);canvas.height=Math.round(box.height*ratio);
  const ctx=canvas.getContext('2d');if(!ctx)return;ctx.scale(ratio,ratio);
  const width=box.width,height=box.height,scan=current?.scan,points=scan?.payload.pointsCm;
  ctx.fillStyle='#081a23';ctx.fillRect(0,0,width,height);
  if(!Array.isArray(points)||!points.length){const message=scan?'This scan has no stored point coordinates':'Waiting for stored cargo measurements.';canvas.setAttribute('aria-label',message);ctx.fillStyle='#88a5b5';ctx.font='14px system-ui';ctx.textAlign='center';ctx.fillText(message,width/2,height/2);return;}
  const b=scan.payload.sourceBounds,vertical=projection==='top'?'Y':'Z',axis=projection==='top'?1:2;
  const xRange=Math.max(1,b.maxX-b.minX),yRange=Math.max(1,b['max'+vertical]-b['min'+vertical]),pad=48;
  const scale=Math.min((width-pad*2)/xRange,(height-pad*2)/yRange),plotWidth=xRange*scale,plotHeight=yRange*scale,left=(width-plotWidth)/2,bottom=(height+plotHeight)/2;
  const middleX=(b.minX+b.maxX)/2,middleY=(b['min'+vertical]+b['max'+vertical])/2;
  const project=point=>[width/2+(point[0]-middleX)*scale,height/2-(point[axis]-middleY)*scale];
  ctx.strokeStyle='#203d4c';ctx.lineWidth=1;ctx.beginPath();
  for(let n=0;n<=4;n++){const x=left+plotWidth*n/4,y=bottom-plotHeight*n/4;ctx.moveTo(x,bottom);ctx.lineTo(x,bottom-plotHeight);ctx.moveTo(left,y);ctx.lineTo(left+plotWidth,y);}ctx.stroke();
  ctx.font='11px system-ui';ctx.fillStyle='#829fad';ctx.textAlign='center';
  ctx.fillText('X · '+b.minX.toFixed(0)+' to '+b.maxX.toFixed(0)+' cm',width/2,height-14);
  ctx.save();ctx.translate(16,height/2);ctx.rotate(-Math.PI/2);ctx.fillText(vertical+' · '+b['min'+vertical].toFixed(0)+' to '+b['max'+vertical].toFixed(0)+' cm',0,0);ctx.restore();
  const zRange=Math.max(1,b.maxZ-b.minZ),radius=points.length>10000?1:2;
  for(const point of points){const xy=project(point),t=Math.max(0,Math.min(1,(point[2]-b.minZ)/zRange));ctx.fillStyle='rgb('+Math.round(37+105*t)+','+Math.round(151+85*t)+','+Math.round(191+17*t)+')';ctx.fillRect(xy[0]-radius,xy[1]-radius,radius*2,radius*2);}
  canvas.setAttribute('aria-label',points.length+' stored sensor returns, '+(projection==='top'?'top XY':'side XZ')+' projection in world centimetres');
}
for(const view of ['top','side'])$(view).addEventListener('click',()=>{projection=view;for(const id of ['top','side'])$(id).setAttribute('aria-pressed',String(id===view));draw();});
window.addEventListener('resize',draw);
function render(data){
  current=data;const scan=data.scan,p=scan?.payload;
  $('connection').textContent='Software API connected';$('connection').className='badge connected';
  $('pointCount').textContent=p?Number(p.pointCount).toLocaleString():'—';
  $('pointAvailability').textContent=!p?'Waiting for a scan':data.pointsAvailable?'Stored point coordinates available':'Legacy scan · coordinates not supplied';
  $('scanAge').textContent=age(data.scanAgeMs);
  $('freshness').textContent={fresh:'Source scan within 30 seconds',stale:'Previous scan · waiting for new data',future:'Source timestamp is ahead of software clock',unavailable:'No recorded scan'}[data.scanFreshness];
  const recorded=data.phases.filter(p=>p.status==='recorded').length;$('phaseCount').textContent=recorded+' / 6';
  $('operationState').textContent={complete:'All six records stored',in_progress:'Awaiting remaining physical phase records',unavailable:'Waiting for an operation'}[data.operationState];
  $('surface').textContent=p?Number(p.surfaceTopZCm).toLocaleString(undefined,{maximumFractionDigits:1})+' cm':'—';
  const fields={job:scan?.jobId,operation:p?.operationId,cargo:p?.cargoId,vessel:scan?.vesselId,schema:p?.scanSchemaVersion,source:scan?scan.source+' · '+(scan.source==='simulated'?'Unreal simulation':'Sensor source'):null,event:scan?.eventId};
  for(const [key,value] of Object.entries(fields))$(key).textContent=value??'—';
  $('sourceTime').textContent=time(scan?.sourceTimestamp);$('receivedTime').textContent=time(scan?.receivedAt);$('phaseTime').textContent=time(data.lastEventReceivedAt);$('readTime').textContent=time(data.checkedAt);
  $('notice').textContent=!scan?'No scan has been recorded'+(requestedJob?' for the selected job':'')+'. Waiting for the Unreal source scanner.':data.scanFreshness==='fresh'?'Showing the latest stored scan. The software is reading new records every second.':data.scanFreshness==='future'?'Source time is ahead of the software clock. This record is not marked fresh.':'Showing a previous recorded scan. Waiting for another source scan; no scanning motion is generated here.';
  $('plotNote').textContent=!scan?'Waiting for a measured source scan.':data.pointsAvailable?'Source cargo returns from '+time(scan.sourceTimestamp)+'. The view remains fixed until new measured data arrives.':'This legacy record contains a point count and bounds only. The software will display points after the scanner supplies its measured coordinates.';
  data.phases.forEach((phase,index)=>{const row=rows[index];row.li.className=phase.status==='recorded'?'recorded':'';row.mark.textContent=String(index+1);row.detail.textContent=phase.status==='recorded'?'Stored '+time(phase.receivedAt):'Pending · no stored acknowledgement';row.detail.title=phase.eventId??'';});
  if(lastDrawnEvent!==scan?.eventId){lastDrawnEvent=scan?.eventId;draw();}
}
function renderCargo(data){
  const selectedRun=lastSurvey?.runId??requestedRun,prefix=lastSurvey?.latest.cargoSessionPrefix,operation=data.scan?.payload.operationId;
  if(selectedRun && !(typeof prefix==='string' && typeof operation==='string' && operation.startsWith(prefix))){
    render({scan:null,phases:phaseIds.map(phaseId=>({phaseId,status:'pending',eventId:null,sourceTimestamp:null,receivedAt:null})),scanAgeMs:null,scanFreshness:'unavailable',pointsAvailable:false,operationState:'unavailable',lastEventSourceTimestamp:null,lastEventReceivedAt:null,checkedAt:data.checkedAt});
    const message='Waiting for cargo measurements from this survey.';
    $('notice').textContent=message;$('plotNote').textContent=message;$('cloud').setAttribute('aria-label',message);$('freshness').textContent='Waiting for this survey run';$('receiptLink').href=surveyEndpoint;$('receiptLink').textContent='Open the selected survey records';return;
  }
  render(data);$('receiptLink').href=data.scan?'/v1/events/'+encodeURIComponent(data.scan.eventId):endpoint;$('receiptLink').textContent=data.scan?'Open the exact stored scan receipt':'Open the stored scan and transfer receipts';
}
async function refresh(){
  await refreshSurvey();
  // A newly selected latest run must clear a previous run even if the cargo API fails.
  if((lastSurvey?.runId??requestedRun) && current)renderCargo(current);
  const cargoJob=requestedJob??lastSurvey?.runId??requestedRun;
  const cargoEndpoint='/v1/lidar/status'+(cargoJob!==null&&cargoJob!==undefined?'?jobId='+encodeURIComponent(cargoJob):'');
  try{const response=await fetch(cargoEndpoint,{cache:'no-store',signal:AbortSignal.timeout(3000)});if(!response.ok)throw new Error('Software read failed');renderCargo(await response.json());}
  catch(error){$('connection').textContent='Software API disconnected';$('connection').className='badge disconnected';$('notice').textContent='Cannot read the survey software. Any values shown are previous records, not a live update.';$('freshness').textContent='Not live · software unavailable';}
  finally{setTimeout(refresh,1000);}
}
const surveyPhaseIds=['pre_survey','ballast_adjustment','crane_position','cargo_load','trim_correction','final_survey'];
const surveyPhaseNames=['Pre-Survey','Ballast Adjustment','Crane Position','Cargo Load','Trim Correction','Final Survey'];
const stationIds=['fore_port','fore_starboard','mid_port','mid_starboard','aft_port','aft_starboard'];
const stationNames=['Fore port','Fore starboard','Midship port','Midship starboard','Aft port','Aft starboard'];
const surveyMeasurements=[['meanDraftM','Mean draft','m'],['listDeg','List','°'],['trimM','Trim','m'],['sourceCargoTonnes','Source cargo','t'],['inTransitCargoTonnes','Cargo in transit','t'],['receiverCargoTonnes','Receiver cargo','t'],['cargoChangeTonnes','Cargo change','t'],['holdFillPercent','Hold fill','%']];
function element(tag,parent,text){const node=document.createElement(tag);if(text!==undefined)node.textContent=text;parent.append(node);return node;}
const measureNodes=new Map(surveyMeasurements.map(([key,label,unit])=>{const card=element('div',$('surveyValues'));element('span',card,label).className='label';return [key,element('strong',card,'—')];}));
const stationNodes=stationIds.map((key,index)=>{const row=element('tr',$('draftStations'));element('td',row,stationNames[index]);const cells=Array.from({length:7},()=>element('td',row,'—'));cells[6].className='positions';return cells;});
const modelFields=[['waterDensityKgM3','Water density','kg/m³'],['lightshipTonnes','Modeled lightship','t'],['otherWeightTonnes','Other weight','t'],['hydrostaticsMethod','Hydrostatics method',''],['valid','Model status','']];
const modelNodes=new Map(modelFields.map(([key,label])=>{element('dt',$('surveyModel'),label);return [key,element('dd',$('surveyModel'),'—')];}));
const tankNodes=['fore','aft'].map(name=>{const row=element('tr',$('surveyTanks'));element('td',row,name==='fore'?'Fore':'Aft');return Array.from({length:4},()=>element('td',row,'—'));});
const tankDefinitionNodes=['fore','aft'].map(name=>{const row=element('tr',$('tankDefinitions'));element('td',row,name==='fore'?'Fore':'Aft');return Array.from({length:3},()=>element('td',row,'—'));});
const resultFields=[['baselineDisplacedTonnes','Baseline displacement'],['finalDisplacedTonnes','Final displacement'],['ballastChangeTonnes','Ballast change'],['otherWeightChangeTonnes','Other weight change'],['calculatedCargoChangeTonnes','Calculated cargo change'],['physicalCargoChangeTonnes','Physical cargo change'],['differenceTonnes','Calculation difference']];
const resultNodes=new Map(resultFields.map(([key,label])=>{const card=element('div',$('surveyResultValues'));element('span',card,label).className='label';return [key,element('strong',card,'—')];}));
const reading=(value,unit='',digits=3)=>{if(typeof value!=='number'||!Number.isFinite(value))return '—';let text=value.toLocaleString(undefined,{maximumFractionDigits:digits});if(/^-0(?:[.,]0*)?$/.test(text))text=text.slice(1);return text+(unit?' '+unit:'');};
const differenceReading=value=>typeof value==='number'&&Number.isFinite(value)&&value!==0&&Math.abs(value)<0.0000005?value.toExponential(3)+' t':reading(value,'t',6);
const position=value=>Array.isArray(value)?'['+value.map(v=>reading(v)).join(', ')+']':'unavailable';
let lastSurvey=null;
function renderSupportingActors(observed,fresh){
  const actors=observed?.supportingActors;
  $('supportingActorList').replaceChildren();
  if(actors==null){$('supportingActorState').textContent='Supporting actors: state not recorded by this sender';return;}
  if(!actors.length){$('supportingActorState').textContent='Supporting actors: none reported in this observation';return;}
  const stateNames={waiting:'Waiting',moving:'Moving',working:'Working',returning:'Returning',complete:'Complete',blocked:'Route blocked',unavailable:'Unavailable'};
  const roles={service_truck:'Service truck',terminal_semi:'Terminal semi',forklift:'Forklift',tug:'Tug'},roleNumbers=new Map();
  $('supportingActorState').textContent=(fresh?'Current recorded actor state: ':'Previous recorded actor state: ')+actors.length+(actors.length===1?' vehicle':' vehicles');
  for(const actor of actors){
    const number=(roleNumbers.get(actor.role)??0)+1;roleNumbers.set(actor.role,number);
    // A native forklift names itself by its own number ("Forklift 0: …"); the heading uses that number.
    const ownNumber=actor.role==='forklift'&&typeof actor.actorId==='string'&&/^forklift_[0-9]+$/.test(actor.actorId)?actor.actorId.slice(9):null;
    const label=(roles[actor.role]??'Supporting actor')+(['service_truck','forklift'].includes(actor.role)?' '+(ownNumber??number):'');
    const row=element('li',$('supportingActorList'));
    element('strong',row,label+' · '+(stateNames[actor.state]??actor.state));
    element('p',row,actor.description);
    if(actor.reason)element('p',row,'Reason: '+actor.reason);
    const records=[];
    if(Object.hasOwn(actor,'jobId'))records.push(actor.jobId===null?'No assignment reported':'Assignment recorded');
    if(Object.hasOwn(actor,'headingDeg'))records.push('Heading: '+reading(actor.headingDeg,'°'));
    if(Object.hasOwn(actor,'loadIds'))records.push('Carrying: '+actor.loadIds.length+(actor.loadIds.length===1?' load':' loads'));
    if(Object.hasOwn(actor,'completedLoadIds'))records.push((actor.role==='service_truck'?'Completed service stops in this round: ':actor.role==='tug'?'Completed supporting jobs: ':'Confirmed load handoffs: ')+actor.completedLoadIds.length);
    if(records.length)element('p',row,records.join(' · ')).className='actor-records';
    // Simulated load weights (2026-11-19): shown only when the sender recorded the list; an empty list says so.
    // The list holds weighed pallets in the order weighed, so a pallet that was never weighed is not given a number.
    if(Array.isArray(actor.palletWeightsKg)){
      const weights=actor.palletWeightsKg,kg=value=>reading(value,'kg',1);
      element('p',row,weights.length?'Simulated pallet weights, in the order weighed: '+weights.map(kg).join(' · '):'Simulated pallet weights: none weighed yet').className='actor-weights';
      if(weights.length){
        const summary=[weights.length+(weights.length===1?' pallet weighed':' pallets weighed')];
        if(typeof actor.averagePalletWeightKg==='number')summary.push('average '+kg(actor.averagePalletWeightKg));
        if(typeof actor.totalWeightKg==='number')summary.push('total '+kg(actor.totalWeightKg));
        element('p',row,summary.join(' · ')).className='actor-weights actor-weight-total';
      }
    }
  }
}
function renderSurvey(data){
  lastSurvey=data;const observed=data.latest,measurements=observed.measurements;
  const phaseIndex=surveyPhaseIds.indexOf(observed.phase);
  $('currentPhase').textContent=(phaseIndex<0?'Unknown phase':String(phaseIndex+1)+'. '+surveyPhaseNames[phaseIndex])+' · '+observed.phaseStatus;
  $('currentPhase').className=observed.phaseStatus==='fault'?'fault':'';
  $('surveyQuality').textContent=observed.draftStations.filter(station=>station.valid).length+'/6 valid recorded LiDAR stations · '+(observed.model.valid?'Runtime model marked valid':'Model: '+(observed.model.reason??'unavailable'));
  // The survey registers only real activity, so a quiet stretch is normal (the grab alone runs past a minute). This line
  // states how long nothing new has arrived; it cannot tell a quiet source from a stopped one and does not claim either.
  $('surveyConnection').textContent=data.freshness==='fresh'?'Survey observations fresh':data.freshness==='future'?'Survey source clock ahead':data.freshness==='idle'?'Simulation connected; nothing new to record for '+age(data.sourceAgeMs):data.connection==='disconnected'?'Simulation not answering for '+age(data.contactAgeMs??data.sourceAgeMs):'No new survey activity for '+age(data.sourceAgeMs);
  $('surveyNote').textContent=(data.freshness==='fresh'?'Showing current native survey observations. ':'Showing previous native survey observations. The survey registers only real activity, so a quiet stretch is normal. ')+ 'Phase labels are recorded runtime states; they do not replace the visible harbor demonstration.';
  const cargoPhase=data.phases.find(p=>p.phase==='cargo_load');
  $('cargoLoadNote').textContent=cargoPhase?.phaseStatus==='complete'?'Cargo Load complete. Trim Correction and Final Survey follow after the crane parks at the start with the hoist fully raised. The complete process uses the same finish after the source is empty or loading is stopped.':cargoPhase?.phaseStatus==='running'?'Cargo Load is running. The complete process continues until the source is empty or loading is stopped. A demonstration sitting wraps after about 10 to 15 transfers. Trim Correction and Final Survey follow after this phase completes.':cargoPhase?.phaseStatus==='fault'?'Cargo Load fault recorded; Trim Correction and Final Survey have not started.':'Cargo Load has two results: a demonstration sitting of about 10 to 15 transfers, and the complete process that continues until the source is empty or loading is stopped. Both then run Trim Correction and Final Survey with the crane parked at the start, hoist fully raised.';
  $('surveyRun').textContent=data.runId;$('surveyVessel').textContent=data.vesselId;$('surveySourceTime').textContent=time(observed.observedAt);$('surveyAge').textContent=age(data.sourceAgeMs);$('surveyReceived').textContent=time(observed.receivedAt);
  $('surveyScanStart').textContent=time(observed.scanStartedAt);$('surveyScanEnd').textContent=time(observed.scanCompletedAt);
  $('surveyBlockers').textContent=observed.blockers.length?observed.blockers.join(' · '):'No blockers reported by the runtime';
  $('sensorState').textContent=observed.sensor?'Scanner drone: '+observed.sensor.description+(observed.sensor.stationIndex?' · station '+observed.sensor.stationIndex+' of '+observed.sensor.stationCount:'')+(observed.sensor.positionCm?' · at '+position(observed.sensor.positionCm)+' cm':''):'Scanner drone: state not recorded by this sender';
  renderSupportingActors(observed,data.freshness==='fresh');
  $('measurementBasis').textContent=observed.measurementBasis??'Measurement basis unavailable';
  surveyPhaseIds.forEach((id,index)=>{const phase=data.phases.find(p=>p.phase===id),node=$('surveyPhase'+index);node.textContent=phase?.phaseStatus?'Recorded: '+phase.phaseStatus:'Not recorded';node.className='survey-state'+(phase?.phaseStatus==='fault'?' fault':phase?.phaseStatus==='complete'?' complete':'');node.title=phase?.blockers?.join(' · ')??'';});
  for(const [key,label,unit] of surveyMeasurements)measureNodes.get(key).textContent=reading(measurements[key],unit);
  stationIds.forEach((key,index)=>{const station=observed.draftStations.find(s=>s.stationId===key),cells=stationNodes[index];cells[0].textContent=reading(station?.draftM);cells[1].textContent=reading(station?.waterZCm);cells[2].textContent=reading(station?.waterSurfaceZCm);cells[3].textContent=reading(station?.waveHeightCm);cells[4].textContent=station?.valid?'Valid reading':station?.reason??'Unavailable';cells[5].textContent=time(station?.sampledAt);cells[6].textContent='Keel '+position(station?.keelWorldCm)+' · Sensor '+position(station?.sensorOriginCm)+' · Hull return '+position(station?.hullReturnCm);});
  for(const [key,label,unit] of modelFields)modelNodes.get(key).textContent=key==='valid'?(observed.model.valid?'Runtime model marked valid':observed.model.reason??'Unavailable'):key==='hydrostaticsMethod'?(observed.model[key]??'Unavailable'):reading(observed.model[key],unit);
  ['fore','aft'].forEach((key,index)=>{const tank=observed.ballast[key],cells=tankNodes[index];cells[0].textContent=reading(tank.capacityM3);cells[1].textContent=reading(tank.contentM3);cells[2].textContent=reading(tank.flowM3PerSec);cells[3].textContent=position(tank.centerOfMassCm);});
  const definition=observed.modelDefinition;
  $('modelDescription').textContent=definition?.description??'Model definition unavailable';$('densitySource').textContent=definition?.densitySource??'Unavailable';
  $('lightshipCenter').textContent=position(definition?.lightshipCenterLocalCm);$('otherWeightCenter').textContent=position(definition?.otherWeightCenterLocalCm);
  $('holdCapacity').textContent=reading(definition?.holdCapacityM3,'m³');$('holdFillMethod').textContent=definition?.holdFillMethod??'Unavailable';
  $('hullPosition').textContent=position(observed.hullPose?.positionCm);$('hullRotation').textContent=position(observed.hullPose?.rotationDeg);
  ['fore','aft'].forEach((key,index)=>{const tank=definition?.[key],cells=tankDefinitionNodes[index];cells[0].textContent=position(tank?.interiorMinLocalCm);cells[1].textContent=position(tank?.interiorMaxLocalCm);cells[2].textContent=reading(tank?.maximumFlowM3PerSec);});
  for(const [key] of resultFields)resultNodes.get(key).textContent=key==='differenceTonnes'?differenceReading(observed.surveyResult?.[key]):reading(observed.surveyResult?.[key],'t');
  $('surveyResultPanel').hidden=!observed.surveyResult;
  $('finalCalculated').textContent=reading(observed.surveyResult?.calculatedCargoChangeTonnes,'t');$('finalPhysical').textContent=reading(observed.surveyResult?.physicalCargoChangeTonnes,'t');$('finalDifference').textContent=differenceReading(observed.surveyResult?.differenceTonnes);
  $('surveyResultNote').textContent=observed.surveyResult?'Recorded Final Survey calculation. Any difference from physical cargo remains visible.':'Pending valid Final Survey; no cargo calculation recorded.';
  for(const [phase,label,id] of [['ballast_adjustment','Ballast Adjustment','ballastAdjustmentNote'],['trim_correction','Trim Correction','trimCorrectionNote']]){
    const summary=data.ballastSummary?.find(item=>item.phase===phase);
    const completed=summary?.phaseStatus==='complete'?summary.completion:null;
    const completionText=completed?'Completed at '+(completed.trimM===null?'unavailable trim':reading(completed.trimM,'m')+' trim')+' and '+(completed.listDeg===null?'unavailable list':reading(completed.listDeg,'°')+' list')+'; ':summary?.phaseStatus==='fault'?'Fault recorded; completion not recorded. ':summary?.phaseStatus==='running'?'Running; completion not recorded. ':summary?.phaseStatus==='complete'?'Completion measurements unavailable. ':'Completion not recorded. ';
    const ballastText=summary?.noAdjustmentRecorded===true?'tank contents stayed at '+reading(summary.tanks.fore.finalContentM3,'m³')+' fore and '+reading(summary.tanks.aft.finalContentM3,'m³')+' aft; every reported flow was zero across '+summary.observationCount+' phase observations.':summary?.noAdjustmentRecorded===false?'Tank content changes or flow were recorded during this phase.':'Insufficient readings to determine whether tank contents or flow changed.';
    $(id).textContent=label+': '+completionText+ballastText;
    $(id).title=completed?'Completion source: '+time(completed.observedAt)+' · '+completed.eventId:'';
  }
}
function fmtMs(value){if(value===null||value===undefined)return '—';if(value<0)return 'Future clock';const totalSeconds=Math.round(value/1000);const hours=Math.floor(totalSeconds/3600),minutes=Math.floor((totalSeconds%3600)/60),seconds=totalSeconds%60;return hours?hours+' h '+String(minutes).padStart(2,'0')+' min '+String(seconds).padStart(2,'0')+' s':minutes?minutes+' min '+String(seconds).padStart(2,'0')+' s':seconds+' s';}
const pairText=(pair,unit)=>!pair?'—':reading(pair.initial,unit)+' → '+reading(pair.final,unit);
function renderTotals(totals){
  if(!totals){$('transferCount').textContent='—';$('transferTwelveTotal').textContent='—';$('transferCompletedTotal').textContent='—';$('transferNote').textContent='Waiting for the stored transfer records of this survey run.';$('transferRows').replaceChildren();$('finalTotalPanel').hidden=true;return;}
  const cargo=totals.cargoTransfer;
  if(!cargo){$('transferCount').textContent='—';$('transferTwelveTotal').textContent='—';$('transferCompletedTotal').textContent='—';$('transferNote').textContent=totals.cargoTransferReason??'No stored transfer records for this run.';$('transferRows').replaceChildren();$('finalTotalPanel').hidden=!totals.sixPhaseFinal.available;}
  else{
    $('transferCount').textContent=cargo.completedCount+' / '+cargo.requiredTransferCount+(cargo.inProgressCount?' · '+cargo.inProgressCount+' in progress':'');
    $('transferTwelveTotal').textContent=cargo.reachedRequired?fmtMs(cargo.requiredTotalMs):'Not yet available · '+cargo.completedCount+' of '+cargo.requiredTransferCount+' complete';
    $('transferCompletedTotal').textContent=fmtMs(cargo.completedTotalMs);
    $('transferNote').textContent='Elapsed times come from the stored transfer-step source timestamps of run '+totals.runId+'. Stated manual reference for one sitting: '+cargo.manualReference.hours+' hours — never a measurement.';
    const rows=[];
    for(const transfer of cargo.transfers){
      const row=element('tr',$('transferRows'));
      element('td',row,String(transfer.index));
      element('td',row,transfer.operationId);
      element('td',row,transfer.recordedStepCount+' / 6'+(transfer.complete?'':' · incomplete'));
      element('td',row,time(transfer.startAt));
      element('td',row,fmtMs(transfer.elapsedMs));
      rows.push(row);
    }
    $('transferRows').replaceChildren(...rows);
  }
  const finalTotal=totals.sixPhaseFinal;
  $('finalTotalPanel').hidden=!finalTotal.available;
  if(!finalTotal.available){$('ftNote').textContent=finalTotal.reason??'Pending Final Survey completion on stored records.';return;}
  const r=finalTotal.readings;
  $('ftMeanDraft').textContent=pairText(r.meanDraftM,r.meanDraftM.unit);
  $('ftList').textContent=pairText(r.listDeg,r.listDeg.unit);
  $('ftTrim').textContent=pairText(r.trimM,r.trimM.unit);
  $('ftHold').textContent=pairText(r.holdFillPercent,r.holdFillPercent.unit);
  $('ftBallastFore').textContent=pairText(r.ballastContentM3.fore,'m³');
  $('ftBallastAft').textContent=pairText(r.ballastContentM3.aft,'m³');
  $('ftCargoDrafts').textContent=reading(finalTotal.cargoFromDraftsTonnes,'t');
  const physical=finalTotal.physicalCargoChange;
  $('ftCargoPhysical').textContent=physical&&physical.physicalCargoChangeTonnes!==null&&physical.physicalCargoChangeTonnes!==undefined?reading(physical.physicalCargoChangeTonnes,'t')+(physical.differenceTonnes!==null&&physical.differenceTonnes!==undefined?' · difference '+differenceReading(physical.differenceTonnes):''):'—';
  $('ftNote').textContent='Cargo change from drafts beside physical cargo mass, from stored same-run records of run '+totals.runId+'. All times are simulated run time.';
  const phaseRows=[];
  for(const phase of finalTotal.phaseElapsedMs){
    const row=element('tr',$('ftPhaseRows'));
    element('td',row,phase.phase);
    element('td',row,time(phase.startedAt));
    element('td',row,time(phase.completedAt));
    element('td',row,fmtMs(phase.elapsedMs));
    phaseRows.push(row);
  }
  $('ftPhaseRows').replaceChildren(...phaseRows);
  const overallFrom=finalTotal.phaseElapsedMs.find(phase=>phase.startedAt===finalTotal.startedAt)?.phase==='pre_survey'?'Pre-Survey start ':'first stored observation ';
  $('ftOverall').textContent='Overall · simulated run time: '+fmtMs(finalTotal.overallElapsedMs)+' ('+overallFrom+time(finalTotal.startedAt)+' to Final Survey completion '+time(finalTotal.completedAt)+').';
}
async function refreshSurvey(){
  const selectedRun=lastSurvey?.runId??requestedRun;
  try{const response=await fetch(surveyEndpoint,{cache:'no-store',signal:AbortSignal.timeout(3000)});
    if(response.status===404){$('surveyConnection').textContent='No survey run recorded';$('surveyNote').textContent=lastSurvey?'The selected survey record is unavailable. Any values shown are previous records.':'No survey observations have been received. Cargo transfer records below do not establish survey phase completion.';renderSupportingActors(lastSurvey?.latest,false);renderTotals(null);return;}
    if(!response.ok)throw new Error('Survey read failed');renderSurvey(await response.json());
  }catch(error){$('surveyConnection').textContent='Survey API disconnected';$('surveyNote').textContent='Cannot read survey observations. Any values shown are previous records, not live measurements.';renderSupportingActors(lastSurvey?.latest,false);renderTotals(null);return;}
  const runForTotals=lastSurvey?.runId??requestedRun;
  if(!runForTotals){renderTotals(null);return;}
  try{const response=await fetch('/v1/survey-runs/'+encodeURIComponent(runForTotals)+'/totals',{cache:'no-store',signal:AbortSignal.timeout(3000)});
    if(!response.ok)throw new Error('Totals read failed');renderTotals(await response.json());
  }catch(error){renderTotals(null);}
}
draw();refresh();
</script></body></html>`;
