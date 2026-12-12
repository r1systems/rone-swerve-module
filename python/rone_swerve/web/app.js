'use strict';
const $ = id => document.getElementById(id);
const token = document.querySelector('meta[name="rone-token"]').content;
let state = {}, config = null, configKey = '', currentPage = 'overview', mode = 'chassis', commandBusy = false;
let selectedModule = '', sessionActive = false, gamepadSeen = false, toastTimer, controlEpoch=0, starting=false, polling=false;
const keys = new Set();
const titles = {overview:['Your robot, in motion.','Set up, explore, and take control of every module.'],setup:['From connection to control.','A guided setup for one module or your complete vehicle.'],telemetry:['See what your modules see.','Timestamped feedback, commanded values, and a clear view of the session.'],integrate:['Ready for your next build.','One configuration for Python, C/C++, and ROS 2.'],settings:['A setup that fits your system.','Choose your CAN interface and tune the operating envelope.']};
const escapeHtml = value => String(value ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const pretty = name => String(name || '').replaceAll('_',' ').replace(/\b\w/g,c=>c.toUpperCase());
const deg = value => (Number(value) || 0) * 180 / Math.PI;
const rad = value => (Number(value) || 0) * Math.PI / 180;
const number = (id, fallback=null) => $(id).value === '' ? fallback : Number($(id).value);
function showError(message) { $('error-banner').hidden=false; $('error-banner').querySelector('span').textContent=message; }
function toast(message) { $('toast').textContent=message; $('toast').hidden=false; clearTimeout(toastTimer); toastTimer=setTimeout(()=>$('toast').hidden=true,3500); }
async function api(route, data={}) {
  const response=await fetch('/api/'+route,{method:'POST',headers:{'Content-Type':'application/json','X-Rone-Token':token},body:JSON.stringify(data)});
  const result=await response.json();
  if(!response.ok) throw new Error((result.error || 'Request failed') + (result.details && Object.keys(result.details).length ? ' · ' + JSON.stringify(result.details) : ''));
  return result;
}
async function perform(route,data={},message='') {
  try { const result=await api(route,data); if(message)toast(message); await poll(); return result; }
  catch(error) { showError(error.message); return null; }
}
async function saveConfig(next,reconnect=false) {
  controlEpoch++; sessionActive=false; neutral();
  const result=await perform('config',{config:next});
  if(result && reconnect) await perform('connect');
  if(result) toast('Configuration saved');
  return result;
}
function neutral() { ['vx','vy','wz','module-speed'].forEach(id=>$(id).value=0); keys.clear(); updateOutputs(); }
async function stop() { controlEpoch++; sessionActive=false;starting=false;neutral();await perform('stop'); }
function changePage(page) {
  if(currentPage==='overview' && page!=='overview' && (sessionActive || starting)) stop();
  currentPage=page;
  document.querySelectorAll('.page').forEach(el=>el.classList.toggle('active',el.id==='page-'+page));
  document.querySelectorAll('.nav').forEach(el=>el.classList.toggle('active',el.dataset.page===page));
  $('page-title').textContent=titles[page][0]; $('page-description').textContent=titles[page][1];
  $('breadcrumb').textContent=document.querySelector('.nav[data-page="'+page+'"]').textContent.trim().replace(/^\S+\s*/,'');
  requestAnimationFrame(draw);
}
function setStep(step) {
  document.querySelectorAll('.step').forEach(el=>el.classList.toggle('active',Number(el.dataset.step)===Number(step)));
  document.querySelectorAll('.setup-step').forEach(el=>el.classList.toggle('active',Number(el.dataset.stepPanel)===Number(step)));
}
function moduleConfig(name=selectedModule) { return config?.modules.find(m=>m.name===name) || config?.modules[0]; }
function refillSelect(id,modules) {
  const el=$(id), old=el.value;
  el.replaceChildren(...modules.map(m=>{const option=document.createElement('option');option.value=m.name;option.textContent=pretty(m.name);return option;}));
  if(modules.some(m=>m.name===old))el.value=old;
}
function fillConfig() {
  $('usb-port').replaceChildren(new Option('Refresh ports first', ''));
  $('usb-rate').value = '';
  if(!config)return;
  ['control-module','trend-module','setup-module','calibration-module'].forEach(id=>refillSelect(id,config.modules));
  if(!config.modules.some(m=>m.name===selectedModule))selectedModule=config.modules[0].name;
  $('setup-module').value=selectedModule;$('calibration-module').value=selectedModule;
  $('setup-name').value=config.name;
  $('wheel-diameter').value=(config.modules[0].wheel_radius_m*2).toFixed(4);
  $('wheelbase').value=Math.max(...config.modules.map(m=>m.x_m))-Math.min(...config.modules.map(m=>m.x_m));
  $('track-width').value=Math.max(...config.modules.map(m=>m.y_m))-Math.min(...config.modules.map(m=>m.y_m));
  $('wheelbase').disabled=$('track-width').disabled=config.modules.length===1;
  $('backend').value=config.can.backend; $('channel').value=config.can.channel??'can0';$('bitrate').value=config.can.bitrate;
  $('can-interface').value=config.can.interface||'';
  $('limit-speed').value=config.limits.max_speed_mps;$('limit-accel').value=config.limits.max_acceleration_mps2;
  $('limit-yaw').value=config.limits.max_yaw_rate_rad_s;$('limit-steer').value=config.limits.max_steering_rate_rad_s;
  $('config-editor').value=JSON.stringify(config,null,2);
  for(const id of ['vx','vy']){$(id).min=-config.limits.max_speed_mps;$(id).max=config.limits.max_speed_mps;}
  $('wz').min=-config.limits.max_yaw_rate_rad_s;$('wz').max=config.limits.max_yaw_rate_rad_s;
  $('module-speed').min=-config.limits.max_speed_mps;$('module-speed').max=config.limits.max_speed_mps;
  document.querySelectorAll('[data-preset]').forEach(el=>el.classList.toggle('selected',(el.dataset.preset==='module')===(config.modules.length===1)));
  fillModule();updateModuleRange();
}
function fillModule() {
  const m=moduleConfig();if(!m)return;
  $('steering-id').value=m.steering.node_id;$('drive-id').value=m.drive.node_id;updateDriveAddresses();
  $('drive-axis').value=m.drive.axis;
  $('gear-ratio').value=m.drive_gear_ratio;
  $('steering-current').value=m.steering.current_limit_a??'';
  $('steering-speed').value=m.steering.speed_limit_rad_s??'';
  $('steering-direction').value=m.steering.direction;$('drive-direction').value=m.drive.direction;
  $('steering-range').value=m.steering.experimental_extended_range?'225':'180';updateRangeExplanation();
}
function updateModuleRange() {
  const m=moduleConfig($('control-module').value);if(!m)return;
  $('module-angle').min=deg(m.steering.min_angle_rad);$('module-angle').max=deg(m.steering.max_angle_rad);
  $('module-angle').value=Math.max(Number($('module-angle').min),Math.min(Number($('module-angle').max),Number($('module-angle').value)));
  updateOutputs();
}
function updateRangeExplanation(){ $('range-explanation').textContent=$('steering-range').value==='225'?'Experimental: after each restart, establish the known physical steering reference. Single-turn startup cannot distinguish +225° from −135°.':'Align the wheel with its mechanical forward reference before setting zero. Exactly ±180° is an ambiguous startup boundary.'; }
function updateOutputs() {
  for(const id of ['vx','vy'])$(id+'-output').textContent=Number($(id).value).toFixed(2)+' m/s';
  $('wz-output').textContent=Number($('wz').value).toFixed(2)+' rad/s';
  $('module-angle-output').textContent=Number($('module-angle').value).toFixed(0)+'°';
  $('module-speed-output').textContent=Number($('module-speed').value).toFixed(2)+' m/s';
}
async function poll(){
  if(polling)return;polling=true;
  try {
    const response=await fetch('/api/state');if(!response.ok)throw new Error('Workbench unavailable');state=await response.json();
    const key=JSON.stringify(state.config);config=state.config;
    if(key!==configKey){configKey=key;fillConfig();}
    render();
  } catch(error) { sessionActive=false;$('connection-status').textContent='Workbench unavailable'; }
  finally {polling=false;}
}
function render(){
  if(!config)return;
  if (state.connected && usbTicket) resetUsbReview();
  renderUsb();
  const modules=state.modules||[], connected=!!state.connected, running=!!state.running;
  if(!running && state.fault)sessionActive=false;
  $('backend-badge').textContent=(config.can.backend==='simulator'?'SIMULATION':config.can.backend).toUpperCase();
  $('connection-status').innerHTML='<i class="dot '+(connected?'connected':'')+'"></i>'+(connected?'Connected':'Disconnected');
  $('connect').textContent=connected?'Disconnect':'Connect';
  $('stat-modules').textContent=String(config.modules.length).padStart(2,'0');
  $('stat-ready').textContent=connected?modules.filter(m=>m.ready).length+' ready · '+modules.length+' discovered':'Connect to inspect readiness';
  $('stat-state').textContent=running?'Active':connected?'Standby':'Offline';
  $('stat-state-detail').textContent=state.fault|| (running?'Receiving manual commands':connected?'Ready for setup or control':'Waiting for a connection');
  const speed=modules.reduce((sum,m)=>sum+Math.abs((m.drive_velocity_rad_s||0)*(moduleConfig(m.name)?.wheel_radius_m||0)),0)/Math.max(modules.length,1);
  $('stat-speed').innerHTML=speed.toFixed(2)+' <em>m/s</em>';
  const extended=config.modules.some(m=>m.steering.experimental_extended_range);
  $('extended-banner').hidden=!extended;$('stat-range').innerHTML=(extended?'±225':'±180')+'<em>°</em>';
  $('control-dot').classList.toggle('connected',running);
  $('start').textContent=running?'● Control is active':'▶ Start manual control';$('start').disabled=running || starting;
  $('vehicle-name').textContent=config.name;
  $('module-cards').innerHTML=config.modules.map(m=>{const feedback=modules.find(s=>s.name===m.name)||{};return '<div class="module-tile"><div class="tile-title">'+escapeHtml(pretty(m.name))+'<i class="dot '+(feedback.ready?'connected':'')+'"></i></div><strong>'+(feedback.steering_angle_rad==null?'—':deg(feedback.steering_angle_rad).toFixed(1)+'°')+'</strong><small>'+(feedback.drive_velocity_rad_s==null?'Awaiting feedback':(feedback.drive_velocity_rad_s*m.wheel_radius_m).toFixed(2)+' m/s')+'</small></div>';}).join('');
  $('readiness-summary').textContent=state.fault || (!connected?'Connect an adapter or the simulator to begin.':modules.some(m=>!m.ready)?'Some modules need setup. Open Setup & calibration for the next step.':'');
  $('calibration-requirements').textContent=(state.requirements?.[selectedModule]||[]).join(' · ');
  $('setup-completion').innerHTML=config.modules.map(m=>{const req=state.requirements?.[m.name];return '<div class="completion-row"><strong>'+escapeHtml(pretty(m.name))+'</strong><span>'+escapeHtml(!connected?'Connect to inspect setup':!req?'Reading prerequisites…':req.length?req.join(' · '):'Setup complete')+'</span></div>';}).join('');
  const now=state.now??state.timestamp??Math.max(0,...modules.map(m=>Math.max(m.steering_received_at||0,m.drive_received_at||0)));
  const fmt=(v,digits=2,suffix='')=>v==null?'—':Number(v).toFixed(digits)+suffix;
  $('telemetry-body').innerHTML=modules.map(m=>'<tr><td><strong>'+escapeHtml(pretty(m.name))+'</strong></td><td>'+(m.steering_angle_rad==null?'—':deg(m.steering_angle_rad).toFixed(1)+'°')+' / '+deg(m.steering_target_rad).toFixed(1)+'°</td><td>'+fmt(m.drive_velocity_rad_s,3,' rad/s')+'</td><td>'+fmt(m.drive_position_rad,2,' rad')+'</td><td>'+((m.steering_received_at==null||m.drive_received_at==null)?'Awaiting feedback':Math.max(0,now-Math.min(m.steering_received_at,m.drive_received_at)).toFixed(3)+' s')+'</td><td>'+fmt(m.temperature_c,1,' °C')+'</td><td>'+escapeHtml(m.fault||(!connected?'Offline':m.ready?'Ready':'Setup needed'))+'</td></tr>').join('');
  $('event-list').innerHTML=(state.events||[]).slice().reverse().slice(0,25).map(e=>'<div class="event '+escapeHtml(e.level)+'"><time>'+new Date(e.time*1000).toLocaleTimeString()+'</time><span>'+escapeHtml(e.text)+'</span></div>').join('')||'<div class="event">Connect to begin a session.</div>';
  const job=(state.jobs||[]).at(-1);$('job-status').textContent=job?pretty(job.action)+': '+job.message:'';$('job-status').classList.toggle('error',job?.status==='failed');
  document.querySelectorAll('[data-commission],#set-zero,#reference,#assign-ids').forEach(el=>el.disabled=(state.jobs||[]).some(j=>j.status==='running'));
  $('notice-setting').textContent=state.preferences?.suppress_motion_notice?'The motion popup is suppressed. Required setup checks still apply.':'The first-motion popup is enabled.';
  draw();
}
function canvasContext(id){const canvas=$(id),rect=canvas.getBoundingClientRect();if(!rect.width||!rect.height)return null;const dpr=window.devicePixelRatio||1;canvas.width=rect.width*dpr;canvas.height=rect.height*dpr;const ctx=canvas.getContext('2d');ctx.scale(dpr,dpr);return {ctx,w:rect.width,h:rect.height};}
function rounded(ctx,x,y,w,h,r){ctx.beginPath();ctx.roundRect(x,y,w,h,r);}
function connectedFeedback(fb){return state.connected && fb.steering_received_at!=null && fb.steering_angle_rad!=null;}
function drawVehicle(){
  const c=canvasContext('vehicle-canvas');if(!c||!config)return;const {ctx,w,h}=c;const mods=config.modules;
  const extent=Math.max(.45,...mods.flatMap(m=>[Math.abs(m.x_m),Math.abs(m.y_m)]));const scale=Math.min((w-130)/(2*extent),(h-100)/(2*extent));const cx=w/2,cy=h/2;
  if(mods.length>1){const xs=mods.map(m=>cx-m.y_m*scale),ys=mods.map(m=>cy-m.x_m*scale);const left=Math.min(...xs),top=Math.min(...ys),width=Math.max(...xs)-left,height=Math.max(...ys)-top;ctx.fillStyle='#edf1f8';ctx.strokeStyle='#cdd8ea';ctx.lineWidth=1.3;rounded(ctx,left,top,width,height,12);ctx.fill();ctx.stroke();ctx.setLineDash([4,5]);ctx.strokeStyle='#d1dbeb';ctx.beginPath();ctx.moveTo(cx,top+12);ctx.lineTo(cx,top+height-12);ctx.moveTo(left+12,cy);ctx.lineTo(left+width-12,cy);ctx.stroke();ctx.setLineDash([]);ctx.fillStyle='#cad4e6';ctx.font='600 12px Segoe UI';ctx.textAlign='center';ctx.fillText('R O N E',cx,cy+5);}
  mods.forEach(m=>{const fb=(state.modules||[]).find(s=>s.name===m.name)||{};const measured=connectedFeedback(fb);const x=cx-m.y_m*scale,y=cy-m.x_m*scale;ctx.save();ctx.translate(x,y);ctx.rotate(-(fb.steering_target_rad||0));ctx.strokeStyle='#a2b6f1';ctx.lineWidth=2;ctx.setLineDash([4,3]);rounded(ctx,-12,-26,24,52,7);ctx.stroke();ctx.setLineDash([]);ctx.beginPath();ctx.moveTo(0,-31);ctx.lineTo(0,-45);ctx.moveTo(-4,-40);ctx.lineTo(0,-45);ctx.lineTo(4,-40);ctx.stroke();ctx.restore();ctx.save();ctx.translate(x,y);ctx.rotate(-(fb.steering_angle_rad||0));ctx.fillStyle=measured?'#2d4bd2':'#c4ccda';ctx.shadowColor='#2847c730';ctx.shadowBlur=10;rounded(ctx,-10,-23,20,46,6);ctx.fill();ctx.shadowBlur=0;ctx.strokeStyle='#6f88f1';ctx.lineWidth=1;for(let i=-15;i<=15;i+=6){ctx.beginPath();ctx.moveTo(-7,i);ctx.lineTo(7,i);ctx.stroke();}ctx.fillStyle='#edf3ff';ctx.beginPath();ctx.arc(0,0,3,0,Math.PI*2);ctx.fill();ctx.restore();ctx.textAlign='center';ctx.fillStyle='#8b9bb3';ctx.font='600 8px Segoe UI';const label=m.name.split('_').map(p=>p[0]).join('').toUpperCase();ctx.fillText(label,x+(m.y_m>=0?-32:32),y+3);});
}
function drawTrend(){const c=canvasContext('trend-canvas');if(!c)return;const {ctx,w,h}=c;const history=state.history||[];const name=$('trend-module').value;const maxAngle=225;const top=15,bottom=h-25,left=34,right=w-12;ctx.strokeStyle='#edf0f5';ctx.fillStyle='#9dabbe';ctx.font='8px Segoe UI';ctx.textAlign='right';[-180,0,180].forEach(value=>{const y=(top+bottom)/2-value/maxAngle*(bottom-top)/2;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(right,y);ctx.stroke();ctx.fillText(value+'°',left-7,y+3);});if(history.length<2)return;for(const [key,color] of [['steering_target_rad','#bdcaf3'],['steering_angle_rad','#345bea']]){ctx.strokeStyle=color;ctx.lineWidth=1.8;ctx.beginPath();history.forEach((p,i)=>{const m=p.modules.find(m=>m.name===name);if(m?.[key]==null || m?.steering_received_at==null)return;const x=left+i/Math.max(179,history.length-1)*(right-left);const y=(top+bottom)/2-deg(m?.[key])/maxAngle*(bottom-top)/2;if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y);});ctx.stroke();}ctx.textAlign='left';ctx.fillText('−36s',left,h-7);ctx.textAlign='right';ctx.fillText('now',right,h-7);}
function draw(){drawVehicle();drawTrend();}
function seedModuleAngle(){const feedback=(state.modules||[]).find(m=>m.name===$('control-module').value);if(feedback?.steering_angle_rad!=null)$('module-angle').value=deg(feedback.steering_angle_rad);updateOutputs();}
async function start(suppress=false){$('motion-dialog').close();if(starting)return;const epoch=++controlEpoch;starting=true;neutral();seedModuleAngle();$('start').disabled=true;const result=await perform('start',{suppress_notice:suppress});if(epoch!==controlEpoch){if(result)await perform('stop');return;}starting=false;sessionActive=!!result;render();}
async function commission(action,params={}){return perform('commission',{action,module:selectedModule,params});}
async function saveMotor() {
  const next = structuredClone(config);
  const m = next.modules.find(m => m.name === selectedModule);
  m.drive.node_id = number('drive-id');
  m.drive.axis = number('drive-axis');
  m.drive_gear_ratio = number('gear-ratio');
  m.drive.direction = number('drive-direction');
  m.steering.current_limit_a = number('steering-current');
  m.steering.speed_limit_rad_s = number('steering-speed');
  m.steering.direction = number('steering-direction');
  const range = number('steering-range');
  m.steering.min_angle_rad = -rad(range);
  m.steering.max_angle_rad = rad(range);
  m.steering.experimental_extended_range = range > 180;
  return saveConfig(next, state.connected);
}
document.addEventListener('click',async event=>{
  const page=event.target.closest('[data-page]');if(page)changePage(page.dataset.page);
  const step=event.target.closest('[data-step]');if(step)setStep(step.dataset.step);
  const next=event.target.closest('[data-next-step]');if(next)setStep(next.dataset.nextStep);
  const preset=event.target.closest('[data-preset]');if(preset){sessionActive=false;await perform('preset',{kind:preset.dataset.preset});}
  const operation=event.target.closest('[data-commission]');if(operation){if(operation.dataset.commission==='steering_setup'){if(!await saveMotor())return;}await commission(operation.dataset.commission);}
  const modeButton=event.target.closest('[data-mode]');if(modeButton){mode=modeButton.dataset.mode;neutral();seedModuleAngle();document.querySelectorAll('[data-mode]').forEach(el=>el.classList.toggle('selected',el===modeButton));$('chassis-controls').hidden=mode!=='chassis';$('module-controls').hidden=mode!=='module';}
});
$('connect').onclick=()=>{controlEpoch++;sessionActive=false;starting=false;perform(state.connected?'disconnect':'connect');};
$('setup-connect').onclick=()=>perform('connect');$('global-stop').onclick=stop;$('neutral').onclick=neutral;
$('dismiss-error').onclick=()=>$('error-banner').hidden=true;
$('start').onclick=()=>state.preferences?.suppress_motion_notice?start():$('motion-dialog').showModal();
$('cancel-start').onclick=()=>$('motion-dialog').close();$('start-once').onclick=()=>start();$('start-remember').onclick=()=>start(true);
$('save-geometry').onclick=async()=>{const next=structuredClone(config);next.name=$('setup-name').value;const length=number('wheelbase'),width=number('track-width');for(const m of next.modules){m.wheel_radius_m=number('wheel-diameter')/2;if(next.modules.length===4){m.x_m=(m.name.startsWith('front')?1:-1)*length/2;m.y_m=(m.name.endsWith('left')?1:-1)*width/2;}}if(await saveConfig(next))setStep(1);};
$('discover').onclick=async()=>{ $('discover').disabled=true; $('discovery-result').textContent='Discovering controllers…';try {const result=await perform('discover');if(result){$('discovery-result').textContent=result.devices.length+' controllers found. Select the pair for '+pretty(selectedModule)+'.';for(const [id,protocol] of [['source-steering','rs04'],['source-drive','r1_driver']]){$(id).replaceChildren(new Option('Select controller', ''), ...result.devices.filter(d=>d.protocol===protocol).map(d=>{const option=document.createElement('option');option.value=JSON.stringify(d);option.textContent=d.serial ? 'Node '+d.node_id+' · '+d.serial : 'R1 motor driver offset '+d.node_id;return option;}));}}}finally{$('discover').disabled=false;}};
let usbTicket = null, usbBusy = false, usbRevision = 0;
function resetUsbReview() {
  usbRevision++;
  usbTicket = null;
  $('usb-result').textContent = 'Read the driver to review settings for this corner.';
  $('usb-settings').hidden = true;
  $('usb-save').disabled = true;
}
function renderUsb() {
  const simulated = config.can.backend === 'simulator';
  const blocked = usbBusy || state.connected || state.running;
  $('usb-mode').textContent = state.connected ? 'Disconnect CAN using the top bar before USB setup.' :
    simulated ? 'Simulation only. Select a hardware backend in Settings for a physical programming cable.' :
    'Physical USB programming. Isolate one driver, stop both motors and connect the serial programming cable.';
  $('usb-refresh').disabled = blocked;
  $('usb-read').disabled = blocked || !$('usb-port').value;
  $('usb-save').disabled = blocked || !usbTicket;
  $('usb-save').textContent = simulated ? 'Simulate write and verify' : 'Write and verify';
  $('usb-port').disabled = $('usb-rate').disabled = usbBusy;
}
async function usbRequest(task) {
  if (usbBusy) return;
  usbBusy = true;
  const ticket = usbTicket;
  resetUsbReview();
  const revision = usbRevision;
  const result = $('usb-result');
  result.textContent = 'Working…';
  renderUsb();
  try {
    if (task === 'ports') {
      const {ports} = await api('usb-ports');
      $('usb-port').replaceChildren(new Option(ports.length ? 'Select a port' : 'No ports detected', ''),
        ...ports.map(port => new Option(port, port)));
      if (ports.length === 1) $('usb-port').value = ports[0];
      result.textContent = 'Choose the programming port, then read the driver.';
    } else if (task === 'preview') {
      const data = await api('usb-preview', {port: $('usb-port').value, offset: number('drive-id'),
        bitrate: number('usb-rate')});
      if (revision !== usbRevision) return;
      usbTicket = data.ticket;
      const lines = [data.driver + ' · ' + $('usb-port').value, $('drive-addresses').textContent];
      for (const [key, before, after] of data.changes) {
        const format = v => key.endsWith('_id') ? '0x' + v.toString(16).toUpperCase() : v;
        lines.push(pretty(key) + '  ' + format(before) + ' → ' + format(after));
      }
      if (!data.changes.length) lines.push('Settings match. No write needed.');
      if (data.proposed.can_bitrate !== config.can.bitrate)
        lines.push('Bitrate mismatch. Set the workbench and other devices to ' + data.proposed.can_bitrate / 1000 + ' kbit/s before connecting CAN.');
      result.textContent = lines.join('\n');
      $('usb-config').textContent = JSON.stringify(data.current, null, 2);
      $('usb-settings').hidden = false;
    } else {
      const response = await api('usb-save', {ticket, confirm: true});
      result.textContent = response.simulated ? 'Simulated write verified. No physical driver was accessed.' :
        'Readback matched. Power-cycle and read again to confirm persistence before connecting CAN.';
    }
  } catch (error) {
    result.textContent = (task === 'save' ? 'Write unverified. Read again. ' : '') + error.message;
  } finally {
    usbBusy = false;
    renderUsb();
  }
}
$('usb-refresh').onclick = () => usbRequest('ports');
$('usb-read').onclick = () => usbRequest('preview');
$('usb-save').onclick = () => usbRequest('save');
$('usb-rate').onchange = $('usb-port').onchange = resetUsbReview;

function updateDriveAddresses() {
  resetUsbReview();
  const offset = number('drive-id');
  const valid = Number.isInteger(offset) && offset >= 0 && offset <= 62;
  $('drive-corner').value = valid && offset < 4 ? String(offset) : '';
  const hex = id => '0x' + id.toString(16).toUpperCase();
  const tx = 0x1801E001 + 3 * offset;
  $('drive-addresses').textContent = valid
    ? `Command RX ${hex(0x1801E600 + offset)} · Feedback TX ${hex(tx)}–${hex(tx + 2)}`
    : 'Enter an integer offset from 0 to 62.';
}
$('drive-corner').onchange = () => {
  $('drive-id').value = $('drive-corner').value;
  $('source-drive').value = '';
  updateDriveAddresses();
};
$('drive-id').oninput = () => {
  $('source-drive').value = '';
  updateDriveAddresses();
};
$('source-drive').onchange = () => {
  if (!$('source-drive').value) return;
  $('drive-id').value = JSON.parse($('source-drive').value).node_id;
  updateDriveAddresses();
};
$('assign-ids').onclick = () => {
  if (!$('source-steering').value) return showError('Discover and select the steering controller first.');
  const steering = JSON.parse($('source-steering').value);
  commission('assign_ids', {steering_id: number('steering-id'),
    steering_source_id: steering.node_id, steering_serial: steering.serial});
};
$('save-motor').onclick=saveMotor;
$('set-zero').onclick=()=>commission('set_zero');$('reference').onclick=()=>commission('reference',{angle_rad:rad(number('reference-angle'))});
$('next-module').onclick=()=>{const index=config.modules.findIndex(m=>m.name===selectedModule);if(index===config.modules.length-1)setStep(3);else{selectedModule=config.modules[index+1].name;$('calibration-module').value=selectedModule;$('setup-module').value=selectedModule;fillModule();setStep(1);}};
for(const id of ['setup-module','calibration-module'])$(id).onchange=()=>{selectedModule=$(id).value;$('setup-module').value=selectedModule;$('calibration-module').value=selectedModule;fillModule();};
$('control-module').onchange=()=>{neutral();seedModuleAngle();updateModuleRange();};$('trend-module').onchange=drawTrend;
$('steering-range').onchange=updateRangeExplanation;
for(const id of ['vx','vy','wz','module-angle','module-speed'])$(id).oninput=updateOutputs;
$('input-source').onchange=()=>{neutral();gamepadSeen=false;const source=$('input-source').value;$('sliders').hidden=source!=='sliders';$('input-help').textContent=source==='keyboard'?'Hold W/S to drive, A/D to strafe, Q/E to rotate. Space stops.':source==='gamepad'?'Left stick: forward / sideways. Right stick: rotation. B: stop. Press a controller button to connect.':'Commands ramp through the configured limits.';};
$('save-connection').onclick=()=>{const next=structuredClone(config);next.can={...next.can,backend:$('backend').value,channel:$('channel').value,bitrate:number('bitrate'),interface:$('can-interface').value};saveConfig(next);};
$('save-limits').onclick=()=>{const next=structuredClone(config);Object.assign(next.limits,{max_speed_mps:number('limit-speed'),max_acceleration_mps2:number('limit-accel'),max_yaw_rate_rad_s:number('limit-yaw'),max_steering_rate_rad_s:number('limit-steer')});saveConfig(next,state.connected);};
$('save-config').onclick=()=>{try{saveConfig(JSON.parse($('config-editor').value));}catch(error){showError(error.message);}};
$('reset-notice').onclick=()=>perform('preferences',{suppress_motion_notice:false},'Motion notice enabled');
$('config-file').onchange=async event=>{try{const file=event.target.files[0];if(file)await saveConfig(JSON.parse(await file.text()));}catch(error){showError(error.message);}event.target.value='';};
$('verify-drive').onclick = async () => {
  if (await saveMotor()) await commission('drive_setup', {setup_verified: true, watchdog_verified: true});
};
document.addEventListener('keydown',event=>{const typing=event.target.tagName==='TEXTAREA'||(event.target.tagName==='INPUT'&&event.target.type!=='range');if(event.code==='Escape'||(event.code==='Space'&&(!typing||sessionActive||starting))){event.preventDefault();stop();return;}if(typing)return;if(currentPage==='overview'&&'wasdqe'.includes(event.key.toLowerCase()))keys.add(event.key.toLowerCase());});
document.addEventListener('keyup',event=>keys.delete(event.key.toLowerCase()));
window.addEventListener('blur',()=>{keys.clear();if(sessionActive || starting)stop();});
document.addEventListener('visibilitychange',()=>{if(document.hidden&&(sessionActive || starting))stop();});
window.addEventListener('resize',draw);
async function sendCommand(){
  if(!sessionActive || commandBusy || currentPage!=='overview' || document.hidden)return;
  commandBusy=true;
  try{
    if(mode==='module')await api('module',{name:$('control-module').value,angle_rad:rad(number('module-angle')),speed_mps:number('module-speed')});
    else {let vx=number('vx',0),vy=number('vy',0),wz=number('wz',0);const source=$('input-source').value;
      if(source==='keyboard'){vx=((keys.has('w')?1:0)-(keys.has('s')?1:0))*config.limits.max_speed_mps;vy=((keys.has('a')?1:0)-(keys.has('d')?1:0))*config.limits.max_speed_mps;wz=((keys.has('q')?1:0)-(keys.has('e')?1:0))*config.limits.max_yaw_rate_rad_s;}
      if(source==='gamepad'){const pad=Array.from(navigator.getGamepads?.()||[]).find(p=>p?.connected);if(!pad){await stop();throw new Error('Gamepad disconnected. Connect it before restarting control.');}gamepadSeen=true;const dead=value=>Math.abs(value)<.12?0:(value-Math.sign(value)*.12)/.88;if(pad.buttons[1]?.pressed){await stop();return;}vx=-dead(pad.axes[1]||0)*config.limits.max_speed_mps;vy=-dead(pad.axes[0]||0)*config.limits.max_speed_mps;wz=-dead(pad.axes[2]||0)*config.limits.max_yaw_rate_rad_s;}
      await api('command',{vx,vy,wz});}
  }catch(error){sessionActive=false;showError(error.message);try{await api('stop');}catch{}}
  finally{commandBusy=false;}
}
poll();setInterval(poll,250);setInterval(sendCommand,100);
