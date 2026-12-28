'use strict';
const el = id => document.getElementById(id);
let current, timer;
function stop(){
  clearInterval(timer);
  timer = undefined;
  el('play').textContent = 'Play';
}
function draw(){
  const points=current[7], i=Number(el('seek').value);
  const [t,x,y,z,bx,by]=points[i];
  const px=v=>240+v*10, py=v=>188-v*10;
  const path=(k,color)=>'<polyline fill="none" stroke="'+color+'" stroke-width="2" points="'+
    points.slice(0,i+1).map(p=>px(p[k])+','+py(p[k+1])).join(' ')+'"/>';
  const wall=current[4].map(w=>'<rect x="'+(px(w)-1)+'" y="108" width="2" height="160" fill="#d2e1e6"/>').join('');
  el('map').innerHTML=`<defs><pattern id="grid" x="0" y="8" width="20" height="20" patternUnits="userSpaceOnUse"><path d="M20 0H0V20" fill="none" stroke="#254257"/></pattern></defs>
    <rect width="480" height="320" fill="url(#grid)"/>${wall}${path(4,'#ffc175')}${path(1,'#82eacb')}
    <rect x="${px(bx)-15}" y="${py(by)-15}" width="30" height="30" fill="#ffc175" fill-opacity=".65" stroke="#ffc175"/>
    <circle cx="${px(x)}" cy="${py(y)}" r="5" fill="#82eacb" stroke="white"/>
    <path stroke="white" d="M14 284h50m-50 -4v8m50 -8v8"/><g fill="white" font-size="15"><text x="14" y="306">5 m</text><text x="12" y="25">+Y ↑</text><text x="414" y="305">+X →</text></g>`;
  el('clock').textContent=t.toFixed(2)+' s';
  el('pos').textContent='Altitude '+z.toFixed(2)+' m';
}
function choose(r){
  stop();current=r;
  el('seek').max=r[7].length-1;
  el('seek').value=0;
  el('which').textContent='Case '+r[0]+' / '+r[1];
  el('gaps').textContent='Minimum gap   •   '+r[3].toFixed(3)+' m earlier  →  '+r[2].toFixed(3)+' m final';
  el('setup').textContent='Speed ×'+r[5]+'   /   offset '+r[6]+' m';
  for(const b of el('cases').children)b.setAttribute('aria-pressed',String(b.textContent===r[0]));
  draw();
}
function list(preferred=current){
  const rows=records.filter(r=>!el('kind').value||el('kind').value===r[1]);
  if(el('rank').checked)rows.sort((a,b)=>a[2]-b[2]);
  el('cases').replaceChildren();
  for(const r of rows){
    const b=document.createElement('button');
    b.textContent=r[0];b.title=r[1]+' · '+r[2].toFixed(3)+' m';
    b.style.setProperty('--shade',r[3]<1.2?'#dc811e':'#42bca7');
    b.onclick=()=>choose(r);el('cases').append(b);
  }
  choose(rows.includes(preferred)?preferred:rows[0]);
}
el('kind').onchange=()=>list();
el('rank').onchange=()=>list();
document.querySelectorAll('[data-id]').forEach(b=>b.onclick=()=>{
  el('kind').value='';list(records[Number(b.dataset.id)]);
});
el('seek').oninput=()=>{stop();draw()};
el('play').onclick=()=>{
  if(timer)return stop();
  const s=el('seek');
  if(+s.value>=+s.max)s.value=0;
  el('play').textContent='Pause';
  const origin=performance.now()-1000*current[7][+s.value][0];
  timer=setInterval(()=>{
    let i=+s.value;
    const t=(performance.now()-origin)/1000;
    while(i<+s.max&&current[7][i+1][0]<=t)i++;
    s.value=i;draw();
    if(i>=+s.max)stop();
  },40);
};
list(records[54]);

const eventLabels = {
  TAKEOVER_REQUESTED:'Takeover requested', display:'Alert shown',
  ack_sent:'Space acknowledged', FCU_LOITER:'Flight controller in LOITER',
  MANUAL:'MANUAL observed', steer:'Steering input', land:'Landing requested',
  FAILSAFE:'FAILSAFE recorded', disarm:'Disarmed', resume:'Recovery requested',
  RECOVERY_RESTART_REQUIRED:'Restart required'
};
const trialId = a => a.session+'.'+a.trial;
function selectTrial(id){
  const a = handovers.find(row => trialId(row) === id);
  el('trial').value = id;
  const seconds = a.result.seconds;
  const time = value => value.toFixed(3)+' s';
  const passed = a.result.passed;
  el('trialTitle').textContent = 'Trial '+id+(passed?' · Passed':' · Failed observation');
  el('events').replaceChildren();
  for(const key of Object.keys(eventLabels).sort((x,y)=>seconds[x]-seconds[y])){
    const row = document.createElement('p');
    const stamp = document.createElement('b');
    stamp.textContent = seconds[key].toFixed(3);
    row.append(stamp, eventLabels[key]);
    el('events').append(row);
  }
  el('metrics').replaceChildren();
  for(const [name,value] of [
    ['Request to MANUAL', time(a.request_to_manual_s)],
    ['Alert to key', time(a.result.reaction_s)],
    ['Steer to land', time(a.steering_s)],
    ['Observation after recovery', time(a.post_recovery_s)]
  ]){
    const row = el('metrics').insertRow();
    row.insertCell().textContent = name;
    row.insertCell().textContent = value;
  }
  const notes = [];
  if(!passed) notes.push('Ground recovery was confirmed at '+time(seconds.RECOVERY_RESTART_REQUIRED)+
    '. The 100 s recording ended before the required observation of more than 1.5 s.');
  if(a.commands_after_loiter) notes.push('One zero velocity command followed observed LOITER.');
  if(a.loiter_minus_manual_ms>0) notes.push('The MANUAL callback preceded LOITER by '+
    a.loiter_minus_manual_ms.toFixed(3)+' ms. Observer order alone cannot establish publication order.');
  el('exception').className = notes.length?'trial-note':'';
  el('exception').textContent = notes.join(' ');
}
for(const a of handovers){
  const id = trialId(a);
  el('trial').add(new Option(id+(a.result.passed?' · Pass':' · Fail'),id));
}
el('trial').onchange = () => selectTrial(el('trial').value);
document.querySelectorAll('[data-trial]').forEach(b=>b.onclick=()=>selectTrial(b.dataset.trial));
selectTrial('1.2');
