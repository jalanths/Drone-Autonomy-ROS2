const el=id=>document.getElementById(id);
function chart(id,points,maxX,maxY,mark,step){
  const x=t=>46+440*t/maxX,y=v=>217-190*v/maxY;
  let shape='M46 '+y(0);
  points.forEach(([t,v],i)=>{shape+=step?' H'+x(t)+' V'+y(v):(i?' L':' M')+x(t)+' '+y(v)});
  if(step) shape+=' H486';
  let svg='<g font-size="14" fill="'+(step?'#183d49':'#dcf2ef')+'">';
  for(let j=0;j<=4;j++){
    const a=j*maxX/4,b=j*maxY/4;
    svg+='<path stroke="#75918e" opacity=".36" d="M46 '+y(b)+'H486"/><text x="39" text-anchor="end" y="'+(y(b)+5)+'">'+b+(step?'%':'m')+'</text><text y="244" text-anchor="middle" x="'+x(a)+'">'+a+(step?'m':'s')+'</text>';
  }
  if(!step)svg+='<path stroke="#b9bec1" stroke-dasharray="4 4" d="M46 '+y(1.2)+'H486"/>';
  el(id).innerHTML=svg+'<path stroke="'+(step?'#00796f':'#81ead1')+'" stroke-width="3" fill="none" d="'+shape+'"/><path stroke="#e98c37" stroke-width="3" d="M'+x(mark)+' 20V217"/></g>';
}
function margins(){
  const rows=cases.filter(r=>!el('group').value||r.group===el('group').value).sort((a,b)=>a.gap-b.gap);
  const t=Number(el('gate').value)/100,n=rows.length;
  el('metres').textContent=t.toFixed(2)+' m';
  el('count').textContent=rows.filter(r=>r.gap>=t).length+' / '+n+' at or above';
  el('low').textContent='Closest • '+rows[0].id+' at '+rows[0].gap.toFixed(6)+' m';
  chart('curve',rows.map((r,i)=>[r.gap,(i+1)*100/n]),5,100,t,true);
  el('stats').innerHTML=[['gap','Final gap (m)'],['delta','Paired change (m)'],['veto','Veto share (%)']].map(([key,label])=>{
    const s=rows.map(r=>r[key]).sort((a,b)=>a-b);
    return '<tr><td>'+label+'</td>'+[0,.05,.5,.95,1].map(p=>{
      const u=p*(n-1),a=Math.floor(u),v=s[a]+(u-a)*(s[Math.ceil(u)]-s[a]);
      return '<td>'+v.toFixed(key==='veto'?2:3)+'</td>';
    }).join('')+'</tr>';
  }).join('');
  el('change').textContent=rows.filter(r=>r.delta>0).length+' larger gaps and '+rows.filter(r=>r.delta<0).length+' smaller gaps. The slider changes the count only. The table uses every case in the selected geometry.';
}
function incident(){
  const id=el('incident').value,h=id==='human';
  el('flight').hidden=h;el('human').hidden=!h;
  if(h)return;
  const a=tracks[id],r=a[+el('time').value],c=cases.find(v=>v.id===id);
  chart('path',a.map(v=>[v.t,v.gap]),16,Math.max(8,4*Math.ceil(Math.max(...a.map(v=>v.gap))/4)),r.t,false);
  el('pair').textContent='Minimum gap • '+c.before.toFixed(3)+' → '+c.gap.toFixed(3)+' m';
  el('stamp').textContent='Output '+r.t.toFixed(3)+' s • Pose '+r.pose_s.toFixed(3)+' s';
  const xyz=(...v)=>v.map(x=>x.toFixed(3)).join(', ');
  el('numbers').innerText=['Scripted ENU X   '+(r.t>=5.4&&r.t<10?'−0.60':'0.00')+' m/s','Latest label   '+r.status,'Output ENU   '+xyz(r.out_x,r.out_y,r.out_z)+' m/s','Drone XYZ   '+xyz(r.drone_x,r.drone_y,r.alt)+' m','Block XYZ   '+xyz(r.block_x,r.block_y,r.block_z)+' m','Origin gap   '+r.gap.toFixed(3)+' m'].join('\n');
  const i=a.findIndex(v=>v.status.startsWith('VETO'));
  const b=a.find((v,j)=>j>i&&v.status==='ACTIVE');
  el('moment').textContent='First observed veto at '+a[i].t.toFixed(2)+' s. Next ACTIVE at '+(b?b.t.toFixed(2)+' s':'unknown time')+'. Subsequent vetoes can occur. Positions are in Gazebo world coordinates.';
  el('file').href='trace'+id+'.csv';
}
function source(path){
  if(path==='docs/phase11/describe.py')return 'describe.py';
  if(path.startsWith('docs/')&&!path.includes('#')&& !path.endsWith('.md'))return '../'+path.slice(5);
  return 'https://github.com/jalanths/Drone-Autonomy-ROS2/blob/'+catalogue.base+'/'+path;
}
function matrix(){
  const f=el('filter').value,rows=catalogue.entries.filter((r,i)=>f==='faults'?i<8:!f||f===r.method);
  el('total').textContent=rows.length+' records';
  el('matrix').innerHTML=rows.map(r=>'<tr><td>'+r.id+' · '+r.topic+'</td><td>'+r.method+'</td><td>'+r.claim+'</td><td>'+r.limit+'</td><td><a href="'+source(r.record)+'">Record</a> · <a href="'+source(r.implementation)+'">Method</a></td></tr>').join('');
}
for(const label of new Set(catalogue.entries.map(r=>r.method)))el('filter').add(new Option(label,label));
el('filter').onchange=matrix;
el('reset').onclick=()=>{el('gate').value=120;margins()};
el('gate').oninput=el('group').onchange=margins;
el('time').oninput=el('incident').onchange=incident;
margins();incident();matrix();
