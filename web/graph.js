// Live graphs for both arms: the joint angles, and how much of its torque each motor uses, over the last 20 seconds.
// Two charts, because degrees and per cent do not share a scale. A motor keeps its colour in both charts and in the table.
const COLOURS=['#257de0','#f47230','#00b894','#f2a600','#ee7fac','#008a17'],INK='#191919',SOFT='#666666',GRID='#e7e7e7',SPAN=20,EVERY=.05;
export function liveGraphs({after,joints,motors}){
 const box=document.createElement('details');box.id='graphs';try{box.open=localStorage.getItem('graphs')!='closed'}catch{box.open=true}box.ontoggle=()=>{try{localStorage.setItem('graphs',box.open?'open':'closed')}catch{}};after.after(box);
 box.innerHTML=`<summary>Live graphs</summary><div class=two>${[['Joint angle, degrees'],['Motor load, % of the torque it can give']].map(([t],i)=>`<figure><figcaption>${t}</figcaption><canvas aria-label="${t}, last ${SPAN} seconds"></canvas></figure>`).join('')}</div><div class=keys></div><button type=button>Pause graphs</button><details class=nums><summary>Numbers</summary><table><thead><tr><th>Motor<th>Angle now<th>Load now<th>Highest load, last ${SPAN} s</thead><tbody></tbody></table></details>`;
 box.querySelector('.keys').innerHTML=motors.map((n,i)=>`<span><i style="background:${COLOURS[i]}"></i>${n}</span>`).join('');
 const [A,B]=box.querySelectorAll('canvas'),body=box.querySelector('tbody'),pause=box.querySelector('button'),rows=motors.map((n,i)=>{const r=body.insertRow();r.innerHTML=`<th scope=row><i style="background:${COLOURS[i]}"></i>${n}<td><td><td>`;return r.cells});
 let data=[],time=0,wait=0,drawn=0,stopped=false,hover=null;
 pause.onclick=()=>{stopped=!stopped;pause.textContent=stopped?'Continue graphs':'Pause graphs'};
 for(const c of[A,B]){c.onpointermove=e=>{const r=c.getBoundingClientRect();hover={c,x:e.clientX-r.left}};c.onpointerleave=()=>hover=null}
 function chart(c,key,names,lo,hi,ticks,unit,limit){const r=c.getBoundingClientRect(),p=Math.min(devicePixelRatio,2),w=r.width,h=r.height;if(!w)return;if(c.width!=Math.round(w*p)||c.height!=Math.round(h*p)){c.width=Math.round(w*p);c.height=Math.round(h*p)}
  const g=c.getContext('2d'),L=38,R=w-8,T=8,F=h-20,X=t=>R-(time-t)/SPAN*(R-L),Y=v=>F-(Math.max(lo,Math.min(hi,v))-lo)/(hi-lo)*(F-T);g.setTransform(p,0,0,p,0,0);g.clearRect(0,0,w,h);g.font='12px system-ui';g.lineWidth=1;
  g.fillStyle=SOFT;g.textAlign='right';g.textBaseline='middle';for(const v of ticks){g.strokeStyle=v?GRID:'#c2c2c2';g.beginPath();g.moveTo(L,Math.round(Y(v))+.5);g.lineTo(R,Math.round(Y(v))+.5);g.stroke();g.fillText(v,L-6,Y(v))}
  g.textBaseline='alphabetic';g.textAlign='left';g.fillText(`${SPAN} s ago`,L,h-4);g.textAlign='right';g.fillText('now',R,h-4);
  if(limit){g.strokeStyle=SOFT;g.lineWidth=1.5;g.setLineDash([6,4]);g.beginPath();g.moveTo(L,Y(100));g.lineTo(R,Y(100));g.stroke();g.setLineDash([])}
  g.lineWidth=2;g.lineJoin=g.lineCap='round';names.forEach((n,i)=>{g.strokeStyle=COLOURS[i];g.beginPath();data.forEach((d,k)=>g[k?'lineTo':'moveTo'](X(d.t),Y(d[key][i])));g.stroke()});
  if(limit){g.textAlign='left';g.lineWidth=4;g.strokeStyle='#fff';g.strokeText('Motor limit 100%',L+4,Y(100)-6);g.fillStyle=SOFT;g.fillText('Motor limit 100%',L+4,Y(100)-6)}
  if(hover&&hover.c==c&&data.length){const at=time-(R-hover.x)/(R-L)*SPAN,d=data.reduce((a,b)=>Math.abs(b.t-at)<Math.abs(a.t-at)?b:a),x=X(d.t),W=158,H=20+names.length*17,bx=x+10+W>R?x-10-W:x+10;
   g.strokeStyle='#c2c2c2';g.lineWidth=1;g.beginPath();g.moveTo(x,T);g.lineTo(x,F);g.stroke();g.fillStyle='#fff';g.beginPath();g.roundRect(bx,T,W,H,6);g.fill();g.stroke();g.textAlign='left';g.fillStyle=SOFT;g.fillText(`${(time-d.t).toFixed(1)} s ago`,bx+8,T+14);
   names.forEach((n,i)=>{const y=T+31+i*17;g.fillStyle=COLOURS[i];g.fillRect(bx+8,y-8,8,8);g.fillStyle=INK;g.textAlign='left';g.fillText(n,bx+21,y);g.textAlign='right';g.fillText(Math.round(d[key][i])+unit,bx+W-8,y)})}}
 return{data:()=>data,push(dt,q,u){if(stopped)return;time+=dt;wait+=dt;if(wait>=EVERY){wait=0;data.push({t:time,q:[...q],u:[...u]});while(data[0].t<time-SPAN)data.shift()}},
  draw(){const now=performance.now();if(!box.open||now-drawn<90)return;drawn=now;chart(A,'q',joints,-180,180,[-180,-90,0,90,180],'°');chart(B,'u',motors,0,150,[0,50,100,150],'%',true);const d=data[data.length-1];if(d)motors.forEach((n,i)=>{const c=rows[i],v=Math.max(...data.map(k=>k.u[i]));c[1].textContent=i<joints.length?Math.round(d.q[i])+'°':'–';c[2].textContent=Math.round(d.u[i])+'%';c[3].textContent=Math.round(v)+'%';c[3].className=v>100?'bad':''})}}}
