// Record and replay for both arms, like teaching a factory robot by hand. While recording, the arm's real position is saved
// 30 times a second, however it is moved: mouse, sliders, buttons or camera. The page that uses this plays the points back.
const EVERY=1/30,MOST=120;
// sample() = numbers to save; L = the load menu; play(recording) starts the replay
export function recorder({bar,key,sample,L,play,blocked}){
 const rec=document.createElement('button'),run=document.createElement('button'),say=document.createElement('span');say.className='say';say.setAttribute('role','status');bar.append(rec,run,say);
 let on=false,data=null,t=0,wait=0,load=null;try{data=JSON.parse(localStorage.getItem(key))}catch{}
 const show=m=>{rec.textContent=on?'Stop recording':'Record';rec.setAttribute('aria-pressed',on);run.textContent='Replay';run.disabled=on||!data;if(m!==undefined)say.textContent=m};
 const same=(a,b)=>a.every((v,i)=>Math.abs(v-b[i])<1e-3);
 function end(why=''){on=false;const p=data.pts;let a=0,b=p.length-1; // cut the waiting at both ends
  while(a<b&&same(p[a+1].slice(1),p[0].slice(1)))a++;while(b>a&&same(p[b-1].slice(1),p[p.length-1].slice(1)))b--;
  if(b<=a){data=null;show('Nothing moved, so nothing was recorded.');return}
  const from=p[a][0];data.pts=p.slice(a,b+1).map(q=>[+(q[0]-from).toFixed(3),...q.slice(1).map(v=>+v.toFixed(4))]);try{localStorage.setItem(key,JSON.stringify(data))}catch{}
  show(`${why}Recorded ${data.pts[data.pts.length-1][0].toFixed(1)} s. Press Replay to repeat it.`)}
 rec.onclick=()=>{if(on)return end();const no=blocked();if(no){show(no);return}on=true;t=wait=0;load=L.load;data={load:L.load?L.index():'',m:L.load?[...L.m]:null,pts:[[0,...sample()]]};show('Recording. Move the arm in any way you like.')};
 let mine=null;run.onclick=()=>{if(data)mine=play(data)||null;if(!mine)show('Wait until the arm has finished, then press Replay.')};show(data?'Your last recording is still here.':'');
 return{say:show,
  // job = what the arm is doing now: tells the user when something ended the replay early
  check(job){if(mine&&job!==mine){mine=null;if(/^Replaying/.test(say.textContent))show('The replay stopped.')}},get on(){return on},get data(){return data},set data(d){data=d;show()},
  step(dt){if(!on)return;if(L.load!==load){end('The load was changed, so recording stopped. ');return}t+=dt;wait+=dt;if(wait<EVERY)return;wait%=EVERY;data.pts.push([t,...sample()]);if(t>MOST)end('Two minutes is the longest. ')}}}
// the saved position at time t, between the two nearest points
export function pointAt(pts,t){let a=0,b=pts.length-1;while(b-a>1){const m=(a+b)>>1;if(pts[m][0]<=t)a=m;else b=m}const p=pts[a],q=pts[b],f=q[0]>p[0]?Math.max(0,Math.min(1,(t-p[0])/(q[0]-p[0]))):0;return p.slice(1).map((v,i)=>v+(q[i+1]-v)*f)}
