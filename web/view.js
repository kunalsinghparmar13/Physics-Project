// Moving view for both 3D pages. The angle shifts the way the arm turns, the picture slides towards the hand, and it moves
// closer when the hand is near a load. It is added on top of the view the user chose by dragging and zooming.
const calm=()=>matchMedia('(prefers-reduced-motion: reduce)').matches,near=(v,a,b)=>{const t=Math.max(0,Math.min(1,(v-a)/(b-a)));return 1-t*t*(3-2*t)};
export function movingView(button){
 let on=!calm(),time=0;const o={az:0,el:0,zoom:0,x:0,y:0,z:0},v={...o};
 const show=()=>{button.textContent='Moving view: '+(on?'on':'off')};button.onclick=()=>{on=!on;show()};show();
 return{
  // turn: how far the arm has turned from the middle (degrees); tip: point of the hand and mid: middle of the picture (metres);
  // load: the load's position or null; demo: also sway slowly; gentle: smaller shifts, so left stays left while the user's hand steers;
  // hold: keep the view still, because the user is pointing at the picture
  step(dt,{turn,tip,mid,load,demo,gentle,hold,flat}){
   if(hold)return;const k=on&&!flat?1:0;if(demo)time+=dt;
   const close=load?near(Math.hypot(tip[0]-load[0],tip[1]-load[1],tip[2]-load[2]),.08,.35):0,s=gentle?.5:1;
   const to={az:k*(s*38*Math.tanh(turn/90)+(demo?10*Math.sin(time*.45):0)),el:k*(7*close+(demo?4*Math.sin(time*.3):0)),zoom:k*(.24*close+(demo?.08:0)),x:0,y:0,z:0};
   ['x','y','z'].forEach((a,i)=>to[a]=k*(tip[i]-mid[i])*(.22+.2*close));
   // critically damped spring: starts and stops softly and never overshoots
   const w=2.6,n=Math.max(1,Math.ceil(dt/.02)),h=dt/n;for(let i=0;i<n;i++)for(const a in o){v[a]+=(w*w*(to[a]-o[a])-2*w*v[a])*h;o[a]+=v[a]*h}},
  of:(cam,t)=>({az:cam.az+o.az,el:Math.max(-5,Math.min(89,cam.el+o.el)),d:cam.d*(1-o.zoom),t:[t[0]+o.x,t[1]+o.y,t[2]+o.z]}),
  get on(){return on},offsets:()=>({...o})}}
