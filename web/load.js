// Example loads for both arms: shapes, sizes, the Load menu and the falling. Lengths in metres, mass in kilograms.
// Each load stands on the floor; its origin is the middle of its bottom.
const C={white:[.85,.86,.88],orange:[.85,.25,.03],black:[.03,.03,.035],gold:[.72,.42,.06],steel:[.55,.57,.6],card:[.55,.33,.15],tape:[.75,.6,.38],glass:[.35,.6,.68],red:[.7,.04,.04],blue:[.04,.16,.6],green:[.05,.45,.15]};
const cyl=(name,d,h,g,parts)=>({name,kind:'cyl',r:d/2e3,h:h/1e3,kg:g/1e3,parts,size:`${d} mm wide, ${h} mm tall`});
// parts of a round load: [colour, [radius mm, height mm], ...], from bottom to top
export const LOADS={
 scara:[
  cyl('Medicine bottle',45,80,120,[['orange',[0,0],[21,0],[22.5,2],[22.5,56],[17,62]],['white',[19,62],[19,79],[18,80],[0,80]]]),
  cyl('D battery',34.2,61.5,140,[['black',[0,0],[17.1,0],[17.1,42]],['gold',[17.1,42],[17.1,59.5],[5,59.5],[5,61.5],[0,61.5]]]),
  cyl('Steel cylinder',30,70,388,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  cyl('Test tube',16,80,20,[['glass',[0,0],[6,0],[8,3],[8,64]],['red',[8,64],[8,79],[7,80],[0,80]]]),
  {name:'Small cardboard box',kind:'box',a:.02,b:.02,h:.06,kg:.05,size:'40 x 40 mm, 60 mm tall'}],
 arm:[
  cyl('Small medicine bottle',30,70,45,[['orange',[0,0],[14,0],[15,1.5],[15,50],[11,55]],['white',[12.5,55],[12.5,69],[11.5,70],[0,70]]]),
  cyl('AA battery',14.5,50.5,23,[['black',[0,0],[7.25,0],[7.25,34]],['gold',[7.25,34],[7.25,49],[2.7,49],[2.7,50.5],[0,50.5]]]),
  cyl('Marker pen',16,90,15,[['white',[0,0],[8,0],[8,55]],['blue',[8,55],[8,86],[6,90],[0,90]]]),
  cyl('Aluminium cylinder',30,70,134,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  cyl('Steel cylinder',30,70,388,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  {name:'Table tennis ball',kind:'ball',r:.02,h:.04,kg:.0027,size:'40 mm wide'},
  {name:'Small cardboard box',kind:'box',a:.015,b:.015,h:.06,kg:.03,size:'30 x 30 mm, 60 mm tall'},
  // four fingers hook under the handle and the thumb closes it from the front; it stands nearer, because the hand must be upright
  {name:'Bucket of sand, all five fingers',kind:'bucket',r:.052,h:.164,rim:.062,bar:.15,barR:.014,half:.054,wire:.0515,kg:.6,spots:[-25,35].map(a=>a*Math.PI/180).map(a=>[.4*Math.cos(a),.4*Math.sin(a),a]),size:'104 mm wide, 164 mm tall',note:'Pick it up, then open any one finger with its slider and it falls.'}]};
// distance from a point to the load's surface, in the load's own frame; negative inside
export function dist(l,x,y,z){if(l.kind=='bucket'){const cap=(u,v)=>Math.hypot(Math.max(u,0),Math.max(v,0))+Math.min(Math.max(u,v),0),q=Math.abs(y);
  return Math.min(cap(Math.hypot(x,z-l.bar)-l.barR,q-l.half),cap(Math.hypot(x,y)-.05,Math.abs(z-l.rim/2)-l.rim/2),cap(Math.hypot(x,q-l.wire)-.0012,Math.abs(z-(l.rim+l.bar)/2)-(l.bar-l.rim)/2-.006))}
 if(l.kind=='ball')return Math.hypot(x,y,z-l.r)-l.r;const v=Math.abs(z-l.h/2)-l.h/2;let u;
 if(l.kind=='cyl')u=Math.hypot(x,y)-l.r;else{const a=Math.abs(x)-l.a,b=Math.abs(y)-l.b;u=Math.hypot(Math.max(a,0),Math.max(b,0))+Math.min(Math.max(a,b),0)}
 return Math.hypot(Math.max(u,0),Math.max(v,0))+Math.min(Math.max(u,v),0)}
const BURST=.7; // seconds a small motor is allowed to push at its stall torque
export const upright=(x,y,z,yaw=0)=>{const c=Math.cos(yaw),s=Math.sin(yaw);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,x,y,z,1])};
// inverse of a turn-and-shift matrix
export const inv=m=>{const o=new Float32Array(16);for(let i=0;i<3;i++){for(let j=0;j<3;j++)o[j*4+i]=m[i*4+j];o[12+i]=-(m[i*4]*m[12]+m[i*4+1]*m[13]+m[i*4+2]*m[14])}o[15]=1;return o};
function lathe(pts,n=48){const v=[];for(let i=1;i<pts.length;i++){const[a,p]=pts[i-1],[b,q]=pts[i],k=Math.hypot(q-p,b-a)||1,nr=(q-p)/k,nz=(a-b)/k;for(let j=0;j<n;j++){const P=(t,r,z)=>{const c=Math.cos(t),s=Math.sin(t);return[r*c,r*s,z,nr*c,nr*s,nz]},t=j*2*Math.PI/n,u=(j+1)*2*Math.PI/n;v.push(...P(t,a,p),...P(u,a,p),...P(u,b,q),...P(t,a,p),...P(u,b,q),...P(t,b,q))}}return v}
function brick(x,y,z0,z1){const v=[];for(let k=0;k<3;k++)for(const s of[-1,1]){const h=[x,y,(z1-z0)/2],a=(k+1)%3,b=(k+2)%3,P=(i,j)=>{const p=[0,0,0],n=[0,0,0];p[k]=s*h[k];p[a]=i*h[a];p[b]=j*h[b];p[2]+=(z0+z1)/2;n[k]=s;return[...p,...n]};v.push(...P(-1,-1),...P(1,-1),...P(1,1),...P(-1,-1),...P(1,1),...P(-1,1))}return v}
function meshes(l){const mm=p=>p.map(([r,z])=>[r/1e3,z/1e3]);if(l.kind=='cyl')return l.parts.map(([c,...p])=>[C[c],lathe(mm(p)),c=='steel'?1:0]);
 if(l.kind=='ball')return[[C.orange,lathe([...Array(25).keys()].map(i=>[l.r*Math.sin(i*Math.PI/24),l.r-l.r*Math.cos(i*Math.PI/24)])),0]];
 if(l.kind=='bucket'){const move=(v,f)=>{const o=[];for(let i=0;i<v.length;i+=6)o.push(...f(v.slice(i,i+3),1),...f(v.slice(i+3,i+6),0));return o},b=l.barR,h=l.half,wire=s=>move(lathe([[.0012,l.rim-.006],[.0012,l.bar]],12),([x,y,z],k)=>[x,y+k*s*l.wire,z]);
  return[[C.blue,lathe([[0,0],[.042,0],[.044,.002],[.049,l.rim-.003],[.05,l.rim-.003],[.05,l.rim],[.0475,l.rim],[.047,l.rim-.008]]),0],[C.card,lathe([[.0472,l.rim-.009],[.02,l.rim-.006],[0,l.rim-.005]]),0],[C.steel,[...wire(1),...wire(-1)],1],[C.black,move(lathe([[0,-h],[b-.001,-h],[b,.001-h],[b,h-.001],[b-.001,h],[0,h]]),([x,y,z],k)=>[x,z,k*l.bar-y]),0]]}
 return[[C.card,brick(l.a,l.b,0,l.h),0],[C.tape,brick(l.a+.0002,.005,-.0002,l.h+.0002),0]]}
// Menu and state shared by both pages. spots = [start, other], each [x, y, turn of a box in radians]. actions: pick, place (other ring), here (straight down), both, clear.
export function loadMenu({box,arm,gl,spots,actions}){
 const S={load:null,m:null,held:false,rel:null,v:0,yaw:0,spots,msg:''},vao=d=>{const v=gl.createVertexArray();gl.bindVertexArray(v);gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(d),gl.STATIC_DRAW);for(const i of[0,1]){gl.enableVertexAttribArray(i);gl.vertexAttribPointer(i,3,gl.FLOAT,false,24,i*12)}return{v,n:d.length/6}};
 for(const l of LOADS[arm])l.draw=meshes(l).map(([c,d,metal])=>({...vao(d),c,metal}));
 const ring=vao(lathe([[.036,0],[.036,.0012],[.032,.0012],[.032,0]],64));
 box.innerHTML='<label for=load>Load</label> <select id=load></select> <button data-a=both>Pick and drop</button><button data-a=pick>Pick up</button><div id=linfo role=status></div><div id=drop role=group aria-label="Drop the load" hidden><b></b><button data-a=place></button><button data-a=here>Drop here</button></div>';
 const sel=box.querySelector('select'),info=box.querySelector('#linfo'),drop=box.querySelector('#drop'),B=[...box.querySelectorAll('button')];
 sel.add(new Option('No load',''));LOADS[arm].forEach((l,i)=>sel.add(new Option(`${l.name} (${l.kg*1000} g)`,i)));
 const pts=()=>S.load?.spots||spots; // a load may stand on rings of its own
 S.put=(x,y,z=0,yaw=0)=>{S.m=upright(x,y,z,yaw);S.held=false;S.v=0};
 S.choose=i=>{actions.clear();S.aim=null;S.msg='';S.lost=null;S.slipping=false;S.load=i===''?null:LOADS[arm][i];sel.value=i;S.held=false;S.from=null;if(S.load)S.put(pts()[0][0],pts()[0][1],0,pts()[0][2]||0);S.show(false)};
 S.hold=hand=>{S.time=0;S.slipping=S.landed=false;S.rel=mul(inv(hand),S.m);S.held=true;S.v=0;S.msg=''};
 // power = {use, peak}: grip force the motor keeps up / gives for a moment, divided by the force this load needs.
 // Below 1 the load slides down through the grip, held back only by what friction is left. Returns true while it slides.
 S.slip=(hand,power,dt)=>{if(!S.held||!power)return false;if(power.use>=1){S.slipping=false;S.v=0;return false}if(S.m[14]>.002)S.time+=dt;if(power.peak>=1&&S.time<BURST)return false;
  const was=S.z??S.m[14];S.v+=9.81*(1-Math.min(1,power.use))*dt;const z=Math.min(S.m[14],Math.max(0,was-S.v*dt));if(z<=0)S.v=0;S.landed=z<=0&&S.time>0;S.m[14]=z;S.rel=mul(inv(hand),S.m);S.slipping=true;return true};
 S.follow=hand=>{if(S.held){S.z=S.m[14];S.m=mul(hand,S.rel)}};
 // let go: it falls straight down and lands standing up
 S.drop=()=>{const m=S.m;S.put(m[12],m[13],Math.max(0,m[14]),Math.atan2(m[1],m[0]))};
 S.fall=dt=>{if(!S.load||S.held||S.m[14]<=0)return;S.v+=9.81*dt;S.m[14]=Math.max(0,S.m[14]-S.v*dt)};
 // the ring farther from where the load is now
 S.other=()=>{const d=p=>Math.hypot(S.m[12]-p[0],S.m[13]-p[1]);return S.from&&S.held?(S.from==pts()[0]?pts()[1]:pts()[0]):d(pts()[0])<d(pts()[1])?pts()[1]:pts()[0]};
 S.rings=()=>pts();
 S.near=()=>{const d=p=>Math.hypot(S.m[12]-p[0],S.m[13]-p[1]);return d(pts()[0])<d(pts()[1])?pts()[0]:pts()[1]};
 S.draw=(set)=>{if(!S.load)return;if(S.aim){const m=upright(S.aim[0],S.aim[1],.0006);for(let i=0;i<8;i++)m[i]*=.5;set(m,C.orange,0);gl.bindVertexArray(ring.v);gl.drawArrays(gl.TRIANGLES,0,ring.n)}for(const[p,c]of[[pts()[0],C.blue],[pts()[1],C.green]]){set(upright(p[0],p[1],0),c,0);gl.bindVertexArray(ring.v);gl.drawArrays(gl.TRIANGLES,0,ring.n)}for(const d of S.load.draw){set(S.m,d.c,d.metal);gl.bindVertexArray(d.v);gl.drawArrays(gl.TRIANGLES,0,d.n)}};
 let shown='';S.show=busy=>{const l=S.load;B[0].disabled=!l||busy||S.held;B[1].disabled=!l||busy||S.held;
  // the drop choices appear only once the load is held and the grip is strong enough to keep it
  const ready=!!l&&S.held&&!busy&&!S.slipping&&(window.T?.power(l)?.use??1)>=1;if(drop.hidden==ready){drop.hidden=!ready;if(ready){drop.firstChild.textContent=`Gripped: ${l.name.split(',')[0]}. Where should it go?`;B[2].textContent=`Drop at the ${S.other()==pts()[0]?'blue':'green'} ring`}}
  const n=l&&l.kg*9.81,t=l?`${S.slipping&&S.held?'Slipping':S.held?'Holding':'On the floor'}: ${l.name}, ${l.size}. Weight ${n.toFixed(n<.1?3:2)} N.${S.msg||l.note?' '+(S.msg||l.note):''}`:'Choose a load. It appears on the blue ring.';if(t!=shown)info.textContent=shown=t};
 sel.onchange=()=>S.choose(sel.value);for(const b of B)b.onclick=()=>{S.msg='';actions[b.dataset.a]()};return S}
export const mul=(a,b)=>{const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)o[j*4+i]+=a[k*4+i]*b[j*4+k];return o};
// Camera control while a load is chosen, the same for both arms and both modes. The arm moves exactly as it does without a load.
// Closing the hand near the load picks it up, opening it puts the load down; the arm does the lining up for these two by itself.
// at() -> where the hand is over the floor; diff(from, to) -> [right, forward] in metres; move(reading, close) follows the user;
// pick/place do the rest; busy() while they work; near(mode) -> how close the hand must be, in metres.
const SNAP=.07;
export function handLoad({L,at,diff,move,pick,place,busy,near=()=>SNAP}){
 let load=null,closed=false,armed=false,grip=false,t0=0,doing='',was=null;
 const steer=(d,now=performance.now())=>{
  if(L.load!==load){load=L.load;closed=armed=grip=false;t0=0;was=null}
  const five=load.kind=='bucket',h=d.hand,name=load.name.split(',')[0].replace(/^[A-Z](?=[a-z])/,c=>c.toLowerCase()),close=five?'Make a fist':'Pinch or make a fist';
  if(h){const b=(h.bends[1]+h.bends[2]+h.bends[3]+h.bends[4])/4,c=b>(closed?.4:.6)||!five&&h.pinch; // a short flicker is ignored
   if(c==closed)t0=0;else if(!t0)t0=now;else if(now-t0>(c?150:400)){closed=c;t0=0}}
  if(!closed)armed=true;
  if(busy()){L.aim=null;return doing||'The arm is moving. Keep your hand in the picture.'}
  doing='';const p=at(),reach=near(d.mode),zone=q=>Math.hypot(p[0]-q[0],p[1]-q[1])<reach+(was&&Math.hypot(was[0]-q[0],was[1]-q[1])<.005?.025:0); // a little wider to leave than to enter
  const here=[L.m[12],L.m[13]],spot=L.held?L.rings().find(zone):zone(here)&&here;was=spot||null;
  if(!L.held){grip=false;
   if(closed&&armed&&spot){armed=false;grip=true;L.aim=null;L.msg='';doing=`Picking up the ${name}. Keep your hand closed.`;pick();return doing}
   if(!move(d,closed&&!spot))return'';L.aim=spot?[...spot]:p;const slipped=/^It (slipped|fell)/.test(L.msg)?L.msg+' ':'';
   if(closed&&!armed)return slipped+'Open your hand first.';
   if(spot)return slipped+`Near the ${name}. ${close} to pick it up.`;
   const[r,f]=diff(p,here),w=[];if(Math.abs(r)>.03)w.push(r>0?'right':'left');if(Math.abs(f)>.03)w.push(f>0?'forward':'back');return slipped+`Move your hand ${w.join(' and ')} to reach the ${name}.`}
  if(closed)grip=true;
  if(grip&&!closed){grip=false;L.aim=null;L.msg='';doing=`Putting the ${name} down.`;place(spot?[...spot]:p);return doing}
  if(!move(d,false))return'';L.aim=spot?[...spot]:p;
  return!grip?(L.msg?L.msg+' ':'')+'Close your hand, then open it where you want to drop the load.':spot?`Near the ${spot==L.rings()[0]?'blue':'green'} ring. Open your hand to drop it.`:'Holding it. Move to a ring, or open your hand to put it down here.'};
 steer.reset=()=>{load=null};return steer}
