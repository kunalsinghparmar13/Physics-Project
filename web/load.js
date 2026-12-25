// Example loads for both arms: shapes, sizes, the Load menu and the falling. Lengths in metres, mass in kilograms.
// Each load stands on the floor or lies on a low stand; its origin is the middle of its bottom.
const C={white:[.85,.86,.88],orange:[.85,.25,.03],black:[.03,.03,.035],gold:[.72,.42,.06],steel:[.55,.57,.6],card:[.55,.33,.15],tape:[.75,.6,.38],glass:[.35,.6,.68],red:[.7,.04,.04],blue:[.04,.16,.6],green:[.05,.45,.15],wood:[.62,.4,.2],water:[.12,.42,.62],wax:[.85,.78,.6],nut:[.3,.32,.35]};
const cyl=(name,d,h,g,parts)=>({name,kind:'cyl',r:d/2e3,h:h/1e3,kg:g/1e3,parts,size:`${d} mm wide, ${h} mm tall`});
const box=(name,w,h,g,c,band)=>({name,kind:'box',a:w/2e3,b:w/2e3,h:h/1e3,kg:g/1e3,c,band,size:`${w} x ${w} mm, ${h} mm tall`});
// lying down: the length runs along y and the grip closes along x. The grippers cannot reach low enough for a thin load on the
// floor, so stand = height of the stand it lies on. grip and twist: where and how far turned the five-finger hand takes it.
const lying=(name,d,len,g,parts,stand,o)=>({name:name+', lying down',kind:'cyl',lie:1,r:d/2e3,b:len/2e3,h:d/1e3,kg:g/1e3,parts,stand:stand/1e3,size:`${d} mm wide, ${len} mm long`,...o});
const flat=(name,w,len,h,g,c,stand,o)=>({name:name+', lying down',kind:'box',lie:1,a:w/2e3,b:len/2e3,h:h/1e3,kg:g/1e3,c,stand:stand/1e3,size:`${w} mm wide, ${len} mm long, ${h} mm tall`,...o});
const ball=(name,d,g,c)=>({name,kind:'ball',r:d/2e3,h:d/1e3,kg:g/1e3,c,size:`${d} mm wide`});
// four fingers hook under the handle and the thumb closes it from the front; it stands nearer, because the hand must be upright
const bucket=(what,g,fill,c,nuts)=>({name:`Bucket of ${what}, all five fingers`,kind:'bucket',r:.052,h:.164,rim:.062,bar:.15,barR:.014,half:.054,wire:.0515,kg:g/1e3,fill,c,nuts,spots:[-25,35].map(a=>a*Math.PI/180).map(a=>[.4*Math.cos(a),.4*Math.sin(a),a]),size:'104 mm wide, 164 mm tall',note:'Pick it up, then open any one finger with its slider and it falls.'});
// parts of a round load: [colour, [radius mm, height mm], ...], from bottom to top
export const LOADS={
 scara:[
  cyl('Medicine bottle',45,80,120,[['orange',[0,0],[21,0],[22.5,2],[22.5,56],[17,62]],['white',[19,62],[19,79],[18,80],[0,80]]]),
  cyl('D battery',34.2,61.5,140,[['black',[0,0],[17.1,0],[17.1,42]],['gold',[17.1,42],[17.1,59.5],[5,59.5],[5,61.5],[0,61.5]]]),
  cyl('Steel cylinder',30,70,388,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  cyl('Test tube',16,80,20,[['glass',[0,0],[6,0],[8,3],[8,64]],['red',[8,64],[8,79],[7,80],[0,80]]]),
  box('Small cardboard box',40,60,50,'card','tape'),
  cyl('Glue stick',30,80,40,[['white',[0,0],[14,0],[15,1],[15,52]],['green',[15,52],[15,79],[14,80],[0,80]]]),
  box('Wooden block',40,70,73,'wood'),
  cyl('Candle',40,70,80,[['wax',[0,0],[19,0],[20,1],[20,69],[19,70],[0,70]]]),
  cyl('Tin of paint',48,70,200,[['steel',[0,0],[24,0],[24,6]],['red',[24,6],[24,62]],['steel',[24,62],[24,70],[21,70],[20,68],[0,68]]]),
  lying('Plastic pipe',32,100,45,[['white',[13,0],[16,0],[16,100],[13,100],[13,0]]],34),
  lying('Juice bottle',45,110,90,[['orange',[0,0],[21,0],[22.5,2],[22.5,78],[13,92]],['green',[14,92],[14,109],[13,110],[0,110]]],34),
  lying('D battery',34.2,61.5,140,[['black',[0,0],[17.1,0],[17.1,42]],['gold',[17.1,42],[17.1,59.5],[5,59.5],[5,61.5],[0,61.5]]],34),
  flat('Wooden block',40,100,60,156,'wood',0)],
 arm:[
  cyl('Small medicine bottle',30,70,45,[['orange',[0,0],[14,0],[15,1.5],[15,50],[11,55]],['white',[12.5,55],[12.5,69],[11.5,70],[0,70]]]),
  cyl('AA battery',14.5,50.5,23,[['black',[0,0],[7.25,0],[7.25,34]],['gold',[7.25,34],[7.25,49],[2.7,49],[2.7,50.5],[0,50.5]]]),
  cyl('Marker pen',16,90,15,[['white',[0,0],[8,0],[8,55]],['blue',[8,55],[8,86],[6,90],[0,90]]]),
  cyl('Aluminium cylinder',30,70,134,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  cyl('Steel cylinder',30,70,388,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]]),
  ball('Table tennis ball',40,2.7,'orange'),
  box('Small cardboard box',30,60,30,'card','tape'),
  bucket('sand',600,'card','blue'),
  ball('Golf ball',42.7,46,'white'),
  cyl('Glue stick',25,80,30,[['white',[0,0],[11.5,0],[12.5,1],[12.5,52]],['green',[12.5,52],[12.5,79],[11.5,80],[0,80]]]),
  box('Wooden block',30,60,35,'wood'),
  cyl('Small juice bottle',34,75,70,[['orange',[0,0],[16,0],[17,1.5],[17,54],[11,62]],['green',[12.5,62],[12.5,74],[11.5,75],[0,75]]]),
  bucket('water',400,'water','red'),
  bucket('steel nuts',1000,'black','green',1),
  lying('Marker pen',16,90,15,[['white',[0,0],[8,0],[8,55]],['blue',[8,55],[8,86],[6,90],[0,90]]],20,{grip:[170,30],twist:-23}),
  lying('AA battery',14.5,50.5,23,[['black',[0,0],[7.25,0],[7.25,34]],['gold',[7.25,34],[7.25,49],[2.7,49],[2.7,50.5],[0,50.5]]],20,{grip:[170,30],twist:-18}),
  lying('Small medicine bottle',30,70,45,[['orange',[0,0],[14,0],[15,1.5],[15,50],[11,55]],['white',[12.5,55],[12.5,69],[11.5,70],[0,70]]],12,{grip:[170,30],twist:-20}),
  flat('Wooden block',25,70,30,34,'wood',10,{grip:[170,30],twist:-23}),
  lying('Aluminium cylinder',30,70,134,[['steel',[0,0],[14,0],[15,1],[15,69],[14,70],[0,70]]],12,{grip:[170,30],twist:-20})]};
// distance from a point to the load's surface, in the load's own frame; negative inside
export function dist(l,x,y,z){if(l.kind=='bucket'){const cap=(u,v)=>Math.hypot(Math.max(u,0),Math.max(v,0))+Math.min(Math.max(u,v),0),q=Math.abs(y);
  return Math.min(cap(Math.hypot(x,z-l.bar)-l.barR,q-l.half),cap(Math.hypot(x,y)-.05,Math.abs(z-l.rim/2)-l.rim/2),cap(Math.hypot(x,q-l.wire)-.0012,Math.abs(z-(l.rim+l.bar)/2)-(l.bar-l.rim)/2-.006))}
 if(l.kind=='ball')return Math.hypot(x,y,z-l.r)-l.r;if(l.lie&&l.kind=='cyl'){const u=Math.hypot(x,z-l.r)-l.r,v=Math.abs(y)-l.b;return Math.hypot(Math.max(u,0),Math.max(v,0))+Math.min(Math.max(u,v),0)}const v=Math.abs(z-l.h/2)-l.h/2;let u;
 if(l.kind=='cyl')u=Math.hypot(x,y)-l.r;else{const a=Math.abs(x)-l.a,b=Math.abs(y)-l.b;u=Math.hypot(Math.max(a,0),Math.max(b,0))+Math.min(Math.max(a,b),0)}
 return Math.hypot(Math.max(u,0),Math.max(v,0))+Math.min(Math.max(u,v),0)}
const BURST=.7; // seconds a small motor is allowed to push at its stall torque
export const upright=(x,y,z,yaw=0)=>{const c=Math.cos(yaw),s=Math.sin(yaw);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,x,y,z,1])};
// inverse of a turn-and-shift matrix
export const inv=m=>{const o=new Float32Array(16);for(let i=0;i<3;i++){for(let j=0;j<3;j++)o[j*4+i]=m[i*4+j];o[12+i]=-(m[i*4]*m[12]+m[i*4+1]*m[13]+m[i*4+2]*m[14])}o[15]=1;return o};
function lathe(pts,n=48){const v=[];for(let i=1;i<pts.length;i++){const[a,p]=pts[i-1],[b,q]=pts[i],k=Math.hypot(q-p,b-a)||1,nr=(q-p)/k,nz=(a-b)/k;for(let j=0;j<n;j++){const P=(t,r,z)=>{const c=Math.cos(t),s=Math.sin(t);return[r*c,r*s,z,nr*c,nr*s,nz]},t=j*2*Math.PI/n,u=(j+1)*2*Math.PI/n;v.push(...P(t,a,p),...P(u,a,p),...P(u,b,q),...P(t,a,p),...P(u,b,q),...P(t,b,q))}}return v}
function brick(x,y,z0,z1){const v=[];for(let k=0;k<3;k++)for(const s of[-1,1]){const h=[x,y,(z1-z0)/2],a=(k+1)%3,b=(k+2)%3,P=(i,j)=>{const p=[0,0,0],n=[0,0,0];p[k]=s*h[k];p[a]=i*h[a];p[b]=j*h[b];p[2]+=(z0+z1)/2;n[k]=s;return[...p,...n]};v.push(...P(-1,-1),...P(1,-1),...P(1,1),...P(-1,-1),...P(1,1),...P(-1,1))}return v}
// f changes each point (k = 1) and each direction (k = 0)
const move=(v,f)=>{const o=[];for(let i=0;i<v.length;i+=6)o.push(...f(v.slice(i,i+3),1),...f(v.slice(i+3,i+6),0));return o};
// stand: a base with two posts; small cheeks stop a round load from rolling
function standMesh(l){const w=l.r?l.r*.75:l.a*.8,at=(x,y,z0,z1,dx,dy)=>move(brick(x,y,z0,z1),([a,b,c],k)=>[a+k*dx,b+k*dy,c]),v=at(w,l.b*.75,0,.003,0,0);
 for(const s of[-1,1]){v.push(...at(w,.003,.003,l.stand,0,s*l.b*.6));if(l.r)for(const t of[-1,1])v.push(...at(l.r*.075,.003,l.stand,l.stand+l.r*.2,t*l.r*.675,s*l.b*.6))}return v}
function meshes(l){const mm=p=>p.map(([r,z])=>[r/1e3,z/1e3]);if(l.kind=='cyl')return l.parts.map(([c,...p])=>[C[c],l.lie?move(lathe(mm(p)),([x,y,z],k)=>[x,z-k*l.b,k*l.r-y]):lathe(mm(p)),c=='steel'?1:0]);
 if(l.kind=='ball')return[[C[l.c],lathe([...Array(25).keys()].map(i=>[l.r*Math.sin(i*Math.PI/24),l.r-l.r*Math.cos(i*Math.PI/24)])),0]];
 if(l.kind=='bucket'){const b=l.barR,h=l.half,nuts=l.nuts?[...Array(26).keys()].flatMap(i=>{const q=.0082*Math.sqrt(i),t=i*2.4;return move(lathe([[.0035,0],[.0075,0],[.0075,.006],[.0035,.006],[.0035,0]],6),([x,y,z],k)=>{const c=Math.cos(t),s=Math.sin(t);return[x*c-y*s+k*q*Math.cos(t),x*s+y*c+k*q*Math.sin(t),z+k*(l.rim-.009+.002*(i%3))]})}):0,wire=s=>move(lathe([[.0012,l.rim-.006],[.0012,l.bar]],12),([x,y,z],k)=>[x,y+k*s*l.wire,z]);
  return[[C[l.c],lathe([[0,0],[.042,0],[.044,.002],[.049,l.rim-.003],[.05,l.rim-.003],[.05,l.rim],[.0475,l.rim],[.047,l.rim-.008]]),0],[C[l.fill],lathe(l.fill=='water'?[[.0472,l.rim-.008],[0,l.rim-.008]]:[[.0472,l.rim-.009],[.02,l.rim-.006],[0,l.rim-.005]]),0],...l.nuts?[[C.nut,nuts,0]]:[],[C.steel,[...wire(1),...wire(-1)],1],[C.black,move(lathe([[0,-h],[b-.001,-h],[b,.001-h],[b,h-.001],[b-.001,h],[0,h]]),([x,y,z],k)=>[x,z,k*l.bar-y]),0]]}
 return[[C[l.c],brick(l.a,l.b,0,l.h),0],...l.band?[[C[l.band],brick(l.a+.0002,.005,-.0002,l.h+.0002),0]]:[]]}
// Menu and state shared by both pages. spots = [start, other], each [x, y, turn of a box in radians]. actions: pick, place (other ring), here (straight down), both, clear.
export function loadMenu({box,arm,gl,spots,actions}){
 const S={load:null,m:null,held:false,rel:null,v:0,yaw:0,spots,msg:''},vao=d=>{const v=gl.createVertexArray();gl.bindVertexArray(v);gl.bindBuffer(gl.ARRAY_BUFFER,gl.createBuffer());gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(d),gl.STATIC_DRAW);for(const i of[0,1]){gl.enableVertexAttribArray(i);gl.vertexAttribPointer(i,3,gl.FLOAT,false,24,i*12)}return{v,n:d.length/6}};
 for(const l of LOADS[arm])l.draw=meshes(l).map(([c,d,metal])=>({...vao(d),c,metal}));
 for(const l of LOADS[arm])if(l.stand)l.base=vao(standMesh(l));
 const ring=vao(lathe([[.036,0],[.036,.0012],[.032,.0012],[.032,0]],64));
 box.innerHTML='<label for=load>Load</label> <select id=load></select> <button data-a=both>Pick and drop</button><button data-a=pick>Pick up</button><div id=linfo role=status></div><div id=drop role=group aria-label="Drop the load" hidden><b></b><button data-a=place></button><button data-a=here>Drop here</button></div>';
 const sel=box.querySelector('select'),info=box.querySelector('#linfo'),drop=box.querySelector('#drop'),B=[...box.querySelectorAll('button')];
 sel.add(new Option('No load',''));LOADS[arm].forEach((l,i)=>sel.add(new Option(`${l.name} (${l.kg*1000} g)`,i)));
 const pts=()=>S.load?.spots||spots; // a load may stand on rings of its own
 S.put=(x,y,z=0,yaw=0)=>{S.m=upright(x,y,z,yaw);S.held=false;S.v=0};
 // height the load rests at: on its stand at a ring, otherwise the floor
 S.ground=()=>S.load?.stand&&pts().some(p=>Math.hypot(S.m[12]-p[0],S.m[13]-p[1])<.015)?S.load.stand:0;
 S.index=()=>LOADS[arm].indexOf(S.load);
 // sorting job: items = [load number, x, y, turn], slots = [x, y, colour]. One item at a time is S.load; the others wait in S.items
 S.items=null;S.slots=[];S.sorting=false;S.layout=(items,slots)=>{S.choose('');S.items=items.map(([i,x,y,t])=>({l:LOADS[arm][i],m:upright(x,y,0,t),i}));S.slots=slots;S.sorting=true};
 S.take=n=>{const o=S.items[n];S.load=o.l;S.m=o.m;S.held=false;S.v=0;S.lost=null;S.slipping=false;S.from=null;o.out=true};
 S.park=n=>{S.items[n].m=S.m;S.items[n].out=false;S.load=null};
 S.choose=i=>{actions.clear();S.items=null;S.slots=[];S.sorting=false;S.aim=null;S.msg='';S.lost=null;S.slipping=false;S.load=i===''?null:LOADS[arm][i];sel.value=i;S.held=false;S.from=null;S.lay=0;if(S.load)S.put(pts()[0][0],pts()[0][1],S.load.stand||0,pts()[0][2]||0);S.show(false)};
 S.hold=hand=>{S.time=0;S.slipping=S.landed=false;S.rel=mul(inv(hand),S.m);S.held=true;S.v=0;S.msg=''};
 // power = {use, peak}: grip force the motor keeps up / gives for a moment, divided by the force this load needs.
 // Below 1 the load slides down through the grip, held back only by what friction is left. Returns true while it slides.
 S.slip=(hand,power,dt)=>{if(!S.held||!power)return false;if(power.use>=1){S.slipping=false;S.v=0;return false}const g=S.ground();if(S.m[14]>g+.002)S.time+=dt;if(power.peak>=1&&S.time<BURST)return false;
  const was=S.z??S.m[14];S.v+=9.81*(1-Math.min(1,power.use))*dt;const z=Math.min(S.m[14],Math.max(g,was-S.v*dt));if(z<=g)S.v=0;S.landed=z<=g&&S.time>0;S.m[14]=z;S.rel=mul(inv(hand),S.m);S.slipping=true;return true};
 S.follow=hand=>{if(S.held){S.z=S.m[14];S.m=mul(hand,S.rel)}};
 // let go: it falls straight down and lands standing up
 S.drop=()=>{const m=S.m;S.put(m[12],m[13],Math.max(S.ground(),m[14]),Math.atan2(m[1],m[0]))};
 S.fall=dt=>{if(!S.load||S.held)return;const g=S.ground();
  // on the floor a lying load is too low to grip, so after a moment it goes back on the nearest stand
  if(S.load.stand&&!g&&S.m[14]<=0){S.lay+=dt;if(S.lay>1.5){const p=S.near();S.put(p[0],p[1],S.load.stand,p[2]||0);S.lay=0}return}
  S.lay=0;
  if(g&&S.m[14]<=g+1e-6){const p=S.near(),k=Math.min(1,dt*8),t=(p[2]||0)-Math.atan2(S.m[1],S.m[0]),yaw=Math.atan2(S.m[1],S.m[0])+(t-Math.PI*Math.round(t/Math.PI))*k; // settles into the stand
   if(Math.hypot(p[0]-S.m[12],p[1]-S.m[13])>1e-5||Math.abs(t)>1e-4)S.m=upright(S.m[12]+(p[0]-S.m[12])*k,S.m[13]+(p[1]-S.m[13])*k,g,yaw);return}
  if(S.m[14]<=g)return;S.v+=9.81*dt;S.m[14]=Math.max(g,S.m[14]-S.v*dt)};
 // the ring farther from where the load is now
 S.other=()=>{const d=p=>Math.hypot(S.m[12]-p[0],S.m[13]-p[1]);return S.from&&S.held?(S.from==pts()[0]?pts()[1]:pts()[0]):d(pts()[0])<d(pts()[1])?pts()[1]:pts()[0]};
 S.rings=()=>pts();
 S.near=()=>{const d=p=>Math.hypot(S.m[12]-p[0],S.m[13]-p[1]);return d(pts()[0])<d(pts()[1])?pts()[0]:pts()[1]};
 S.draw=(set)=>{const part=(l,m)=>{for(const d of l.draw){set(m,d.c,d.metal);gl.bindVertexArray(d.v);gl.drawArrays(gl.TRIANGLES,0,d.n)}};
  if(S.items){for(const[x,y,c]of S.slots){set(upright(x,y,0),C[c],0);gl.bindVertexArray(ring.v);gl.drawArrays(gl.TRIANGLES,0,ring.n)}for(const o of S.items)if(!o.out)part(o.l,o.m);if(S.load)part(S.load,S.m);return}
  if(!S.load)return;if(S.aim){const m=upright(S.aim[0],S.aim[1],.0006);for(let i=0;i<8;i++)m[i]*=.5;set(m,C.orange,0);gl.bindVertexArray(ring.v);gl.drawArrays(gl.TRIANGLES,0,ring.n)}for(const[p,c]of[[pts()[0],C.blue],[pts()[1],C.green]]){set(upright(p[0],p[1],0),c,0);gl.bindVertexArray(ring.v);gl.drawArrays(gl.TRIANGLES,0,ring.n)}if(S.load.base)for(const p of pts()){set(upright(p[0],p[1],0,p[2]||0),C.black,0);gl.bindVertexArray(S.load.base.v);gl.drawArrays(gl.TRIANGLES,0,S.load.base.n)}part(S.load,S.m)};
 let shown='';S.show=busy=>{const l=S.load;busy||=S.sorting;B[0].disabled=!l||busy||S.held;B[1].disabled=!l||busy||S.held;
  // the drop choices appear only once the load is held and the grip is strong enough to keep it
  const ready=!!l&&S.held&&!busy&&!S.slipping&&(window.T?.power(l)?.use??1)>=1;if(drop.hidden==ready){drop.hidden=!ready;if(ready){drop.firstChild.textContent=`Gripped: ${l.name.split(',')[0]}. Where should it go?`;B[3].hidden=!!l.stand;B[2].textContent=`Drop at the ${S.other()==pts()[0]?'blue':'green'} ring`}}
  const n=l&&l.kg*9.81,t=l?`${S.slipping&&S.held?'Slipping':S.held?'Holding':S.ground()?'On its stand':'On the floor'}: ${l.name}, ${l.size}. Weight ${n.toFixed(n<.1?3:2)} N.${S.msg||l.note?' '+(S.msg||l.note):''}`:S.sorting?S.msg:'Choose a load. It appears on the blue ring.';if(t!=shown)info.textContent=shown=t};
 sel.onchange=()=>S.choose(sel.value);for(const b of B)b.onclick=()=>{S.msg='';actions[b.dataset.a]()};return S}
export const mul=(a,b)=>{const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)o[j*4+i]+=a[k*4+i]*b[j*4+k];return o};
// Camera control while a load is chosen, the same for both arms and both modes. The user's hand does every step: go over the load,
// go down, close, lift, carry, open. Nothing moves by itself; the arm only eases sideways onto the load or a ring when it is close.
// follow(reading, shut, now) moves the arm and returns {c: how well it is over the load or ring, s: how far it is lowered (0 to 1), p: point
// over the floor, to: [right, forward] still to go in metres, ring}; busy() while a button does the work.
export const ease=(v,a,b)=>{const t=Math.max(0,Math.min(1,(v-a)/(b-a)));return t*t*(3-2*t)};
// The arm lines up with a load by itself, but must not cling to it: once the hand has moved `step` metres away from the
// closest point it had reached, the load is let go until the hand is right over it again or has left the area.
export function clinging(step,centre,edge){let least=9,free=false;return(gap,on,shut)=>{
 if(free&&(gap<centre||gap>edge)){free=false;least=9}
 if(!on||shut)least=9;else if(!free){least=Math.min(least,gap);if(gap>least+step)free=true}
 return free&&!shut}}
export function handLoad({L,follow,busy,lower}){
 let load=null,closed=false,armed=false,had=false,t0=0;
 const steer=(d,now=performance.now())=>{
  if(L.load!==load){load=L.load;closed=armed=had=false;t0=0}
  const five=load.kind=='bucket',h=d.hand,name=load.name.split(',')[0].replace(/^[A-Z](?=[a-z])/,c=>c.toLowerCase()),close=five?'Make a fist':'Pinch or make a fist';
  if(h){const b=(h.bends[1]+h.bends[2]+h.bends[3]+h.bends[4])/4,c=b>(closed?.4:.6)||!five&&h.pinch; // a short flicker is ignored
   if(c==closed)t0=0;else if(!t0)t0=now;else if(now-t0>(c?100:250)){closed=c;t0=0}}
  if(!closed)armed=true;else if(had&&!L.held)armed=false; // after a slip the hand must open first
  had=L.held;if(busy()){L.aim=null;return'The arm is moving. Keep your hand in the picture.'}
  const r=follow(d,closed&&armed,now);if(!r)return'';L.aim=r.p;const slipped=/^It (slipped|fell)/.test(L.msg)?L.msg+' ':'';
  if(L.held)return`Holding the ${name}. `+(r.s<.9?'Move it where you want, then '+lower(d.mode)+' to put it down.':r.ring?`It is on the ${r.ring} ring. Open your hand to let go.`:'Open your hand to let go here.');
  if(r.far)return slipped+'The load is out of reach. Choose it again in the Load menu to put it back.';
  if(closed&&!armed)return slipped+'Open your hand first.';
  if(r.c<.98){const w=[],[x,y]=r.to;if(Math.abs(x)>.03)w.push(x>0?'right':'left');if(Math.abs(y)>.03)w.push(y>0?'forward':'back');return slipped+`Move your hand ${w.join(' and ')||'a little closer'} to reach the ${name}.`}
  if(closed)return slipped+(r.s<.9?`Over the ${name}. Keep your hand closed and ${lower(d.mode)} to grip it.`:`Closing on the ${name}.`);
  return slipped+`Over the ${name}. `+(r.s<.9?(t=>t[0].toUpperCase()+t.slice(1))(lower(d.mode))+' to reach it.':close+' to grip it.')};
 steer.reset=()=>{load=null};return steer}
