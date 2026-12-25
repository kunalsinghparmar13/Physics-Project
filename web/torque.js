// Torque and grip force for both arms, from the weight of every part (cad/export_mass.py) and the pose on screen.
// SI units: kg, m, N, N m. The formulas and sources are explained in docs/torque_and_strength.md.
const G=9.81,MU=.5,SAFE=1.5;
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],add=(a,b,k=1)=>[a[0]+k*b[0],a[1]+k*b[1],a[2]+k*b[2]];
// give = torque the motor can use at the joint: motor torque x usable part x gear ratio x efficiency
export const MOTORS={
 scara:{speed:3,joints:[
  {node:'J1_Shoulder',axis:2,sign:1,name:'Shoulder',motor:'NEMA 23 x 56 stepper, 10:1 gearbox',give:1.3*.5*10*.9},
  {node:'J2_Elbow',axis:2,sign:1,name:'Elbow',motor:'NEMA 17 x 40 stepper, 20:1 gearbox',give:.39*.5*20*.8}],
  lift:{name:'Lift',motor:'NEMA 17 x 34 stepper, 8 mm per turn screw',give:.255*.5,lead:.008,eff:.5,acc:.5},
  grip:{name:'Gripper servo',motor:'Micro servo, 0.18 N·m at stall',give:.177*.5,peak:2}},
 arm:{speed:1,joints:[
  {node:'J1_Turn',axis:2,sign:1,name:'Base',motor:'80 mm gear motor, 36 N·m assumed',give:36},
  {node:'J2_Shoulder',axis:1,sign:1,name:'Shoulder',motor:'70 mm class joint motor, 36 N·m peak',give:36},
  {node:'J3_Elbow',axis:1,sign:1,name:'Elbow',motor:'70 mm class joint motor, 36 N·m peak',give:36},
  {node:'J4_Roll',axis:0,sign:1,name:'Forearm roll',motor:'42 mm gear motor, 4 N·m assumed',give:4},
  {node:'J5_Wrist',axis:1,sign:-1,name:'Wrist',motor:'40 mm gear motor, 4 N·m assumed',give:4}],
  grip:{name:'Finger motor',motor:'N20 gear motor, 0.39 N·m at stall',give:.392*.25,peak:4}}};
// Newton-Euler: torque at every joint for speeds v and accelerations a (rad/s, rad/s2). g = 0 leaves gravity out.
export function dynamics(js,lumps,W,v,a,g=G){
 const n=js.length,F=[];let w=[0,0,0],al=[0,0,0],ac=[0,0,g],p=[0,0,0];const J=js.map(j=>({o:[W[j.i][12],W[j.i][13],W[j.i][14]],u:[0,1,2].map(k=>W[j.i][j.axis*4+k]*j.sign)}));
 for(let k=0;k<n;k++){const{o,u}=J[k],r=add(o,p,-1);ac=add(add(ac,cross(al,r)),cross(w,cross(w,r)));p=o;al=add(add(al,u,a[k]),cross(w,u),v[k]);w=add(w,u,v[k]);
  for(const l of lumps)if(l.k==k){const m=W[l.i],x=[0,1,2].map(i=>m[i]*l.c[0]+m[4+i]*l.c[1]+m[8+i]*l.c[2]+m[12+i]),q=add(x,o,-1),f=add(add(ac,cross(al,q)),cross(w,cross(w,q))).map(e=>e*l.kg);
   const I=y=>{const b=[0,1,2].map(j=>m[j*4]*y[0]+m[j*4+1]*y[1]+m[j*4+2]*y[2]),t=l.I,c=[t[0]*b[0]+t[3]*b[1]+t[4]*b[2],t[3]*b[0]+t[1]*b[1]+t[5]*b[2],t[4]*b[0]+t[5]*b[1]+t[2]*b[2]];return[0,1,2].map(j=>m[j]*c[0]+m[4+j]*c[1]+m[8+j]*c[2])};
   F.push([k,x,f,add(I(al),cross(w,I(w)))])}}
 return J.map(({o,u},k)=>{let t=0;for(const[i,x,f,N]of F)if(i>=k)t+=dot(u,add(cross(add(x,o,-1),f),N));return t})}
// need at each joint: holding still, and the worst of speeding up together and moving at full speed
export function need(set,lumps,W,acc){const js=set.joints,n=js.length,z=js.map(()=>0),hold=dynamics(js,lumps,W,z,z),most=hold.map(Math.abs);
 for(let j=0;j<n;j++){const e=z.map((_,k)=>k==j?acc:0),t=dynamics(js,lumps,W,z,e,0);t.forEach((x,k)=>most[k]+=Math.abs(x))}
 for(const s of[1,-1]){const t=dynamics(js,lumps,W,js.map((_,k)=>set.speed*(k%2?s:1)),z);t.forEach((x,k)=>most[k]=Math.max(most[k],Math.abs(x)))}return{hold,most}}
// force each side must press with: the load must not slide down while it is lifted or swung
export const press=(kg,side)=>kg*Math.hypot(G+.5,side)/(2*MU);
export async function torquePanel({box,arm,nodes,pose,home,poses,hang,hook,hookForce,tip,gripForce,file,ways=()=>[]}){
 const set=MOTORS[arm],mass=await fetch(file).then(r=>r.json()),id=n=>nodes.findIndex(o=>o.name==n);for(const j of set.joints)j.i=id(j.node);
 const link=i=>{for(;i>=0;i=nodes[i].parent){const k=set.joints.findIndex(j=>j.i==i);if(k>=0)return k}return-1};
 const own=Object.entries(mass).map(([n,m])=>({i:id(n),k:link(id(n)),kg:m.kg,c:m.c,I:m.I})).filter(l=>l.k>=0),last=set.joints.length-1;
 // everything past the last joint except the load moves as one piece, so weigh it once: far fewer sums per pose
 const W0=pose(home),L0=W0[set.joints[last].i],loc=m=>{const x=[0,1,2].map(i=>m.w[i]*m.c[0]+m.w[4+i]*m.c[1]+m.w[8+i]*m.c[2]+m.w[12+i]-L0[12+i]);return[0,1,2].map(j=>L0[j*4]*x[0]+L0[j*4+1]*x[1]+L0[j*4+2]*x[2])};
 const small=own.filter(l=>l.k==last&&l.kg<.02),lumps=own.filter(l=>!small.includes(l));
 if(small.length){const kg=small.reduce((s,l)=>s+l.kg,0),c=[0,0,0];for(const l of small){const p=loc({...l,w:W0[l.i]});for(const j of[0,1,2])c[j]+=l.kg*p[j]/kg}lumps.push({i:set.joints[last].i,k:last,kg,c,I:[0,0,0,0,0,0]})}
 const end=loc({w:tip(W0),c:[0,0,0]}),low=hook&&loc({w:W0[id('Palm')],c:hook}),hooked=l=>l?.kind=='bucket',loadLump=(kg,l)=>({i:set.joints[last].i,k:last,kg,c:hooked(l)?low:end,I:[0,0,0,0,0,0]}),quill=own.filter(l=>nodes[l.i].name=='J3_Quill'||/^Grip/.test(nodes[l.i].name)).reduce((s,l)=>s+l.kg,0);
 box.innerHTML=`<details open><summary>Torque: can the motors do it?</summary><label for=acc>How quickly it speeds up</label> <input id=acc type=range min=1 max=10 step=.5 value=3><output for=acc></output><div class=wide><table><thead><tr><th>Motor<th>Result<th>Needs now<th>Worst case<th>Can give</thead><tbody></tbody></table></div><p id=tsay role=status></p><p class=note>All torques are in N·m. Worst case is the hardest pose, with the chosen load. The number beside the result is the margin: what the motor can give divided by the worst case. ${SAFE} or more is OK. Moving at full speed also counts, so the first slider may not change every result. If the gripper or finger motor has a margin below 1, the load slips and drops. If another motor has little torque left, that joint moves slower; if it cannot hold the weight, the arm sinks. Motor torque shows what weaker or stronger motors would do; stronger ones would be bigger and heavier, which is not counted. Motor sizes come from the model. Ratings are from similar catalogue motors, or assumed where it says so.</p></details>`;
 // this slider sits with the Load menu, because it decides what can be picked up
 const bar=document.createElement('div');bar.id='power';bar.innerHTML='<label for=boost>Motor torque</label> <input id=boost type=range min=.1 max=8 step=.1 value=1> <output for=boost></output><div id=needs role=status></div>';document.getElementById('loads').append(bar);
 // shown right under the picture when a load was dropped: why, the torque it needs, and a button that sets the slider
 const fail=document.createElement('div'),why=document.createElement('span'),fix=document.createElement('button');fail.id='fail';fail.hidden=true;fail.setAttribute('role','alert');fail.append(why,fix);document.getElementById('stage').after(fail);let want=1;fix.onclick=()=>{X.value=want;X.oninput()};
 const S=box.querySelector('#acc'),O=box.querySelector('output[for=acc]'),B=box.querySelector('tbody'),say=box.querySelector('#tsay'),X=bar.querySelector('#boost'),XO=bar.querySelector('output'),N=bar.querySelector('#needs'),memo={};
 // live numbers on the picture of the robot arm: a bar for what each motor needs now, out of what it can give
 let live=()=>{};
 if(arm=='arm'){const P=document.createElement('div');P.id='live';P.innerHTML='<b>Torque to hold this pose</b><small>needs / can give, in N·m</small>';document.getElementById('stage').append(P);
  const L=[...set.joints,set.grip].map(j=>{const d=document.createElement('div');d.innerHTML=`<span>${j.name}</span><span></span><i><i></i></i>`;P.append(d);return{j,d,n:d.children[1],b:d.querySelector('i i')}}),f=v=>v<.995?v.toFixed(2):v.toFixed(1);
  live=R=>{for(const l of L){const now=R.find(r=>r.name==l.j.name).now,u=now/l.j.give;l.n.textContent=`${f(now)} / ${f(l.j.give)}${u>1?' too weak':''}`;l.b.style.width=Math.min(100,u*100)+'%';l.d.className=u>1?'bad':u>1/SAFE?'low':''}}}
 // the slider makes every motor stronger or weaker by the same factor
 const all=[...set.joints,set.lift,set.grip].filter(Boolean),base=all.map(j=>j.give);
 X.oninput=()=>{const k=+X.value;all.forEach((j,i)=>{j.give=base[i]*k;rows[i].c[4].textContent=j.give.toFixed(2)});XO.value=`${k==1?'as designed':k.toFixed(1)+' times'} (${set.grip.name.toLowerCase()} ${set.grip.give.toFixed(3)} N·m)`;at=0};
 const rows=[...set.joints,set.lift,set.grip].filter(Boolean).map(j=>{const r=B.insertRow();r.innerHTML=`<th scope=row>${j.name}<small>${j.motor}</small><td><td><td><td>${j.give.toFixed(2)}`;return{j,c:r.cells}});
 function worst(kg,acc,load){return memo[kg+'/'+acc+hooked(load)]??=(()=>{const l=kg?[...lumps,loadLump(kg,load)]:lumps,w=set.joints.map(()=>0);for(const q of hooked(load)?hang:poses)need(set,l,pose(q),acc).most.forEach((t,k)=>w[k]=Math.max(w[k],t));return w})()}
 // lift: weight on the screw; grip: motor torque for the pressing force
 const lift=(kg,a)=>(quill+kg)*(G+a)*set.lift.lead/(2*Math.PI*set.lift.eff);
 // torque for one gripper or finger motor: pressing from the side, or n fingers hooked under a handle
 const each=(l,side,n=4)=>hooked(l)?hookForce(l.kg*Math.hypot(G+.5,side)/n):gripForce(press(l.kg,side));
 function result(load,held,W,acc){const kg=load?load.kg:0,now=need(set,held?[...lumps,loadLump(kg,load)]:lumps,W,acc),w=worst(kg,acc,load),reach=arm=='scara'?.5:.62,motor=side=>kg?each(load,side):0;
  return rows.map(({j},i)=>{const s=i<set.joints.length?{now:Math.abs(now.hold[i]),worst:w[i]}:j==set.lift?{now:lift(held?kg:0,0),worst:lift(kg,j.acc)}:{now:held?motor(0):0,worst:motor(acc*reach)};return{name:j.name,give:j.give,margin:s.worst>1e-9?j.give/s.worst:null,...s}})}
 let shown='',at=0;
 // Weak motors. f = share of the normal speed a joint still reaches against its load: the torque left after holding, divided by the
 // torque needed to move normally. sink = rad/s a joint gives way when its motor cannot even hold: extra torque / inertia x 0.25 s of
 // gearbox friction, at most 1.2 rad/s.
 const own1=set.joints.map(()=>0),held1=(l,held)=>held&&l?[...lumps,loadLump(l.kg,l)]:lumps;
 const drive=(W,l,held)=>{const p=held1(l,held),{hold,most}=need(set,p,W,+S.value);return set.joints.map((j,k)=>{const h=Math.abs(hold[k]),left=j.give-h,more=most[k]-h;let sink=0;
  if(left<0){const M=Math.abs(dynamics(set.joints,p,W,own1,own1.map((_,i)=>i==k?1:0),0)[k]);sink=-Math.sign(hold[k])*Math.min(1.2,-left/M*.25)}return{name:j.name,hold:hold[k],give:j.give,f:left>=more?1:Math.max(0,left/more),sink}})};
 const liftDrive=kg=>{const h=lift(kg,0),left=set.lift.give-h,more=lift(kg,set.lift.acc)-h;return{name:'Lift',hold:h,give:set.lift.give,f:left>=more?1:Math.max(0,left/more),sink:left<0?.03:0}};
 // live load of every motor in per cent: holding, moving and speeding up. Speed and acceleration are read from the picture, so they
 // are smoothed and kept within what the table assumes.
 let q0=null,v0=null;const cap=(x,m)=>Math.max(-m,Math.min(m,x));
 const use=(W,q,dt,l,held)=>{const r=q.map(a=>a*Math.PI/180);if(!q0||dt<=0){q0=r;v0=r.map(()=>0);if(dt<=0)return set.joints.map(()=>0)}const e=1-Math.exp(-dt/.25),v=v0.map((o,i)=>o+((r[i]-q0[i])/dt-o)*e),a=v.map((x,i)=>cap((x-v0[i])/dt,+S.value));q0=r;v0=v;
  const t=dynamics(set.joints,held1(l,held),W,v.map(x=>cap(x,set.speed)),a),o=set.joints.map((j,k)=>Math.abs(t[k])/j.give*100);if(set.lift)o.push(lift(held?l.kg:0,0)/set.lift.give*100);o.push(held&&l?each(l,0)/set.grip.give*100:0);return o};
 // lowest Motor torque with which the joints (or the lift) can carry this load through a pick and drop, with 10% to spare
 const carry={},carries=l=>{const n=l.name+l.kg;return carry[n]??=Math.max(set.lift?lift(l.kg,0)/base[set.joints.length]*1.1:0,...ways(l).map(q=>{const h=dynamics(set.joints,held1(l,true),pose(q),own1,own1);return Math.max(...h.map((t,k)=>Math.abs(t)/base[k]))*1.1}))};
 // the same margin as the table: 1 means the motor can only just hold the load
 const power=(l,n=4)=>{const m=n?set.grip.give/each(l,+S.value*(arm=='scara'?.5:.62),n):0;return{use:m,peak:m*set.grip.peak}};
 X.oninput();
 return{drive,liftDrive,use,carries,power,result,worst,need:(W,acc,kg=0)=>need(set,kg?[...lumps,loadLump(kg)]:lumps,W,acc),lumps,own,set,end,show(load,held,W,aim){const t=performance.now();if(t-at<200)return;at=t;
  const k=load?Math.max(.1,Math.ceil(Math.max(+X.value/power(load).use,carries(load))*10-1e-6)/10):0,n=!load?'':+X.value>=k?'Strong enough to pick up this load.':`Too weak for this load. Move the slider to ${k.toFixed(1)} or more.`;if(N.textContent!=n){N.textContent=n;N.className=n[0]=='T'?'bad':'ok'}
  // a motor that cannot hold the arm where it should be: say so and offer the torque it needs
  const soft=(aim?drive(aim,load,held):[]).concat(set.lift?[liftDrive(held?load.kg:0)]:[]).filter(d=>Math.abs(d.hold)>d.give).sort((a,b)=>Math.abs(b.hold)/b.give-Math.abs(a.hold)/a.give)[0];
  if(soft){const x=Math.max(k,Math.ceil(Math.abs(soft.hold)/soft.give*+X.value*11-1e-6)/10),t=`The ${soft.name.toLowerCase()} motor is too weak, so the ${soft.name=='Lift'?'shaft':'arm'} sinks. It must give ${Math.abs(soft.hold).toFixed(soft.name=='Lift'?3:1)} N·m to hold it and can give ${soft.give.toFixed(soft.name=='Lift'?3:1)}. Set the motor torque to ${x.toFixed(1)}.`;if(why.textContent!=t){why.textContent=t;fail.hidden=false;fail.className='bad'}fix.hidden=false;if(want!=x||!fix.textContent){want=x;fix.textContent=`Set motor torque to ${x.toFixed(1)}`}}
  const msg=load&&!held&&/^It (slipped|fell)/.test(window.L.msg)?window.L.msg:'',weak=msg&&+X.value<k,say2=!msg?'':weak?`${load.name.split(',')[0]}: too heavy for this grip, so the arm could not hold it. It needs ${k.toFixed(1)} times the motor torque; now it has ${(+X.value).toFixed(1)}.`:/motor|servo/.test(msg)?'The motors are strong enough now. Pick up the load again.':msg;
  if(!soft){if(why.textContent!=say2){why.textContent=say2;fail.hidden=!say2;fail.className=weak?'bad':''}fix.hidden=!weak;if(weak&&want!=k||!fix.textContent){want=k;fix.textContent=`Set motor torque to ${k.toFixed(1)}`}}
  const acc=+S.value,R=result(load,held,W,acc);live(R);if(!box.firstChild.open)return;O.value=acc.toFixed(1)+' rad/s²';
  const bad=[];R.forEach((r,i)=>{const c=rows[i].c,f=v=>v<.1?v.toFixed(3):v.toFixed(2),ok=r.margin==null?'':r.margin>=SAFE?'OK':r.margin>=1?'Low':'Too weak';c[2].textContent=f(r.now);c[3].textContent=r.margin==null?'–':f(r.worst);c[1].textContent=ok?`${ok} (${r.margin>99?'over 99':r.margin.toFixed(1)})`:'No load';c[1].className=ok=='OK'?'ok':ok?'bad':'';if(ok&&ok!='OK')bad.push(`${r.name}: needs a motor that gives about ${(r.worst*SAFE).toPrecision(2)} N·m for this load (Motor torque at ${(Math.ceil(r.worst*SAFE/base[i]*10-1e-6)/10).toFixed(1)})`)});
  const s=bad.length?bad.join('. ')+'.':'Every motor has enough margin.';if(s!=shown)say.textContent=shown=s}}}
