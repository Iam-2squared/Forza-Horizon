
const C={segments:2688,halfWidth:10,laps:1,step:1/120};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),mix=(a,b,t)=>a+(b-a)*t;
const wrap=(x,m)=>((x%m)+m)%m;
const angle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const TAU=Math.PI*2;
const points=[];
// Caldera GP. Each control point gives X, Z, altitude and preferred corner radius.
// Tangent circular arcs leave real straights between the esses and switchbacks.
const route=[
 [565,-308,6],[565,467,7,105],[368,647,17,93],[210,600,28,68],
 [162,449,42,99],[30,405,57,77],[-85,489,68,80],[-263,438,87,85],
 [-298,274,105,59],[-91,213,128,113],[155,314,134,94],[339,181,142,67],
 [196,49,157,52],[96,120,170,72],[-7,55,182,64],[-146,139,167,69],
 [-233,-23,151,57],[-18,-98,144,120],[124,-29,132,60],[308,-150,114,54],
 [134,-310,98,92],[-55,-211,86,111],[-242,-213,73,180],[-437,-70,58,91],
 [-350,115,43,82],[-455,297,30,95],[-641,341,16,81],
 [-804,181,8,114],[-369,-586,6,138],[-158,-622,12,83],
 [-55,-467,26,67],[62,-448,31,79],[163,-589,23,65],
 [353,-678,13,125],[565,-540,6,99]
];
const path=[],heights=[[0,route[0][2]]];
function add(x,z){const p=path.at(-1);path.push({x,z,s:p?p.s+Math.hypot(x-p.x,z-p.z):0})}
add(...route[0]);
let west=0;
for(let i=1;i<route.length;i++){
 const a=route[i-1],b=route[i],c=route[(i+1)%route.length];
 const len=(p,q)=>Math.hypot(p[0]-q[0],p[1]-q[1]);
 const dir=(p,q)=>Math.atan2(q[1]-p[1],q[0]-p[0]);
 const h=dir(a,b),turn=angle(dir(b,c)-h),tan=Math.tan(Math.abs(turn)/2);
 const cut=Math.min(b[3]*tan,.48*len(a,b),.48*len(b,c)),radius=cut/tan*Math.sign(turn);
 const x=b[0]-cut*Math.cos(h),z=b[1]-cut*Math.sin(h);
 for(let j=0;j<=48;j++){
  const th=h+turn*j/48;
  add(x+radius*(Math.sin(th)-Math.sin(h)),z-radius*(Math.cos(th)-Math.cos(h)));
  if(j===24)heights.push([path.at(-1).s,b[2]]);
 }
 if(i===27)west=path.at(-1).s;
}
add(...route[0]);
const length=path.at(-1).s;
heights.push([length,route[0][2]]);
// Slope-limited cubic interpolation keeps the crest smooth and the grid level.
const secant=i=>(heights[i+1][1]-heights[i][1])/(heights[i+1][0]-heights[i][0]);
const grades=heights.map((_,i)=>{
 if(!i||i===heights.length-1)return 0;
 const a=secant(i-1),b=secant(i);
 return a*b>0?2*a*b/(a+b):0
});
function elevation(s){
 let i=0;while(heights[i+1][0]<s&&i<heights.length-2)i++;
 const [x,y]=heights[i],[x1,y1]=heights[i+1],d=x1-x,t=(s-x)/d;
 return mix(y,y1,t*t*(3-2*t))+d*t*(1-t)*((1-t)*grades[i]-t*grades[i+1])
}
for(let i=0,j=1;i<=C.segments;i++){
 const s=length*(i/C.segments);while(j<path.length-1&&path[j].s<s)j++;
 const a=path[j-1],b=path[j],f=(s-a.s)/(b.s-a.s);
 points.push({x:mix(a.x,b.x,f),z:mix(a.z,b.z,f),s,y:elevation(s)})
}
for(let i=0;i<=C.segments;i++){const p=points[i],a=points[wrap(i-1,C.segments)],b=points[wrap(i+1,C.segments)];p.heading=Math.atan2(b.x-a.x,b.z-a.z)}
// Median width is zero on the common road. Both branches retain 10 m of pavement.
const forks=[240,west+32],forkSpan=354;
function median(s){for(const start of forks){const u=(s-start)/forkSpan;if(u>0&&u<1)return 19*Math.sin(Math.PI*.5*Math.min(1,Math.min(u,1-u)*forkSpan/124))**2}return 0}
function track(s){
 s=wrap(s,length);const k=s*C.segments/length,i=Math.min(C.segments-1,Math.floor(k)),a=points[i],b=points[i+1],f=k-i;
 const heading=a.heading+angle(b.heading-a.heading)*f,tx=Math.sin(heading),tz=Math.cos(heading);
 return {x:mix(a.x,b.x,f),y:mix(a.y,b.y,f),z:mix(a.z,b.z,f),tx,tz,rx:-tz,rz:tx,heading,split:median(s)}
}
// Track distance, lateral offset, half width, run, flat lip, optional raised edge (-1 left, +1 right).
const pads=[[62,0,9,16,0],[372,-5,4.55,16,0],[west+167,5,4.55,16,0],[west+415,0,9,16,0]];
const ramps=[[124,0,9.96,19,2.9,1],[369,5,4.98,18,2.4],[2194,0,9.96,22,0,-1],[4902,0,9.96,22,0,1],[west+162,-5,4.98,18,2.5],[west+475,0,9.96,19,3,-1]];
const twistEdge=2.45,rollEntry=.22;
function surface(o,s,list){return list.find(([at,x,w,d])=>s>=at&&s<at+d&&Math.abs(o-x-Math.sign(x)*median(s))<=w)}
// The same curved surface drives the WebGL mesh, tire contact and launch pose.
function rampProfile(r,u,offset){
 const side=r[5]||0,span=r[2]-twistEdge;
 const depth=side?clamp((side*offset-twistEdge)/span,0,1):0;
 const rise=(r[4]?4.15:6.45)*u*depth**1.4;
 return {height:u*(r[4]+rise),pitch:Math.atan((r[4]+2*rise)/r[3]),
  bank:depth?side*Math.atan(1.4*u*rise/(depth*span)):0,depth}
}
function roadBounds(k,p,r){
 const m=k.t.split,outer=10+m-r;
 if(!m)return [-outer,outer];
 const side=Math.sign(median(wrap(p.s,length))?p.offset:k.offset)||1;
 return side>0?[m+r,outer]:[-outer,-m-r]
}
function trickBonus(p,amount){
 const combo=p.rollCount&&p.airSpins&&!p.combo;
 if(combo)p.combo=true;
 p.nitro=clamp(p.nitro+amount+(combo?.10:0),0,1);
 p.trickTimer=1.05
}
function airStep(p,dt,delta){
 const s=wrap(p.s,length),pad=surface(p.offset,s,pads),ramp=surface(p.offset,s,ramps);
 p.trickTimer=Math.max(0,p.trickTimer-dt);
 p.padTime=Math.max(0,p.padTime-dt);
 if(pad&&!p.onPad&&!p.air&&delta>0){p.padTime=1.55;p.v=Math.min(79,p.v+9)}
 p.onPad=!!pad;
 const profile=ramp&&rampProfile(ramp,(s-ramp[0])/ramp[3],p.offset);
 const floor=profile?.height||0,old=ramps[p.rampIndex];
 if(!p.air&&old&&!ramp&&p.height>.05){
  const lip=delta>0&&s>=old[0]+old[3],face=rampProfile(old,1,p.offset);
  const roll=lip&&old[5]&&face.depth>=rollEntry&&p.v>=18;
  if(lip)p.height=face.height;
  p.air=true;p.vy=roll?clamp(p.v*.18+face.depth*1.9,7.8,12.8):lip&&p.height>2?p.v*.153:0;
  p.rollStart=p.rollAngle;p.rollGoal=roll?old[5]*(p.v>=55&&face.depth>=.45?2:1):0;
  p.flightTime=0;p.flightDuration=(p.vy+Math.sqrt(p.vy*p.vy+34*p.height))/17;
  p.rollCount=p.airSpins=p.trickTimer=0;p.combo=false;
  // A banked takeoff gives some inward thrust, leaving room for the car to rotate.
  if(roll)p.slip+=old[5]*.022
 }
 if(p.air){
  p.height+=p.vy*dt-8.5*dt*dt;p.vy-=17*dt;p.flightTime+=dt;
  const landing=p.height<=floor,u=landing?1:clamp(p.flightTime/Math.max(.001,p.flightDuration),0,1);
  p.rollAngle=mix(p.rollStart,p.rollGoal*TAU,u*(.62+.38*u*(3-2*u)));
  const turns=landing?Math.abs(p.rollGoal):Math.floor(Math.abs(p.rollAngle)/TAU);
  if(turns>p.rollCount){p.rollCount=turns;trickBonus(p,.28)}
  if(landing){
   p.air=false;p.rollGoal=0;p.spinQueued=false;
   if(p.airSpins||p.rollCount)p.trickTimer=1.05
  }
 }
 if(!p.air){p.height=floor;p.vy=0;p.rollAngle=profile?.bank||0}
 p.onRamp=!!(ramp&&!p.air&&(ramp[4]||profile.depth>0));
 p.rampPitch=p.onRamp?profile.pitch:0;
 p.rampIndex=p.onRamp?ramps.indexOf(ramp):-1;
}
const specs=[{"name":"LaFerrari","color":[0.92,0.039,0.021],"top":59,"acc":10.7,"grip":1.05,"mass":1370,"id":0},{"name":"BMW M4","color":[0.065,0.076,0.094],"top":54,"acc":10.1,"grip":1.15,"mass":1680,"id":1},{"name":"Aston Martin Vanquish","color":[0.035,0.29,0.225],"top":58,"acc":9.9,"grip":1.07,"mass":1770,"id":2},{"name":"McLaren Speedtail","color":[0.26,0.54,0.76],"top":63,"acc":9.65,"grip":0.99,"mass":1430,"id":3},{"name":"Porsche Carrera GT","color":[0.71,0.74,0.78],"top":56,"acc":10.35,"grip":1.13,"mass":1380,"id":4}];
// Independent world-space pose. Track used only for boundary collisions and signed progress.
function initial(){const t=track(0);return {rampIndex:-1,rampPitch:0,rollAngle:0,rollStart:0,rollGoal:0,rollCount:0,flightTime:0,flightDuration:0,airSpins:0,trickTimer:0,combo:false,
 spinExit:0,spinApplied:0,spinQueued:false,spinSeq:0,spinTicks:0,spinAngle:0,spinCool:0,spinDir:1,spinAir:false,padTime:0,onPad:false,height:0,vy:0,air:false,onRamp:false,x:t.x,z:t.z,s:0,offset:0,index:0,v:0,heading:t.heading,slip:0,elapsed:0,drift:false,wall:false,finished:false,reverseHold:0,impact:0,contactAge:0,nitro:0,boost:0,nitroSeq:0,nitroAge:0,launch:0,steerMemory:0,driftHold:0,driftIntent:0,yawRate:0,impactYaw:0,impactSeq:0,impactSide:0,impactX:0,impactZ:0,tireSlip:0}}
function nearest(x,z,idx){let best=null;for(let d=-18;d<=18;d++){const i=wrap(idx+d,C.segments),a=points[i],b=points[i+1],dx=b.x-a.x,dz=b.z-a.z,k=clamp(((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz),0,1),px=a.x+dx*k,pz=a.z+dz*k,dist=(x-px)**2+(z-pz)**2;if(!best||dist<best.dist)best={dist,index:i,s:a.s+k*(b.s-a.s)}}const t=track(best.s);return {...best,t,offset:(x-t.x)*t.rx+(z-t.z)*t.rz}}
function physics(p,input,dt,car){if(p.finished)return;
 const steer=clamp(input.steer,-1,1),gas=!!input.gas;
 // One request per double tap. During an aerial trick one more spin can be buffered.
 if(p.spinCool>0)p.spinCool--;
 const tap=Number.isInteger(input.spin)&&input.spin>p.spinSeq;
 if(tap){
  p.spinSeq=input.spin;
  if(p.air&&p.spinAir&&p.spinTicks>0&&p.spinTicks<46)p.spinQueued=true
 }
 if((tap||p.spinQueued)&&!p.spinTicks&&!p.spinCool&&(p.air||p.v>5)&&!p.wall){
  p.spinQueued=false;p.spinAir=p.air;p.spinTicks=p.air?62:105;p.spinDir=steer>0?-1:1;
  p.spinCool=p.air?62:138;p.boost=0;p.driftHold=0;p.spinExit=0;p.spinApplied=0;
  if(!p.air)p.trickTimer=0
 }
 const spinning=!!p.spinTicks;
 if(spinning){
  const duration=p.spinAir?62:105,u=1-(--p.spinTicks)/duration;
  if(u<.12&&Math.abs(steer)>.12)p.spinDir=-Math.sign(steer);
  p.spinAngle=p.spinTicks?p.spinDir*TAU*u*u*(3-2*u):0;
  // Store the requested exit instead of resetting heading to the pre-spin tangent.
  // Rotate the car first. Tire grip then transfers the new heading into its velocity.
  const limit=clamp(32/Math.max(1,p.v),.44,1.18),f=clamp((u-.48)/.52,0,1);
  p.spinExit=clamp(p.spinExit-steer*(p.spinAir?1.5:1.85)*limit/duration,-limit,limit);
  const target=p.spinExit*f*f*(3-2*f),change=target-p.spinApplied;
  p.heading=angle(p.heading+change);p.slip-=change*(p.air?.985:.81);p.spinApplied=target;
  if(!p.air)p.v*=Math.exp(-.12*dt);
  if(!p.wall)p.nitro=clamp(p.nitro+(p.spinAir?.40:.25)/duration,0,1);
  if(!p.spinTicks&&p.spinAir&&!p.wall){p.airSpins++;trickBonus(p,0)}
 }
 const seq=Math.max(p.nitroSeq,Math.min(p.nitroSeq+2,Number.isInteger(input.nitro)?input.nitro:p.nitroSeq));
 for(let k=p.nitroSeq;k<seq;k++){if(p.boost===0&&p.nitro>=.05){p.boost=1;p.nitroAge=0;p.driftIntent=0}else if(p.boost===1){if(p.nitro>=.90&&p.nitroAge<=.40)p.boost=3;else if(p.nitroAge>=.35&&p.nitroAge<=.90)p.boost=2;else p.boost=1}}
 p.nitroSeq=seq;
 // Intentional drift: high boost requires a much larger, sustained steering flick.
 const memory=p.steerMemory||0,turn=Math.abs(steer-memory),boosted=p.boost>0;
 p.steerMemory=mix(memory,steer,1-Math.exp(-dt*(boosted?5:8)));
 const request=!spinning&&!p.air&&p.v>11&&Math.abs(steer)>(boosted?.86:.48)&&turn>(boosted?.46:.34)&&(!boosted||p.nitroAge>.20);
 p.driftIntent=clamp((p.driftIntent||0)+(request?dt:-dt*2.8),0,.20);
 p.driftHold=Math.max(0,(p.driftHold||0)-dt);
 if(p.driftIntent>=(boosted?.092:.025)){p.boost=0;p.nitroAge=0;p.driftHold=.90;p.driftIntent=0}
 if(p.v<8||p.boost)p.driftHold=0;
 // Tire slip persists briefly after a steering flick, countersteer and throttle lift restore grip.
 const recovering=p.driftHold<=0;
 p.drift=!p.spinTicks&&!p.air&&p.v>8&&!p.boost&&(!recovering&&(Math.abs(steer)>.16||Math.abs(p.slip)>.10)||Math.abs(p.slip)>.19&&p.drift);
 if(p.drift&&!p.wall)p.nitro=clamp(p.nitro+dt*Math.min(1,Math.abs(p.slip)*2.2+Math.abs(steer)*.35)*Math.min(1,p.v/22)*.25,0,1);
 if(p.boost){p.nitroAge+=dt;p.nitro=Math.max(0,p.nitro-dt*[0,.13,.18,.29][p.boost]);if(p.nitro<=0)p.boost=0}
 const extra=(p.padTime>0?15:0)+[0,5,9,17][p.boost]+(p.launch>0?13:0),top=car.top*(1+(p.padTime>0?.37:0)+[0,.13,.21,.35][p.boost]);
 p.launch=Math.max(0,p.launch-dt);
 // Release the accelerator to coast; no brake or reverse input. A collision may still rebound.
 if(p.v<0)p.v=Math.min(0,p.v+(gas?11:4)*dt);
 else{
 const here=points[p.index],next=points[p.index+1];
 const gravity=p.air?0:9.81*(next.y-here.y)*C.segments/length*Math.cos(p.heading+p.slip-here.heading);
 const accel=(gas||p.boost?car.acc*Math.max(.15,1-.65*p.v/top):0)+extra,drag=.24+.0011*p.v*p.v+(!gas&&!p.boost?2.2:0),overspeed=Math.max(0,p.v-top)*1.6;p.v=clamp(p.v+(accel-gravity-drag-overspeed-(p.drift?1.0+Math.abs(p.slip)*2.2:0))*dt,0,Math.max(top,p.v));}
 const v=Math.abs(p.v),rate=Math.min(p.drift?2.15:1.75,v*.28,(p.drift?48:34)*car.grip/Math.max(5,v));
 const desiredYaw=-(spinning?0:p.air?.38:1)*steer*rate*Math.sign(p.v);
 p.yawRate=mix(p.yawRate||0,desiredYaw,1-Math.exp(-dt*(p.drift?9:14)));
 p.impactYaw=(p.impactYaw||0)*Math.exp(-dt*(p.drift?2.8:5.5));
 p.heading=angle(p.heading+(p.yawRate+p.impactYaw)*dt);
 const load=clamp(v*Math.abs(p.yawRate)/Math.max(1,car.grip*29),0,1.8);
 const driftTarget=clamp(steer*Math.min(.74,v*.024)*(.55+.45*Math.min(1,load))+p.slip*.17,-.82,.82);
 const slipTarget=p.drift?driftTarget:clamp(steer*load*.035,-.065,.065);
 const recovery=(p.wall||p.contactAge>0?2.1:p.air?(p.spinAir&&(spinning||p.airSpins)?.32:1.25):spinning?2.9:p.drift?3.6:7.5)*car.grip*(gas?1:1.30);
 p.slip=mix(p.slip,slipTarget,1-Math.exp(-dt*recovery));p.tireSlip=Math.abs(p.slip)*v;
 const move=p.heading+p.slip,nx=p.x+Math.sin(move)*p.v*dt,nz=p.z+Math.cos(move)*p.v*dt;
 const n=nearest(nx,nz,p.index),bounds=roadBounds(n,p,0),side=n.offset<(bounds[0]+bounds[1])/2?-1:1,ox=n.t.rx*side,oz=n.t.rz*side;
 const facing=p.heading+p.spinAngle,forwardX=Math.sin(facing),forwardZ=Math.cos(facing),rightX=forwardZ,rightZ=-forwardX;
 const frontDot=forwardX*ox+forwardZ*oz,rightDot=rightX*ox+rightZ*oz;
 // Above the guardrail, the ends of the chassis can swing out beyond the curb.
 // Keep the centre on the course, and restore the full footprint before landing.
 const clearance=p.air?clamp((p.height-.65)/.85,0,1):0;
 const support=mix(2.10*Math.abs(frontDot)+1.05*Math.abs(rightDot),1.05,clearance),limit=(side>0?bounds[1]:-bounds[0])-support;
 p.wall=n.offset*side>limit;
 p.contactAge=Math.max(0,p.contactAge-dt);p.impact=Math.max(0,p.impact-dt*3.5);
 if(p.wall){
   const vx=Math.sin(move)*p.v,vz=Math.cos(move)*p.v;
   const normal=Math.max(0,vx*ox+vz*oz),severity=clamp(normal/Math.max(1,v),0,1),fresh=p.contactAge<=0;
   // Dissipative contact: the wall absorbs almost all normal kinetic energy.
   // Coulomb friction subtracts tangential speed in proportion to the normal impulse.
   const signedNormal=vx*ox+vz*oz,tx=vx-signedNormal*ox,tz=vz-signedNormal*oz,tangent=Math.hypot(tx,tz);
   const bounce=fresh?mix(.035,.012,severity):0;
   const loss=(fresh?.29:.18)*normal+(fresh?.12:1.35*dt);
   const friction=tangent>1e-6?Math.max(0,1-loss/tangent):0;
   const rebound=normal*bounce<.65?0:normal*bounce;
   const inward=Math.min(0,signedNormal)-rebound;
   const ux=tx*friction+inward*ox,uz=tz*friction+inward*oz;
   const o=side*(limit-.025);p.x=n.t.x+n.t.rx*o;p.z=n.t.z+n.t.rz*o;p.offset=o;
   if(normal>.45&&fresh){const strength=clamp(normal/24,0,1);p.impact=strength;p.contactAge=.16;p.impactSeq=(p.impactSeq||0)+1;p.impactSide=side;p.impactX=p.x+ox*support;p.impactZ=p.z+oz*support;
     // Off-centre contact produces angular momentum rather than an instantaneous heading snap.
     const lx=forwardX*2.10*clamp(frontDot*4,-1,1)+rightX*1.05*clamp(rightDot*4,-1,1),lz=forwardZ*2.10*clamp(frontDot*4,-1,1)+rightZ*1.05*clamp(rightDot*4,-1,1);
     p.impactYaw=clamp(p.impactYaw*.45+(lz*(-ox)-lx*(-oz))*normal*.055,-.72,.72);
   }
   if(Math.hypot(ux,uz)<.65){p.v=0;p.slip=0;p.yawRate*=.35;p.impactYaw*=.40}else setVelocity(p,ux,uz);
 }else{p.x=nx;p.z=nz;p.offset=n.offset}
 p.index=n.index;
 let delta=wrap(n.s-wrap(p.s,length)+length/2,length)-length/2;
 if(Math.abs(delta)>Math.max(2,v*dt*3))delta=0;
 const old=p.s;p.s+=delta;airStep(p,dt,delta);
 if(p.s>=length*C.laps){p.elapsed+=dt*clamp((length*C.laps-old)/Math.max(.00001,delta),0,1);p.s=length*C.laps;p.finished=true}else p.elapsed+=dt;
}

function setVelocity(p,x,z){const mag=Math.hypot(x,z);if(mag<.06){p.v=0;p.slip=0;return}let h=Math.atan2(x,z),sgn=1;if(Math.abs(angle(h-p.heading))>Math.PI/2){sgn=-1;h=angle(h+Math.PI)}p.v=mag*sgn;p.slip=angle(h-p.heading)}

// Oriented rectangular footprints; normal and friction impulses include mass and angular inertia.
function collide(a,b,carA=specs[0],carB=specs[0]){if(Math.abs(a.height-b.height)>1.35)return false;
 if(a.finished||b.finished)return false;
 const dx=b.x-a.x,dz=b.z-a.z;if(dx*dx+dz*dz>23)return false;
 const axes=p=>{const a=p.heading+p.spinAngle;return [[Math.sin(a),Math.cos(a)],[Math.cos(a),-Math.sin(a)]]},A=axes(a),B=axes(b),dot=(x,y)=>x[0]*y[0]+x[1]*y[1],half=[2.10,1.05],radius=(basis,n)=>half[0]*Math.abs(dot(basis[0],n))+half[1]*Math.abs(dot(basis[1],n));
 let overlap=Infinity,n;
 for(const axis of [...A,...B]){const signed=dx*axis[0]+dz*axis[1],penetration=radius(A,axis)+radius(B,axis)-Math.abs(signed);if(penetration<=0)return false;if(penetration<overlap){overlap=penetration;n=axis.map(v=>v*(signed<0?-1:1))}}
 const [nx,nz]=n,ma=carA.mass||1430,mb=carB.mass||1430,ia=1/ma,ib=1/mb,invI=m=>12/(m*(4.2**2+2.1**2)),iA=invI(ma),iB=invI(mb);
 const correction=Math.min(.14,Math.max(0,overlap-.025)*.48)/(ia+ib);
 function separate(p,sign,im){const k=nearest(p.x+nx*correction*sign*im,p.z+nz*correction*sign*im,p.index),bounds=roadBounds(k,p,radius(axes(p),[k.t.rx,k.t.rz])+.03),o=clamp(k.offset,...bounds);p.x=k.t.x+k.t.rx*o;p.z=k.t.z+k.t.rz*o;p.offset=o;p.index=k.index;const ds=wrap(k.s-wrap(p.s,length)+length/2,length)-length/2;if(Math.abs(ds)<3)p.s+=ds}
 const support=(basis,normal)=>[0,1].reduce((v,k)=>{const d=dot(basis[k],normal);return [v[0]+basis[k][0]*half[k]*clamp(d*5,-1,1),v[1]+basis[k][1]*half[k]*clamp(d*5,-1,1)]},[0,0]);
 const ra=support(A,n),rb=support(B,[-nx,-nz]),cross=(r,k)=>r[1]*k[0]-r[0]*k[1],velocity=(p,r)=>[Math.sin(p.heading+p.slip)*p.v+(p.impactYaw||0)*r[1],Math.cos(p.heading+p.slip)*p.v-(p.impactYaw||0)*r[0]];
 const va=velocity(a,ra),vb=velocity(b,rb),rel=[va[0]-vb[0],va[1]-vb[1]],closing=dot(rel,n);
 separate(a,-1,ia);separate(b,1,ib);if(closing<=.015)return true;
 const an=cross(ra,n),bn=cross(rb,n),j=closing*(1+(closing>2?.035:0))/(ia+ib+an*an*iA+bn*bn*iB);
 const tangent=[-nz,nx],at=cross(ra,tangent),bt=cross(rb,tangent),jt=clamp(dot(rel,tangent)/(ia+ib+at*at*iA+bt*bt*iB),-.22*j,.22*j);
 const impulse=[j*nx+jt*tangent[0],j*nz+jt*tangent[1]];
 function apply(p,im,ii,r,sign){const vx=Math.sin(p.heading+p.slip)*p.v+sign*impulse[0]*im,vz=Math.cos(p.heading+p.slip)*p.v+sign*impulse[1]*im;setVelocity(p,vx,vz);p.impactYaw=clamp((p.impactYaw||0)*.85+sign*cross(r,impulse)*ii*.55,-1.05,1.05);if(closing>1.2&&p.contactAge<=0){p.impact=clamp(closing/23,0,1);p.contactAge=.14;p.impactSeq=(p.impactSeq||0)+1;p.impactX=p.x+r[0];p.impactZ=p.z+r[1];p.impactSide=Math.sign(dot(r,axes(p)[1]))}}
 apply(a,ia,iA,ra,-1);apply(b,ib,iB,rb,1);return true;
}

function grid(index){const s=-Math.floor(index/4)*7.5-(index%4)*.55,t=track(s),o=[-7.5,-2.5,2.5,7.5][index%4];const n=nearest(t.x+t.rx*o,t.z+t.rz*o,index===0?0:C.segments-1-Math.floor(index/4)*5);return {...initial(),s,x:t.x+t.rx*o,z:t.z+t.rz*o,offset:o,index:n.index,heading:t.heading}}
export {C,length,track,points,specs,initial,physics,grid,collide,angle,clamp};
