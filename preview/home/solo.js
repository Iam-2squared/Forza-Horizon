(()=>{'use strict';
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
const css='#cgRace.spinning #cgMeter{box-shadow:0 0 14px #39e5ffbb}#cgRace.spinning #cgDrift{background:#082737e6;color:#80f5ff;border:1px solid #69e5ff}#cgRace{position:fixed;inset:0;z-index:20;overflow:hidden;touch-action:none;overscroll-behavior:none;background:radial-gradient(ellipse 22% 4% at 17% 16%,#ffffffe0,transparent 95%),radial-gradient(ellipse 32% 5% at 32% 18%,#ffffffb0,transparent 94%),radial-gradient(ellipse 27% 4% at 80% 24%,#fff9ecaa,transparent 95%),radial-gradient(ellipse at 78% 3%,#fff5d8 0%,#fff2c966 7%,transparent 27%),linear-gradient(#3481b8 0%,#92c9e5 42%,#d8e7e6 67%,#76b6c9 100%);font-family:Arial,Meiryo,sans-serif;color:white;user-select:none;-webkit-user-select:none}#cgRace *{box-sizing:border-box;touch-action:none;-webkit-touch-callout:none}#cgRace.result-open,#cgRace.result-open #cgResult,#cgRace.result-open #cgResult *{touch-action:pan-y}#cgRace.result-open #cgResult button{touch-action:manipulation}#cgCanvas{position:absolute;inset:0;width:100%;height:100%;display:block}#cgHud{position:absolute;inset:0;pointer-events:none;padding:max(12px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(12px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left))}#cgTop{display:flex;justify-content:space-between;align-items:flex-start;gap:8px}#cgTop button,#cgControls button,#cgResult button{pointer-events:auto;touch-action:none;cursor:pointer;color:#fff;border:1px solid #ffffff66;background:#081522b8;border-radius:12px;font:700 15px Arial,sans-serif}#cgExit{width:40px;height:40px;font-size:22px!important}#cgStats{display:flex;gap:14px;align-items:center;background:#081522b8;padding:8px 14px;border-radius:12px;box-shadow:0 4px 16px #0003}#cgStats small,#cgSpeed small{display:block;font:700 10px Arial,sans-serif;letter-spacing:.12em;color:#c7d6e1}#cgStats b{font-size:21px;font-variant-numeric:tabular-nums;white-space:nowrap}#cgMap{width:124px;height:111px;background:#081522a6;border-radius:12px}#cgSpeed{position:absolute;left:max(12px,env(safe-area-inset-left));top:62px;bottom:auto;transform:none;text-align:center;text-shadow:0 2px 10px #000;background:#081522a6;border:1px solid #ffffff33;border-radius:14px;padding:7px 18px;min-width:95px}#cgSpeed b{font-size:clamp(27px,5vw,46px);font-style:italic;font-variant-numeric:tabular-nums}#cgRace #cgDrift.roll{color:#fff2ff;background:linear-gradient(110deg,#331246e8,#49175ad9);border:1px solid #ea93ff;box-shadow:0 2px 14px #20062b66}#cgDrift{white-space:nowrap;padding:3px 12px;border-radius:6px;position:absolute;left:50%;top:max(69px,24%);transform:translateX(-50%);color:#ffc56b;font-weight:900;font-style:italic;font-size:clamp(14px,2.9vmin,21px);text-shadow:0 2px 8px #000}#cgCount{position:absolute;left:50%;top:39%;transform:translate(-50%,-50%);font-size:clamp(78px,20vmin,160px);font-weight:900;font-style:italic;text-shadow:0 6px 32px #0009;color:#fff}#cgControls{position:absolute;inset:0;pointer-events:none}#cgPedals{position:absolute;left:max(14px,env(safe-area-inset-left));bottom:max(15px,env(safe-area-inset-bottom));display:flex;gap:9px;align-items:flex-end}#cgControls button{display:grid;place-content:center;justify-items:center;gap:3px;width:clamp(72px,13vmin,105px);height:clamp(91px,22vmin,138px);font-size:11px;letter-spacing:.04em;border-radius:14px;box-shadow:0 4px 15px #0004}#cgControls button svg{width:42px;height:42px;fill:none;stroke:currentColor;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}#cgGas{background:#145b3bc7!important;border-color:#9aecc3!important}#cgControls button.active{filter:brightness(1.55)}#cgWheel{position:absolute;right:max(14px,env(safe-area-inset-right));bottom:max(15px,env(safe-area-inset-bottom));width:clamp(110px,32vmin,177px);aspect-ratio:1;border-radius:50%;border:2px solid #ffffff90;background:#07142185;pointer-events:auto;touch-action:none;display:grid;place-items:center;box-shadow:0 4px 20px #0004}#cgWheel svg{width:84%;height:84%;transition:transform .04s linear;stroke:#e8f0f3;fill:none;stroke-width:2.1}#cgResult{position:absolute;inset:0;background:#07121cd9;display:grid;grid-template-rows:minmax(0,1fr);grid-template-columns:minmax(0,1fr);place-items:center;padding:max(8px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left));pointer-events:auto;overflow:hidden}#cgResult[hidden]{display:none}#cgResult section{width:min(100%,370px);min-height:0;max-height:100%;overflow:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;background:#122431;border:1px solid #ffffff38;border-radius:18px;padding:20px;text-align:center}#cgResult h2{font-size:26px;margin:0 0 8px}#cgResult strong{display:block;font-size:44px;font-style:italic;color:#ff925c}#cgResult p{margin:8px 0;font-size:13px;color:#d4dfe5}#cgResult .actions{display:flex;justify-content:center;gap:8px;margin-top:15px}#cgResult button{padding:10px 18px}#cgResult .world-result{display:flex;flex-direction:column;overflow:hidden;max-height:100%;padding:clamp(8px,3vh,18px)}#cgResult .world-result header,#cgResult .world-result .actions{flex:none}#cgResult .world-result .standings{min-height:0;overflow-y:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;scrollbar-width:thin;text-align:left}#cgResult .world-result .actions{margin-top:8px}#cgResult .world-result .standing span:last-child{white-space:nowrap;flex-shrink:0}#cgResult .world-result .standing span:first-child{min-width:0}#cgResult .world-result .standings:focus-visible{outline:1px solid #a8d6ff}@media(max-height:450px){#cgResult .world-result h2{font-size:18px;margin:0}#cgResult .world-result strong{font-size:clamp(24px,9vh,36px)}#cgResult .world-result p{margin:3px 0 6px;font-size:11px}#cgResult .world-result .standing{padding:5px 4px;font-size:12px}#cgResult .world-result .actions button{padding:7px 18px}}#cgResult #cgAgain{background:#ff8058;color:#101820}#cgTip{display:none}@media(orientation:portrait){#cgPedals{flex-direction:row;align-items:flex-end;gap:clamp(6px,2vw,9px)}#cgControls button{width:clamp(52px,17vw,92px);height:clamp(78px,13vh,115px)}#cgWheel{width:clamp(94px,30vw,150px)}#cgSpeed{top:62px;bottom:auto}#cgTip{bottom:90px}#cgMap{width:102px;height:92px}#cgStats{gap:9px;padding:7px 9px}#cgStats b{font-size:17px}}@media(max-height:310px) and (orientation:landscape){#cgStats{padding:4px 8px}#cgStats b{font-size:17px}#cgMap{height:75px;width:84px}#cgControls button{height:76px;width:66px}#cgWheel{width:104px}#cgSpeed{padding:4px 12px}#cgTip{display:none}}';
// The shoreline is independent of the driving line. Closed spline for bays and headlands.
const shores=[
 [633,-290],[614,-155],[650,22],[674,109],[640,216],[705,316],[691,436],[587,552],
 [512,571],[459,690],[351,743],[203,683],[163,605],[115,571],[66,527],[-21,568],
 [-133,593],[-278,539],[-374,426],[-452,389],[-582,487],[-709,445],[-757,357],
 [-898,299],[-903,143],[-785,42],[-787,-82],[-674,-163],[-587,-335],[-647,-473],
 [-543,-562],[-427,-605],[-321,-717],[-165,-730],[-84,-637],[-30,-599],
 [48,-673],[203,-742],[385,-777],[456,-694],[578,-630],[667,-566],[698,-498],[638,-406]
];
const coast=[];
for(let i=0;i<shores.length;i++){
 const [a,b,c,d]=[-1,0,1,2].map(k=>shores[wrap(i+k,shores.length)]);
 for(let j=0;j<6;j++){
  const u=j/6;
  const k=b.map((v,n)=>mix(v,c[n],u*u*(3-2*u))+.5*u*(1-u)*((1-u)*(c[n]-a[n])-u*(d[n]-v)));
  coast.push({x:k[0],z:k[1]})
 }
}
// The selection screen and race HUD share a map projected from the physics samples.
const summit=points.reduce((a,b)=>b.y>a.y?b:a);
function atlas(canvas,mini){
 const w=canvas.width,h=canvas.height,ctx=canvas.getContext('2d'),scale=Math.min(w/2040,h/1790);
 const xy=p=>[w/2+(p.x+79)*scale,h/2-(p.z+21)*scale];
 const line=(pts,color,width,closed=false,fill=null)=>{
  ctx.beginPath();for(const [x,y] of pts)ctx.lineTo(x,y);if(closed)ctx.closePath();
  if(fill){ctx.fillStyle=fill;ctx.fill()}ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke()
 };
 ctx.lineJoin=ctx.lineCap='round';
 const shape=coast.map(xy);
 const islands=[[785,162,60,44],[767,-356,33,52],[-455,604,48,71],[-738,-360,48,36]].map(([x,z,r,b])=>Array.from({length:18},(_,j)=>{
  const a=j*TAU/18;return xy({x:x+r*Math.cos(a)*(1+.13*Math.sin(4*a)),z:z+b*Math.sin(a)})
 }));
 if(!mini){
  ctx.fillStyle='#0b2230';ctx.fillRect(0,0,w,h);
  for(let i=0;i<w;i+=44){line([[i,0],[i,h]],'#183240',1);line([[0,i],[w,i]],'#183240',1)}
 }
 const center=xy({x:-14,z:10}),land=ctx.createRadialGradient(...center,10,...center,745*scale);
 land.addColorStop(0,'#987743');land.addColorStop(.38,'#416452');land.addColorStop(1,'#16484a');
 for(const contour of [shape,...islands]){
  line(contour,'#14768745',w*.044,true);line(contour,'#3fada44a',w*.018,true);
  line(contour,'#8fc6aa',w*.002,true,land)
 }
 if(!mini){
  ctx.save();ctx.beginPath();for(const [x,y] of shape)ctx.lineTo(x,y);ctx.closePath();ctx.clip();
  for(let k=1;k<26;k++){
   const contour=Array.from({length:120},(_,i)=>{
    const a=TAU*i/120,r=k*30*(1+.12*Math.sin(a*3+k*.12)+.055*Math.cos(a*7-k*.21)+.04*Math.sin(a*13));
    return xy({x:-14+Math.cos(a)*r,z:10+Math.sin(a)*r})
   });line(contour,'#c4edd02e',1.55,true)
  }
  ctx.restore()
 }
 // Split the map paths at the same stations as the two drivable branches.
 const trace=(side)=>points.filter((_,i)=>i%4===0).map(t=>{
  const off=side*median(t.s)*1.3;
  return xy({x:t.x-Math.cos(t.heading)*off,z:t.z+Math.sin(t.heading)*off})
 });
 const paths=[trace(1),trace(-1)];
 for(const path of paths)line(path,'#061824',w*(mini?.031:.023),true);
 for(const path of paths)line(path,'#eef8fa',w*(mini?.016:.012),true);
 {
  const middle=points.filter((t,i)=>i%4===0&&t.y>=100);
  line(middle.map(xy),'#ffc069',w*(mini?.016:.012))
 }
 const pin=(pt,r,col)=>{ctx.beginPath();ctx.arc(...xy(pt),r,0,TAU);ctx.fillStyle=col;ctx.fill();ctx.lineWidth=w*.004;ctx.strokeStyle='#081725';ctx.stroke()};
 if(!mini){
  for(const s of [990,1540,2260,2660,3370,3970,4550,5050,6150,6760,7270]){
   const p=track(s),[x,y]=xy(p);
   ctx.save();ctx.translate(x,y);ctx.rotate(p.heading);line([[-10,6],[0,-6],[10,6]],'#041b27',5);ctx.restore()
  }
  for(const [s,o,wd,d,hg,twist] of [...pads,...ramps]){
   const a=track(s+d/2),u=o+Math.sign(o)*a.split*1.3;
   if(!twist||hg)pin({x:a.x+a.rx*u,z:a.z+a.rz*u},w*.013,hg?'#ff7436':'#15edff')
  }
  const [x,y]=xy(track(0));
  for(let i=-3;i<3;i++)for(let k=-1;k<2;k++){ctx.fillStyle=(i+k)%2?'#fff':'#061722';ctx.fillRect(x+9*i,y+9*k,9,9)}
  ctx.font='bold 24px Arial';ctx.fillStyle='#f0fafb';ctx.textAlign='right';ctx.fillText('START',x-40,y+9)
 }else pin(track(0),w*.019,'#59efd4');
 for(const [s,,,d,,side] of ramps)if(side){const t=track(s+d*.67),o=side*(mini?0:33);pin({x:t.x+t.rx*o,z:t.z+t.rz*o},w*(mini?.018:.013),'#e169ff')}
 return xy
}
function courseOverview(show){
 show('Caldera GP',`<div class="cgOverview">
 <canvas id="cgAtlas" width="800" height="720" aria-label="海岸と山を結ぶコース全図"></canvas>
 <div class="cgGuide"><strong>${(length/1000).toFixed(2)} km <small> / 1 LAP</small></strong>
 <div class="cgKey"><span>標高 6 – 182 m</span><span>34 コーナー</span></div>
 <div class="cgElevation"><div><span id="cgStation"></span><b id="cgElevation"></b></div>
 <canvas id="cgProfile" width="610" height="130" aria-label="標高グラフ"></canvas>
 <input type="range" aria-label="走行地点を選択" min="0" max="1000" id="cgSeek"></div>
 <div class="cgKey"><span style="color:#15edff">● 加速</span><span style="color:#ff9b69">● ジャンプ</span><span style="color:#e169ff">● 横回転</span></div>
 </div></div>`);
 const el=k=>document.getElementById(k),map=el('cgAtlas'),chart=el('cgProfile'),scrub=el('cgSeek');
 const base=document.createElement('canvas');base.width=map.width;base.height=map.height;
 const xy=atlas(base,false),ctx=map.getContext('2d'),prof=chart.getContext('2d');
 scrub.value=Math.round(summit.s*1000/length);
 const draw=()=>{
  const f=scrub.value/1000,p=track(f*length),[x,y]=xy(p);
  ctx.drawImage(base,0,0);ctx.save();ctx.translate(x,y);ctx.rotate(p.heading);
  ctx.beginPath();ctx.moveTo(0,-23);ctx.lineTo(17,17);ctx.lineTo(0,11);ctx.lineTo(-17,17);ctx.closePath();
  ctx.fillStyle='#ff693c';ctx.fill();ctx.lineWidth=4;ctx.strokeStyle='#fff';ctx.stroke();ctx.restore();
  el('cgStation').textContent=(f*length/1000).toFixed(2)+' km';
  el('cgElevation').textContent=Math.round(p.y)+' m';
  prof.clearRect(0,0,610,130);
  const shade=prof.createLinearGradient(0,4,0,130);shade.addColorStop(0,'#ffbc60');shade.addColorStop(1,'#328b83');
  prof.beginPath();prof.moveTo(0,130);for(let i=0;i<=C.segments;i+=4)prof.lineTo(610*i/C.segments,129-points[i].y*.65);
  prof.lineTo(610,130);prof.closePath();prof.fillStyle=shade;prof.fill();prof.fillStyle='#fff';prof.fillRect(f*606,0,4,130);
  scrub.setAttribute('aria-valuetext',el('cgStation').textContent+'、標高'+el('cgElevation').textContent)
 };
 scrub.oninput=draw;draw()
}
function renderer(canvas,car,studio=false){
 let qualityCap=1.5;try{qualityCap=({Low:1,Medium:1.5,High:2})[JSON.parse(localStorage.getItem('coastline-home-settings')||'{}').quality]||1.5}catch{}
 const gl=canvas.getContext('webgl',{alpha:true,antialias:true,powerPreference:'high-performance'});if(!gl)throw Error('WebGL unavailable');
 function shader(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
 const highp=gl.getShaderPrecisionFormat(gl.FRAGMENT_SHADER,gl.HIGH_FLOAT)?.precision>0;
 const sunSlope=[.51/.317,.801/.317];
 const shared='precision '+(highp?'highp':'mediump')+' float;\n#define LIGHT_SLOPE vec2('+sunSlope[0]+','+sunSlope[1]+')\n';
 const program=gl.createProgram();
 gl.attachShader(program,shader(gl.VERTEX_SHADER,shared+`attribute vec3 aPos, aCol, aNormal;
uniform mat4 uVP, uModel;
uniform mediump float uKind;
uniform vec3 uShadowBase;
varying vec3 vCol, vWorld, vNormal, vLocal;
void main(){
 vec4 w=uModel*vec4(aPos,1.);
 vCol=aCol;vLocal=aPos;vWorld=w.xyz;vNormal=mat3(uModel)*aNormal;
 if(uKind<-.5 && uKind>-1.5){
  vec3 q=w.xyz-uShadowBase;
  gl_Position=vec4((q.xz-q.y*LIGHT_SLOPE)/80.,-q.y/280.,1.);
 }else{
  gl_Position=uVP*w;
  if(uKind>3.5&&uKind<4.5)gl_Position.z=gl_Position.w*.99999;
 }
}
`));
 gl.attachShader(program,shader(gl.FRAGMENT_SHADER,shared+`varying vec3 vCol,vWorld,vNormal,vLocal;
uniform vec3 uEye,uContact,uShadowBase;
uniform float uTime,uShadowPixel;
uniform mediump float uKind;
uniform sampler2D uNoise,uShadow,uFir,uBadges;
uniform samplerCube uScenery;
const vec3 L=normalize(vec3(.51,.317,.801));
const vec3 amber=vec3(1.,.706,.403);
float sat(float v){return clamp(v,0.,1.);}
float noise(vec2 p){return texture2D(uNoise,(p+.5)/128.).r;}
float tap(vec2 uv,float y){
 vec2 rg=texture2D(uShadow,uv).rg;
 float level=dot(rg,vec2(255.,1.))*2.2-280.;
 return smoothstep(.075,.22,level-y);
}
float visibility(vec3 world,vec3 n){
 if(uShadowPixel<.00001)return 1.;
 vec3 q=world-uShadowBase;
 vec2 coord=(q.xz-q.y*LIGHT_SLOPE)/160.;
 float border=max(abs(coord.x),abs(coord.y));
 if(border>=.492)return 1.;
 vec2 uv=coord+.5;
 float y=q.y+.11*(1.-abs(n.y));
 vec2 a=uShadowPixel*vec2(.94,.36),b=vec2(-a.y,a.x);
 float shadow=.24*tap(uv,y)+.19*(tap(uv+a,y)+tap(uv-a,y)+tap(uv+b,y)+tap(uv-b,y));
 return 1.-shadow*(1.-smoothstep(.326,.492,border));
}
float cloudField(vec2 p){
 mat2 r=mat2(1.65,1.19,-1.19,1.65);
 float s=noise(p)*.50; p=r*p;
 s+=noise(p)*.26; p=r*p; s+=noise(p)*.136;
 p=r*p; s+=noise(p)*.068;return s+.036*noise(r*p);
}
vec3 sky(vec3 dir){
 float h=max(0.,dir.y),toward=sat(dot(dir,L));
 vec3 horizon=mix(vec3(.904,.772,.697),vec3(.957,.758,.589),toward);
 vec3 color=mix(horizon,vec3(.295,.581,.803),smoothstep(-.02,.34,h));
 color=mix(color,vec3(.066,.259,.502),smoothstep(.23,.82,h));
 return color+vec3(.34,.173,.054)*pow(toward,10.)+vec3(.367,.257,.109)*pow(toward,154.);
}
vec3 atmosphere(vec3 dir){
 float h=max(dir.y,0.),shine=sat(dot(dir,L));
 vec2 uv=dir.xz/(h+.12)*1.93+vec2(.006,-.002)*uTime;
 float density=cloudField(uv);
 float cover=smoothstep(.443,.61,density)*smoothstep(.012,.128,h);
 vec3 tint=mix(vec3(.99,.857,.765),vec3(.91,.947,.989),smoothstep(.07,.5,h));
 float lit=noise(uv-L.xz*.17)-noise(uv+L.xz*.17);
 vec3 cumulus=mix(vec3(.442,.515,.639),tint,sat(1.09-density*.85+lit*1.85));
 cumulus+=amber*(.26+.36*pow(shine,6.))*smoothstep(.63,.96,1.-density+.34);
 vec3 sk=mix(sky(dir),cumulus,cover*.87);
 float halo=pow(shine,48.)*.38+pow(shine,520.)*.37;
 sk+=vec3(1.,.674,.333)*halo*(1.-cover*.55);
 vec3 bright=max(sk-.76,0.);
 sk=min(sk,vec3(.76))+.24*bright/(.234+bright);
 sk+=vec3(.276,.115,.014)*pow(shine,64.)+vec3(.166,.137,.066)*pow(shine,652.);
 sk+=vec3(1.,.96,.79)*smoothstep(.999825,.99997,shine);
 return sk;
}
float bevel(vec2 p,vec2 halfSize,float r){
 vec2 b=abs(p)-halfSize+r;
 return length(max(b,0.))+min(0.,max(b.x,b.y))-r;
}
uniform mediump float uStudio,uGlass;
vec3 showroomLight(vec3 dir){
 float high=smoothstep(-.18,.86,dir.y);
 vec3 walls=mix(vec3(.051,.073,.098),vec3(.482,.578,.662),high);
 float line=abs(dir.y-.321-.062*dir.x);
 float bank=(1.-smoothstep(.027,.059,line))*smoothstep(.25,.51,abs(dir.z));
 float overhead=(1.-smoothstep(.054,.14,abs(abs(dir.x)-.51)))*smoothstep(.45,.76,dir.y);
 vec3 boxes=vec3(.76,.866,1.)*bank+vec3(1.,.955,.91)*overhead;
 float rim=exp(-abs(dir.y-.003)*23.);
 return walls+boxes+vec3(.201,.259,.302)*rim;
}
vec3 bayBackground(vec3 dir){
 vec2 at=uEye.xz+dir.xz*uEye.y/max(.00001,-dir.y);
 float r=length(at);
 float wall=1.-smoothstep(4.9,13.,r);
 vec3 background=mix(vec3(.023,.044,.075),vec3(.203,.279,.359),.67+.33*dir.z);
 background+=vec3(.214,.202,.185)*exp(-abs(dir.y+.051)*8.);
 vec3 floorColor=vec3(.065,.095,.128)+vec3(.213,.261,.299)*smoothstep(1.34,6.,r);
 floorColor+=noise(at*21.)*.016;
 float ring=1.-smoothstep(.009,.037,abs(r-3.18));
 floorColor+=vec3(.236,.281,.319)*ring;
 float cut=bevel(at,vec2(1.,2.11),.52);
 floorColor*=.34+.66*smoothstep(-.12,.532,cut);
 return mix(background,floorColor,wall);
}
void main(){
 if(uKind<-.5&&uKind>-1.5){
  if(vCol.r< -1.5&&vCol.r> -3.5&&texture2D(uFir,vCol.gb).a<.39)discard;
  float level=(vWorld.y+280.)/2.2;
  gl_FragColor=vec4(floor(level)/255.,fract(level),0.,1.);return;
 }
 if(uKind>6.5){
  float edge=1.-smoothstep(.56,1.,abs(vCol.r));
  float dust=noise(vWorld.xz*17.);
  gl_FragColor=vec4(.046,.048,.057,vCol.g*edge*(.74+.33*dust));return;
 }
 if(uKind>4.5){
  float rad=dot(vCol.xy,vCol.xy);
  if(uKind>5.5){
   float pulse=.68+.32*sin(uTime*47.+vLocal.x*14.);
   gl_FragColor=vec4(mix(vec3(.79,.975,1.),vec3(.047,.33,1.),smoothstep(.0,.19,rad)),exp(-rad*4.7)*pulse);
  }else{
   float bloom=(exp(-rad*4.)*(vCol.b>.5?.21:.19)+.078*exp(-rad*1.9))*(1.+.254*uContact.y+.221*uContact.x);
   gl_FragColor=vec4(1.,.047,.018,bloom);
  }
  return;
 }
 vec3 V=normalize(uEye-vWorld);
 if(uKind>3.5&&uKind<4.5){gl_FragColor=vec4(uStudio>.5?bayBackground(-V):atmosphere(-V),1.);return;}
 if(uKind>1.5&&uKind<2.5){
  vec2 p=vLocal.xz;
  float base=1.-smoothstep(-.22,.38,bevel(p,vec2(1.01,2.24),.31));
  vec2 sunDir=uContact.xy;
  float soft=.16+uContact.z*.09;
  float proj=1.-smoothstep(-soft,soft,bevel(p-sunDir*.35,vec2(.981,2.10),.37));
  proj=max(proj,1.-smoothstep(-soft,soft,bevel(p-sunDir*.65,vec2(.906,1.87),.43)));
  proj=max(proj,1.-smoothstep(-soft,soft,bevel(p-sunDir*.82,vec2(.79,1.59),.46)));
  proj=max(proj,1.-smoothstep(-soft,soft,bevel(p-sunDir,vec2(.71,1.25),.34)));
  float occ=visibility(vWorld,vec3(0.,1.,0.));
  float alpha=max(base*.94,proj*.6*occ)/(1.+uContact.z*.53);
  gl_FragColor=vec4(.016,.023,.044,alpha);return;
 }
 if(uKind>2.5&&uKind<3.5){
  float age=uContact.z;
  vec2 o=vLocal.xz;
  vec2 uv=o*2.47+vec2(uContact.x,-age*2.8);
  float n=noise(uv)*.58+noise(uv*2.17+age)*.29+noise(uv*5.3)*.13;
  float density=1.-smoothstep(.055,.943,length(o)+.52*(.5-n));
  float a=density*(.17+.32*n)*(.29+uContact.y*.74)*(1.-smoothstep(.07,1.,age));
  float luma=sat(.4+.4*n+.21*o.y);
  gl_FragColor=vec4(mix(vec3(.497,.55,.626),vec3(1.,.962,.895),luma),a);
  return;
 }
 vec3 c=vCol;vec2 p=vWorld.xz;
 float d=length(vWorld-uEye),detail=1.-smoothstep(38.,150.,d);
 vec3 N=normalize(vNormal+vec3(0.,.00001,0.));if(dot(N,V)<0.)N=-N;
 vec3 R=reflect(-V,N);
 float light=visibility(vWorld,N),sun=max(0.,dot(N,L)),glint=sat(dot(R,L));
 float facing=sat(dot(N,V)),fresnel=pow(1.-facing,4.);
 if(uKind>.5){
  float chroma=max(c.r,max(c.g,c.b))-min(c.r,min(c.g,c.b));
  bool blackPaint=abs(c.r-.052)<.002&&abs(c.b-.075)<.002;
  bool glass=abs(c.b-.139)<.003&&c.r<.055;
  bool paint=blackPaint||chroma>.165||abs(c.r-.65)<.002;
  vec3 reflected=atmosphere(R);
  float hills=.032+.067*noise(R.xz*5.+p*.014)+.075*noise(R.xz*27.+p*.045);
  float horizon=smoothstep(hills-.032,hills+.018,R.y);
  vec3 landscape=mix(vec3(.115,.155,.184),vec3(.045,.089,.102),smoothstep(-.37,.02,R.y));
  landscape+=vec3(.24,.265,.259)*exp(-abs(R.y+.165-.047*noise(p*.28+R.xz*6.))*49.);
  vec3 env=mix(landscape,reflected,horizon);
  vec4 scene=textureCube(uScenery,R);
  float mask=(1.-smoothstep(.4,.694,abs(R.y)))*smoothstep(-.69,-.16,R.y);
  env=mix(env,scene.rgb,mask*scene.a*.89);
  if(uStudio>.5)env=showroomLight(R);
  float spec=pow(glint,92.)*.53+pow(glint,510.)*1.45;
  float edge=pow(1.-facing,2.);
  if(vCol.r<-.5){
   // Alloy rolled edges, perforated grilles, layered LED lenses and woven undertrays.
   if(vCol.r< -10.5){
    c=vec3(.009,.012,.018)+.018*pow(facing,3.);
   }else if(vCol.r< -9.5){
    float radius=length(vLocal.yz);
    float angle=atan(vLocal.z,vLocal.y);
    float row=floor(radius*37.);
    vec2 grid=fract(vec2(radius*37.,angle*5.73+row*.076))-.5;
    float drilled=smoothstep(.09,.202,length(grid));
    c=vec3(.226,.24,.253)*(.23+.62*drilled)+.041*sin(radius*1256.)+env*.125;
   }else if(vCol.r< -8.5){
    float angle=atan(vLocal.z,vLocal.y);
    float bands=abs(fract(vLocal.x*20.)-.5);
    float pattern=abs(fract(angle*16.+vLocal.x*6.)-.5);
    float grain=noise(vec2(vLocal.x,angle)*265.);
    float depth=smoothstep(.055,.145,min(bands,pattern+.052));
    float wall=abs(N.x);
    float raised=sin(angle*84.)*smoothstep(.298,.31,length(vLocal.yz));
    c=vec3(.036,.039,.046)*(.83+.4*grain+.3*sun);
    c+=vec3(.082,.095,.103)*edge+vec3(.023,.027,.035)*wall*(.7+.27*raised);
    c*=mix(.59+.52*depth,1.,wall);
   }else
   if(vCol.r< -7.5||abs(vCol.r+4.)<.25){
    vec4 mark=texture2D(uBadges,vCol.gb);
    if(mark.a<.31)discard;
    c=mark.rgb*(.8+.17*light)+.135*edge;
   }else if(vCol.r< -6.5){
    c=mix(vec3(.359,.004,.009),vec3(1.,.189,.063),uContact.y);
   }else if(vCol.r< -5.5){
    c=vec3(.428,.012,.018)+env*.12+vec3(.162,.008,.004)*edge+.43*spec;
   }else if(vCol.r< -4.5){
    vec2 uv=vec2(vLocal.x+vLocal.y,vLocal.y-vLocal.x+vLocal.z)*265.;
    float weave=sin(uv.x)*cos(uv.y);
    c=vec3(.053,.062,.074)*(.83+.28*weave)+env*(.143+.35*edge);
    c+=.072*pow(facing,7.)+.31*spec;
   }else if(vCol.r< -2.5){
    c=vec3(1.,.084,.013)+vec3(.13,.1,.03)*(uContact.y+uContact.x)+vec3(.12,.41,.105)*vCol.g;
   }else if(vCol.r< -1.5){
    c=(env*.788+.213+pow(facing,11.)*.201+spec*.78+.13*edge)*(1.-vCol.g);
    c+=vec3(.125,.118,.104)*smoothstep(.1,.93,N.y);
   }else{
    vec2 uv=vec2(vLocal.x,vLocal.y+vLocal.z*.92)*vec2(47.,53.);
    uv.x+=.5*mod(floor(uv.y),2.);
    vec2 u=abs(fract(uv)-.5);
    float hex=max(u.x,dot(u,vec2(.52,.866)));
    float wire=smoothstep(.269,.481,hex);
    float softness=smoothstep(4.,10.,d);
    c=mix(vec3(.022,.026,.033),vec3(.126,.143,.164),mix(wire,.32,softness));
    c+=env*(.046+.186*edge)+.052*wire*(.25+N.y);
   }
  }
  else if(glass){
   vec3 deep=vec3(.022,.053,.087)+vec3(.036,.055,.075)*max(0.,N.y);
   c=mix(deep,env,.312+.425*fresnel+.156*edge);
   c+=vec3(.143,.176,.218)*edge+vec3(1.,.82,.59)*spec*.48*light;
  }else if(paint){
   vec3 base=c*(vec3(.61,.665,.73)+vec3(.574,.485,.366)*sun*light+.13*max(0.,N.y));
   float coat=.082+.289*edge+.18*fresnel+(blackPaint?.19:.0);
   c=mix(base,env,coat);
   float band=exp(-abs(R.y-hills-.024)*24.);
   c+=vec3(.237,.256,.279)*band+vec3(.17,.208,.236)*edge;
   c+=vec3(1.,.855,.652)*spec*light;
   c+=.062*pow(glint,8.)*vec3(1.,.735,.442);
   c+=.023*max(0.,N.y)*noise(vLocal.xz*132.);
   // A second, tighter lobe for the clear coat above the metallic base.
   float strip=exp(-abs(R.y-.204-.05*sin(5.*R.x+R.z))*25.);
   float line=exp(-abs(R.y+.245)*48.);
   c+=vec3(.173,.211,.226)*(strip+line*.75)*(.53+edge);
   c+=vec3(.155,.172,.197)*edge+.315*pow(glint,274.)*light;
   c+=vec3(.045,.052,.061)*smoothstep(.19,.87,N.y);
   c=mix(c,env,.049+.073*fresnel);
  }else{
   float alloy=smoothstep(.22,.62,c.r);
   c*=.79+.39*sun*light+.18*max(0.,N.y);
   float carbon=1.-smoothstep(.023,.18,c.r);
   float weave=.5+.5*sin((vLocal.x+vLocal.z+vLocal.y)*172.)*sin((vLocal.x-vLocal.y+vLocal.z)*164.);
   c+=carbon*vec3(.036,.044,.054)*(.52+.61*weave+.69*edge);
   c=mix(c,env,.35*alloy+.115*edge);
   c+=.36*spec*alloy*light;
  }
  if(vCol.r>=0.)c*=(.856+.144*light)*(.813+.187*smoothstep(-.12,.61,vLocal.y));
  if(vCol.r>.98&&vCol.g<.11)c=vec3(1.,.115,.042)+vec3(0.,.23,.15)*pow(facing,9.);
  if(vCol.r>.91&&vCol.b>.985)c=vec3(.944,.973,1.);
 }
 else if(vCol.r< -6.5){
  float h=vCol.b;
  float wave=sin(h*12.566-1.57);
  vec3 steel=normalize(vec3(N.x,.785*wave,N.z));
  vec3 beam=reflect(-V,steel);
  float sheen=smoothstep(-.104,.31,beam.y);
  float rim=1.-smoothstep(.012,.069,min(h,1.-h));
  c=mix(vec3(.236,.26,.286),vec3(.665,.716,.735),sheen);
  c+=vec3(.187,.178,.143)*rim+.057*(noise(p*13.)-.5);
  c*=mix(vec3(.53,.653,.752),vec3(1.14,1.07,.99),light);
  c+=amber*.72*pow(sat(dot(beam,L)),39.)*light;
  c=mix(vec3(.54,.591,.604),c,1.-smoothstep(32.,122.,d));
 }
 else if(vCol.r< -5.5){
  vec2 uv=vCol.gb*vec2(3.95,2.9);
  float tile=noise(floor(uv));
  float ridge=.5+.5*cos(uv.x*6.283);
  float shingle=smoothstep(.015,.125,fract(uv.y))*(1.-.19*fract(uv.y));
  c=mix(vec3(.468,.189,.106),vec3(.864,.459,.253),tile);
  c*=mix(.841,(.628+.386*ridge)*(.692+.421*shingle),detail);
  c*=vec3(.512,.614,.719)+light*sun*vec3(.86,.68,.569);
 }
 else if(vCol.r< -4.5){
  vec2 uv=vCol.gb;
  vec2 edge=min(uv,1.-uv);
  float frame=min(min(edge.x,edge.y),min(abs(uv.x-.5)+.022,abs(uv.y-.76)+.021));
  float mask=1.-smoothstep(.029,.047,frame);
  float blind=smoothstep(.24,.254,uv.y)*step(.926,fract(uv.y*14.));
  float reflectivity=smoothstep(.37,.494,uv.y+R.y*.43+.059*noise(p*2.64));
  vec3 panes=mix(vec3(.047,.094,.108),vec3(.176,.348,.447),reflectivity);
  panes+=vec3(.156,.233,.276)*(smoothstep(.64,1.,uv.y)+fresnel);
  panes+=vec3(.44,.298,.14)*(-vCol.r-5.)+.067*blind*detail;
  c=mix(panes,vec3(.81,.805,.739),mask*detail);
  c*=vec3(.649,.755,.896)+vec3(.6,.464,.29)*light*sun;
  c+=amber*.46*pow(glint,65.)*light;
 }
 else if(vCol.r< -3.5){
  // Continuous local coordinates follow the racing surface through bends and forks.
  float u=vCol.g,z=vCol.b;
  float streak=noise(vec2(u*4.6,z*.03125))*.58+noise(vec2(u*1.2,z*.125))*.42;
  float rubber=smoothstep(.3,.77,streak);
  float grain=noise(p*4.)-.5;
  float pebble=noise(p*39.)-.5;
  float fine=1.-smoothstep(4.,23.,d);
  float patches=noise(p*.26)*.44+noise(p*.071)*.56;
  float edge=smoothstep(7.7,10.,abs(u));
  float wet=.75*patches+.25*noise(p*.85);
  float seam=abs(fract(u*.237+.004*grain+.003*noise(p*2.))-.5);
  float joint=(1.-smoothstep(.003,.014,seam))*detail;
  float aggregate=grain*.048*detail+pebble*.117*fine+(noise(p*14.)-.5)*.064*detail;
  vec3 tar=mix(vec3(.177,.186,.205),vec3(.317,.327,.346),patches);
  tar+=aggregate-.041*rubber-.021*joint-.03*edge+.015*(streak-.5);
  vec3 varnish=sky(R)*fresnel*(.058+.18*wet+.17*rubber)*(.76+.45*grain);
  float spec=pow(glint,21.)*.19+pow(glint,103.)*.53;
  c=tar*mix(vec3(.55,.66,.81),vec3(1.16,1.063,.998),light);
  c+=varnish*(.32+.68*light);
  c+=vec3(1.,.74,.46)*spec*light*(.26+wet*.65+grain*.357+pebble*fine*.57);
 }
 else if(vCol.r< -1.5){
  vec4 fir=texture2D(uFir,vCol.gb);
  if(fir.a<.37)discard;
  float hue=.83+.28*(-vCol.r-2.);
  c=fir.rgb*hue*mix(vec3(1.09,.964,.836),vec3(.53,.63,.82),vCol.b);
  c*=vec3(.572,.699,.735)+light*vec3(.803,.632,.404)*(.68+.4*sun);
  c+=light*vec3(.112,.089,.032)*pow(sat(dot(-V,L)),5.);
 }
 else if(vCol.r<-.5&&vCol.g>0.){
  float altitude=vCol.g;
  float coarse=noise(p*.036)*.60+noise(p*.113)*.29+noise(p*.35)*.11;
  float hill=smoothstep(.085,.392,1.-abs(N.y)+.32*(coarse-.481)+.164*smoothstep(163.,207.,altitude))*vCol.b;
  vec2 cliff=vec2(p.x*.785-p.y*.693,vWorld.y*.87+p.x*.092+p.y*.147);
  cliff+=vec2(3.86,3.23)*(noise(p*.126)-.5)+vec2(.12,.8)*noise(p*.495);
  float strata=noise(cliff*.23)*.64+noise(cliff*.89)*.28+noise(cliff*3.2)*.08;
  vec3 grass=mix(vec3(.074,.166,.123),vec3(.568,.596,.197),smoothstep(.158,.868,coarse));
  grass=mix(grass,vec3(.295,.425,.145),.57*(1.-vCol.b));
  vec3 stone=mix(vec3(.196,.18,.171),vec3(.67,.615,.525),smoothstep(.19,.82,strata));
  c=mix(grass,stone,hill);
  c=mix(vec3(.97,.825,.56),c,smoothstep(1.6,4.4,altitude+coarse-.5));
  c=mix(vec3(.81,.695,.517),c,smoothstep(.0,.7,altitude));
  c*=vec3(.617,.727,.802)+light*vec3(.94,.774,.516)*sun+.108*abs(N.y)+.18*detail*(noise(p*4.78)-.5);
 }
 else if(vCol.r<-.5){
  float dep=-vCol.g;
  float foam=noise(p*.28+uTime*vec2(.071,-.04));
  float swell=noise(p*vec2(.109,.403)+vec2(uTime*.102,.0));
  float wave=sin(dot(p,vec2(.34,.75))+uTime*.91+4.9*foam);
  float small=noise(p*vec2(.75,3.1)+vec2(-.1,.13)*uTime)-.5;
  float calm=1.-smoothstep(45.,360.,d);
  float ripple=((swell-.5)+wave*.19+small*.74)*calm;
  vec3 W=normalize(vec3(.115*ripple,1.,((foam-.5)*.216+.18*small)*calm));
  vec3 ray=reflect(-V,W);
  vec3 sea=mix(vec3(.031,.725,.701),vec3(.021,.227,.369),smoothstep(.41,13.,dep+.75*ripple));
  float fr=.043+.42*pow(1.-sat(dot(W,V)),4.);
  c=mix(sea,sky(ray),fr);
  float crests=abs(dep-.19-.35*foam+.11*wave);
  c=mix(c,vec3(.94,.994,.924),smoothstep(.34,.79,foam)*(1.-smoothstep(.03,.52,crests)));
  c+=vec3(1.,.854,.59)*pow(sat(dot(ray,L)),235.)*1.94;
  c=mix(c,vec3(.12,.406,.523),.24*(1.-calm));
  c+=vec3(.021,.072,.085)*ripple;
  c*=.79+.21*light;
 }
 else{
  vec3 tint=vec3(.584,.675,.749)+light*vec3(.795,.621,.437)*sun+.108*max(0.,N.y);
  bool roadPaint=abs(N.y)>.965&&vCol.r>.74;
  if(roadPaint){
   float grit=noise(p*4.3)*.11+noise(p*23.)*.099;
   c*=mix(vec3(.43,.526,.65),vec3(1.035,.97,.86),light)*(.869+grit);
   c+=light*amber*pow(glint,62.)*.28;
  }else if(vCol.r>.385&&vCol.r<.57&&vCol.g<vCol.r&&vCol.b<vCol.g&&abs(N.y)<.98){
   vec2 rock=vec2(p.x+p.y*.79,vWorld.y*1.52+p.x*.248+p.y*.15);
   rock+=vec2(.84,.496)*(noise(p*.925)-.5);
   float veins=noise(rock*.32)+.53*noise(rock*1.8);
   float cuts=smoothstep(.087,1.35,veins);
   c=mix(vec3(.181,.17,.15),vec3(.663,.573,.474),cuts);
   c*=tint*(.82+.29*noise(rock*3.4)+.19*noise(rock*14.)*detail);
  }else if(vCol.g>vCol.r*1.22&&vCol.g>vCol.b*1.18){
   c*=tint*(.518+.484*noise(p*.24)+.264*noise(p*2.1)*detail);
   c+=vec3(.046,.069,.007)*(noise(p*7.)-.5)*detail;
  }else if(vCol.b>vCol.r*1.25&&vCol.g>vCol.r*1.15&&vCol.r>.085){
   c=mix(c*tint,sky(R),.248+.38*fresnel)+amber*light*pow(glint,60.)*.6;
  }else{
   c*=tint;
   if(vCol.r>.35&&abs(vCol.r-vCol.b)<.08){
    c+=.091*fresnel+amber*(.24*pow(glint,52.)+.021)*light;
    if(abs(N.y)<.95)c*=.872;
   }
  }
  if(vCol.b>.85&&vCol.r<.064)c=max(c,vec3(.032,.918,1.));
  if(vCol.r>.981&&vCol.g>.386&&vCol.b<.1)c=max(c,vCol*.951);
 }
 float mist=1.-exp(-d*mix(.00157,.000169,smoothstep(200.,850.,uEye.y)));
 float ray=sat(dot(-V,L));
 vec3 haze=mix(vec3(.656,.755,.837),vec3(1.,.797,.614),pow(ray,5.));
 c=mix(c,haze,mist*(.36+.54*mist));
 c+=amber*.135*pow(ray,16.)*smoothstep(13.,94.,d);
 c=clamp(c,0.,1.);
 c=mix(c,c*c*(3.-2.*c),.19);
 if(uStudio>1.5)c=mix(bayBackground(-V),c,.29*(1.-smoothstep(.01,1.,-vWorld.y)));
 gl_FragColor=vec4(c,uGlass>.5?clamp(.568+.32*fresnel+.12*glint,.54,.948):1.);
}
`));
 gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));gl.useProgram(program);const noiseTex=gl.createTexture();gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,noiseTex);const noiseData=new Uint8Array(128*128);let noiseSeed=123456789;for(let i=0;i<noiseData.length;i++){noiseSeed=(Math.imul(noiseSeed,1664525)+1013904223)>>>0;noiseData[i]=noiseSeed>>>24}gl.texImage2D(gl.TEXTURE_2D,0,gl.LUMINANCE,128,128,0,gl.LUMINANCE,gl.UNSIGNED_BYTE,noiseData);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.REPEAT);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.REPEAT);gl.uniform1i(gl.getUniformLocation(program,'uNoise'),0);
 const pos=gl.getAttribLocation(program,'aPos'),col=gl.getAttribLocation(program,'aCol'),normalAttr=gl.getAttribLocation(program,'aNormal'),vp=gl.getUniformLocation(program,'uVP'),model=gl.getUniformLocation(program,'uModel'),eye=gl.getUniformLocation(program,'uEye'),timeUniform=gl.getUniformLocation(program,'uTime'),kindUniform=gl.getUniformLocation(program,'uKind');
 const I=new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
 function mesh(){const a=[];return {a,tri(p,q,r,c){for(const v of [p,q,r])a.push(...v,...c)},quad(p,q,r,s,c){this.tri(p,q,r,c);this.tri(p,r,s,c)},box(x,y,z,w,h,d,c){const x1=x+w,y1=y+h,z1=z+d;this.quad([x,y,z],[x1,y,z],[x1,y1,z],[x,y1,z],c.map(v=>v*.73));this.quad([x,y,z1],[x1,y,z1],[x1,y1,z1],[x,y1,z1],c.map(v=>v*.91));this.quad([x,y,z],[x,y,z1],[x,y1,z1],[x,y1,z],c.map(v=>v*.82));this.quad([x1,y,z],[x1,y,z1],[x1,y1,z1],[x1,y1,z],c.map(v=>v*.9));this.quad([x,y1,z],[x1,y1,z],[x1,y1,z1],[x,y1,z1],c)}}}
 function buffer(m,smooth=false){
 const a=m.a, count=a.length/6,out=new Float32Array(count*9),faces=[],groups=new Map();
 const unit=v=>{const l=Math.hypot(...v)||1;return v.map(x=>x/l)};
 const key=i=>[a[i*6],a[i*6+1],a[i*6+2]].map(x=>Math.round(x*10000)).join(',');
 for(let i=0;i<count;i+=3){const j=i*6,u=[a[j+6]-a[j],a[j+7]-a[j+1],a[j+8]-a[j+2]],v=[a[j+12]-a[j],a[j+13]-a[j+1],a[j+14]-a[j+2]],n=unit([u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]);faces.push(n);
 if(smooth)for(let k=i;k<i+3;k++){const id=key(k);if(!groups.has(id))groups.set(id,[]);groups.get(id).push(n)}}
 for(let i=0;i<count;i++){let n=faces[Math.floor(i/3)];if(smooth){const sum=[0,0,0];for(const q of groups.get(key(i))||[]){const d=n[0]*q[0]+n[1]*q[1]+n[2]*q[2];if(d>.50||d<-.5&&Math.abs(a[i*6])<.0001)for(let k=0;k<3;k++)sum[k]+=q[k]*(d<0?-1:1)}n=unit(sum)}out.set(a.slice(i*6,i*6+6),i*9);out.set(n,i*9+6)}
 const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,out,gl.STATIC_DRAW);return {b,n:count}
 }
 const world=mesh(),smokeM=mesh(),shadowM=mesh(),skyM=mesh();for(let j=0;j<16;j++)for(let k=0;k<32;k++){const pt=(a,b)=>{const p=a*Math.PI/16,q=b*TAU/32;return [Math.sin(p)*Math.cos(q)*500,Math.cos(p)*500,Math.sin(p)*Math.sin(q)*500]};skyM.quad(pt(j,k),pt(j,k+1),pt(j+1,k+1),pt(j+1,k),[.5,.7,.9])}
 function P(t,o,h=0){return [t.x+t.rx*o,t.y+h,t.z+t.rz*o]}
 function strip(a,b,l,r,h,c){world.quad(P(a,l,h),P(a,r,h),P(b,r,h),P(b,l,h),c)}
 // Pack scenery directly into spatial tiles, avoiding a second full CPU copy of the island.
 const tiles=new Map();let roadside=false;
 world.tri=function(a,b,c,col,cb=col,cc=col){
  const x=(a[0]+b[0]+c[0])/3,z=(a[2]+b[2]+c[2])/3;
  const key=Math.abs(b[0]-a[0])+Math.abs(c[2]-a[2])>450?'sea':roadside?1e6+Math.floor(x/74)*1024+Math.floor(z/74):Math.floor(x/164)*1024+Math.floor(z/164);
  let tile=tiles.get(key);
  if(!tile){tile={roadside,loX:Infinity,hiX:-Infinity,loZ:Infinity,hiZ:-Infinity,sx0:Infinity,sx1:-Infinity,sz0:Infinity,sz1:-Infinity,blocks:[],n:0};tiles.set(key,tile)}
  const ax=b[0]-a[0],ay=b[1]-a[1],az=b[2]-a[2],bx=c[0]-a[0],by=c[1]-a[1],bz=c[2]-a[2];
  const nx=ay*bz-az*by,ny=az*bx-ax*bz,nz=ax*by-ay*bx,l=1/(Math.sqrt(nx*nx+ny*ny+nz*nz)||1);
  if(!(tile.n%13824))tile.blocks.push(new Float32Array(13824));
  const buf=tile.blocks[tile.blocks.length-1];
  for(let i=0;i<3;i++){
   const v=i===0?a:i===1?b:c,rgb=i===0?col:i===1?cb:cc;
   tile.loX=Math.min(tile.loX,v[0]);tile.hiX=Math.max(tile.hiX,v[0]);
   tile.loZ=Math.min(tile.loZ,v[2]);tile.hiZ=Math.max(tile.hiZ,v[2]);
   const sx=v[0]-sunSlope[0]*v[1],sz=v[2]-sunSlope[1]*v[1];
   tile.sx0=Math.min(tile.sx0,sx);tile.sx1=Math.max(tile.sx1,sx);
   tile.sz0=Math.min(tile.sz0,sz);tile.sz1=Math.max(tile.sz1,sz);
   let k=tile.n%13824;tile.n+=9;
   buf[k++]=v[0];buf[k++]=v[1];buf[k++]=v[2];
   buf[k++]=rgb[0];buf[k++]=rgb[1];buf[k++]=rgb[2];
   buf[k++]=nx*l;buf[k++]=ny*l;buf[k]=nz*l
  }
 };
 function worldBuffers(){
  const chunks=[];
  for(const [key,t] of tiles){
   const data=new Float32Array(t.n);
   for(let k=0;k<t.blocks.length;k++)data.set(t.blocks[k].subarray(0,t.n-k*13824),k*13824);
   const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,data,gl.STATIC_DRAW);
   chunks.push({b,n:t.n/9,roadside:t.roadside,sx0:t.sx0,sx1:t.sx1,sz0:t.sz0,sz1:t.sz1,x:(t.loX+t.hiX)/2,z:(t.loZ+t.hiZ)/2,r:Math.hypot(t.hiX-t.loX,t.hiZ-t.loZ)/2+8,global:key==='sea'});
   t.blocks.length=0
  }
  tiles.clear();return chunks
 }
 const rand=i=>{const x=Math.sin(i*127.1+74.7)*43758.5453;return x-Math.floor(x)};
 const waterY=0;
 const ease=(lo,hi,x)=>{const t=clamp((x-lo)/(hi-lo),0,1);return t*t*(3-2*t)};
 let firTex=null;
 if(!studio){
 world.quad([-5500,-.24,-5500],[5500,-.24,-5500],[5500,-.24,5500],[-5500,-.24,5500],[-1,-18,1]);
 // Signed shoreline with shallow water and several small rocky outcrops.
 function shoreline(x,z){
  let inside=false,best=1e8;
  for(let i=0,j=coast.length-1;i<coast.length;j=i++){
   const p=coast[j],q=coast[i],dx=q.x-p.x,dz=q.z-p.z;
   if((p.z>z)!==(q.z>z)&&x<p.x+(z-p.z)*dx/dz)inside=!inside;
   const f=clamp(((x-p.x)*dx+(z-p.z)*dz)/(dx*dx+dz*dz),0,1);
   const u=x-p.x-dx*f,v=z-p.z-dz*f;best=Math.min(best,u*u+v*v)
  }
  const shore=(inside?1:-1)*Math.sqrt(best);
  const shelf=Math.max(shore,44-Math.hypot((x-785)*.72,z-162),33-Math.hypot(x-767,(z+356)*.62),48-Math.hypot(x+455,(z-604)*.67),36-Math.hypot((x+738)*.74,z+360));
  return shelf+6*Math.sin(.071*x+.019*z)*Math.cos(.05*z)+3*Math.sin(.15*z-.12*x)+1.8*Math.sin(.22*x+.33*z)
 }
 const stride=10,nx=196,nz=182,x0=-1050,z0=-910;
 // Stamp the road into a continuous height field before adding forests and cliff faces.
 const field=new Array((nx+1)*(nz+1));
 for(let j=0;j<=nz;j++)for(let i=0;i<=nx;i++){
  const x=x0+i*stride,z=z0+j*stride;
  field[j*(nx+1)+i]={x,z,d:1e6,level:0}
 }
 for(let k=0;k<C.segments;k++){
  const a=points[k],bx=Math.round((a.x-x0)/stride),bz=Math.round((a.z-z0)/stride),gap=median(a.s);
  for(let j=Math.max(0,bz-12);j<=Math.min(nz,bz+12);j++)for(let i=Math.max(0,bx-12);i<=Math.min(nx,bx+12);i++){
   const cell=field[j*(nx+1)+i],dx=cell.x-a.x,dz=cell.z-a.z;
   const dist=Math.sqrt(dx*dx+dz*dz)-gap;
   if(dist<cell.d){cell.d=dist;cell.level=a.y}
  }
 }
 function terrain(){
  for(const v of field){
   const {x,z,d,level}=v,sea=shoreline(x,z);
   const summit=Math.hypot((x+14)*.94,z-10),spur=Math.hypot(x+358,z-216);
   const rough=10*Math.sin(x*.029+1.6*Math.sin(z*.017))*Math.cos(z*.038+Math.sin(x*.026))+4*Math.cos(x*.066+1.2*Math.sin(z*.049))*Math.sin(z*.078+x*.025)+2*Math.sin(x*.14-Math.sin(z*.17))*Math.cos(z*.119+.037*x);
   const peak=194*(1-ease(5,606,summit))+42*Math.exp(-summit*summit/5300);
   const ridge=43*Math.exp(-spur*spur/8200)+21*Math.exp(-((x-430)**2+(z-224)**2)/10500);
   const base=7+peak+ridge+rough*(.41+.59*ease(2,95,peak))+6*Math.sin(x*.012)*Math.cos(z*.019);
   const natural=sea<0?sea*.12:mix(sea*.117,Math.max(4,base),ease(9,92,sea));
   const y=mix(level-1.45,natural,ease(21,91,d));
   const edge=Math.min(x-x0,z-z0,x0+stride*nx-x,z0+stride*nz-z);
   v.p=[x,Math.max(0,y),z];v.c=[-1,mix(-16,y,ease(0,46,edge)),ease(20,56,d)]
  }
  for(let j=0;j<nz;j++)for(let i=0;i<nx;i++){
   const k=j*(nx+1)+i,a=field[k],b=field[k+1],c=field[k+nx+2],d=field[k+nx+1];
   world.tri(a.p,b.p,c.p,a.c,b.c,c.c);world.tri(a.p,c.p,d.p,a.c,c.c,d.c);
   if(a.d<24||a.p[1]<7.2||a.p[1]>188||Math.max(Math.abs(a.p[1]-b.p[1]),Math.abs(a.p[1]-d.p[1]))>7)continue;
   const density=.211+.177*Math.sin(i*.27+j*.15)+.167*Math.cos(j*.38-i*.072);
   if(rand(190+k)<density)pine(a.x,a.p[1]-.8,a.z,5.7+rand(k+3)*11.8,k)
  }
  field.length=0
 }
 // Three branch silhouettes and one narrow pine share a mipmapped foliage atlas.
 function needleAtlas(){
  const atlas=document.createElement('canvas');atlas.width=1024;atlas.height=512;
  const g=atlas.getContext('2d',{willReadFrequently:true}),tex=gl.createTexture();
  let seed=2107;
  const random=()=>{seed=Math.imul(1664525,seed)+1013904223|0;return (seed>>>0)/4294967296};
  const branch=(x,y,X,Y,w,color)=>{
   g.strokeStyle=color;g.lineWidth=w;g.beginPath();g.moveTo(x,y);g.lineTo(X,Y);g.stroke()
  };
  for(let i=0;i<4;i++){
   const cx=i*256+128,stretch=[.83,1,.98,.69][i],droop=[.5,.16,.36,.93][i];
   g.beginPath();g.moveTo(cx-5,512);g.lineTo(cx,21);g.lineTo(cx+5,512);g.fillStyle='#513b27';g.fill();
   for(let j=0;j<144;j++){
    const f=j/144,y=448-427*f+random()*11,x=cx+4*Math.sin(f*6+i)+(random()-.5)*14;
    const sign=j%2?1:-1;
    const span=sign*(9+stretch*(98+13*Math.sin(43*f))*(1-f)**.76)*(.34+.60*random());
    const drop=Math.abs(span)*droop;
    const value=Math.round(40+random()*37+f*29);
    branch(cx,y,x+span,y+drop*.62,2.3,'#384023');
    for(let k=0;k<19;k++){
     const t=k/19,px=x+span*t,py=y+drop*(t-.35*t*t)-4*t;
     const size=(.33+random())*(12+10*(1-f))*(1-.39*t);
     const dx=(.18+random()*.6)*size*sign,dy=size*(droop-1.02+random()*1.53)-4*t;
     const v=Math.round(value*(.82+.4*t+.15*random()));
     const color='rgb('+Math.round(v*.61)+','+v+','+Math.round(v*.48)+')';
     branch(px,py,px+dx,py+dy,3.6,color);
     g.beginPath();g.strokeStyle=color;g.lineWidth=1.84;
     for(let n=0;n<7;n++){
      const u=random(),X=px+dx*u,Y=py+dy*u;
      g.moveTo(X,Y);g.lineTo(X+sign*random()*10,Y+random()*16-10)
     }
     g.stroke()
    }
   }
  }
  gl.activeTexture(gl.TEXTURE3);gl.bindTexture(gl.TEXTURE_2D,tex);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,atlas);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
  gl.generateMipmap(gl.TEXTURE_2D);gl.uniform1i(gl.getUniformLocation(program,'uFir'),3);
  gl.activeTexture(gl.TEXTURE0);return tex
 }
 firTex=needleAtlas();
 function pine(x,y,z,h,k){
  const tint=rand(k+93),w=h*(.224+.068*tint),phase=rand(k)*6.28,variant=Math.floor(rand(k+67)*4);
  const tone=-2-.7*tint;
  const a=[tone,(variant+.01)*.25,.996],b=[tone,(variant+.99)*.25,.996];
  const c=[tone,b[1],.004],d=[tone,a[1],.004];
  const planes=qualityCap<=1?2:3;
  for(let n=0;n<planes;n++){
   const dir=phase+n*Math.PI/planes,dx=Math.cos(dir)*w,dz=Math.sin(dir)*w;
   const p=[x-dx,y,z-dz],q=[x+dx,y,z+dz],r=[x+dx,y+h,z+dz],s=[x-dx,y+h,z-dz];
   world.tri(p,q,r,a,b,c);world.tri(p,r,s,a,c,d)
  }
 }
 terrain();
 const shoulder=o=>o+Math.sign(o)*3.3;function Q(t,o,h=0){return P(t,shoulder(o)+Math.sign(o)*t.split,h)}
 function at(t,o,h,along=0){o=shoulder(o)+Math.sign(o)*t.split;return [t.x+t.rx*o+t.tx*along,t.y+h,t.z+t.rz*o+t.tz*along]}
 function sideStrip(a,b,l,r,h,c){world.quad(Q(a,l,h),Q(a,r,h),Q(b,r,h),Q(b,l,h),c)}
 function beach(t,offset,y){const p=Q(t,offset);p[1]=y;return p}
 function localBox(t,o,h,along,w,height,d,c){const v=(x,y,z)=>at(t,o+x,h+y,along+z);world.quad(v(-w/2,0,-d/2),v(w/2,0,-d/2),v(w/2,height,-d/2),v(-w/2,height,-d/2),c.map(x=>x*.76));world.quad(v(-w/2,0,d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c.map(x=>x*.91));world.quad(v(-w/2,0,-d/2),v(-w/2,0,d/2),v(-w/2,height,d/2),v(-w/2,height,-d/2),c.map(x=>x*.83));world.quad(v(w/2,0,-d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(w/2,height,-d/2),c.map(x=>x*.94));world.quad(v(-w/2,height,-d/2),v(w/2,height,-d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c)}
 function palm(t,o,h,i){
 const p=at(t,o,h),height=5.8+rand(i)*2.8,lean=(rand(i+8)-.5)*2.0;
 const trunk=(f,k)=>{const th=k*TAU/7,r=.19*(1-.55*f)+.08*Math.pow(1-f,8);return [p[0]+lean*f*f+Math.cos(th)*r,p[1]+height*f,p[2]+Math.sin(th)*r]};
 for(let l=0;l<12;l++)for(let k=0;k<7;k++){const c=.76+rand(i+l*3+k)*.26;world.quad(trunk(l/12,k),trunk(l/12,k+1),trunk((l+1)/12,k+1),trunk((l+1)/12,k),[.49*c,.36*c,.24*c])}
 const base=[p[0]+lean,p[1]+height,p[2]];
 for(let j=0;j<14;j++){const a=j*TAU/14+i*.43,dx=Math.cos(a),dz=Math.sin(a),len=2.82+rand(j+i)*1.76,lift=.8+rand(j+i+5)*1.67;
 const rib=f=>[base[0]+dx*len*f,base[1]+Math.sin(f*Math.PI)*lift-f*f*(.65+rand(i+j)*.9),base[2]+dz*len*f];
 for(let n=0;n<18;n++){const f=n/18,g=(n+1)/18,A=rib(f),B=rib(g),w=.045*(1-f);world.quad([A[0]+dz*w,A[1],A[2]-dx*w],[A[0]-dz*w,A[1],A[2]+dx*w],[B[0]-dz*w,B[1],B[2]+dx*w],[B[0]+dz*w,B[1],B[2]-dx*w],[.28,.43,.14]);
 if(n>0)for(const side of [-1,1]){const width=(.11+.78*Math.sin(f*Math.PI))*(1.02+.1*rand(j+i+n))*side;const tip=[A[0]+dz*width+dx*.35,A[1]-.31-.52*f-.31*rand(j+n),A[2]-dx*width+dz*.35];world.tri(A,B,tip,[.14+rand(i+n)*.19,.322+rand(j+n)*.24,.074],[.12,.34,.085],[.47,.594,.128]);}}
 }
 }
 // UVs ride in the two free material channels. These stay in the existing scenery batches.
 function surfacePanel(A,B,C,D,material,w=1,h=1){
  const a=[material,0,0],b=[material,w,0],c=[material,w,h],d=[material,0,h];
  world.tri(A,B,C,a,b,c);world.tri(A,C,D,a,c,d)
 }
 function villa(t,o,i,hotel){
  const w=hotel?14:9+rand(i)*3,d=hotel?25:10+rand(i+1)*5;
  const floors=hotel?4:1+(i%2),height=floors*3.1,base=-.35,top=height+base;
  const wall=hotel?[.94,.958,.935]:[[.94,.84,.658],[.969,.936,.826],[.93,.703,.528],[.975,.94,.846]][Math.floor(rand(i+6)*4)];
  const cream=[.96,.927,.833],wood=[.275,.157,.094],sea=[.094,.261,.256],trim=i%3?sea:wood;
  const left=o-w/2,front=-d/2;
  localBox(t,o,base-4,0,w,height+4,d,wall);
  localBox(t,o,base-.3,0,w+.12,.79,d+.12,[.496,.437,.355]);
  localBox(t,o,top-.21,0,w+.24,.15,d+.24,cream);
  localBox(t,o,top-.044,0,w+.86,.224,d+.86,hotel?cream:wood);
  const groups=Math.floor(d/3),cols=Math.floor(w/3);
  const canopy=!hotel&&rand(i+44)>.36;
  for(let fl=0;fl<floors;fl++){
   const y=base+fl*3.1+.67;
   if(fl) localBox(t,o,y-.76,0,w+.32,.16,d+.32,cream);
   for(let j=0;j<groups;j++){
    const z=d*((j+.5)/groups-.5),door=!fl&&j===Math.floor(groups/2);
    const x=left-.087,b=door?base:y-.16,r=hotel?1.16:.83;
    const pane=(u,v)=>at(t,x,v,z+u);
    surfacePanel(pane(-r,b),pane(r,b),pane(r,y+1.83),pane(-r,y+1.83),-5-.17*rand(i+fl+j));
    localBox(t,x,y+1.83,z,.26,.092,2*r+.23,cream);
    if(!door)localBox(t,x,b-.09,z,.39,.12,2*r+.23,cream);
    if(hotel){
     localBox(t,left-.65,b-.28,z,1.38,.18,2.91,cream);
     localBox(t,left-1.31,b-.12,z,.07,.78,2.84,[.19,.351,.418]);
     localBox(t,left-1.31,b+.66,z,.1,.079,2.84,[.821,.836,.8]);
     localBox(t,left-.76,b-.13,z-1.44,1.16,2.94,.109,cream)
    }else if(canopy&&fl===0){
     const a=(s,u)=>at(t,x-u*1.24,y+1.96-u*.48,z+s);
     for(let n=0;n<9;n++){
      const k=-1.26+.28*n,c=(n%2)?cream:i%2?[.77,.26,.14]:sea;
      world.quad(a(k,0),a(k+.28,0),a(k+.28,1),a(k,1),c);
      const p=a(k,1),q=a(k+.28,1);
      world.quad(p,q,[q[0],q[1]-.194,q[2]],[p[0],p[1]-.194,p[2]],c)
     }
    }else if(!door)for(const sign of [-1,1])localBox(t,x,b,z+sign*1.07,.173,1.99,.41,trim)
   }
   for(let j=0;j<cols;j++){
    const x=o+w*((j+.5)/cols-.5),z=front-.081;
    const pt=(u,v)=>at(t,x+u,y+v,z);
    surfacePanel(pt(-.76,0),pt(.76,0),pt(.76,1.76),pt(-.76,1.76),-5.08);
    localBox(t,x,y-.12,z,1.91,.135,.39,cream);
    if(!hotel)for(const sign of [-1,1])localBox(t,x+sign*.98,y,z,.35,1.76,.16,trim)
   }
  }
  if(hotel){
   localBox(t,o,top+.1,0,5,1.5,6,[.734,.751,.72]);localBox(t,left-2,base-.02,0,4,.15,d+4,[.65,.63,.56]);
   for(let j=0;j<7;j++)localBox(t,left-1.3,top+.17,-9+j*3,.16,1.89,.16,wood);
   for(let j=0;j<8;j++)localBox(t,left-1.4+j*.54,top+2.06,0,.208,.21,19,wood)
  }else{
   const edge=top+.18,ridge=edge+1.47+rand(i+2)*.77;
   const P=(x,y,s)=>at(t,o+x,y,(d/2+.5)*s);
   for(const side of [-1,1]){
    const x=side*(w/2+.57);
    surfacePanel(P(x,edge,-1),P(x,edge,1),P(0,ridge,1),P(0,ridge,-1),-6,d+1,w/2+.6);
    world.tri(P(x,edge,-1),P(0,edge,-1),P(0,ridge,-1),wall);
    world.tri(P(x,edge,1),P(0,edge,1),P(0,ridge,1),wall)
   }
   localBox(t,o,ridge-.04,0,.24,.16,d+1.07,[.61,.278,.127]);
   localBox(t,o+1.9,ridge-1,1.82,.76,1.65,.88,wall);
   localBox(t,o+1.9,ridge+.65,1.82,.91,.14,1.08,wood)
  }
 }
 function umbrella(t,o,y,i){const p=beach(t,o,y),r=1.6;world.box(p[0]-.045,p[1],p[2]-.045,.09,2,.09,[.63,.60,.52]);const color=i%2?[.12,.52,.72]:[.85,.31,.16];for(let j=0;j<8;j++){let a=j*TAU/8,b=(j+1)*TAU/8;world.tri([p[0],p[1]+2.2,p[2]],[p[0]+Math.cos(a)*r,p[1]+1.58,p[2]+Math.sin(a)*r],[p[0]+Math.cos(b)*r,p[1]+1.58,p[2]+Math.sin(b)*r],j%2?color:[.93,.9,.76])}world.box(p[0]+.5,p[1]+.15,p[2]-.45,.65,.12,1.7,[.88,.85,.75])}

 function blob(x,y,z,rx,ry,rz,seed,col){const steps=qualityCap<=1?5:rx>2?10:7;const rings=qualityCap<=1?3:rx>2?6:4;const pos=(j,k)=>{const phi=j*Math.PI/rings,th=k*TAU/steps,rr=.91+.18*rand(seed+j*17+k);return [x+Math.sin(phi)*Math.cos(th)*rx*rr,y+Math.cos(phi)*ry,z+Math.sin(phi)*Math.sin(th)*rz*rr]};for(let j=0;j<rings;j++)for(let k=0;k<steps;k++){const q=k+1;world.quad(pos(j,k),pos(j,q%steps),pos(j+1,q%steps),pos(j+1,k),col.map(v=>v*(.87+.22*rand(seed+j*13+k))))}}
 function shrub(t,o,seed){const p=Q(t,o,-.25);const size=.55+rand(seed)*.7;blob(p[0],p[1]+size*.6,p[2],size*1.15,size*.75,size,seed,[.16,.34,.13])}
 function tree(t,o,seed){const p=Q(t,o,-.35),h=3.8+rand(seed)*3;world.box(p[0]-.12,p[1],p[2]-.12,.24,h*.73,.24,[.39,.28,.17]);for(let j=0;j<7;j++){const k=j*2.4,rr=j?1.05:0;blob(p[0]+Math.cos(k)*rr,p[1]+h*(.74+j*.038),p[2]+Math.sin(k)*rr,1.1+rand(j)*.6,1.05,1.3,seed+j,[.15+rand(seed+j)*.08,.30+rand(seed+j)*.09,.12])}}
 function shadow(t,o,h,along,w,d){const p=at(t,o,h,along);const cc=[.17,.23,.18];world.quad(at(t,o-w/2,h,along-d/2),at(t,o+w/2,h,along-d/2),at(t,o+w/2+1.4,h,along+d/2+1.2),at(t,o-w/2+1.4,h,along+d/2+1.2),cc)}
 function marina(t,i){const o=-125;const x=at(t,o,0),y=waterY+.2;world.box(x[0]-2,y,x[2]-10,4,.27,20,[.56,.42,.28]);for(let k=0;k<5;k++)world.box(x[0]-2,y-.8,x[2]-9+k*4,.25,1.6,.25,[.38,.29,.21]);for(let k=0;k<3;k++){const bx=x[0]+5+k*6,bz=x[2]-5+k*3;const z0=bz-3,z1=bz+3;world.quad([bx-1.1,y,z0],[bx+1.1,y,z0],[bx+.08,y,z1],[bx-.08,y,z1],[.94,.94,.87]);world.quad([bx-1.1,y,z0],[bx-.08,y,z1],[bx-.03,y-.53,bz],[bx-.8,y-.42,z0],[.67,.73,.75]);world.quad([bx+1.1,y,z0],[bx+.08,y,z1],[bx+.03,y-.53,bz],[bx+.8,y-.42,z0],[.65,.72,.76]);world.box(bx-.5,y,bz-1.9,1,.43,1.4,[.86,.91,.91]);world.box(bx-.035,y,bz,.07,5,.07,[.7,.72,.71]);world.tri([bx,y+4.8,bz],[bx,y+.55,bz],[bx,y+.55,bz+2.8],[.97,.96,.86])}}
 // Split roadway, continuous inner curb and marked approach.
 function tarmac(a,b,s,l,r,side=0){
  const z=s%128,end=z+length/C.segments;
  const V=(t,u)=>P(t,u+side*t.split);
  const A=V(a,l),B=V(a,r),C1=V(b,r),D=V(b,l);
  const left=[-4,l,z],right=[-4,r,z],next=[-4,r,end];
  world.tri(A,B,C1,left,right,next);
  world.tri(A,C1,D,left,next,[-4,l,end])
 }
 function splitRoad(a,b,s){
  function pt(t,o,h){return P(t,o+Math.sign(o)*t.split,h)}
  world.quad(P(a,-a.split,-.03),P(a,a.split,-.03),P(b,b.split,-.03),P(b,-b.split,-.03),[.22,.38,.155]);
  for(const side of [-1,1]){
   const v=(t,x,h)=>P(t,side*(x+t.split),h);
   const band=(l,r,h,c)=>world.quad(v(a,l,h),v(a,r,h),v(b,r,h),v(b,l,h),c);
   band(0,10.8,-.055,[.36,.36,.34]);tarmac(a,b,s,0,side*10,side);
   band(.26,.44,.023,[.98,.72,.14]);band(9.65,9.85,.025,[.92,.92,.88]);
   if(Math.floor(s/9)%2===0)band(4.90,5.1,.027,[.88,.88,.83]);
   const color=Math.floor(s/4)%2?[.96,.88,.74]:[.89,.22,.048];
   const ha=Math.min(.65,a.split*.72),hb=Math.min(.65,b.split*.72);
   world.quad(v(a,0,0),v(a,0,ha),v(b,0,hb),v(b,0,0),color);
   world.quad(v(a,0,ha),v(a,-Math.min(a.split,.36),ha),v(b,-Math.min(b.split,.36),hb),v(b,0,hb),color);
  }
  if(a.split>5&&Math.floor(s/2)%7===0){const seed=Math.floor(s);blob(a.x,a.y+.35,a.z,1.8,.98,2.4,seed,[.23,.38,.105]);blob(a.x+1.5,a.y+.31,a.z+.4,.77,.69,1.02,seed+2,[.34,.5,.16])}
 }
 // Curved outer strip. Use the contact profile even for the inlaid markings.
 function twistLane(r){
  const [s,,w,d,,side]=r,span=w-twistEdge;
  const rose=[1,.19,.69],ice=[1,.92,1],violet=[.59,.12,.99],edge=[.235,.048,.42];
  const vertex=(q,z,lift=0)=>{
   const x=side*(twistEdge+q*span);
   return P(track(s+z),x,.055+lift+rampProfile(r,clamp(z/d,0,1),x).height)
  };
  const band=(l,h,z,end,c,lift=.033)=>world.quad(vertex(l,z,lift),vertex(h,z,lift),vertex(h,end,lift),vertex(l,end,lift),c);
  const floor=(q,z)=>P(track(s+z),side*(twistEdge+q*span),.012);
  for(let j=0;j<d;j++){
   for(let k=0;k<14;k++)band(k/14,(k+1)/14,j,j+1,k<3?[.178,.099,.27]:k===3||k===12?edge:j%4?[.343,.072,.62]:[.416,.094,.68],0);
   band(.005,.035,j,j+1,violet);
   band(.203,.225,j,j+1,j%2?ice:violet);
   band(.916,.952,j,j+1,ice);
   band(.952,1,j,j+1,rose);
   world.quad(vertex(1,j),vertex(1,j+1),floor(1,j+1),floor(1,j),j%3?edge:violet)
  }
  for(let k=0;k<14;k++){
   const a=k/14,b=(k+1)/14;
   world.quad(vertex(a,d),vertex(b,d),floor(b,d),floor(a,d),edge);
   band(a,b,d-.32,d,k%2?rose:ice,.065)
  }
  for(let z=.3;z+3.36<d;z+=3.8){
   const tip=.48+z/d*.18;
   for(const dir of [-1,1])for(let i=0;i<7;i++){
    const v=(n,y)=>vertex(mix(tip,dir<0?.26:.885,n/7),z+(1-n/7)*2.17+y,.068);
    world.quad(v(i,0),v(i+1,0),v(i+1,1.03),v(i,1.03),i<5?ice:rose)
   }
  }
  for(let z=-16;z<0;z+=4){
   band(.21,.255,z,z+2.8,violet);
   band(.91,.955,z,z+2.8,rose);
   for(const dir of [-1,1]){
    const a=.58+dir*.22;
    world.quad(vertex(a,z),vertex(.58,z+1.27),vertex(.58,z+2.12),vertex(a,z+.85),violet)
   }
  }
 }
 function device(r){
  const [s,o,w,d,h,twist]=r;
  if(twist){twistLane(r);if(!h)return}
  const lo=twist===-1?-twistEdge:-w,hi=twist===1?twistEdge:w;
  const pt=(x,z,y=.06)=>{const a=track(s+z);return P(a,o+Math.sign(o)*a.split+x,y+h*z/d)};
  const stripe=(l,r,z,end,c,y)=>world.quad(pt(l,z,y),pt(r,z,y),pt(r,end,y),pt(l,end,y),c);
  const accent=h?[1,.44,.045]:[.025,.87,.99],white=[.99,.99,.95];
  for(let j=0;j<d;j++){
   stripe(lo,hi,j,j+1,h?[.145,.159,.177]:[.025,.32,.53],.055);
   for(const side of [-1,1]){
    const x=side>0?hi:lo;
    stripe(x,x-side*.42,j,j+1,j%2?accent:white,.075);
    if(h&&side!==twist)world.quad(pt(x,j),pt(x,j+1),pt(x,j+1,-h*(j+1)/d),pt(x,j,-h*j/d),accent)
   }
  }
  if(h)world.quad(pt(lo,d),pt(hi,d),pt(hi,d,-h),pt(lo,d,-h),[.21,.24,.28]);
  const lanes=twist?3:w>6?4:2;
  for(let k=0;k<lanes;k++)for(let j=1;j<d-2;j+=4){
   const x=mix(lo,hi,(k+.5)/lanes);
   for(const side of [-1,1])world.quad(pt(x+side*1.65,j,.092),pt(x,j+1.9,.092),pt(x,j+3.05,.092),pt(x+side*1.65,j+1.15,.092),h?accent:white)
  }
 }
 [...pads,...ramps].forEach(device);
 for(const start of forks)for(const side of [-1,1])for(const z of [-46,-28,-10]){
  const v=(x,d)=>P(track(start+z+d),side*x,.053);
  world.quad(v(2,0),v(3,0),v(5.5,5),v(4.5,5),[.99,.84,.27]);
  world.tri(v(3,4.6),v(6.4,4.1),v(6.4,8.2),[.99,.84,.27])
 }
 // Low clumps on the outside of the safety rail.
 function verge(t,side,k){
  const seed=k*19+(side>0?6082:0),o=side*(8.63+3.12*rand(seed));
  const [x,y,z]=Q(t,o,-.24),height=.21+.36*rand(seed+7);
  for(let i=0;i<11;i++){
   const a=i*2.39+seed,h=height*(.37+.6*rand(seed+i+3)),r=.29*rand(seed+i*11);
   const dx=Math.sin(a),dz=Math.cos(a),u=x+r*dx,v=z+r*dz;
   const width=.032+.052*rand(i+seed);
   const green=rand(seed+i+433);
   world.tri([u-width*dz,y,v+width*dx],[u+width*dz,y,v-width*dx],
    [u+dx*h*.64,y+h,v+dz*h*.64],[.15,.236,.06],[.23,.34,.09],[.5+.22*green,.56+.21*green,.156])
  }
 }
 // Red and white apex kerbs, race grid and outside marker boards.
 function chevrons(t,side){
  const v=(u,h,d=0)=>at(t,side*(8.86+u),h,d);
  world.quad(v(-1.04,1.25),v(1.04,1.25),v(1.04,2.55),v(-1.04,2.55),[.081,.095,.111]);
  for(const u of [-.89,-.02]){
   const a=(x,y)=>v(u+x,y,-.025);
   world.quad(a(0,1.9),a(.5,2.47),a(.86,2.47),a(.36,1.9),[1,.775,.04]);
   world.quad(a(0,1.9),a(.5,1.33),a(.86,1.33),a(.36,1.9),[1,.775,.04])
  }
  localBox(t,side*8.86,-.34,.07,.12,1.64,.11,[.52,.57,.59])
 }
 for(let i=0;i<C.segments;i++){
  const s=points[i].s,sb=points[i+1].s,a=track(s),b=track(sb),v=(rand(i)-.5)*.013;
  const resort=s<215||s>length-150||s>west+397&&s<west+575;
  const corner=angle(track(s+22).heading-track(s-22).heading),bend=Math.abs(corner)>.136;
  const alpine=a.y>40;
  roadside=false;
  for(const sign of [-1,1]){
   if(!resort&&i%2===0&&qualityCap>1){roadside=true;verge(a,sign,i);roadside=false}
   const verges=alpine?[.29+v,.44+v,.193]:[.35+v,.49+v,.221];
   sideStrip(a,b,sign*7.35,sign*12.2,-.19,verges);
   world.quad(Q(a,sign*12.2,-.19),Q(b,sign*12.2,-.19),Q(b,sign*16.5,-2.5),Q(a,sign*16.5,-2.5),verges);
  }
  if(a.split||b.split)splitRoad(a,b,s);
  else{
   strip(a,b,-10.8,10.8,-.055,[.35,.35,.334]);
   tarmac(a,b,s,-10,10);
   for(const sign of [-1,1]){
    const apex=sign*corner<0;
    if(bend){
     strip(a,b,sign*8.37,sign*10.78,.009,[.063,.415,.341]);
     strip(a,b,sign*8.26,sign*(apex?9.92:9.3),.033,i%2?[.88,.105,.067]:[.937,.933,.87]);
    }
    const line=bend?8.26:9.68;
    const before=angle(track(sb+22).heading-track(sb-22).heading);
    const l2=Math.abs(before)>.136?8.26:9.68;
    world.quad(P(a,sign*(line-.215),.041),P(a,sign*line,.041),P(b,sign*l2,.041),P(b,sign*(l2-.215),.041),[.97,.96,.91]);
    if(i%7===0)localBox(a,sign*6.47,.042,0,.115,.026,.21,[.98,.87,.56])
   }
   if(!bend&&a.y<15&&Math.floor(s/9)%2===0)for(const lane of [-5,0,5])strip(a,b,lane-.08,lane+.08,.026,[.86,.86,.81]);
  }
  roadside=true;
  if(resort){sideStrip(a,b,7.5,10.4,-.12,[.65,.64,.59]);sideStrip(a,b,10.15,10.4,-.09,[.80,.77,.67])}
  for(const sign of [-1,1]){
   const o=sign*8.06;
   const rail=o-sign*.088;
   surfacePanel(Q(a,rail,.39),Q(b,rail,.39),Q(b,rail,.982),Q(a,rail,.982),-7);
   world.quad(Q(a,rail,.982),Q(b,rail,.982),Q(b,o,1),Q(a,o,1),[.785,.803,.813]);
   if(!(i%3))localBox(a,o,-.23,0,.15,1.23,.147,[.387,.43,.431]);
   if(!(i%6))localBox(a,o-sign*.098,.776,0,.074,.144,.33,[1,.42,.043]);
   if(bend&&sign*corner>0&&i%7===1)chevrons(a,sign);
  }
  if(alpine){
   const dx=track(s+4).x-track(s-4).x,dz=track(s+4).z-track(s-4).z;
   const uphill=dx*a.z-dz*a.x>0?-1:1;
   if(i%3===0&&Math.sin(.016*s)+.6*Math.cos(.041*s)>-.45){
    const p=Q(a,uphill*(13.3+rand(i)*1.6),-.9);
    const h=2.1+rand(i+18)*5.2;
    blob(p[0],p[1],p[2],3.4,h,4.8,i,[.492,.451,.393]);
    if(i%9===0)pine(p[0],p[1]+h*.52,p[2],5+rand(i)*6,i)
   }
   if(i%4===1)shrub(a,uphill*10.5,i);
   if(i%4===2){const p=Q(a,uphill*12,-.4);pine(...p,6+rand(i)*9,i)}
   if(i%19===6&&a.y<153)pine(...Q(a,-uphill*12.3,-.61),5+rand(i+71)*5,i+232)
   if(i%17===0)shrub(a,-uphill*11.5,i+65)
  }else{
   if(i%16===0)palm(a,11.62,-.28,i);
   if(i%13===0)shrub(a,10.64,i);
   if(!resort&&i%25===0)tree(a,11.3,i);
   if(i%26===1||resort&&i%26===15)palm(a,-11.49,-.26,i+24);
   if(!resort&&i%10===4)shrub(a,-11.7,i+13)
  }
  if(resort&&i%16===0){localBox(a,8.8,-.1,0,.16,6.3,.16,[.30,.33,.34]);localBox(a,7.6,5.9,0,2.5,.18,.42,[.40,.44,.45]);localBox(a,6.5,5.83,0,.48,.12,.65,[.96,.90,.65])}
  if(resort&&i%17===8){const hotel=i%51===8;villa(a,hotel?24:19,i,hotel)}
  if(s<156&&i%11===4)umbrella(a,-11.3,a.y-.24,i);
  if(i===33||i===230)marina({...a,s},i)
 }
 for(let row=0;row<8;row++){
  const start=-6-row*7.5,o=row%2?4.1:-4.1;
  const a=track(start),b=track(start-.2);
  strip(a,b,o-1.65,o+1.65,.027,[.89,.9,.86]);
  for(const sign of [-1,1])strip(a,track(start-1.15),o+sign*1.65,o+sign*1.48,.027,[.89,.9,.86])
 }
 for(let j=0;j<3;j++)for(let k=0;k<32;k++){const l=-10+k*.625;strip(track(j*.625),track((j+1)*.625),l,l+.625,.041,(k+j)%2?[.11,.12,.13]:[.86,.85,.79])}
 // Start gantry with timing lamps and structural bracing.
 const gate=track(1.92);
 for(const sign of [-1,1]){
  for(const dz of [-.42,.42])localBox(gate,sign*7.65,-.4,dz,.23,6.95,.23,[.24,.29,.31]);
  for(let j=0;j<8;j++)localBox(gate,sign*7.65,j*.8,0,.25,.09,1.1,[.47,.51,.52]);
 }
 for(const h of [5.42,6.5])world.quad(P(gate,-11,h),P(gate,11,h),P(gate,11,h+.14),P(gate,-11,h+.14),[.29,.34,.38]);
 for(let j=-11;j<11;j++){const h=j%2?5.5:6.5,k=j%2?6.5:5.5;world.quad(P(gate,j,h),P(gate,j+1,k),P(gate,j+1,k+.09),P(gate,j,h+.09),[.54,.58,.6])}
 const panel=track(1.71);
 world.quad(P(panel,-3,5.16),P(panel,3,5.16),P(panel,3,6.64),P(panel,-3,6.64),[.045,.06,.075]);
 for(let j=-2;j<=2;j++)for(let k=0;k<16;k++){const a=k*TAU/16,b=a+TAU/16,t=track(1.67);world.tri(P(t,j,5.91),P(t,j+.29*Math.cos(a),5.91+.29*Math.sin(a)),P(t,j+.29*Math.cos(b),5.91+.29*Math.sin(b)),[.18,.22,.22])}

 }
 // Five compact metallic nameplates and a common registration plate.
 function carLettering(){
  const canvas=document.createElement('canvas');canvas.width=512;canvas.height=1024;
  const g=canvas.getContext('2d',{alpha:true});
  g.textAlign='center';g.textBaseline='middle';
  g.fillStyle='#121922';g.fillRect(0,0,512,128);
  g.fillStyle='#ebedf0';g.fillRect(5,5,502,118);
  g.fillStyle='#1c3f6b';g.fillRect(5,5,47,118);
  g.fillStyle='#fff';g.font='bold 26px sans-serif';g.fillText('GT',28,81);
  g.font='bold 95px sans-serif';g.fillStyle='#1e2026';g.fillText('SOLUYRA',274,69,413);
  ['LaFerrari','M4','V A N Q U I S H','Speedtail','Carrera GT'].forEach((v,i)=>{
   g.fillStyle='#f9fbff';g.font=(i===2?'':'italic ')+'bold '+(i===2?83:102)+'px sans-serif';
   g.fillText(v,256,128*(i+1)+68,487)
  });
  const tex=gl.createTexture();gl.activeTexture(gl.TEXTURE4);gl.bindTexture(gl.TEXTURE_2D,tex);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,canvas);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
  gl.generateMipmap(gl.TEXTURE_2D);gl.uniform1i(gl.getUniformLocation(program,'uBadges'),4);
  gl.activeTexture(gl.TEXTURE0);return tex
 }
 const badgeTex=carLettering();
 function buildCar(car){
 const m=mesh(),id=car.id,F=id===0,B=id===1,A=id===2,S=id===3,P=id===4;
 const paint=[[.83,.024,.016],[.052,.061,.075],[.024,.255,.183],[.24,.51,.73],[.65,.69,.73]][id],black=[.017,.021,.027],carbon=[.065,.071,.08],glass=[.034,.081,.139],rim=[.66,.682,.71],red=[1,.041,.012],white=[.94,.977,1];
 const screen=[-1,0,0],titanium=[-2,0,0],led=[-3,0,0],weave=[-5,0,0],ruby=[-6,0,0],stop=[-7,0,0];
 const alloyDark=[-2,.48,0],gloss=[.059,.065,.074];
 const tone=(c,f)=>c.map(x=>x*f),mix3=(a,b,f)=>a.map((x,i)=>mix(x,b[i],f));
 // Stations from rear fascia to nose: z, half breadth, shoulder, deck height.
 const hull=[
 [[-2.35,.79,.735,.77],[-2.21,.918,.796,.79],[-1.79,.991,.846,.763],[-1.35,.996,.865,.755],[-.91,.962,.792,.714],[-.43,.888,.618,.655],[.24,.891,.633,.653],[.84,.945,.727,.621],[1.31,.978,.794,.574],[1.74,.948,.707,.518],[2.08,.866,.52,.411],[2.35,.55,.31,.35]],
 [[-2.397,.804,.93,.98],[-2.27,.884,.938,.975],[-1.885,.922,.925,.926],[-1.32,.944,.917,.898],[-.67,.898,.864,.846],[.4,.893,.835,.833],[1.13,.932,.816,.809],[1.54,.944,.808,.782],[2.03,.9,.724,.732],[2.31,.818,.623,.671],[2.397,.65,.558,.588]],
 [[-2.427,.848,.889,.946],[-2.27,.964,.904,.914],[-1.85,1.01,.892,.846],[-1.39,1.022,.855,.797],[-.79,.973,.791,.765],[-.14,.931,.756,.779],[.65,.953,.771,.803],[1.39,.999,.814,.798],[1.95,.956,.732,.702],[2.301,.841,.567,.602],[2.427,.658,.434,.521]],
 [[-2.435,.736,.571,.612],[-2.29,.836,.63,.647],[-1.921,.943,.744,.771],[-1.535,.979,.807,.815],[-1.06,.932,.753,.847],[-.45,.881,.644,.72],[.28,.854,.626,.655],[.88,.93,.692,.605],[1.35,.959,.782,.601],[1.78,.907,.636,.506],[2.12,.721,.417,.39],[2.227,.504,.342,.339]],
 [[-2.049,.805,.754,.789],[-1.917,.907,.795,.802],[-1.391,.965,.844,.814],[-.94,.934,.75,.759],[-.51,.887,.691,.714],[.24,.869,.673,.675],[.87,.923,.735,.642],[1.37,.951,.794,.608],[1.79,.922,.701,.529],[2.13,.861,.484,.423],[2.306,.682,.342,.375]]
 ][id];
 // Canopy: z, half width at belt, roof half width, top.
 const roof=[
 [[-1.81,.51,.38,.779],[-1.16,.637,.426,.905],[-.622,.686,.49,1.065],[-.24,.68,.506,1.115],[.18,.677,.498,1.105],[.55,.692,.504,1.019],[1.18,.764,.608,.65]],
 [[-1.784,.678,.52,.921],[-1.448,.722,.512,1.046],[-.866,.749,.568,1.314],[-.486,.757,.608,1.383],[.036,.745,.61,1.393],[.375,.747,.601,1.331],[1.126,.795,.679,.809]],
 [[-1.898,.634,.456,.854],[-1.374,.692,.497,1.044],[-.938,.728,.536,1.21],[-.484,.721,.567,1.287],[-.128,.71,.56,1.277],[.165,.724,.585,1.212],[.925,.804,.685,.787]],
 [[-1.963,.365,.224,.771],[-1.41,.522,.334,.882],[-.928,.606,.402,.98],[-.273,.651,.462,1.094],[.206,.648,.456,1.12],[.548,.643,.46,1.052],[1.345,.721,.608,.62]],
 [[-.868,.701,.49,.793],[-.648,.696,.536,1.135],[-.427,.714,.583,1.165],[.235,.708,.554,1.152],[.48,.709,.565,1.099],[1.164,.767,.646,.642]]
 ][id];
 const rear=hull[0][0],front=hull.at(-1)[0],rz=[-1.326,-1.32,-1.417,-1.535,-1.391][id],fz=[1.324,1.537,1.468,1.29,1.385][id];
 function atZ(rows,z){
  let i=0;while(i<rows.length-2&&rows[i+1][0]<z)i++;
  const a=rows[Math.max(0,i-1)],b=rows[i],c=rows[i+1],d=rows[Math.min(rows.length-1,i+2)],t=clamp((z-b[0])/(c[0]-b[0]),0,1);
  return b.map((x,k)=>mix(x,c[k],t*t*(3-2*t))+t*(1-t)*(c[0]-b[0])*((1-t)*(c[k]-a[k])/(c[0]-a[0])-t*(d[k]-x)/(d[0]-b[0])))
 }
 const loft=(a,b,colors,window=false)=>{
  for(let j=0;j<a.length-1;j++){
   const out=window&&colors[j]===glass?cabin:m;
   out.quad(a[j],a[j+1],b[j+1],b[j],colors[j]||paint)
  }
 };
 const poly=(pts,col)=>{for(let i=1;i<pts.length-1;i++)m.tri(pts[0],pts[i],pts[i+1],col)};
 const line=(pts,w,c,axis=1)=>{let last;for(const p of pts){const q=p.slice();q[axis]+=w;if(last)m.quad(last[0],last[1],q,p,c);last=[p,q]}};
 const path=(n,fn)=>Array.from({length:n+1},(_,i)=>fn(i/n));
 // A separate canopy pass lets the seats and dashboard sit behind real glass.
 const cabin=mesh(),hide=[.044,.052,.066],pad=[.092,.098,.115];
 const row=(z,k,dy)=>{const [,width,r,high]=atZ(roof,z),[,w,a,deck]=atZ(hull,z);return [width*k,deck+.021+dy,z]};
 for(let i=0;i<26;i++){
  const a=mix(roof[0][0]+.061,roof.at(-1)[0]-.062,i/26),b=mix(roof[0][0]+.061,roof.at(-1)[0]-.062,(i+1)/26);
  m.quad(row(a,-.902,0),row(b,-.902,0),row(b,.902,0),row(a,.902,0),hide)
 }
 const seatZ=B?-.603:A?-.576:P?-.366:-.365;
 const backHeight=[1.004,1.267,1.137,1.017,1.055][id];
 const trimColor=F?[.466,.026,.019]:P?[.368,.229,.108]:B?[.276,.159,.127]:[.178,.202,.218];
 for(const seat of S?[0,-.396,.396]:[-.298,.298]){
  const z=seatZ-(S&&seat!==0?.24:0);
  const top=backHeight-(S&&seat!==0?.101:0),width=(S?.147:.191);
  const foot=atZ(hull,z)[3]-.037;
  const chair=(t,a)=>{
   const r=width*(.898+.17*Math.sin(t*4.54)-.248*ease(.56,.76,t)-.38*ease(.952,1,t));
   return [seat+r*Math.cos(a),mix(foot,top,t),z-.095*t+.083*Math.sin(a)+.055*Math.cos(a)**2]
  };
  for(let i=0;i<12;i++)for(let j=0;j<14;j++){
   const pt=(a,b)=>chair(a/12,TAU*b/14);
   m.quad(pt(i,j),pt(i,j+1),pt(i+1,j+1),pt(i+1,j),j===1||j===5?trimColor:i===8?hide:j<7?pad:carbon)
  }
  for(let j=0;j<14;j++)m.tri(chair(1,TAU*j/14),chair(1,TAU*(j+1)/14),[seat,top+.015,z-.091],pad)
 }
 const dashZ=B?.609:A?.478:.652,dashY=atZ(hull,dashZ)[3]+.081;
 m.box(-.572,dashY-.092,dashZ-.112,1.144,.098,.23,hide);
 const steering=(n,r)=>[(S?0:-.292)+r*Math.cos(n),dashY+.013+r*Math.sin(n),dashZ-.216+.051*Math.sin(n)];
 for(let k=0;k<32;k++){
  const a=k*TAU/32,b=(k+1)*TAU/32;
  m.quad(steering(a,.136),steering(b,.136),steering(b,.115),steering(a,.115),black)
 }
 const wheelR=z=>z>0?(B?.339:.342):(B?.35:.363);
 const arch=z=>{const axle=Math.abs(z-rz)<Math.abs(z-fz)?rz:fz,d=Math.abs(z-axle),r=wheelR(axle);return d<r+.042?r+Math.sqrt((r+.042)**2-d*d):.135};
 const cavity=z=>Math.exp(-(((z+.44)/.44)**2))*(B?.012:A?.03:.09);
 function section(z,x){
  const [,w,h,t]=atZ(hull,z),bottom=arch(z),a=Math.max(h,bottom+.044),v=(f,y)=>{
   const end=clamp((rear+.56-z)/.56,0,1)**2,under=clamp((.47-y)/.32,0,1);
   return [x*(f-end*under*.097),y+under*end*.062,z+end*under*.083]
  },s=cavity(z);
  return [v(w*.84,bottom),v(w-.019,bottom),v(w+.006,bottom+.018),v(w-.012-s,mix(bottom,a,.39)),v(w-.005-s*.46,mix(bottom,a,.72)),v(w,a-.059),v(w*.987,a-.022),v(w*.941,a),v(w*.858,a+.008),v(w*.748,mix(t,a,.65)),v(w*.61,t+.009),v(w*.33,t+.012),v(0,t+.013)]
 }
 const zs=path(64,f=>mix(rear,front,f));
 for(const z of [rz,fz])for(let j=0;j<=26;j++)zs.push(z+(wheelR(z)+.042)*Math.cos(Math.PI*j/26));
 zs.sort((a,b)=>a-b);
 for(const x of [-1,1]){
  let last=null;
  for(const z of zs){const a=section(z,x);if(last)loft(last,a,[carbon,tone(paint,.68),paint,paint,paint,paint,paint,paint,paint,paint,paint,paint]);last=a}
  for(const z of [rear,front]){const q=section(z,x);poly([[0,.139,z],...q],tone(paint,.91))}
  const cab=z=>{
   const [,w,r,h]=atZ(roof,z),[,wid,sh,deck]=atZ(hull,z),low=deck-.014,top=Math.max(low+.012,h),v=(a,f)=>[x*a,mix(low,top,f),z];
   return [v(w,0),v(w-.009,.075),v(mix(w,r,.22),.41),v(r+.055,.846),v(r+.026,.931),v(r,.97),v(r*.74,.987),v(r*.48,.996),v(r*.24,1),v(0,1.001)]
  };
  const rearPost=[-.53,-.938,-.957,-.58,-.57][id],post=[.418,.405,.152,.505,.424][id];
  for(let j=0;j<48;j++){
   const z=mix(roof[0][0],roof.at(-1)[0],j/48),end=mix(roof[0][0],roof.at(-1)[0],(j+1)/48);
   const pane=z<rearPost||z>post,trim=F||S?carbon:paint,bar=B&&Math.abs(z+.395)<.045;
   const side=bar?black:z<rearPost-(B?.28:.14)||z>post+.38?trim:glass;
   const upper=pane?glass:P?black:trim;
   loft(cab(z),cab(end),[black,side,side,side,trim,upper,upper,upper,upper],!(F&&z<-.616)&&!(S&&z<-.724))
  }
  const edge=(z,h,extra=0)=>{const [,w]=atZ(hull,z);return [x*(w+extra),h,z]};
  const flank=(pts,c)=>poly(pts.map(([z,h])=>edge(z,h,.003)),c);
  if(!B&&!A){
   // Swept door cut and an inlet with a turned-in lip above the rear sill.
   const intake=t=>{
    const z=P?mix(-.901,-.15,t):S?mix(-1.041,.466,t):mix(-.905,.56,t);
    const high=P?.646-.032*t-.206*t**3:S?.597-.218*t+.068*Math.sin(Math.PI*t):.704-.39*t+.032*Math.sin(Math.PI*t);
    const low=P?.277+.025*t+.043*t*t:S?.318+.047*t:.259+.038*t+.037*t*t;
    const bottom=mix(low,high,ease(.64,1,t)),l=mix(bottom,high,.143),top=mix(bottom,high,.857);
    const inset=.009+(P?.013:.021)*Math.sin(t*Math.PI);
    return [edge(z,bottom-.018,inset),edge(z,bottom,inset+.006),edge(z,l,inset+.003),edge(z,top,.002),edge(z,high,.011),edge(z,high+.017,.008)]
   };
   let prev=intake(0);
   for(let j=1;j<=36;j++){
    const next=intake(j/36);loft(prev,next,[paint,carbon,screen,weave,paint]);prev=next
   }
   for(const k of [0,1])line(path(12,t=>{const v=intake(.026+t*(P?.386:.241)),p=v[2],q=v[3];return [p[0]+x*.009,mix(p[1],q[1],.26+.42*k),p[2]]}),.009,carbon);
   line(path(23,t=>edge(-.766+1.389*t,.179+.024*t+.018*Math.cos(Math.PI*t),.011)),.026,paint)
  }
  if(A)for(let j=0;j<4;j++)flank([[.19,.565+j*.038],[.947,.568+j*.038],[.923,.59+j*.038],[.33,.578+j*.038]],carbon);
  if(B)flank([[.88,.28],[1.053,.306],[1.088,.671],[.974,.596]],black);
  for(const z of [-.762,.796]){
   const base=section(z,x);line(base.slice(2,10).map(([a,b,c])=>[a+x*.004,b+.002,c]),.009,black,2)
  }
  if(B||A){
   const z=B?-.571:-.638,h=B?.782:.704;
   line(path(10,t=>edge(z+t*.178,h+.007*Math.sin(t*Math.PI),.001)),.029,black);
   line(path(10,t=>edge(z+.009+t*.158,h+.013+.008*Math.sin(t*Math.PI),.005)),.015,B?[.28,.31,.35]:rim);
   line(path(36,t=>{const z=mix(-1.75,1.76,t);return edge(z,Math.max(arch(z)+.023,atZ(hull,z)[2]-.072),.004)}),.008,tone(paint,1.26))
  }
  for(const ax of [rz,fz]){
   const r=wheelR(ax);
   line(path(42,t=>edge(ax+(r+.039)*Math.cos(Math.PI*t),r+(r+.039)*Math.sin(Math.PI*t),.008)),.013,tone(paint,.68))
  }
  const skirt=path(20,f=>edge(mix(rz+.43,fz-.43,f),.135,.009));line(skirt,.051,carbon);line(skirt,.012,rim);
  const mirrorZ=B?.658:A?.406:.646,mirrorY=B?1.01:A?.931:.809;
  if(!S){line([[x*.69,mirrorY-.111,mirrorZ],[x*.983,mirrorY,mirrorZ]],.043,carbon);
   for(let i=0;i<10;i++){const oval=t=>path(12,f=>[x*(1.004+.126*Math.cos(t)),mirrorY+.053*Math.sin(t)*Math.sin(TAU*f),mirrorZ+.087*Math.sin(t)*Math.cos(TAU*f)]);loft(oval(i*Math.PI/10),oval((i+1)*Math.PI/10),Array(12).fill(B?black:paint))}
  }
 }
 m.box(-.61,.112,rz-.45,1.22,.034,fz-rz+.91,carbon);
 m.box(-.836,.112,rz+.43,1.672,.034,fz-rz-.86,carbon);
 // Close the floor from splitter to diffuser, including the exposed wheel wells.
 // A rolled car is visible from below. Keep the ribs inside the wheel contact plane.
 for(const side of [-1,1]){
  const gap=side*.59;
  for(const z of [rz,fz]){
   m.quad([gap,.113,z-.415],[gap,.113,z+.415],[gap,.735,z+.34],[gap,.735,z-.34],black);
   m.box(Math.min(0,gap),.19,z-.039,.59,.052,.078,carbon)
  }
  const nose=[side*(S?.51:.55),.138,front-.012],tailEnd=[side*.6,.209,rear+.06];
  m.quad([0,.113,fz+.427],[gap,.113,fz+.427],nose,[0,.138,front-.012],weave);
  m.quad([0,.113,rz-.43],[gap,.113,rz-.43],tailEnd,[0,.209,rear+.06],carbon);
  const inner=side*(B||A?.145:.221),outer=side*.577;
  m.quad([inner,.104,rz-.42],[outer,.104,rz-.42],[outer,.104,fz+.424],[inner,.104,fz+.424],weave);
  for(const dx of [.26,.55]){
   const x=side*dx;
   m.quad([x-.013,.101,rz-.413],[x+.013,.101,rz-.413],[x+.009,.101,fz+.425],[x-.009,.101,fz+.425],alloyDark)
  }
  const cool=B||A?fz-.15:rz-.18;
  for(let k=0;k<6;k++){
   const z=cool+k*.066;
   m.quad([side*.299,.102,z],[side*.523,.102,z+.053],[side*.523,.087,z+.085],[side*.299,.087,z+.032],k%2?carbon:alloyDark)
  }
  for(const z of [rz+.56,fz-.56]){
   const x=side*.719;
   m.quad([x,.096,z-.041],[side*.218,.096,z+.107],[side*.218,.096,z+.165],[x,.096,z+.017],alloyDark)
  }
 }
 // Model-specific light masks and air passages.
 const tail=rear-.022;
 const ellipse=(cx,y,z,w,h,c,inner=0)=>{
  const arc=(f,r)=>[cx+w*r*Math.cos(TAU*f),y+h*r*Math.sin(TAU*f),z];
  for(let i=0;i<32;i++)m.quad(arc(i/32,1),arc((i+1)/32,1),arc((i+1)/32,inner),arc(i/32,inner),c)
 };

 
 // All distances are in metres in vehicle space. Build the valance in curved horizontal
 // sections so the bumper, lamp beds, grilles and lower air channels wrap together.
 const quadUV=(a,b,c,d,material,s,t,w,h)=>{
  for(const [p,u,v] of [[a,0,1],[b,1,1],[c,1,0],[a,0,1],[c,1,0],[d,0,0]])m.a.push(...p,material,s+w*u,t+h*v)
 };
 function ribbon(fn,lo,hi,color,steps=24){
  let a=fn(lo);
  for(let j=1;j<=steps;j++){
   const b=fn(mix(lo,hi,j/steps));
   for(let k=0;k<b.length-1;k++)m.quad(a[k],b[k],b[k+1],a[k+1],color[k]);
   a=b
  }
 }
 // A stepped return and inner bevel catch separate highlights around the polished exhaust.
 function outlet(x,y,r,depth){
  const ring=(f,n,z)=>[x+r*n*Math.cos(TAU*f),y+r*n*Math.sin(TAU*f),tail-z];
  ribbon(f=>[ring(f,1,.006),ring(f,1.06,depth-.016),ring(f,.992,depth),ring(f,.884,depth+.002),ring(f,.81,depth-.01),ring(f,.808,depth-.012),ring(f,0,depth-.011)],0,1,[alloyDark,titanium,titanium,alloyDark,carbon,[-11,0,0]],36)
 }
 function fascia(side){
  const span=hull[0][1],pt=(u,y,z)=>[side*u,y,tail-z];
  const point=(u,y,d)=>pt(u*span,y,d);
  const pipe=F?[.504,.669]:B?[.302,.466]:A?[.523,.68]:P?[.427]:[.145];
  const tipY=P?.409:S?.339:B?.211:A?.223:.241;
  // A different bumper section and lower exit for each model.
  ribbon(f=>{
   const r=Math.abs(f),edge=ease(.55,1,r),hip=ease(.26,.89,r),lip=ease(.65,.97,r);
   const v=(y,d)=>point(f,y,d*(1-.75*lip));
   const top=[.776,.985,.949,.623,.799][id],shoulder=[.743,.93,.898,.57,.748][id];
   const seam=F?.638+hip*.086:B?.81+.038*hip:A?.798+.029*hip:S?.502+.033*hip:.685+.033*hip;
   const belt=F?.435+.032*hip-.128*edge:B?.582+.055*hip:A?.544+.033*hip:S?.317-.063*edge:.47+.034*hip;
   const bottom=F?.341-.128*edge:B?.283+.018*hip+.094*edge:A?.332-.073*hip+.102*lip:S?.194+.069*hip:.24+.066*edge;
   const center=F?.036*(1-hip):S?.037*(1-hip):0;
   return [
    v(mix(top,shoulder,edge)-.006,-.052),v(mix(top,shoulder,edge)+.008,.014),
    v(mix(top,shoulder,edge)-.011,.036+center),v(seam+.03,.044+center),
    v(seam,.026),v(seam-.019,.004),v(belt+.025,.014),v(belt,.03),
    v(belt-.021,.05),v(bottom+.051,.067),v(bottom+.015,.047),
    v(bottom,.01),v(.16,-.006)
   ]
  },0,1,[paint,paint,paint,paint,carbon,B||P?paint:screen,B||P?paint:weave,paint,S?weave:paint,S?weave:paint,carbon,screen],32);
  // Independent rear corners taper inward below the reflector.
  ribbon(f=>{
   const y=(B?.835:A?.817:P?.734:F?.706:.528)-f*(B?.57:A?.537:P?.479:F?.503:.332);
   const inset=.064*f*f,w=span-inset;
   return [pt(w-.073+.037*Math.sin(f*Math.PI),y,.045),pt(w-.012,y,.035),pt(w+.012,y,-.022),pt(w+.049,y,-.109)]
  },0,1,[paint,paint,paint],16);
  ribbon(f=>{
   const h=(S?.135:P?.143:.14)+.014*Math.cos(f*6.28)+.073*ease(.46,.98,f)*(S||P?.79:.26),w=span*.99*f;
   return [pt(w,h+.052,.005),pt(w,h+.012,.096),pt(w,h,.111),pt(w,h-.03,.083),pt(w,.111,-.327)]
  },0,1,[weave,gloss,weave,black],22);
  const fins=F?[.094,.234,.373]:S?[.279,.439,.61]:B?[.069,.192,.586]:P?[.095,.235,.652]:[.084,.264,.401];
  for(const x of fins){
   const h=.103+.037*x+.033*ease(.34,.7,x);
   ribbon(f=>{
    const y=h+.136*f,d=.098-.043*f;
    return [pt(x-.009,y,-.31),pt(x-.008,y,d),pt(x+.008,y,d),pt(x+.009,y,-.31)]
   },0,1,[weave,gloss,weave],2)
  }
  for(const x of pipe)outlet(side*x,tipY,P?.093:S?.081:.072,.128);
  if(F){
   // Recessed circular lamp with a lens barrel, silver cutoff ring and individual emitters.
   const lens=(a,r,d)=>pt(.586+r*Math.cos(a*TAU),.607+r*Math.sin(a*TAU),d);
   ribbon(f=>[lens(f,.167,.015),lens(f,.159,.048),lens(f,.15,.058),lens(f,.142,.074),lens(f,.128,.082),lens(f,.119,.085),lens(f,.096,.085),lens(f,.086,.078),lens(f,.07,.07),lens(f,.03,.093),lens(f,0,.095)],0,1,
    [paint,paint,carbon,gloss,ruby,led,ruby,alloyDark,ruby,ruby],56);
   for(let n=0;n<32;n++){
    const a=n/32,b=a+.018;
    m.quad(lens(a,.103,.087),lens(b,.103,.087),lens(b,.113,.087),lens(a,.113,.087),[-3,1,0])
   }
   for(const u of [.187,.349])line([pt(u,.446,.029),pt(u+.047,.675,.029)],.016,weave,0);
   ribbon(f=>[pt(f,.364,.058),pt(f,.341,.074),pt(f,.317,.045)],.137,.769,[paint,carbon],17);
   for(let j=0;j<32;j++){
    const bridge=t=>{const z=-2.14+1.71*t,ht=Math.max(atZ(hull,z)[3],atZ(roof,z)[3]),u=.597-.114*t;return [pt(u+.099,.701,tail-z),pt(u+.053,ht+.013,tail-z),pt(u,ht+.026,tail-z),pt(u-.023,ht-.07,tail-z)]};
    loft(bridge(j/32),bridge((j+1)/32),[paint,paint,weave])
   }
  }else if(B){
   const bend=f=>ease(.79,1,f);
   ribbon(f=>{
    const x=.256+.555*f,y=.676+.015*f+.057*bend(f);
    return [pt(x,y-.017,.049),pt(x,y,.064),pt(x,y+.02,.071),pt(x,y+.037,.072),pt(x,.767+.033*f,.068),pt(x,.782+.04*f,.064),pt(x,.824+.018*f,.046)]
   },0,1,[carbon,ruby,led,ruby,led,ruby],27);
   for(let j=0;j<5;j++)line([pt(.462+.049*j,.737+.005*j,.074),pt(.51+.049*j,.752+.008*j,.074)],.007,led);
   ribbon(f=>[pt(f,.956+.011*f,.036),pt(f,.988+.046*f*f,.09),pt(f,1.002+.046*f*f,.084),pt(f,.981,-.09)],0,.783,[weave,alloyDark,weave]);
   line([pt(.682,.366,.073),pt(.782,.42,.065)],.019,ruby);
   line([pt(.56,.577,.069),pt(.646,.577,.069)],.023,titanium);
  }else if(A){
   ribbon(f=>[pt(f,.937-.043*f,.003),pt(f,.938-.047*f,.074),pt(f,.91-.034*f,.07)],0,.844,[paint,weave]);
   for(let j=0;j<8;j++){
    const x=.348+.058*j,h=.601+.059*j/7;
    ribbon(f=>[pt(x+f*.025,h+.15*f,.046),pt(x+.009+f*.025,h+.15*f,.072),pt(x+.032+f*.025,h+.15*f,.078),pt(x+.041+f*.025,h+.15*f,.056)],0,1,[ruby,led,ruby],4)
   }
   ribbon(f=>[pt(f,.613+.074*f,.057),pt(f,.624+.074*f,.062)],0,.288,[alloyDark],12);
   line([pt(.617,.389,.081),pt(.781,.427,.076)],.019,ruby)
  }else if(S){
   ribbon(f=>{
    const x=.102+.619*f,h=.449+.046*f-.041*ease(.791,1,f);
    return [pt(x,h-.022,.043),pt(x,h,.069),pt(x,h+.014,.077),pt(x,h+.022,.059)]
   },0,1,[ruby,led,ruby],28);
   line(path(26,f=>{const z=rear+.013+.661*f,[,w,h]=atZ(hull,z);return [side*w*.94,h+.005,z]}),.009,carbon);
   // Flexible deck panels and trailing edge.
   for(const u of [.448,.714])line(path(26,f=>{
    const z=rear+.042+.584*f,[,w,h,d]=atZ(hull,z);
    return [side*w*u,d+.019+(h-d)*ease(.6,.81,u),z]
   }),.009,carbon,0);
   ribbon(f=>[pt(f,.574+.048*(1-f),.032),pt(f,.556+.049*(1-f),.06)],.012,.692,[weave]);
  }else{
   // Oval waistline lights and twin perforated fairings behind the cockpit.
   const lamp=(f,r,d)=>pt(.522+.255*r*Math.cos(TAU*f),.604+.105*r*Math.sin(TAU*f)+.021*r*Math.cos(TAU*f),d);
   ribbon(f=>[lamp(f,1.088,.01),lamp(f,1.012,.046),lamp(f,.94,.06),lamp(f,.865,.072),lamp(f,0,.075)],0,1,[paint,alloyDark,carbon,ruby],48);
   for(let j=-6;j<=6;j++)for(let k=-2;k<=2;k++){
    if((j/6.7)**2+(k/2.58)**2>.94)continue;
    const x=.522+j*.034,y=.604+.032*k+j*.003;
    const q=(a,r)=>pt(x+r*Math.cos(a),y+r*Math.sin(a),.079);
    for(let i=0;i<8;i++)m.tri(q(0,0),q(i*TAU/8,.012),q((i+1)*TAU/8,.012),led)
   }
   const cover=(t,u)=>[side*(.418+.255*Math.cos(u)),.814+(.084+.166*t)*Math.sin(u),rear+.195+.994*t];
   for(let j=0;j<24;j++)for(let k=0;k<20;k++){
    const q=(a,b)=>cover(a/24,b*Math.PI/20);
    m.quad(q(j,k),q(j+1,k),q(j+1,k+1),q(j,k+1),k<2||k>17?paint:screen)
   }
   m.box(side*.49-.025,.779,rear+.042,.05,.106,.112,carbon);
   ribbon(f=>[pt(f,.868,.085),pt(f,.893,.085),pt(f,.903,-.021),pt(f,.88,-.177)],0,.788,[weave,paint,paint])
  }
  if(B||A||P){
   const ht=B?.732:A?.696:.597,tip=B?.332:A?.24:.288;
   const near=path(14,t=>{const z=rear+t*tip;return [side*(atZ(hull,z)[1]+.003),ht+.058*t,z]});
   line(near,.066,ruby);line(near.map(([x,h,z])=>[x+side*.003,h+.023,z]),.014,led)
  }
  if(!S){
   const y=F?.697:B?.854:A?.879:.752;
   line([pt(0,y,.073),pt(F?.248:.164,y,.073)],.015,stop)
  }
 }
 for(const side of [-1,1])fascia(side);
 // Lettering is rendered into a mipmapped atlas, never a screen overlay.
 const plaque=(y,d,w,h,slot,material=-4)=>{
  const v=(u,b)=>[(u-.5)*w,y+b*h,tail-d];
  for(let i=0;i<8;i++){
   const a=i/8,b=(i+1)/8;
   quadUV(v(a,0),v(b,0),v(b,1),v(a,1),material,a,slot/8,1/8,.125)
  }
 };
 if(!S){
  const plateY=B?.44:P?.316:A?.375:.316;
  m.box(-.225,plateY-.012,tail-.089,.45,.125,.05,carbon);
  plaque(plateY,.094,.422,.104,0)
 }
 plaque([.507,.685,.667,.396,.517][id],.091,[.373,.135,.407,.186,.415][id],.055,id+1,-8);
 if(B){
  ellipse(0,.782,tail-.083,.039,.039,titanium,.78);
  ellipse(0,.782,tail-.085,.029,.029,[.035,.185,.336])
 }
 if(A)for(const sign of [-1,1])poly([[0,.788,tail-.064],[sign*.122,.798,tail-.064],[sign*.049,.759,tail-.064],[0,.752,tail-.064]],titanium);
 if(F||P)poly([[-.027,.629,tail-.073],[.027,.629,tail-.073],[.021,.594,tail-.073],[0,.583,tail-.073],[-.021,.594,tail-.073]],F?titanium:[.89,.619,.29]);
 for(const side of [-1,1]){


  // Sample the bonnet itself so each lamp follows the arch and the crown of the body.
  const surface=(u,z,dy=0)=>{
   const pts=section(z,side),w=atZ(hull,z)[1],x=u*w;
   let k=5;
   while(k<11&&Math.abs(pts[k+1][0])>x)k++;
   const l=pts[k],r=pts[k+1],t=clamp((side*x-l[0])/(r[0]-l[0]||.001),0,1);
   return [side*x,mix(l[1],r[1],t)+dy,z]
  };
  const lamp=(f,u,dy)=>{
   const len=[.748,.334,.454,.351,.543][id];
   const z=front-[.184,.044,.087,.123,.24][id]-len*f;
   const breadth=[.198,.342,.297,.318,.252][id];
   const center=[.784,.681,.743,.73,.744][id]+f*[.079,.106,.088,.085,.049][id];
   const width=breadth*(P?Math.sqrt(Math.max(.001,1-(f*2-1)**2)):(.61+.39*ease(.0,.135,f))*(1-(F?.79:.54)*f*f));
   return surface(center+width*(u-.5),z,.016+dy)
  };
  for(let j=0;j<28;j++){
   const a=j/28,b=(j+1)/28;
   for(let k=0;k<6;k++){
    const lo=k/6,hi=(k+1)/6;
    m.quad(lamp(a,lo,0),lamp(a,hi,0),lamp(b,hi,0),lamp(b,lo,0),P?glass:gloss)
   }
   if(!P){
    const u=B?.041:S?.39:.759;
    m.quad(lamp(a,u,.01),lamp(a,u+.108,.01),lamp(b,u+.108,.01),lamp(b,u,.01),white);
    if(F&&j>11&&j%2===0)m.quad(lamp(a,.18,.008),lamp(a,.52,.008),lamp(b,.52,.008),lamp(b,.18,.008),white)
   }
  }
  if(!S){
   const beams=B?[[.33,.289],[.44,.728]]:P?[[.346,.43],[.635,.566]]:A?[[.37,.31],[.43,.612]]:[[.208,.426]];
   for(const [f,u] of beams){
    const lampRing=(t,r,d)=>lamp(f+r*(F?.088:.143)*Math.sin(TAU*t),u+r*(P?.261:F?.266:.179)*Math.cos(TAU*t),d);
    ribbon(t=>[lampRing(t,1,.014),lampRing(t,.817,.019),lampRing(t,.702,.024),lampRing(t,.44,.029),lampRing(t,0,.031)],0,1,[titanium,white,glass,white],22)
   }
  }
  const along=(f,u,d)=>surface(u,mix(front-.11,1.006,f),d);
  line(path(42,t=>along(t,.389+.179*t,.008)),side*.007,gloss,0);
  if(F||A){
   const count=A?4:1;
   for(let j=0;j<count;j++)ribbon(f=>{
    const z=A?1.26+.072*j:1.628-.344*f;
    return A?[surface(.223+.251*f,z,.017),surface(.222+.251*f,z+.042,.014)]:[surface(.051+.074*f,z,.019),surface(.143+.175*f,z,.02)]
   },0,1,[weave],12)
  }
  const fw=hull.at(-1)[1];
  const nose=(x,y,lift=0)=>{
   let lo=fz,hi=front;
   if(x>fw)for(let k=0;k<12;k++){
    const z=.5*(lo+hi);
    if(atZ(hull,z)[1]>x)lo=z;else hi=z
   }
   return [side*x,y,(x<=fw?front:hi)+.024+lift+.046*Math.max(0,1-(x/fw)**2)]
  };
  const corner=[.862,.885,.881,.837,.857][id];
  ribbon(f=>{
   const u=f*corner,rise=.045*f**3;
   return [nose(u,.207+rise,-.099),nose(u,.151+rise,.004),nose(u,.138+rise,.068),nose(u,.102+rise,.064),nose(u,.109+rise,-.13)]
  },0,1,[paint,weave,alloyDark,weave],34);
  if(B){
   const kidney=(f,k,d)=>{
    const yy=.375+.217*k*Math.sign(Math.sin(f*TAU))*Math.abs(Math.sin(f*TAU))**.48;
    return nose(.177+.151*k*Math.sign(Math.cos(f*TAU))*Math.abs(Math.cos(f*TAU))**.52+.052*(yy-.36),yy,d)
   };
   ribbon(t=>[kidney(t,1,.003),kidney(t,.94,.019),kidney(t,.841,.024),kidney(t,.8,.016),kidney(t,0,.011)],0,1,[paint,titanium,gloss,screen],32);
   for(let j=0;j<7;j++)line([nose(.069+.034*j,.209,.025),nose(.087+.034*j,.545,.025)],side*.011,alloyDark,0)
  }else{
   const gw=A?.586:F?.348:S?.411:.367;
   const grille=(f,offset)=>{
    const low=.152+.047*f**3,high=A?.469-.035*f-.148*f**9:F?.211+.122*f:S?.204+.057*f:.237+.025*f;
    return [nose(f*gw,low,.001+offset),nose(f*gw,high,.014+offset),nose(f*gw,high+.018,.022+offset)]
   };
   ribbon(t=>grille(t,0),0,1,[screen,A?titanium:paint],28);
   if(A)for(let j=0;j<9;j++)line(path(22,t=>nose(t*(.554-.069*(j/9)**2),.183+.029*j+.012*t,.024)),.008,j%3?alloyDark:titanium);
   if(F)line(path(20,t=>nose(.287*t,.259+.122*t,.031)),.031,paint)
  }
  const inside=A?.609:B?.423:S?.461:.42;
  ribbon(f=>{
   const x=mix(inside,corner,f),v=.176+.049*f;
   const height=(B?.311:A?.193:S?.139:.16)*(.87+.16*f-.57*ease(.73,1,f));
   return [nose(x,v,.012),nose(x,v+height*.14,.016),nose(x,v+height,.02),nose(x,v+height+.011,.029)]
  },0,1,[carbon,screen,weave],24);
  for(let j=1;j<=(B?3:1);j++)line(path(17,t=>nose(mix(inside+.017,corner-.062,t),.208+.05*t+.044*j,.028)),.013,alloyDark)
 }
 const wheels=[];
 for(const side of [-1,1])for(const z of [rz,fz]){
  const r=wheelR(z),w=atZ(hull,z)[1],x=side*(w-.126),cy=r+.005,g=mesh(),n=qualityCap===1?36:56;
  const vertex=(t,y,d)=>[side*d,y*Math.cos(t),y*Math.sin(t)];
  const ring=(ra,rb,da,db,c)=>{
   for(let j=0;j<n;j++){const a=j*TAU/n,b=(j+1)*TAU/n;g.quad(vertex(a,ra,da),vertex(b,ra,da),vertex(b,rb,db),vertex(a,rb,db),c)}
  };
  const tire=[-9,0,0],disc=[-10,0,0],metal=B?[-2,.47,0]:A?[-2,.362,0]:[-2,.214,0];
  const rimR=r*(P?.749:B?.778:.763);
  ring(0,r-.023,-.142,-.142,black);
  ring(r-.023,r,-.142,-.11,tire);ring(r,r,-.11,.094,tire);
  ring(r,r-.008,.094,.118,tire);ring(r-.008,r-.028,.118,.133,tire);
  ring(r-.028,r-.051,.133,.136,tire);ring(r-.051,rimR,.136,.127,tire);
  ring(rimR,rimR-.007,.127,.139,metal);ring(rimR-.007,rimR-.013,.139,.138,titanium);
  ring(rimR-.013,rimR-.018,.138,.119,alloyDark);
  ring(rimR-.018,rimR-.024,.119,.04,black);ring(rimR-.024,0,.04,.04,black);
  ring(rimR*.834,rimR*.808,.072,.08,alloyDark);ring(rimR*.808,rimR*.404,.08,.08,disc);
  ring(rimR*.404,.055,.081,.091,alloyDark);
  const count=[5,10,10,10,5][id];
  const slim=B||A,split=F||slim;
  for(let j=0;j<count;j++)for(const leg of split?[-1,1]:[0]){
   const angle=TAU*j/count;
   const base=angle+leg*(slim?.037:.092),tip=angle+leg*(F?.212:B?.102:.085)+(A?.051:S?.156:0);
   const thickness=slim?.005:F?.01:S?.015:.022;
   const span=(t)=>{
    const a=mix(base,tip,t*t*.62+.38*t),radius=mix(.042,rimR-.011,t);
    const half=(thickness+(P?.012:.005)*(1-t)+.005*ease(.79,1,t))/radius;
    const crown=.131+.024*(1-t)+.015*Math.sin(Math.PI*t);
    return [vertex(a-half-.028,radius,crown-.028),vertex(a-half,radius,crown-.004),vertex(a+.005,radius,crown),vertex(a+half,radius,crown-.008),vertex(a+half+.023,radius,crown-.027)]
   };
   let prev=span(0);
   for(let k=1;k<=5;k++){
    const next=span(k/5);
    for(let l=0;l<4;l++)g.quad(prev[l],next[l],next[l+1],prev[l+1],l===1?metal:l===2?alloyDark:gloss);
    prev=next
   }
  }
  if(S&&z>0){ring(rimR-.012,.197,.144,.16,weave);ring(.196,.034,.16,.178,alloyDark)}
  ring(.069,.052,.144,.159,metal);ring(.052,.03,.159,.16,alloyDark);ring(.031,0,.163,.165,F?[.972,.621,.04]:P?(side===1?[.781,.016,.01]:[.036,.266,.804]):B?[.036,.266,.804]:weave);
  if(!P)for(let j=0;j<5;j++){
   const a=j*TAU/5;
   for(let k=0;k<6;k++){
    const v=t=>[side*.164,.045*Math.cos(a)+.006*Math.cos(t),.045*Math.sin(a)+.006*Math.sin(t)];
    g.tri(vertex(a,.045,.166),v(k*TAU/6),v((k+1)*TAU/6),titanium)
   }
  }
  // Fixed caliper, rotating steel disc.
  for(let k=0;k<8;k++){
   const pad=(t,u,d)=>[x+side*d,cy+Math.sin(t)*u,z-Math.cos(t)*u];
   const a=-.525+k*.131,b=a+.132;
   m.quad(pad(a,.151,.1),pad(a,.228,.1),pad(b,.228,.1),pad(b,.151,.1),F||P?[.948,.483,.025]:[.76,.025,.009]);
   m.quad(pad(a,.229,.1),pad(a,.229,.071),pad(b,.229,.071),pad(b,.229,.1),carbon)
  }
  wheels.push({buffer:buffer(g,false),x,y:cy,z,front:z>0})
 }
 // Engine-deck ribs, canopy borders, fine demister wires and the center stop lamp.
 for(const side of [-1,1]){
  const onScreen=(z,u,dy)=>{
   const [,w,r,top]=atZ(roof,z);
   return [side*r*u,top+.003+dy-.017*u*u,z]
  };
  const rearLimit=roof[0][0]+.077,back=[-.59,-.985,-1.005,-.64,-.645][id];
  if(B||A){
   for(let k=0;k<8;k++){
    const z=mix(rearLimit+.026,back,k/8);
    line(path(12,u=>onScreen(z,u*.956,.003)),.009,[.098,.129,.157],2)
   }
  }
  if(!P){
   line(path(32,u=>onScreen(mix(rearLimit,back,u),.989,.006)),side*.021,carbon,0);
   line(path(14,u=>onScreen(back,u*.976,.006)),.031,black,2)
  }
  if(F){
   for(let j=0;j<6;j++){
    const z=-1.716+j*.132;
    const v=(a,b)=>onScreen(z+b,a,.017);
    m.quad(v(.26,0),v(.865,0),v(.837,.038),v(.24,.038),[.128,.142,.153]);
    m.quad(v(.26,.038),v(.82,.038),v(.766,.087),v(.222,.087),[.039,.059,.073])
   }
   line(path(14,u=>onScreen(-1.82+.997*u,.128,.021)),side*.032,[.232,.247,.255],0)
  }
 }
 // Crown the rear panel and sweep the corners toward the wheel arches.
 function curveTail(data){
  for(let j=0;j<data.length;j+=6){
   const x=Math.abs(data[j]),z=data[j+2];
   const gain=1-ease(rear+.026,rear+.63,z);
   if(!gain)continue;
   const round=(x/hull[0][1])**2.73;
   data[j+2]+=gain*round*[.129,.112,.149,.17,.126][id]
  }
 }
 curveTail(m.a);
 const lenses=mesh(),flames=mesh();
 const glow=(mesh,x,y,z,w,h,mode)=>{
  const v=(a,b)=>[x+w*a,y+h*b,z];
  for(const tri of [[[-1,-1],[1,-1],[1,1]],[[-1,-1],[1,1],[-1,1]]])
   for(const [a,b] of tri)mesh.a.push(...v(a,b),a,b,mode)
 };
 for(const side of [-1,1]){
  const [x,y,w,h]=[[.586,.612,.349,.319],[.547,.741,.456,.145],[.569,.698,.391,.206],[.397,.51,.457,.114],[.558,.611,.377,.185]][id];
  glow(lenses,side*x,y,tail-.101,w,h,F?1:0);

  const jets=F?[.504,.669]:B?[.302,.466]:A?[.523,.68]:P?[.427]:[.145];
  for(const dx of jets)glow(flames,side*dx,P?.409:S?.339:B?.211:A?.223:.241,tail-.137,.166,.146,2)
 }
 curveTail(lenses.a);curveTail(flames.a);
 return {windows:buffer(cabin,true),axleZ:rz,axleX:atZ(hull,rz)[1]-.105,body:buffer(m,true),lenses:buffer(lenses),flames:buffer(flames),wheels}
 }
 smokeM.quad([-1,0,-1],[1,0,-1],[1,0,1],[-1,0,1],[.66,.70,.70]);
 shadowM.quad([-5,0,-6],[5,0,-6],[5,0,6],[-5,0,6],[.0,.0,.0]);
 const sparkM=mesh(),chipM=mesh();sparkM.tri([-.045,0,0],[.045,0,0],[0,.05,-.40],[1,.64,.12]);sparkM.tri([0,-.045,0],[0,.045,0],[0,0,-.40],[1,.88,.34]);chipM.box(-.07,-.03,-.11,.14,.06,.22,[.39,.44,.48]);const wb=worldBuffers(),cb=[],sb=buffer(smokeM),shb=buffer(shadowM),skyB=buffer(skyM),sparkB=buffer(sparkM),chipB=buffer(chipM);gl.enable(gl.DEPTH_TEST);gl.clearColor(0,0,0,0);
 // Keep a single GPU copy per vehicle that participates in this race.
 function carModel(index){
  const n=Number.isInteger(index)&&specs[index]?index:0;
  return cb[n]||(cb[n]=buildCar(specs[n]))
 }
 carModel(car.id);
 const norm=v=>{const l=Math.hypot(...v)||1;return v.map(x=>x/l)},cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
 function look(e,t,up=[0,1,0]){const z=norm(e.map((x,i)=>x-t[i])),x=norm(cross(up,z)),y=cross(z,x);return [x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,e),-dot(y,e),-dot(z,e),1]}
 function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)o[i*4+j]+=a[k*4+j]*b[i*4+k];return o}
 function transform(x,y,z,h,scale=1){const s=Math.sin(h),c=Math.cos(h);return new Float32Array([-c*scale,0,s*scale,0,0,scale,0,0,s*scale,0,c*scale,0,x,y,z,1])}
 function rotationX(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1])}
 function rotationY(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1])}
 function rotationZ(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1])}
 function translate(x,y,z){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,x,y,z,1])}
 function bindMesh(b){gl.bindBuffer(gl.ARRAY_BUFFER,b.b);gl.enableVertexAttribArray(pos);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,36,0);gl.enableVertexAttribArray(col);gl.vertexAttribPointer(col,3,gl.FLOAT,false,36,12);gl.enableVertexAttribArray(normalAttr);gl.vertexAttribPointer(normalAttr,3,gl.FLOAT,false,36,24)}
 function draw(b,m,kind=0){bindMesh(b);gl.uniform1f(kindUniform,kind);gl.uniformMatrix4fv(model,false,m);gl.drawArrays(gl.TRIANGLES,0,b.n)}
 // A light-space height buffer follows the player in fixed texel increments.
 // Scenery is static, so most frames reuse the previous map.
 // Tire marks use a bounded strip buffer. Points stay in world coordinates after a slide.
 const skid=gl.createBuffer(),marks=[],rearAxles=new Map();
 const stripCapacity=qualityCap>1?320:104,markVertices=new Float32Array(stripCapacity*54);
 function leaveMarks(q,id,dt){
  if(q.air||q.onRamp||!(q.spinTicks||q.drift||q.wall&&q.impact>.25)||q.v<5){rearAxles.delete(id);return}
  const t=track(q.s),rise=(track(q.s+2).y-track(q.s-2).y)*.25;
  const h=q.heading+(q.spinAngle||0),c=Math.cos(h),s=Math.sin(h);
  const tire=o=>{
   const dx=o*c-1.339*s,dz=-o*s-1.339*c;
   return [q.x+dx,t.y+.055+(dx*t.tx+dz*t.tz)*rise,q.z+dz]
  };
  const prev=rearAxles.get(id);
  if(prev&&Math.hypot(q.x-prev.x,q.z-prev.z)<.46&&Math.abs(angle(h-prev.h))<.15)return;
  const edges=[-.937,-.667,.667,.937].map(tire);
  if(prev&&dt<.18&&Math.hypot(q.x-prev.x,q.z-prev.z)<5){
   for(let k=0;k<=2;k+=2)marks.push({v:[prev.edges[k],prev.edges[k+1],edges[k+1],prev.edges[k],edges[k+1],edges[k]],age:0})
  }
  rearAxles.set(id,{x:q.x,z:q.z,h,edges});
  if(marks.length>stripCapacity)marks.splice(0,marks.length-stripCapacity)
 }
 function drawMarks(dt){
  if(!marks.length)return;
  let n=0;
  for(const m of marks){
   m.age+=dt;
   const f=.53*clamp((7-m.age)*.61,0,1);
   for(let j=0;j<6;j++){
    const v=m.v[j];markVertices[n++]=v[0];markVertices[n++]=v[1];markVertices[n++]=v[2];
    markVertices[n++]=j===0||j===3||j===5?-1:1;markVertices[n++]=f;markVertices[n++]=0;
    markVertices[n++]=0;markVertices[n++]=1;markVertices[n++]=0
   }
  }
  while(marks.length&&marks[0].age>7)marks.shift();
  gl.bindBuffer(gl.ARRAY_BUFFER,skid);gl.bufferData(gl.ARRAY_BUFFER,markVertices.subarray(0,n),gl.DYNAMIC_DRAW);
  draw({b:skid,n:n/9},I,7)
 }
 const uni=k=>gl.getUniformLocation(program,k);
 const shadowBase=uni('uShadowBase'),shadowSize=uni('uShadowPixel'),shadowMap=uni('uShadow'),contact=uni('uContact');
 const shadowRes=qualityCap>=2?1536:1024;
 function offscreen(size){
  const fb=gl.createFramebuffer(),depth=gl.createRenderbuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER,fb);
  gl.bindRenderbuffer(gl.RENDERBUFFER,depth);
  gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT16,size,size);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,depth);
  gl.bindRenderbuffer(gl.RENDERBUFFER,null);
  return {fb,depth}
 }
 function releaseTarget(t){
  if(!t)return;gl.deleteRenderbuffer(t.depth);gl.deleteFramebuffer(t.fb);gl.deleteTexture(t.tex)
 }
 function createShadow(){
  if(!highp||qualityCap<=1||gl.getParameter(gl.MAX_TEXTURE_SIZE)<shadowRes)return null;
  const obj=offscreen(shadowRes),tex=gl.createTexture();
  gl.activeTexture(gl.TEXTURE1);gl.bindTexture(gl.TEXTURE_2D,tex);
  gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,shadowRes,shadowRes,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
  for(const p of [gl.TEXTURE_MIN_FILTER,gl.TEXTURE_MAG_FILTER])gl.texParameteri(gl.TEXTURE_2D,p,gl.NEAREST);
  for(const p of [gl.TEXTURE_WRAP_S,gl.TEXTURE_WRAP_T])gl.texParameteri(gl.TEXTURE_2D,p,gl.CLAMP_TO_EDGE);
  gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,tex,0);
  const ok=gl.checkFramebufferStatus(gl.FRAMEBUFFER)===gl.FRAMEBUFFER_COMPLETE;
  gl.bindFramebuffer(gl.FRAMEBUFFER,null);gl.activeTexture(gl.TEXTURE0);
  obj.tex=tex;if(!ok){releaseTarget(obj);return null}
  return obj
 }
 const shadowTarget=studio?null:createShadow();
 let lightX=1e6,lightZ=1e6;
 function updateShadow(x,y,z){
  if(!shadowTarget)return;
  gl.uniform1f(shadowSize,1/shadowRes);
  const sx=x-y*sunSlope[0],sz=z-y*sunSlope[1];
  if(Math.max(Math.abs(sx-lightX),Math.abs(sz-lightZ))<19)return;
  const texel=160/shadowRes;
  lightX=Math.round(sx/texel)*texel;lightZ=Math.round(sz/texel)*texel;
  gl.uniform3fv(shadowBase,[lightX,0,lightZ]);
  gl.uniform1i(shadowMap,0);
  gl.bindFramebuffer(gl.FRAMEBUFFER,shadowTarget.fb);
  gl.viewport(0,0,shadowRes,shadowRes);gl.disable(gl.DITHER);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  for(const b of wb){
   if(!b.global&&b.sx1>=lightX-80&&b.sx0<=lightX+80&&b.sz1>=lightZ-80&&b.sz0<=lightZ+80)draw(b,I,-1)
  }
  gl.enable(gl.DITHER);gl.bindFramebuffer(gl.FRAMEBUFFER,null);
  gl.viewport(0,0,cw,ch);gl.uniform1i(shadowMap,1);gl.uniform1f(shadowSize,1/shadowRes)
 }
 // Four horizon faces are refreshed in turn. The sky and ground handle steep reflection rays.
 const cube=gl.TEXTURE_CUBE_MAP,probeUnit=gl.TEXTURE2;
 function createProbe(){
  const enabled=!studio&&qualityCap>1&&highp;
  const size=enabled?(qualityCap>=2?128:64):1;
  const tex=gl.createTexture();
  gl.activeTexture(probeUnit);gl.bindTexture(cube,tex);
  for(let i=0;i<6;i++)gl.texImage2D(gl.TEXTURE_CUBE_MAP_POSITIVE_X+i,0,gl.RGBA,size,size,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
  for(const k of [gl.TEXTURE_MIN_FILTER,gl.TEXTURE_MAG_FILTER])gl.texParameteri(cube,k,gl.LINEAR);
  for(const k of [gl.TEXTURE_WRAP_S,gl.TEXTURE_WRAP_T])gl.texParameteri(cube,k,gl.CLAMP_TO_EDGE);
  gl.activeTexture(gl.TEXTURE0);gl.uniform1i(uni('uScenery'),2);
  const target={tex,size,active:false};if(!enabled)return target;
  Object.assign(target,offscreen(size));
  gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_CUBE_MAP_POSITIVE_X,tex,0);
  const ok=gl.checkFramebufferStatus(gl.FRAMEBUFFER)===gl.FRAMEBUFFER_COMPLETE;
  gl.bindFramebuffer(gl.FRAMEBUFFER,null);if(!ok)return target;
  const prog=gl.createProgram();
  const vs=shader(gl.VERTEX_SHADER,`attribute vec3 aPos,aCol,aNormal;uniform mat4 view;varying mediump vec3 rgb;
   void main(){
    gl_Position=view*vec4(aPos,1.);
    vec3 c=aCol;
    if(c.r< -6.5)c=vec3(.64,.673,.69);
    else if(c.r< -5.5)c=vec3(.691,.316,.183);
    else if(c.r< -4.5)c=vec3(.175,.31,.452);
    else if(c.r< -3.5)c=vec3(.23,.233,.25);
    else if(c.r< -1.5)c=vec3(.068,.173,.119);
    else if(c.r<-.5)c=c.g<=0.?vec3(.097,.385,.512):mix(vec3(.39,.356,.30),vec3(.192,.314,.124),abs(aNormal.y));
    rgb=c*(vec3(.58,.674,.758)+vec3(.73,.55,.37)*abs(dot(aNormal,vec3(.51,.317,.801))));
   }`);
  const fs=shader(gl.FRAGMENT_SHADER,`precision mediump float;varying mediump vec3 rgb;void main(){gl_FragColor=vec4(rgb,1.);}`);
  gl.attachShader(prog,vs);gl.attachShader(prog,fs);
  gl.bindAttribLocation(prog,pos,'aPos');gl.bindAttribLocation(prog,col,'aCol');gl.bindAttribLocation(prog,normalAttr,'aNormal');
  gl.linkProgram(prog);gl.deleteShader(vs);gl.deleteShader(fs);
  if(!gl.getProgramParameter(prog,gl.LINK_STATUS)){gl.deleteProgram(prog);return target}
  return {...target,active:true,prog,loc:gl.getUniformLocation(prog,'view')}
 }
 const probe=createProbe(),horizons=[[1,0,0],[-1,0,0],[0,0,1],[0,0,-1]],lastCapture=[];
 let captureId=0,captureTick=0;
 function capture(x,y,z){
  if(!probe.active||!wb.length)return;
  if(captureId>=4&&qualityCap<2&&(captureTick++%2))return;
  const face=captureId++%4,dir=horizons[face],previous=lastCapture[face];
  if(previous&&Math.hypot(x-previous[0],z-previous[2],y-previous[1])<1.35)return;
  const origin=lastCapture[face]=[x,y,z];
  gl.bindFramebuffer(gl.FRAMEBUFFER,probe.fb);
  gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_CUBE_MAP_POSITIVE_X+[0,1,4,5][face],probe.tex,0);
  gl.viewport(0,0,probe.size,probe.size);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(probe.prog);
  const project=[1,0,0,0,0,1,0,0,0,0,-1.012,-1,0,0,-2.012,0];
  const view=look(origin,[x+dir[0],y,z+dir[2]],[0,-1,0]);
  gl.uniformMatrix4fv(probe.loc,false,mul(project,view));
  for(const b of wb){
   const dx=b.x-x,dz=b.z-z,forward=dx*dir[0]+dz*dir[2],side=Math.abs(dx*dir[2]-dz*dir[0]);
   if(b.global||forward < -b.r||forward>164+b.r||side>forward+1.42*b.r)continue;
   bindMesh(b);gl.drawArrays(gl.TRIANGLES,0,b.n)
  }
  gl.useProgram(program);gl.bindFramebuffer(gl.FRAMEBUFFER,null);gl.viewport(0,0,cw,ch)
 }
 // Rear axle speed, revs and tire haze are visual state only. No pre-launch motion or grip changes.
 const plumes=new Map();
 function wheelHaze(key,q,model,press,dt,local){
  let s=plumes.get(key);
  if(!s){s={heat:0,held:0,next:0,turn:0};plumes.set(key,s)}
  s.held=press?s.held+dt:0;
  s.heat=mix(s.heat,press?1:0,1-Math.exp(-dt*(press?5.5:7.6)));
  const burn=press?Math.min(1,.08+.48*(1-Math.exp(-s.held*1.4))+.13*s.held):0;
  s.turn=wrap(s.turn+dt*s.heat*(21+36*burn),TAU);
  const sliding=!q.air&&(q.spinTicks>0||q.drift&&q.v>10||q.elapsed<1.2&&q.v>2);
  const power=burn||(sliding?.79:0);
  const rate=burn?4+11*burn:sliding?clamp(10+(q.tireSlip||0)*1.6,11,23):0;
  if(!rate){s.next=0;return s}
  const budget=qualityCap===1?28:50,limit=local?budget:budget*.72;
  s.next-=Math.min(dt,.12);
  while(s.next<=0){
   s.next+=1/(rate*(local?1:.48));
   if(particles.length>=limit)break;
   const h=q.heading+(q.spinAngle||0),sn=Math.sin(h),cs=Math.cos(h),ay=track(q.s).y;
   for(const side of [-1,1]){
    const wide=model.axleX+(burn?.132:0);
    const rear=model.axleZ-(burn?.27:.12);
    particles.push({x:q.x+sn*rear+cs*side*wide,y:ay+.08,z:q.z+cs*rear-sn*side*wide,
     dx:cs*side*(.37+Math.random()*.55)-sn*(burn?1.27:.42),
     dz:-sn*side*(.37+Math.random()*.55)-cs*(burn?1.27:.42),
     age:0,seed:Math.random()*82,power,held:!!burn,
     life:(burn?.7+.53*power:.52)+Math.random()*.28})
   }
  }
  return s
 }
 const panePass=uni('uGlass');
 function glassPass(car,matrix){
  // Use the nearest surface only, even where a side pane overlaps the far window.
  gl.colorMask(false,false,false,false);draw(car.windows,matrix,1);
  gl.colorMask(true,true,true,true);gl.depthFunc(gl.EQUAL);gl.depthMask(false);
  gl.enable(gl.BLEND);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);
  gl.uniform1f(panePass,1);draw(car.windows,matrix,1);gl.uniform1f(panePass,0);
  gl.disable(gl.BLEND);gl.depthMask(true);gl.depthFunc(gl.LESS)
 }
 const studioPass=uni('uStudio');
 function showModel(index,azimuth,elevation,zoom){
  const width=canvas.clientWidth,height=canvas.clientHeight;
  if(!width||!height)return;
  const density=Math.min(2.45,Math.max(1.2,window.devicePixelRatio||1),Math.sqrt(2350000/(width*height)));
  const w=Math.round(width*density),h=Math.round(height*density);
  if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  gl.viewport(0,0,w,h);
  const aspect=w/h,aim=index===1?.694:.58,radius=10.82,dist=radius*Math.cos(elevation);
  const e=[Math.sin(azimuth)*dist,aim+radius*Math.sin(elevation),-Math.cos(azimuth)*dist];
  const f=zoom*Math.min(aspect*3.12,5.9)/(1+.52*Math.max(0,Math.sin(elevation)-.285));
  const projection=[f/aspect,0,0,0,0,f,0,0,0,0,-1.004,-1,0,0,-.401,0];
  const matrix=mul(projection,look(e,[0,aim,0]));
  gl.uniformMatrix4fv(vp,false,matrix);gl.uniform3fv(eye,e);gl.uniform3fv(contact,[0,0,index]);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.uniform1f(studioPass,1);gl.depthMask(false);gl.depthFunc(gl.LEQUAL);
  draw(skyB,transform(...e,0),4);
  gl.depthMask(true);gl.depthFunc(gl.LESS);
  const model=carModel(index);
  for(const flip of [-1,1]){
   const body=transform(0,-.004*flip,0,0);body[5]=flip;
   gl.uniform1f(studioPass,flip===-1?2:1);
   draw(model.body,body,1);
   for(const w of model.wheels)draw(w.buffer,mul(body,translate(w.x,w.y,w.z)),1);
   glassPass(model,body);
   if(flip===-1)gl.clear(gl.DEPTH_BUFFER_BIT);
   else{
    gl.enable(gl.BLEND);gl.depthMask(false);
    gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE,gl.ZERO,gl.ONE);
    draw(model.lenses,body,5);gl.disable(gl.BLEND);gl.depthMask(true)
   }
  }
 }
 let cw=0,ch=0,shake=0,speedLens=0;const particles=[],fragments=[],wheelStates=new Map(),impactSeen=new Map();
 return {showModel,render(p,dt,others=[],intro=null,focusCar=specs.indexOf(car),focusLabel=null,preGas=null){const w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;const dpr=Math.min(window.devicePixelRatio||1,qualityCap,Math.sqrt((qualityCap>=2?2900000:1800000)/(w*h))),ww=Math.round(w*dpr),hh=Math.round(h*dpr);if(cw!==ww||ch!==hh){cw=ww;ch=hh;canvas.width=ww;canvas.height=hh;gl.viewport(0,0,ww,hh)}
 const t=track(p.s),x=p.x,z=p.z,y=t.y+(p.height||0)*.925;if(intro===null||intro>.385){updateShadow(x,t.y,z);capture(x,y+.98,z)}else gl.uniform1f(shadowSize,0);const hcar=p.heading,fx=Math.sin(hcar),fz=Math.cos(hcar);
 // Move from the island to a low rear three-quarter shot, then lock on before counting.
 speedLens=mix(speedLens,intro===null?(clamp((p.v-24)/44,0,1)*5+(p.boost||p.padTime>0?4:0)):0,1-Math.exp(-dt*5));
 shake=mix(shake,p.impact||0,1-Math.exp(-dt*12));
 const jolt=shake*.10*Math.sin(performance.now()*.057);
 const aspect=w/h,portrait=clamp((1.34-aspect)*1.09,0,1),motion=ease(0,17,Math.abs(p.v));
 const distance=5.24+Math.min(1.2,(p.height||0)*.145)+1.09*motion+.019*Math.abs(p.v)+portrait*(1.36+Math.max(0,.59-aspect)*7);
 const slope=(track(p.s+6).y-track(p.s-6).y)/12*Math.cos(hcar-t.heading);
 const progress=intro===null?1:intro,arc=(1-ease(.60,1,progress))*(others.length?.311:1.043);
 const follow=distance*Math.cos(arc),offset=distance*Math.sin(arc)+jolt;
 const camY=1.594+1.044*motion+.36*portrait+(1-Math.cos(arc))*.67+(focusCar===1?.19:0)*(1-motion);
 const aim=mix(focusCar===1?.181:.158,.127,motion)+portrait*.012;
 const e=[x-fx*follow+fz*offset,y+camY-slope*follow+jolt*.3,z-fz*follow-fx*offset];
 const target=[x,y+camY-distance*aim,z];
 if(intro!==null){
  const k=ease(.04,.681,intro),alt=(Math.pow(175,1-k)-1)/174;
  const height=Math.max(1750,1440*h/w),shiftX=(-76-x)*alt,shiftZ=(-40-z)*alt;
  e[0]+=shiftX;e[1]+=height*alt;e[2]+=shiftZ-273*alt;
  target[0]+=shiftX;target[1]-=alt*.4;target[2]+=shiftZ+48*alt
 }
 const f=1/Math.tan((mix(60,51.5+4.1*motion,ease(.27,.7,progress))+portrait*16+speedLens)*Math.PI/360),near=Math.max(.44,(e[1]-t.y)*.045),far=4400;const projection=[f/aspect,0,0,0,0,f,0,0,0,0,(far+near)/(near-far),-1,0,0,2*far*near/(near-far),0];gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);const matrix=mul(projection,look(e,target));gl.uniformMatrix4fv(vp,false,matrix);gl.uniform3fv(eye,e);gl.uniform1f(timeUniform,performance.now()*.001);const vx=target[0]-e[0],vz=target[2]-e[2],vl=Math.hypot(vx,vz)||1,ux=vx/vl,uz=vz/vl;
 for(const chunk of wb){if(chunk.global)continue;const dx=chunk.x-e[0],dz=chunk.z-e[2],along=dx*ux+dz*uz;const side=Math.abs(dx*uz-dz*ux),tanH=aspect/f;const range=chunk.roadside?(qualityCap>=2?390:qualityCap>1?270:195):1170;
  if(intro===null||intro>.49){
   if(along < -chunk.r-8||dx*dx+dz*dz>(range+chunk.r)**2||side>Math.max(0,along)*tanH+chunk.r*(1+tanH)+10)continue
  }else if(chunk.roadside&&(e[1]-t.y>230||dx*dx+dz*dz>(range+chunk.r)**2))continue;
  draw(chunk,I)}
 for(const chunk of wb)if(chunk.global)draw(chunk,I);gl.depthMask(false);gl.depthFunc(gl.LEQUAL);draw(skyB,transform(e[0],e[1],e[2],0),4);gl.depthFunc(gl.LESS);gl.depthMask(true);
 gl.enable(gl.BLEND);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(false);
 leaveMarks(p,focusLabel?.id||'local',dt);
 for(const other of others)if(!other.dnf)leaveMarks(other.pose,other.id,dt);
 drawMarks(dt);
 const graded=(q,lift)=>{const t=track(q.s),slope=(track(q.s+1).y-track(q.s-1).y)*.5,delta=q.heading-t.heading;return mul(mul(transform(q.x,t.y+lift,q.z,q.heading),rotationX(-Math.atan(slope*Math.cos(delta)))),rotationZ(Math.atan(slope*Math.sin(delta))))};
 const shade=q=>{
  const m=mul(q.onRamp?mul(mul(graded(q,q.height+.105),rotationX(-(q.rampPitch||0))),rotationZ(q.rollAngle||0)):graded(q,.061),rotationY(-(q.spinAngle||0)));
  const ax=-sunSlope[0],az=-sunSlope[1];
  gl.uniform3fv(contact,[ax*m[0]+az*m[2],ax*m[8]+az*m[10],q.air?q.height:0]);
  draw(shb,m,2)
 };
 shade(p);for(const other of others){if(!other.dnf){const q=other.pose;shade(q)}}gl.depthMask(true);gl.disable(gl.BLEND);function vehicle(q,index,id,press=false,local=false){
 const model=carModel(index),ty=track(q.s).y;
 const spool=wheelHaze(id,q,model,press,dt,local);
 gl.uniform3fv(contact,[spool.heat,preGas!==null?1:0,index]);
 let state=wheelStates.get(id);if(!state){state={spin:0,v:q.v,h:q.heading,roll:0,pitch:0,steer:0};wheelStates.set(id,state)}const elapsed=Math.max(.001,dt),yaw=angle(q.heading-state.h)/elapsed,accel=(q.v-state.v)/elapsed;state.spin=wrap(state.spin+q.v*dt/.365,TAU);const k=1-Math.exp(-dt*7);state.steer=mix(state.steer,clamp(-yaw*.24,-.32,.32),k);state.roll=mix(state.roll,clamp(yaw*Math.abs(q.v)*.0019+(q.impactSide||0)*(q.impact||0)*.075,-.13,.13),k);state.pitch=mix(state.pitch,clamp(-accel*.0025,-.075,.075),k);state.v=q.v;state.h=q.heading;
 const aligned=mul(graded(q,(q.height||0)-.009),rotationX(q.air?-clamp(q.vy*.016,-.16,.16):-(q.rampPitch||0)));
 const roll=mul(mul(translate(0,.53,0),rotationZ(q.rollAngle||0)),translate(0,-.53,0));
 const base=mul(mul(aligned,roll),rotationY(-(q.spinAngle||0))),body=mul(mul(mul(base,translate(0,.42,0)),rotationZ(state.roll)),mul(rotationX(state.pitch-.007*spool.heat+.0027*spool.heat*Math.sin(performance.now()*.097)),translate(0,-.42,0)));draw(model.body,body,1);
 for(const w of model.wheels){const pos=mul(base,translate(w.x,w.y,w.z)),steer=w.front?rotationY(state.steer):rotationY(0);draw(w.buffer,mul(mul(pos,steer),rotationX(-state.spin-(w.front?0:spool.turn))),1)}
 glassPass(model,body);
 gl.enable(gl.BLEND);gl.depthMask(false);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE,gl.ZERO,gl.ONE);
 draw(model.lenses,body,5);
 if(q.boost||q.padTime>0||q.launch>0)draw(model.flames,body,6);
 gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ONE,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(true);gl.disable(gl.BLEND)
 }
 vehicle(p,focusCar,focusLabel?.id||'local',preGas===true,true);
 for(const other of others)if(!other.dnf)vehicle(other.pose,other.car,other.id,preGas!==null&&other.gridGas);
 // Contact sparks follow the recorded impulse location. Effects have a fixed mobile-friendly budget.
 for(const item of [{id:focusLabel?.id||'local',pose:p},...others]){const q=item.pose;if(item.dnf)continue;const seq=q.impactSeq||0,old=impactSeen.get(item.id)||0,ty=track(q.s).y,heading=q.heading;
 if(seq>old&&q.impact>.055){const n=Math.min(14,Math.ceil(q.impact*13)+2);for(let i=0;i<n&&fragments.length<36;i++){const dir=heading+Math.PI+(Math.random()-.5)*2.5,vel=2+Math.random()*7;fragments.push({x:q.impactX,z:q.impactZ,y:ty+.50,vx:Math.sin(dir)*vel,vz:Math.cos(dir)*vel,vy:1+Math.random()*3.5,age:0,life:.28+Math.random()*.45,h:dir,metal:i%4===0})}}impactSeen.set(item.id,Math.max(old,seq));
 }
 gl.enable(gl.BLEND);gl.depthMask(false);
 for(let i=particles.length-1;i>=0;i--){
  const a=particles[i];a.age+=dt;
  if(a.age>=a.life){particles.splice(i,1);continue}
  const f=a.age/a.life,scale=(.27+1.12*f)*(.58+a.power*.68);
  const angleToEye=Math.atan2(e[0]-a.x,e[2]-a.z);
  gl.uniform3fv(contact,[a.seed,a.power,f]);
  draw(sb,mul(transform(a.x+a.age*a.dx,a.y+.093+f*(a.held?.63:.78),a.z+a.age*a.dz,angleToEye,scale),rotationX(-1.57)),3)
 }
 gl.depthMask(true);gl.disable(gl.BLEND);
 for(let i=fragments.length-1;i>=0;i--){const a=fragments[i];a.age+=dt;if(a.age>a.life){fragments.splice(i,1);continue}a.x+=a.vx*dt;a.z+=a.vz*dt;a.y+=a.vy*dt;a.vy-=9.8*dt;draw(a.metal?chipB:sparkB,transform(a.x,a.y,a.z,a.h+a.age*(a.metal?7:1),Math.max(.15,1-a.age/a.life)),0)}

 const labels=[];for(const other of (focusLabel?[...others,focusLabel]:others)){if(other.dnf)continue;const q=other.pose,X=q.x,Y=track(q.s).y+(q.height||0)+2.25,Z=q.z;const a=matrix;const cx=a[0]*X+a[4]*Y+a[8]*Z+a[12],cy=a[1]*X+a[5]*Y+a[9]*Z+a[13],cw=a[3]*X+a[7]*Y+a[11]*Z+a[15];if(cw>0&&Math.abs(cx/cw)<.95&&Math.abs(cy/cw)<.95)labels.push({id:other.id,name:other.name,x:(cx/cw*.5+.5)*w,y:(.5-cy/cw*.5)*h})}return labels;
 },dispose(){for(const b of [...wb,...cb.flatMap(c=>[c.body,c.windows,c.lenses,c.flames,...c.wheels.map(w=>w.buffer)]),sb,shb,skyB,sparkB,chipB])gl.deleteBuffer(b.b);releaseTarget(shadowTarget);if(probe.prog)gl.deleteProgram(probe.prog);if(probe.fb)releaseTarget(probe);else gl.deleteTexture(probe.tex);gl.deleteTexture(noiseTex);gl.deleteTexture(firTex);gl.deleteTexture(badgeTex);gl.deleteBuffer(skid);gl.deleteProgram(program);const ext=gl.getExtension('WEBGL_lose_context');if(ext)ext.loseContext()}}
}
const fmt=t=>{const ms=Math.floor(Math.max(0,t)*1000);return Math.floor(ms/60000)+':'+String(Math.floor(ms/1000)%60).padStart(2,'0')+'.'+String(ms%1000).padStart(3,'0')};
let cleanup=null;
function start(index=0,opts={}){if(cleanup)cleanup();const car=specs[index]||specs[0],net=opts.network,replay=opts.replay,home=document.getElementById('home');if(!document.getElementById('cgStyle')){const st=document.createElement('style');st.id='cgStyle';st.textContent=css+'#cgControls #cgNitro{position:absolute;right:max(14px,env(safe-area-inset-right));bottom:calc(max(15px,env(safe-area-inset-bottom)) + clamp(110px,32vmin,177px) + 9px);width:clamp(56px,12vmin,82px);height:clamp(46px,12vmin,68px);background:#895614d9;border-color:#ffd789}#cgNitro svg{width:30px;height:30px}#cgNitro.active{background:#f1b83d;color:#fff}#cgNitro[data-mode="2"]{background:#228ecb}#cgNitro[data-mode="3"]{background:#b33ad4;box-shadow:0 0 20px #e976ff}#cgMeter{position:absolute;left:50%;top:65px;transform:translateX(-50%);width:clamp(112px,34vw,290px);height:12px;background:#081522db;border:1px solid #ffffff85;border-radius:8px;overflow:hidden}#cgMeterFill{height:100%;width:0;background:#ffc94c;transition:width .09s linear}#cgMeter[data-mode="2"] #cgMeterFill{background:#36c8ff}#cgMeter[data-mode="3"] #cgMeterFill{background:#ee55ff}#cgMeter[data-full="true"] #cgMeterFill{background:#df5afa}#cgBlue{position:absolute;top:0;bottom:0;display:none;background:#24aeffb0;border:1px solid #bceeff}#cgLaunch{position:absolute;left:50%;top:55%;transform:translateX(-50%);font-size:14px;text-align:center;font-weight:800;letter-spacing:.04em;text-shadow:0 2px 8px #000}#cgLaunch[hidden]{display:none}#cgLaunch.ready{color:#a7ffc4}#cgRace.boost3{box-shadow:inset 0 0 48px #e65cff88}#cgRace.boost3 #cgHud{box-shadow:inset 0 0 32px #e65cff77}#cgGas.launch-window{box-shadow:0 0 22px #6aff9e;outline:2px solid #a5ffca}@media(orientation:portrait){#cgControls #cgNitro{bottom:calc(max(15px,env(safe-area-inset-bottom)) + clamp(94px,30vw,150px) + 9px)}}@media(max-height:310px) and (orientation:landscape){#cgControls #cgNitro{bottom:calc(max(15px,env(safe-area-inset-bottom)) + 113px);height:44px}#cgMeter{top:50px}}'+'#cgLabels{position:absolute;inset:0;pointer-events:none}#cgLabels span{position:absolute;transform:translate(-50%,-100%);white-space:nowrap;background:#091725c9;color:#fff;padding:3px 7px;border-radius:5px;font-size:12px;font-weight:700;text-shadow:0 1px 2px #000}#cgWatch{position:absolute;left:50%;bottom:14px;transform:translateX(-50%);background:#091725e8;color:#fff;border:1px solid #ffffff55;border-radius:10px;padding:10px;display:flex;gap:8px;align-items:center;z-index:2;font:700 12px Arial}#cgWatch[hidden]{display:none}#cgWatch button{background:#ff8257;color:#14202a;border:0;border-radius:6px;padding:8px;font-weight:700;white-space:nowrap}#cgResult .standing{display:flex;justify-content:space-between;gap:10px;text-align:left;padding:6px;border-bottom:1px solid #ffffff22}#cgResult .standing span{overflow:hidden;text-overflow:ellipsis}#cgPosition{position:absolute;right:calc(max(12px,env(safe-area-inset-right)) + 132px);top:max(12px,env(safe-area-inset-top));background:#081522b8;padding:7px 10px;border-radius:8px;font-weight:800}@media(orientation:portrait){#cgPosition{right:max(12px,env(safe-area-inset-right));top:calc(max(12px,env(safe-area-inset-top)) + 98px)}}@media(max-height:355px){#cgSpeed{padding:3px 9px;min-width:70px}#cgMap{width:88px;height:79px}#cgPosition{right:calc(max(12px,env(safe-area-inset-right)) + 96px)}}@media(max-width:360px){#cgMap{width:84px;height:75px}#cgStats{padding:6px;gap:6px}}';st.textContent+=`#cgRace.is-intro #cgHud>*:not(#cgTop),#cgRace.is-intro #cgTop>*:not(#cgExit),#cgRace.is-intro #cgControls,#cgRace.is-intro #cgLabels{visibility:hidden}
#cgRace.is-grid #cgStats,#cgRace.is-grid #cgMeter,#cgRace.is-grid #cgNitro,#cgRace.is-grid #cgPosition{visibility:hidden}
#cgRace #cgCount{top:max(18.8%,68px);font-size:clamp(45px,13vmin,94px);font-weight:900;line-height:.96;font-variant-numeric:tabular-nums;letter-spacing:-.052em;padding-right:.08em;text-shadow:0 3px 17px #050a14a6,0 1px 4px #050a1488}
#cgLamps{position:absolute;top:max(12px,env(safe-area-inset-top));left:50%;transform:translateX(-50%);display:flex;gap:clamp(6px,1.8vmin,14px);padding:7px 13px;border-radius:25px;background:#09111bea;border:1px solid #ffffff40;box-shadow:0 4px 17px #0611204d}
#cgLamps i{display:block;height:clamp(10px,3.1vmin,22px);aspect-ratio:1;border-radius:50%;background:#272e38;box-shadow:inset 0 2px 4px #0008}
#cgLamps .hot{background:radial-gradient(circle at 46% 39%,#ffbd96,#ff2918 53%,#b20b02);box-shadow:0 0 12px #ff3819b5}
#cgRace:not(.is-grid) #cgLamps{display:none}
#cgRace #cgLaunch{top:max(31%,109px);font:italic 900 clamp(12px,3.6vmin,20px) Arial,sans-serif;letter-spacing:.095em;text-shadow:0 1px 5px #001123,0 2px 14px #000;white-space:nowrap}
#cgRace:not(.is-grid) #cgCount{top:34%;color:#bcffcf}
@media(max-height:340px){#cgRace #cgCount{top:62px;font-size:39px}#cgRace #cgLaunch{top:95px;font-size:12px}}
@media(orientation:portrait){#cgRace #cgCount{top:23%}#cgRace #cgLaunch{top:30%}#cgLamps{top:calc(12px + env(safe-area-inset-top))}}
`;document.head.appendChild(st)}
 const root=document.createElement('div');root.id='cgRace';root.innerHTML='<canvas id="cgCanvas" aria-label="カルデラGP・島の山岳コース"></canvas><div id="cgHud"><div id="cgTop"><button id="cgExit" aria-label="HOMEへ戻る">‹</button><div id="cgStats"><div><small>LAP</small><b id="cgLap">1/1</b></div><div><small>TIME</small><b id="cgTime">0:00.000</b></div></div><canvas id="cgMap" width="312" height="280" aria-label="コースマップ"></canvas></div><div id="cgMeter" role="meter" aria-label="ニトロ" aria-valuemin="0" aria-valuemax="100" aria-valuenow="0"><div id="cgMeterFill"></div><div id="cgBlue"></div></div><div id="cgLamps" aria-hidden="true"><i></i><i></i><i></i><i></i><i></i></div><div id="cgCount" hidden></div><div id="cgLaunch" hidden></div><div id="cgDrift" hidden>DRIFT</div><div id="cgTip">← / → · W</div><div id="cgSpeed"><b id="cgKmh">0</b><small>km/h</small><small id="cgHeight" style="margin-top:5px;color:#ffd296">ALT 6 m</small></div></div><div id="cgControls"><button id="cgNitro" aria-label="ニトロ"><svg viewBox="0 0 32 32"><path d="M18 2 7 18h9l-2 12 12-17h-9z"/></svg></button><div id="cgPedals"><button id="cgGas" aria-label="アクセル"><svg viewBox="0 0 24 24"><rect x="8" y="3" width="8" height="18" rx="2"/><path d="M10 7h4m-4 4h4m-4 4h4"/></svg></button></div><div id="cgWheel" role="slider" aria-label="ステアリング・ダブルタップで360度回転、2回目を左右にドラッグして進路変更" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0" tabindex="0"><svg viewBox="0 0 64 64"><circle cx="32" cy="32" r="27"/><circle cx="32" cy="32" r="8"/><path d="M7 23 25 29M57 23 39 29M32 40V59M23 6h18" stroke-linecap="round"/></svg></div></div><div id="cgLabels"></div><div id="cgPosition" hidden></div><div id="cgWatch" hidden><span id="cgWatchName"></span><button id="cgNext">NEXT</button><button id="cgSkip">SKIP</button></div><div id="cgResult" hidden></div>';
 if(opts.localOnly){
  const tag=document.createElement('div');tag.id='cgLocal';
  tag.textContent='端末記録のみ';
  tag.style.cssText='position:absolute;left:50%;transform:translateX(-50%);bottom:max(14px,env(safe-area-inset-bottom));font:600 12px Arial,sans-serif;color:#fff;background:#071321d9;white-space:nowrap;padding:6px 11px;border-radius:14px;pointer-events:none';
  root.querySelector('#cgHud').appendChild(tag)
 }
 document.body.appendChild(root);home.inert=true;home.style.visibility='hidden';const el=id=>root.querySelector('#'+id);const canvas=el('cgCanvas'),count=el('cgCount'),result=el('cgResult');let render;
 const input={spin:0,gas:false,brake:false,steer:0,drift:false,nitro:0},keys=new Set(),held={gas:null,wheel:null};let launchArmed=false,wasGas=false,nitroSeq=0;let p=initial(),raf=0,dead=false,phase='intro',startAt=Infinity,last=performance.now(),acc=0,finishTime=0,countSteps=0,localTicks=0,previousPose=null;
 // The camera fly-in is presentation only. The server replays exactly 600 pre-launch inputs.
 const lights=Array.from(el('cgLamps').children);
 const flyInMs=3450;
 let arrival=null;
 function showGrid(stage,remaining,showGo=false){
  const active=stage==='count';
  if(opts.localOnly)el('cgLocal').hidden=!active;
  root.classList.toggle('is-intro',stage==='intro');root.classList.toggle('is-grid',active);
  count.hidden=!(active||showGo);
  const digit=clamp(Math.ceil(remaining/1000),1,5);
  const title=active?String(digit):showGo?'GO':'';
  if(count.textContent!==title)count.textContent=title;
  if(active||showGo)for(let i=0;i<5;i++)lights[i].classList.toggle('hot',active&&i<=5-digit)
 }
 showGrid('intro',0);
 const listeners=[];function on(o,e,fn,options){o.addEventListener(e,fn,options);listeners.push(()=>o.removeEventListener(e,fn,options))}
 const viewport=document.querySelector('meta[name="viewport"]'),originalViewport=viewport?.getAttribute('content');if(viewport)viewport.setAttribute('content','width=device-width,initial-scale=1,minimum-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover');const blockGesture=e=>{if(e.cancelable)e.preventDefault()};for(const ev of ['gesturestart','gesturechange','gestureend','dblclick','contextmenu'])on(root,ev,blockGesture,{passive:false});let lastTap=0;on(root,'touchend',e=>{const now=performance.now();if(e.target.closest?.('#cgControls')&&now-lastTap<350&&e.cancelable)e.preventDefault();lastTap=now},{passive:false});
 function release(){held.gas=held.wheel=null;keys.clear();input.gas=input.brake=input.drift=false;input.steer=0;el('cgNitro').classList.remove('active');el('cgGas').classList.remove('active');el('cgWheel').querySelector('svg').style.transform='';}
 function exit(){if(dead)return;dead=true;if(net)net.leave();if(replay)replay.leave();cancelAnimationFrame(raf);release();for(const f of listeners)f();if(viewport&&originalViewport!==null)viewport.setAttribute('content',originalViewport);if(render)render.dispose();root.remove();home.style.visibility='';home.inert=false;cleanup=null;document.getElementById('soloBtn')?.focus()}
 cleanup=exit;el('cgExit').onclick=exit;
 function outcome(error){phase='done';release();result.hidden=false;root.classList.add('result-open');const bestKey='coastline-solo-caldera-'+car.name;let prev=Infinity,best=false;if(!error){try{const old=Number(localStorage.getItem(bestKey));if(old>0)prev=old;best=p.elapsed<prev;if(best)localStorage.setItem(bestKey,String(p.elapsed))}catch{}}
 result.innerHTML=error?'<section><h2>3D描画エラー</h2><p>WebGL対応ブラウザで開いてください。</p><div class="actions"><button id="cgBack">HOME</button></div></section>':'<section><h2>FINISH</h2><strong>'+fmt(p.elapsed)+'</strong><p>'+car.name+' · 1 LAP</p><p>'+(best?'NEW BEST':Number.isFinite(prev)?'BEST '+fmt(prev):'LOCAL TIME')+' · 端末内記録</p><p>'+(opts.localOnly?'この走行は端末内のみ。共通ランキングには反映されません。':'共通ランキングは未接続')+'</p><div class="actions"><button id="cgAgain">RETRY</button><button id="cgBack">HOME</button></div></section>';el('cgBack').onclick=exit;if(el('cgAgain'))el('cgAgain').onclick=()=>{exit();if(opts.retry)opts.retry();else start(index,opts)};if(!error&&replay){const note=result.querySelector('section p:nth-of-type(3)');note.textContent='共通ランキングへ記録を送信中…';replay.finish().then(r=>{if(!dead){result.querySelector('strong').textContent=fmt(r.ms/1000);note.textContent='サーバー検証済み · ランキング反映完了'}}).catch(e=>{if(!dead)note.textContent='ランキング保存失敗 · '+e.message})}}
 try{render=renderer(canvas,car)}catch(e){if(net)net.leave();if(replay)replay.leave();outcome(true);return}
 let gasPress=-1000,gasTap=-1000;for(const [id,k] of [['cgGas','gas']]){const b=el(id);on(b,'pointerdown',e=>{e.preventDefault();if(held[k]!==null)return;const ts=performance.now();if(ts-gasTap<310){spinRequest();gasTap=-1000;gasPress=-1000}else gasPress=ts;held[k]=e.pointerId;try{b.setPointerCapture(e.pointerId)}catch{};b.classList.add('active')});for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(b,ev,e=>{if(held[k]===e.pointerId){gasTap=ev==='pointerup'&&performance.now()-gasPress<210?performance.now():-1000;held[k]=null;b.classList.remove('active')}})}
 const nitroButton=el('cgNitro');function nitroTap(e){e.preventDefault();if((net&&net.clock()<net.snapshot.startAt)||(!net&&phase!=='race'))return;nitroSeq++;input.nitro=nitroSeq;if(net){net.input={...net.input,nitro:nitroSeq,drift:false};net.tick?.()}}on(nitroButton,'pointerdown',nitroTap);on(nitroButton,'click',e=>{if(e.detail===0)nitroTap(e)});const wheel=el('cgWheel');let originX=0,originY=0,tapAt=0,wheelLastTap=-1000,dragged=false,secondTap=false;
 function spinRequest(){
  if(net?net.clock()<net.snapshot.startAt:phase!=='race')return;
  input.spin++;if(net){net.input={...net.input,spin:input.spin};net.tick?.()}
 }
 function wheelMove(e){if(held.wheel!==e.pointerId)return;
 if(Math.hypot(e.clientX-originX,e.clientY-originY)>13)dragged=true;const r=wheel.getBoundingClientRect();input.steer=clamp((e.clientX-originX)/(r.width*.32),-1,1);wheel.setAttribute('aria-valuenow',String(Math.round(input.steer*100)))}
 on(wheel,'pointerdown',e=>{e.preventDefault();if(held.wheel!==null)return;held.wheel=e.pointerId;originX=e.clientX;originY=e.clientY;tapAt=performance.now();dragged=false;
 secondTap=tapAt-wheelLastTap<320;wheelLastTap=-1000;if(secondTap)spinRequest();
 try{wheel.setPointerCapture(e.pointerId)}catch{};wheelMove(e)});on(wheel,'pointermove',wheelMove);for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(wheel,ev,e=>{if(held.wheel===e.pointerId){const now=performance.now();
 if(ev==='pointerup'&&!secondTap&&!dragged&&now-tapAt<235&&Math.hypot(e.clientX-originX,e.clientY-originY)<14){
  wheelLastTap=now
 }else wheelLastTap=-1000;
 held.wheel=null;input.steer=0;wheel.setAttribute('aria-valuenow','0')}});
 const codes=['Space','ArrowUp','ArrowLeft','ArrowRight','KeyW','KeyA','KeyD','ShiftLeft','ShiftRight','KeyN'];on(window,'keydown',e=>{if(e.code==='Escape'){exit();return}if(codes.includes(e.code)){e.preventDefault();if(!keys.has(e.code)){if(e.code==='Space')spinRequest();if(e.code==='KeyN'||e.code==='ShiftLeft'||e.code==='ShiftRight')nitroTap(e);}keys.add(e.code)}});on(window,'keyup',e=>keys.delete(e.code));on(window,'blur',release);on(document,'visibilitychange',()=>{if(document.hidden)release()});on(canvas,'webglcontextlost',e=>{e.preventDefault();cancelAnimationFrame(raf);if(net)net.leave();if(replay)replay.leave();outcome(true)});
 const map=el('cgMap').getContext('2d'),background=document.createElement('canvas');
 background.width=312;background.height=280;
 const mapXY=atlas(background,true);
 function drawMap(pose=p,players=[]){
 el('cgHeight').textContent='ALT '+Math.round(track(pose.s).y+(pose.height||0))+' m';
 if(!map)return;
 map.clearRect(0,0,312,280);map.drawImage(background,0,0);
 function dot(q,color,r){if(!q||!Number.isFinite(q.x)||!Number.isFinite(q.z))return;const a=mapXY(q);map.beginPath();map.arc(...a,r*1.95,0,TAU);map.fillStyle=color;map.fill();map.strokeStyle='#0b1a26';map.lineWidth=3;map.stroke()}for(const q of players)if(!q.self&&!q.dnf)dot(q.pose,q.finished?'#9ba6ad':'#62d8ff',4.4);dot(pose,'#ff8257',5.6);}

 let seen=null,watchIndex=0,skipped=false,networkEnded=false,netError=null,visualError={x:0,z:0,s:0,h:0,v:0},displayOwn=null,simClock=0,remoteClock=0,wasActive=false;const remoteVisual=new Map(),snapshots=[],inputHistory=[];const labelNodes=new Map();if(net)net.onError=e=>{netError=e.message};el('cgNext').onclick=()=>watchIndex++;el('cgSkip').onclick=()=>{skipped=true};
 let worldResultUI=null;
 function onlineResult(s,self,error){
  if(networkEnded&&!worldResultUI)return;
  networkEnded=true;phase='done';release();el('cgControls').hidden=true;el('cgWatch').hidden=true;result.hidden=false;root.classList.add('result-open');
  if(!worldResultUI){
   const sec=document.createElement('section');sec.className='world-result';sec.setAttribute('role','dialog');sec.setAttribute('aria-label','レース結果');const header=document.createElement('header'),h=document.createElement('h2'),time=document.createElement('strong'),note=document.createElement('p');header.append(h,time,note);
   const list=document.createElement('div');list.className='standings';list.tabIndex=0;list.setAttribute('aria-label','順位一覧');const actions=document.createElement('div');actions.className='actions';const back=document.createElement('button');back.textContent='HOME';back.onclick=exit;actions.append(back);sec.append(header,list,actions);result.replaceChildren(sec);
   worldResultUI={h,time,note,list,rows:new Map(),order:''};
  }
  const ui=worldResultUI;ui.h.textContent=error?'接続終了':self?.dnf?'DNF':s.mode==='world'?'PLACE '+(self?.place||'—'):'FINISH';ui.time.textContent=self?.ms?fmt(self.ms/1000):'—';ui.note.textContent=error||(!s.done&&s.mode==='world'?'暫定順位 · レースは継続中':'1 LAP · サーバー記録');
  const ordered=s.mode==='world'?s.players.slice().sort((a,b)=>(a.place||999)-(b.place||999)):[],order=ordered.map(q=>q.id).join('|');
  for(const q of ordered){let row=ui.rows.get(q.id);if(!row){const node=document.createElement('div');node.className='standing';const name=document.createElement('span'),value=document.createElement('span');node.append(name,value);row={node,name,value};ui.rows.set(q.id,row)}const name=(q.place||'—')+' '+q.name+(q.self?' · YOU':''),value=q.dnf?'DNF':q.ms?fmt(q.ms/1000):'走行中';if(row.name.textContent!==name)row.name.textContent=name;if(row.value.textContent!==value)row.value.textContent=value;}
  if(ui.order!==order){const scroll=ui.list.scrollTop;for(const q of ordered)ui.list.append(ui.rows.get(q.id).node);for(const [id,row] of ui.rows)if(!ordered.some(q=>q.id===id)){row.node.remove();ui.rows.delete(id)}ui.list.scrollTop=scroll;ui.order=order;}
  if(!error&&s.mode==='world'&&!s.done){net.input={gas:false,brake:false,steer:0,drift:false,nitro:nitroSeq};net.onupdate=ss=>onlineResult(ss,ss.players.find(q=>q.self),null)}else{net.onupdate=null;net.stop()}
 }

 function drawLabels(labels){const used=new Set();for(const l of labels||[]){used.add(l.id);let node=labelNodes.get(l.id);if(!node){node=document.createElement('span');labelNodes.set(l.id,node);el('cgLabels').append(node)}node.textContent=l.name;node.style.left=l.x+'px';node.style.top=l.y+'px'}for(const [id,node] of labelNodes)if(!used.has(id)){node.remove();labelNodes.delete(id)}}
 function onlineFrame(now,dt){const s=net.snapshot,self=s.players.find(q=>q.self);if(!self||netError){onlineResult(s,self,netError||'参加情報がありません');return}const clock=net.clock();const actualPhase=clock<s.startAt-5000&&s.mode==='world'?'intro':clock<s.startAt?'count':s.phase==='done'?'done':'race';const newSnapshot=seen!==s;const active=actualPhase==='race'&&!self.finished&&!self.dnf,pre=actualPhase==='count'&&!self.finished&&!self.dnf;
 readInputs(active,pre,clock,s.startAt);input.steer=Math.round(input.steer*1000)/1000;
 const changed=['gas','nitro','spin'].some(k=>net.input[k]!==input[k]);net.input={...input};if(changed)net.tick?.();
 if(pre)launchArmed=!!self.launchArmed;
 const step=C.step*1000;
 const interp=(a,b,k)=>({...b,spinAngle:a.spinAngle+angle(b.spinAngle-a.spinAngle)*k,rollAngle:a.rollAngle+angle(b.rollAngle-a.rollAngle)*k,rampPitch:mix(a.rampPitch,b.rampPitch,k),height:mix(a.height||0,b.height||0,k),x:mix(a.x,b.x,k),z:mix(a.z,b.z,k),s:mix(a.s,b.s,k),heading:angle(a.heading+angle(b.heading-a.heading)*k),v:mix(a.v,b.v,k)});
 const base=()=>previousPose?interp(previousPose,p,clamp(acc/C.step,0,1)):p;
 const contactStep=(q,controls,at)=>{physics(q,controls,C.step,car);if(q.finished)return;let sample=null;for(let i=snapshots.length-1;i>=0;i--)if(snapshots[i].at<=at+step){sample=snapshots[i];break}if(!sample)sample=snapshots[0];if(!sample||Math.abs(at-sample.at)>260)return;const age=clamp((at+step-sample.at)/1000,0,.26);for(const rival of sample.players){if(rival.self||rival.dnf||rival.finished)continue;const raw=rival.pose;if(Math.hypot(raw.x-q.x,raw.z-q.z)>24)continue;const other={...raw};other.x+=Math.sin(raw.heading+raw.slip)*raw.v*age;other.z+=Math.cos(raw.heading+raw.slip)*raw.v*age;other.s+=raw.v*age;collide(q,other,car,specs[rival.car]||specs[0]);}};
 // Never restart the local fixed-step accumulator when a network packet arrives.
 if(active&&!wasActive){p={...self.pose};if(s.phase!=='race'&&launchArmed&&input.gas)p.launch=1.8;previousPose={...p};simClock=s.phase==='race'?(s.simAt??s.now):s.startAt;acc=0;inputHistory.length=0;snapshots.length=0;remoteClock=0;visualError={x:0,z:0,s:0,h:0,v:0};}
 if(newSnapshot){seen=s;const at=s.simAt??s.now;
  if(s.phase==='race'||s.phase==='done'){const last=snapshots.at(-1);if(!last||at>last.at)snapshots.push({at,players:s.players});else if(at===last.at)snapshots[snapshots.length-1]={at,players:s.players};if(snapshots.length>60)snapshots.shift();}
  if(active&&wasActive&&s.phase==='race'){
   const old=base(),next={...self.pose};let before={...next},t=at,i=0;
   // Re-simulate only the unacknowledged local steps with their original input.
   while(i+1<inputHistory.length&&inputHistory[i+1].at<=at+step*.5)i++;
   const target=Math.max(at,simClock);
   if(target-at<=1100){for(;t+step<=target+.001&&!next.finished;t+=step){while(i+1<inputHistory.length&&inputHistory[i+1].at<=t+step*.5)i++;before={...next};contactStep(next,inputHistory[i]?.input||input,t)}}else t=at;
   p=next;previousPose=before;simClock=t;const fresh=base();
   visualError.x+=old.x-fresh.x;visualError.z+=old.z-fresh.z;visualError.s+=old.s-fresh.s;visualError.h=angle(visualError.h+angle(old.heading-fresh.heading));visualError.v+=old.v-fresh.v;
  }else if(!active){p={...self.pose};previousPose={...p};acc=0;simClock=at;visualError={x:0,z:0,s:0,h:0,v:0};}
 }
 if(active){const stale=clock-(s.simAt??s.now)>1100;acc+=dt;while(acc+1e-9>=C.step){if(!stale&&!p.finished){previousPose={...p};inputHistory.push({at:simClock,input:{...input}});contactStep(p,input,simClock);simClock+=step;}acc-=C.step}while(inputHistory.length>1&&inputHistory[1].at<simClock-1500)inputHistory.shift();}
 wasActive=active;
 const local=base(),decay=Math.exp(-dt*5.5),d=Math.hypot(visualError.x,visualError.z),factor=d>0?Math.max(decay,1-6*dt/d):decay;
 for(const k of ['x','z','s'])visualError[k]*=factor;visualError.h*=Math.exp(-dt*6);visualError.v*=Math.exp(-dt*6);
 displayOwn={...local,x:local.x+visualError.x,z:local.z+visualError.z,s:local.s+visualError.s,heading:angle(local.heading+visualError.h),v:local.v+visualError.v};
 // Buffered remote interpolation, with a slowly adjusted playback clock and short bounded extrapolation.
 const socket=net.ws?.readyState===1,delay=clamp((net.interval||200)*1.65+(net.jitter||0)*2+Math.min(80,(net.rtt||100)*.25),socket?110:210,socket?230:420);
 const wanted=clock-delay;if(!remoteClock)remoteClock=wanted;else remoteClock+=clamp((wanted-remoteClock-dt*1000)*.08,-dt*180,dt*180)+dt*1000;
 while(snapshots.length>2&&snapshots[1].at<=remoteClock)snapshots.shift();
 const remote=q=>{if(actualPhase!=='race'||!snapshots.length)return q.pose;let left=snapshots[0],right=null;for(const v of snapshots){if(v.at<=remoteClock)left=v;else{right=v;break}}const a=left.players.find(v=>v.id===q.id)?.pose||q.pose,b=right?.players.find(v=>v.id===q.id)?.pose;
 let target;if(b&&right.at>left.at)target=interp(a,b,clamp((remoteClock-left.at)/(right.at-left.at),0,1));else{const t=q.finished?0:clamp((remoteClock-left.at)/1000,0,.12);target={...a,x:a.x+Math.sin(a.heading+a.slip)*a.v*t,z:a.z+Math.cos(a.heading+a.slip)*a.v*t,s:a.s+a.v*t}}
 const old=remoteVisual.get(q.id);if(old){const max=Math.max(2,Math.abs(target.v),Math.abs(old.v))*dt+Math.max(.02,6*dt),dx=target.x-old.x,dz=target.z-old.z,d=Math.hypot(dx,dz),k=d>max?max/d:1;target={...target,x:old.x+dx*k,z:old.z+dz*k,s:mix(old.s,target.s,k),heading:angle(old.heading+angle(target.heading-old.heading)*Math.min(1,dt*18)),v:mix(old.v,target.v,Math.min(1,dt*16))}}remoteVisual.set(q.id,target);return target};
 const remotes=new Map();for(const q of s.players)if(!q.self&&!q.dnf)remotes.set(q.id,remote(q));
   const watching=self.finished&&s.mode==='world'&&!s.done&&!skipped;let focus=self,pose=displayOwn;if(watching){const remaining=s.players.filter(q=>!q.finished&&!q.dnf);if(remaining.length){focus=remaining[watchIndex%remaining.length];pose=remotes.get(focus.id)||focus.pose;el('cgWatchName').textContent='観戦 · '+focus.name;el('cgWatch').hidden=false;}}else el('cgWatch').hidden=true;
 el('cgControls').style.display=active||pre?'':'none';showGrid(actualPhase,s.startAt-clock,actualPhase==='race'&&clock-s.startAt<700&&!watching&&!s.done);el('cgPosition').hidden=s.mode!=='world';el('cgPosition').textContent=(self.place||'—')+' / '+s.players.length;wheel.querySelector('svg').style.transform='rotate('+input.steer*100+'deg)';el('cgKmh').textContent=Math.round(Math.abs(pose.v)*3.6);el('cgTime').textContent=fmt(self.ms?self.ms/1000:Math.max(0,(clock-s.startAt)/1000));updateEffects(pose,actualPhase,clock,s.startAt);
 const others=s.players.filter(q=>q.id!==focus.id&&!q.dnf).map(q=>({...q,pose:q.self?displayOwn:remotes.get(q.id)||q.pose}));const intro=actualPhase==='intro'?clamp((clock-(s.startAt-10000))/4770,0,1):null;drawLabels(render.render(pose,dt,s.mode==='world'?others:[],intro,focus.car,s.mode==='world'?{...focus,pose}:null,pre?input.gas:null));drawMap(displayOwn,s.players.map(q=>({...q,pose:q.self?displayOwn:remotes.get(q.id)||q.pose})));if(s.done||self.dnf||self.finished&&(s.mode==='solo'||skipped)){onlineResult(s,self,null);return}raf=requestAnimationFrame(frame)}
 function readInputs(active,pre,clock,start){const gas=held.gas!==null||keys.has('KeyW')||keys.has('ArrowUp');if(net)wasGas=gas;input.gas=(active||pre)&&gas;if(held.wheel===null)input.steer=(keys.has('KeyD')||keys.has('ArrowRight')?1:0)-(keys.has('KeyA')||keys.has('ArrowLeft')?1:0);if(!active)input.steer=0;input.drift=false;input.brake=false;input.nitro=nitroSeq}
 function trickText(q,ph){
  if(ph!=='race')return '';
  const recent=q.trickTimer>0||q.air,rolls=recent?q.rollCount:0;
  const spins=recent?q.airSpins:0,turning=q.spinAir&&q.spinTicks;
  if(q.rollGoal||rolls){
   const label=rolls>1?'ROLL ×'+rolls:spins||turning?'ROLL':'BARREL ROLL';
   return label+(spins||turning?' + 360°'+(spins>1?' ×'+spins:''):'')
  }
  if(q.spinTicks||spins)return spins>1?'AIR 360° ×'+spins:q.spinAir?'AIR 360°':'360° SPIN';
  if(q.air)return 'AIRBORNE';
  if(q.v>7)for(const [s,,,d,,side] of ramps){
   if(!side||q.s<s-110||q.s>=s+d)continue;
   const near=q.s>=s;
   if(near&&q.offset*side<twistEdge)break;
   const dist=near?'':('  '+Math.ceil((s-q.s)/5)*5+' m');
   return (side>0?'ROLL  ››':'‹‹  ROLL')+dist
  }
  return ''
 }
 function updateEffects(pose,ph,clock,start){const b=pose.boost||0,n=clamp(pose.nitro||0,0,1),meter=el('cgMeter');meter.dataset.mode=b;meter.dataset.full=String(n>=.999&&b===0);meter.setAttribute('aria-valuenow',String(Math.round(n*100)));el('cgMeterFill').style.width=(n*100)+'%';const blue=el('cgBlue');blue.style.display=b===1?'block':'none';if(b===1){const origin=n+(pose.nitroAge||0)*.13;blue.style.left=(Math.max(0,origin-.90*.13)*100)+'%';blue.style.width=(.55*.13*100)+'%'}nitroButton.dataset.mode=b;nitroButton.classList.toggle('active',b>0);root.classList.toggle('boost3',b===3);root.classList.toggle('spinning',!!pose.spinTicks);
 const status=el('cgDrift'),trick=trickText(pose,ph);
 status.classList.toggle('roll',trick.includes('ROLL'));
 status.textContent=trick?trick:pose.padTime>0?'BOOST PAD':b===3?'SHOCKWAVE':b===2?'PERFECT NITRO':b===1?'NITRO':pose.launch>0?'START BOOST':pose.drift?'DRIFT':'';status.hidden=!status.textContent;const l=el('cgLaunch'),left=start-clock,window=ph==='count'&&left<=3200&&left>=1700;l.hidden=ph!=='count';l.textContent=launchArmed?'READY · HOLD':window?'ACCEL NOW':' ';l.classList.toggle('ready',launchArmed);el('cgGas').classList.toggle('launch-window',window||ph==='count'&&launchArmed)}
 function frame(now){
 if(dead)return;
 const elapsedFrame=Math.max(0,(now-last)/1000),dt=Math.min(.25,elapsedFrame);last=now;
 if(net){onlineFrame(now,dt);return}
 if(phase==='intro'){
  if(arrival===null)arrival=now+flyInMs;
  const fly=clamp(1-(arrival-now)/flyInMs,0,1);
  if(fly<1){
   render.render(p,dt,[],fly);raf=requestAnimationFrame(frame);return
  }
  // This first stationary frame shows '5' without consuming a countdown tick.
  phase='count';startAt=now+5000;acc=0;
  showGrid(phase,5000);readInputs(false,true,now,startAt);updateEffects(p,phase,now,startAt);
  render.render(p,dt,[],null,car.id,null,input.gas);drawMap(p);
  raf=requestAnimationFrame(frame);return
 }
 // Solo uses only the local fixed-step simulation. Network acknowledgements never alter p.
 readInputs(phase==='race',phase==='count',now,startAt);
 input.steer=Math.round(input.steer*1000)/1000;
 // Recover countdown time on slow frames without simulating a long race while backgrounded.
 acc+=phase==='count'?Math.min(elapsedFrame,Math.max(0,(600-countSteps)*C.step-acc)+.25):dt;
 while(acc+1e-9>=C.step&&phase!=='done'){
   if(phase==='count'){
     const left=5000-countSteps*C.step*1000;
     if(input.gas&&!wasGas)launchArmed=left<=3200&&left>=1700;
     if(!input.gas)launchArmed=false;wasGas=input.gas;
     replay?.record(input);countSteps++;
     if(countSteps===600){phase='race';p.launch=launchArmed&&wasGas?1.8:0;previousPose={...p};startAt=now;count.textContent='GO'}
   }else{
     previousPose={...p};replay?.record(input);physics(p,input,C.step,car);localTicks++;
     if(p.finished){finishTime=now;outcome(false)}
     else if(localTicks>=57600){phase='done';release();replay?.leave();result.hidden=false;root.classList.add('result-open');result.innerHTML='<section><h2>TIME UP</h2><p>HOMEから再挑戦してください。</p><div class="actions"><button id="cgBack">HOME</button></div></section>';el('cgBack').onclick=exit}
   }
   acc-=C.step;
 }
 const left=Math.max(0,5000-countSteps*C.step*1000);
 showGrid(phase,left,phase==='race'&&localTicks<=84);
 const k=clamp(acc/C.step,0,1),pose=previousPose&&phase==='race'?{...p,rollAngle:previousPose.rollAngle+angle(p.rollAngle-previousPose.rollAngle)*k,rampPitch:mix(previousPose.rampPitch,p.rampPitch,k),spinAngle:previousPose.spinAngle+angle(p.spinAngle-previousPose.spinAngle)*k,height:mix(previousPose.height,p.height,k),x:mix(previousPose.x,p.x,k),z:mix(previousPose.z,p.z,k),s:mix(previousPose.s,p.s,k),heading:angle(previousPose.heading+angle(p.heading-previousPose.heading)*k),v:mix(previousPose.v,p.v,k)}:p;
 wheel.querySelector('svg').style.transform='rotate('+input.steer*100+'deg)';el('cgKmh').textContent=Math.round(Math.abs(pose.v)*3.6);el('cgTime').textContent=fmt(p.elapsed);updateEffects(pose,phase,phase==='count'?startAt-left:now,startAt);render.render(pose,dt,[],null,car.id,null,phase==='count'?input.gas:null);drawMap(pose);if(phase!=='done')raf=requestAnimationFrame(frame)
 }
 last=performance.now();raf=requestAnimationFrame(frame);
}
function inspectCar(first,onSelect){
 const overlay=document.getElementById('overlay');
 const d=document.createElement('dialog');
 d.id='cgStudio';
 d.innerHTML=`<style>
 #cgStudio{margin:auto;width:min(100vw,1460px);height:min(100dvh,920px);max-width:100%;max-height:100%;border:0;padding:0;background:#101c28;color:#fff;font-family:Arial,sans-serif;overflow:hidden;touch-action:none;user-select:none;-webkit-user-select:none}
 #cgStudio::backdrop{background:#040a12f7}
 #cgStudio canvas{display:block;width:100%;height:100%;touch-action:none;cursor:grab}
 #cgStudio canvas:active{cursor:grabbing}
 #cgStudio .trim{position:absolute;left:max(18px,env(safe-area-inset-left));right:max(18px,env(safe-area-inset-right));display:flex;align-items:center;gap:10px;justify-content:space-between}
 #cgStudio .cap{top:max(15px,env(safe-area-inset-top));pointer-events:none}
 #cgStudio .tools{bottom:max(14px,env(safe-area-inset-bottom))}
 #cgStudio small{display:block;font-size:10px;font-weight:700;letter-spacing:.18em;color:#f4b69f;margin:0 0 4px}
 #cgStudio h2{font-size:clamp(20px,4.8vmin,36px);font-weight:700;letter-spacing:-.033em;color:white;margin:0;text-shadow:0 2px 14px #0012237d}
 #cgStudio button{position:static;pointer-events:auto;color:white;border:1px solid #fff4;background:#0a1827af;border-radius:50%;font:400 22px Arial;min-width:42px;width:42px;height:42px;padding:0;display:grid;place-items:center;cursor:pointer;touch-action:manipulation}
 #cgStudio button:active{background:#415b73}
 #cgStudio .stepper{display:flex;gap:7px}
 #cgStudio .use{width:auto;padding:0 22px;background:#ff8c61;color:#111a27;font-size:13px;letter-spacing:.074em;font-weight:bold;border-radius:26px;border:0}
 #cgStudio .swipe{font-size:11px;color:#ecf6ffcc;font-weight:600;letter-spacing:.04em;text-shadow:0 1px 6px #041829}
 @media(max-width:600px){#cgStudio .swipe{display:none}#cgStudio .cap{top:max(26px,env(safe-area-inset-top))}#cgStudio .tools{bottom:max(26px,env(safe-area-inset-bottom))}}
 </style><canvas aria-label="ドラッグで車を回転"></canvas><div class="trim cap"><div><small></small><h2></h2></div><button data-act="back" aria-label="ガレージに戻る">×</button></div><div class="trim tools"><div class="stepper"><button data-act="prev" aria-label="前の車">‹</button><button data-act="next" aria-label="次の車">›</button></div><div class="swipe">ドラッグで回転</div><div class="stepper"><button data-act="zoom" aria-label="拡大と縮小">＋</button><button data-act="use" class="use">SELECT</button></div></div>`;
 const canvas=d.querySelector('canvas'),button=id=>d.querySelector('[data-act="'+id+'"]');
 document.body.appendChild(d);d.setAttribute('aria-label','360° VIEW');d.showModal();
 let sim,raf=0,index=first,az=.87,el=.197,zoom=1,hold=null,closed=false;
 function paint(){raf=0;if(!closed&&sim)sim.showModel(index,az,el,zoom)}
 function invalidate(){if(!raf)raf=requestAnimationFrame(paint)}
 function step(delta){
  index=(index+specs.length+delta)%specs.length;
  d.querySelector('h2').textContent=specs[index].name;
  d.querySelector('small').textContent='GARAGE   /   0'+(index+1)+'   —   05';
  invalidate()
 }
 function key(e){
  if(closed)return;
  if(e.key==='Escape'||e.key==='Tab')e.stopPropagation();
  if(e.key==='ArrowLeft'||e.key==='ArrowRight'){az+=(e.key==='ArrowLeft'?-1:1)*.145;invalidate()}
 }
 function close(pick=false){
  if(closed)return;
  closed=true;cancelAnimationFrame(raf);window.removeEventListener('resize',invalidate);
  window.removeEventListener('keydown',key,true);
  sim?.dispose();d.close();d.remove();
  if(pick&&!overlay.hidden)onSelect(index)
 }
 button('prev').onclick=()=>step(-1);button('next').onclick=()=>step(1);
 button('back').onclick=()=>close();button('use').onclick=()=>close(true);
 button('zoom').onclick=()=>{zoom=zoom>1?1:1.53;button('zoom').textContent=zoom>1?'−':'＋';invalidate()};
 d.oncancel=e=>{e.preventDefault();close()};
 canvas.onpointerdown=e=>{if(hold)return;hold={id:e.pointerId,x:e.clientX,y:e.clientY};canvas.setPointerCapture(e.pointerId)};
 canvas.onpointermove=e=>{
  if(!hold||hold.id!==e.pointerId)return;
  az+=(hold.x-e.clientX)*5.6/canvas.clientWidth;el=clamp(el+(e.clientY-hold.y)*2.64/canvas.clientHeight,.053,1.32);
  hold.x=e.clientX;hold.y=e.clientY;invalidate()
 };
 canvas.onlostpointercapture=canvas.onpointercancel=canvas.onpointerup=e=>{if(hold?.id===e.pointerId)hold=null};
 window.addEventListener('resize',invalidate);window.addEventListener('keydown',key,true);
 try{sim=renderer(canvas,specs[index],true);step(0)}catch(e){close();console.warn(e)}
}
window.CoastlineSolo={start,courseOverview,inspectCar};
})();