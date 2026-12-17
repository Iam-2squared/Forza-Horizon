(()=>{'use strict';
const C={segments:1792,halfWidth:10,laps:2,step:1/120};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),mix=(a,b,t)=>a+(b-a)*t;
const wrap=(x,m)=>((x%m)+m)%m;
const angle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const TAU=Math.PI*2;
const points=[];
// Cape Circuit. Resample a rounded polygon by arc length for stable signed progress.
const route=[[435,-300],[435,390],[270,495],[95,360],[-45,475],[-190,318],[-330,480],[-435,340],[-435,-390],[-235,-485],[-90,-315],[55,-465],[220,-320],[335,-470],[435,-410]];
const path=[];
function add(x,z){const p=path.at(-1);path.push({x,z,s:p?p.s+Math.hypot(x-p.x,z-p.z):0})}
add(...route[0]);
for(let i=1;i<route.length;i++){
 const a=route[i-1],b=route[i],c=route[(i+1)%route.length];
 const tangent=p=>{const k=Math.min(.46,100/Math.hypot(p[0]-b[0],p[1]-b[1]));return b.map((v,j)=>mix(v,p[j],k))};
 const u=tangent(a),v=tangent(c);
 for(let j=0;j<=64;j++){const f=j/64;add(...u.map((x,k)=>mix(mix(x,b[k],f),mix(b[k],v[k],f),f)))}
}
add(...route[0]);
const length=path.at(-1).s;
for(let i=0,j=1;i<=C.segments;i++){
 const s=length*(i/C.segments);while(j<path.length-1&&path[j].s<s)j++;
 const a=path[j-1],b=path[j],f=(s-a.s)/(b.s-a.s),t=TAU*i/C.segments;
 points.push({x:mix(a.x,b.x,f),z:mix(a.z,b.z,f),s,y:2+4*Math.sin(3*t)+2*Math.sin(5*t+.3)})
}
for(let i=0;i<=C.segments;i++){const p=points[i],a=points[wrap(i-1,C.segments)],b=points[(i+1)%C.segments];p.heading=Math.atan2(b.x-a.x,b.z-a.z)}
const west=path.find(p=>p.x===-435&&p.z>200).s;
// Median width is zero on the common road. Both branches retain 10 m of pavement.
const forks=[240,west+32],forkSpan=354;
function median(s){for(const start of forks){const u=(s-start)/forkSpan;if(u>0&&u<1)return 19*Math.sin(Math.PI*.5*Math.min(1,Math.min(u,1-u)*forkSpan/124))**2}return 0}
function track(s){
 s=wrap(s,length);const k=s*C.segments/length,i=Math.min(C.segments-1,Math.floor(k)),a=points[i],b=points[i+1],f=k-i;
 const heading=a.heading+angle(b.heading-a.heading)*f,tx=Math.sin(heading),tz=Math.cos(heading);
 return {x:mix(a.x,b.x,f),y:mix(a.y,b.y,f),z:mix(a.z,b.z,f),tx,tz,rx:-tz,rz:tx,heading,split:median(s)}
}
// Surface coordinates: start distance, offset relative to branch, half width, length, height.
const pads=[[62,0,9,16,0],[372,-5,4.55,16,0],[west+167,5,4.55,16,0],[west+415,0,9,16,0]];
const ramps=[[124,0,9.96,19,2.9],[369,5,4.98,18,2.4],[west+162,-5,4.98,18,2.5],[west+475,0,9.96,19,3]];
function surface(o,s,list){return list.find(([at,x,w,d])=>s>=at&&s<at+d&&Math.abs(o-x-Math.sign(x)*median(s))<=w)}
function roadBounds(k,p,r){
 const m=k.t.split,outer=10+m-r;
 if(!m)return [-outer,outer];
 const side=Math.sign(median(wrap(p.s,length))?p.offset:k.offset)||1;
 return side>0?[m+r,outer]:[-outer,-m-r]
}
function airStep(p,dt,delta){
 const s=wrap(p.s,length),pad=surface(p.offset,s,pads),ramp=surface(p.offset,s,ramps);
 p.padTime=Math.max(0,p.padTime-dt);
 if(pad&&!p.onPad&&!p.air&&delta>0){p.padTime=1.55;p.v=Math.min(79,p.v+9)}
 p.onPad=!!pad;
 const floor=ramp?(s-ramp[0])/ramp[3]*ramp[4]:0;
 if(!p.air&&p.onRamp&&!ramp&&p.height>.05){p.air=true;p.vy=delta>0&&p.height>2?p.v*.153:0}
 if(p.air){p.vy-=17*dt;p.height+=p.vy*dt;if(p.height<=floor){p.height=floor;p.vy=0;p.air=false}}
 else{p.height=floor;p.vy=0}
 p.onRamp=!!ramp;
}
const specs=[{"name":"LaFerrari","color":[0.92,0.039,0.021],"top":59,"acc":10.7,"grip":1.05,"mass":1370,"id":0},{"name":"BMW M4","color":[0.065,0.076,0.094],"top":54,"acc":10.1,"grip":1.15,"mass":1680,"id":1},{"name":"Aston Martin Vanquish","color":[0.035,0.29,0.225],"top":58,"acc":9.9,"grip":1.07,"mass":1770,"id":2},{"name":"McLaren Speedtail","color":[0.26,0.54,0.76],"top":63,"acc":9.65,"grip":0.99,"mass":1430,"id":3},{"name":"Porsche Carrera GT","color":[0.71,0.74,0.78],"top":56,"acc":10.35,"grip":1.13,"mass":1380,"id":4}];
// Independent world-space pose. Track used only for boundary collisions and signed progress.
function initial(){const t=track(0);return {spinSeq:0,spinTicks:0,spinAngle:0,spinCool:0,spinDir:1,spinAir:false,padTime:0,onPad:false,height:0,vy:0,air:false,onRamp:false,x:t.x,z:t.z,s:0,offset:0,index:0,v:0,heading:t.heading,slip:0,elapsed:0,drift:false,wall:false,finished:false,reverseHold:0,impact:0,contactAge:0,nitro:0,boost:0,nitroSeq:0,nitroAge:0,launch:0,steerMemory:0,driftHold:0,driftIntent:0,yawRate:0,impactYaw:0,impactSeq:0,impactSide:0,impactX:0,impactZ:0,tireSlip:0}}
function nearest(x,z,idx){let best=null;for(let d=-18;d<=18;d++){const i=wrap(idx+d,C.segments),a=points[i],b=points[i+1],dx=b.x-a.x,dz=b.z-a.z,k=clamp(((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz),0,1),px=a.x+dx*k,pz=a.z+dz*k,dist=(x-px)**2+(z-pz)**2;if(!best||dist<best.dist)best={dist,index:i,s:a.s+k*(b.s-a.s)}}const t=track(best.s);return {...best,t,offset:(x-t.x)*t.rx+(z-t.z)*t.rz}}
function physics(p,input,dt,car){if(p.finished)return;
 const steer=clamp(input.steer,-1,1),gas=!!input.gas;
 // Spins rotate the chassis around the travel heading. One request per gesture.
 if(p.spinCool>0)p.spinCool--;
 if(Number.isInteger(input.spin)&&input.spin>p.spinSeq){
  p.spinSeq=input.spin;
  if(!p.spinTicks&&!p.spinCool&&(p.air||p.v>5)&&!p.wall){
   p.spinAir=p.air;p.spinTicks=p.air?82:105;p.spinDir=steer<0?-1:1;
   p.spinCool=p.air?123:188;p.boost=0;p.driftHold=0;
  }
 }
 if(p.spinTicks){
  const duration=p.spinAir?82:105,u=1-(--p.spinTicks)/duration;
  p.spinAngle=p.spinTicks?p.spinDir*TAU*u*u*(3-2*u):0;
  if(!p.air)p.v*=Math.exp(-.12*dt);
  if(!p.wall)p.nitro=clamp(p.nitro+(p.spinAir?.40:.25)/duration,0,1);
 }
 const seq=Math.max(p.nitroSeq,Math.min(p.nitroSeq+2,Number.isInteger(input.nitro)?input.nitro:p.nitroSeq));
 for(let k=p.nitroSeq;k<seq;k++){if(p.boost===0&&p.nitro>=.05){p.boost=1;p.nitroAge=0;p.driftIntent=0}else if(p.boost===1){if(p.nitro>=.90&&p.nitroAge<=.40)p.boost=3;else if(p.nitroAge>=.35&&p.nitroAge<=.90)p.boost=2;else p.boost=1}}
 p.nitroSeq=seq;
 // Intentional drift: high boost requires a much larger, sustained steering flick.
 const memory=p.steerMemory||0,turn=Math.abs(steer-memory),boosted=p.boost>0;
 p.steerMemory=mix(memory,steer,1-Math.exp(-dt*(boosted?5:8)));
 const request=p.v>11&&Math.abs(steer)>(boosted?.86:.48)&&turn>(boosted?.46:.34)&&(!boosted||p.nitroAge>.20);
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
 else{const accel=(gas||p.boost?car.acc*Math.max(.15,1-.65*p.v/top):0)+extra,drag=.24+.0011*p.v*p.v+(!gas&&!p.boost?2.2:0),overspeed=Math.max(0,p.v-top)*1.6;p.v=clamp(p.v+(accel-drag-overspeed-(p.drift?1.0+Math.abs(p.slip)*2.2:0))*dt,0,Math.max(top,p.v));}
 const v=Math.abs(p.v),rate=Math.min(p.drift?2.15:1.75,v*.28,(p.drift?48:34)*car.grip/Math.max(5,v));
 const desiredYaw=-(p.air?.12:1)*steer*rate*Math.sign(p.v);
 p.yawRate=mix(p.yawRate||0,desiredYaw,1-Math.exp(-dt*(p.drift?9:14)));
 p.impactYaw=(p.impactYaw||0)*Math.exp(-dt*(p.drift?2.8:5.5));
 p.heading=angle(p.heading+(p.yawRate+p.impactYaw)*dt);
 const load=clamp(v*Math.abs(p.yawRate)/Math.max(1,car.grip*29),0,1.8);
 const driftTarget=clamp(steer*Math.min(.74,v*.024)*(.55+.45*Math.min(1,load))+p.slip*.17,-.82,.82);
 const slipTarget=p.drift?driftTarget:clamp(steer*load*.035,-.065,.065);
 const recovery=(p.wall||p.contactAge>0?2.1:p.drift?3.6:7.5)*car.grip*(gas?1:1.30);
 p.slip=mix(p.slip,slipTarget,1-Math.exp(-dt*recovery));p.tireSlip=Math.abs(p.slip)*v;
 const move=p.heading+p.slip,nx=p.x+Math.sin(move)*p.v*dt,nz=p.z+Math.cos(move)*p.v*dt;
 const n=nearest(nx,nz,p.index),bounds=roadBounds(n,p,0),side=n.offset<(bounds[0]+bounds[1])/2?-1:1,ox=n.t.rx*side,oz=n.t.rz*side;
 const facing=p.heading+p.spinAngle,forwardX=Math.sin(facing),forwardZ=Math.cos(facing),rightX=forwardZ,rightZ=-forwardX;
 const frontDot=forwardX*ox+forwardZ*oz,rightDot=rightX*ox+rightZ*oz;
 const support=2.10*Math.abs(frontDot)+1.05*Math.abs(rightDot),limit=(side>0?bounds[1]:-bounds[0])-support;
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
const css='#cgRace.spinning #cgMeter{box-shadow:0 0 14px #39e5ffbb}#cgRace.spinning #cgDrift{background:#082737e6;color:#80f5ff;border:1px solid #69e5ff}#cgRace{position:fixed;inset:0;z-index:20;overflow:hidden;touch-action:none;overscroll-behavior:none;background:radial-gradient(ellipse 22% 4% at 17% 16%,#ffffffe0,transparent 95%),radial-gradient(ellipse 32% 5% at 32% 18%,#ffffffb0,transparent 94%),radial-gradient(ellipse 27% 4% at 80% 24%,#fff9ecaa,transparent 95%),radial-gradient(ellipse at 78% 3%,#fff5d8 0%,#fff2c966 7%,transparent 27%),linear-gradient(#3481b8 0%,#92c9e5 42%,#d8e7e6 67%,#76b6c9 100%);font-family:Arial,Meiryo,sans-serif;color:white;user-select:none;-webkit-user-select:none}#cgRace *{box-sizing:border-box;touch-action:none;-webkit-touch-callout:none}#cgRace.result-open,#cgRace.result-open #cgResult,#cgRace.result-open #cgResult *{touch-action:pan-y}#cgRace.result-open #cgResult button{touch-action:manipulation}#cgCanvas{position:absolute;inset:0;width:100%;height:100%;display:block}#cgHud{position:absolute;inset:0;pointer-events:none;padding:max(12px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(12px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left))}#cgTop{display:flex;justify-content:space-between;align-items:flex-start;gap:8px}#cgTop button,#cgControls button,#cgResult button{pointer-events:auto;touch-action:none;cursor:pointer;color:#fff;border:1px solid #ffffff66;background:#081522b8;border-radius:12px;font:700 15px Arial,sans-serif}#cgExit{width:40px;height:40px;font-size:22px!important}#cgStats{display:flex;gap:14px;align-items:center;background:#081522b8;padding:8px 14px;border-radius:12px;box-shadow:0 4px 16px #0003}#cgStats small,#cgSpeed small{display:block;font:700 10px Arial,sans-serif;letter-spacing:.12em;color:#c7d6e1}#cgStats b{font-size:21px;font-variant-numeric:tabular-nums;white-space:nowrap}#cgMap{width:82px;height:66px;background:#081522a6;border-radius:12px}#cgSpeed{position:absolute;left:max(12px,env(safe-area-inset-left));top:62px;bottom:auto;transform:none;text-align:center;text-shadow:0 2px 10px #000;background:#081522a6;border:1px solid #ffffff33;border-radius:14px;padding:7px 18px;min-width:95px}#cgSpeed b{font-size:clamp(27px,5vw,46px);font-style:italic;font-variant-numeric:tabular-nums}#cgDrift{position:absolute;left:50%;top:24%;transform:translateX(-50%);color:#ffc56b;font-weight:900;font-style:italic;font-size:23px;text-shadow:0 2px 8px #000}#cgCount{position:absolute;left:50%;top:39%;transform:translate(-50%,-50%);font-size:clamp(78px,20vmin,160px);font-weight:900;font-style:italic;text-shadow:0 6px 32px #0009;color:#fff}#cgControls{position:absolute;inset:0;pointer-events:none}#cgPedals{position:absolute;left:max(14px,env(safe-area-inset-left));bottom:max(15px,env(safe-area-inset-bottom));display:flex;gap:9px;align-items:flex-end}#cgControls button{display:grid;place-content:center;justify-items:center;gap:3px;width:clamp(72px,13vmin,105px);height:clamp(91px,22vmin,138px);font-size:11px;letter-spacing:.04em;border-radius:14px;box-shadow:0 4px 15px #0004}#cgControls button svg{width:42px;height:42px;fill:none;stroke:currentColor;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}#cgGas{background:#145b3bc7!important;border-color:#9aecc3!important}#cgControls button.active{filter:brightness(1.55)}#cgWheel{position:absolute;right:max(14px,env(safe-area-inset-right));bottom:max(15px,env(safe-area-inset-bottom));width:clamp(110px,32vmin,177px);aspect-ratio:1;border-radius:50%;border:2px solid #ffffff90;background:#07142185;pointer-events:auto;touch-action:none;display:grid;place-items:center;box-shadow:0 4px 20px #0004}#cgWheel svg{width:84%;height:84%;transition:transform .04s linear;stroke:#e8f0f3;fill:none;stroke-width:2.1}#cgResult{position:absolute;inset:0;background:#07121cd9;display:grid;grid-template-rows:minmax(0,1fr);grid-template-columns:minmax(0,1fr);place-items:center;padding:max(8px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(8px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left));pointer-events:auto;overflow:hidden}#cgResult[hidden]{display:none}#cgResult section{width:min(100%,370px);min-height:0;max-height:100%;overflow:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;background:#122431;border:1px solid #ffffff38;border-radius:18px;padding:20px;text-align:center}#cgResult h2{font-size:26px;margin:0 0 8px}#cgResult strong{display:block;font-size:44px;font-style:italic;color:#ff925c}#cgResult p{margin:8px 0;font-size:13px;color:#d4dfe5}#cgResult .actions{display:flex;justify-content:center;gap:8px;margin-top:15px}#cgResult button{padding:10px 18px}#cgResult .world-result{display:flex;flex-direction:column;overflow:hidden;max-height:100%;padding:clamp(8px,3vh,18px)}#cgResult .world-result header,#cgResult .world-result .actions{flex:none}#cgResult .world-result .standings{min-height:0;overflow-y:auto;overscroll-behavior:contain;-webkit-overflow-scrolling:touch;scrollbar-width:thin;text-align:left}#cgResult .world-result .actions{margin-top:8px}#cgResult .world-result .standing span:last-child{white-space:nowrap;flex-shrink:0}#cgResult .world-result .standing span:first-child{min-width:0}#cgResult .world-result .standings:focus-visible{outline:1px solid #a8d6ff}@media(max-height:450px){#cgResult .world-result h2{font-size:18px;margin:0}#cgResult .world-result strong{font-size:clamp(24px,9vh,36px)}#cgResult .world-result p{margin:3px 0 6px;font-size:11px}#cgResult .world-result .standing{padding:5px 4px;font-size:12px}#cgResult .world-result .actions button{padding:7px 18px}}#cgResult #cgAgain{background:#ff8058;color:#101820}#cgTip{display:none}@media(orientation:portrait){#cgPedals{flex-direction:row;align-items:flex-end;gap:clamp(6px,2vw,9px)}#cgControls button{width:clamp(52px,17vw,92px);height:clamp(78px,13vh,115px)}#cgWheel{width:clamp(94px,30vw,150px)}#cgSpeed{top:62px;bottom:auto}#cgTip{bottom:90px}#cgMap{width:67px;height:58px}#cgStats{gap:9px;padding:7px 9px}#cgStats b{font-size:17px}}@media(max-height:310px) and (orientation:landscape){#cgStats{padding:4px 8px}#cgStats b{font-size:17px}#cgMap{height:48px;width:60px}#cgControls button{height:76px;width:66px}#cgWheel{width:104px}#cgSpeed{padding:4px 12px}#cgTip{display:none}}';
function renderer(canvas,car){
 let qualityCap=1.65;try{qualityCap=({Low:1,Medium:1.5,High:2})[JSON.parse(localStorage.getItem('coastline-home-settings')||'{}').quality]||1.65}catch{}
 const gl=canvas.getContext('webgl',{alpha:true,antialias:true,powerPreference:'high-performance'});if(!gl)throw Error('WebGL unavailable');
 function shader(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
 const derivatives=!!gl.getExtension('OES_standard_derivatives'); const highp=gl.getShaderPrecisionFormat(gl.FRAGMENT_SHADER,gl.HIGH_FLOAT)?.precision>0;
 const program=gl.createProgram();gl.attachShader(program,shader(gl.VERTEX_SHADER,"attribute vec3 aPos;attribute vec3 aCol;attribute vec3 aNormal;uniform mat4 uVP;uniform mat4 uModel;uniform mediump float uKind;varying vec3 vCol;varying vec3 vWorld;varying vec3 vNormal;varying vec3 vLocal;void main(){vec4 w=uModel*vec4(aPos,1.);gl_Position=uVP*w;if(uKind>3.5)gl_Position.z=gl_Position.w*.99999;vCol=aCol;vLocal=aPos;vWorld=w.xyz;vNormal=mat3(uModel)*aNormal;}"));gl.attachShader(program,shader(gl.FRAGMENT_SHADER,(highp?'precision highp float;':'precision mediump float;')+"varying vec3 vCol;varying vec3 vWorld;varying vec3 vNormal;varying vec3 vLocal;uniform vec3 uEye;uniform float uTime;uniform mediump float uKind;uniform sampler2D uNoise;\nfloat noise(vec2 p){return texture2D(uNoise,(p+.5)/128.).r;}\nvec3 sky(vec3 r){float h=clamp(r.y,0.,1.);return mix(vec3(.99,.91,.79),vec3(.115,.39,.69),pow(h,.48));}\nvoid main(){vec3 c=vCol;vec2 p=vWorld.xz;float d=length(vWorld-uEye);float detail=1.-smoothstep(55.,190.,d);vec3 N=normalize(vNormal+vec3(0.,.00001,0.));vec3 V=normalize(uEye-vWorld);if(dot(N,V)<0.)N=-N;vec3 L=vec3(-.521,.791,.320);float sun=max(0.,dot(N,L));vec3 R=reflect(-V,N);\nif(uKind>3.5){vec3 D=normalize(vWorld-uEye);float h=max(0.,D.y);vec3 sk=sky(D);vec2 uv=D.xz/max(.14,D.y+.13)*1.8;float cloud=noise(uv)*.54+noise(uv*2.13)*.27+noise(uv*4.39)*.13+noise(uv*8.7)*.06;float mask=smoothstep(.51,.72,cloud)*smoothstep(.025,.16,h);sk=mix(sk,mix(vec3(.75,.81,.86),vec3(1.,.985,.95),smoothstep(.48,.74,cloud)),mask*.89);float sd=max(0.,dot(D,L));sk+=vec3(1.,.83,.51)*pow(sd,190.)*.52+vec3(.9,.7,.44)*pow(sd,16.)*.14;gl_FragColor=vec4(clamp(sk,0.,1.),1.);return;}if(uKind>1.5){float r=length(vLocal.xz);if(uKind>2.5){float n=noise(vLocal.xz*4.+vec2(uTime*.35,0.));float a=(1.-smoothstep(.12,1.0,r))*(.34+.36*n);gl_FragColor=vec4(mix(vec3(.62,.66,.69),vec3(.88,.90,.91),n),a*.42);}else{float e=length(vLocal.xz/vec2(1.53,2.8));gl_FragColor=vec4(vec3(.035,.043,.05),.87*(1.-smoothstep(.59,1.,e)));}return;}\nif(uKind>.5){float sat=max(c.r,max(c.g,c.b))-min(c.r,min(c.g,c.b));float paint=max(smoothstep(.11,.22,sat)*smoothstep(.16,.31,max(c.r,max(c.g,c.b))),float((c.r>.54&&c.b>.61)||(c.r>.049&&c.r<.068&&c.b>.074&&c.b<.10)));float glass=(1.-paint)*smoothstep(.12,.18,c.b)*(1.-smoothstep(.12,.24,c.r));float metal=(1.-paint)*(1.-glass)*smoothstep(.25,.60,c.r);float fres=.035+.72*pow(1.-max(0.,dot(N,V)),5.);vec3 H=normalize(L+V);float spec=pow(max(0.,dot(N,H)),72.);vec3 env=R.y>0.?sky(R):vec3(.12,.15,.18);float line=.055+.105*noise(R.xz*8.+p*.024)+.055*noise(R.xz*33.+p*.07);float band=R.y-line;float horizon=exp(-abs(band)*19.);env=mix(vec3(.165,.216,.27),sky(R),smoothstep(-.035,.035,band));env+=vec3(.44,.39,.31)*horizon+vec3(.28)*smoothstep(.54,.78,noise(R.xz*6.+p*.009))*smoothstep(.12,.52,R.y);vec3 body=c*(.72+.31*sun+.08*max(0.,N.y));body=mix(body,env,paint*(.11+fres*.83));body+=paint*(vec3(.18,.22,.25)*horizon*.73+vec3(1.,.92,.76)*spec*1.15);body=mix(body,env,glass*(.51+.42*fres));body=mix(body,env,metal*(.18+.45*fres));body+=metal*spec*.38+glass*spec*.22;body+=vec3(.23,.27,.30)*paint*pow(1.-clamp(dot(N,V),0.,1.),3.)+paint*vec3(.95,.84,.71)*pow(max(0.,dot(N,H)),250.)*.58;float strip=exp(-abs(R.y+.18+.092*sin(R.x*5.))*12.);body+=vec3(.21,.245,.28)*(strip+.36*smoothstep(.05,.4,N.y))*(paint+.7*glass+.6*metal);c=body*(.83+.17*smoothstep(.02,.48,vLocal.y));if(vCol.r>.98&&vCol.g<.11)c=vec3(1.,.075,.022);else if(vCol.r>.88&&vCol.g<.18&&vCol.b<.15)c=max(c,vCol*.9);\n}else if(vCol.b>.5&&vCol.g>.32&&vCol.r<.13){\nfloat r0=noise(p*.075),r1=noise(p*.21+vec2(uTime*.045,0.));float w1=sin(p.x*.37+p.y*.23+uTime*.75+r0*6.),w2=sin(p.y*.75-p.x*.29-uTime*.9+r1*5.),w3=sin(p.x*1.31+p.y*1.77+uTime*1.3+r0*8.);float fade=1.-smoothstep(45.,220.,d);vec3 W=normalize(vec3((.035*w1+.018*w3)*fade,1.,(.045*w2+.013*w3)*fade));float fr=.025+.49*pow(1.-max(0.,dot(W,V)),4.);vec3 refl=sky(reflect(-V,W));vec3 base=mix(vec3(.025,.24,.34),vCol,.65);c=mix(base,refl,fr);c+=vec3(.48,.40,.26)*pow(max(0.,dot(reflect(-L,W),V)),90.)*fade;c+=vec3(.008,.021,.025)*(w1+w2)*fade+vec3(.012,.024,.029)*(r0-.5);c=mix(c,vec3(.49,.66,.74),smoothstep(100.,900.,d)*.42);\n}else{c*=.68+.32*sun+.08*max(0.,N.y);c+=vec3(.018,.014,.008)*sun;\nif(vCol.r>.38&&vCol.r<.57&&vCol.g<vCol.r&&vCol.b<vCol.g&&abs(N.y)<.96){vec2 rock=vec2(p.x+p.y*.71,vWorld.y*3.1+p.x*.22);float strata=noise(rock*.65)+.45*noise(rock*2.8);c*=.62+.48*strata+.18*noise(rock*13.); }else if(vCol.r<.26&&vCol.g<.28&&vCol.b<.30&&abs(vCol.r-vCol.g)<.06){if(detail>.01)c+=(noise(p*29.)-.5)*.088*(1.-smoothstep(6.,24.,d))+(noise(p*6.)-.5)*.043*detail+(noise(p*.43)-.5)*.033*detail+vec3(.055,.057,.06)*pow(1.-abs(V.y),4.);}\nelse if(vCol.g>vCol.r*1.25&&vCol.g>vCol.b*1.22){c*=.66+.32*noise(p*.24)+.15*noise(p*2.1)*detail;if(detail>.01)c+=vec3(.023,.032,.008)*(noise(p*6.)-.5)*detail;}\nelse if(vCol.r>.55&&vCol.g>.45&&vCol.b<.62&&vCol.r>vCol.g){if(detail>.01)c+=(noise(p*3.2)-.5)*.035*detail+(noise(p*.22)-.5)*.024*detail;}\nelse if(vCol.b>vCol.r*1.25&&vCol.g>vCol.r*1.15){c=mix(c,sky(R),.18+.15*pow(1.-max(0.,dot(N,V)),3.));}\n}\nfloat fog=1.-exp(-d*.0012);gl_FragColor=vec4(mix(clamp(c,0.,1.),vec3(.69,.81,.86),fog*fog*.85),1.);}"));gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));gl.useProgram(program);const noiseTex=gl.createTexture();gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,noiseTex);const noiseData=new Uint8Array(128*128);let noiseSeed=123456789;for(let i=0;i<noiseData.length;i++){noiseSeed=(Math.imul(noiseSeed,1664525)+1013904223)>>>0;noiseData[i]=noiseSeed>>>24}gl.texImage2D(gl.TEXTURE_2D,0,gl.LUMINANCE,128,128,0,gl.LUMINANCE,gl.UNSIGNED_BYTE,noiseData);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.REPEAT);gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.REPEAT);gl.uniform1i(gl.getUniformLocation(program,'uNoise'),0);
 const pos=gl.getAttribLocation(program,'aPos'),col=gl.getAttribLocation(program,'aCol'),normalAttr=gl.getAttribLocation(program,'aNormal'),vp=gl.getUniformLocation(program,'uVP'),model=gl.getUniformLocation(program,'uModel'),eye=gl.getUniformLocation(program,'uEye'),timeUniform=gl.getUniformLocation(program,'uTime'),kindUniform=gl.getUniformLocation(program,'uKind');
 const I=new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
 function mesh(){const a=[];return {a,tri(p,q,r,c){for(const v of [p,q,r])a.push(...v,...c)},quad(p,q,r,s,c){this.tri(p,q,r,c);this.tri(p,r,s,c)},box(x,y,z,w,h,d,c){const x1=x+w,y1=y+h,z1=z+d;this.quad([x,y,z],[x1,y,z],[x1,y1,z],[x,y1,z],c.map(v=>v*.73));this.quad([x,y,z1],[x1,y,z1],[x1,y1,z1],[x,y1,z1],c.map(v=>v*.91));this.quad([x,y,z],[x,y,z1],[x,y1,z1],[x,y1,z],c.map(v=>v*.82));this.quad([x1,y,z],[x1,y,z1],[x1,y1,z1],[x1,y1,z],c.map(v=>v*.9));this.quad([x,y1,z],[x1,y1,z],[x1,y1,z1],[x,y1,z1],c)}}}
 function buffer(m,smooth=false){
 const a=m.a, count=a.length/6,out=new Float32Array(count*9),faces=[],groups=new Map();
 const unit=v=>{const l=Math.hypot(...v)||1;return v.map(x=>x/l)};
 const key=i=>[a[i*6],a[i*6+1],a[i*6+2]].map(x=>Math.round(x*10000)).join(',');
 for(let i=0;i<count;i+=3){const j=i*6,u=[a[j+6]-a[j],a[j+7]-a[j+1],a[j+8]-a[j+2]],v=[a[j+12]-a[j],a[j+13]-a[j+1],a[j+14]-a[j+2]],n=unit([u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]]);faces.push(n);
 if(smooth)for(let k=i;k<i+3;k++){const id=key(k);if(!groups.has(id))groups.set(id,[]);groups.get(id).push(n)}}
 for(let i=0;i<count;i++){let n=faces[Math.floor(i/3)];if(smooth){const sum=[0,0,0];for(const q of groups.get(key(i))||[]){const d=n[0]*q[0]+n[1]*q[1]+n[2]*q[2];if(d>.50)for(let k=0;k<3;k++)sum[k]+=q[k]}n=unit(sum)}out.set(a.slice(i*6,i*6+6),i*9);out.set(n,i*9+6)}
 const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,out,gl.STATIC_DRAW);return {b,n:count}
 }
 const world=mesh(),smokeM=mesh(),shadowM=mesh(),skyM=mesh();for(let j=0;j<16;j++)for(let k=0;k<32;k++){const pt=(a,b)=>{const p=a*Math.PI/16,q=b*TAU/32;return [Math.sin(p)*Math.cos(q)*500,Math.cos(p)*500,Math.sin(p)*Math.sin(q)*500]};skyM.quad(pt(j,k),pt(j,k+1),pt(j+1,k+1),pt(j+1,k),[.5,.7,.9])}
 function P(t,o,h=0){return [t.x+t.rx*o,t.y+h,t.z+t.rz*o]}
 function strip(a,b,l,r,h,c){world.quad(P(a,l,h),P(a,r,h),P(b,r,h),P(b,l,h),c)}
 // Coast: shallow turquoise water, sand, a resort promenade, rocky headlands and a mountain interior.
 const rand=i=>{const x=Math.sin(i*127.1+74.7)*43758.5453;return x-Math.floor(x)};
 const beachWidth=s=>27+10*Math.sin(s*.009+1)+6*Math.sin(s*.021);
 const waterY=-7.7;
 world.quad([-2100,waterY,-2100],[2100,waterY,-2100],[2100,waterY,2100],[-2100,waterY,2100],[.065,.42,.60]);
 const shoulder=o=>o+Math.sign(o)*3.3;function Q(t,o,h=0){return P(t,shoulder(o)+Math.sign(o)*t.split,h)}
 function at(t,o,h,along=0){o=shoulder(o)+Math.sign(o)*t.split;return [t.x+t.rx*o+t.tx*along,t.y+h,t.z+t.rz*o+t.tz*along]}
 function sideStrip(a,b,l,r,h,c){world.quad(Q(a,l,h),Q(a,r,h),Q(b,r,h),Q(b,l,h),c)}
 function beach(t,offset,y){const p=Q(t,offset);p[1]=y;return p}
 function localBox(t,o,h,along,w,height,d,c){const v=(x,y,z)=>at(t,o+x,h+y,along+z);world.quad(v(-w/2,0,-d/2),v(w/2,0,-d/2),v(w/2,height,-d/2),v(-w/2,height,-d/2),c.map(x=>x*.76));world.quad(v(-w/2,0,d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c.map(x=>x*.91));world.quad(v(-w/2,0,-d/2),v(-w/2,0,d/2),v(-w/2,height,d/2),v(-w/2,height,-d/2),c.map(x=>x*.83));world.quad(v(w/2,0,-d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(w/2,height,-d/2),c.map(x=>x*.94));world.quad(v(-w/2,height,-d/2),v(w/2,height,-d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c)}
 function palm(t,o,h,i){
 const p=at(t,o,h),height=5.8+rand(i)*2.8,lean=(rand(i+8)-.5)*2.0;
 const trunk=(f,k)=>{const th=k*TAU/10,r=.23*(1-.55*f)+.08*Math.pow(1-f,8);return [p[0]+lean*f*f+Math.cos(th)*r,p[1]+height*f,p[2]+Math.sin(th)*r]};
 for(let l=0;l<12;l++)for(let k=0;k<10;k++){const c=.76+rand(i+l*3+k)*.26;world.quad(trunk(l/12,k),trunk(l/12,k+1),trunk((l+1)/12,k+1),trunk((l+1)/12,k),[.49*c,.36*c,.24*c])}
 const base=[p[0]+lean,p[1]+height,p[2]];
 for(let j=0;j<11;j++){const a=j*TAU/11+i*.43,dx=Math.cos(a),dz=Math.sin(a),len=3.0+rand(j+i)*1.4,lift=j%3===0?1.3:.65;
 const rib=f=>[base[0]+dx*len*f,base[1]+Math.sin(f*Math.PI)*lift-f*f*(.65+rand(i+j)*.9),base[2]+dz*len*f];
 for(let n=0;n<12;n++){const f=n/12,g=(n+1)/12,A=rib(f),B=rib(g),w=.045*(1-f);world.quad([A[0]+dz*w,A[1],A[2]-dx*w],[A[0]-dz*w,A[1],A[2]+dx*w],[B[0]-dz*w,B[1],B[2]+dx*w],[B[0]+dz*w,B[1],B[2]-dx*w],[.28,.43,.14]);
 if(n>0)for(const side of [-1,1]){const width=(.22+.83*Math.sin(f*Math.PI))*side;const tip=[A[0]+dz*width+dx*.35,A[1]-.24-.22*f,A[2]-dx*width+dz*.35];world.tri(A,B,tip,[.11+rand(i+n)*.05,.33+rand(j+n)*.13,.12]);}}
 }
 }
 function villa(t,o,i,hotel){const w=hotel?14:9+rand(i)*3,d=hotel?25:10+rand(i+1)*5,floors=hotel?4:1+(i%2),height=floors*3.1,base=-.35,wall=[.87,.83,.72];localBox(t,o,base,0,w,height,d,wall);localBox(t,o,base+height,0,w+1.0,.35,d+1.0,hotel?[.78,.81,.79]:[.58,.23,.12]);for(let fl=0;fl<floors;fl++){const y=base+fl*3.1+.7;for(let j=0;j<Math.floor(d/3);j++){const along=-d/2+1.6+j*3;localBox(t,o-w/2-.035,y,along,.12,1.55,1.65,[.13,.29,.37]);localBox(t,o-w/2-.105,y,along,.045,1.55,.045,[.83,.84,.79]);localBox(t,o-w/2-.105,y+.76,along,.045,.045,1.65,[.83,.84,.79]);localBox(t,o+w/2+.035,y,along,.12,1.55,1.65,[.16,.31,.38]);if(hotel){localBox(t,o-w/2-.65,y-.25,along,.95,.18,2.4,[.75,.77,.72]);localBox(t,o-w/2-1.07,y-.05,along,.08,.70,2.4,[.32,.41,.43]);localBox(t,o-w/2-1.08,y+.65,along,.10,.07,2.4,[.80,.81,.77])}else{localBox(t,o-w/2-.10,y-.08,along,.30,.12,1.95,[.92,.88,.77])}}for(let j=0;j<Math.floor(w/3);j++){const x=o-w/2+1.6+j*3;for(const side of [-1,1])localBox(t,x,y,side*(d/2+.035),1.65,1.55,.12,[.14,.28,.36])}}if(hotel){localBox(t,o,base+height+.35,0,5,1.5,6,[.72,.75,.72]);localBox(t,o-w/2-2,base-.02,0,4,.15,d+4,[.65,.63,.56])}else{const roofY=base+height+.35;const l=at(t,o-w/2-.6,roofY,-d/2-.6),r=at(t,o+w/2+.6,roofY,-d/2-.6),l2=at(t,o-w/2-.6,roofY,d/2+.6),r2=at(t,o+w/2+.6,roofY,d/2+.6),ridge1=at(t,o,roofY+1.6,-d/2-.6),ridge2=at(t,o,roofY+1.6,d/2+.6);world.quad(l,l2,ridge2,ridge1,[.55,.24,.15]);world.quad(r,r2,ridge2,ridge1,[.67,.32,.19]);world.tri(l,r,ridge1,wall);world.tri(l2,r2,ridge2,wall)}}
 function umbrella(t,o,y,i){const p=beach(t,o,y),r=1.6;world.box(p[0]-.045,p[1],p[2]-.045,.09,2,.09,[.63,.60,.52]);const color=i%2?[.12,.52,.72]:[.85,.31,.16];for(let j=0;j<8;j++){let a=j*TAU/8,b=(j+1)*TAU/8;world.tri([p[0],p[1]+2.2,p[2]],[p[0]+Math.cos(a)*r,p[1]+1.58,p[2]+Math.sin(a)*r],[p[0]+Math.cos(b)*r,p[1]+1.58,p[2]+Math.sin(b)*r],j%2?color:[.93,.9,.76])}world.box(p[0]+.5,p[1]+.15,p[2]-.45,.65,.12,1.7,[.88,.85,.75])}

 function blob(x,y,z,rx,ry,rz,seed,col){const steps=14;const rings=8;const pos=(j,k)=>{const phi=j*Math.PI/rings,th=k*TAU/steps,rr=.91+.18*rand(seed+j*17+k);return [x+Math.sin(phi)*Math.cos(th)*rx*rr,y+Math.cos(phi)*ry,z+Math.sin(phi)*Math.sin(th)*rz*rr]};for(let j=0;j<rings;j++)for(let k=0;k<steps;k++){const q=k+1;world.quad(pos(j,k),pos(j,q%steps),pos(j+1,q%steps),pos(j+1,k),col.map(v=>v*(.87+.22*rand(seed+j*13+k))))}}
 function shrub(t,o,seed){const p=Q(t,o,-.25);const size=.55+rand(seed)*.7;blob(p[0],p[1]+size*.6,p[2],size*1.15,size*.75,size,seed,[.16,.34,.13])}
 function tree(t,o,seed){const p=Q(t,o,-.35),h=3.8+rand(seed)*3;world.box(p[0]-.12,p[1],p[2]-.12,.24,h*.73,.24,[.39,.28,.17]);for(let j=0;j<7;j++){const k=j*2.4,rr=j?1.05:0;blob(p[0]+Math.cos(k)*rr,p[1]+h*(.74+j*.038),p[2]+Math.sin(k)*rr,1.1+rand(j)*.6,1.05,1.3,seed+j,[.15+rand(seed+j)*.08,.30+rand(seed+j)*.09,.12])}}
 function shadow(t,o,h,along,w,d){const p=at(t,o,h,along);const cc=[.17,.23,.18];world.quad(at(t,o-w/2,h,along-d/2),at(t,o+w/2,h,along-d/2),at(t,o+w/2+1.4,h,along+d/2+1.2),at(t,o-w/2+1.4,h,along+d/2+1.2),cc)}
 function marina(t,i){const o=-beachWidth(t.s||0)-20;const x=at(t,o,0),y=waterY+.2;world.box(x[0]-2,y,x[2]-10,4,.27,20,[.56,.42,.28]);for(let k=0;k<5;k++)world.box(x[0]-2,y-.8,x[2]-9+k*4,.25,1.6,.25,[.38,.29,.21]);for(let k=0;k<3;k++){const bx=x[0]+5+k*6,bz=x[2]-5+k*3;const z0=bz-3,z1=bz+3;world.quad([bx-1.1,y,z0],[bx+1.1,y,z0],[bx+.08,y,z1],[bx-.08,y,z1],[.94,.94,.87]);world.quad([bx-1.1,y,z0],[bx-.08,y,z1],[bx-.03,y-.53,bz],[bx-.8,y-.42,z0],[.67,.73,.75]);world.quad([bx+1.1,y,z0],[bx+.08,y,z1],[bx+.03,y-.53,bz],[bx+.8,y-.42,z0],[.65,.72,.76]);world.box(bx-.5,y,bz-1.9,1,.43,1.4,[.86,.91,.91]);world.box(bx-.035,y,bz,.07,5,.07,[.7,.72,.71]);world.tri([bx,y+4.8,bz],[bx,y+.55,bz],[bx,y+.55,bz+2.8],[.97,.96,.86])}}
 // Split roadway, continuous inner curb and marked approach.
 function splitRoad(a,b,s){
  function pt(t,o,h){return P(t,o+Math.sign(o)*t.split,h)}
  world.quad(P(a,-a.split,-.03),P(a,a.split,-.03),P(b,b.split,-.03),P(b,-b.split,-.03),[.22,.38,.155]);
  for(const side of [-1,1]){
   const v=(t,x,h)=>P(t,side*(x+t.split),h);
   const band=(l,r,h,c)=>world.quad(v(a,l,h),v(a,r,h),v(b,r,h),v(b,l,h),c);
   band(0,10.8,-.055,[.36,.36,.34]);band(0,10,0,[.205,.212,.221]);
   band(.26,.44,.023,[.98,.72,.14]);band(9.65,9.85,.025,[.92,.92,.88]);
   if(Math.floor(s/9)%2===0)band(4.90,5.1,.027,[.88,.88,.83]);
   const color=Math.floor(s/4)%2?[.96,.88,.74]:[.89,.22,.048];
   const ha=Math.min(.65,a.split*.72),hb=Math.min(.65,b.split*.72);
   world.quad(v(a,0,0),v(a,0,ha),v(b,0,hb),v(b,0,0),color);
   world.quad(v(a,0,ha),v(a,-Math.min(a.split,.36),ha),v(b,-Math.min(b.split,.36),hb),v(b,0,hb),color);
  }
  if(a.split>5&&Math.floor(s/2)%7===0){const seed=Math.floor(s);blob(a.x,a.y+.35,a.z,1.8,.98,2.4,seed,[.23,.38,.105]);blob(a.x+1.5,a.y+.31,a.z+.4,.77,.69,1.02,seed+2,[.34,.5,.16])}
 }
 function device([s,o,w,d,h]){
  const pt=(x,z,y=.06)=>{const a=track(s+z);return P(a,o+Math.sign(o)*a.split+x,y+h*z/d)};
  const stripe=(l,r,z,end,c,y)=>world.quad(pt(l,z,y),pt(r,z,y),pt(r,end,y),pt(l,end,y),c);
  const accent=h?[1,.44,.045]:[.025,.87,.99],white=[.99,.99,.95];
  for(let j=0;j<d;j++){
   stripe(-w,w,j,j+1,h?[.145,.159,.177]:[.025,.32,.53],.055);
   for(const side of [-1,1]){
    stripe(side*w,side*(w-.42),j,j+1,j%2?accent:white,.075);
    if(h)world.quad(pt(side*w,j),pt(side*w,j+1),pt(side*w,j+1,-h*(j+1)/d),pt(side*w,j,-h*j/d),accent)
   }
  }
  if(h)world.quad(pt(-w,d),pt(w,d),pt(w,d,-h),pt(-w,d,-h),[.21,.24,.28]);
  const lanes=w>6?4:2;
  for(let k=0;k<lanes;k++)for(let j=1;j<d-2;j+=4){
   const x=-w+(2*k+1)*w/lanes;
   for(const side of [-1,1])world.quad(pt(x+side*1.78,j,.092),pt(x,j+1.9,.092),pt(x,j+3.05,.092),pt(x+side*1.78,j+1.15,.092),h?accent:white)
  }
 }
 [...pads,...ramps].forEach(device);
 for(const start of forks)for(const side of [-1,1])for(const z of [-46,-28,-10]){
  const v=(x,d)=>P(track(start+z+d),side*x,.053);
  world.quad(v(2,0),v(3,0),v(5.5,5),v(4.5,5),[.99,.84,.27]);
  world.tri(v(3,4.6),v(6.4,4.1),v(6.4,8.2),[.99,.84,.27])
 }
 for(let i=0;i<C.segments;i++){const a=track(points[i].s),b=track(points[i+1].s),s=points[i].s,sb=points[i+1].s,v=(rand(i)-.5)*.015,wa=beachWidth(s),wb=beachWidth(sb);const resort=(s<250||s>length-180)||(s>650&&s<900||s>west+300&&s<west+550),cliffs=(s>1050&&s<1430)||(s>west+560&&s<west+900);
  const inland=(t,s)=>Q(t,42,3+Math.sin(s*.013)*1.8+Math.sin(s*.028)*.7);world.quad(Q(a,25,-.5),Q(b,25,-.5),inland(b,sb),inland(a,s),[.29+v,.40+v,.22]);world.tri(inland(a,s),inland(b,sb),[0,1,0],[.27,.39,.23]);
  sideStrip(a,b,7.5,25,-.35,[.28+v,.46+v,.21]);
  sideStrip(a,b,-7.5,-10.5,-.30,resort?[.57,.55,.50]:[.30,.46,.23]);
  const shoreA=10.5+wa,shoreB=10.5+wb;
  world.quad(Q(a,-10.5,-.30),Q(b,-10.5,-.30),beach(b,-shoreB,waterY+.035),beach(a,-shoreA,waterY+.035),cliffs?[.50,.46,.38]:[.80+v,.72+v,.52]);
  world.quad(beach(a,-shoreA+1.9,waterY+.25),beach(b,-shoreB+1.9,waterY+.25),beach(b,-shoreB-.25,waterY+.045),beach(a,-shoreA-.25,waterY+.045),[.69,.66,.50]);
  world.quad(beach(a,-shoreA-.25,waterY+.055),beach(b,-shoreB-.25,waterY+.055),beach(b,-shoreB-2.1,waterY+.055),beach(a,-shoreA-2.1,waterY+.055),[.77,.88,.85]);
  world.quad(beach(a,-shoreA-2.1,waterY+.03),beach(b,-shoreB-2.1,waterY+.03),beach(b,-shoreB-13,waterY+.03),beach(a,-shoreA-13,waterY+.03),[.08,.57,.66]);
  if(a.split||b.split)splitRoad(a,b,s);else{
  strip(a,b,-10.8,10.8,-.055,[.36,.36,.34]);
  if(cliffs||Math.abs(angle(track(s+12).heading-a.heading))>.22){const curb=Math.floor(s/2.8)%2?[.84,.18,.12]:[.93,.92,.83];sideStrip(a,b,-7.25,-6.78,-.005,curb);sideStrip(a,b,6.78,7.25,-.005,curb)}
  strip(a,b,-C.halfWidth,C.halfWidth,0,[.205+v*.18,.212+v*.18,.221+v*.18]);
  strip(a,b,-9.85,-9.65,.025,[.90,.90,.85]);strip(a,b,9.65,9.85,.025,[.90,.90,.85]);
  if(Math.floor(s/9)%2===0){for(const lane of [-5,0,5])strip(a,b,lane-.10,lane+.10,.027,lane===0?[.91,.70,.23]:[.92,.92,.87]);}
  if(Math.abs(angle(track(s+12).heading-a.heading))>.15&&Math.floor(s/22)%3!==0){for(const o of [-2.5,2.5])for(const d of [-.73,.73])strip(a,b,o+d-.047,o+d+.047,.011,[.14+v,.148+v,.155+v]);}
  // Feathered tyre wear follows the circuit across elevation changes.
  const wear=(o,w,f)=>{const c=[.205-f,.212-f,.221-f];strip(a,b,o-w,o+w,.006,c)};
  for(const lane of [-7.5,-2.5,2.5,7.5])for(const sign of [-1,1]){
   const o=lane+sign*.84, f=.009+.008*Math.sin(s*.044+lane);
   wear(o,.41,f);wear(o,.205,f+.008);
  }
  for(const sign of [-1,1]){
   strip(a,b,sign*9.22,sign*9.6,.008,[.175,.18,.189]);
   if(i%6===0)localBox(a,sign*6.18,.032,0,.115,.028,.19,[.97,.81,.46]);
  }
  }
  if(resort){sideStrip(a,b,7.5,10.4,-.12,[.65,.64,.59]);sideStrip(a,b,10.15,10.4,-.09,[.80,.77,.67]);if(i%2===0){sideStrip(a,b,8.35,8.39,-.105,[.43,.43,.40]);sideStrip(a,b,9.35,9.39,-.105,[.43,.43,.40])}if(i%3===0)world.quad(Q(a,7.6,-.095),Q(a,10.12,-.095),Q(track(s+.045),10.12,-.095),Q(track(s+.045),7.6,-.095),[.43,.43,.40])}
  // Continuous guard rail with spaced supports.
  const p=Q(a,-8.1,.02),q=Q(b,-8.1,.02);world.quad([p[0],p[1]+.69,p[2]],[q[0],q[1]+.69,q[2]],[q[0],q[1]+.93,q[2]],[p[0],p[1]+.93,p[2]],[.71,.74,.73]);
  world.quad(Q(a,-8.1,.71),Q(b,-8.1,.71),Q(b,-8.01,.80),Q(a,-8.01,.80),[.32,.38,.41]);
  world.quad(Q(a,-8.1,.95),Q(b,-8.1,.95),Q(b,-8,.96),Q(a,-8,.96),[.91,.92,.9]);
  if(i%3===0)localBox(a,-8.1,-.36,0,.14,1.31,.14,[.51,.56,.55]);
  if(i%9===0)localBox(a,-7.985,.78,0,.06,.12,.28,[.99,.35,.055]);
  if(i%13===0&&!resort){palm(a,12.5+rand(i)*5,-.30,i);shadow(a,14,-.28,1,2.5,3)}
  if(!resort&&i%9===2){shrub(a,10.2+rand(i)*3,i);shrub(a,19+rand(i)*4,i+11)}
  if(!resort&&i%19===4)tree(a,19+rand(i)*5,i);
  if(resort&&i%8===2){shrub(a,12.4,i);if(i%24===2)tree(a,16,i+5)}
  if(i%21===0&&resort)palm(a,11.45,-.25,i);
  if(i%31===6&&!cliffs){
   const y=mix(a.y-.30,waterY+.035,2.2/wa);
   palm(a,-12.7,y-a.y-.12,i+13);
  }
  if(resort&&i%7===0){localBox(a,9.5,-.05,0,1.1,.42,.43,[.46,.31,.19]);localBox(a,9.2,.36,0,.12,.45,.46,[.44,.30,.18])}
  if(resort&&i%12===3){localBox(a,10.3,-.10,0,.50,.62,.50,[.34,.36,.37]);localBox(a,10.3,.52,0,.56,.10,.56,[.70,.72,.70])}
  if(i===36||i===450)marina({...a,s},i);
  if(i%16===0&&resort){localBox(a,8.8,-.1,0,.16,6.3,.16,[.30,.33,.34]);localBox(a,7.6,5.9,0,2.5,.18,.42,[.40,.44,.45]);localBox(a,6.5,5.83,0,.48,.12,.65,[.96,.90,.65])}
  if(resort&&i%25===8){const hotel=i%75===8;villa(a,hotel?29:21,i,hotel)}
  if(resort&&i%10===4){const o=-15-rand(i)*4,y=mix(a.y-.30,waterY+.035,(-o-10.5)/wa);umbrella(a,o,y,i);if(i%20===4){const o2=o-5,y2=mix(a.y-.30,waterY+.035,(-o2-10.5)/wa);umbrella(a,o2,y2,i+1)}}
  if(cliffs&&i%7===0){const p=Q(a,-17,-2.3),size=2+rand(i)*3;blob(p[0],p[1],p[2],size,size*.85,size*.74,i+800,[.48,.44,.37]);const q=Q(a,21,.2);blob(q[0],q[1]+2.4,q[2],5.6,4.1+rand(i)*2,6.2,i+900,[.49,.46,.40])}
  if(i%13===0){const k=angle(track(s+8).heading-a.heading);if(Math.abs(k)>.12){const off=k>0?-7.2:7.2;localBox(a,off,.03,0,.10,2.1,.10,[.56,.57,.54]);localBox(a,off,1.45,0,1.0,.65,.12,[.91,.75,.17]);const o=off, h=1.78;world.tri(at(a,o-.27,h,-.068),at(a,o+.24,h+.20,-.068),at(a,o+.24,h-.20,-.068),[.12,.14,.14])}}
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
 // Hazy broken ridgelines beyond the shore. Shared vertices keep the skyline continuous.
 for(let layer=0;layer<2;layer++){
  const ridge=(k,j)=>{
   const t=TAU*k/640,rad=layer?798:692;
   const peaks=Math.sin(7*t+layer*2)+.54*Math.sin(17*t+layer)+.24*Math.sin(39*t)+.09*Math.sin(105*t);
   const height=Math.max(0,peaks+.48)*((layer?47:27)+11*Math.cos(5*t));
   const f=j/5,r=rad+f*39+Math.sin(21*t+f*3)*14+Math.cos(45*t+f)*8;
   return [Math.cos(t)*r,waterY-2+height*f,Math.sin(t)*r]
  };
  for(let k=0;k<640;k++)for(let j=0;j<5;j++){
   const a=ridge(k,j),b=ridge(k+1,j),c=ridge(k+1,j+1),d=ridge(k,j+1);
   if(Math.max(c[1],d[1])>waterY)world.quad(a,b,c,d,layer?[.48,.60,.68]:[.34,.49,.52])
  }
 }
 // Layered inland hills.
 for(let j=0;j<14;j++){const a=j*TAU/14,rad=64+(j%3)*12,x=Math.cos(a)*rad,z=Math.sin(a)*rad,h=23+(j%5)*9;blob(x,1,z,43+rand(j)*15,h,41+rand(j+3)*13,j+500,[.28,.42,.24])}
 
 // Three individual low-slung sports-car silhouettes, panel seams and sculpted fenders.
 function buildCar(car){
 const m=mesh(),id=car.id,F=id===0,B=id===1,A=id===2,S=id===3,P=id===4;
 const paint=[[.83,.024,.016],[.052,.061,.075],[.024,.255,.183],[.24,.51,.73],[.65,.69,.73]][id],black=[.017,.021,.027],carbon=[.065,.071,.08],glass=[.034,.081,.139],rim=[.66,.682,.71],red=[1,.041,.012],white=[.94,.977,1];
 const tone=(c,f)=>c.map(x=>x*f),mix3=(a,b,f)=>a.map((x,i)=>mix(x,b[i],f));
 // Stations from rear fascia to nose: z, half breadth, shoulder, deck height.
 const hull=[
 [[-2.35,.79,.735,.77],[-2.21,.918,.796,.79],[-1.79,.991,.846,.763],[-1.35,.996,.865,.755],[-.91,.962,.792,.714],[-.43,.888,.618,.655],[.24,.891,.633,.653],[.84,.945,.727,.621],[1.31,.978,.794,.574],[1.74,.948,.707,.518],[2.08,.866,.52,.411],[2.35,.55,.31,.35]],
 [[-2.397,.804,.93,.98],[-2.27,.884,.938,.975],[-1.885,.922,.925,.926],[-1.32,.944,.917,.898],[-.67,.898,.864,.846],[.4,.893,.835,.833],[1.13,.932,.816,.809],[1.54,.944,.808,.782],[2.03,.9,.724,.732],[2.31,.818,.623,.671],[2.397,.65,.558,.588]],
 [[-2.427,.848,.889,.946],[-2.27,.964,.904,.914],[-1.85,1.01,.892,.846],[-1.39,1.022,.855,.797],[-.79,.973,.791,.765],[-.14,.931,.756,.779],[.65,.953,.771,.803],[1.39,.999,.814,.798],[1.95,.956,.732,.702],[2.301,.841,.567,.602],[2.427,.658,.434,.521]],
 [[-2.91,.665,.59,.61],[-2.68,.823,.625,.643],[-2.18,.939,.701,.718],[-1.49,.976,.792,.806],[-1.06,.932,.753,.847],[-.45,.881,.644,.72],[.28,.854,.626,.655],[.88,.93,.692,.605],[1.35,.959,.782,.601],[1.78,.907,.636,.506],[2.12,.721,.417,.39],[2.227,.504,.342,.339]],
 [[-2.307,.797,.743,.778],[-2.1,.91,.786,.789],[-1.43,.961,.829,.801],[-.94,.934,.75,.759],[-.51,.887,.691,.714],[.24,.869,.673,.675],[.87,.923,.735,.642],[1.37,.951,.794,.608],[1.79,.922,.701,.529],[2.13,.861,.484,.423],[2.306,.682,.342,.375]]
 ][id];
 // Canopy: z, half width at belt, roof half width, top.
 const roof=[
 [[-1.81,.51,.38,.779],[-1.16,.637,.426,.905],[-.622,.686,.49,1.065],[-.24,.68,.506,1.115],[.18,.677,.498,1.105],[.55,.692,.504,1.019],[1.18,.764,.608,.65]],
 [[-1.784,.678,.52,.921],[-1.448,.722,.512,1.046],[-.866,.749,.568,1.314],[-.486,.757,.608,1.383],[.036,.745,.61,1.393],[.375,.747,.601,1.331],[1.126,.795,.679,.809]],
 [[-1.898,.634,.456,.854],[-1.374,.692,.497,1.044],[-.938,.728,.536,1.21],[-.484,.721,.567,1.287],[-.128,.71,.56,1.277],[.165,.724,.585,1.212],[.925,.804,.685,.787]],
 [[-2.22,.352,.21,.728],[-1.51,.504,.311,.858],[-.928,.606,.402,.98],[-.273,.651,.462,1.094],[.206,.648,.456,1.12],[.548,.643,.46,1.052],[1.345,.721,.608,.62]],
 [[-.868,.701,.49,.793],[-.648,.696,.536,1.135],[-.427,.714,.583,1.165],[.235,.708,.554,1.152],[.48,.709,.565,1.099],[1.164,.767,.646,.642]]
 ][id];
 const rear=hull[0][0],front=hull.at(-1)[0],rz=[-1.326,-1.32,-1.417,-1.49,-1.345][id],fz=[1.324,1.537,1.468,1.29,1.385][id];
 function atZ(rows,z){
  let i=0;while(i<rows.length-2&&rows[i+1][0]<z)i++;
  const a=rows[Math.max(0,i-1)],b=rows[i],c=rows[i+1],d=rows[Math.min(rows.length-1,i+2)],t=clamp((z-b[0])/(c[0]-b[0]),0,1);
  return b.map((x,k)=>mix(x,c[k],t*t*(3-2*t))+t*(1-t)*(c[0]-b[0])*((1-t)*(c[k]-a[k])/(c[0]-a[0])-t*(d[k]-x)/(d[0]-b[0])))
 }
 const loft=(a,b,colors)=>{for(let j=0;j<a.length-1;j++)m.quad(a[j],a[j+1],b[j+1],b[j],colors[j]||paint)};
 const poly=(pts,col)=>{for(let i=1;i<pts.length-1;i++)m.tri(pts[0],pts[i],pts[i+1],col)};
 const line=(pts,w,c,axis=1)=>{let last;for(const p of pts){const q=p.slice();q[axis]+=w;if(last)m.quad(last[0],last[1],q,p,c);last=[p,q]}};
 const path=(n,fn)=>Array.from({length:n+1},(_,i)=>fn(i/n));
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
   return [v(w,0),v(w-.009,.075),v(mix(w,r,.22),.41),v(r+.055,.846),v(r+.026,.931),v(r,.97),v(r*.73,.993),v(0,1)]
  };
  const rearPost=[-.53,-.938,-.957,-.58,-.57][id],post=[.418,.405,.152,.505,.424][id];
  for(let j=0;j<48;j++){
   const z=mix(roof[0][0],roof.at(-1)[0],j/48),end=mix(roof[0][0],roof.at(-1)[0],(j+1)/48);
   const pane=z<rearPost||z>post,trim=F||S?carbon:paint,bar=B&&Math.abs(z+.395)<.045;
   const side=bar?black:z<rearPost-(B?.28:.14)||z>post+.38?trim:glass;
   const upper=pane?glass:P?black:trim;
   loft(cab(z),cab(end),[black,side,side,side,trim,upper,upper])
  }
  const edge=(z,h,extra=0)=>{const [,w]=atZ(hull,z);return [x*(w+extra),h,z]};
  const flank=(pts,c)=>poly(pts.map(([z,h])=>edge(z,h,.003)),c);
  if(!B&&!A){
   flank(P?[[-.93,.26],[-.22,.31],[-.52,.636],[-.86,.674]]:S?[[-.99,.62],[-.52,.48],[.54,.32],[-.7,.328]]:[[-.961,.726],[-.52,.597],[.42,.372],[-.78,.305]],black);
   line([edge(-.85,.293,.01),edge(.56,.321,.013)],.022,paint)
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
 m.box(-.79,.112,rz-.45,1.58,.034,fz-rz+.91,carbon);
 // Model-specific light masks and air passages.
 const tail=rear-.022,face=front+.017;
 const ellipse=(cx,y,z,w,h,c,inner=0)=>{
  const arc=(f,r)=>[cx+w*r*Math.cos(TAU*f),y+h*r*Math.sin(TAU*f),z];
  for(let i=0;i<32;i++)m.quad(arc(i/32,1),arc((i+1)/32,1),arc((i+1)/32,inner),arc(i/32,inner),c)
 };
 const lip=(z,w,y,h,col)=>line(path(18,t=>[(t*2-1)*w,y+.038*(2*t-1)**2,z]),h,col);
 
 m.box(-.72,.147,rear-.026,1.44,.171,.18,[.038,.041,.045]);
 lip(tail-.04,.794,.127,.04,black);
 for(let j=-4;j<=4;j++)m.box(j*.139-.009,.089,rear-.093,.018,.153,.22,carbon);
 for(const side of [-1,1]){
  const pt=(u,v,z=tail)=>[side*u,v,z];
  const plate=(arr,col,z=tail)=>poly(arr.map(([a,b])=>pt(a,b,z)),col);
  const light=(a,b,w,col=red)=>line([pt(...a,tail-.039),pt(...b,tail-.039)],w,col);
  if(F){
   plate([[0,.32],[.735,.337],[.797,.566],[.74,.746],[.38,.745],[0,.633]],black);
   ellipse(side*.586,.612,tail-.013,.151,.146,carbon);
   ellipse(side*.586,.612,tail-.021,.122,.121,red,.7);
   ellipse(side*.586,.612,tail-.025,.059,.058,[.35,.018,.008]);
   for(let j=0;j<6;j++)line([pt(.095,.383+.036*j,tail-.01),pt(.395,.383+.036*j,tail-.01)],.009,carbon);
   for(let j=0;j<7;j++){const z=-1.96+j*.147,deck=atZ(hull,z)[3];m.quad([0,deck+.024,z],[side*.507,deck+.023,z],[side*.49,deck+.058,z+.097],[0,deck+.059,z+.097],glass)}
   for(let j=0;j<32;j++){
    const bridge=t=>{const z=-2.14+1.71*t,ht=Math.max(atZ(hull,z)[3],atZ(roof,z)[3]),u=.597-.114*t;return [pt(u+.102,.708,z),pt(u+.044,ht+.008,z),pt(u,ht+.014,z),pt(u-.021,ht-.07,z)]};
    loft(bridge(j/32),bridge((j+1)/32),[paint,paint,carbon])
   }
  }else if(B){
   plate([[.242,.676],[.701,.641],[.801,.712],[.781,.831],[.48,.82],[.263,.773]],black);
   light([.277,.749],[.74,.792],.022);light([.36,.695],[.688,.689],.025);light([.688,.689],[.78,.748],.024);
   light([.531,.717],[.74,.743],.012);
   lip(tail-.014,.76,.916,.038,carbon);
  }else if(A){
   plate([[0,.513],[.377,.505],[.808,.56],[.876,.792],[.659,.827],[0,.814]],black);
   for(let j=0;j<7;j++)line([pt(.376+.06*j,.613+.009*j,tail-.039),pt(.405+.06*j,.738+.006*j,tail-.039)],.029,red,0);
   lip(tail-.015,.846,.86,.041,paint);
  }else if(S){
   plate([[0,.182],[.655,.217],[.728,.497],[.592,.545],[0,.536]],black);
   light([.058,.474],[.63,.507],.022);light([.63,.507],[.733,.462],.023);
   line(path(22,f=>[side*(.62+.205*f),.609+.116*f,-2.91+.841*f]),.019,carbon)
  }else{
   plate([[.264,.514],[.67,.511],[.797,.573],[.763,.686],[.329,.691]],carbon);
   for(let j=0;j<12;j++)for(let k=0;k<3;k++)ellipse(side*(.348+j*.035),.566+.035*k+.021*j/12,tail-.025,.014,.012,red);
   const cover=(t,u)=>[side*(.418+.257*Math.cos(u)),.809+(.083+.14*t)*Math.sin(u),-1.94+1.239*t];
   for(let j=0;j<28;j++)for(let i=0;i<12;i++){
    const p=(l,k)=>cover(l/28,k*Math.PI/12);
    m.quad(p(j,i),p(j+1,i),p(j+1,i+1),p(j,i+1),i<2||i>9?paint:j%2?[.087,.095,.108]:[.113,.123,.139])
   }
   m.box(side*.49-.025,.751,-2.13,.05,.149,.135,black);
  }
  if(B||A||P){
   const ht=B?.732:A?.696:.597;
   const tip=B?.332:A?.24:.288;
   const near=path(14,t=>{const z=rear+t*tip;return [side*(atZ(hull,z)[1]+.003),ht+.058*t,z]});
   line(near,.071,carbon);
   line(near.map(([x,h,z])=>[x+side*.003,h+.023,z]),.017,red)
  }
  const tips=F?[.51,.674]:B?[.30,.466]:A?[.514,.682]:P?[.425]:[.147];
  for(const u of tips){const h=P?.412:S?.354:.246,r=P?.089:.071;ellipse(side*u,h,tail-.061,r,r,rim,.74);ellipse(side*u,h,tail-.054,r*.81,r*.81,black)}
  // Distinct headlamp lenses sitting on the curved front corners.
  const top=(u,z,dy)=>{const [_,w,h,d]=atZ(hull,z);return [side*w*u,mix(d,h,clamp((u-.60)/.26,0,1))+.029+dy,z]};
  const lamp=(f,u,dy)=>{const z=front-(B?.08:A?.164:.185)-f*(B?.283:A?.325:P?.573:.788);return top(.625+.213*f+u*(B?.284:A?.26:P?.226:.134)*(1-.54*f),z,dy)};
  for(let j=0;j<16;j++){
   const a=j/16,b=(j+1)/16;m.quad(lamp(a,0,0),lamp(a,1,0),lamp(b,1,0),lamp(b,0,0),glass);
   m.quad(lamp(a,.68,.009),lamp(a,.866,.009),lamp(b,.866,.009),lamp(b,.68,.009),white)
  }
  if(B){
   plate([[.022,.166],[.314,.189],[.342,.551],[.243,.607],[.032,.578]],black,face);
   for(let j=0;j<7;j++)line([pt(.055+j*.04,.207,face+.01),pt(.065+j*.04,.557,face+.01)],.009,carbon,0)
  }else{
   plate([[0,.137],[A?.67:.48,.163],[A?.554:.359,A?.443:.277],[0,A?.461:.24]],black,face);
   if(A)for(let j=0;j<8;j++)line([pt(0,.194+j*.032,face+.005),pt(.562,.196+j*.032,face+.005)],.009,rim)
  }
 }
 if(P)m.box(-.805,.88,-2.241,1.61,.032,.214,paint);
 if(F)lip(tail-.009,.776,.728,.026,paint);
 if(!S){m.box(-.181,B?.458:.361,tail-.038,.362,.099,.039,[.41,.44,.47]);for(let j=0;j<6;j++)m.box(-.132+.048*j,B?.486:.384,tail-.049,.021,.051,.011,black)}
 const wheels=[];
 for(const side of [-1,1])for(const z of [rz,fz]){
  const r=wheelR(z),w=atZ(hull,z)[1],x=side*(w-.119),cy=r+.01,g=mesh(),n=36;
  const vertex=(t,y,d)=>[side*d,y*Math.cos(t),y*Math.sin(t)];
  const ring=(ra,rb,da,db,c)=>{
   for(let j=0;j<n;j++){const a=j*TAU/n,b=(j+1)*TAU/n;g.quad(vertex(a,ra,da),vertex(b,ra,da),vertex(b,rb,db),vertex(a,rb,db),c)}
  };
  ring(0,r-.01,-.14,-.14,black);ring(r-.01,r,-.14,.083,[.031,.034,.037]);ring(r,r-.029,.083,.126,black);ring(r-.029,r*.765,.126,.129,[.042,.044,.046]);ring(r*.765,r*.709,.129,.127,rim);
  ring(r*.71,0,.089,.089,[.147,.153,.16]);ring(.208,.105,.098,.098,[.29,.31,.33]);
  const count=[5,10,11,10,5][id];
  for(let j=0;j<count;j++)for(const split of B||A||F?[-1,1]:[0]){
   const a=j*TAU/count,b=a+split*(F?.168:.074)+.073;
   const col=B?[.375,.399,.438]:P?rim:[.51,.536,.56];
   g.quad(vertex(a-.258,.043,.153),vertex(a+.258,.043,.153),vertex(b+.066,.26,.131),vertex(b-.058,.26,.131),col)
  }
  if(S&&z>0)ring(.25,.038,.139,.172,carbon);
  ring(.064,0,.152,.155,rim);ring(.032,0,.156,.163,black);
  m.box(x+side*.105-.014,cy-.094,z-.192,.028,.19,.075,F||P?[.92,.49,.012]:[.69,.041,.016]);
  wheels.push({buffer:buffer(g,true),x,y:cy,z,front:z>0})
 }
 return {body:buffer(m,true),wheels}
 }
 smokeM.quad([-1,0,-1],[1,0,-1],[1,0,1],[-1,0,1],[.66,.70,.70]);
 for(let i=0;i<24;i++){const a=i*TAU/24,b=(i+1)*TAU/24;shadowM.tri([0,0,0],[1.53*Math.cos(a),0,2.8*Math.sin(a)],[1.53*Math.cos(b),0,2.8*Math.sin(b)],[.075,.085,.09])}function worldBuffers(m){
 const cells=new Map(),global={a:[]};
 for(let i=0;i<m.a.length;i+=18){const a=m.a,xs=[a[i],a[i+6],a[i+12]],zs=[a[i+2],a[i+8],a[i+14]],minX=Math.min(...xs),maxX=Math.max(...xs),minZ=Math.min(...zs),maxZ=Math.max(...zs);
 if(maxX-minX>110||maxZ-minZ>110){for(let j=0;j<18;j++)global.a.push(a[i+j]);continue}
 const key=Math.floor((minX+maxX)/128)+','+Math.floor((minZ+maxZ)/128);let c=cells.get(key);if(!c){c={a:[],minX:Infinity,maxX:-Infinity,minZ:Infinity,maxZ:-Infinity};cells.set(key,c)}
 c.minX=Math.min(c.minX,minX);c.maxX=Math.max(c.maxX,maxX);c.minZ=Math.min(c.minZ,minZ);c.maxZ=Math.max(c.maxZ,maxZ);for(let j=0;j<18;j++)c.a.push(a[i+j]);
 }
 return [Object.assign(buffer(global),{global:true}),...Array.from(cells.values(),c=>Object.assign(buffer(c),{x:(c.minX+c.maxX)/2,z:(c.minZ+c.maxZ)/2,r:Math.hypot(c.maxX-c.minX,c.maxZ-c.minZ)/2+12}))];
 }
 const sparkM=mesh(),chipM=mesh();sparkM.tri([-.045,0,0],[.045,0,0],[0,.05,-.40],[1,.64,.12]);sparkM.tri([0,-.045,0],[0,.045,0],[0,0,-.40],[1,.88,.34]);chipM.box(-.07,-.03,-.11,.14,.06,.22,[.39,.44,.48]);const wb=worldBuffers(world),cb=specs.map(buildCar),sb=buffer(smokeM),shb=buffer(shadowM),skyB=buffer(skyM),sparkB=buffer(sparkM),chipB=buffer(chipM);gl.enable(gl.DEPTH_TEST);gl.clearColor(0,0,0,0);
 const norm=v=>{const l=Math.hypot(...v)||1;return v.map(x=>x/l)},cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
 function look(e,t){const z=norm(e.map((x,i)=>x-t[i])),x=norm(cross([0,1,0],z)),y=cross(z,x);return [x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,e),-dot(y,e),-dot(z,e),1]}
 function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)o[i*4+j]+=a[k*4+j]*b[i*4+k];return o}
 function transform(x,y,z,h,scale=1){const s=Math.sin(h),c=Math.cos(h);return new Float32Array([-c*scale,0,s*scale,0,0,scale,0,0,s*scale,0,c*scale,0,x,y,z,1])}
 function rotationX(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1])}
 function rotationY(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,0,-s,0,0,1,0,0,s,0,c,0,0,0,0,1])}
 function rotationZ(a){const c=Math.cos(a),s=Math.sin(a);return new Float32Array([c,s,0,0,-s,c,0,0,0,0,1,0,0,0,0,1])}
 function translate(x,y,z){return new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,x,y,z,1])}
 function draw(b,m,kind=0){gl.bindBuffer(gl.ARRAY_BUFFER,b.b);gl.enableVertexAttribArray(pos);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,36,0);gl.enableVertexAttribArray(col);gl.vertexAttribPointer(col,3,gl.FLOAT,false,36,12);gl.enableVertexAttribArray(normalAttr);gl.vertexAttribPointer(normalAttr,3,gl.FLOAT,false,36,24);gl.uniform1f(kindUniform,kind);gl.uniformMatrix4fv(model,false,m);gl.drawArrays(gl.TRIANGLES,0,b.n)}
 let cw=0,ch=0,shake=0,speedLens=0;const particles=[],fragments=[],wheelStates=new Map(),impactSeen=new Map();
 return {render(p,dt,others=[],intro=null,focusCar=specs.indexOf(car),focusLabel=null){const w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;const dpr=Math.min(window.devicePixelRatio||1,qualityCap),ww=Math.round(w*dpr),hh=Math.round(h*dpr);if(cw!==ww||ch!==hh){cw=ww;ch=hh;canvas.width=ww;canvas.height=hh;gl.viewport(0,0,ww,hh)}
 const t=track(p.s),x=p.x,z=p.z,y=t.y+(p.height||0)*.69;const hcar=p.heading,fx=Math.sin(hcar),fz=Math.cos(hcar);
 speedLens=mix(speedLens,intro===null?(clamp((p.v-24)/44,0,1)*5+(p.boost||p.padTime>0?4:0)):0,1-Math.exp(-dt*5));shake=mix(shake,p.impact||0,1-Math.exp(-dt*12));const jolt=shake*.10*Math.sin(performance.now()*.057);const cameraDistance=7.35+Math.abs(p.v)*.029,ex=x-fx*cameraDistance,ez=z-fz*cameraDistance,e=[ex+fz*jolt,y+3.05+jolt*.3,ez-fx*jolt],target=[x+fx*13,y+.45,z+fz*13];if(intro!==null){const t=track(-4),u=clamp(intro,0,1),a=u*Math.PI*.95;const ox=t.x,oz=t.z;const wide=others.length>4?37:25;const high=wide*(1-u)+7;e[0]=ox+Math.cos(a)*wide;e[1]=t.y+high;e[2]=oz+Math.sin(a)*wide;target[0]=ox;target[1]=t.y+.5;target[2]=oz;}const aspect=w/h,f=1/Math.tan(((aspect<1?72:60)+speedLens)*Math.PI/360),near=.2,far=1250;const projection=[f/aspect,0,0,0,0,f,0,0,0,0,(far+near)/(near-far),-1,0,0,2*far*near/(near-far),0];gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);const matrix=mul(projection,look(e,target));gl.uniformMatrix4fv(vp,false,matrix);gl.uniform3fv(eye,e);gl.uniform1f(timeUniform,performance.now()*.001);const vx=target[0]-e[0],vz=target[2]-e[2],vl=Math.hypot(vx,vz)||1,ux=vx/vl,uz=vz/vl;
 for(const chunk of wb){if(chunk.global)continue;const dx=chunk.x-e[0],dz=chunk.z-e[2],along=dx*ux+dz*uz;const side=Math.abs(dx*uz-dz*ux),tanH=aspect/f;if(intro===null&&(along < -chunk.r-8 || Math.hypot(dx,dz)>1170+chunk.r || side>Math.max(0,along)*tanH+chunk.r*(1+tanH)+10))continue;draw(chunk,I)}
 for(const chunk of wb)if(chunk.global)draw(chunk,I);gl.depthMask(false);gl.depthFunc(gl.LEQUAL);draw(skyB,transform(e[0],e[1],e[2],0),4);gl.depthFunc(gl.LESS);gl.depthMask(true);
 gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);gl.depthMask(false);
 const graded=(q,lift)=>{const t=track(q.s),slope=(track(q.s+1).y-track(q.s-1).y)*.5,delta=q.heading-t.heading;return mul(mul(transform(q.x,t.y+lift,q.z,q.heading),rotationX(-slope*Math.cos(delta))),rotationZ(slope*Math.sin(delta)))};
 const shade=q=>draw(shb,mul(q.onRamp?mul(graded(q,q.height+.105),rotationX(-.147)):graded(q,.052),rotationY(-(q.spinAngle||0))),2);shade(p);for(const other of others){if(!other.dnf){const q=other.pose;shade(q)}}gl.depthMask(true);gl.disable(gl.BLEND);function vehicle(q,index,id){const model=cb[index]||cb[0],ty=track(q.s).y;let state=wheelStates.get(id);if(!state){state={spin:0,v:q.v,h:q.heading,roll:0,pitch:0,steer:0};wheelStates.set(id,state)}const elapsed=Math.max(.001,dt),yaw=angle(q.heading-state.h)/elapsed,accel=(q.v-state.v)/elapsed;state.spin=wrap(state.spin+q.v*dt/.365,TAU);const k=1-Math.exp(-dt*7);state.steer=mix(state.steer,clamp(-yaw*.24,-.32,.32),k);state.roll=mix(state.roll,clamp(yaw*Math.abs(q.v)*.0019+(q.impactSide||0)*(q.impact||0)*.075,-.13,.13),k);state.pitch=mix(state.pitch,clamp(-accel*.0025,-.075,.075),k);state.v=q.v;state.h=q.heading;const base=mul(mul(graded(q,(q.height||0)-.009),rotationX(q.air?-clamp(q.vy*.016,-.16,.16):q.onRamp?-.14:0)),rotationY(-(q.spinAngle||0))),body=mul(mul(mul(base,translate(0,.42,0)),rotationZ(state.roll)),mul(rotationX(state.pitch),translate(0,-.42,0)));draw(model.body,body,1);
 for(const w of model.wheels){const pos=mul(base,translate(w.x,w.y,w.z)),steer=w.front?rotationY(state.steer):rotationY(0);draw(w.buffer,mul(mul(pos,steer),rotationX(-state.spin)),1)}}
 vehicle(p,focusCar,focusLabel?.id||'local');for(const other of others)if(!other.dnf)vehicle(other.pose,other.car,other.id);
 // Contact sparks follow the recorded impulse location. Effects have a fixed mobile-friendly budget.
 for(const item of [{id:focusLabel?.id||'local',pose:p},...others]){const q=item.pose;if(item.dnf)continue;const seq=q.impactSeq||0,old=impactSeen.get(item.id)||0,ty=track(q.s).y,heading=q.heading;
 if(seq>old&&q.impact>.055){const n=Math.min(14,Math.ceil(q.impact*13)+2);for(let i=0;i<n&&fragments.length<36;i++){const dir=heading+Math.PI+(Math.random()-.5)*2.5,vel=2+Math.random()*7;fragments.push({x:q.impactX,z:q.impactZ,y:ty+.50,vx:Math.sin(dir)*vel,vz:Math.cos(dir)*vel,vy:1+Math.random()*3.5,age:0,life:.28+Math.random()*.45,h:dir,metal:i%4===0})}}impactSeen.set(item.id,Math.max(old,seq));
 const smoking=!q.air&&(q.spinTicks>0||q.drift&&q.v>10||q.elapsed<1.2&&q.v>2);const f=Math.sin(heading),g=Math.cos(heading);if(smoking&&particles.length<28&&Math.random()<Math.min(1,dt*(q.drift?10+(q.tireSlip||0)*2:22))){for(const side of [-1,1])if(particles.length<28)particles.push({x:q.x-f*1.28+g*side*.8,y:ty+.055,z:q.z-g*1.28-f*side*.8,age:0,h:heading,life:.5+Math.random()*.24})}}
 gl.enable(gl.BLEND);gl.depthMask(false);for(let i=particles.length-1;i>=0;i--){const a=particles[i];a.age+=dt;if(a.age>a.life){particles.splice(i,1);continue}draw(sb,transform(a.x,a.y+a.age*.03,a.z,a.h,.20+a.age*1.3),3)}gl.depthMask(true);gl.disable(gl.BLEND);
 for(let i=fragments.length-1;i>=0;i--){const a=fragments[i];a.age+=dt;if(a.age>a.life){fragments.splice(i,1);continue}a.x+=a.vx*dt;a.z+=a.vz*dt;a.y+=a.vy*dt;a.vy-=9.8*dt;draw(a.metal?chipB:sparkB,transform(a.x,a.y,a.z,a.h+a.age*(a.metal?7:1),Math.max(.15,1-a.age/a.life)),0)}

 const labels=[];for(const other of (focusLabel?[...others,focusLabel]:others)){if(other.dnf)continue;const q=other.pose,X=q.x,Y=track(q.s).y+(q.height||0)+2.25,Z=q.z;const a=matrix;const cx=a[0]*X+a[4]*Y+a[8]*Z+a[12],cy=a[1]*X+a[5]*Y+a[9]*Z+a[13],cw=a[3]*X+a[7]*Y+a[11]*Z+a[15];if(cw>0&&Math.abs(cx/cw)<.95&&Math.abs(cy/cw)<.95)labels.push({id:other.id,name:other.name,x:(cx/cw*.5+.5)*w,y:(.5-cy/cw*.5)*h})}return labels;
 },dispose(){for(const b of [...wb,...cb.flatMap(c=>[c.body,...c.wheels.map(w=>w.buffer)]),sb,shb,skyB,sparkB,chipB])gl.deleteBuffer(b.b);gl.deleteTexture(noiseTex);gl.deleteProgram(program);const ext=gl.getExtension('WEBGL_lose_context');if(ext)ext.loseContext()}}
}
const fmt=t=>{const ms=Math.floor(Math.max(0,t)*1000);return Math.floor(ms/60000)+':'+String(Math.floor(ms/1000)%60).padStart(2,'0')+'.'+String(ms%1000).padStart(3,'0')};
let cleanup=null;
function start(index=0,opts={}){if(cleanup)cleanup();const car=specs[index]||specs[0],net=opts.network,replay=opts.replay,home=document.getElementById('home');if(!document.getElementById('cgStyle')){const st=document.createElement('style');st.id='cgStyle';st.textContent=css+'#cgControls #cgNitro{position:absolute;right:max(14px,env(safe-area-inset-right));bottom:calc(max(15px,env(safe-area-inset-bottom)) + clamp(110px,32vmin,177px) + 9px);width:clamp(56px,12vmin,82px);height:clamp(46px,12vmin,68px);background:#895614d9;border-color:#ffd789}#cgNitro svg{width:30px;height:30px}#cgNitro.active{background:#f1b83d;color:#fff}#cgNitro[data-mode="2"]{background:#228ecb}#cgNitro[data-mode="3"]{background:#b33ad4;box-shadow:0 0 20px #e976ff}#cgMeter{position:absolute;left:50%;top:65px;transform:translateX(-50%);width:clamp(112px,34vw,290px);height:12px;background:#081522db;border:1px solid #ffffff85;border-radius:8px;overflow:hidden}#cgMeterFill{height:100%;width:0;background:#ffc94c;transition:width .09s linear}#cgMeter[data-mode="2"] #cgMeterFill{background:#36c8ff}#cgMeter[data-mode="3"] #cgMeterFill{background:#ee55ff}#cgMeter[data-full="true"] #cgMeterFill{background:#df5afa}#cgBlue{position:absolute;top:0;bottom:0;display:none;background:#24aeffb0;border:1px solid #bceeff}#cgLaunch{position:absolute;left:50%;top:55%;transform:translateX(-50%);font-size:14px;text-align:center;font-weight:800;letter-spacing:.04em;text-shadow:0 2px 8px #000}#cgLaunch[hidden]{display:none}#cgLaunch.ready{color:#a7ffc4}#cgRace.boost3{box-shadow:inset 0 0 48px #e65cff88}#cgRace.boost3 #cgHud{box-shadow:inset 0 0 32px #e65cff77}#cgGas.launch-window{box-shadow:0 0 22px #6aff9e;outline:2px solid #a5ffca}@media(orientation:portrait){#cgControls #cgNitro{bottom:calc(max(15px,env(safe-area-inset-bottom)) + clamp(94px,30vw,150px) + 9px)}}@media(max-height:310px) and (orientation:landscape){#cgControls #cgNitro{bottom:calc(max(15px,env(safe-area-inset-bottom)) + 113px);height:44px}#cgMeter{top:50px}}'+'#cgLabels{position:absolute;inset:0;pointer-events:none}#cgLabels span{position:absolute;transform:translate(-50%,-100%);white-space:nowrap;background:#091725c9;color:#fff;padding:3px 7px;border-radius:5px;font-size:12px;font-weight:700;text-shadow:0 1px 2px #000}#cgWatch{position:absolute;left:50%;bottom:14px;transform:translateX(-50%);background:#091725e8;color:#fff;border:1px solid #ffffff55;border-radius:10px;padding:10px;display:flex;gap:8px;align-items:center;z-index:2;font:700 12px Arial}#cgWatch[hidden]{display:none}#cgWatch button{background:#ff8257;color:#14202a;border:0;border-radius:6px;padding:8px;font-weight:700;white-space:nowrap}#cgResult .standing{display:flex;justify-content:space-between;gap:10px;text-align:left;padding:6px;border-bottom:1px solid #ffffff22}#cgResult .standing span{overflow:hidden;text-overflow:ellipsis}#cgPosition{position:absolute;right:12px;top:85px;background:#081522b8;padding:7px 10px;border-radius:8px;font-weight:800}';document.head.appendChild(st)}
 const root=document.createElement('div');root.id='cgRace';root.innerHTML='<canvas id="cgCanvas" aria-label="3D海岸コース"></canvas><div id="cgHud"><div id="cgTop"><button id="cgExit" aria-label="HOMEへ戻る">‹</button><div id="cgStats"><div><small>LAP</small><b id="cgLap">1/2</b></div><div><small>TIME</small><b id="cgTime">0:00.000</b></div></div><canvas id="cgMap" width="164" height="132" aria-label="コースマップ"></canvas></div><div id="cgMeter" role="meter" aria-label="ニトロ" aria-valuemin="0" aria-valuemax="100" aria-valuenow="0"><div id="cgMeterFill"></div><div id="cgBlue"></div></div><div id="cgCount">5</div><div id="cgLaunch" hidden></div><div id="cgDrift" hidden>DRIFT</div><div id="cgTip">← / → · W</div><div id="cgSpeed"><b id="cgKmh">0</b><small>km/h</small></div></div><div id="cgControls"><button id="cgNitro" aria-label="ニトロ"><svg viewBox="0 0 32 32"><path d="M18 2 7 18h9l-2 12 12-17h-9z"/></svg></button><div id="cgPedals"><button id="cgGas" aria-label="アクセル"><svg viewBox="0 0 24 24"><rect x="8" y="3" width="8" height="18" rx="2"/><path d="M10 7h4m-4 4h4m-4 4h4"/></svg></button></div><div id="cgWheel" role="slider" aria-label="ステアリング・ダブルタップで360度スピン" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0" tabindex="0"><svg viewBox="0 0 64 64"><circle cx="32" cy="32" r="27"/><circle cx="32" cy="32" r="8"/><path d="M7 23 25 29M57 23 39 29M32 40V59M23 6h18" stroke-linecap="round"/></svg></div></div><div id="cgLabels"></div><div id="cgPosition" hidden></div><div id="cgWatch" hidden><span id="cgWatchName"></span><button id="cgNext">NEXT</button><button id="cgSkip">SKIP</button></div><div id="cgResult" hidden></div>';
 document.body.appendChild(root);home.inert=true;home.style.visibility='hidden';const el=id=>root.querySelector('#'+id);const canvas=el('cgCanvas'),count=el('cgCount'),result=el('cgResult');let render;
 const input={spin:0,gas:false,brake:false,steer:0,drift:false,nitro:0},keys=new Set(),held={gas:null,wheel:null};let launchArmed=false,wasGas=false,nitroSeq=0;let p=initial(),raf=0,dead=false,phase='count',startAt=performance.now()+5000,last=performance.now(),acc=0,finishTime=0,countSteps=0,localTicks=0,previousPose=null;
 const listeners=[];function on(o,e,fn,options){o.addEventListener(e,fn,options);listeners.push(()=>o.removeEventListener(e,fn,options))}
 const viewport=document.querySelector('meta[name="viewport"]'),originalViewport=viewport?.getAttribute('content');if(viewport)viewport.setAttribute('content','width=device-width,initial-scale=1,minimum-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover');const blockGesture=e=>{if(e.cancelable)e.preventDefault()};for(const ev of ['gesturestart','gesturechange','gestureend','dblclick','contextmenu'])on(root,ev,blockGesture,{passive:false});let lastTap=0;on(root,'touchend',e=>{const now=performance.now();if(e.target.closest?.('#cgControls')&&now-lastTap<350&&e.cancelable)e.preventDefault();lastTap=now},{passive:false});
 function release(){held.gas=held.wheel=null;keys.clear();input.gas=input.brake=input.drift=false;input.steer=0;el('cgNitro').classList.remove('active');el('cgGas').classList.remove('active');el('cgWheel').querySelector('svg').style.transform='';}
 function exit(){if(dead)return;dead=true;if(net)net.leave();if(replay)replay.leave();cancelAnimationFrame(raf);release();for(const f of listeners)f();if(viewport&&originalViewport!==null)viewport.setAttribute('content',originalViewport);if(render)render.dispose();root.remove();home.style.visibility='';home.inert=false;cleanup=null;document.getElementById('soloBtn')?.focus()}
 cleanup=exit;el('cgExit').onclick=exit;
 function outcome(error){phase='done';release();result.hidden=false;root.classList.add('result-open');const bestKey='coastline-solo-v11-'+car.name;let prev=Infinity,best=false;if(!error){try{const old=Number(localStorage.getItem(bestKey));if(old>0)prev=old;best=p.elapsed<prev;if(best)localStorage.setItem(bestKey,String(p.elapsed))}catch{}}
 result.innerHTML=error?'<section><h2>3D描画エラー</h2><p>WebGL対応ブラウザで開いてください。</p><div class="actions"><button id="cgBack">HOME</button></div></section>':'<section><h2>FINISH</h2><strong>'+fmt(p.elapsed)+'</strong><p>'+car.name+' · 2 / 2 LAPS</p><p>'+(best?'NEW BEST':Number.isFinite(prev)?'BEST '+fmt(prev):'LOCAL TIME')+' · 端末内記録</p><p>共通ランキングは未接続</p><div class="actions"><button id="cgAgain">RETRY</button><button id="cgBack">HOME</button></div></section>';el('cgBack').onclick=exit;if(el('cgAgain'))el('cgAgain').onclick=()=>{exit();if(opts.retry)opts.retry();else start(index,opts)};if(!error&&replay){const note=result.querySelector('section p:nth-of-type(3)');note.textContent='共通ランキングへ記録を送信中…';replay.finish().then(r=>{if(!dead){result.querySelector('strong').textContent=fmt(r.ms/1000);note.textContent='サーバー検証済み · ランキング反映完了'}}).catch(e=>{if(!dead)note.textContent='ランキング保存失敗 · '+e.message})}}
 try{render=renderer(canvas,car)}catch(e){if(net)net.leave();if(replay)replay.leave();outcome(true);return}
 let gasPress=-1000,gasTap=-1000;for(const [id,k] of [['cgGas','gas']]){const b=el(id);on(b,'pointerdown',e=>{e.preventDefault();if(held[k]!==null)return;const ts=performance.now();if(ts-gasTap<310){spinRequest();gasTap=-1000;gasPress=-1000}else gasPress=ts;held[k]=e.pointerId;try{b.setPointerCapture(e.pointerId)}catch{};b.classList.add('active')});for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(b,ev,e=>{if(held[k]===e.pointerId){gasTap=ev==='pointerup'&&performance.now()-gasPress<210?performance.now():-1000;held[k]=null;b.classList.remove('active')}})}
 const nitroButton=el('cgNitro');function nitroTap(e){e.preventDefault();if((net&&net.clock()<net.snapshot.startAt)||(!net&&phase!=='race'))return;nitroSeq++;input.nitro=nitroSeq;if(net){net.input={...net.input,nitro:nitroSeq,drift:false};net.tick?.()}}on(nitroButton,'pointerdown',nitroTap);on(nitroButton,'click',e=>{if(e.detail===0)nitroTap(e)});const wheel=el('cgWheel');let originX=0,originY=0,tapAt=0,wheelLastTap=-1000,dragged=false;
 function spinRequest(){
  if(net?net.clock()<net.snapshot.startAt:phase!=='race')return;
  input.spin++;if(net){net.input={...net.input,spin:input.spin};net.tick?.()}
 }
 function wheelMove(e){if(held.wheel!==e.pointerId)return;
 if(Math.hypot(e.clientX-originX,e.clientY-originY)>13)dragged=true;const r=wheel.getBoundingClientRect();input.steer=clamp((e.clientX-originX)/(r.width*.32),-1,1);wheel.setAttribute('aria-valuenow',String(Math.round(input.steer*100)))}
 on(wheel,'pointerdown',e=>{e.preventDefault();if(held.wheel!==null)return;held.wheel=e.pointerId;originX=e.clientX;originY=e.clientY;tapAt=performance.now();dragged=false;try{wheel.setPointerCapture(e.pointerId)}catch{};wheelMove(e)});on(wheel,'pointermove',wheelMove);for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(wheel,ev,e=>{if(held.wheel===e.pointerId){const now=performance.now();
 if(ev==='pointerup'&&!dragged&&now-tapAt<235&&Math.hypot(e.clientX-originX,e.clientY-originY)<14){
  if(now-wheelLastTap<320){spinRequest();wheelLastTap=-1000}else wheelLastTap=now
 }else wheelLastTap=-1000;
 held.wheel=null;input.steer=0;wheel.setAttribute('aria-valuenow','0')}});
 const codes=['Space','ArrowUp','ArrowLeft','ArrowRight','KeyW','KeyA','KeyD','ShiftLeft','ShiftRight','KeyN'];on(window,'keydown',e=>{if(e.code==='Escape'){exit();return}if(codes.includes(e.code)){e.preventDefault();if(!keys.has(e.code)){if(e.code==='Space')spinRequest();if(e.code==='KeyN'||e.code==='ShiftLeft'||e.code==='ShiftRight')nitroTap(e);}keys.add(e.code)}});on(window,'keyup',e=>keys.delete(e.code));on(window,'blur',release);on(document,'visibilitychange',()=>{if(document.hidden)release()});on(canvas,'webglcontextlost',e=>{e.preventDefault();cancelAnimationFrame(raf);if(net)net.leave();if(replay)replay.leave();outcome(true)});
 const map=el('cgMap').getContext('2d'),mapW=164,mapH=132;
 const bounds=points.reduce((b,q)=>[Math.min(b[0],q.x),Math.max(b[1],q.x),Math.min(b[2],q.z),Math.max(b[3],q.z)],[Infinity,-Infinity,Infinity,-Infinity]),mapScale=Math.min((mapW-22)/(bounds[1]-bounds[0]),(mapH-22)/(bounds[3]-bounds[2])),mapXY=q=>[mapW/2+(q.x-(bounds[0]+bounds[1])/2)*mapScale,mapH/2+(q.z-(bounds[2]+bounds[3])/2)*mapScale];
 function drawMap(pose=p,players=[]){if(!map)return;map.clearRect(0,0,mapW,mapH);map.strokeStyle='#d5e4e8';map.lineWidth=5;map.lineJoin='round';map.beginPath();for(let i=0;i<=C.segments;i+=8){const a=mapXY(points[i]);i?map.lineTo(...a):map.moveTo(...a)}map.closePath();map.stroke();
 for(const start of forks){
  map.lineWidth=6;map.strokeStyle='#162530';map.beginPath();map.moveTo(...mapXY(track(start)));map.lineTo(...mapXY(track(start+forkSpan)));map.stroke();
  for(const sign of [-1,1]){map.beginPath();map.lineWidth=2;map.strokeStyle='#e2edf2';for(let j=0;j<=24;j++){const t=track(start+forkSpan*j/24),off=sign*t.split*1.7;const xy=mapXY({x:t.x+t.rx*off,z:t.z+t.rz*off});j?map.lineTo(...xy):map.moveTo(...xy)}map.stroke()}
 }
 for(const [s,o,w,d,h] of [...pads,...ramps]){const t=track(s+d/2),x=o+Math.sign(o)*t.split*1.7,[u,v]=mapXY({x:t.x+t.rx*x,z:t.z+t.rz*x});map.fillStyle=h?'#ff942e':'#00eaff';map.fillRect(u-1.6,v-1.6,3.2,3.2)}
 function dot(q,color,r){if(!q||!Number.isFinite(q.x)||!Number.isFinite(q.z))return;const a=mapXY(q);map.beginPath();map.arc(...a,r,0,TAU);map.fillStyle=color;map.fill();map.strokeStyle='#0b1a26';map.lineWidth=1.5;map.stroke()}for(const q of players)if(!q.self&&!q.dnf)dot(q.pose,q.finished?'#9ba6ad':'#62d8ff',4.4);dot(pose,'#ff8257',5.6);}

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
  const ui=worldResultUI;ui.h.textContent=error?'接続終了':self?.dnf?'DNF':s.mode==='world'?'PLACE '+(self?.place||'—'):'FINISH';ui.time.textContent=self?.ms?fmt(self.ms/1000):'—';ui.note.textContent=error||(!s.done&&s.mode==='world'?'暫定順位 · レースは継続中':'2 LAPS · サーバー記録');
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
 const interp=(a,b,k)=>({...b,spinAngle:a.spinAngle+angle(b.spinAngle-a.spinAngle)*k,height:mix(a.height||0,b.height||0,k),x:mix(a.x,b.x,k),z:mix(a.z,b.z,k),s:mix(a.s,b.s,k),heading:angle(a.heading+angle(b.heading-a.heading)*k),v:mix(a.v,b.v,k)});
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
 el('cgControls').style.display=active||pre?'':'none';count.hidden=actualPhase==='race'&&clock-s.startAt>700||watching||s.done;count.textContent=actualPhase==='intro'?'GRID':actualPhase==='count'?String(Math.max(1,Math.ceil((s.startAt-clock)/1000))):'GO';el('cgPosition').hidden=s.mode!=='world';el('cgPosition').textContent=(self.place||'—')+' / '+s.players.length;wheel.querySelector('svg').style.transform='rotate('+input.steer*100+'deg)';el('cgKmh').textContent=Math.round(Math.abs(pose.v)*3.6);el('cgLap').textContent=Math.max(1,Math.min(2,Math.floor(pose.s/length)+1))+'/2';el('cgTime').textContent=fmt(self.ms?self.ms/1000:Math.max(0,(clock-s.startAt)/1000));updateEffects(pose,actualPhase,clock,s.startAt);
 const others=s.players.filter(q=>q.id!==focus.id&&!q.dnf).map(q=>({...q,pose:q.self?displayOwn:remotes.get(q.id)||q.pose}));const intro=actualPhase==='intro'?clamp((clock-(s.startAt-10000))/5000,0,1):null;drawLabels(render.render(pose,dt,s.mode==='world'?others:[],intro,focus.car,s.mode==='world'?{...focus,pose}:null));drawMap(displayOwn,s.players.map(q=>({...q,pose:q.self?displayOwn:remotes.get(q.id)||q.pose})));if(s.done||self.dnf||self.finished&&(s.mode==='solo'||skipped)){onlineResult(s,self,null);return}raf=requestAnimationFrame(frame)}
 function readInputs(active,pre,clock,start){const gas=held.gas!==null||keys.has('KeyW')||keys.has('ArrowUp');if(net)wasGas=gas;input.gas=(active||pre)&&gas;if(held.wheel===null)input.steer=(keys.has('KeyD')||keys.has('ArrowRight')?1:0)-(keys.has('KeyA')||keys.has('ArrowLeft')?1:0);if(!active)input.steer=0;input.drift=false;input.brake=false;input.nitro=nitroSeq}
 function updateEffects(pose,ph,clock,start){const b=pose.boost||0,n=clamp(pose.nitro||0,0,1),meter=el('cgMeter');meter.dataset.mode=b;meter.dataset.full=String(n>=.999&&b===0);meter.setAttribute('aria-valuenow',String(Math.round(n*100)));el('cgMeterFill').style.width=(n*100)+'%';const blue=el('cgBlue');blue.style.display=b===1?'block':'none';if(b===1){const origin=n+(pose.nitroAge||0)*.13;blue.style.left=(Math.max(0,origin-.90*.13)*100)+'%';blue.style.width=(.55*.13*100)+'%'}nitroButton.dataset.mode=b;nitroButton.classList.toggle('active',b>0);root.classList.toggle('boost3',b===3);root.classList.toggle('spinning',!!pose.spinTicks);const status=el('cgDrift');status.textContent=pose.spinTicks?(pose.air?'AIR 360°':'360° SPIN'):pose.air?'AIRBORNE':pose.padTime>0?'BOOST PAD':b===3?'SHOCKWAVE':b===2?'PERFECT NITRO':b===1?'NITRO':pose.launch>0?'START BOOST':pose.drift?'DRIFT':'';status.hidden=!status.textContent;const l=el('cgLaunch'),left=start-clock,window=ph==='count'&&left<=3200&&left>=1700;l.hidden=ph!=='count';l.textContent=launchArmed?'READY · HOLD':window?'ACCEL NOW':' ';l.classList.toggle('ready',launchArmed);el('cgGas').classList.toggle('launch-window',window||ph==='count'&&launchArmed)}
 function frame(now){if(dead)return;const dt=clamp((now-last)/1000,0,.25);last=now;if(net){onlineFrame(now,dt);return}
 // Solo uses only the local fixed-step simulation. Network acknowledgements never alter p.
 readInputs(phase==='race',phase==='count',now,startAt);
 input.steer=Math.round(input.steer*1000)/1000;
 acc+=dt;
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
 const left=Math.max(0,5000-countSteps*C.step*1000);if(phase==='count')count.textContent=String(Math.max(1,Math.ceil(left/1000)));else if(localTicks>84)count.hidden=true;
 const k=clamp(acc/C.step,0,1),pose=previousPose&&phase==='race'?{...p,x:mix(previousPose.x,p.x,k),z:mix(previousPose.z,p.z,k),s:mix(previousPose.s,p.s,k),heading:angle(previousPose.heading+angle(p.heading-previousPose.heading)*k),v:mix(previousPose.v,p.v,k)}:p;
 wheel.querySelector('svg').style.transform='rotate('+input.steer*100+'deg)';el('cgKmh').textContent=Math.round(Math.abs(pose.v)*3.6);el('cgLap').textContent=Math.max(1,Math.min(2,Math.floor(p.s/length)+1))+'/2';el('cgTime').textContent=fmt(p.elapsed);updateEffects(pose,phase,phase==='count'?startAt-left:now,startAt);render.render(pose,dt);drawMap(pose);if(phase!=='done')raf=requestAnimationFrame(frame)
 }
 startAt=performance.now()+5000;last=performance.now();raf=requestAnimationFrame(frame);
}
window.CoastlineSolo={start};
})();