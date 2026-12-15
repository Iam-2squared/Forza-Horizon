
const C={segments:1024,halfWidth:10,laps:2,step:1/120};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),mix=(a,b,t)=>a+(b-a)*t;
const wrap=(x,m)=>((x%m)+m)%m;
const angle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const TAU=Math.PI*2;
const points=[];
function shape(t){const r=1+.13*Math.sin(3*t+.7)+.085*Math.cos(5*t)+.04*Math.sin(7*t)+.01*Math.sin(10*t);return [265*r*Math.cos(t),4*Math.sin(2*t)+2*Math.cos(3*t),235*r*Math.sin(t)]}
let length=0;
for(let i=0;i<=C.segments;i++){const p=shape(i/C.segments*TAU);if(i){const q=points[i-1];length+=Math.hypot(p[0]-q.x,p[2]-q.z)}points.push({x:p[0],y:p[1],z:p[2],s:length})}
function baseTrack(s){s=wrap(s,length);let l=0,r=C.segments;while(r-l>1){const m=(l+r)>>1;if(points[m].s<=s)l=m;else r=m}const a=points[l],b=points[r],f=(s-a.s)/(b.s-a.s),t0=shape((l+f-.5)/C.segments*TAU),t1=shape((l+f+.5)/C.segments*TAU),d=Math.hypot(t1[0]-t0[0],t1[2]-t0[2]),tx=(t1[0]-t0[0])/d,tz=(t1[2]-t0[2])/d;return {x:mix(a.x,b.x,f),y:mix(a.y,b.y,f),z:mix(a.z,b.z,f),tx,tz,rx:-tz,rz:tx,heading:Math.atan2(tx,tz)}}
const BRANCH={start:440,end:1120,width:7,choose:52,merge:90};
const FEATURES={caveStart:1390,caveEnd:1525,falls:815};
const ease=x=>{x=clamp(x,0,1);return x*x*(3-2*x)};
function profile(s){s=wrap(s,length);const ridge=ease((s-(BRANCH.start-125))/125)*ease(((BRANCH.end+125)-s)/125),valley=ease((s-(BRANCH.start+65))/145)*ease(((BRANCH.end-65)-s)/145);return {ridge,valley}}
function mainTrack(s){const t=baseTrack(s),h=profile(s);return {...t,y:t.y+12*h.ridge-12*h.valley}}
function branchCenter(s){const t=baseTrack(s),u=clamp((wrap(s,length)-BRANCH.start)/(BRANCH.end-BRANCH.start),0,1),env=ease(u/.10)*ease((1-u)/.10),o=30*Math.sin(TAU*u)*env;return {x:t.x+t.rx*o,z:t.z+t.rz*o,y:t.y+12*profile(s).ridge+2.8*Math.sin(Math.PI*u)**2,env,o}}
const branchPoints=points.map(p=>{const b=branchCenter(p.s===length?0:p.s);return {...b,s:p.s}});
function track(s,route=0){if(!route)return mainTrack(s);const p=branchCenter(s),a=branchCenter(s-.4),b=branchCenter(s+.4),d=Math.hypot(b.x-a.x,b.z-a.z)||1,tx=(b.x-a.x)/d,tz=(b.z-a.z)/d;return {...p,tx,tz,rx:-tz,rz:tx,heading:Math.atan2(tx,tz)}}
function roadWidth(t,route){return route?mix(C.halfWidth,BRANCH.width,Math.min(1,t.env)):C.halfWidth}
const specs=[{name:'Aero X1',color:[.80,.095,.045],top:54,acc:9.4,grip:1.0},{name:'Storm RS',color:[.035,.40,.72],top:52,acc:10.0,grip:1.12},{name:'Nova GT',color:[.85,.57,.095],top:56,acc:8.9,grip:.94}];
// Independent world-space pose. Track used only for boundary collisions and signed progress.
function initial(){const t=track(0);return {x:t.x,z:t.z,s:0,offset:0,index:0,v:0,heading:t.heading,slip:0,elapsed:0,drift:false,wall:false,finished:false,reverseHold:0,impact:0,contactAge:0,nitro:0,boost:0,nitroSeq:0,nitroAge:0,launch:0,steerMemory:0,driftHold:0,route:0,choice:0}}
function nearest(x,z,idx,route=0){const samples=route?branchPoints:points;let best=null;for(let d=-18;d<=18;d++){const i=wrap(idx+d,C.segments),a=samples[i],b=samples[i+1],dx=b.x-a.x,dz=b.z-a.z,k=clamp(((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz),0,1),px=a.x+dx*k,pz=a.z+dz*k,dist=(x-px)**2+(z-pz)**2;if(!best||dist<best.dist)best={dist,index:i,s:a.s+k*(b.s-a.s)}}const t=track(best.s,route);return {...best,t,offset:(x-t.x)*t.rx+(z-t.z)*t.rz}}
function physics(p,input,dt,car){if(p.finished)return;
 const steer=clamp(input.steer,-1,1),gas=!!input.gas;
 const seq=Math.max(p.nitroSeq,Math.min(p.nitroSeq+2,Number.isInteger(input.nitro)?input.nitro:p.nitroSeq));
 for(let k=p.nitroSeq;k<seq;k++){if(p.boost===0&&p.nitro>=.05){p.boost=1;p.nitroAge=0}else if(p.boost===1){if(p.nitro>=.90&&p.nitroAge<=.40)p.boost=3;else if(p.nitroAge>=.35&&p.nitroAge<=.90)p.boost=2;else p.boost=1}}
 p.nitroSeq=seq;
 // Detect a fast steering change against a short, deterministic steering history.
 const memory=p.steerMemory||0,turn=Math.abs(steer-memory);
 p.steerMemory=mix(memory,steer,1-Math.exp(-dt*8));
 p.driftHold=Math.max(0,(p.driftHold||0)-dt);
 if(p.v>11&&Math.abs(steer)>.42&&turn>.33){p.boost=0;p.nitroAge=0;p.driftHold=.85;}
 if(p.v<8||p.boost)p.driftHold=0;
 p.drift=p.driftHold>0&&(Math.abs(steer)>.16||Math.abs(p.slip)>.10);
 if(p.drift&&!p.wall)p.nitro=clamp(p.nitro+dt*Math.abs(steer)*Math.min(1,p.v/22)*.22,0,1);
 if(p.boost){p.nitroAge+=dt;p.nitro=Math.max(0,p.nitro-dt*[0,.13,.18,.29][p.boost]);if(p.nitro<=0)p.boost=0}
 const extra=[0,5,9,17][p.boost]+(p.launch>0?13:0),top=car.top*(1+[0,.13,.21,.35][p.boost]);
 p.launch=Math.max(0,p.launch-dt);
 // Release the accelerator to coast; no brake or reverse input. A collision may still rebound.
 if(p.v<0)p.v=Math.min(0,p.v+(gas?11:4)*dt);
 else{const accel=(gas||p.boost?car.acc*Math.max(.15,1-.65*p.v/top):0)+extra,drag=.24+.0011*p.v*p.v+(!gas&&!p.boost?2.2:0),overspeed=Math.max(0,p.v-top)*1.6;p.v=clamp(p.v+(accel-drag-overspeed-(p.drift?1.5:0))*dt,0,Math.max(top,p.v));}
 const v=Math.abs(p.v),rate=Math.min(p.drift?2.15:1.75,v*.28,(p.drift?48:34)*car.grip/Math.max(5,v));
 p.heading=angle(p.heading-steer*rate*Math.sign(p.v)*dt);
 const slipTarget=p.drift?clamp(steer*Math.min(.72,v*.025)+p.slip*.22,-.82,.82):0;
 p.slip=mix(p.slip,slipTarget,1-Math.exp(-dt*(p.drift?3.8:6.5)));
 const move=p.heading+p.slip,nx=p.x+Math.sin(move)*p.v*dt,nz=p.z+Math.cos(move)*p.v*dt;
 const local=wrap(p.s,length);
 if(local<BRANCH.start-12||local>BRANCH.end+12){p.route=0;p.choice=0}
 // Wide shared junction: choose the left lanes, commit only once, then stay on that deck.
 if(local>=BRANCH.start&&local<=BRANCH.start+BRANCH.choose&&!p.choice){
   const lower=nearest(nx,nz,p.index,0),upper=nearest(nx,nz,p.index,1),threshold=Math.max(2.1,Math.abs(upper.t.o)*.43);
   if(lower.offset>threshold&&Math.abs(upper.offset)<roadWidth(upper.t,1)-.8){p.route=1;p.choice=1}
 }
 if(local>BRANCH.start+BRANCH.choose)p.choice=1;
 if(p.route&&local>=BRANCH.end-1)p.route=0;
 const n=nearest(nx,nz,p.index,p.route),limit=roadWidth(n.t,p.route)-1.02;
 p.wall=Math.abs(n.offset)>limit;
 p.contactAge=Math.max(0,p.contactAge-dt);p.impact=Math.max(0,p.impact-dt*3.5);
 if(p.wall){
   const side=Math.sign(n.offset),ox=n.t.rx*side,oz=n.t.rz*side;
   const vx=Math.sin(move)*p.v,vz=Math.cos(move)*p.v;
   const normal=Math.max(0,vx*ox+vz*oz),severity=clamp(normal/Math.max(1,v),0,1);
   // Retain tangential momentum. Only the outward normal component is reflected.
   const fresh=p.contactAge<=0,friction=fresh?1-.045-.10*severity:Math.exp(-.48*dt);
   const bounce=fresh?.24:.07;
   const ux=(vx-normal*ox)*friction-normal*ox*bounce,uz=(vz-normal*oz)*friction-normal*oz*bounce;
   const speed=Math.hypot(ux,uz);
   const o=side*(limit-.035);p.x=n.t.x+n.t.rx*o;p.z=n.t.z+n.t.rz*o;p.offset=o;
   if(normal>.2&&fresh){p.impact=clamp(normal/25,0,1);p.contactAge=.15}
   if(speed>.08){
     let out= Math.atan2(ux,uz),sign=p.v<0?-1:1;
     if(sign<0)out=angle(out+Math.PI);
     let err=angle(out-p.heading);
     // A head-on hit can rebound backwards; a glancing hit rotates the body slightly.
     if(Math.abs(err)>Math.PI*.5){sign=-sign;out=angle(out+Math.PI);err=angle(out-p.heading)}
     const yawKick=clamp(err*(fresh?.32:.08),fresh?-.25:-.025,fresh?.25:.025);
     p.heading=angle(p.heading+yawKick);p.slip=angle(out-p.heading);p.v=speed*sign;
   }else{p.v=0;p.slip=0}
 }else{p.x=nx;p.z=nz;p.offset=n.offset}
 p.index=n.index;
 let delta=wrap(n.s-wrap(p.s,length)+length/2,length)-length/2;
 if(Math.abs(delta)>Math.max(2,v*dt*3))delta=0;
 const old=p.s;p.s+=delta;
 if(p.s>=length*C.laps){p.elapsed+=dt*clamp((length*C.laps-old)/Math.max(.00001,delta),0,1);p.s=length*C.laps;p.finished=true}else p.elapsed+=dt;
}

function grid(index){const s=-Math.floor(index/4)*7.5-(index%4)*.55,t=track(s),o=[-7.5,-2.5,2.5,7.5][index%4];const n=nearest(t.x+t.rx*o,t.z+t.rz*o,index===0?0:C.segments-1-Math.floor(index/4)*5);return {...initial(),s,x:t.x+t.rx*o,z:t.z+t.rz*o,offset:o,index:n.index,heading:t.heading}}
function collide(a,b){if(a.finished||b.finished||Math.abs(track(a.s,a.route).y-track(b.s,b.route).y)>2.0)return false;const dx=b.x-a.x,dz=b.z-a.z,d=Math.hypot(dx,dz);if(d>=2.45)return false;const nx=d>1e-5?dx/d:1,nz=d>1e-5?dz/d:0;const va=[Math.sin(a.heading+a.slip)*a.v,Math.cos(a.heading+a.slip)*a.v],vb=[Math.sin(b.heading+b.slip)*b.v,Math.cos(b.heading+b.slip)*b.v];const closing=(va[0]-vb[0])*nx+(va[1]-vb[1])*nz;
 const push=(2.45-d)*.5;function separate(p,sign){const n=nearest(p.x+nx*push*sign,p.z+nz*push*sign,p.index,p.route),lim=roadWidth(n.t,p.route)-1.04,o=clamp(n.offset,-lim,lim);p.x=n.t.x+n.t.rx*o;p.z=n.t.z+n.t.rz*o;p.offset=o;p.index=n.index;const delta=wrap(n.s-wrap(p.s,length)+length/2,length)-length/2;if(Math.abs(delta)<3)p.s+=delta}
 separate(a,-1);separate(b,1);if(closing<=0)return true;const j=closing*.57;
 function impulse(p,v,sign){const x=v[0]+sign*j*nx,z=v[1]+sign*j*nz,mag=Math.hypot(x,z);let h=Math.atan2(x,z),sgn=1;if(Math.abs(angle(h-p.heading))>Math.PI/2){sgn=-1;h=angle(h+Math.PI)}p.heading=angle(p.heading+clamp(angle(h-p.heading)*.18,-.16,.16));p.slip=angle(h-p.heading);p.v=mag*sgn;p.impact=clamp(closing/22,0,1)}
 impulse(a,va,-1);impulse(b,vb,1);return true;
}
export {C,length,track,points,BRANCH,FEATURES,branchPoints,roadWidth,specs,initial,physics,grid,collide,angle,clamp};
