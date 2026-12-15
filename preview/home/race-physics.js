
const C={segments:1024,halfWidth:10,laps:2,step:1/120};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),mix=(a,b,t)=>a+(b-a)*t;
const wrap=(x,m)=>((x%m)+m)%m;
const angle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const TAU=Math.PI*2;
const points=[];
function shape(t){const r=1+.13*Math.sin(3*t+.7)+.085*Math.cos(5*t)+.04*Math.sin(7*t)+.01*Math.sin(10*t);return [265*r*Math.cos(t),4*Math.sin(2*t)+2*Math.cos(3*t),235*r*Math.sin(t)]}
let length=0;
for(let i=0;i<=C.segments;i++){const p=shape(i/C.segments*TAU);if(i){const q=points[i-1];length+=Math.hypot(p[0]-q.x,p[2]-q.z)}points.push({x:p[0],y:p[1],z:p[2],s:length})}
function track(s){s=wrap(s,length);let l=0,r=C.segments;while(r-l>1){const m=(l+r)>>1;if(points[m].s<=s)l=m;else r=m}const a=points[l],b=points[r],f=(s-a.s)/(b.s-a.s),t0=shape((l+f-.5)/C.segments*TAU),t1=shape((l+f+.5)/C.segments*TAU),d=Math.hypot(t1[0]-t0[0],t1[2]-t0[2]),tx=(t1[0]-t0[0])/d,tz=(t1[2]-t0[2])/d;return {x:mix(a.x,b.x,f),y:mix(a.y,b.y,f),z:mix(a.z,b.z,f),tx,tz,rx:-tz,rz:tx,heading:Math.atan2(tx,tz)}}
const specs=[{name:'Aero X1',color:[.80,.095,.045],top:54,acc:9.4,grip:1.0,mass:1430},{name:'Storm RS',color:[.035,.40,.72],top:52,acc:10.0,grip:1.12,mass:1580},{name:'Nova GT',color:[.85,.57,.095],top:56,acc:8.9,grip:.94,mass:1370}];
// Independent world-space pose. Track used only for boundary collisions and signed progress.
function initial(){const t=track(0);return {x:t.x,z:t.z,s:0,offset:0,index:0,v:0,heading:t.heading,slip:0,elapsed:0,drift:false,wall:false,finished:false,reverseHold:0,impact:0,contactAge:0,nitro:0,boost:0,nitroSeq:0,nitroAge:0,launch:0,steerMemory:0,driftHold:0,driftIntent:0,yawRate:0,impactYaw:0,impactSeq:0,impactSide:0,impactX:0,impactZ:0,tireSlip:0}}
function nearest(x,z,idx){let best=null;for(let d=-18;d<=18;d++){const i=wrap(idx+d,C.segments),a=points[i],b=points[i+1],dx=b.x-a.x,dz=b.z-a.z,k=clamp(((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz),0,1),px=a.x+dx*k,pz=a.z+dz*k,dist=(x-px)**2+(z-pz)**2;if(!best||dist<best.dist)best={dist,index:i,s:a.s+k*(b.s-a.s)}}const t=track(best.s);return {...best,t,offset:(x-t.x)*t.rx+(z-t.z)*t.rz}}
function physics(p,input,dt,car){if(p.finished)return;
 const steer=clamp(input.steer,-1,1),gas=!!input.gas;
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
 p.drift=p.v>8&&!p.boost&&(!recovering&&(Math.abs(steer)>.16||Math.abs(p.slip)>.10)||Math.abs(p.slip)>.19&&p.drift);
 if(p.drift&&!p.wall)p.nitro=clamp(p.nitro+dt*Math.min(1,Math.abs(p.slip)*2.2+Math.abs(steer)*.35)*Math.min(1,p.v/22)*.25,0,1);
 if(p.boost){p.nitroAge+=dt;p.nitro=Math.max(0,p.nitro-dt*[0,.13,.18,.29][p.boost]);if(p.nitro<=0)p.boost=0}
 const extra=[0,5,9,17][p.boost]+(p.launch>0?13:0),top=car.top*(1+[0,.13,.21,.35][p.boost]);
 p.launch=Math.max(0,p.launch-dt);
 // Release the accelerator to coast; no brake or reverse input. A collision may still rebound.
 if(p.v<0)p.v=Math.min(0,p.v+(gas?11:4)*dt);
 else{const accel=(gas||p.boost?car.acc*Math.max(.15,1-.65*p.v/top):0)+extra,drag=.24+.0011*p.v*p.v+(!gas&&!p.boost?2.2:0),overspeed=Math.max(0,p.v-top)*1.6;p.v=clamp(p.v+(accel-drag-overspeed-(p.drift?1.0+Math.abs(p.slip)*2.2:0))*dt,0,Math.max(top,p.v));}
 const v=Math.abs(p.v),rate=Math.min(p.drift?2.15:1.75,v*.28,(p.drift?48:34)*car.grip/Math.max(5,v));
 const desiredYaw=-steer*rate*Math.sign(p.v);
 p.yawRate=mix(p.yawRate||0,desiredYaw,1-Math.exp(-dt*(p.drift?9:14)));
 p.impactYaw=(p.impactYaw||0)*Math.exp(-dt*(p.drift?2.8:5.5));
 p.heading=angle(p.heading+(p.yawRate+p.impactYaw)*dt);
 const load=clamp(v*Math.abs(p.yawRate)/Math.max(1,car.grip*29),0,1.8);
 const driftTarget=clamp(steer*Math.min(.74,v*.024)*(.55+.45*Math.min(1,load))+p.slip*.17,-.82,.82);
 const slipTarget=p.drift?driftTarget:clamp(steer*load*.035,-.065,.065);
 const recovery=(p.wall||p.contactAge>0?2.1:p.drift?3.6:7.5)*car.grip*(gas?1:1.30);
 p.slip=mix(p.slip,slipTarget,1-Math.exp(-dt*recovery));p.tireSlip=Math.abs(p.slip)*v;
 const move=p.heading+p.slip,nx=p.x+Math.sin(move)*p.v*dt,nz=p.z+Math.cos(move)*p.v*dt;
 const n=nearest(nx,nz,p.index),side=Math.sign(n.offset)||1,ox=n.t.rx*side,oz=n.t.rz*side;
 const forwardX=Math.sin(p.heading),forwardZ=Math.cos(p.heading),rightX=Math.cos(p.heading),rightZ=-Math.sin(p.heading);
 const frontDot=forwardX*ox+forwardZ*oz,rightDot=rightX*ox+rightZ*oz;
 const support=2.10*Math.abs(frontDot)+1.05*Math.abs(rightDot),limit=C.halfWidth-support;
 p.wall=Math.abs(n.offset)>limit;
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
 const old=p.s;p.s+=delta;
 if(p.s>=length*C.laps){p.elapsed+=dt*clamp((length*C.laps-old)/Math.max(.00001,delta),0,1);p.s=length*C.laps;p.finished=true}else p.elapsed+=dt;
}

function setVelocity(p,x,z){const mag=Math.hypot(x,z);if(mag<.06){p.v=0;p.slip=0;return}let h=Math.atan2(x,z),sgn=1;if(Math.abs(angle(h-p.heading))>Math.PI/2){sgn=-1;h=angle(h+Math.PI)}p.v=mag*sgn;p.slip=angle(h-p.heading)}

// Oriented rectangular footprints; normal and friction impulses include mass and angular inertia.
function collide(a,b,carA=specs[0],carB=specs[0]){
 if(a.finished||b.finished)return false;
 const dx=b.x-a.x,dz=b.z-a.z;if(dx*dx+dz*dz>23)return false;
 const axes=p=>[[Math.sin(p.heading),Math.cos(p.heading)],[Math.cos(p.heading),-Math.sin(p.heading)]],A=axes(a),B=axes(b),dot=(x,y)=>x[0]*y[0]+x[1]*y[1],half=[2.10,1.05],radius=(basis,n)=>half[0]*Math.abs(dot(basis[0],n))+half[1]*Math.abs(dot(basis[1],n));
 let overlap=Infinity,n;
 for(const axis of [...A,...B]){const signed=dx*axis[0]+dz*axis[1],penetration=radius(A,axis)+radius(B,axis)-Math.abs(signed);if(penetration<=0)return false;if(penetration<overlap){overlap=penetration;n=axis.map(v=>v*(signed<0?-1:1))}}
 const [nx,nz]=n,ma=carA.mass||1430,mb=carB.mass||1430,ia=1/ma,ib=1/mb,invI=m=>12/(m*(4.2**2+2.1**2)),iA=invI(ma),iB=invI(mb);
 const correction=Math.min(.14,Math.max(0,overlap-.025)*.48)/(ia+ib);
 function separate(p,sign,im){const k=nearest(p.x+nx*correction*sign*im,p.z+nz*correction*sign*im,p.index),lim=C.halfWidth-radius(axes(p),[k.t.rx,k.t.rz])-.03,o=clamp(k.offset,-lim,lim);p.x=k.t.x+k.t.rx*o;p.z=k.t.z+k.t.rz*o;p.offset=o;p.index=k.index;const ds=wrap(k.s-wrap(p.s,length)+length/2,length)-length/2;if(Math.abs(ds)<3)p.s+=ds}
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
