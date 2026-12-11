(()=>{'use strict';
const C={segments:1024,halfWidth:6.7,laps:2,step:1/120};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v)),mix=(a,b,t)=>a+(b-a)*t;
const wrap=(x,m)=>((x%m)+m)%m;
const angle=x=>Math.atan2(Math.sin(x),Math.cos(x));
const TAU=Math.PI*2;
const points=[];
function shape(t){const r=1+.13*Math.sin(3*t+.7)+.075*Math.cos(5*t)+.035*Math.sin(7*t);return [280*r*Math.cos(t),4*Math.sin(2*t)+2*Math.cos(3*t),245*r*Math.sin(t)]}
let length=0;
for(let i=0;i<=C.segments;i++){const p=shape(i/C.segments*TAU);if(i){const q=points[i-1];length+=Math.hypot(p[0]-q.x,p[2]-q.z)}points.push({x:p[0],y:p[1],z:p[2],s:length})}
function track(s){s=wrap(s,length);let l=0,r=C.segments;while(r-l>1){const m=(l+r)>>1;if(points[m].s<=s)l=m;else r=m}const a=points[l],b=points[r],f=(s-a.s)/(b.s-a.s),t0=shape((l+f-.5)/C.segments*TAU),t1=shape((l+f+.5)/C.segments*TAU),d=Math.hypot(t1[0]-t0[0],t1[2]-t0[2]),tx=(t1[0]-t0[0])/d,tz=(t1[2]-t0[2])/d;return {x:mix(a.x,b.x,f),y:mix(a.y,b.y,f),z:mix(a.z,b.z,f),tx,tz,rx:-tz,rz:tx,heading:Math.atan2(tx,tz)}}
const specs=[{name:'Aero X1',color:[.80,.095,.045],top:54,acc:9.4,grip:1.0},{name:'Storm RS',color:[.035,.40,.72],top:52,acc:10.0,grip:1.12},{name:'Nova GT',color:[.85,.57,.095],top:56,acc:8.9,grip:.94}];
// Independent world-space pose. Track used only for boundary collisions and signed progress.
function initial(){const t=track(0);return {x:t.x,z:t.z,s:0,offset:0,index:0,v:0,heading:t.heading,slip:0,elapsed:0,drift:false,wall:false,finished:false,reverseHold:0,impact:0,contactAge:0}}
function nearest(x,z,idx){let best=null;for(let d=-18;d<=18;d++){const i=wrap(idx+d,C.segments),a=points[i],b=points[i+1],dx=b.x-a.x,dz=b.z-a.z,k=clamp(((x-a.x)*dx+(z-a.z)*dz)/(dx*dx+dz*dz),0,1),px=a.x+dx*k,pz=a.z+dz*k,dist=(x-px)**2+(z-pz)**2;if(!best||dist<best.dist)best={dist,index:i,s:a.s+k*(b.s-a.s)}}const t=track(best.s);return {...best,t,offset:(x-t.x)*t.rx+(z-t.z)*t.rz}}
function physics(p,input,dt,car){if(p.finished)return;
 const steer=clamp(input.steer,-1,1),gas=!!input.gas,brake=!!input.brake;
 p.drift=p.v>12&&Math.abs(steer)>.40&&(brake||Math.abs(steer)>.86);
 if(brake&&!gas&&Math.abs(p.v)<.12)p.reverseHold+=dt;else if(!brake||gas)p.reverseHold=0;
 if(p.v<0||p.reverseHold>.38){p.v=clamp(p.v+(gas?11:brake?-5:3)*dt,-7,car.top);if(!gas&&!brake&&p.v>0)p.v=0}
 else{const accel=gas?car.acc*(1-.65*p.v/car.top):0,drag=.24+.0011*p.v*p.v;p.v=clamp(p.v+(accel-(brake?(p.drift?7.5:15):0)-drag-(p.drift?1.9:0))*dt,0,car.top)}
 const v=Math.abs(p.v),rate=Math.min(1.35,v*.21,(p.drift?26:23)*car.grip/Math.max(5,v));
 p.heading=angle(p.heading-steer*rate*Math.sign(p.v)*dt);
 const slipTarget=p.drift?steer*Math.min(.32,v*.009):0;
 p.slip=mix(p.slip,slipTarget,1-Math.exp(-dt*(p.drift?4:8)));
 const move=p.heading+p.slip,nx=p.x+Math.sin(move)*p.v*dt,nz=p.z+Math.cos(move)*p.v*dt;
 const n=nearest(nx,nz,p.index),limit=C.halfWidth-1.02;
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
const css='#cgRace{position:fixed;inset:0;z-index:20;overflow:hidden;touch-action:none;overscroll-behavior:none;background:radial-gradient(ellipse 22% 4% at 17% 16%,#ffffffe0,transparent 95%),radial-gradient(ellipse 32% 5% at 32% 18%,#ffffffb0,transparent 94%),radial-gradient(ellipse 27% 4% at 80% 24%,#fff9ecaa,transparent 95%),radial-gradient(ellipse at 78% 3%,#fff5d8 0%,#fff2c966 7%,transparent 27%),linear-gradient(#3481b8 0%,#92c9e5 42%,#d8e7e6 67%,#76b6c9 100%);font-family:Arial,Meiryo,sans-serif;color:white;user-select:none;-webkit-user-select:none}#cgRace *{box-sizing:border-box}#cgCanvas{position:absolute;inset:0;width:100%;height:100%;display:block}#cgHud{position:absolute;inset:0;pointer-events:none;padding:max(12px,env(safe-area-inset-top)) max(12px,env(safe-area-inset-right)) max(12px,env(safe-area-inset-bottom)) max(12px,env(safe-area-inset-left))}#cgTop{display:flex;justify-content:space-between;align-items:flex-start;gap:8px}#cgTop button,#cgControls button,#cgResult button{pointer-events:auto;touch-action:none;cursor:pointer;color:#fff;border:1px solid #ffffff66;background:#081522b8;border-radius:12px;font:700 15px Arial,sans-serif}#cgExit{width:40px;height:40px;font-size:22px!important}#cgStats{display:flex;gap:14px;align-items:center;background:#081522b8;padding:8px 14px;border-radius:12px;box-shadow:0 4px 16px #0003}#cgStats small,#cgSpeed small{display:block;font:700 10px Arial,sans-serif;letter-spacing:.12em;color:#c7d6e1}#cgStats b{font-size:21px;font-variant-numeric:tabular-nums;white-space:nowrap}#cgMap{width:82px;height:66px;background:#081522a6;border-radius:12px}#cgSpeed{position:absolute;left:max(12px,env(safe-area-inset-left));top:62px;bottom:auto;transform:none;text-align:center;text-shadow:0 2px 10px #000;background:#081522a6;border:1px solid #ffffff33;border-radius:14px;padding:7px 18px;min-width:95px}#cgSpeed b{font-size:clamp(27px,5vw,46px);font-style:italic;font-variant-numeric:tabular-nums}#cgDrift{position:absolute;left:50%;top:24%;transform:translateX(-50%);color:#ffc56b;font-weight:900;font-style:italic;font-size:23px;text-shadow:0 2px 8px #000}#cgCount{position:absolute;left:50%;top:39%;transform:translate(-50%,-50%);font-size:clamp(78px,20vmin,160px);font-weight:900;font-style:italic;text-shadow:0 6px 32px #0009;color:#fff}#cgControls{position:absolute;inset:0;pointer-events:none}#cgPedals{position:absolute;left:max(14px,env(safe-area-inset-left));bottom:max(15px,env(safe-area-inset-bottom));display:flex;gap:9px;align-items:flex-end}#cgControls button{display:grid;place-content:center;justify-items:center;gap:3px;width:clamp(72px,13vmin,105px);height:clamp(91px,22vmin,138px);font-size:11px;letter-spacing:.04em;border-radius:14px;box-shadow:0 4px 15px #0004}#cgControls button svg{width:42px;height:42px;fill:none;stroke:currentColor;stroke-width:1.7;stroke-linecap:round;stroke-linejoin:round}#cgGas{background:#145b3bc7!important;border-color:#9aecc3!important}#cgBrake{background:#70312ec7!important;border-color:#f6a4a0!important}#cgControls button.active{filter:brightness(1.55)}#cgWheel{position:absolute;right:max(14px,env(safe-area-inset-right));bottom:max(15px,env(safe-area-inset-bottom));width:clamp(110px,32vmin,177px);aspect-ratio:1;border-radius:50%;border:2px solid #ffffff90;background:#07142185;pointer-events:auto;touch-action:none;display:grid;place-items:center;box-shadow:0 4px 20px #0004}#cgWheel svg{width:84%;height:84%;transition:transform .04s linear;stroke:#e8f0f3;fill:none;stroke-width:2.1}#cgResult{position:absolute;inset:0;background:#07121cd9;display:grid;place-items:center;padding:12px;pointer-events:auto}#cgResult[hidden]{display:none}#cgResult section{width:min(100%,370px);max-height:100%;overflow:auto;background:#122431;border:1px solid #ffffff38;border-radius:18px;padding:20px;text-align:center}#cgResult h2{font-size:26px;margin:0 0 8px}#cgResult strong{display:block;font-size:44px;font-style:italic;color:#ff925c}#cgResult p{margin:8px 0;font-size:13px;color:#d4dfe5}#cgResult .actions{display:flex;justify-content:center;gap:8px;margin-top:15px}#cgResult button{padding:10px 18px}#cgResult #cgAgain{background:#ff8058;color:#101820}#cgTip{display:none}@media(orientation:portrait){#cgPedals{flex-direction:column;align-items:flex-start}#cgControls button{width:clamp(66px,17vw,92px);height:clamp(76px,13vh,115px)}#cgWheel{width:clamp(105px,30vw,150px)}#cgSpeed{top:62px;bottom:auto}#cgTip{bottom:90px}#cgMap{width:67px;height:58px}#cgStats{gap:9px;padding:7px 9px}#cgStats b{font-size:17px}}@media(max-height:310px) and (orientation:landscape){#cgStats{padding:4px 8px}#cgStats b{font-size:17px}#cgMap{height:48px;width:60px}#cgControls button{height:76px;width:66px}#cgWheel{width:104px}#cgSpeed{padding:4px 12px}#cgTip{display:none}}';
function renderer(canvas,car){
 const gl=canvas.getContext('webgl',{alpha:true,antialias:true,powerPreference:'high-performance'});if(!gl)throw Error('WebGL unavailable');
 function shader(type,src){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
 const derivatives=!!gl.getExtension('OES_standard_derivatives');
 const program=gl.createProgram();gl.attachShader(program,shader(gl.VERTEX_SHADER,'attribute vec3 aPos;attribute vec3 aCol;uniform mat4 uVP;uniform mat4 uModel;varying vec3 vCol;varying vec3 vWorld;void main(){vec4 w=uModel*vec4(aPos,1.);gl_Position=uVP*w;vCol=aCol;vWorld=w.xyz;}'));
 gl.attachShader(program,shader(gl.FRAGMENT_SHADER,(derivatives?'#extension GL_OES_standard_derivatives : enable\n':'')+'precision mediump float;varying vec3 vCol;varying vec3 vWorld;uniform vec3 uEye;uniform float uTime;float hash(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453);}float noise(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(hash(i),hash(i+vec2(1,0)),f.x),mix(hash(i+vec2(0,1)),hash(i+vec2(1,1)),f.x),f.y);}void main(){vec3 c=vCol;vec2 p=vWorld.xz;float d=length(vWorld-uEye);float detail=1.-smoothstep(70.,260.,d);float n=noise(p*1.7);'+(derivatives?'vec3 N=normalize(cross(dFdx(vWorld),dFdy(vWorld)));vec3 V=normalize(uEye-vWorld);if(dot(N,V)<0.)N=-N;vec3 L=normalize(vec3(-.52,.79,.32));float sun=max(0.,dot(N,L));float spec=pow(max(0.,dot(reflect(-L,N),V)),24.);c*=.76+.31*sun;c+=vec3(.024,.020,.012)*sun;':'')+'if(vCol.b>.5&&vCol.g>.32&&vCol.r<.13){float w=sin(p.x*.24+p.y*.12+uTime*.8)*sin(p.y*.55-p.x*.12-uTime*.7);float rip=noise(p*.16+vec2(uTime*.08,0.));c+=vec3(.045,.09,.105)*(w*.35+rip);float sparkle=pow(max(0.,sin(p.x*1.6+p.y*.7+uTime)*sin(p.y*1.8-p.x*.8)),8.);c+=vec3(.11,.16,.17)*sparkle*detail;c=mix(c,vec3(.47,.70,.77),smoothstep(60.,650.,d)*.43);}else if(c.r<.26&&c.g<.28&&c.b<.30&&abs(c.r-c.g)<.06){c+=(noise(p*11.)-.5)*.045*detail;c+=(n-.5)*.014*detail;c+=(noise(p*.12)-.5)*.012;}else if(c.g>c.r*1.25&&c.g>c.b*1.22){c*=.87+.22*noise(p*.30)+.10*n*detail;}else if(c.r>.55&&c.g>.45&&c.b<.62&&c.r>c.g){c+=(n-.5)*.055*detail;}'+(derivatives?'if(vCol.r>.28&&vCol.g<.6&&vCol.b<.7&&abs(vCol.r-vCol.g)>.12)c+=vec3(.20,.20,.19)*spec;':'')+'float fog=smoothstep(110.,1000.,d);gl_FragColor=vec4(mix(c,vec3(.69,.81,.86),fog*.85),1.);}'));
 gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));gl.useProgram(program);
 const pos=gl.getAttribLocation(program,'aPos'),col=gl.getAttribLocation(program,'aCol'),vp=gl.getUniformLocation(program,'uVP'),model=gl.getUniformLocation(program,'uModel'),eye=gl.getUniformLocation(program,'uEye'),timeUniform=gl.getUniformLocation(program,'uTime');
 const I=new Float32Array([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
 function mesh(){const a=[];return {a,tri(p,q,r,c){for(const v of [p,q,r])a.push(...v,...c)},quad(p,q,r,s,c){this.tri(p,q,r,c);this.tri(p,r,s,c)},box(x,y,z,w,h,d,c){const x1=x+w,y1=y+h,z1=z+d;this.quad([x,y,z],[x1,y,z],[x1,y1,z],[x,y1,z],c.map(v=>v*.73));this.quad([x,y,z1],[x1,y,z1],[x1,y1,z1],[x,y1,z1],c.map(v=>v*.91));this.quad([x,y,z],[x,y,z1],[x,y1,z1],[x,y1,z],c.map(v=>v*.82));this.quad([x1,y,z],[x1,y,z1],[x1,y1,z1],[x1,y1,z],c.map(v=>v*.9));this.quad([x,y1,z],[x1,y1,z],[x1,y1,z1],[x,y1,z1],c)}}}
 function buffer(m){const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(m.a),gl.STATIC_DRAW);return {b,n:m.a.length/6}}
 const world=mesh(),carM=mesh(),smokeM=mesh(),shadowM=mesh();
 function P(t,o,h=0){return [t.x+t.rx*o,t.y+h,t.z+t.rz*o]}
 function strip(a,b,l,r,h,c){world.quad(P(a,l,h),P(a,r,h),P(b,r,h),P(b,l,h),c)}
 // Coast: shallow turquoise water, sand, a resort promenade, rocky headlands and a mountain interior.
 const rand=i=>{const x=Math.sin(i*127.1+74.7)*43758.5453;return x-Math.floor(x)};
 const beachWidth=s=>27+10*Math.sin(s*.009+1)+6*Math.sin(s*.021);
 const waterY=-7.7;
 world.quad([-2100,waterY,-2100],[2100,waterY,-2100],[2100,waterY,2100],[-2100,waterY,2100],[.065,.42,.60]);
 function at(t,o,h,along=0){return [t.x+t.rx*o+t.tx*along,t.y+h,t.z+t.rz*o+t.tz*along]}
 function beach(t,offset,y){const p=P(t,offset);p[1]=y;return p}
 function localBox(t,o,h,along,w,height,d,c){const v=(x,y,z)=>at(t,o+x,h+y,along+z);world.quad(v(-w/2,0,-d/2),v(w/2,0,-d/2),v(w/2,height,-d/2),v(-w/2,height,-d/2),c.map(x=>x*.76));world.quad(v(-w/2,0,d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c.map(x=>x*.91));world.quad(v(-w/2,0,-d/2),v(-w/2,0,d/2),v(-w/2,height,d/2),v(-w/2,height,-d/2),c.map(x=>x*.83));world.quad(v(w/2,0,-d/2),v(w/2,0,d/2),v(w/2,height,d/2),v(w/2,height,-d/2),c.map(x=>x*.94));world.quad(v(-w/2,height,-d/2),v(w/2,height,-d/2),v(w/2,height,d/2),v(-w/2,height,d/2),c)}
 function palm(t,o,h,i){const p=at(t,o,h),height=5.4+rand(i)*2.7,lean=(rand(i+8)-.5)*1.8;for(let j=0;j<7;j++){const a=j*TAU/7,b=(j+1)*TAU/7,r=.22;world.quad([p[0]+Math.cos(a)*r,p[1],p[2]+Math.sin(a)*r],[p[0]+Math.cos(b)*r,p[1],p[2]+Math.sin(b)*r],[p[0]+lean+Math.cos(b)*r*.65,p[1]+height,p[2]+Math.sin(b)*r*.65],[p[0]+lean+Math.cos(a)*r*.65,p[1]+height,p[2]+Math.sin(a)*r*.65],[.35+rand(j)*.10,.24,.14])}for(let j=0;j<9;j++){const k=j*TAU/9+i*.3,dx=Math.cos(k),dz=Math.sin(k),base=[p[0]+lean,p[1]+height,p[2]],l=3+rand(j+i)*1.3,mid=[base[0]+dx*l*.52,base[1]+.7,base[2]+dz*l*.52],tip=[base[0]+dx*l,base[1]-1.05,base[2]+dz*l];for(const sign of [-1,1]){const edge=[mid[0]+dz*.48*sign,mid[1]-.28,mid[2]-dx*.48*sign];world.tri(base,mid,edge,[.12,.38+rand(j)*.09,.17]);world.tri(mid,tip,edge,[.18,.44+rand(j)*.10,.19])}}}
 function villa(t,o,i,hotel){const w=hotel?14:9+rand(i)*3,d=hotel?25:10+rand(i+1)*5,floors=hotel?4:1+(i%2),height=floors*3.1,base=-.35,wall=[.87,.83,.72];localBox(t,o,base,0,w,height,d,wall);localBox(t,o,base+height,0,w+1.0,.35,d+1.0,hotel?[.78,.81,.79]:[.58,.23,.12]);for(let fl=0;fl<floors;fl++){const y=base+fl*3.1+.7;for(let j=0;j<Math.floor(d/3);j++){const along=-d/2+1.6+j*3;localBox(t,o-w/2-.035,y,along,.12,1.55,1.65,[.13,.29,.37]);localBox(t,o+w/2+.035,y,along,.12,1.55,1.65,[.16,.31,.38]);if(hotel){localBox(t,o-w/2-.65,y-.25,along,.95,.18,2.4,[.75,.77,.72]);localBox(t,o-w/2-1.07,y-.05,along,.08,.70,2.4,[.32,.41,.43]);localBox(t,o-w/2-1.08,y+.65,along,.10,.07,2.4,[.80,.81,.77])}else{localBox(t,o-w/2-.10,y-.08,along,.30,.12,1.95,[.92,.88,.77])}}for(let j=0;j<Math.floor(w/3);j++){const x=o-w/2+1.6+j*3;for(const side of [-1,1])localBox(t,x,y,side*(d/2+.035),1.65,1.55,.12,[.14,.28,.36])}}if(hotel){localBox(t,o,base+height+.35,0,5,1.5,6,[.72,.75,.72]);localBox(t,o-w/2-2,base-.02,0,4,.15,d+4,[.65,.63,.56])}else{const roofY=base+height+.35;const l=at(t,o-w/2-.6,roofY,-d/2-.6),r=at(t,o+w/2+.6,roofY,-d/2-.6),l2=at(t,o-w/2-.6,roofY,d/2+.6),r2=at(t,o+w/2+.6,roofY,d/2+.6),ridge1=at(t,o,roofY+1.6,-d/2-.6),ridge2=at(t,o,roofY+1.6,d/2+.6);world.quad(l,l2,ridge2,ridge1,[.55,.24,.15]);world.quad(r,r2,ridge2,ridge1,[.67,.32,.19]);world.tri(l,r,ridge1,wall);world.tri(l2,r2,ridge2,wall)}}
 function umbrella(t,o,y,i){const p=beach(t,o,y),r=1.6;world.box(p[0]-.045,p[1],p[2]-.045,.09,2,.09,[.63,.60,.52]);const color=i%2?[.12,.52,.72]:[.85,.31,.16];for(let j=0;j<8;j++){let a=j*TAU/8,b=(j+1)*TAU/8;world.tri([p[0],p[1]+2.2,p[2]],[p[0]+Math.cos(a)*r,p[1]+1.58,p[2]+Math.sin(a)*r],[p[0]+Math.cos(b)*r,p[1]+1.58,p[2]+Math.sin(b)*r],j%2?color:[.93,.9,.76])}world.box(p[0]+.5,p[1]+.15,p[2]-.45,.65,.12,1.7,[.88,.85,.75])}

 function blob(x,y,z,rx,ry,rz,seed,col){const steps=10;const rings=5;const pos=(j,k)=>{const phi=j*Math.PI/rings,th=k*TAU/steps,rr=.88+.24*rand(seed+j*17+k);return [x+Math.sin(phi)*Math.cos(th)*rx*rr,y+Math.cos(phi)*ry,z+Math.sin(phi)*Math.sin(th)*rz*rr]};for(let j=0;j<rings;j++)for(let k=0;k<steps;k++){const q=k+1;world.quad(pos(j,k),pos(j,q%steps),pos(j+1,q%steps),pos(j+1,k),col.map(v=>v*(.87+.22*rand(seed+j*13+k))))}}
 function shrub(t,o,seed){const p=P(t,o,-.25);const size=.55+rand(seed)*.7;blob(p[0],p[1]+size*.6,p[2],size*1.15,size*.75,size,seed,[.16,.34,.13])}
 function tree(t,o,seed){const p=P(t,o,-.35),h=3.8+rand(seed)*3;world.box(p[0]-.12,p[1],p[2]-.12,.24,h*.73,.24,[.39,.28,.17]);for(let j=0;j<4;j++){const k=j*2.4,rr=j?1.05:0;blob(p[0]+Math.cos(k)*rr,p[1]+h*(.77+j*.06),p[2]+Math.sin(k)*rr,1.65,1.35,1.55,seed+j,[.18,.37,.17])}}
 function shadow(t,o,h,along,w,d){const p=at(t,o,h,along);const cc=[.17,.23,.18];world.quad(at(t,o-w/2,h,along-d/2),at(t,o+w/2,h,along-d/2),at(t,o+w/2+1.4,h,along+d/2+1.2),at(t,o-w/2+1.4,h,along+d/2+1.2),cc)}
 function marina(t,i){const o=-beachWidth(t.s||0)-20;const x=at(t,o,0),y=waterY+.2;world.box(x[0]-2,y,x[2]-10,4,.27,20,[.56,.42,.28]);for(let k=0;k<5;k++)world.box(x[0]-2,y-.8,x[2]-9+k*4,.25,1.6,.25,[.38,.29,.21]);for(let k=0;k<3;k++){const bx=x[0]+5+k*6,bz=x[2]-5+k*3;const z0=bz-3,z1=bz+3;world.quad([bx-1.1,y,z0],[bx+1.1,y,z0],[bx+.08,y,z1],[bx-.08,y,z1],[.94,.94,.87]);world.quad([bx-1.1,y,z0],[bx-.08,y,z1],[bx-.03,y-.53,bz],[bx-.8,y-.42,z0],[.67,.73,.75]);world.quad([bx+1.1,y,z0],[bx+.08,y,z1],[bx+.03,y-.53,bz],[bx+.8,y-.42,z0],[.65,.72,.76]);world.box(bx-.5,y,bz-1.9,1,.43,1.4,[.86,.91,.91]);world.box(bx-.035,y,bz,.07,5,.07,[.7,.72,.71]);world.tri([bx,y+4.8,bz],[bx,y+.55,bz],[bx,y+.55,bz+2.8],[.97,.96,.86])}}
 for(let i=0;i<C.segments;i++){const a=track(points[i].s),b=track(points[i+1].s),s=points[i].s,sb=points[i+1].s,v=(rand(i)-.5)*.015,wa=beachWidth(s),wb=beachWidth(sb);const resort=(s<250||s>length-180)||(s>650&&s<900),cliffs=s>1050&&s<1430;
  world.tri(P(a,25,-.5),P(b,25,-.5),[0,-1,0],[.29,.43,.23]);
  strip(a,b,7.5,25,-.35,[.28+v,.46+v,.21]);
  strip(a,b,-7.5,-10.5,-.30,resort?[.57,.55,.50]:[.30,.46,.23]);
  const shoreA=10.5+wa,shoreB=10.5+wb;
  world.quad(P(a,-10.5,-.30),P(b,-10.5,-.30),beach(b,-shoreB,waterY+.035),beach(a,-shoreA,waterY+.035),cliffs?[.50,.46,.38]:[.80+v,.72+v,.52]);
  world.quad(beach(a,-shoreA+1.9,waterY+.25),beach(b,-shoreB+1.9,waterY+.25),beach(b,-shoreB-.25,waterY+.045),beach(a,-shoreA-.25,waterY+.045),[.69,.66,.50]);
  world.quad(beach(a,-shoreA-.25,waterY+.055),beach(b,-shoreB-.25,waterY+.055),beach(b,-shoreB-2.1,waterY+.055),beach(a,-shoreA-2.1,waterY+.055),[.77,.88,.85]);
  world.quad(beach(a,-shoreA-2.1,waterY+.03),beach(b,-shoreB-2.1,waterY+.03),beach(b,-shoreB-13,waterY+.03),beach(a,-shoreA-13,waterY+.03),[.08,.57,.66]);
  strip(a,b,-7.5,7.5,-.055,[.36,.36,.34]);
  if(cliffs||Math.abs(angle(track(s+12).heading-a.heading))>.22){const curb=Math.floor(s/2.8)%2?[.84,.18,.12]:[.93,.92,.83];strip(a,b,-7.25,-6.78,-.005,curb);strip(a,b,6.78,7.25,-.005,curb)}
  strip(a,b,-C.halfWidth,C.halfWidth,0,[.18+v,.19+v,.205+v]);
  strip(a,b,-6.35,-6.15,.025,[.90,.90,.85]);strip(a,b,6.15,6.35,.025,[.90,.90,.85]);
  if(Math.floor(s/9)%2===0)strip(a,b,-.10,.10,.027,[.91,.70,.23]);
  if(resort){strip(a,b,7.5,10.4,-.12,[.65,.64,.59]);strip(a,b,10.15,10.4,-.09,[.80,.77,.67])}
  // Continuous guard rail with spaced supports.
  const p=P(a,-8.1,.02),q=P(b,-8.1,.02);world.quad([p[0],p[1]+.69,p[2]],[q[0],q[1]+.69,q[2]],[q[0],q[1]+.93,q[2]],[p[0],p[1]+.93,p[2]],[.71,.74,.73]);
  if(i%3===0)world.box(p[0]-.07,p[1],p[2]-.07,.14,.89,.14,[.51,.56,.55]);
  if(i%13===0&&!resort){palm(a,12.5+rand(i)*5,-.30,i);shadow(a,14,-.28,1,2.5,3)}
  if(!resort&&i%9===2){shrub(a,10.2+rand(i)*3,i);shrub(a,19+rand(i)*4,i+11)}
  if(!resort&&i%19===4)tree(a,19+rand(i)*5,i);
  if(resort&&i%8===2){shrub(a,12.4,i);if(i%24===2)tree(a,16,i+5)}
  if(i%23===0&&resort)palm(a,12.1,-.25,i);
  if(resort&&i%7===0){localBox(a,9.5,-.05,0,1.1,.42,.43,[.46,.31,.19]);localBox(a,9.2,.36,0,.12,.45,.46,[.44,.30,.18])}
  if(resort&&i%12===3){localBox(a,10.3,-.10,0,.50,.62,.50,[.34,.36,.37]);localBox(a,10.3,.52,0,.56,.10,.56,[.70,.72,.70])}
  if(i===36||i===450)marina({...a,s},i);
  if(i%16===0&&resort){localBox(a,8.8,-.1,0,.16,6.3,.16,[.30,.33,.34]);localBox(a,7.6,5.9,0,2.5,.18,.42,[.40,.44,.45]);localBox(a,6.5,5.83,0,.48,.12,.65,[.96,.90,.65])}
  if(resort&&i%25===8){const hotel=i%75===8;villa(a,hotel?29:21,i,hotel)}
  if(resort&&i%10===4){const o=-15-rand(i)*4,y=mix(a.y-.30,waterY+.035,(-o-10.5)/wa);umbrella(a,o,y,i)}
  if(cliffs&&i%5===0){const p=P(a,-17,-1.8),size=1.8+rand(i)*2.5;for(let j=0;j<5;j++){const k=j*TAU/5,l=(j+1)*TAU/5;world.tri([p[0]+Math.cos(k)*size,p[1]-1,p[2]+Math.sin(k)*size],[p[0]+Math.cos(l)*size,p[1]-1,p[2]+Math.sin(l)*size],[p[0]+size*.22,p[1]+size*.60,p[2]],[.40+rand(i+j)*.13,.39+rand(i+j)*.08,.34])}}
  if(i%13===0){const k=angle(track(s+8).heading-a.heading);if(Math.abs(k)>.12){const off=k>0?-7.2:7.2;localBox(a,off,.03,0,.10,2.1,.10,[.56,.57,.54]);localBox(a,off,1.45,0,1.0,.65,.12,[.91,.75,.17]);const o=off, h=1.78;world.tri(at(a,o-.27,h,-.068),at(a,o+.24,h+.20,-.068),at(a,o+.24,h-.20,-.068),[.12,.14,.14])}}
 }
 for(let k=0;k<12;k++){const a=track(0),b=track(1.8),l=-6.3+k*1.05,r=l+1.05;strip(a,b,l,r,.04,k%2?[.10,.12,.13]:[.96,.96,.92])}
 // Layered inland hills.
 for(let j=0;j<14;j++){const a=j*TAU/14,rad=64+(j%3)*12,x=Math.cos(a)*rad,z=Math.sin(a)*rad,h=23+(j%5)*9;blob(x,1,z,43+rand(j)*15,h,41+rand(j+3)*13,j+500,[.28,.42,.24])}
 for(let j=0;j<7;j++){const a=1.8+j*.19,x=Math.cos(a)*650,z=Math.sin(a)*650;blob(x,-7.6,z,94,24+rand(j)*43,82,j+700,[.36,.49,.48])}
 // Rounded multi-section body, curved glass, fenders, splitter and detailed rear fascia.
 const c=car.color,dark=[.045,.055,.064],glass=[.10,.19,.24];function faceColor(f){return c.map(x=>Math.min(1,x*f))}
 const isStorm=car.name==='Storm RS',isNova=car.name==='Nova GT',roof=isStorm?1.38:isNova?1.19:1.27;
 const sections=[[-2.15,.80,.43,.66],[-1.95,.98,.47,.78],[-1.42,1.045,.47,.88],[-.82,1.015,.45,.87],[.05,.94,.43,.78],[.86,1.02,.45,.74],[1.40,1.025,.44,.70],[1.92,.92,.42,.51],[2.13,.75,.39,.40]];
 const ring=(q)=>{const [z,w,y,h]=q;return [[-w*.86,y,z],[-w,y+.15,z],[-w*.97,h-.08,z],[-w*.77,h,z],[w*.77,h,z],[w*.97,h-.08,z],[w,y+.15,z],[w*.86,y,z]]};
 for(let i=0;i<sections.length-1;i++){const a=ring(sections[i]),b=ring(sections[i+1]);for(let j=0;j<a.length-1;j++)carM.quad(a[j],a[j+1],b[j+1],b[j],faceColor([.56,.73,.94,1.07,.96,.79,.58][j]))}
 for(const q of [sections[0],sections.at(-1)]){const a=ring(q);for(let j=1;j<a.length-1;j++)carM.tri(a[0],a[j],a[j+1],faceColor(.77))}
 const cab=[[-1.02,.78,.87],[-.53,.68,roof-.07],[-.12,.62,roof],[.25,.60,roof-.015],[.62,.67,roof-.15],[1.16,.76,.71]];
 const glassRing=q=>{const [z,w,h]=q;return [[-w,.79,z],[-w*.89,h-.06,z],[-w*.70,h,z],[w*.70,h,z],[w*.89,h-.06,z],[w,.79,z]]};
 for(let i=0;i<cab.length-1;i++){const a=glassRing(cab[i]),b=glassRing(cab[i+1]);for(let j=0;j<5;j++)carM.quad(a[j],a[j+1],b[j+1],b[j],j===2&&i>0&&i<4?faceColor(1.04):j===1||j===3?[.15,.25,.30]:glass)}
 for(const x of [-1,1]){carM.box(x<0?-.92:.82,.88,.34,.10,.10,.29,faceColor(.82));carM.box(x<0?-.98:.88,.90,.37,.15,.08,.18,dark);carM.quad([x*.94,.53,-.76],[x*.95,.53,.56],[x*.96,.63,.48],[x*.95,.64,-.72],[.06,.07,.08])}
 // Rear diffuser and horizontal LED elements.
 carM.box(-.84,.38,-2.155,1.68,.14,.08,dark);for(const x of [-.58,-.28,0,.28,.58])carM.box(x-.025,.31,-2.19,.05,.18,.16,[.07,.075,.08]);
 for(const x of [-1,1]){const left=x<0?-.78:.24;carM.box(left,.60,-2.16,.54,.061,.04,[.47,.045,.035]);carM.box(left+.035,.618,-2.185,.47,.026,.025,[1,.10,.075]);carM.box(x<0?-.73:.51,.44,-2.195,.22,.08,.05,[.19,.20,.22]);carM.box(x<0?-.70:.54,.45,-2.22,.16,.05,.03,[.045,.045,.05])}
 carM.box(-.17,.515,-2.18,.34,.105,.025,[.77,.79,.75]);carM.box(-.11,.535,-2.20,.22,.017,.01,[.22,.25,.27]);
 if(isNova||isStorm){for(const x of [-.56,.53])carM.box(x,.82,-1.78,.06,.15,.10,dark);carM.box(-.94,.96,-1.98,1.88,.065,.38,faceColor(.87))}
 for(const x of [-1,1]){carM.quad([x*.38,.52,2.02],[x*.74,.51,2.06],[x*.84,.59,1.75],[x*.51,.61,1.80],[.90,.94,.96]);}
 for(const x of [-1,1])for(const z of [-1.28,1.25]){const inner=x*.82,outer=x*1.04;for(let j=0;j<24;j++){const a=j*TAU/24,b=(j+1)*TAU/24;const y0=.38+Math.cos(a)*.37,z0=z+Math.sin(a)*.37,y1=.38+Math.cos(b)*.37,z1=z+Math.sin(b)*.37;carM.quad([inner,y0,z0],[outer,y0,z0],[outer,y1,z1],[inner,y1,z1],dark);carM.tri([outer,.38,z],[outer,y0,z0],[outer,y1,z1],[.25,.27,.29]);carM.tri([outer+x*.003,.38,z],[outer+x*.003,.38+Math.cos(a)*.22,z+Math.sin(a)*.22],[outer+x*.003,.38+Math.cos(b)*.22,z+Math.sin(b)*.22],j%2?[.64,.66,.67]:[.35,.38,.40])}}
 smokeM.quad([-1,0,-1],[1,0,-1],[1,0,1],[-1,0,1],[.66,.70,.70]);
 for(let i=0;i<24;i++){const a=i*TAU/24,b=(i+1)*TAU/24;shadowM.tri([0,0,0],[1.08*Math.cos(a),0,2.16*Math.sin(a)],[1.08*Math.cos(b),0,2.16*Math.sin(b)],[.075,.085,.09])}const wb=buffer(world),cb=buffer(carM),sb=buffer(smokeM),shb=buffer(shadowM);gl.enable(gl.DEPTH_TEST);gl.clearColor(0,0,0,0);
 const norm=v=>{const l=Math.hypot(...v)||1;return v.map(x=>x/l)},cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
 function look(e,t){const z=norm(e.map((x,i)=>x-t[i])),x=norm(cross([0,1,0],z)),y=cross(z,x);return [x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,-dot(x,e),-dot(y,e),-dot(z,e),1]}
 function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++)for(let k=0;k<4;k++)o[i*4+j]+=a[k*4+j]*b[i*4+k];return o}
 function transform(x,y,z,h,scale=1){const s=Math.sin(h),c=Math.cos(h);return new Float32Array([-c*scale,0,s*scale,0,0,scale,0,0,s*scale,0,c*scale,0,x,y,z,1])}
 function draw(b,m){gl.bindBuffer(gl.ARRAY_BUFFER,b.b);gl.enableVertexAttribArray(pos);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,24,0);gl.enableVertexAttribArray(col);gl.vertexAttribPointer(col,3,gl.FLOAT,false,24,12);gl.uniformMatrix4fv(model,false,m);gl.drawArrays(gl.TRIANGLES,0,b.n)}
 let cw=0,ch=0;const particles=[];
 return {render(p,dt){const w=canvas.clientWidth,h=canvas.clientHeight;if(!w||!h)return;const dpr=Math.min(window.devicePixelRatio||1,1.6),ww=Math.round(w*dpr),hh=Math.round(h*dpr);if(cw!==ww||ch!==hh){cw=ww;ch=hh;canvas.width=ww;canvas.height=hh;gl.viewport(0,0,ww,hh)}
 const t=track(p.s),x=p.x,z=p.z,y=t.y;const hcar=p.heading,fx=Math.sin(hcar),fz=Math.cos(hcar);
 const cameraDistance=7.4+Math.abs(p.v)*.035,ex=x-fx*cameraDistance,ez=z-fz*cameraDistance,e=[ex,y+4.2,ez],target=[x+fx*13,y+1.25,z+fz*13];const aspect=w/h,f=1/Math.tan((aspect<1?72:60)*Math.PI/360),near=.2,far=1250;const projection=[f/aspect,0,0,0,0,f,0,0,0,0,(far+near)/(near-far),-1,0,0,2*far*near/(near-far),0];gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.uniformMatrix4fv(vp,false,mul(projection,look(e,target)));gl.uniform3fv(eye,e);gl.uniform1f(timeUniform,performance.now()*.001);draw(wb,I);draw(shb,transform(x,y+.045,z,hcar));draw(cb,transform(x,y+.03,z,hcar));
 if(p.drift&&p.v>14&&dt>0){if(particles.length<28)particles.push({x:x-fx*1.8,y:y+.045,z:z-fz*1.8,age:0})}for(let i=particles.length-1;i>=0;i--){const a=particles[i];a.age+=dt;if(a.age>.45){particles.splice(i,1);continue}draw(sb,transform(a.x,a.y,a.z,t.heading,.23+a.age*.9))}
 },dispose(){for(const b of [wb,cb,sb,shb])gl.deleteBuffer(b.b);gl.deleteProgram(program);const ext=gl.getExtension('WEBGL_lose_context');if(ext)ext.loseContext()}}
}
const fmt=t=>{const ms=Math.floor(Math.max(0,t)*1000);return Math.floor(ms/60000)+':'+String(Math.floor(ms/1000)%60).padStart(2,'0')+'.'+String(ms%1000).padStart(3,'0')};
let cleanup=null;
function start(index=0,opts={}){if(cleanup)cleanup();const car=specs[index]||specs[0],home=document.getElementById('home');if(!document.getElementById('cgStyle')){const st=document.createElement('style');st.id='cgStyle';st.textContent=css;document.head.appendChild(st)}
 const root=document.createElement('div');root.id='cgRace';root.innerHTML='<canvas id="cgCanvas" aria-label="3D海岸コース"></canvas><div id="cgHud"><div id="cgTop"><button id="cgExit" aria-label="HOMEへ戻る">‹</button><div id="cgStats"><div><small>LAP</small><b id="cgLap">1/2</b></div><div><small>TIME</small><b id="cgTime">0:00.000</b></div></div><canvas id="cgMap" width="164" height="132" aria-label="コースマップ"></canvas></div><div id="cgCount">5</div><div id="cgDrift" hidden>DRIFT</div><div id="cgTip">← / → · W / S</div><div id="cgSpeed"><b id="cgKmh">0</b><small>km/h</small></div></div><div id="cgControls"><div id="cgPedals"><button id="cgBrake" aria-label="ブレーキ"><svg viewBox="0 0 24 24"><rect x="8" y="3" width="8" height="18" rx="2"/><path d="M10 7h4m-4 4h4m-4 4h4"/></svg></button><button id="cgGas" aria-label="アクセル"><svg viewBox="0 0 24 24"><rect x="8" y="3" width="8" height="18" rx="2"/><path d="M10 7h4m-4 4h4m-4 4h4"/></svg></button></div><div id="cgWheel" role="slider" aria-label="ステアリング" aria-valuemin="-100" aria-valuemax="100" aria-valuenow="0" tabindex="0"><svg viewBox="0 0 64 64"><circle cx="32" cy="32" r="27"/><circle cx="32" cy="32" r="8"/><path d="M7 23 25 29M57 23 39 29M32 40V59M23 6h18" stroke-linecap="round"/></svg></div></div><div id="cgResult" hidden></div>';
 document.body.appendChild(root);home.inert=true;home.style.visibility='hidden';const el=id=>root.querySelector('#'+id);const canvas=el('cgCanvas'),count=el('cgCount'),result=el('cgResult');let render;
 const input={gas:false,brake:false,steer:0},keys=new Set(),held={gas:null,brake:null,wheel:null};let p=initial(),raf=0,dead=false,phase='count',startAt=performance.now()+5000,last=performance.now(),acc=0,finishTime=0;
 const listeners=[];function on(o,e,fn,options){o.addEventListener(e,fn,options);listeners.push(()=>o.removeEventListener(e,fn,options))}
 function release(){held.gas=held.brake=held.wheel=null;keys.clear();input.gas=input.brake=false;input.steer=0;el('cgGas').classList.remove('active');el('cgBrake').classList.remove('active');el('cgWheel').querySelector('svg').style.transform='';}
 function exit(){if(dead)return;dead=true;cancelAnimationFrame(raf);release();for(const f of listeners)f();if(render)render.dispose();root.remove();home.style.visibility='';home.inert=false;cleanup=null;document.getElementById('soloBtn')?.focus()}
 cleanup=exit;el('cgExit').onclick=exit;
 function outcome(error){phase='done';release();result.hidden=false;const bestKey='coastline-solo-v3-'+car.name;let prev=Infinity,best=false;if(!error){try{const old=Number(localStorage.getItem(bestKey));if(old>0)prev=old;best=p.elapsed<prev;if(best)localStorage.setItem(bestKey,String(p.elapsed))}catch{}}
 result.innerHTML=error?'<section><h2>3D描画エラー</h2><p>WebGL対応ブラウザで開いてください。</p><div class="actions"><button id="cgBack">HOME</button></div></section>':'<section><h2>FINISH</h2><strong>'+fmt(p.elapsed)+'</strong><p>'+car.name+' · 2 / 2 LAPS</p><p>'+(best?'NEW BEST':Number.isFinite(prev)?'BEST '+fmt(prev):'LOCAL TIME')+' · 端末内記録</p><p>共通ランキングは未接続</p><div class="actions"><button id="cgAgain">RETRY</button><button id="cgBack">HOME</button></div></section>';el('cgBack').onclick=exit;if(el('cgAgain'))el('cgAgain').onclick=()=>{exit();start(index,opts)}}
 try{render=renderer(canvas,car)}catch(e){outcome(true);return}
 for(const [id,k] of [['cgGas','gas'],['cgBrake','brake']]){const b=el(id);on(b,'pointerdown',e=>{e.preventDefault();if(held[k]!==null)return;held[k]=e.pointerId;b.setPointerCapture(e.pointerId);b.classList.add('active')});for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(b,ev,e=>{if(held[k]===e.pointerId){held[k]=null;b.classList.remove('active')}})}
 const wheel=el('cgWheel');let originX=0;function wheelMove(e){if(held.wheel!==e.pointerId)return;const r=wheel.getBoundingClientRect();input.steer=clamp((e.clientX-originX)/(r.width*.38),-1,1);wheel.setAttribute('aria-valuenow',String(Math.round(input.steer*100)))}
 on(wheel,'pointerdown',e=>{e.preventDefault();if(held.wheel!==null)return;held.wheel=e.pointerId;originX=e.clientX;wheel.setPointerCapture(e.pointerId);wheelMove(e)});on(wheel,'pointermove',wheelMove);for(const ev of ['pointerup','pointercancel','lostpointercapture'])on(wheel,ev,e=>{if(held.wheel===e.pointerId){held.wheel=null;input.steer=0;wheel.setAttribute('aria-valuenow','0')}});
 const codes=['ArrowUp','ArrowDown','ArrowLeft','ArrowRight','KeyW','KeyS','KeyA','KeyD','Space'];on(window,'keydown',e=>{if(e.code==='Escape'){exit();return}if(codes.includes(e.code)){e.preventDefault();keys.add(e.code)}});on(window,'keyup',e=>keys.delete(e.code));on(window,'blur',release);on(document,'visibilitychange',()=>{if(document.hidden)release()});on(canvas,'webglcontextlost',e=>{e.preventDefault();cancelAnimationFrame(raf);outcome(true)});
 const map=el('cgMap').getContext('2d');function drawMap(){if(!map)return;map.clearRect(0,0,164,132);const scale=.19,xy=q=>[82+q.x*scale,66+q.z*scale];map.strokeStyle='#d5e4e8';map.lineWidth=5;map.lineJoin='round';map.beginPath();for(let i=0;i<=C.segments;i+=8){const a=xy(points[i]);i?map.lineTo(...a):map.moveTo(...a)}map.closePath();map.stroke();const a=xy(p);map.fillStyle='#ff8257';map.beginPath();map.arc(...a,6,0,TAU);map.fill()}
 function frame(now){if(dead)return;const dt=clamp((now-last)/1000,0,.1);last=now;if(phase==='count'&&now>=startAt){phase='race';acc=0;count.textContent='GO'}else if(phase==='count'){count.textContent=String(Math.max(1,Math.ceil((startAt-now)/1000)))}
 if(phase==='race'){if(now-startAt>700)count.hidden=true;input.gas=held.gas!==null||keys.has('KeyW')||keys.has('ArrowUp');input.brake=held.brake!==null||keys.has('KeyS')||keys.has('ArrowDown')||keys.has('Space');if(held.wheel===null)input.steer=(keys.has('KeyD')||keys.has('ArrowRight')?1:0)-(keys.has('KeyA')||keys.has('ArrowLeft')?1:0);acc+=dt;while(acc>=C.step&&!p.finished){physics(p,input,C.step,car);acc-=C.step}if(p.finished){finishTime=now;outcome(false)}}
 wheel.querySelector('svg').style.transform='rotate('+input.steer*100+'deg)';el('cgKmh').textContent=Math.round(Math.abs(p.v)*3.6);el('cgLap').textContent=Math.max(1,Math.min(2,Math.floor(p.s/length)+1))+'/2';el('cgTime').textContent=fmt(p.elapsed);el('cgDrift').hidden=!p.drift;render.render(p,dt);drawMap();if(phase!=='done')raf=requestAnimationFrame(frame)}
 startAt=performance.now()+5000;last=performance.now();raf=requestAnimationFrame(frame);
}
window.CoastlineSolo={start};
})();