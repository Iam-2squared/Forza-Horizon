// Run with node tests/cape-circuit.mjs from the repository root.
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
const read=f=>readFileSync(new URL('../preview/home/'+f,import.meta.url),'utf8');
const source=read('race-physics.js');
const client=read('solo.js');
assert.equal(client.slice(client.indexOf('const C='),client.indexOf('const css')).trim(),source.slice(source.indexOf('const C='),source.indexOf('function grid')).trim());
const {specs,initial,track,physics,C,angle,clamp,length}=await import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'));
assert(length>3500);
for(const car of specs)for(const side of [-1,1]){
 const p=initial();let jumps=0,boost=0,h=0,walls=0,land=0;
 for(let i=0;i<57600&&!p.finished;i++){
 const L=Math.max(7,p.v*.39),t=track(p.s+L),o=side*(5+t.split),aim=Math.atan2(t.x+t.rx*o-p.x,t.z+t.rz*o-p.z),err=angle(aim-p.heading-p.slip),steer=clamp(-err*2*Math.max(5,p.v)/L/Math.min(1.75,34*car.grip/Math.max(5,p.v)),-1,1);
 const was=p.air,pad=p.onPad;
 physics(p,{steer,gas:p.v<42||Math.abs(angle(track(p.s+55).heading-p.heading))<.41},C.step,car);
 if(!was&&p.air)jumps++;if(!pad&&p.onPad)boost++;if(was&&!p.air)land++;if(p.wall)walls++;h=Math.max(h,p.height)
 }
 assert(p.finished && jumps===6 && boost===6 && land===6 && h>3 && !p.air);
 console.log(car.name,side,p.finished,p.elapsed,p.s,jumps,boost,h,land,walls)
}

// Exercise a ground spin and a spin after leaving the actual first ramp.
// Compare the encoded Solo batches against independent server replay.
const moduleURL=src=>'data:text/javascript;base64,'+Buffer.from(src).toString('base64');
const {CoastlineRace}=await import(moduleURL(read('race-object.js').replace(/^import .*cloudflare:workers';/m,'class DurableObject {}').replace('./race-physics.js',moduleURL(source))));
const network=read('race.js');
const {SoloReplay}=await import(moduleURL('export '+network.slice(network.indexOf('class SoloReplay'),network.indexOf('function lobby')).trim()));
for(const car of specs){
 const room=Object.create(CoastlineRace.prototype);
 let state;
 room.save=x=>state=structuredClone(x);room.load=()=>structuredClone(state);
 const {id}=await room.replay('test','test','soloBegin',{car:car.id},0);
 const queue=new SoloReplay(id);queue.pump=()=>{};
 const p=initial();let spin=0,airSeen=false,groundSeen=false,landed=false;
 for(let i=0;i<1680;i++){
  if(i===780)spin=1;
  if(p.air&&spin===1)spin=2;
  const input={gas:true,spin,steer:0,nitro:0};queue.record(input);
  if(i>=600)physics(p,input,C.step,car);
  if(p.spinTicks&&Math.abs(p.spinAngle)>3){if(p.air)airSeen=true;else groundSeen=true}
  if(airSeen&&!p.air)landed=true;
  if(queue.pending.length){const reply=await room.replay('test','test','soloInput',queue.pending.shift(),(i+1)*1000/120);assert(!reply.error);assert.deepEqual(state.pose,p)}
 }
 assert(groundSeen&&airSeen&&landed&&p.spinAngle===0&&Math.abs(p.nitro-.65)<1e-6);
 const q=initial();q.v=22;q.nitro=.95;
 for(let i=0;i<120;i++)physics(q,{gas:true,spin:i+1,steer:0,nitro:0},C.step,car);
 assert.equal(q.nitro,1);assert.equal(q.spinTicks,0);
 console.log(car.name,'spin and replay OK');
}
