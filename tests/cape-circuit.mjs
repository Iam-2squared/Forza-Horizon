// Run with node tests/cape-circuit.mjs from the repository root.
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
const read=f=>readFileSync(new URL('../preview/home/'+f,import.meta.url),'utf8');
const source=read('race-physics.js');
const client=read('solo.js');
assert.equal(client.slice(client.indexOf('const C='),client.indexOf('const css')).trim(),source.slice(source.indexOf('const C='),source.indexOf('function grid')).trim());
const {specs,initial,track,physics,C,angle,clamp,length}=await import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'));
assert.equal(C.laps,1);
assert(length>7500 && length<7800);
const route=Array.from({length:1000},(_,i)=>track(length*i/1000));
assert(Math.max(...route.map(t=>t.y))>180 && Math.min(...route.map(t=>t.y))<7);
assert(route.some(t=>Math.hypot(t.x,t.z)<80 && t.y>170));
assert.deepEqual(track(0),track(length));
let lastSign=0,changes=0;
for(let i=0;i<route.length;i++){
 const a=route[i],b=route[(i+1)%route.length],delta=angle(b.heading-a.heading);
 assert(Math.abs(b.y-a.y)<.16*length/route.length);
 assert(Math.abs(delta)<.16);
 if(Math.abs(delta)>.015){if(lastSign && lastSign!==Math.sign(delta))changes++;lastSign=Math.sign(delta)}
}
assert(changes>=12);

for(const car of specs)for(const side of [-1,1]){
 const p=initial();let jumps=0,boost=0,h=0,walls=0,land=0;
 for(let i=0;i<57600&&!p.finished;i++){
 const L=Math.max(7,p.v*.39),t=track(p.s+L),o=side*(5+t.split),aim=Math.atan2(t.x+t.rx*o-p.x,t.z+t.rz*o-p.z),err=angle(aim-p.heading-p.slip),steer=clamp(-err*2*Math.max(5,p.v)/L/Math.min(1.75,34*car.grip/Math.max(5,p.v)),-1,1);
 const was=p.air,pad=p.onPad;
 physics(p,{steer,gas:p.v<42||Math.abs(angle(track(p.s+55).heading-p.heading))<.41},C.step,car);
 if(!was&&p.air)jumps++;if(!pad&&p.onPad)boost++;if(was&&!p.air)land++;if(p.wall)walls++;h=Math.max(h,p.height)
 }
 assert(p.finished && p.s===length && jumps===4 && boost===3 && land===jumps && h>3 && !p.air);
 console.log(car.name,side,p.finished,p.elapsed,p.s,jumps,boost,h,land,walls)
}

// Use real approach speeds and offsets. No synthetic airtime or forced roll angles.
function approach(s,offset,v){
 const t=track(s);
 return {...initial(),s,offset,v,index:Math.floor(s*C.segments/length),
  x:t.x+t.rx*offset,z:t.z+t.rz*offset,heading:t.heading};
}
function fly(car,s,offset,v,spins=0,steer=0){
 const p=approach(s,offset,v);
 let air=0,peak=0,bank=0,walls=0;
 for(let i=0;i<500;i++){
  if(p.air)air++;
  const spin=spins&&air>=3?(air>=36?spins:1):0;
  physics(p,{steer:air>=5&&air<30?steer:0,gas:v>18,spin},C.step,car);
  if(p.onRamp)bank=p.rollAngle;
  if(Math.abs(p.rollAngle)>Math.abs(peak))peak=p.rollAngle;
  if(p.wall)walls++;
  assert(Number.isFinite(p.heading+p.rollAngle+p.spinAngle+p.height+p.slip));
  assert(p.height>=0 && p.nitro>=0 && p.nitro<=1);
  if(air&&!p.air)break;
 }
 assert(air&&!p.air&&!p.onRamp&&p.height===0&&p.rollAngle===0&&p.vy===0);
 return {p,peak,bank,walls};
}
for(const car of specs){
 const center=fly(car,120,0,45);
 assert.equal(center.peak,0);assert.equal(center.p.nitro,0);
 const slow=fly(car,139,6,13);
 assert.equal(slow.p.rollCount,0);assert.equal(slow.p.nitro,0);
 for(const [s,side] of [[120,1],[2189,-1],[4898,1],[5996,-1]]){
  const {p,bank,peak,walls}=fly(car,s,6*side,43,1);
  assert(side*bank>.29 && side*peak>6.15 && side*peak<6.29);
  assert.equal(p.rollCount,1);assert.equal(p.airSpins,1);assert.equal(p.combo,true);
  assert(Math.abs(p.nitro-.78)<1e-6);assert.equal(walls,0);
 }
 const outer=fly(car,120,8.6,43,1);
 assert.equal(outer.walls,0);assert(Math.abs(outer.p.nitro-.78)<1e-6);
 const double=fly(car,120,6.7,65,2);
 assert(double.peak>12.4 && double.p.rollCount===2 && double.p.airSpins===2);
 assert.equal(double.p.nitro,1);assert.equal(double.p.spinQueued,false);
 for(const side of [-1,1]){
  const {p,walls}=fly(car,120,0,44,1,.8*side);
  assert.equal(walls,0);assert.equal(p.spinAngle,0);
  assert(side*p.offset>1 && side*angle(p.heading-track(p.s).heading)<-.25);
  const q=approach(12,0,37);
  for(let k=0;k<115;k++)physics(q,{gas:true,spin:1,steer:k>3&&k<23?side*.6:0},C.step,car);
  assert(!q.air&&!q.wall&&q.spinAngle===0&&q.spinTicks===0);
  assert(side*q.offset>.55 && side*angle(q.heading-track(q.s).heading)<-.1);
  const old=q.offset;
  for(let k=0;k<9;k++)physics(q,{gas:true,steer:0,spin:1},C.step,car);
  assert(side*(q.offset-old)>.2);
 }
 console.log(car.name,'straight, slow, banked, double roll, buffered 360s and directed exits OK');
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

// Complete one race through the same compressed input channel used by Solo.
{
 const room=Object.create(CoastlineRace.prototype);
 let state,record;
 room.save=x=>state=structuredClone(x);room.load=()=>structuredClone(state);
 room.env={RACE:{getByName(key){
  assert.equal(key,'leaderboard-caldera-v1');
  return {best:(...args)=>{assert(!record);record=args}}
 }}};
 const {id}=await room.replay('test','test','soloBegin',{car:0},0);
 const queue=new SoloReplay(id);queue.pump=()=>{};
 const p=initial(),car=specs[0];let i=0;
 while(!p.finished&&i<58200){
  const L=Math.max(7,p.v*.39),t=track(p.s+L),o=5+t.split;
  const err=angle(Math.atan2(t.x+t.rx*o-p.x,t.z+t.rz*o-p.z)-p.heading-p.slip);
  const steer=clamp(-err*2*Math.max(5,p.v)/L/Math.min(1.75,34*car.grip/Math.max(5,p.v)),-1,1);
  const input={gas:i>=600&&(p.v<42||Math.abs(angle(track(p.s+55).heading-p.heading))<.41),steer:Math.round(steer*1000)/1000,nitro:0};
  queue.record(input);if(i>=600)physics(p,input,C.step,car);i++;
  if(p.finished)queue.flush();
  while(queue.pending.length){
   const r=await room.replay('test','test','soloInput',queue.pending.shift(),i*1000/120);
   assert(!r.error);assert.deepEqual(state.pose,p);assert.equal(!!r.done,p.finished);
  }
 }
 assert(p.finished);assert.equal(p.s,length);
 assert.deepEqual(record,['test','test',Math.round(p.elapsed*1000),0,'solo']);
 console.log('Caldera GP full lap + replay and ranking OK')
}

// Two drivers see the same grid lights and the other driver's throttle.
// The camera has its own interval. Five seconds on the grid always follow it.
{
 const room=Object.create(CoastlineRace.prototype);
 let state,now=100;
 const realTime=Date.now;
 room.load=()=>structuredClone(state);
 room.save=value=>{state=structuredClone(value)};
 const send=(member,cmd,data={})=>room.runCommand(member,member,cmd,{mode:'world',id:state?.id,steer:0,...data});
 try{
  Date.now=()=>now;
  await send('one','join',{car:0});await send('two','join',{car:4});
  await send('one','ready',{ready:true});
  const lobby=await send('two','ready',{ready:true});
  now=lobby.deadline;
  const intro=await send('one','tick',{gas:true});
  assert.equal(intro.phase,'intro');
  assert(intro.players.every(p=>!p.gridGas));
  now=intro.startAt-5001;
  assert.equal((await send('two','tick',{gas:false})).phase,'intro');
  now++;
  const grid=await send('one','tick',{gas:false});
  assert.equal(grid.phase,'count');
  assert.equal(grid.startAt-now,5000);
  now+=2200;
  await send('one','tick',{gas:true});
  const rival=(await send('two','tick',{gas:false})).players.find(p=>!p.self);
  assert(rival.gridGas&&rival.launchArmed&&rival.pose.v===0);
  now+=100;
  const released=(await send('one','tick',{gas:false})).players.find(p=>p.self);
  assert(!released.gridGas&&!released.launchArmed);
  now+=300;
  await send('one','tick',{gas:true});
  now=grid.startAt-1;
  const waiting=await send('one','tick',{gas:true});
  assert.equal(waiting.phase,'count');
  assert(waiting.players.every(p=>p.pose.v===0));
  now++;
  const start=await send('one','tick',{gas:true});
  assert.equal(start.phase,'race');
  assert(!start.players.some(p=>p.gridGas));
  assert.equal(start.players.find(p=>p.self).pose.launch,1.8);
  assert.equal(start.players.find(p=>!p.self).pose.launch,0);
  console.log('World fly-in, five-second countdown, throttle release and launch OK')
  // A second driver sees the same roll and mixed trick reward in the room snapshots.
  state.players.find(p=>p.member==='one').pose=approach(120,6,43);
  state.players.find(p=>p.member==='two').pose=approach(120,-5,43);
  let seen=false,spin=0,finish;
  for(let i=0;i<50;i++){
   now+=50;
   const own=(await send('one','tick',{gas:true,spin,nitro:0})).players.find(p=>p.self).pose;
   const remote=(await send('two','tick',{gas:true,spin:0,nitro:0})).players.find(p=>!p.self).pose;
   assert.deepEqual(own,remote);
   if(own.air)spin=1;
   if(own.air&&own.rollAngle>2&&own.spinTicks)seen=true;
   if(seen&&!own.air){finish=own;break;}
  }
  assert(seen&&finish?.combo&&finish.airSpins===1&&finish.rollCount===1);
  assert(Math.abs(finish.nitro-.78)<1e-6);
  console.log('World mixed tricks and observer snapshots OK');
 }finally{Date.now=realTime}
}
