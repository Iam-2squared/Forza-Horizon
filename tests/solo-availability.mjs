// Run with node tests/solo-availability.mjs. Uses only in-process service doubles.
import {readFileSync} from 'node:fs';
import assert from 'node:assert/strict';
import {runInNewContext} from 'node:vm';
const read=name=>readFileSync(new URL('../preview/home/'+name,import.meta.url),'utf8');
const moduleOf=source=>import('data:text/javascript;base64,'+Buffer.from(source).toString('base64'));
const {createHandler}=await import('../preview/home/auth-worker.js');
const {CoastlinePresence}=await moduleOf(read('presence-object.js').replace(/^import .*cloudflare:workers';/m,'class DurableObject { constructor(ctx){this.ctx=ctx} }'));
const app=createHandler('','','','');
const origin='https://coastline-gt-home-preview.yosuke-gw.workers.dev';
const sessionHeaders={origin,cookie:'__Host-coastline_session=gp1_'+'s'.repeat(39)};
const offline=()=>{throw Error('storage unavailable')};
const presence=new CoastlinePresence({get storage(){return offline()}},{});
let attempts=0,verified=true,recording=false;
const env={
 KGS_AUTH:{async fetch(){
  if(verified===null)throw Error('identity unavailable');
  return verified?Response.json({member:{id:'driver-id',name:'Racer'},expiresAt:new Date(Date.now()+60000).toISOString()}):new Response(null,{status:401})
 }},
 KGS_FORZA_INTEGRATION_SECRET:'t'.repeat(32),
 PRESENCE:{getByName:()=>presence},
 RACE:{getByName(){
  attempts++;if(!recording)return offline();
  return {command:async()=>({id:crypto.randomUUID(),ack:0}),ranking:async()=>({players:[]})}
 }}
};
const request=(body,headers=sessionHeaders)=>app.fetch(new Request(origin+'/api/race',{method:'POST',headers:{...headers,'content-type':'application/json'},body:JSON.stringify(body)}),env);
const solo={op:'soloBegin',mode:'solo',car:2,course:12,acceptLocal:true};
assert.equal((await request(solo,{origin})).status,401);
assert.equal((await request(solo,{...sessionHeaders,origin:'https://invalid.test'})).status,403);
assert.equal((await request(solo,{origin,cookie:'__Host-coastline_session='+'s'.repeat(43)})).status,401);
verified=false;assert.equal((await request(solo)).status,401);
verified=null;
const down=await request(solo);
assert.equal(down.status,503);assert.equal((await down.json()).localOnly,undefined);
verified=true;
assert.equal((await request({...solo,car:5})).status,400);
assert.equal((await request({...solo,mode:'world'})).status,400);
assert.equal((await request({...solo,course:0})).status,409);
assert.equal(attempts,0);
const begin=await request(solo);assert.equal(begin.status,200);
assert.deepEqual(await begin.json(),{localOnly:true,reason:'RACE_UNAVAILABLE'});
for(const [input,code] of [[{...solo,acceptLocal:false},'RACE'],[{...solo,op:'join',mode:'world'},'RACE'],[{...solo,op:'ranking'},'RANKING']]){
 const response=await request(input);assert.equal(response.status,503);
 const error=await response.json();assert.equal(error.code,code+'_UNAVAILABLE');assert(!error.message.includes('KGS'));
}
const fetchPresence=async path=>(await app.fetch(new Request(origin+'/api/presence'+path,{headers:sessionHeaders}),env)).json();
const own=await fetchPresence('');assert.deepEqual(own,{count:1,players:[{name:'Racer',self:true}]});
await presence.touch('another-device','driver-id','Racer');
const pub=await fetchPresence('/public');assert.equal(pub.count,1);
assert.match(pub.players[0].name,/^Driver [A-F0-9]{6}$/);
assert(!JSON.stringify(pub).includes('Racer'));
await presence.leave('another-device');assert.equal((await presence.snapshot(true)).count,1);
presence.prune(Date.now()+91000);assert.equal((await presence.snapshot(true)).count,0);
const calls=[],started=[];
const sandbox={window:{CoastlineSolo:{start:(car,opts)=>started.push({car,opts})}},fetch:async(_,init)=>{const input=JSON.parse(init.body);calls.push(input.op);return request(input)}};
runInNewContext(read('race.js'),sandbox);
await sandbox.window.CoastlineRace.open('solo',2,{close(){}});
assert.equal(started[0].car,2);assert(started[0].opts.localOnly);assert.equal(started[0].opts.replay,null);
recording=true;
await started[0].opts.retry();
assert(!started[1].opts.localOnly);assert(started[1].opts.replay.id);
assert.deepEqual(calls,['soloBegin','soloBegin']);
console.log('Verified KGS checks, local Solo, retry with replay, World errors and private presence');
