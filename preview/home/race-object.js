import { DurableObject } from 'cloudflare:workers';
import {C,length,specs,initial,physics,grid,collide,clamp} from './race-physics.js';
const neutral={gas:false,brake:false,steer:0,drift:false,nitro:0};
const MAX=8,WAIT=5000,INTRO=5000,COUNT=5000,MAX_RACE=480000;
export class CoastlineRace extends DurableObject {
 constructor(ctx,env){super(ctx,env);this.sql=ctx.storage.sql;this.sql.exec('CREATE TABLE IF NOT EXISTS state (id INTEGER PRIMARY KEY, body TEXT NOT NULL)');this.sql.exec('CREATE TABLE IF NOT EXISTS best (member TEXT PRIMARY KEY, name TEXT NOT NULL, ms INTEGER NOT NULL, car INTEGER NOT NULL, mode TEXT NOT NULL)');}
 load(){const row=this.sql.exec('SELECT body FROM state WHERE id=1').toArray()[0];return row?JSON.parse(row.body):null}
 save(s){this.sql.exec('INSERT INTO state VALUES(1,?) ON CONFLICT(id) DO UPDATE SET body=excluded.body',JSON.stringify(s))}
 async best(member,name,ms,car,mode){if(!Number.isInteger(ms)||ms<35000||ms>MAX_RACE||!specs[car])return;this.sql.exec('INSERT INTO best VALUES(?,?,?,?,?) ON CONFLICT(member) DO UPDATE SET name=excluded.name,ms=MIN(best.ms,excluded.ms),car=CASE WHEN excluded.ms<best.ms THEN excluded.car ELSE best.car END,mode=CASE WHEN excluded.ms<best.ms THEN excluded.mode ELSE best.mode END',member,name,ms,car,mode);}
 async ranking(member){const rows=this.sql.exec('SELECT member,name,ms,car,mode FROM best ORDER BY ms,member LIMIT 200').toArray();return {players:rows.map((x,i)=>({rank:i+1,name:x.name,ms:x.ms,car:specs[x.car].name,mode:x.mode,self:x.member===member}))}}
 make(mode,now){return {mode,id:crypto.randomUUID(),phase:'waiting',players:[],deadline:0,startAt:0,last:now,created:now}}
 find(s,member){return s.players.find(p=>p.member===member)}
 view(s,member,now){const ordered=s.players.filter(x=>!x.dnf).slice().sort((a,b)=>a.finishAt&&b.finishAt?a.finishAt-b.finishAt:a.finishAt?-1:b.finishAt?1:b.pose.s-a.pose.s||a.order-b.order);return {id:s.id,mode:s.mode,phase:s.phase,now,simAt:s.phase==='race'||s.phase==='done'?s.last:now,deadline:s.deadline,startAt:s.startAt,players:s.players.map(p=>({id:p.id,self:p.member===member,name:p.name,car:p.car,ready:p.ready,order:p.order,pose:p.pose,launchArmed:!!p.launchArmed,gridGas:s.phase==='count'&&!!p.input.gas&&now-p.inputAt<1300,dnf:p.dnf,finished:!!p.finishAt,ms:p.ms||null,place:p.dnf?null:ordered.indexOf(p)+1})),done:s.phase==='done'}}
 async advance(s,now){
  if(s.phase==='waiting'){
   const old=s.players.length;s.players=s.players.filter(p=>now-p.seen<20000);
   if(s.players.length!==old)s.deadline=0;
   if(s.mode==='world'&&s.players.length>=2&&s.players.every(p=>p.ready)){if(!s.deadline)s.deadline=now+WAIT;if(now>=s.deadline){s.phase='intro';s.startAt=s.deadline+INTRO+COUNT;s.last=s.startAt;s.players.forEach((p,i)=>{p.pose=grid(i);p.order=i+1})}}else s.deadline=0;
  }
  if(s.phase==='intro'&&now>=s.startAt-COUNT)s.phase='count';
  if(s.phase==='count'&&now>=s.startAt){s.phase='race';for(const p of s.players){p.pose.launch=p.launchArmed&&p.input.gas&&s.startAt-p.inputAt<=1300?1.8:0;}}
  if(s.phase==='race'){
   for(const p of s.players)if(!p.finishAt&&!p.dnf&&now-p.seen>18000)p.dnf=true;
   const begin=Math.max(s.startAt,s.last),end=Math.min(now,s.startAt+MAX_RACE,begin+2500);
   for(let t=begin;t+C.step*1000<=end+.00001;t+=C.step*1000){
    const active=s.players.filter(p=>!p.finishAt&&!p.dnf);
    for(const p of active){const old=p.pose.s;physics(p.pose,t-p.inputAt>1200?{...neutral,nitro:p.pose.nitroSeq}:p.input,C.step,specs[p.car]);if(!p.crossAt&&old<=0&&p.pose.s>=0)p.crossAt=t;if(p.pose.finished){p.finishAt=t+C.step*1000;p.ms=Math.max(1,Math.round(p.finishAt-(p.crossAt||s.startAt)));p.pose.elapsed=p.ms/1000;p.pose.v=0;}}
    for(let i=0;i<active.length;i++)for(let j=i+1;j<active.length;j++)collide(active[i].pose,active[j].pose,specs[active[i].car],specs[active[j].car]);
    s.last=t+C.step*1000;
   }
   for(const p of s.players)if(p.finishAt&&!p.saved){await this.env.RACE.getByName('leaderboard-caldera-v1').best(p.member,p.name,p.ms,p.car,s.mode);p.saved=true}
   if(now>=s.startAt+MAX_RACE)for(const p of s.players)if(!p.finishAt)p.dnf=true;
   if(s.players.every(p=>p.finishAt||p.dnf)){s.phase='done';s.finishedAt=now}
  }
 }
 // The gateway authenticates the connection; clients can submit inputs, never positions.
 async fetch(req){
  const member=req.headers.get('x-cg-member'),id=req.headers.get('x-cg-room'),expires=Number(req.headers.get('x-cg-expires'));
  if(req.headers.get('Upgrade')?.toLowerCase()!=='websocket'||!member||!id||!Number.isFinite(expires)||expires<=Date.now())return new Response('Forbidden',{status:403});
  const s=this.load();if(!s||s.mode!=='world'||s.id!==id||!this.find(s,member))return new Response('Not in room',{status:409});
  for(const old of this.ctx.getWebSockets(member))try{old.close(1000,'Reconnected')}catch{}
  const pair=new WebSocketPair(),[client,server]=Object.values(pair);this.ctx.acceptWebSocket(server,[member]);server.serializeAttachment({member,id,expires,last:0});
  return new Response(null,{status:101,webSocket:client});
 }
 async webSocketMessage(ws,message){
  const a=ws.deserializeAttachment(),now=Date.now();if(!a||now>=a.expires){ws.close(1000,'Renew session');return}
  if(typeof message!=='string'||message.length>512){ws.close(1008,'Invalid input');return}
  if(now-a.last<35)return;
  let d;try{d=JSON.parse(message)}catch{ws.close(1008,'Invalid input');return}
  if(!d||typeof d.gas!=='boolean'||!Number.isFinite(d.steer)||Math.abs(d.steer)>1||!Number.isInteger(d.nitro)||d.nitro<0||d.nitro>10000||!Number.isInteger(d.spin)||d.spin<0||d.spin>10000||!Number.isFinite(d.sent)){ws.close(1008,'Invalid input');return}
  a.last=now;ws.serializeAttachment(a);
  try{const snapshot=await this.command(a.member,'','tick',{id:a.id,mode:'world',gas:d.gas,steer:d.steer,nitro:d.nitro,spin:d.spin,brake:false,drift:false});ws.send(JSON.stringify({sent:d.sent,snapshot}));if(snapshot.error)ws.close(1000,'Room ended')}catch{try{ws.close(1011,'Race unavailable')}catch{}}
 }
 async webSocketClose(ws,code,reason){try{ws.close(code,reason)}catch{}}
 async webSocketError(ws){try{ws.close(1011,'Connection error')}catch{}}
 command(member,name,op,body){const task=(this.queue||Promise.resolve()).then(()=>this.runCommand(member,name,op,body));this.queue=task.catch(()=>{});return task}
 async replay(member,name,op,body,now){
  let s=this.load();
  if(op==='soloBegin'){
   s={id:crypto.randomUUID(),member,name,car:body.car,created:now,steps:0,batch:0,pose:initial(),armed:false,gas:false,done:false,saved:false,canceled:false};
   this.save(s);return {id:s.id,ack:0,done:false};
  }
  if(!s||s.id!==body.id||s.member!==member||s.canceled)return {error:'ソロレースの有効期限が切れました。'};
  if(op==='soloLeave'){s.canceled=true;this.save(s);return {ok:true}}
  if(op!=='soloInput')return {error:'無効な操作'};
  const reply=()=>({id:s.id,ack:s.batch,done:s.done,ms:s.ms||null,saved:s.saved});
  if(body.batch<=s.batch)return reply();
  if(s.done||body.batch!==s.batch+1||now-s.created>540000)return {error:'走行データの順序または期限が無効です。'};
  let total=0,seq=s.lastNitro||0;
  for(const row of body.runs){
   if(!Array.isArray(row)||row.length!==4||!row.every(Number.isInteger)||row[0]<1||row[0]>120||row[1]<0||row[1]>20001||Math.abs(row[2])>1000||row[3]<seq||row[3]>10000)return {error:'無効な走行入力です。'};
   total+=row[0];seq=row[3];
  }
  if(total<1||total>120||s.steps+total>58200||(s.steps+total)*C.step*1000>now-s.created+1000)return {error:'走行時間が無効です。'};
  for(const [count,flags,steer,nitro] of body.runs){
   const input={spin:flags>>1,gas:!!(flags&1),brake:false,drift:false,steer:steer/1000,nitro};
   for(let i=0;i<count&&!s.done;i++){
    if(s.steps<600){const left=5000-s.steps*C.step*1000;if(input.gas&&!s.gas)s.armed=left<=3200&&left>=1700;if(!input.gas)s.armed=false;s.gas=input.gas;s.steps++;if(s.steps===600)s.pose.launch=s.armed&&s.gas?1.8:0;}
    else{physics(s.pose,input,C.step,specs[s.car]);s.steps++;if(s.pose.finished){s.done=true;s.ms=Math.round(s.pose.elapsed*1000);}}
   }
  }
  s.lastNitro=seq;s.batch=body.batch;
  if(s.done&&!s.saved){if(s.ms>=35000&&s.ms<=MAX_RACE){await this.env.RACE.getByName('leaderboard-caldera-v1').best(member,name,s.ms,s.car,'solo');s.saved=true}}
  this.save(s);return reply();
 }
 async runCommand(member,name,op,body){
  if(['soloBegin','soloInput','soloLeave'].includes(op))return this.replay(member,name,op,body,Date.now());
  const now=Date.now(),mode=body.mode;let s=this.load();
  if(op==='join'){
   if(s){await this.advance(s,now);if(s.phase==='done'&&(mode==='solo'||now-s.finishedAt>10000))s=null;if(s?.phase==='waiting'&&!s.players.length)s=null;}
   if(!s)s=this.make(mode,now);
   let p=this.find(s,member);
   if(p&&mode==='solo'&&s.phase!=='waiting'&&now-p.seen>2000){s=this.make(mode,now);p=null}
   if(!p){if(s.phase!=='waiting'||s.players.length>=MAX){this.save(s);return {error:'開催中です。終了後に参加してください。'}}p={member,name,id:crypto.randomUUID(),car:body.car,ready:false,order:s.players.length+1,seen:now,input:neutral,inputAt:now,pose:initial(),dnf:false,finishAt:0,crossAt:0,saved:false};s.players.push(p);s.deadline=0;}
   p.seen=now;p.name=name;
   if(mode==='solo'&&s.phase==='waiting'){p.ready=true;p.pose=initial();s.phase='count';s.startAt=now+COUNT;s.last=s.startAt;p.crossAt=s.startAt}
   this.save(s);return this.view(s,member,now);
  }
  if(!s||s.id!==body.id)return {error:'レースが終了しました。'};
  let p=this.find(s,member);if(!p)return {error:'参加していません。'};
  await this.advance(s,now);p=this.find(s,member);if(!p){this.save(s);return {error:'接続が切れました。再参加してください。'}}
  p.seen=now;
  if(op==='ready'&&s.phase==='waiting'){p.ready=body.ready;if(!p.ready)s.deadline=0;await this.advance(s,now)}
  if(op==='tick'&&['count','race'].includes(s.phase)&&!p.finishAt&&!p.dnf){
   if(s.phase==='count'){const left=s.startAt-now;if(body.gas&&!p.input.gas)p.launchArmed=left<=3200&&left>=1700;if(!body.gas)p.launchArmed=false;}
   p.input={spin:Math.max(p.input.spin||0,body.spin||0),gas:body.gas,brake:false,steer:clamp(body.steer,-1,1),drift:false,nitro:Math.max(p.input.nitro||0,Math.min((p.input.nitro||0)+2,body.nitro||0))};p.inputAt=now
  }
  if(op==='leave'){if(s.phase==='waiting'){s.players=s.players.filter(x=>x!==p);s.deadline=0}else if(!p.finishAt){p.dnf=true;p.input=neutral}await this.advance(s,now)}
  this.save(s);return this.view(s,member,now);
 }
}
