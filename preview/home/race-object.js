import { DurableObject } from 'cloudflare:workers';
import {C,length,specs,initial,physics,grid,collide,clamp} from './race-physics.js';
const neutral={gas:false,brake:false,steer:0,drift:false,nitro:0};
const MAX=8,WAIT=5000,INTRO=5000,COUNT=5000,MAX_RACE=240000;
export class CoastlineRace extends DurableObject {
 constructor(ctx,env){super(ctx,env);this.sql=ctx.storage.sql;this.sql.exec('CREATE TABLE IF NOT EXISTS state (id INTEGER PRIMARY KEY, body TEXT NOT NULL)');this.sql.exec('CREATE TABLE IF NOT EXISTS best (member TEXT PRIMARY KEY, name TEXT NOT NULL, ms INTEGER NOT NULL, car INTEGER NOT NULL, mode TEXT NOT NULL)');}
 load(){const row=this.sql.exec('SELECT body FROM state WHERE id=1').toArray()[0];return row?JSON.parse(row.body):null}
 save(s){this.sql.exec('INSERT INTO state VALUES(1,?) ON CONFLICT(id) DO UPDATE SET body=excluded.body',JSON.stringify(s))}
 async best(member,name,ms,car,mode){if(!Number.isInteger(ms)||ms<35000||ms>MAX_RACE||!specs[car])return;this.sql.exec('INSERT INTO best VALUES(?,?,?,?,?) ON CONFLICT(member) DO UPDATE SET name=excluded.name,ms=MIN(best.ms,excluded.ms),car=CASE WHEN excluded.ms<best.ms THEN excluded.car ELSE best.car END,mode=CASE WHEN excluded.ms<best.ms THEN excluded.mode ELSE best.mode END',member,name,ms,car,mode);}
 async ranking(member){const rows=this.sql.exec('SELECT member,name,ms,car,mode FROM best ORDER BY ms,member LIMIT 200').toArray();return {players:rows.map((x,i)=>({rank:i+1,name:x.name,ms:x.ms,car:specs[x.car].name,mode:x.mode,self:x.member===member}))}}
 make(mode,now){return {mode,id:crypto.randomUUID(),phase:'waiting',players:[],deadline:0,startAt:0,last:now,created:now}}
 find(s,member){return s.players.find(p=>p.member===member)}
 view(s,member,now){const ordered=s.players.filter(x=>!x.dnf).slice().sort((a,b)=>a.finishAt&&b.finishAt?a.finishAt-b.finishAt:a.finishAt?-1:b.finishAt?1:b.pose.s-a.pose.s||a.order-b.order);return {id:s.id,mode:s.mode,phase:s.phase,now,simAt:s.phase==='race'||s.phase==='done'?s.last:now,deadline:s.deadline,startAt:s.startAt,players:s.players.map(p=>({id:p.id,self:p.member===member,name:p.name,car:p.car,ready:p.ready,order:p.order,pose:p.pose,launchArmed:!!p.launchArmed,dnf:p.dnf,finished:!!p.finishAt,ms:p.ms||null,place:p.dnf?null:ordered.indexOf(p)+1})),done:s.phase==='done'}}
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
    for(let i=0;i<active.length;i++)for(let j=i+1;j<active.length;j++)collide(active[i].pose,active[j].pose);
    s.last=t+C.step*1000;
   }
   for(const p of s.players)if(p.finishAt&&!p.saved){await this.env.RACE.getByName('leaderboard-v3').best(p.member,p.name,p.ms,p.car,s.mode);p.saved=true}
   if(now>=s.startAt+MAX_RACE)for(const p of s.players)if(!p.finishAt)p.dnf=true;
   if(s.players.every(p=>p.finishAt||p.dnf)){s.phase='done';s.finishedAt=now}
  }
 }
 command(member,name,op,body){const task=(this.queue||Promise.resolve()).then(()=>this.runCommand(member,name,op,body));this.queue=task.catch(()=>{});return task}
 async runCommand(member,name,op,body){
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
   p.input={gas:body.gas,brake:body.brake,steer:clamp(body.steer,-1,1),drift:body.drift===true,nitro:Math.max(p.input.nitro||0,Math.min((p.input.nitro||0)+2,body.nitro||0))};p.inputAt=now
  }
  if(op==='leave'){if(s.phase==='waiting'){s.players=s.players.filter(x=>x!==p);s.deadline=0}else if(!p.finishAt){p.dnf=true;p.input=neutral}await this.advance(s,now)}
  this.save(s);return this.view(s,member,now);
 }
}
