import { DurableObject } from 'cloudflare:workers';
const TTL=90000;
export class CoastlinePresence extends DurableObject {
 // Only live heartbeats belong in this object. A restart repopulates it on the
 // next poll, without touching the persistent race or leaderboard databases.
 constructor(ctx,env){
  super(ctx,env);
  this.live=new Map();
 }
 prune(now){
  for(const [session,entry] of this.live)if(entry.expires<=now)this.live.delete(session);
 }
 async touch(session,member,name){
  const now=Date.now();
  this.prune(now);
  let alias;
  for(const entry of this.live.values())if(entry.member===member){alias=entry.alias;break}
  this.live.set(session,{member,name,alias:alias||'Driver '+crypto.randomUUID().slice(0,6).toUpperCase(),expires:now+TTL});
 }
 async leave(session){this.live.delete(session)}
 async snapshot(authenticated){
  this.prune(Date.now());
  const members=new Map();
  for(const entry of this.live.values()){
   const old=members.get(entry.member);
   if(!old||entry.expires>=old.expires)members.set(entry.member,entry)
  }
  const rows=Array.from(members.values()).sort((a,b)=>a.alias.localeCompare(b.alias));
  return {count:rows.length,players:rows.slice(0,200).map(x=>authenticated?{id:x.member,name:x.name}:{name:x.alias})};
 }
 // Honor any expiry alarm already scheduled by the former SQLite implementation.
 async alarm(){
  const sql=this.ctx.storage.sql,now=Date.now();
  sql.exec('DELETE FROM active WHERE expires <= ?',now);
  const next=sql.exec('SELECT MIN(expires) AS next FROM active').one().next;
  if(next!==null)await this.ctx.storage.setAlarm(Math.max(now+100,next))
 }
}
