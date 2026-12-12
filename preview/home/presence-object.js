import { DurableObject } from 'cloudflare:workers';
const TTL=90000;
export class CoastlinePresence extends DurableObject {
 constructor(ctx,env){super(ctx,env);this.sql=ctx.storage.sql;this.sql.exec('CREATE TABLE IF NOT EXISTS active (session TEXT PRIMARY KEY, member TEXT NOT NULL, name TEXT NOT NULL, alias TEXT NOT NULL, expires INTEGER NOT NULL)');this.sql.exec('CREATE INDEX IF NOT EXISTS active_expiry ON active(expires)');}
 prune(now){this.sql.exec('DELETE FROM active WHERE expires <= ?',now);}
 async touch(session,member,name){
  const now=Date.now();this.prune(now);
  const old=this.sql.exec('SELECT alias FROM active WHERE member=? LIMIT 1',member).toArray()[0];
  const alias=old?.alias||('Driver '+crypto.randomUUID().slice(0,6).toUpperCase());
  this.sql.exec('INSERT INTO active(session,member,name,alias,expires) VALUES(?,?,?,?,?) ON CONFLICT(session) DO UPDATE SET member=excluded.member,name=excluded.name,alias=excluded.alias,expires=excluded.expires',session,member,name,alias,now+TTL);
  const alarm=await this.ctx.storage.getAlarm();if(alarm===null||alarm>now+TTL)await this.ctx.storage.setAlarm(now+TTL);
 }
 async leave(session){this.sql.exec('DELETE FROM active WHERE session=?',session);}
 async snapshot(authenticated){this.prune(Date.now());const rows=this.sql.exec('SELECT member,name,alias FROM (SELECT member,name,alias,ROW_NUMBER() OVER(PARTITION BY member ORDER BY expires DESC,session) AS rn FROM active) WHERE rn=1 ORDER BY alias').toArray();return {count:rows.length,players:rows.slice(0,200).map(x=>authenticated?{id:x.member,name:x.name}:{name:x.alias})};}
 async alarm(){const now=Date.now();this.prune(now);const next=this.sql.exec('SELECT MIN(expires) AS next FROM active').one().next;if(next!==null)await this.ctx.storage.setAlarm(Math.max(now+100,next));}
}
