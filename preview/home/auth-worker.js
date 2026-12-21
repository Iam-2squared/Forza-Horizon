// Coastline GT dedicated KGS identity gateway. No PINs, tokens or keys in client code/logs.
const SESSION='__Host-coastline_session',DEVICE='__Host-coastline_device';
const TOKEN=/^[A-Za-z0-9_-]{43}$/;
const ORIGIN='https://coastline-gt-home-preview.yosuke-gw.workers.dev';
const KGS='https://kgs01.yosuke-gw.workers.dev';
const CSP="default-src 'none'; img-src data:; style-src 'unsafe-inline'; script-src 'self' 'unsafe-inline'; connect-src 'self' wss://coastline-gt-home-preview.yosuke-gw.workers.dev; base-uri 'none'; form-action 'self'; frame-ancestors 'none'";
function cookie(req,name){const values=(req.headers.get('cookie')||'').split(';').map(s=>s.trim()).filter(s=>s.startsWith(name+'=')).map(s=>s.slice(name.length+1));return values.length===1&&TOKEN.test(values[0])?values[0]:null}
function cookieLine(name,value,maxAge){return name+'='+value+'; Path=/; Max-Age='+maxAge+'; Secure; HttpOnly; SameSite=Lax'}
function randomToken(){return btoa(String.fromCharCode(...crypto.getRandomValues(new Uint8Array(32)))).replace(/\+/g,'-').replace(/\//g,'_').replace(/=+$/,'')}
function escapeHtml(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function response(body,status=200,type='text/plain; charset=utf-8',cookies=[],extra={}){const h=new Headers({'content-type':type,'cache-control':'private, no-store, max-age=0','pragma':'no-cache','x-robots-tag':'noindex, nofollow','x-content-type-options':'nosniff','referrer-policy':'no-referrer','content-security-policy':CSP,'vary':'Cookie',...extra});for(const c of cookies)h.append('Set-Cookie',c);return new Response(body,{status,headers:h})}
function json(value,status=200,cookies=[]){return response(JSON.stringify(value),status,'application/json; charset=utf-8',cookies)}
function redirect(path,cookies=[]){return response(null,303,'text/plain; charset=utf-8',cookies,{Location:path})}
const messages={400:'入力内容を確認してください。',401:'期生・出席番号・PINを確認してください。',403:'この操作は許可されていません。',429:'試行回数の上限に達しました。時間をおいて再試行してください。',503:'KGS認証サービスに接続できません。時間をおいて再試行してください。'};
function fail(status,cookies=[]){return json({ok:false,message:messages[status]||messages[503]},status,cookies)}
// These failures occur downstream of authentication. Never treat a failed
// identity check as permission to start a local race.
function unavailable(service){
 const message={
  RACE:'レースサーバーに接続できません。Soloは端末記録で走れます。',
  RANKING:'ランキングを取得できません。時間をおいて再試行してください。',
  PRESENCE:'オンライン一覧を取得できません。'
 }[service];
 return json({ok:false,code:service+'_UNAVAILABLE',message},503)
}
async function readJson(req){if(!/^application\/json(?:\s*;|$)/i.test(req.headers.get('content-type')||''))return null;if(Number(req.headers.get('content-length'))>4096||!req.body)return null;const reader=req.body.getReader();const chunks=[];let n=0;try{for(;;){const r=await reader.read();if(r.done)break;n+=r.value.byteLength;if(n>4096){await reader.cancel();return null}chunks.push(r.value)}const bytes=new Uint8Array(n);let i=0;for(const c of chunks){bytes.set(c,i);i+=c.byteLength}const v=JSON.parse(new TextDecoder().decode(bytes));return v&&typeof v==='object'&&!Array.isArray(v)?v:null}catch{return null}}
async function upstream(env,op,body){
 const secret=env.KGS_FORZA_INTEGRATION_SECRET;
 if(typeof secret!=='string'||secret.length<32||!env.KGS_AUTH)return {status:503};
 try{const r=await env.KGS_AUTH.fetch(new Request(KGS+'/api/integrations/forza/'+op,{method:'POST',headers:{'Authorization':'Bearer '+secret,'Content-Type':'application/json','Accept':'application/json'},body:JSON.stringify(body),redirect:'manual'}));if(!r.ok){return {status:[400,401,429].includes(r.status)?r.status:503}}const v=await r.json();return {status:200,value:v}}catch{return {status:503}}
}
function identity(v){return v&&typeof v.member?.id==='string'&&typeof v.member?.name==='string'&&v.member.name.length<=256&&Number.isFinite(Date.parse(v.expiresAt))&&Date.parse(v.expiresAt)>Date.now()}
async function session(req,env){const token=cookie(req,SESSION);if(!token)return {status:401};const r=await upstream(env,'verify',{token});if(r.status===200&&!identity(r.value))return {status:503};return r}
function loginPage(home){
 const bg=home.match(/data:image\/webp;base64,[A-Za-z0-9+/=]+/)?.[0]||'';
 return '<!doctype html><html lang="ja"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover"><title>Coastline GT | Login</title><style>'+
 '*{box-sizing:border-box}html,body{margin:0;min-height:100%;background:#0b1722;color:#fff;font-family:Arial,Hiragino Sans,Meiryo,sans-serif;-webkit-text-size-adjust:100%}body{background:linear-gradient(100deg,#07121de8,#07121d66),url("'+bg+'") center/cover fixed;min-height:100svh}main{min-height:100svh;display:grid;place-items:center;padding:max(16px,env(safe-area-inset-top)) max(16px,env(safe-area-inset-right)) max(16px,env(safe-area-inset-bottom)) max(16px,env(safe-area-inset-left))}.card{width:min(100%,390px);padding:26px;border-radius:20px;border:1px solid #ffffff35;background:#091724d9;box-shadow:0 15px 60px #0004}.brand{font-size:12px;font-weight:800;letter-spacing:.18em}.brand i{display:inline-block;width:9px;height:12px;background:#fff;transform:skew(-24deg);margin-right:4px}h1{margin:17px 0 7px;font-size:clamp(26px,7vw,36px);line-height:1;font-style:italic;letter-spacing:-.05em}h1 span{color:#ff8055}h2{font-size:15px;font-weight:600;color:#d2dce2;margin:0 0 19px}form{display:grid;gap:12px}label{display:grid;gap:5px;font-size:12px;color:#dbe3e8;font-weight:600}select,input,button{min-width:0;width:100%;border:1px solid #ffffff42;border-radius:9px;background:#152735;color:white;font:inherit;font-size:16px;min-height:44px;padding:10px}button{background:#ff8055;color:#151313;font-weight:900;border:0;cursor:pointer}button:disabled{opacity:.65}select:focus,input:focus,button:focus-visible{outline:2px solid #ffc0a5;outline-offset:2px}.fields{display:grid;grid-template-columns:1fr 1fr;gap:10px}#message{margin:0;min-height:16px;font-size:12px;line-height:1.45;color:#ffb5a2}p.help{font-size:11px;color:#b8c7d0;margin:10px 0 0;line-height:1.5}@media(orientation:landscape) and (max-height:470px){main{padding:8px 16px}.card{padding:14px 20px;width:min(100%,540px)}h1{margin:8px 0 5px;font-size:27px}h2{margin:0 0 10px;font-size:13px}form{gap:6px}.fields{gap:8px}label{gap:3px}input,select,button{min-height:38px;padding:6px 10px}.help{display:none}}.presence{margin-top:13px;border-top:1px solid #ffffff29;padding-top:10px;display:grid;gap:6px}.presence-head{display:flex;justify-content:space-between;align-items:center;color:#c8d5dd;font-size:11px;letter-spacing:.07em;font-weight:700}.presence-label{display:flex;align-items:center;gap:6px}.presence-label i{width:7px;height:7px;border-radius:50%;background:#77d6a7}.presence-list{display:flex;flex-wrap:wrap;gap:5px;min-height:18px;max-height:60px;overflow:auto;color:#b8c6ce;font-size:12px}.presence-list span{border:1px solid #ffffff20;background:#ffffff0b;border-radius:6px;padding:3px 7px;color:#fff;max-width:100%;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}@media(orientation:landscape) and (max-height:470px){.presence{margin-top:6px;padding-top:5px;gap:3px}.presence-list{max-height:32px}.presence-list span{padding:1px 5px}.card{padding:10px 18px}h2{margin-bottom:6px}#message:empty{display:none}}'+
 '</style></head><body><main><section class="card"><div class="brand"><i></i><i></i><i></i> SOLUYRA</div><h1>COASTLINE <span>GT</span></h1><h2>KGSアカウントでログイン</h2><form id="login" method="post" action="/api/auth/login"><div class="fields"><label>期生<select id="cohort" name="cohort" required><option value="202511">11期</option><option value="202612">12期</option></select></label><label>出席番号<input id="number" name="number" type="text" inputmode="numeric" pattern="[0-9]{1,2}" maxlength="2" autocomplete="username" required></label></div><label>本人用PIN（4桁）<input id="pin" name="pin" type="password" inputmode="numeric" pattern="[0-9]{4}" maxlength="4" autocomplete="current-password" required></label><button id="submit" type="submit">LOGIN</button><p id="message" role="alert" aria-live="polite"></p></form><p class="help">KGSで設定した本人用PINを使用してください。</p><section class="presence" id="onlinePanel" aria-label="オンラインユーザー"><div class="presence-head"><span class="presence-label"><i></i>ONLINE</span><span id="onlineCount">—</span></div><div class="presence-list" id="onlineList" aria-live="polite">接続状況を取得中…</div></section></section></main><script>'+ 
 "const f=document.getElementById('login'),b=document.getElementById('submit'),m=document.getElementById('message'),p=document.getElementById('pin');f.addEventListener('submit',async e=>{e.preventDefault();if(b.disabled)return;b.disabled=true;b.textContent='認証中…';m.textContent='';try{const payload={cohortCode:document.getElementById('cohort').value,attendanceNumber:Number(document.getElementById('number').value),accountPin:p.value};p.value='';const r=await fetch('/api/auth/login',{method:'POST',headers:{'Content-Type':'application/json'},credentials:'same-origin',body:JSON.stringify(payload)});const v=await r.json();if(r.ok&&v.ok){location.replace('/');return}m.textContent=v.message||'ログインできませんでした。';}catch{m.textContent='通信に失敗しました。再試行してください。'}finally{b.disabled=false;b.textContent='LOGIN';p.focus()}});"+
 '</script><script src="/presence.js" defer></script></body></html>';
}
import {playGate} from './play-gate.mjs';
export function createHandler(home,solo,presenceScript,raceScript){
 const game=buildGame(home,solo,presenceScript,raceScript);
 return {fetch(req,env){return playGate(req,env,()=>game.fetch(req,env))}};
}
function buildGame(home,solo,presenceScript,raceScript){
 const login=loginPage(home);
 return {async fetch(req,env){
 const u=new URL(req.url),path=u.pathname,method=req.method;
 if(u.origin!==ORIGIN)return response('Not found',404);
 if(method==='GET'&&path==='/api/race/socket'){
   if(req.headers.get('Origin')!==ORIGIN||req.headers.get('Upgrade')?.toLowerCase()!=='websocket')return fail(403);
   const id=u.searchParams.get('id');if(!id||!/^[0-9a-f-]{36}$/.test(id)||u.searchParams.get('course')!=='12')return fail(400);
   const r=await session(req,env);if(r.status!==200)return fail(r.status===401?401:503);
   try{return await env.RACE.getByName('world-caldera-v2').fetch(new Request('https://room.internal/socket',{headers:{Upgrade:'websocket','x-cg-member':r.value.member.id,'x-cg-room':id,'x-cg-expires':String(Math.min(Date.parse(r.value.expiresAt),Date.now()+90000))}}))}catch{return unavailable('RACE')}
 }
 if(method==='POST'){
   if(path==='/api/race'){
     if(req.headers.get('Origin')!==ORIGIN)return fail(403);
     const body=await readJson(req);if(!body)return fail(400);
     const op=body.op;if(!['join','ready','tick','leave','ranking','soloBegin','soloInput','soloLeave'].includes(op))return fail(400);
     const r=await session(req,env);if(r.status!==200)return fail(r.status===401?401:503);
     const member=r.value.member;
     if(body.course!==12)return json({error:'走行ルールが更新されました。ページを再読み込みしてください。'},409);
     try{
       if(op==='ranking')return json(await env.RACE.getByName('leaderboard-caldera-v1').ranking(member.id));
       if(!['solo','world'].includes(body.mode))return fail(400);
       if(['soloBegin','soloInput','soloLeave'].includes(op)){
         if(body.mode!=='solo')return fail(400);
         if(op==='soloBegin'&&(!Number.isInteger(body.car)||body.car<0||body.car>4))return fail(400);
         if(op!=='soloBegin'&&(typeof body.id!=='string'||!/^[0-9a-f-]{36}$/.test(body.id)))return fail(400);
         if(op==='soloInput'&&(!Number.isInteger(body.batch)||body.batch<1||body.batch>58200||!Array.isArray(body.runs)||body.runs.length<1||body.runs.length>120))return fail(400);
         const data=await env.RACE.getByName('solo-local-caldera-v2-'+member.id).command(member.id,member.name,op,body);
         return json(data,data.error?409:200);
       }
       if(op==='join'&&(!Number.isInteger(body.car)||body.car<0||body.car>4))return fail(400);
       if(op!=='join'&&(typeof body.id!=='string'||!/^[0-9a-f-]{36}$/.test(body.id)))return fail(400);
       if(op==='ready'&&typeof body.ready!=='boolean')return fail(400);
       if(op==='tick'&&(!Number.isInteger(body.spin??0)||(body.spin??0)<0||(body.spin??0)>10000||typeof body.gas!=='boolean'||body.brake!==false||body.drift!==false||!Number.isInteger(body.nitro)||body.nitro<0||body.nitro>10000||typeof body.steer!=='number'||!Number.isFinite(body.steer)||Math.abs(body.steer)>1))return fail(400);
       const key=body.mode==='world'?'world-caldera-v2':'solo-caldera-v2-'+member.id;
       const data=await env.RACE.getByName(key).command(member.id,member.name,op,body);
       return json(data,data.error?409:200);
     }catch{
       if(op==='soloBegin'&&body.mode==='solo'&&body.acceptLocal===true){
         return json({localOnly:true,reason:'RACE_UNAVAILABLE'})
       }
       return unavailable(op==='ranking'?'RANKING':'RACE')
     }
   }
   if(!['/api/auth/login','/api/auth/logout'].includes(path))return response('Not found',404);
   if(req.headers.get('Origin')!==ORIGIN)return fail(403);
   const body=await readJson(req);if(!body)return fail(400);
   if(path==='/api/auth/logout'){
     if(Object.keys(body).length)return fail(400);
     const token=cookie(req,SESSION);
     if(token){const r=await upstream(env,'logout',{token});if(r.status!==200&&r.status!==401)return fail(r.status===429?429:503)}
     if(token)try{await env.PRESENCE.getByName('coastline').leave(await presenceKey(token))}catch{};
     return json({ok:true},200,[cookieLine(SESSION,'',0)]);
   }
   if(Object.keys(body).sort().join(',')!=='accountPin,attendanceNumber,cohortCode'||!['202511','202612'].includes(body.cohortCode)||!Number.isInteger(body.attendanceNumber)||typeof body.accountPin!=='string'||!/^[0-9]{4}$/.test(body.accountPin))return fail(400);
   const n=body.attendanceNumber;if(n<1||!(body.cohortCode==='202511'?n<=40||n===99:n<=42))return fail(400);
   const attemptId=cookie(req,DEVICE)||randomToken(),dev=cookieLine(DEVICE,attemptId,30*86400);
   const r=await upstream(env,'login',{cohortCode:body.cohortCode,attendanceNumber:n,accountPin:body.accountPin,attemptId});
   if(r.status!==200)return fail(r.status,[dev]);
   if(!identity(r.value)||!TOKEN.test(r.value.token||''))return fail(503,[dev]);
   const age=Math.min(7*86400,Math.floor((Date.parse(r.value.expiresAt)-Date.now())/1000));
   if(age<1)return fail(503,[dev]);
   try{await recordPresence(env,r.value.token,r.value.member)}catch{};
   return json({ok:true},200,[dev,cookieLine(SESSION,r.value.token,age)]);
 }
 if(method!=='GET')return response('Method not allowed',405);
 if(path==='/presence.js')return response(presenceScript,200,'text/javascript; charset=utf-8');
 if(path==='/api/presence/public'){try{return json(await env.PRESENCE.getByName('coastline').snapshot(false))}catch{return unavailable('PRESENCE')}}
 if(!['/','/index.html','/login','/solo.js','/api/auth/session','/api/presence','/race.js'].includes(path))return response('Not found',404);
 const r=await session(req,env);
 if(path==='/api/presence'){if(r.status!==200)return fail(r.status===401?401:503);try{await recordPresence(env,cookie(req,SESSION),r.value.member);const data=await env.PRESENCE.getByName('coastline').snapshot(true);return json({count:data.count,players:data.players.map(p=>({name:p.name,self:p.id===r.value.member.id}))})}catch{return unavailable('PRESENCE')}}
 if(path==='/api/auth/session')return r.status===200?json({ok:true,name:r.value.member.name}):fail(r.status===401?401:503,r.status===401?[cookieLine(SESSION,'',0)]:[]);
 if(path==='/race.js')return r.status===200?response(raceScript,200,'text/javascript; charset=utf-8'):response('Unauthorized',r.status===401?401:503);
 if(path==='/solo.js')return r.status===200?response(solo,200,'text/javascript; charset=utf-8'):response('Unauthorized',r.status===401?401:503);
 if(r.status===200){if(path==='/login')return redirect('/');try{await recordPresence(env,cookie(req,SESSION),r.value.member)}catch{};return response(home.replace('__KGS_AUTH_NAME__',()=>escapeHtml(r.value.member.name)),200,'text/html; charset=utf-8')}
 if(r.status!==401)return response('KGS認証サービスに接続できません。再読み込みしてください。',503);
 const cookies=[];if(!cookie(req,DEVICE))cookies.push(cookieLine(DEVICE,randomToken(),30*86400));if(cookie(req,SESSION))cookies.push(cookieLine(SESSION,'',0));
 return response(login,200,'text/html; charset=utf-8',cookies);
 }};
}

async function presenceKey(token){const b=await crypto.subtle.digest('SHA-256',new TextEncoder().encode(token));return Array.from(new Uint8Array(b),x=>x.toString(16).padStart(2,'0')).join('')}
async function recordPresence(env,token,member){return env.PRESENCE.getByName('coastline').touch(await presenceKey(token),member.id,member.name)}
