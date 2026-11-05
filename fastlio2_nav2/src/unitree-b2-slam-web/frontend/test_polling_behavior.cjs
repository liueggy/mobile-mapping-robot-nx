const assert = require('node:assert/strict');
const fs = require('node:fs');
const ts = require('typescript');
function deferred(){let resolve;const promise=new Promise(r=>resolve=r);return {promise,resolve};}
async function check(){
 let effect, calls=0, signal, timers=[], writes=[];
 const pending=[deferred(),deferred(),deferred()];
 const react={useState:()=>[null,v=>writes.push(v)],useRef:v=>({current:v}),useCallback:f=>f,useEffect:f=>{effect=f;}};
 const api={rosAPI:Object.fromEntries(['getOdom','getTrajectory','getVizCloud'].map((k,i)=>[k,(_,s)=>{calls++;signal=s;return pending[i].promise;}]))};
 const code=ts.transpileModule(fs.readFileSync('src/hooks/useLiveRosView.ts','utf8'),{compilerOptions:{module:ts.ModuleKind.CommonJS}}).outputText;
 const exports={};
 new Function('require','exports','setTimeout','clearTimeout',code)(n=>n==='react'?react:api,exports,f=>{timers.push(f);return timers.length;},()=>{});
 exports.useLiveRosView(true,700,4);
 const cleanup=effect();
 assert.equal(calls,3);assert.equal(timers.length,0,'no next poll while request is unresolved');
 cleanup();assert.equal(signal.aborted,true);
 const before=writes.length;
 pending.forEach(p=>p.resolve({data:{}}));
 await new Promise(r=>setImmediate(r));
 assert.equal(writes.length,before,'aborted response cannot update state');
 assert.equal(timers.length,0,'cleanup prevents future polling');
 console.log('polling behavior: no overlap, cleanup abort, no stale writes: PASS');
}
async function checkStatusProvider(){
 let effect, calls=0, timers=[], writes=[];
 const requests=[];
 const react={
  createContext:()=>({Provider:'provider'}), useContext:()=>{},
  useState:()=>[null,v=>writes.push(v)], useRef:v=>({current:v}),
  useCallback:f=>f, useEffect:f=>{effect=f;},
 };
 const api={statusAPI:{getStatus:signal=>{
  calls++;const pending=deferred();requests.push({...pending,signal});return pending.promise;
 }}};
 const code=ts.transpileModule(fs.readFileSync('src/contexts/SystemStatusContext.tsx','utf8'),{
  compilerOptions:{module:ts.ModuleKind.CommonJS,jsx:ts.JsxEmit.ReactJSX},
 }).outputText;
 const exports={};
 new Function('require','exports','setTimeout','clearTimeout',code)(name=>{
  if(name==='react')return react;
  if(name==='react/jsx-runtime')return {jsx:(_,props)=>props};
  return api;
 },exports,f=>{timers.push(f);return timers.length;},()=>{});
 const provider=exports.SystemStatusProvider({children:null});
 const cleanup=effect();
 assert.equal(calls,1);
 const first=provider.value.refetch();
 assert.strictEqual(provider.value.refetch(),first,'manual refresh shares the active promise');
 assert.equal(calls,1,'manual refresh cannot start overlapping GET');
 assert.equal(timers.length,0,'poll cannot schedule another GET until completion');
 cleanup();assert.equal(requests[0].signal.aborted,true,'unmount aborts current GET');
 const before=writes.length;
 requests[0].resolve({data:{state:'old'}});
 await new Promise(r=>setImmediate(r));
 assert.equal(writes.length,before,'unmounted status request cannot write any state');
 assert.equal(timers.length,0,'unmounted provider cannot schedule another poll');
 // React StrictMode runs the same effect setup after cleanup without new refs.
 const cleanupSecond=effect();
 assert.equal(calls,2,'effect reconstruction starts a new GET');
 requests[1].resolve({data:{state:'new'}});
 await new Promise(r=>setImmediate(r));
 assert.ok(writes.some(value=>value && value.state==='new'),'new setup writes its response');
 assert.ok(!writes.some(value=>value && value.state==='old'),'old setup never writes');
 assert.equal(timers.length,1,'successful new setup schedules one next poll');
 cleanupSecond();
 assert.equal(requests[1].signal.aborted,true);
 console.log('status provider: single flight, manual deduplication, abort and StrictMode rebuild: PASS');
}
(async()=>{await check();await checkStatusProvider();})().catch(e=>{console.error(e);process.exitCode=1;});
