// Offline preview: no HTTP proxy, ROS client or upstream connection exists here.
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
const root=path.resolve(new URL('../dist/',import.meta.url).pathname);
let scenario='locked';
const faults=new Map(), requests=[];
const map={name:'demo_lab',has_pcd:true,has_topology:true,size_bytes:1024,modified_at:1,pcd_path:'/mock/demo.pcd',dir:'/mock',patch_count:1};
const nodes=[{name:'p0',x:0,y:0,z:0,yaw:0},{name:'p1',x:1.5,y:0,z:0,yaw:0}];
const feedback=(notice='模拟操作完成')=>({feedback:1,state:5,index:'mock',notice});
http.createServer(async (req,res)=>{
 const u=new URL(req.url,'http://localhost');
 const json=(x,status=200)=>{res.writeHead(status,{'Content-Type':'application/json','X-Preview-Mode':'offline-mock'});res.end(JSON.stringify(x));};
 if(u.pathname==='/__requests'){
  if(u.searchParams.get('clear')==='1')requests.length=0;
  return json({requests:[...requests]});
 }
 if(u.pathname==='/__fault'){
  if(u.searchParams.get('clear')==='1'){faults.clear();return json({cleared:true});}
  const target=u.searchParams.get('path');
  const delay=Number(u.searchParams.get('delay_ms')||0),status=Number(u.searchParams.get('status')||200),count=Number(u.searchParams.get('count')||1);
  if(!target?.startsWith('/api/')||![delay,status,count].every(Number.isInteger)||delay<0||delay>30000||status<200||status>599||count<1||count>20)return json({error:'Invalid fault configuration'},400);
  faults.set(target,{delay,status,count});
  return json({path:target,delay_ms:delay,status,count});
 }
 if(u.pathname==='/__scenario'){scenario=u.searchParams.get('name')||'locked';return json({scenario});}
 if(u.pathname.startsWith('/api/')){
  console.log(req.method,u.pathname,'MOCK ONLY');
  requests.push({method:req.method,path:u.pathname,at:Date.now()});
  if(requests.length>1000)requests.shift();
  const fault=faults.get(u.pathname);
  if(fault){
   const {delay,status}=fault;
   if(--fault.count===0)faults.delete(u.pathname);
   if(delay)await new Promise(resolve=>setTimeout(resolve,delay));
   if(res.destroyed)return;
   if(status!==200)return json({detail:'Offline mock injected failure'},status);
  }
  if(req.method!=='GET'){
   if(u.pathname==='/api/nav/start')scenario='started';
   if(u.pathname==='/api/reloc/init')scenario='locked';
   if(u.pathname==='/api/bridge/run')scenario='ready';
   if(u.pathname==='/api/bridge/stop')scenario='locked';
   if(u.pathname==='/api/nav/single')scenario='moving';
   if(u.pathname==='/api/nav/stop')scenario='idle';
   return json(feedback());
  }
  const started=scenario!=='idle',locked=['locked','unknown','ready','moving','failed'].includes(scenario);
  if(u.pathname==='/api/status')return json({state:locked?5:0,state_name:locked?'LOCALIZATION_COMPLETE':'IDLE',node_count:2,edge_count:1,index:'mock',feedback:1,notice:'模拟预览',mapping_running:false,relocalization_running:false,navigation_running:started,localization_locked:locked,bridge_motion_enabled:scenario==='unknown'?null:['ready','moving'].includes(scenario),active_navigation_map_name:'demo_lab',selected_map_name:'demo_lab',active_robot_profile:'diff_car',navigation_status:{active:scenario==='moving',state:scenario==='failed'?'failed':scenario==='moving'?'moving':'launch_started',message:'模拟状态',distance_remaining:1.5},navigation_visual_session:{id:0,active:false},safety_data_state:'not_received'});
  if(u.pathname==='/api/maps')return json([map]);
  if(u.pathname==='/api/maps/config')return json({map_root:'/mock',map_basename:'pgo_global_map',global_map_name:'pgo_global_map.pcd'});
  if(u.pathname.endsWith('/preview'))return json({points:[{x:0,y:0,z:0},{x:2,y:1,z:0}],count:2,frame_id:'map'});
  if(u.pathname==='/api/topo/map')return json({map_name:'demo_lab',nodes,edges:[{name:'edge',start_node:'p0',end_node:'p1',length:1.5,speed:.15,avoid_method:0,bidirectional:true}],tasks:[],metadata:{}});
  if(u.pathname==='/api/profiles')return json(['diff_car']);
  if(u.pathname==='/api/reloc/check')return json({...feedback('重定位已锁定。'),details:{valid:true}});
  if(u.pathname==='/api/position/current')return json({x:0,y:0,z:0,roll:0,pitch:0,yaw:0});
  return json([]);
 }
 const requested=path.resolve(root,'.'+decodeURIComponent(u.pathname));
 if(requested!==root&&!requested.startsWith(root+path.sep)){res.writeHead(403);return res.end();}
 const file=fs.existsSync(requested)&&fs.statSync(requested).isFile()?requested:path.join(root,'index.html');
 if(path.extname(file)==='.html'){res.setHeader('Content-Type','text/html');return res.end(fs.readFileSync(file,'utf8').replace('<body>','<body><div style="position:fixed;bottom:0;left:0;z-index:99999;background:#ffcc00;color:#000;padding:4px 12px;font:14px sans-serif">离线模拟预览 · 不连接车辆</div>'));}
 const ext=path.extname(file);res.setHeader('Content-Type',({'.js':'application/javascript','.html':'text/html','.css':'text/css','.svg':'image/svg+xml'})[ext]||'application/octet-stream');fs.createReadStream(file).pipe(res);
}).listen(5174,'0.0.0.0',()=>console.log('OFFLINE MOCK ONLY :5174; no upstream'));
