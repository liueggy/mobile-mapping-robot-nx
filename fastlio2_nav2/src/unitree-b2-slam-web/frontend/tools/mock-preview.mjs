// Offline preview: no HTTP proxy, ROS client or upstream connection exists here.
import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
const root=path.resolve(new URL('../dist/',import.meta.url).pathname);
let scenario='locked';
const scenarios=new Set(['idle','started','locked','unknown','ready','moving','failed','succeeded','canceled','timeout','rejected']);
const faults=new Map(), requests=[];
const map={name:'demo_lab',has_pcd:true,has_topology:true,size_bytes:1024,modified_at:1,pcd_path:'/mock/demo.pcd',dir:'/mock',patch_count:1};
const nodes=[{name:'p0',x:0,y:0,z:0,yaw:0},{name:'p1',x:1.5,y:0,z:0,yaw:0}];
let position={x:0,y:0,z:0,roll:0,pitch:0,yaw:0};
const fixtures=()=>new Map(['demo_lab','demo_hall'].map((name,i)=>[name,{map_name:name,nodes:structuredClone(i?[{name:'h0',x:10,y:0,z:0,yaw:0},{name:'h1',x:12,y:0,z:0,yaw:0}]:nodes),edges:i?[]:[{name:'edge',start_node:'p0',end_node:'p1',length:1.5,speed:.15,avoid_method:0,bidirectional:true}],tasks:[],metadata:{}}]));
let topologies=fixtures();
const feedback=(notice='模拟操作完成')=>({feedback:1,state:5,index:'mock',notice});
http.createServer(async (req,res)=>{
 const u=new URL(req.url,'http://localhost');
 const json=(x,status=200)=>{res.writeHead(status,{'Content-Type':'application/json','X-Preview-Mode':'offline-mock'});res.end(JSON.stringify(x));};
 if(u.pathname==='/__reset'){topologies=fixtures();faults.clear();requests.length=0;position={x:0,y:0,z:0,roll:0,pitch:0,yaw:0};return json({reset:true});}
 if(u.pathname==='/__position'){const next={...position};for(const key of Object.keys(next)){if(u.searchParams.has(key)){const value=Number(u.searchParams.get(key));if(!Number.isFinite(value))return json({error:'Invalid position'},400);next[key]=value;}}position=next;return json(position);}
 if(u.pathname==='/__requests'){
  if(u.searchParams.get('clear')==='1')requests.length=0;
  return json({requests:[...requests]});
 }
 if(u.pathname==='/__fault'){
  if(u.searchParams.get('clear')==='1'){faults.clear();return json({cleared:true});}
  const target=u.searchParams.get('path');
  const delay=Number(u.searchParams.get('delay_ms')||0),status=Number(u.searchParams.get('status')||200),count=Number(u.searchParams.get('count')||1);
  if(!target?.startsWith('/api/')||![delay,status,count].every(Number.isInteger)||delay<0||delay>30000||status<200||status>599||count<1||count>20)return json({error:'Invalid fault configuration'},400);
  const business=u.searchParams.get('feedback');
  if(business!==null&&business!=='0')return json({error:'feedback must be 0'},400);
  faults.set(target,{delay,status,count,reject:business==='0'});
  return json({path:target,delay_ms:delay,status,count});
 }
 if(u.pathname==='/__scenario'){const name=u.searchParams.get('name')||'locked';if(!scenarios.has(name))return json({error:'Unknown scenario'},400);scenario=name;return json({scenario});}
 if(u.pathname.startsWith('/api/')){
  console.log(req.method,u.pathname,'MOCK ONLY');
  requests.push({method:req.method,path:u.pathname,map_name:u.searchParams.get('map_name'),at:Date.now()});
  if(requests.length>1000)requests.shift();
  const fault=faults.get(u.pathname);
  if(fault){
   const {delay,status,reject}=fault;
   if(--fault.count===0)faults.delete(u.pathname);
   if(delay)await new Promise(resolve=>setTimeout(resolve,delay));
   if(res.destroyed)return;
   if(status!==200)return json({detail:'Offline mock injected failure'},status);
   if(reject)return json({...feedback('模拟目标被拒绝：目标不可达'),feedback:0});
  }
  const mapName=u.searchParams.get('map_name')||'demo_lab',topology=topologies.get(mapName);
  if(req.method!=='GET'){
   let body=null;try{let raw='';for await(const chunk of req){raw+=chunk;if(raw.length>65536)throw Error();}body=raw?JSON.parse(raw):null;}catch{return json({detail:'Invalid JSON'},400);}
   const reject=notice=>json({...feedback(notice),feedback:0});
   if(u.pathname.startsWith('/api/topo/')||u.pathname==='/api/position/record-waypoint'){
    if(!topology)return reject('地图不存在');
    if(u.pathname==='/api/topo/map/clear'){topology.nodes=[];topology.edges=[];return json(feedback('拓扑已清空'));}
    if(req.method==='DELETE'){
     const name=decodeURIComponent(u.pathname.slice('/api/topo/'.length));
     if(!topology.nodes.some(n=>n.name===name)&&!topology.edges.some(e=>e.name===name))return reject('点或边不存在');
     topology.nodes=topology.nodes.filter(n=>n.name!==name);topology.edges=topology.edges.filter(e=>e.name!==name&&e.start_node!==name&&e.end_node!==name);return json(feedback('删除完成'));
    }
    if(u.pathname==='/api/topo/edge'){
     const e=body;
     if(!e||!e.name||e.start_node===e.end_node||![e.start_node,e.end_node].every(name=>topology.nodes.some(n=>n.name===name))||!Number.isFinite(e.speed)||e.speed<=0||!Number.isFinite(e.length)||e.length<=0)return reject('边参数无效');
     if(topology.edges.some(x=>x.name===e.name||(x.start_node===e.start_node&&x.end_node===e.end_node)||((x.bidirectional!==false||e.bidirectional!==false)&&x.start_node===e.end_node&&x.end_node===e.start_node)))return reject('拓扑边已存在');
     topology.edges.push(e);return json(feedback('拓扑边已添加'));
    }
    if(u.pathname==='/api/position/record-waypoint'||u.pathname==='/api/topo/node'){
     const n=u.pathname==='/api/topo/node'?body:{...position,name:u.searchParams.get('name')};
     if(!n?.name||topology.nodes.some(x=>x.name===n.name)||!['x','y','z','yaw'].every(k=>Number.isFinite(n[k])))return reject('点名称或坐标无效');
     if(topology.nodes.some(x=>Math.hypot(x.x-n.x,x.y-n.y,x.z-n.z)<1))return reject('打点间距至少1.0m');
     const from=u.searchParams.get('connect_from');if(from&&!topology.nodes.some(x=>x.name===from))return reject('连接起点不存在');
     topology.nodes.push(n);if(from){const start=topology.nodes.find(x=>x.name===from);topology.edges.push({name:from+'_to_'+n.name,start_node:from,end_node:n.name,length:Math.hypot(start.x-n.x,start.y-n.y,start.z-n.z),speed:.3,bidirectional:true});}return json(feedback('当前位置已记录'));
    }
   }

   if(u.pathname==='/api/nav/start')scenario='started';
   if(u.pathname==='/api/reloc/init')scenario='locked';
   if(u.pathname==='/api/bridge/run')scenario='ready';
   if(u.pathname==='/api/bridge/stop')scenario='locked';
   if(u.pathname==='/api/nav/single'){if(scenario==='rejected')return json({...feedback('模拟目标被拒绝：目标不可达'),feedback:0});scenario='moving';}
   if(u.pathname==='/api/nav/stop')scenario='idle';
   return json(feedback());
  }
  const started=scenario!=='idle',locked=['locked','unknown','ready','moving','failed','succeeded','canceled','timeout','rejected'].includes(scenario);
  if(u.pathname==='/api/status')return json({state:locked?5:0,state_name:locked?'LOCALIZATION_COMPLETE':'IDLE',node_count:2,edge_count:1,index:'mock',feedback:1,notice:'模拟预览',mapping_running:false,relocalization_running:false,navigation_running:started,localization_locked:locked,bridge_motion_enabled:scenario==='unknown'?null:['ready','moving','succeeded','canceled','timeout','rejected'].includes(scenario),active_navigation_map_name:'demo_lab',selected_map_name:'demo_lab',active_robot_profile:'diff_car',navigation_status:{active:scenario==='moving',state:['failed','timeout'].includes(scenario)?'failed':['moving','succeeded','canceled'].includes(scenario)?scenario:'launch_started',message:({succeeded:'模拟导航已到达目标',canceled:'模拟导航已取消',timeout:'模拟导航超时，任务已失败',failed:'模拟导航失败'})[scenario]||'模拟状态',distance_remaining:scenario==='succeeded'?0:1.5},navigation_visual_session:{id:0,active:false},safety_data_state:'not_received'});
  const header={frame_id:'map',stamp:{sec:0,nanosec:0}},zero={x:0,y:0,z:0};
  const cloud={header,topic:'/mock/cloud',points:[],count:0,max_points:0,display_frame:'map',map_coordinate_ready:true};
  if(u.pathname==='/api/ros/odom')return json({header,child_frame_id:'body',pose:{pose:{position:zero,orientation:{...zero,w:1}},covariance:Array(36).fill(0)},twist:{twist:{linear:zero,angular:zero},covariance:Array(36).fill(0)},display_frame:'map',map_coordinate_ready:true});
  if(u.pathname==='/api/ros/trajectory')return json({points:[],count:0,display_frame:'map',map_coordinate_ready:true});
  if(u.pathname==='/api/ros/viz-cloud')return json({world:cloud,body:cloud});
  if(u.pathname==='/api/maps')return json([...topologies.keys()].map(name=>({...map,name,pcd_path:'/mock/'+name+'.pcd',has_topology:topologies.get(name).nodes.length>0})));
  if(u.pathname==='/api/maps/config')return json({map_root:'/mock',map_basename:'pgo_global_map',global_map_name:'pgo_global_map.pcd'});
  if(u.pathname.endsWith('/preview'))return json({points:[{x:0,y:0,z:0},{x:u.pathname.includes('demo_hall')?12:2,y:1,z:0}],count:2,frame_id:'map'});
  if(u.pathname==='/api/topo/map')return topology?json(topology):json({detail:'Unknown map'},404);
  if(u.pathname==='/api/profiles')return json(['diff_car']);
  if(u.pathname==='/api/reloc/check')return json({...feedback(locked?'重定位已锁定。':'ICP 仍在对齐中'),feedback:locked?1:0,details:{valid:locked}});
  if(u.pathname==='/api/position/current')return json({...position,timestamp:new Date().toISOString()});
  return json([]);
 }
 const requested=path.resolve(root,'.'+decodeURIComponent(u.pathname));
 if(requested!==root&&!requested.startsWith(root+path.sep)){res.writeHead(403);return res.end();}
 const file=fs.existsSync(requested)&&fs.statSync(requested).isFile()?requested:path.join(root,'index.html');
 if(path.extname(file)==='.html'){res.setHeader('Content-Type','text/html');return res.end(fs.readFileSync(file,'utf8').replace('<body>','<body><div style="position:fixed;bottom:0;left:0;z-index:99999;background:#ffcc00;color:#000;padding:4px 12px;font:14px sans-serif">离线模拟预览 · 不连接车辆</div>'));}
 const ext=path.extname(file);res.setHeader('Content-Type',({'.js':'application/javascript','.html':'text/html','.css':'text/css','.svg':'image/svg+xml'})[ext]||'application/octet-stream');fs.createReadStream(file).pipe(res);
}).listen(5174,'0.0.0.0',()=>console.log('OFFLINE MOCK ONLY :5174; no upstream'));
