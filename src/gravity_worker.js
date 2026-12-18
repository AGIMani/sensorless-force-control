/* Runs only in a dedicated offline Web Worker. The build embeds model + core + Reader. */
const C=GravityCore, model=new C.GravityModel(GRAVITY_DATA), experiments={};
let loading=null;
const slot=p=>p.slot<18?'S'+String(p.slot).padStart(2,'0'):'MIT'+(p.slot-18);
function modelIds(meta,overrides){return GRAVITY_CONFIG.motors.map((p,k)=>{
 if(overrides?.[k]?.id)return overrides[k].id;
 const finger=k<16?['index','middle','ring','pinky'][Math.floor(k/4)]:'thumb';
 const role=k<16?['MCP','swing','PIP','DIP'][k%4]:['rota_block','rotaback_joint2','MCP','PIP'][k-16];
 const entries=Object.entries(meta.motor_mapping||{}),match=entries.filter(([,m])=>(m.finger===finger||finger==='pinky'&&m.finger==='little')&&String(m.joint_code).toLowerCase()===role.toLowerCase());
 if(match.length>1)throw Error('文件的关节身份重复：'+p.label);
 if(match.length)return match[0][0];
 // The integrated host declares thumb rota_block=MIT0, rotaback=MIT1.
 return k===16?'MIT0':k===17?'MIT1':slot(p);
});}
const ids=Array.from({length:18},(_,i)=>'S'+String(i).padStart(2,'0')).concat(['MIT0','MIT1']);
function record(key,s,parent){
 if(key==='samples'){
  if(loading.samples.length>=1000000)throw Error('单个文件超过一百万帧，请分段导入');
  const defaults=loading.meta.record_defaults||parent?.record_defaults;const rows=ids.map(id=>{const d=defaults?.sample_motors?.[id]||{},m=s.motors?.[id];return m?{...d,...m,field_validity:{...d.field_validity,...m.field_validity}}:null;});
  const st=s.source_time||{},sourceClock=st.clock_id==='h7'&&st.unit==='ms'&&Number.isFinite(st.tick_unwrapped);loading.samples.push({host:s.t_s,t:s.t_s,tick:sourceClock?st.tick_unwrapped:null,sourceGroup:JSON.stringify([s.segment_id,st.clock_epoch_id,s.mapping_id,sourceClock]),mapping:s.mapping_id,p:rows.map(m=>C.valid(m,'pos_actual')?m.pos_actual:null),i:rows.map(m=>C.valid(m,'iq_meas')?m.iq_meas:null)});
 }else if(key==='events'&&/^motion_|trajectory_/.test(s.type)&&loading.events.length<2000)loading.events.push({t:s.t_s,type:s.type});
}
async function importFile(file,key){
 delete experiments[key];
 loading={name:file.name,meta:{},samples:[],events:[],warnings:[]};let carry='',loaded=0,lastNotice=0;
 const jsonl=/\.jsonl$/i.test(file.name),decoder=new TextDecoder(),reader=new Reader(value=>loading.meta=value),stream=file.stream().getReader();
 const line=text=>{if(!text.trim())return;const r=JSON.parse(text);if(r.t==='header')loading.meta=r.d;else record({sample:'samples',command:'commands',event:'events'}[r.t],r.d);};
 while(true){const {value,done}=await stream.read();if(done)break;let text=decoder.decode(value,{stream:true});if(!loaded)text=text.replace(/^\uFEFF/,'');loaded+=value.length;
  if(jsonl){carry+=text;let at;while((at=carry.indexOf('\n'))>=0){line(carry.slice(0,at));carry=carry.slice(at+1);}}else reader.feed(text);
  if(Date.now()-lastNotice>250){postMessage({type:'progress',key,text:'读取 '+Math.round(100*loaded/file.size)+'%'});lastNotice=Date.now();}
 }
 if(jsonl){carry+=decoder.decode();if(carry.trim())try{line(carry);}catch{loading.warnings.push('JSONL 尾行不完整，已忽略尾行');}}else{reader.feed(decoder.decode());reader.finish();}
 if(!['dexhand_state_capture_v1','a3_network_capture_v1'].includes(loading.meta.schema))throw Error('请选择一体化平台录制的 JSON / JSONL（普通采集或 network_data）');
 if(!loading.samples.length)throw Error('文件没有遥测位置和电流样本');
 if(Object.values(loading.meta.motor_mapping||{}).some(m=>m.hand==='right'))throw Error('当前模型为左手，不能将右手记录按左手计算');
 loading.samples=loading.samples.filter(s=>Number.isFinite(s.host));
 if(!loading.samples.length)throw Error('文件没有有效时间戳');
 experiments[key]=loading;loading=null;return experiments[key];
}
function fixRuns(exp){ // called with the source identity retained by record()
 let prev=null,anchor=null,run=-1;exp.runs=[];
 for(const s of exp.samples){const raw=s.sourceGroup;
  if(!prev||raw!==prev.sourceGroup||(Number.isFinite(s.tick)&&Number.isFinite(prev.tick)?s.tick<=prev.tick:s.host<=prev.host)){run++;anchor=s;exp.runs.push({id:run,n:0,start:s.host,end:s.host,clock:Number.isFinite(s.tick)?'H7':'主机'});}
  s.t=Number.isFinite(s.tick)&&Number.isFinite(anchor.tick)?anchor.host+(s.tick-anchor.tick)/1000:s.host;s.segment=String(run);exp.runs[run].n++;exp.runs[run].end=s.t;prev=s;
 }
}
function samplesFor(exp,run){return exp.samples.filter(s=>s.segment===String(run));}
function runContext(exp,run){const first=exp.samples.find(s=>s.segment===String(run));if(!first)throw Error('所选数据段不存在');const mapping=exp.meta.mapping_sets?.find?.(m=>m.id===first.mapping);if(mapping?.motors){if(Object.values(mapping.motors).some(m=>m.hand==='right'))throw Error('该数据段为右手，当前模型仅支持左手');return {...exp,meta:{...exp.meta,motor_mapping:mapping.motors}};}if((exp.meta.mapping_sets?.length||0)>1)throw Error('该段映射版本缺失，不能使用另一段的槽位映射');return exp;}
function axisIndex(exp,k,config){const name=modelIds(exp.meta,config.axes)[k],i=ids.indexOf(name);if(i<0)throw Error('未知电机槽位 '+name);return i;}
function prepare(exp,run,k,cfg,unitMode,unitScale){const idx=axisIndex(exp,k,cfg),id=ids[idx],s=samplesFor(exp,run),scale=C.currentScale(exp.meta,id,unitMode,unitScale),dt=C.median(s.slice(1).map((x,i)=>x.t-s[i].t).filter(x=>x>0));
 const points=s.map(x=>({t:x.t,host:x.host,segment:x.segment,p:x.p[idx],i:Number.isFinite(x.i[idx])?(x.i[idx]-scale.zero)*scale.scale*scale.polarity:null,raw:x.i[idx],sample:x}));return {points:C.smooth(points,cfg.tau/1000,dt*1.8),dt,id,scale,exp};}
function qFromSample(s,exp,k,cfg,counters){const map=modelIds(exp.meta,cfg.axes),q=Array(20).fill(0),first=Math.floor(k/4)*4;
 for(let j=first;j<first+4;j++){const id=map[j],v=s.p[ids.indexOf(id)],p=GRAVITY_CONFIG.motors[j],adjust=cfg.axes[j]||{};if(!Number.isFinite(v))throw Error(p.label+' 位置缺测');let val=v;
  const unit=exp.meta.motor_mapping?.[id]?.unit,frame=exp.meta.motor_mapping?.[id]?.position_definition?.feedback_frame;
  if(!model.linear[j]&&id.startsWith('MIT')&&frame!=='output'){const ratio=exp.meta.motor_mapping?.[id]?.position_definition?.gear_ratio??50;if(!(ratio>0))throw Error('MIT 减速比无效');val/=ratio;}
  if(model.linear[j]){if(unit&&unit!=='mm')throw Error(p.label+' 位置单位必须为 mm');val=(val*(adjust.sign??p.feedback_scale)-(adjust.zero??0))/1000;}
  else{if(unit&&unit!=='deg')throw Error(p.label+' 位置单位必须为 deg');val=(val*(adjust.sign??(j===17?-1:1))-(adjust.zero??0))*Math.PI/180;}
  const tol=model.linear[j]?cfg.tolerance/1000:cfg.angleTolerance*Math.PI/180,low=model.linear[j]?0:model.d.lower[j];
  if((val<low||val>model.max[j])&&val>=low-tol&&val<=model.max[j]+tol)counters.endpoint++;
  q[j]=model.fromInput(j,val,tol);
 }return q;}
async function analyze(cfg,request){const k=cfg.joint,A=experiments.A,B=experiments.B;
 if(!A&&!B)throw Error('请先导入至少一个实验');const source=experiments[cfg.source];if(!source)throw Error('请导入所选位置来源实验 '+cfg.source);
 const K=model.linear[k]?GRAVITY_CONFIG.motors[k].force_constant:cfg.rotaryK;if(!Number.isFinite(K)||K===0)throw Error('该旋转轴缺少输出轴力矩系数；请填写 N·m/A 后计算');
 const prepared={},windows={},origins={},ends={};for(const key of ['A','B'])if(experiments[key]){const r=cfg['run'+key],e=runContext(experiments[key],r);prepared[key]=prepare(e,r,k,cfg,cfg['unit'+key],cfg['scale'+key]);const sam=samplesFor(e,r);let align=cfg.alignJoint;
  if(align<0){const first=Math.floor(k/4)*4;align=first;let largest=-Infinity;for(let j=first;j<first+4;j++){const vals=sam.map(s=>s.p[axisIndex(e,j,cfg)]).filter(Number.isFinite),range=vals.length?vals.reduce((v,x)=>Math.max(v,x),-Infinity)-vals.reduce((v,x)=>Math.min(v,x),Infinity):0,score=range/(model.linear[j]?1:10);if(score>largest){largest=score;align=j;}}}
  const detected=C.motionWindow(sam,axisIndex(e,align,cfg),model.linear[align]?cfg.threshold:cfg.thresholdDeg);detected.alignment=GRAVITY_CONFIG.motors[align].label;windows[key]=detected;
  origins[key]=cfg['start'+key]===null?detected.start:cfg['start'+key];ends[key]=cfg['end'+key]===null?detected.end:cfg['end'+key];
  if(!Number.isFinite(origins[key])||!Number.isFinite(ends[key])||ends[key]<=origins[key])throw Error(key+'：'+detected.reason+'；请填写起点和终点秒数');
  const pts=prepared[key].points;if(origins[key]<pts[0].t-1e-8||ends[key]>pts.at(-1).t+1e-8)throw Error(key+'：手动区间超出所选数据段');
  prepared[key].points=pts.map(p=>({...p,t:p.t-origins[key]}));
 }
 const counters={endpoint:0,invalid:0,reasons:{}},computed=[],src=prepared[cfg.source],exp=src.exp;
 for(let i=0;i<src.points.length;i++){const p=src.points[i];let g=null,qdeg=null,force=null;try{const q=qFromSample(p.sample,exp,k,cfg,counters),fa=model.evaluate(q,cfg.poseA,cfg.convention,cfg.extra).effort[k],fb=cfg.baseline==='zero'?0:model.evaluate(q,cfg.poseB,cfg.convention,cfg.extra).effort[k];force=fa-fb;g=force/K;qdeg=q[k]*180/Math.PI;}catch(e){counters.invalid++;counters.reasons[e.message]=(counters.reasons[e.message]||0)+1;}
  computed.push({t:p.t,segment:p.segment,g,q:qdeg,force});if(i%200===0){postMessage({type:'progress',text:'计算重力 '+Math.round(100*i/src.points.length)+'%',request});await new Promise(r=>setTimeout(r,0));}
 }
 if(cfg.tau>0){const filtered=C.smooth(computed.map(p=>({...p,i:p.g})),cfg.tau/1000,src.dt*1.8);computed.forEach((p,i)=>{p.gRaw=p.g;p.g=filtered[i].i;});}
 const step=Math.max(...Object.values(prepared).map(p=>p.dt)),duration=Math.min(...Object.keys(prepared).map(key=>ends[key]-origins[key])),lo=cfg.rangeStart??(cfg.trim?0:Math.max(...Object.values(prepared).map(p=>p.points[0].t))),hi=cfg.rangeEnd??(cfg.trim?duration:Math.min(...Object.values(prepared).map(p=>p.points.at(-1).t)));
 if(!Number.isFinite(step)||step<=0||!(hi>lo)||Math.ceil((hi-lo)/step)>1000000)throw Error('比较时间范围无效或超过一百万个样本');
 const get=(key,t,f)=>prepared[key]?C.interpolate(prepared[key].points,t,f,prepared[key].dt*1.8):null,rows=[];
 for(let i=0;i<=Math.floor((hi-lo)/step+1e-8);i++){const t=lo+i*step,a=get('A',t,'i'),b=get('B',t,'i'),g=C.interpolate(computed,t,'g',src.dt*1.8),qa=get('A',t,'p'),qb=get('B',t,'p');rows.push({t,a,b,g,sum:Number.isFinite(a)&&Number.isFinite(b)?a+b:null,mean:Number.isFinite(a)&&Number.isFinite(b)?(a+b)/2:null,halfDiff:Number.isFinite(a)&&Number.isFinite(b)?(a-b)/2:null,ca:Number.isFinite(a)&&(cfg.addA===0||Number.isFinite(g))?a+cfg.addA*(g??0):null,cb:Number.isFinite(b)&&(cfg.addB===0||Number.isFinite(g))?b+cfg.addB*(g??0):null,qa,qb,q:C.interpolate(computed,t,'q',src.dt*1.8),force:C.interpolate(computed,t,'force',src.dt*1.8),rawA:get('A',t,'raw'),rawB:get('B',t,'raw'),hostA:get('A',t,'host'),hostB:get('B',t,'host')});}
 const stats=C.metrics(rows),validG=computed.filter(p=>Number.isFinite(p.g)).length;if(!validG)throw Error('全部模型帧无效：'+Object.keys(counters.reasons).join('；'));
 return {rows,stats,comparison:C.comparisonDefinition,windows,origins,ends,duration,range:[lo,hi],step,counters,K,source:cfg.source,config:cfg,names:Object.fromEntries(Object.entries(experiments).map(([key,e])=>[key,e.name])),units:Object.fromEntries(Object.entries(prepared).map(([key,p])=>[key,p.scale])),motorIds:Object.fromEntries(Object.entries(prepared).map(([key,p])=>[key,p.id])),warnings:Object.values(experiments).flatMap(e=>e.warnings),modelId:GRAVITY_DATA.model_id,mass:GRAVITY_DATA.mass.parts.reduce((s,p)=>s+p.mass,0),computed:computed.map(p=>({...p,t:p.t})),positionSeries:Object.fromEntries(Object.entries(prepared).map(([key,p])=>[key,p.points.map(x=>({t:x.t,v:x.p,segment:x.segment}))]))};
}
onmessage=async({data:d})=>{try{if(d.type==='import'){const exp=await importFile(d.file,d.key);fixRuns(exp);const suggested=exp.runs.reduce((a,b)=>b.n>a.n?b:a).id;postMessage({type:'imported',key:d.key,name:exp.name,n:exp.samples.length,runs:exp.runs,suggested,warnings:exp.warnings});}
 else if(d.type==='analyze')postMessage({type:'analysis',request:d.request,result:await analyze(d.config,d.request)});
 else if(d.type==='clear'){delete experiments[d.key];postMessage({type:'cleared',key:d.key});}
 }catch(e){postMessage({type:'error',key:d.key,request:d.request,text:e.message});}};
