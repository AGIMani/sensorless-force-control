(function(){
'use strict';
const el=id=>document.getElementById(id),D=JSON.parse(el('gaModelData').textContent),defaults=JSON.parse(el('gaConfigData').textContent),C=GravityCore;
const state={loaded:{},result:null,view:null,request:0,busy:false,worker:null,show:{a:true,b:true,g:true,ca:true,cb:false,sum:false,mean:false,halfDiff:false},dirty:false,joint:0,rotaryKs:{},sourcePreference:'A'};
const colors={a:'#1672ce',b:'#b57618',g:'#8a4dc3',ca:'#d25a42',cb:'#008b7b',sum:'#c13b83',mean:'#374151',halfDiff:'#7a9132'},names={a:'A 实测',b:'B 实测',g:'模型 I_g',ca:'A 叠加后',cb:'B 叠加后',sum:'A + B',mean:'(A + B) / 2',halfDiff:'(A − B) / 2'};
const tab=document.createElement('button');tab.id='gaTab';tab.textContent='重力补偿 · 电流分析';document.querySelector('nav').append(tab);document.querySelector('nav').style.flexWrap='wrap';
function status(text,error=false){el('gaStatus').textContent=text;el('gaStatus').classList.toggle('error',error);}
function busy(on){state.busy=on;for(const input of el('gravityPage').querySelectorAll(':scope > section:first-child input,:scope > section:first-child select,:scope > section:first-child button,:scope > section:first-child textarea'))input.disabled=on;el('gravityPage').classList.toggle('ga-busy',on);}
function selectAvailableSource(){el('gaSource').value=state.loaded[state.sourcePreference]?state.sourcePreference:state.loaded.A?'A':'B';}
function open(){el('historyPage').classList.add('hide');el('currentPage').classList.add('hide');el('gravityPage').classList.remove('hide');document.querySelector('header > .file-button').classList.add('hide');el('cmTabHistory').disabled=false;el('cmTabCurrent').disabled=false;tab.disabled=true;if(!state.loaded.A&&!state.loaded.B&&el('file').files[0])importFile('A',el('file').files[0]);if(state.result)draw();}
tab.onclick=open;for(const id of ['cmTabHistory','cmTabCurrent'])el(id).addEventListener('click',()=>{el('gravityPage').classList.add('hide');tab.disabled=false;});
function worker(){if(state.worker)return state.worker;const source='const GRAVITY_DATA='+JSON.stringify(D)+';const GRAVITY_CONFIG='+JSON.stringify(defaults)+';\n'+el('gaCoreCode').textContent+'\n'+el('gaReaderCode').textContent+'\n'+el('gaWorkerCode').textContent,url=URL.createObjectURL(new Blob([source],{type:'text/javascript'}));state.worker=new Worker(url);URL.revokeObjectURL(url);
 state.worker.onerror=e=>{busy(false);invalidate();status('计算线程错误：'+e.message,true);state.worker.terminate();state.worker=null;state.loaded={};};
 state.worker.onmessage=({data:d})=>{if(d.type==='progress'){status((d.key?d.key+' · ':'')+d.text);return;}
  if(d.type==='error'){busy(false);invalidate();status(d.text,true);return;}
  if(d.type==='imported'){state.loaded[d.key]=d;el('gaName'+d.key).textContent=d.name+' · '+d.n.toLocaleString()+' 帧'+(d.warnings.length?' · '+d.warnings.join('；'):'');const select=el('gaRun'+d.key);select.replaceChildren();for(const r of d.runs)select.add(new Option(`段 ${r.id+1} · ${r.n} 帧 · ${r.start.toFixed(3)}–${r.end.toFixed(3)} s · ${r.clock}`,r.id));select.value=d.suggested;el('gaStart'+d.key).value='';el('gaEnd'+d.key).value='';selectAvailableSource();busy(false);compute();}
  if(d.type==='cleared'){delete state.loaded[d.key];el('gaName'+d.key).textContent='尚未导入';el('gaFile'+d.key).value='';el('gaRun'+d.key).replaceChildren();busy(false);invalidate();if(state.loaded.A||state.loaded.B){selectAvailableSource();compute();}else status('数据已移除。');}
  if(d.type==='analysis'&&d.request===state.request){state.result=d.result;state.view=null;state.dirty=false;busy(false);el('gaResults').classList.remove('hide');status('计算完成 · '+d.result.rows.length.toLocaleString()+' 个时间点 · '+(d.result.counters.invalid?'部分模型位置无效，曲线保留缺口':'模型位置有效'));draw();}
 };return state.worker;}
function invalidate(){state.dirty=true;state.result=null;state.view=null;el('gaResults').classList.add('hide');}
function importFile(key,file){if(!file||state.busy)return;invalidate();delete state.loaded[key];el('gaName'+key).textContent='读取中：'+file.name;el('gaRun'+key).replaceChildren();busy(true);status('正在读取 '+key+' · '+file.name);worker().postMessage({type:'import',key,file});}
for(const key of ['A','B']){el('gaFile'+key).onchange=()=>importFile(key,el('gaFile'+key).files[0]);el('gaReuse'+key).onclick=()=>{const file=el('file').files[0];if(file)importFile(key,file);else status('请先在运动与耐久数据页打开文件，或直接在这里导入。',true);};el('gaClear'+key).onclick=()=>{if(state.busy)return;busy(true);worker().postMessage({type:'clear',key});};}
for(let k=0;k<20;k++){const p=defaults.motors[k],option=new Option(p.label+(D.motors[k].type==='linear'?'':' · 需力矩系数'),k);el('gaJoint').add(option);el('gaAlignJoint').add(new Option(p.label,k));
 const tr=document.createElement('tr'),label=document.createElement('td');label.textContent=p.label;tr.append(label);const td=document.createElement('td'),sel=document.createElement('select');sel.id='gaMap'+k;sel.add(new Option('按文件身份自动',''));for(const id of [...Array.from({length:18},(_,i)=>'S'+String(i).padStart(2,'0')),'MIT0','MIT1'])sel.add(new Option(id,id));td.append(sel);tr.append(td);
 for(const [part,value]of [['Sign',k===17?-1:p.feedback_scale],['Zero',0]]){const td=document.createElement('td'),inp=document.createElement('input');inp.type='number';inp.step='any';inp.value=value;inp.id='ga'+part+k;inp.setAttribute('aria-label',p.label+(part==='Sign'?'反馈符号':'零偏'));td.append(inp);tr.append(td);}const kd=document.createElement('td');kd.textContent=p.force_constant===null?'尚未提供':p.force_constant.toFixed(6);tr.append(kd);el('gaCalibration').tBodies[0].append(tr);
}
el('gaLinks').textContent=D.tree.links.map((l,i)=>i+'  '+(typeof l==='string'?l:l.name)).join('\n');
el('gaModelBasis').textContent='模型 '+D.model_id+'；原生 54 刚体 / 48 状态闭环。已知质量 0.640 kg（电机本体），未配置附件不会自动补齐。大 / 中 / 小 K = −8.452112591 / −5.908726590 / −2.753838143 N/A。分析不采用前馈限幅或增益。';
const value=(id,optional=false)=>{const raw=el(id).value;if(raw.trim()===''){if(optional)return null;throw Error('请填写 '+(el(id).parentElement.textContent||id).trim());}const n=Number(raw);if(!Number.isFinite(n))throw Error('数值无效：'+id);return n;};
function config(){const cfg={joint:value('gaJoint'),source:el('gaSource').value,alignJoint:value('gaAlignJoint'),tau:value('gaTau'),addA:value('gaAddA'),addB:value('gaAddB'),trim:el('gaTrim').checked,rotaryK:value('gaRotaryK',true),convention:el('gaConvention').value,baseline:el('gaBaseline').value,poseA:['Yaw','Pitch','Roll'].map(x=>value('gaA'+x)),poseB:['Yaw','Pitch','Roll'].map(x=>value('gaB'+x)),threshold:value('gaThreshold'),thresholdDeg:value('gaThresholdDeg'),tolerance:value('gaTolerance'),angleTolerance:value('gaAngleTolerance'),extra:JSON.parse(el('gaExtra').value),axes:defaults.motors.map((p,k)=>({id:el('gaMap'+k).value,sign:value('gaSign'+k),zero:value('gaZero'+k)}))};
 if(cfg.threshold<=0||cfg.thresholdDeg<=0||cfg.tolerance<0||cfg.angleTolerance<0)throw Error('运动阈值必须为正，端点容差不能为负');if(cfg.axes.some(p=>![-1,1].includes(p.sign)))throw Error('反馈符号仅允许 +1 或 −1');if(!Array.isArray(cfg.extra))throw Error('附加质量必须是 JSON 数组');
 for(const key of ['A','B']){cfg['run'+key]=state.loaded[key]?value('gaRun'+key):null;cfg['start'+key]=value('gaStart'+key,true);cfg['end'+key]=value('gaEnd'+key,true);cfg['unit'+key]=el('gaUnit'+key).value;cfg['scale'+key]=value('gaScale'+key);}return cfg;}
function compute(){if(state.busy)return;try{const cfg=config();invalidate();busy(true);status('准备模型与时间对齐…');worker().postMessage({type:'analyze',request:++state.request,config:cfg});}catch(e){busy(false);invalidate();status(e.message,true);}}
function updateOverlay(){
 if(state.busy)return;
 if(!state.result||state.dirty){if(state.loaded.A||state.loaded.B)compute();return;}
 const result=state.result,addA=value('gaAddA'),addB=value('gaAddB');
 const adjusted=(current,gain,sign)=>Number.isFinite(current)&&(sign===0||Number.isFinite(gain))?current+sign*(gain??0):null;
 for(const row of result.rows){row.ca=adjusted(row.a,row.g,addA);row.cb=adjusted(row.b,row.g,addB);}
 result.config.addA=addA;result.config.addB=addB;result.stats=C.metrics(result.rows);
 draw();status('叠加已更新 · '+overlayName('A',addA)+'；'+overlayName('B',addB));
}
function overlayName(key,sign){return sign===0?key+' 未叠加':key+(sign>0?' + I_g':' − I_g');}
function curveName(key){if(key==='ca'||key==='cb'){const group=key==='ca'?'A':'B',sign=state.result?.config['add'+group]??Number(el('gaAdd'+group).value);return sign===0?overlayName(group,key==='ca'?-1:1)+'（勾选启用）':overlayName(group,sign);}return names[key];}
el('gaCompute').onclick=compute;el('gaResetAlignment').onclick=()=>{for(const k of ['A','B']){el('gaStart'+k).value='';el('gaEnd'+k).value='';}compute();};
// Ordinary selection changes recompute. Detailed calibration waits for Update.
for(const id of ['gaJoint','gaSource','gaAlignJoint','gaRunA','gaRunB','gaTau','gaAddA','gaAddB','gaTrim','gaUnitA','gaUnitB'])el(id).addEventListener('change',()=>{if(id==='gaSource')state.sourcePreference=el(id).value;if(id==='gaJoint'){state.rotaryKs[state.joint]=el('gaRotaryK').value;state.joint=Number(el(id).value);el('gaRotaryK').value=state.rotaryKs[state.joint]??'';}if(id==='gaAddA'||id==='gaAddB'){state.show[id==='gaAddA'?'ca':'cb']=el(id).value!=='0';updateOverlay();return;}if(!state.busy&&(state.loaded.A||state.loaded.B))compute();});
for(const input of el('gravityPage').querySelectorAll('input[type=number],textarea,#gaSettings select'))input.addEventListener('change',()=>{invalidate();status('设置已更改，点击“计算 / 更新分析”应用。');});
el('gaDisplayUnit').onchange=()=>draw();
for(const key of Object.keys(names)){const label=document.createElement('label'),check=document.createElement('input'),line=document.createElement('i'),caption=document.createElement('span');check.type='checkbox';check.id='gaShow_'+key;check.checked=state.show[key];line.style.background=colors[key];caption.id='gaLabel_'+key;caption.textContent=curveName(key);label.append(check,line,caption);el('gaLegend').append(label);check.onchange=()=>{if(state.busy){check.checked=state.show[key];return;}state.show[key]=check.checked;if(key==='ca'||key==='cb'){el(key==='ca'?'gaAddA':'gaAddB').value=check.checked?(key==='ca'?'-1':'1'):'0';updateOverlay();return;}draw();};}
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&apos;'}[c]));
const fmt=(n,d=4)=>Number.isFinite(n)?n.toFixed(d):'—';
function rows(){if(!state.result)return [];const [lo,hi]=state.view||state.result.range;return state.result.rows.filter(r=>r.t>=lo&&r.t<=hi);}
function plot(series,{height=610,title='',unit='A',footer=[],plotId='main'}={}){const W=1600,H=height,L=86,R=28,T=74+26*Math.max(0,Math.ceil(series.length/6)-1),B=footer.length?48+footer.length*20:48,range=state.view||state.result.range,[xmin,xmax]=range,visible=series.map(s=>({...s,points:s.points.filter(p=>p.t>=xmin&&p.t<=xmax)}));let ymin=Infinity,ymax=-Infinity;for(const s of visible)for(const p of s.points)if(Number.isFinite(p.v)){ymin=Math.min(ymin,p.v);ymax=Math.max(ymax,p.v);}if(!Number.isFinite(ymin)){ymin=-1;ymax=1;}let pad=(ymax-ymin)*.1||Math.max(.01,Math.abs(ymax)*.1);ymin-=pad;ymax+=pad;
 const geometry={left:L,right:W-R,top:T,bottom:H-B,xmin,xmax,ymin,ymax};
 const X=t=>L+(t-xmin)/(xmax-xmin)*(W-L-R),Y=v=>T+(ymax-v)/(ymax-ymin)*(H-T-B);let xml=`<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" data-plot='${JSON.stringify(geometry)}' role="img" aria-label="${esc(title)}" style="font-family:Microsoft YaHei UI,Arial,sans-serif;background:white"><rect width="${W}" height="${H}" fill="white"/><text x="${L}" y="29" fill="#172c40" font-size="21" font-weight="600">${esc(title)}</text><text x="${L}" y="55" fill="#62758a" font-size="13">${esc(unit)}</text>`;
 for(let i=0;i<=8;i++){const t=xmin+(xmax-xmin)*i/8,x=X(t);xml+=`<path d="M${x} ${T}V${H-B}" stroke="#e6edf3"/><text x="${x}" y="${H-B+24}" text-anchor="middle" fill="#62758a" font-size="13">${t.toFixed(2)}</text>`;}
 for(let i=0;i<=5;i++){const v=ymin+(ymax-ymin)*i/5,y=Y(v);xml+=`<path d="M${L} ${y}H${W-R}" stroke="#e6edf3"/><text x="${L-12}" y="${y+4}" text-anchor="end" fill="#62758a" font-size="13">${v.toFixed(Math.max(Math.abs(ymin),Math.abs(ymax))>10?1:3)}</text>`;}
 xml+=`<defs><clipPath id="gaClip_${plotId}"><rect x="${L}" y="${T}" width="${W-L-R}" height="${H-T-B}"/></clipPath></defs><g clip-path="url(#gaClip_${plotId})">`;
 if(ymin<0&&ymax>0)xml+=`<path d="M${L} ${Y(0)}H${W-R}" stroke="#9aabba" stroke-dasharray="5 4"/>`;
 for(const s of visible){let path='',prev=null;const pts=[];let prior=null;for(const p of s.points){if(prior&&(p.segment!==prior.segment||p.t-prior.t>(s.gap??state.result.step*1.8)))pts.push({t:p.t,v:null});pts.push(p);prior=p;}/* display envelope: preserve extrema and true gaps before reducing */let reduced=[];if(pts.length>7000){let bucket=[];const flush=()=>{if(!bucket.length)return;const selected=new Set([0,bucket.length-1]);let mi=0,ma=0;bucket.forEach((p,i)=>{if(p.v<bucket[mi].v)mi=i;if(p.v>bucket[ma].v)ma=i;});selected.add(mi);selected.add(ma);reduced.push(...[...selected].sort((a,b)=>a-b).map(i=>bucket[i]));bucket=[];};let key=-1;for(const p of pts){const k=Math.floor(X(p.t));if(!Number.isFinite(p.v)){flush();reduced.push(p);continue;}if(k!==key){flush();key=k;}bucket.push(p);}flush();}else reduced=pts;
  for(const p of reduced){if(!Number.isFinite(p.v)){prev=null;continue;}const broken=!prev||p.segment!==prev.segment;path+=(broken?'M':'L')+X(p.t).toFixed(2)+' '+Y(p.v).toFixed(2);prev=p;}xml+=`<path d="${path}" fill="none" stroke="${s.color}" stroke-width="${s.width||2}" ${s.dash?'stroke-dasharray="7 5"':''} stroke-linejoin="round"/>`;
 }xml+='</g>';for(let i=0;i<visible.length;i++){const s=visible[i],lx=340+(i%6)*205,ly=49+Math.floor(i/6)*26;xml+=`<path d="M${lx} ${ly}h25" stroke="${s.color}" stroke-width="3"/><text x="${lx+31}" y="${ly+5}" font-size="14" fill="#31485b">${esc(s.name)}</text>`;}
 xml+=`<text x="${W-R}" y="${H-B+44}" text-anchor="end" fill="#62758a" font-size="13">运动起点对齐时间 / s</text>`;footer.forEach((s,i)=>xml+=`<text x="${L}" y="${H-10-(footer.length-1-i)*19}" fill="#62758a" font-size="12">${esc(s)}</text>`);xml+='</svg>';return xml;}
function draw(){const result=state.result;if(!result)return;const unit=el('gaDisplayUnit').value,mult=unit==='mA'?1000:1,r=rows(),stats=C.metrics(r),label=defaults.motors[result.config.joint].label;el('gaResultTitle').textContent=label+' · 补偿电流分析';
 const available=k=>['sum','mean','halfDiff'].includes(k)?!!(result.names.A&&result.names.B):k==='g'||(k.endsWith('a')?result.names.A:result.names.B);
 for(const k of Object.keys(names)){el('gaShow_'+k).checked=state.show[k]&&!!available(k);el('gaShow_'+k).disabled=!available(k);el('gaLabel_'+k).textContent=curveName(k);}
 const curves=Object.keys(names).filter(k=>state.show[k]&&available(k)).map(k=>({name:curveName(k),color:colors[k],dash:['a','b'].includes(k),width:k==='g'?2.5:2,points:r.map(p=>({t:p.t,v:Number.isFinite(p[k])?p[k]*mult:null}))}));
 const operations=['A','B'].filter(key=>result.names[key]).map(key=>overlayName(key,result.config['add'+key])).join('；'),modelValues=r.map(p=>p.g).filter(Number.isFinite),maxModel=modelValues.reduce((peak,x)=>Math.max(peak,Math.abs(x)),0);
 el('gaOverlaySummary').textContent='曲线设置：'+operations+'。误差固定按补偿前 A − B、补偿后 A − I_g − B 计算。橙红色为 A − I_g；B + I_g、A + B、(A + B) / 2、(A − B) / 2 仅作附加曲线，不参与误差计算。'+(modelValues.length?(maxModel<1e-12?' 当前补偿电流为零，补偿曲线与原曲线重合。':' 当前窗口 |I_g| 最大值 '+fmt(maxModel*mult)+' '+unit+'。'):' 当前窗口没有有效补偿电流，请检查位置数据与模型设置。');
 const statline=`A−B RMSE ${fmt(stats.rawRMSE*mult)} ${unit}  |  A−I_g−B RMSE ${fmt(stats.rmse*mult)} ${unit}  |  MAE ${fmt(stats.mae*mult)} ${unit}  |  改善 ${fmt(stats.improvement,1)}%  |  n=${stats.n}`;
 const context=`${label} · 位置来自 ${result.source} · K=${result.K.toFixed(6)} · A姿态 [${result.config.poseA}] ${result.config.convention} · 质量 ${result.mass.toFixed(3)} kg + 配置附件 · ${result.config.tau?result.config.tau+' ms EMA':'原始电流'}`;
 const shortName=name=>!name?'未导入':name.length>55?name.slice(0,52)+'…':name,fileline='A: '+shortName(result.names.A)+'  |  B: '+shortName(result.names.B);
 el('gaMainChart').innerHTML=plot(curves,{title:label+' · 重力补偿电流对比',unit:'电流 / '+unit,footer:[statline,context,fileline]});
 const metrics=[['补偿前 RMSE',stats.rawRMSE,unit],['补偿后 RMSE',stats.rmse,unit],['平均绝对误差 MAE',stats.mae,unit],['平均偏差',stats.bias,unit],['最大绝对误差',stats.max,unit],['RMSE 改善',stats.improvement,'%']];el('gaMetrics').replaceChildren();for(const [title,v,u]of metrics){const card=document.createElement('div');card.className='ga-card';const span=document.createElement('span'),strong=document.createElement('strong');span.textContent=title;strong.textContent=fmt(Number.isFinite(v)?v*(u==='%'?1:mult):null,u==='%'?1:4)+' '+u;card.append(span,strong);el('gaMetrics').append(card);}
 el('gaFit').textContent=stats.n?`有效共同样本 ${stats.n} / ${r.length}；补偿后残差 A − I_g − B，R²=${fmt(stats.r2)}（以 A − I_g 为参考，可为负；不随曲线勾选变化）。诊断拟合 ΔI = a·I_g + b：a=${fmt(stats.slope)}，b=${fmt(Number.isFinite(stats.intercept)?stats.intercept*mult:null)} ${unit}，拟合 R²=${fmt(stats.fitR2)}。常量或方差过小时显示“—”。`:'尚无可比较的双实验有效样本；单文件可查看模型曲线。';
 el('gaEvidence').textContent=Object.entries(result.units).map(([key,u])=>key+'：'+u.basis).join('；')+'。直线原始 Iq 100 对应 0.1374 A。曲线不做电流零偏自动扣除。';
 el('gaResidual').innerHTML=plot([{name:'补偿前 A − B',color:'#8e9eac',points:r.map(p=>({t:p.t,v:Number.isFinite(C.comparison(p).before)?C.comparison(p).before*mult:null}))},{name:'补偿后 A − I_g − B',color:'#008b7b',points:r.map(p=>({t:p.t,v:Number.isFinite(C.comparison(p).after)?C.comparison(p).after*mult:null}))}],{plotId:'residual',height:300,title:'残差随时间变化',unit:'残差 / '+unit});
 const positionUnit=D.motors[result.config.joint].type==='linear'?'mm':'原记录 °',positionHeight=document.fullscreenElement===el('gaPositionPanel')?Math.max(400,Math.round(1600*Math.max(320,window.innerHeight-180)/Math.max(300,el('gaPosition').clientWidth))):400;el('gaPosition').innerHTML=plot(['A','B'].filter(key=>result.positionSeries[key]).map(key=>({name:key+' 位置反馈',color:key==='A'?colors.a:colors.b,points:result.positionSeries[key].map(p=>({t:p.t,v:p.v,segment:p.segment})),gap:(result.windows[key]?.dt??result.step)*1.8})),{plotId:'position',height:positionHeight,title:'起点对齐检查（不拉伸时间）',unit:'原始反馈位置 / '+positionUnit});
 el('gaAlignment').textContent=Object.entries(result.origins).map(([key,t])=>`${key} 起点 ${t.toFixed(4)} s，终点 ${result.ends[key].toFixed(4)} s；依据 ${result.windows[key].alignment}；自动阈值 ${fmt(result.windows[key].gate)}`).join('。')+`。共同运动时长 ${result.duration.toFixed(3)} s，网格间隔 ${(result.step*1000).toFixed(3)} ms。位置 RMSE ${fmt(stats.positionRMSE)} ${positionUnit}。`;
 el('gaAudit').textContent=JSON.stringify({files:result.names,model:result.modelId,positionSource:result.source,comparison:C.comparisonDefinition,motorSlots:result.motorIds,forceConstant:result.K,knownMass_kg:result.mass,extraMass:result.config.extra,poseA:result.config.poseA,poseB:result.config.baseline==='zero'?'假定该关节无重力影响':result.config.poseB,origins:result.origins,ends:result.ends,invalidModelFrames:result.counters.invalid,endpointToleranceApplications:result.counters.endpoint,invalidReasons:result.counters.reasons,warnings:result.warnings,currentUnitBasis:result.units,visibleRange:state.view||result.range,metrics:stats},null,2);
 el('gaHover').textContent=hoverHelp;bindPlot();el('gaPositionHover').textContent=positionHoverHelp;bindPositionPlot();}
const hoverHelp='悬停显示竖线、交点电流及该时刻补偿前后 Δy；按最近分析时间点读取。拖选放大，双击恢复。';
function bindPlot(){
 const svg=el('gaMainChart').querySelector('svg');if(!svg)return;
 const box=JSON.parse(svg.dataset.plot),r=state.result.rows,unit=el('gaDisplayUnit').value,mult=unit==='mA'?1000:1;
 const X=t=>box.left+(t-box.xmin)/(box.xmax-box.xmin)*(box.right-box.left);
 const Y=v=>box.top+(box.ymax-v)/(box.ymax-box.ymin)*(box.bottom-box.top);
 // SVG transforms also account for fullscreen, responsive scaling and letterboxing.
 const local=e=>{const matrix=svg.getScreenCTM();if(!matrix)return null;const p=svg.createSVGPoint();p.x=e.clientX;p.y=e.clientY;return p.matrixTransform(matrix.inverse());};
 const inside=p=>p&&p.x>=box.left&&p.x<=box.right&&p.y>=box.top&&p.y<=box.bottom;
 const toTime=p=>box.xmin+Math.max(0,Math.min(1,(p.x-box.left)/(box.right-box.left)))*(box.xmax-box.xmin);
 const overlay=document.createElementNS('http://www.w3.org/2000/svg','g');overlay.id='gaCursor';overlay.setAttribute('data-ga-hover','');overlay.setAttribute('pointer-events','none');overlay.style.display='none';svg.append(overlay);
 const clear=()=>{overlay.style.display='none';overlay.replaceChildren();el('gaHover').textContent=hoverHelp;};
 let down=null;
 const show=e=>{
  const point=local(e);if(!inside(point)||down){clear();return;}
  const first=Math.max(0,Math.ceil((box.xmin-r[0].t)/state.result.step-1e-8)),last=Math.min(r.length-1,Math.floor((box.xmax-r[0].t)/state.result.step+1e-8));
  if(first>last){clear();return;}
  const i=Math.max(first,Math.min(last,Math.round((toTime(point)-r[0].t)/state.result.step))),p=r[i],x=X(p.t),error=C.comparison(p);
  const value=n=>Number.isFinite(n)?fmt(n*mult)+' '+unit:'—';
  const signed=n=>Number.isFinite(n)?(n>0?'+':'')+value(n):'—';
  const short={a:'A',b:'B',g:'I_g',ca:'A − I_g',cb:'B + I_g',sum:'A + B',mean:'(A + B) / 2',halfDiff:'(A − B) / 2'};
  const visible=k=>state.show[k]&&!el('gaShow_'+k).disabled;
  const dots=Object.keys(names).filter(k=>visible(k)&&Number.isFinite(p[k])).map(k=>({key:k,y:Y(p[k]*mult),v:p[k]*mult,text:short[k]+' '+value(p[k])}));
  let xml=`<line id="gaCursorGuide" data-time="${p.t}" x1="${x}" x2="${x}" y1="${box.top}" y2="${box.bottom}" stroke="#65778a" stroke-width="1.4" stroke-dasharray="5 4"/>`;
  // Separate close labels vertically, retaining a connector to the true intersection.
  const labels=dots.map(p=>({...p})).sort((a,b)=>a.y-b.y),spacing=25;
  labels.forEach((p,j)=>{p.labelY=Math.max(box.top+13,p.y,j?labels[j-1].labelY+spacing:-Infinity);});
  for(let j=labels.length-1;j>=0;j--)labels[j].labelY=Math.min(labels[j].labelY,box.bottom-13,j<labels.length-1?labels[j+1].labelY-spacing:Infinity);
  for(const p of labels){const w=p.text.length*7.5+16,lx=x+w+18<=box.right?x+12:x-w-12,near=lx>x?lx:lx+w;
   xml+=`<path d="M${x} ${p.y}L${near} ${p.labelY}" stroke="${colors[p.key]}" stroke-width="1"/><rect x="${lx}" y="${p.labelY-11}" width="${w}" height="22" rx="4" fill="white" fill-opacity=".97" stroke="${colors[p.key]}" stroke-opacity=".55"/><text x="${lx+8}" y="${p.labelY+4}" fill="${colors[p.key]}" font-size="12">${esc(p.text)}</text>`;
  }
  for(const p of dots)xml+=`<circle data-curve="${p.key}" data-value="${p.v}" cx="${x}" cy="${p.y}" r="4.5" fill="white" stroke="${colors[p.key]}" stroke-width="2.5"/>`;
  const width=400,height=222,tx=x<(box.left+box.right)/2?box.right-width-10:box.left+10,ty=box.top+12;
  xml+=`<g id="gaCursorPanel" transform="translate(${tx} ${ty})"><rect width="${width}" height="${height}" rx="9" fill="white" fill-opacity=".97" stroke="#b8c8d6"/><text x="14" y="26" fill="#172c40" font-size="15" font-weight="600">t = ${p.t.toFixed(4)} s</text>`;
  const cell=(key,label,n,y,color,delta=false)=>`<text x="14" y="${y}" fill="${color}" font-size="13">${esc(label)}</text><text data-readout="${key}" data-value="${Number.isFinite(n)?n*mult:''}" x="${width-14}" y="${y}" text-anchor="end" fill="${color}" font-size="14" font-weight="600">${esc(delta?signed(n):value(n))}</text>`;
  xml+=cell('a','A 实测'+(state.result.names.A?(visible('a')?'':'（已隐藏）'):'（未导入）'),p.a,54,colors.a);
  xml+=cell('b','B 实测'+(state.result.names.B?(visible('b')?'':'（已隐藏）'):'（未导入）'),p.b,79,colors.b);
  xml+=cell('correctedA','A − I_g'+(state.result.names.A?(visible('ca')?'':'（曲线未启用）'):'（A 未导入）'),error.correctedA,104,colors.ca);
  xml+='<path d="M14 118H386" stroke="#e1e9f0"/>';
  xml+=cell('before','Δy 前 = A − B',error.before,143,'#52687d',true);
  xml+=cell('after','Δy 后 = A − I_g − B',error.after,169,'#008b7b',true);
  const absBefore=Number.isFinite(error.before)?Math.abs(error.before):null,absAfter=Number.isFinite(error.after)?Math.abs(error.after):null;
  xml+=`<text x="14" y="202" fill="#62758a" font-size="12">|Δy| 前 ${esc(value(absBefore))}  ·  后 ${esc(value(absAfter))}</text></g>`;
  overlay.innerHTML=xml;overlay.style.display='';
  el('gaHover').textContent=`t=${p.t.toFixed(4)} s · A ${value(p.a)} · B ${value(p.b)} · A − I_g ${value(error.correctedA)} · Δy 前 ${signed(error.before)} · Δy 后 ${signed(error.after)}${['sum','mean','halfDiff'].filter(visible).map(k=>' · '+short[k]+' '+value(p[k])).join('')} · 模型角度 ${fmt(p.q,3)}° · 力 ${fmt(p.force)} ${D.motors[state.result.config.joint].type==='linear'?'N':'N·m'}`;
 };
 svg.onpointerdown=e=>{const p=local(e);if(e.button!==0||!inside(p))return;down={x:e.clientX,t:toTime(p)};clear();svg.setPointerCapture(e.pointerId);};
 svg.onpointerup=e=>{if(!down)return;const point=local(e),start=down;down=null;if(svg.hasPointerCapture(e.pointerId))svg.releasePointerCapture(e.pointerId);if(!point){clear();return;}const t=toTime(point);if(Math.abs(e.clientX-start.x)>8&&Math.abs(t-start.t)>state.result.step*3){state.view=[Math.min(t,start.t),Math.max(t,start.t)];draw();}else show(e);};
 svg.onpointermove=show;svg.onpointerleave=()=>{if(!down)clear();};svg.onpointercancel=()=>{down=null;clear();};svg.onlostpointercapture=()=>{down=null;};
 svg.ondblclick=()=>{state.view=null;draw();};
}
const positionHoverHelp='悬停查看竖线、A/B 原始位置和位置差 Δ位置 = A − B（保留 5 位小数，显示位数不代表传感器精度）。按与电流图一致的最近分析时间点读取；拖选放大，双击恢复，两图时间范围同步。';
function bindPositionPlot(){
 const svg=el('gaPosition').querySelector('svg');if(!svg)return;
 const result=state.result,r=result.rows,box=JSON.parse(svg.dataset.plot),unit=D.motors[result.config.joint].type==='linear'?'mm':'°';
 const X=t=>box.left+(t-box.xmin)/(box.xmax-box.xmin)*(box.right-box.left);
 const Y=v=>box.top+(box.ymax-v)/(box.ymax-box.ymin)*(box.bottom-box.top);
 const local=e=>{const matrix=svg.getScreenCTM();if(!matrix)return null;const p=svg.createSVGPoint();p.x=e.clientX;p.y=e.clientY;return p.matrixTransform(matrix.inverse());};
 const inside=p=>p&&p.x>=box.left&&p.x<=box.right&&p.y>=box.top&&p.y<=box.bottom;
 const toTime=p=>box.xmin+Math.max(0,Math.min(1,(p.x-box.left)/(box.right-box.left)))*(box.xmax-box.xmin);
 const overlay=document.createElementNS('http://www.w3.org/2000/svg','g');overlay.id='gaPositionCursor';overlay.setAttribute('data-ga-hover','');overlay.setAttribute('pointer-events','none');overlay.style.display='none';svg.append(overlay);
 const clear=()=>{overlay.style.display='none';overlay.replaceChildren();el('gaPositionHover').textContent=positionHoverHelp;};
 let down=null;
 const show=e=>{
  const point=local(e);if(!inside(point)||down){clear();return;}
  const first=Math.max(0,Math.ceil((box.xmin-r[0].t)/result.step-1e-8)),last=Math.min(r.length-1,Math.floor((box.xmax-r[0].t)/result.step+1e-8));
  if(first>last){clear();return;}
  const i=Math.max(first,Math.min(last,Math.round((toTime(point)-r[0].t)/result.step))),p=r[i],x=X(p.t);
  // Use the same gap-aware resampled positions as the comparison and CSV.
  // Missing samples remain missing; current display choices do not affect this plot.
  const delta=Number.isFinite(p.qa)&&Number.isFinite(p.qb)?p.qa-p.qb:null;
  const value=n=>Number.isFinite(n)?fmt(n,5)+' '+unit:'—';
  const signed=n=>Number.isFinite(n)?(n>0?'+':'')+value(n):'—';
  const dots=[{key:'qa',label:'A',v:p.qa,color:colors.a},{key:'qb',label:'B',v:p.qb,color:colors.b}].filter(p=>Number.isFinite(p.v)).map(p=>({...p,y:Y(p.v),text:p.label+' '+value(p.v)}));
  let xml=`<line id="gaPositionCursorGuide" data-time="${p.t}" x1="${x}" x2="${x}" y1="${box.top}" y2="${box.bottom}" stroke="#65778a" stroke-width="1.4" stroke-dasharray="5 4"/>`;
  const labels=dots.map(p=>({...p})).sort((a,b)=>a.y-b.y),spacing=27;
  labels.forEach((p,j)=>{p.labelY=Math.max(box.top+13,p.y,j?labels[j-1].labelY+spacing:-Infinity);});
  for(let j=labels.length-1;j>=0;j--)labels[j].labelY=Math.min(labels[j].labelY,box.bottom-13,j<labels.length-1?labels[j+1].labelY-spacing:Infinity);
  for(const p of labels){const w=p.text.length*7.5+16,lx=x+w+18<=box.right?x+12:x-w-12,near=lx>x?lx:lx+w;
   xml+=`<path d="M${x} ${p.y}L${near} ${p.labelY}" stroke="${p.color}" stroke-width="1"/><rect x="${lx}" y="${p.labelY-11}" width="${w}" height="22" rx="4" fill="white" fill-opacity=".97" stroke="${p.color}" stroke-opacity=".55"/><text x="${lx+8}" y="${p.labelY+4}" fill="${p.color}" font-size="12">${esc(p.text)}</text>`;
  }
  for(const p of dots)xml+=`<circle data-curve="${p.key}" data-value="${p.v}" cx="${x}" cy="${p.y}" r="4.5" fill="white" stroke="${p.color}" stroke-width="2.5"/>`;
  const width=400,height=178,tx=x<(box.left+box.right)/2?box.right-width-10:box.left+10,ty=box.top+12;
  xml+=`<g id="gaPositionCursorPanel" transform="translate(${tx} ${ty})"><rect width="${width}" height="${height}" rx="9" fill="white" fill-opacity=".97" stroke="#b8c8d6"/><text x="14" y="26" fill="#172c40" font-size="15" font-weight="600">t = ${p.t.toFixed(4)} s</text>`;
  const cell=(key,label,n,y,color,isDelta=false)=>`<text x="14" y="${y}" fill="${color}" font-size="13">${esc(label)}</text><text data-readout="${key}" data-value="${Number.isFinite(n)?n:''}" x="${width-14}" y="${y}" text-anchor="end" fill="${color}" font-size="14" font-weight="600">${esc(isDelta?signed(n):value(n))}</text>`;
  const reason=(key,n)=>!result.names[key]?'（未导入）':!Number.isFinite(n)?'（缺测）':'';
  xml+=cell('a','A 原始位置'+reason('A',p.qa),p.qa,54,colors.a);
  xml+=cell('b','B 原始位置'+reason('B',p.qb),p.qb,80,colors.b);
  xml+='<path d="M14 93H386" stroke="#e1e9f0"/>';
  xml+=cell('delta','Δ位置 = A − B',delta,119,'#008b7b',true);
  xml+=cell('absolute','|Δ位置|',Number.isFinite(delta)?Math.abs(delta):null,145,'#52687d');
  xml+='<text x="14" y="167" fill="#62758a" font-size="11">与电流图同一时间网格 · 原始反馈坐标</text></g>';
  overlay.innerHTML=xml;overlay.style.display='';
  el('gaPositionHover').textContent=`t=${p.t.toFixed(4)} s · A 位置 ${value(p.qa)} · B 位置 ${value(p.qb)} · Δ位置（A − B）${signed(delta)} · |Δ位置| ${value(Number.isFinite(delta)?Math.abs(delta):null)}`;
 };
 svg.onpointerdown=e=>{const p=local(e);if(e.button!==0||!inside(p))return;down={x:e.clientX,t:toTime(p)};clear();svg.setPointerCapture(e.pointerId);};
 svg.onpointerup=e=>{if(!down)return;const point=local(e),start=down;down=null;if(svg.hasPointerCapture(e.pointerId))svg.releasePointerCapture(e.pointerId);if(!point){clear();return;}const t=toTime(point);if(Math.abs(e.clientX-start.x)>8&&Math.abs(t-start.t)>result.step*3){state.view=[Math.min(t,start.t),Math.max(t,start.t)];draw();}else show(e);};
 svg.onpointermove=show;svg.onpointerleave=()=>{if(!down)clear();};svg.onpointercancel=()=>{down=null;clear();};svg.onlostpointercapture=()=>{down=null;};
 svg.ondblclick=()=>{state.view=null;draw();};
}
function chartSnapshot(){const svg=el('gaMainChart').querySelector('svg').cloneNode(true);svg.querySelectorAll('[data-ga-hover]').forEach(node=>node.remove());return svg.outerHTML;}
function download(blob,name){const a=document.createElement('a'),url=URL.createObjectURL(blob);a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),10000);}
function basename(){return '重力分析_'+defaults.motors[state.result.config.joint].name+'_'+new Date().toISOString().slice(0,10);}
let positionFullscreen=false;document.addEventListener('fullscreenchange',()=>{const active=document.fullscreenElement===el('gaPositionPanel');if(active!==positionFullscreen){positionFullscreen=active;if(state.result)draw();}});window.addEventListener('resize',()=>{if(positionFullscreen&&state.result)draw();});
el('gaPositionRestore').onclick=()=>{state.view=null;draw();};el('gaPositionFull').onclick=()=>el('gaPositionPanel').requestFullscreen?.().catch(e=>status(e.message,true));
el('gaRestore').onclick=()=>{state.view=null;draw();};el('gaFull').onclick=()=>el('gaMainPanel').requestFullscreen?.().catch(e=>status(e.message,true));
el('gaSVG').onclick=()=>{if(state.result)download(new Blob([chartSnapshot()],{type:'image/svg+xml;charset=utf-8'}),basename()+'.svg');};
el('gaPNG').onclick=async()=>{if(!state.result)return;try{const snapshot=chartSnapshot(),url=URL.createObjectURL(new Blob([snapshot],{type:'image/svg+xml;charset=utf-8'})),img=new Image();await new Promise((resolve,reject)=>{img.onload=resolve;img.onerror=reject;img.src=url;});const canvas=document.createElement('canvas');canvas.width=3200;canvas.height=1220;canvas.getContext('2d').drawImage(img,0,0,3200,1220);URL.revokeObjectURL(url);canvas.toBlob(blob=>{if(blob)download(blob,basename()+'.png');else status('PNG 编码失败',true);});}catch(e){status('PNG 导出失败：'+e.message,true);}};
el('gaCSV').onclick=()=>{if(!state.result)return;const header=['aligned_time_s','A_current_A','B_current_A','model_current_A','A_adjusted_A','B_adjusted_A','residual_before_A','residual_after_A','model_angle_deg','model_force_N_or_Nm','A_position_raw','B_position_raw','A_iq_raw','B_iq_raw','A_host_time_s','B_host_time_s','A_minus_Ig_A','A_plus_B_A','A_plus_B_over_2_A','A_minus_B_over_2_A'];const text='\uFEFF'+header.join(',')+'\r\n'+rows().map(p=>{const e=C.comparison(p);return [p.t,p.a,p.b,p.g,p.ca,p.cb,e.before,e.after,p.q,p.force,p.qa,p.qb,p.rawA,p.rawB,p.hostA,p.hostB,e.correctedA,p.sum,p.mean,p.halfDiff].map(v=>Number.isFinite(v)?String(v):'').join(',');}).join('\r\n');download(new Blob([text],{type:'text/csv;charset=utf-8'}),basename()+'.csv');};
el('gaReport').onclick=()=>{if(!state.result)return;const {rows:r,computed,positionSeries,...meta}=state.result;download(new Blob([JSON.stringify({schema:'a3_gravity_analysis_v1',...meta,visibleRange:state.view||state.result.range,visibleMetrics:C.metrics(rows()),exportedAt:new Date().toISOString(),currentValuesUnit:'A'},null,2)],{type:'application/json'}),basename()+'_配置与指标.json');};
// Expose read-only snapshots for regression tests and reproducible diagnostics.
window.A3GravityAnalysis={getResult:()=>state.result,modelId:D.model_id};
if(new URLSearchParams(location.search).get('view')==='gravity')open();
})();
