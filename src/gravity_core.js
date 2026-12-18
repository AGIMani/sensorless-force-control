/* Offline virtual-work model. Port of a3-gravity-lab/lab/model.py (2026-10-27).
   SI throughout: metres, radians, kg, N / Nm, A. No device transport. */
(function(root){
'use strict';
const dot=(a,b)=>a.reduce((v,x,i)=>v+x*b[i],0), add=(a,b)=>a.map((x,i)=>x+b[i]), sub=(a,b)=>a.map((x,i)=>x-b[i]), mul=(a,k)=>a.map(x=>x*k);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const eye=()=>[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
const mat=(a,b)=>a.map(row=>b[0].map((_,j)=>row.reduce((v,x,k)=>v+x*b[k][j],0)));
const point=(f,v)=>f.slice(0,3).map(row=>dot(row.slice(0,3),v)+row[3]);
const axis=(f,v)=>f.slice(0,3).map(row=>dot(row.slice(0,3),v));
function rotation(n,q){const [x,y,z]=n,c=Math.cos(q),s=Math.sin(q),t=1-c;return [[c+x*x*t,x*y*t-z*s,x*z*t+y*s,0],[y*x*t+z*s,c+y*y*t,y*z*t-x*s,0],[z*x*t-y*s,z*y*t+x*s,c+z*z*t,0],[0,0,0,1]];}
function baseRotation(pose,convention){const a=pose.map(x=>x*Math.PI/180);if(a.length!==3||!a.every(Number.isFinite))throw Error('手掌姿态必须为三个有限角度');const rz=rotation([0,0,1],a[0]);if(convention==='A2')return mat(mat(rz,rotation([1,0,0],a[1])),rotation([0,1,0],a[2]));if(convention==='ZYX')return mat(mat(rz,rotation([0,1,0],a[1])),rotation([1,0,0],a[2]));throw Error('未知姿态约定');}
class GravityModel{
 constructor(d){this.d=d;this.linear=d.motors.map(p=>p.type==='linear');this.zero=Array(20).fill(0);this.direction=Array(20).fill(1);this.max=d.upper.slice();for(let k=0;k<20;k++)if(this.linear[k]){this.zero[k]=this.loop(k,0).stroke;const end=this.loop(k,d.upper[k]).stroke;this.direction[k]=Math.sign(end-this.zero[k]);this.max[k]=Math.abs(end-this.zero[k]);}}
 loop(k,q){const p=this.d.loops[this.d.motors[k].loopIndex-1],h=p.H_parent_m,a0=p.A0_parent_m,b0=p.B0_parent_m,n=p.axis_parent,u=p.slide_axis_parent;
  const v=sub(b0,h),c=Math.cos(q),s=Math.sin(q),b=add(h,add(add(mul(v,c),mul(cross(n,v),s)),mul(n,dot(n,v)*(1-c)))),bq=cross(n,sub(b,h)),delta=sub(a0,b),du=dot(delta,u);
  const disc=du*du-dot(delta,delta)+p.rod_length_m**2;if(disc< -1e-12)throw Error('连杆闭环不可达');const rt=Math.sqrt(Math.max(disc,0));if(rt<1e-12)throw Error('连杆奇异点');
  const stroke=-du+p.assembly_root_sign*rt,dd=-dot(bq,u),ds=-dd+p.assembly_root_sign*(2*du*dd+2*dot(delta,bq))/(2*rt),a=add(a0,mul(u,stroke)),initial=sub(b0,a0),now=sub(b,a),nowq=sub(bq,mul(u,ds));
  const y=dot(n,cross(initial,now)),z=dot(initial,now),dy=dot(n,cross(initial,nowq)),dz=dot(initial,nowq);
  return {stroke,phi:Math.atan2(y,z),ds,dphi:(z*dy-y*dz)/(z*z+y*y)};
 }
 fromAngle(k,q){return this.linear[k]?this.direction[k]*(this.loop(k,q).stroke-this.zero[k]):q;}
 fromInput(k,x,tolerance=0){const lo=this.linear[k]?0:this.d.lower[k],hi=this.max[k];if(!Number.isFinite(x)||x<lo-tolerance||x>hi+tolerance)throw Error(this.d.names[k]+' 反馈超出重力模型范围');x=Math.max(lo,Math.min(hi,x));if(!this.linear[k])return x;const target=this.zero[k]+this.direction[k]*x;let a=this.d.lower[k],b=this.d.upper[k];for(let i=0;i<34;i++){const m=(a+b)/2;if((this.loop(k,m).stroke<target)===(this.direction[k]>0))a=m;else b=m;}return (a+b)/2;}
 evaluate(q,pose=[0,90,0],convention='A2',extra=[]){const d=this.d,t=d.tree;if(q.length!==20||q.some((v,i)=>!Number.isFinite(v)||v<d.lower[i]-1e-9||v>d.upper[i]+1e-9))throw Error('模型角度超范围');
  const states=Array(t.nq).fill(0),jac=Array.from({length:t.nq},()=>Array(20).fill(0));
  d.motors.forEach((p,k)=>{const oi=p.outputStateIndex-1;states[oi]=q[k];if(this.linear[k]){const z=this.loop(k,q[k]),si=p.sliderStateIndex-1,ri=p.rodStateIndex-1;if(Math.abs(z.ds)<1e-12)throw Error('闭环雅可比奇异');states[si]=z.stroke;states[ri]=z.phi;jac[oi][k]=this.direction[k]/z.ds;jac[si][k]=this.direction[k];jac[ri][k]=this.direction[k]*z.dphi/z.ds;}else jac[oi][k]=1;});
  const tf=t.links.map(eye),origins=[],axes=[];tf[t.rootIndex-1]=baseRotation(pose,convention);
  for(const ji of t.topologicalJointIndices){const i=ji-1,j=t.joints[i],f=mat(tf[j.parentIndex-1],j.origin),m=eye();origins[i]=point(f,[0,0,0]);axes[i]=axis(f,j.axis);let motion=m;if(j.qIndex>0){if(j.type==='prismatic')for(let b=0;b<3;b++)m[b][3]=j.axis[b]*states[j.qIndex-1];else motion=rotation(j.axis,states[j.qIndex-1]);}tf[j.childIndex-1]=mat(f,motion);}
  const parts=d.mass.parts.concat(extra.map(p=>{if(!Number.isInteger(p.link)||p.link<0||p.link>=tf.length||!Number.isFinite(p.mass_kg)||p.mass_kg<0||p.com_m?.length!==3||!p.com_m.every(Number.isFinite))throw Error('附加质量配置无效');return {linkIndex:p.link+1,mass:p.mass_kg,comZero:p.com_m};}));
  const native=Array(t.nq).fill(0);let energy=0;
  for(const p of parts){const li=p.linkIndex-1,w=point(tf[li],p.comZero);energy+=p.mass*9.80665*w[2];for(let a=0;a<t.activeJointIndices.length;a++){const ji=t.activeJointIndices[a]-1;if(t.downstream[ji][li])native[a]+=p.mass*9.80665*(t.joints[ji].type==='prismatic'?axes[ji][2]:cross(axes[ji],sub(w,origins[ji]))[2]);}}
  const effort=Array(20).fill(0);for(let a=0;a<t.nq;a++)for(let k=0;k<20;k++)effort[k]+=jac[a][k]*native[a];return {effort,energy,states};
 }
}
const median=a=>{const s=a.filter(Number.isFinite).sort((a,b)=>a-b);return s.length?s.length%2?s[s.length>>1]:(s[s.length/2-1]+s[s.length/2])/2:NaN;};
const valid=(m,k)=>!!m&&m.valid!==false&&m.field_validity?.[k]!==false&&Number.isFinite(m[k]);
function currentScale(meta,id,mode='auto',custom=1){if(mode==='custom'){if(!Number.isFinite(custom)||custom===0)throw Error('自定义电流比例必须非零');return {scale:custom,zero:0,polarity:1,basis:'用户自定义 A/原始单位'};}if(mode==='A'||mode==='mA')return {scale:mode==='A'?1:.001,zero:0,polarity:1,basis:'用户指定 '+mode};
 const u=meta.units?.current_by_motor?.[id]?.iq_meas;
 if(u?.raw_unit==='A')return {scale:1,zero:u.raw_zero_offset??0,polarity:u.polarity??1,basis:'文件标记 A'};
 if(u?.raw_unit==='mA')return {scale:.001,zero:u.raw_zero_offset??0,polarity:u.polarity??1,basis:'文件标记 mA'};
 if(Number.isFinite(u?.a_per_raw_unit)&&u.a_per_raw_unit!==0)return {scale:u.a_per_raw_unit,zero:u.raw_zero_offset??0,polarity:u.polarity??1,basis:'文件 A/原始单位标度'};
 if(mode==='auto'&&!/^AA55-H7-self18-MIT2/.test(meta.session?.protocol_version||meta.session?.protocol||meta.units?.protocol||'' )&&!['dexhand_state_capture_v1','a3_network_capture_v1'].includes(meta.schema))throw Error('未知电流单位，请指定换算');
 const rotary=['S06','S07','S14','S15'].includes(id),mit=id.startsWith('MIT');return {scale:mit?1:rotary?1/819:.001374,zero:0,polarity:1,basis:mit?'H7 MIT 已解码为 A':rotary?'原重力上位机：原始 Iq / 819 A':'原重力上位机：原始 Iq × 0.001374 A'};
}
function motionWindow(samples,index,threshold){
 // Position-only onset: no current matching / time warping can bias the fit.
 const a=samples.filter(s=>Number.isFinite(s.p[index]));if(a.length<6)throw Error('该关节有效位置帧不足');
 const dt=median(a.slice(1).map((s,i)=>s.t-a[i].t).filter(x=>x>0)),span=a.at(-1).t-a[0].t;
 const baseline=a.filter(s=>s.t<=a[0].t+Math.min(.4,span*.08)),base=median(baseline.map(s=>s.p[index])),noise=1.4826*median(baseline.map(s=>Math.abs(s.p[index]-base))),gate=Math.max(threshold,6*noise);
 let first=-1;for(let i=1;i<a.length-2;i++){const group=a.slice(i,i+3);if(group.every(s=>Math.abs(s.p[index]-base)>gate)&&group.every((s,k)=>!k||(s.segment===group[k-1].segment&&s.t>group[k-1].t&&s.t-group[k-1].t<=dt*1.8))){first=Math.max(0,i-1);break;}}
 if(first<0)return {start:null,end:null,gate,noise,dt,reason:'未检测到可靠运动，请选运动关节或手动填写区间'};
 const tail=a.filter(s=>s.t>=a.at(-1).t-Math.min(.4,span*.08)),last=median(tail.map(s=>s.p[index])),tailSpan=tail.reduce((v,s)=>Math.max(v,s.p[index]),-Infinity)-tail.reduce((v,s)=>Math.min(v,s.p[index]),Infinity),settled=tailSpan<=2*gate;let end=a.length-1;
 if(settled)for(let i=a.length-4;i>first;i--)if(a.slice(i,i+3).every(s=>Math.abs(s.p[index]-last)>gate)){end=Math.min(a.length-1,i+3);break;}
 return {start:a[first].t,end:a[end].t,gate,noise,dt,reason:settled?'位置持续越过噪声阈值；结束点为末段静止前':'末段未稳定，终点保留到记录末尾'};
}
function interpolate(a,t,key,maxGap){let lo=0,hi=a.length;while(lo<hi){const m=(lo+hi)>>1;if(a[m].t<t)lo=m+1;else hi=m;}const b=a[lo];if(b&&Math.abs(b.t-t)<1e-8)return Number.isFinite(b[key])?b[key]:null;const p=a[lo-1];if(!p||!b||p.segment!==b.segment||b.t-p.t>maxGap||b.t<=p.t||!Number.isFinite(p[key])||!Number.isFinite(b[key]))return null;return p[key]+(b[key]-p[key])*(t-p.t)/(b.t-p.t);}
function smooth(points,tau,maxGap){let prev=null;return points.map(p=>{const ok=Number.isFinite(p.i),reset=!prev||p.segment!==prev.segment||p.t<=prev.t||p.t-prev.t>maxGap;const value=ok?(tau>0&&!reset?prev.value+(-Math.expm1(-(p.t-prev.t)/tau))*(p.i-prev.value):p.i):null;prev=ok?{...p,value}:null;return {...p,i:value};});}
// Error definitions are independent of optional plotted curves. In particular,
// displaying both A-Ig and B+Ig must never subtract gravity twice in the metrics.
const comparisonDefinition={before:'A − B',after:'A − I_g − B',reference:'A − I_g'};
function comparison(r){const correctedA=Number.isFinite(r.a)&&Number.isFinite(r.g)?r.a-r.g:null;return {correctedA,before:Number.isFinite(r.a)&&Number.isFinite(r.b)?r.a-r.b:null,after:Number.isFinite(correctedA)&&Number.isFinite(r.b)?correctedA-r.b:null};}
function metrics(rows){const a=rows.filter(r=>['a','b','g'].every(k=>Number.isFinite(r[k])));if(!a.length)return {n:0};const n=a.length,mean=x=>x.reduce((a,b)=>a+b,0)/n,values=a.map(comparison),raw=values.map(r=>r.before),err=values.map(r=>r.after),rmse=x=>Math.sqrt(mean(x.map(v=>v*v))),avg=mean(values.map(r=>r.correctedA)),den=values.reduce((s,r)=>s+(r.correctedA-avg)**2,0),xbar=mean(a.map(r=>r.g)),ybar=mean(raw),xx=a.reduce((s,r)=>s+(r.g-xbar)**2,0),xy=a.reduce((s,r)=>s+(r.g-xbar)*(r.a-r.b-ybar),0),slope=xx>1e-16?xy/xx:null,intercept=slope===null?null:ybar-slope*xbar,yy=raw.reduce((s,y)=>s+(y-ybar)**2,0),rawRMSE=rmse(raw),newRMSE=rmse(err),positions=a.filter(r=>Number.isFinite(r.qa)&&Number.isFinite(r.qb));
 return {n,rawRMSE,rmse:newRMSE,mae:mean(err.map(Math.abs)),bias:mean(err),max:err.reduce((a,v)=>Math.max(a,Math.abs(v)),0),r2:den>1e-16?1-n*newRMSE**2/den: null,improvement:rawRMSE>1e-12?100*(1-newRMSE/rawRMSE):null,slope,intercept,fitR2:xx>1e-16&&yy>1e-16?xy*xy/(xx*yy):null,positionRMSE:positions.length?Math.sqrt(positions.reduce((s,r)=>s+(r.qa-r.qb)**2,0)/positions.length):null};
}
root.GravityCore={GravityModel,median,valid,currentScale,motionWindow,interpolate,smooth,metrics,comparison,comparisonDefinition,baseRotation};
if(typeof module!=='undefined')module.exports=root.GravityCore;
})(typeof globalThis!=='undefined'?globalThis:this);
