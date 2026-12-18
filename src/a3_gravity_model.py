"""Native 54-link model; analytic closed-loop state Jacobian, virtual work.

Model coordinates: positive linear travel in metres, native rotary radians.
Ported from the supplied MATLAB functions, not the historical platform model.
"""
from pathlib import Path
import json
import numpy as np

ROOT=Path(__file__).resolve().parent
G=9.80665

def rotation(n,q):
    n=np.asarray(n,dtype=float); x,y,z=n
    w=np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
    return np.eye(3)+np.sin(q)*w+(1-np.cos(q))*(w@w)

def base_rotation(pose,convention='A2'):
    a=np.radians(np.asarray(pose,dtype=float))
    if a.shape!=(3,) or not np.isfinite(a).all(): raise ValueError('姿态必须是三个有限角度')
    rz=rotation([0,0,1],a[0])
    if convention=='A2': return rz@rotation([1,0,0],a[1])@rotation([0,1,0],a[2])
    if convention=='ZYX': return rz@rotation([0,1,0],a[1])@rotation([1,0,0],a[2])
    raise ValueError('未知姿态约定')

class Model:
    def __init__(self,path=ROOT/'gravity_model.json'):
        self.data=json.loads(Path(path).read_text(encoding='utf-8'))
        d=self.data; self.names=d['names']; self.motors=d['motors']; self.tree=d['tree']
        self.lower=np.array(d['lower']); self.upper=np.array(d['upper']); self.n=20
        self.linear=np.array([x['type']=='linear' for x in self.motors])
        self.li=np.flatnonzero(self.linear); self.ri=np.flatnonzero(~self.linear)
        loops=[d['loops'][int(self.motors[i]['loopIndex'])-1] for i in self.li]
        self.h,self.a0,self.b0,self.axis,self.u=[np.array([x[k] for x in loops],float) for k in
            ['H_parent_m','A0_parent_m','B0_parent_m','axis_parent','slide_axis_parent']]
        self.length=np.array([x['rod_length_m'] for x in loops]); self.branch=np.array([x['assembly_root_sign'] for x in loops])
        self.zero=np.zeros(20); self.zero[self.li]=self.loop(np.zeros(14))[0]
        endpoint=self.loop(self.upper[self.li])[0]; self.direction=np.ones(20)
        self.direction[self.li]=np.sign(endpoint-self.zero[self.li])
        self.xlower=self.lower.copy(); self.xupper=self.upper.copy()
        self.xlower[self.li]=0; self.xupper[self.li]=abs(endpoint-self.zero[self.li])
        self.joints=self.tree['joints']; self.order=np.array(self.tree['topologicalJointIndices'],int)-1
        self.active=np.array(self.tree['activeJointIndices'],int)-1
        self.downstream=np.array(self.tree['downstream'],bool)
        self.jorig=np.array([j['origin'] for j in self.joints]); self.jaxis=np.array([j['axis'] for j in self.joints],float)
        self.prismatic=np.array([self.joints[i]['type']=='prismatic' for i in self.active])
        self.parts=d['mass']['parts']; self.unknown=d['mass']['unknownParts']

    def loop(self,q):
        v=self.b0-self.h; c=np.cos(q)[:,None]; s=np.sin(q)[:,None]
        b=self.h+v*c+np.cross(self.axis,v)*s+self.axis*np.sum(self.axis*v,axis=1)[:,None]*(1-c)
        bq=np.cross(self.axis,b-self.h); delta=self.a0-b; dot=np.sum(delta*self.u,axis=1)
        disc=dot*dot-np.sum(delta*delta,axis=1)+self.length**2
        if np.any(disc < -1e-12): raise ValueError('姿态无法满足连杆闭环')
        root=np.sqrt(np.maximum(disc,0))
        if np.any(root<1e-12): raise ValueError('连杆处于装配奇异点')
        stroke=-dot+self.branch*root
        dd=-np.sum(bq*self.u,axis=1); ddisc=2*dot*dd+2*np.sum(delta*bq,axis=1)
        ds=-dd+self.branch*ddisc/(2*root)
        a=self.a0+self.u*stroke[:,None]; initial=self.b0-self.a0; now=b-a; nowq=bq-self.u*ds[:,None]
        y=np.sum(self.axis*np.cross(initial,now),axis=1); z=np.sum(initial*now,axis=1)
        dy=np.sum(self.axis*np.cross(initial,nowq),axis=1); dz=np.sum(initial*nowq,axis=1)
        return stroke,np.arctan2(y,z),ds,(z*dy-y*dz)/(z*z+y*y),a,b

    def check_q(self,q):
        q=np.asarray(q,dtype=float)
        if q.shape!=(20,) or not np.isfinite(q).all(): raise ValueError('需要20个有限关节角')
        bad=(q<self.lower-1e-9)|(q>self.upper+1e-9)
        if bad.any(): raise ValueError('关节角超出模型范围：'+self.names[np.flatnonzero(bad)[0]])
        return np.clip(q,self.lower,self.upper)

    def from_angles(self,q):
        q=self.check_q(q); x=q.copy(); x[self.li]=self.direction[self.li]*(self.loop(q[self.li])[0]-self.zero[self.li])
        return x

    def from_inputs(self,x):
        x=np.asarray(x,float)
        if x.shape!=(20,) or not np.isfinite(x).all(): raise ValueError('需要20个有限电机坐标')
        bad=(x<self.xlower-2e-7)|(x>self.xupper+2e-7)
        if bad.any(): raise ValueError('反馈行程超出新模型范围：'+self.names[np.flatnonzero(bad)[0]])
        x=np.clip(x,self.xlower,self.xupper); target=self.zero[self.li]+self.direction[self.li]*x[self.li]
        lo=self.lower[self.li].copy(); hi=self.upper[self.li].copy(); increasing=self.direction[self.li]>0
        # Vectorized bisection is branch-stable and reproduces the MATLAB solve.
        for _ in range(34):
            mid=(lo+hi)/2; below=(self.loop(mid)[0]<target)==increasing
            lo=np.where(below,mid,lo); hi=np.where(below,hi,mid)
        q=x.copy(); q[self.li]=(lo+hi)/2
        return q

    def states(self,q):
        q=self.check_q(q); stroke,phi,ds,dphi,a,b=self.loop(q[self.li])
        states=np.zeros(int(self.tree['nq'])); jac=np.zeros((len(states),20)); lp=0
        for k,p in enumerate(self.motors):
            oi=int(p['outputStateIndex'])-1; states[oi]=q[k]
            if self.linear[k]:
                si=int(p['sliderStateIndex'])-1; ri=int(p['rodStateIndex'])-1
                states[si]=stroke[lp]; states[ri]=phi[lp]
                if abs(ds[lp])<1e-12: raise ValueError('闭环雅可比奇异')
                jac[oi,k]=self.direction[k]/ds[lp]; jac[si,k]=self.direction[k]
                jac[ri,k]=self.direction[k]*dphi[lp]/ds[lp]; lp+=1
            else: jac[oi,k]=1
        return states,jac

    def fk(self,states,pose,convention):
        tf=np.tile(np.eye(4),(len(self.tree['links']),1,1)); tf[int(self.tree['rootIndex'])-1,:3,:3]=base_rotation(pose,convention)
        origins=np.zeros((len(self.joints),3)); axes=np.zeros_like(origins)
        for i in self.order:
            j=self.joints[i]; f=tf[int(j['parentIndex'])-1]@self.jorig[i]
            origins[i]=f[:3,3]; axes[i]=f[:3,:3]@self.jaxis[i]; mot=np.eye(4)
            qi=int(j['qIndex'])-1
            if qi>=0:
                if j['type']=='prismatic': mot[:3,3]=self.jaxis[i]*states[qi]
                else: mot[:3,:3]=rotation(self.jaxis[i],states[qi])
            tf[int(j['childIndex'])-1]=f@mot
        return tf,origins,axes

    def evaluate(self,q,pose=(0,90,0),convention='A2',extra_mass=()):
        q=self.check_q(q); states,jac=self.states(q); tf,origins,axes=self.fk(states,pose,convention)
        parts=list(self.parts)
        for item in extra_mass:
            mass=float(item['mass_kg']); com=np.asarray(item['com_m'],float); link=int(item['link'])
            if not np.isfinite(mass) or mass<0 or com.shape!=(3,) or not np.isfinite(com).all() or not 0<=link<len(tf):
                raise ValueError('附加质量或质心配置无效')
            parts.append(dict(linkIndex=link+1,mass=mass,comZero=com))
        link=np.array([int(p['linkIndex'])-1 for p in parts]); masses=np.array([p['mass'] for p in parts])
        local=np.array([p['comZero'] for p in parts]); world=np.einsum('pij,pj->pi',tf[link,:3,:3],local)+tf[link,:3,3]
        lever=world[None,:,:]-origins[self.active,None,:]
        jz=np.cross(axes[self.active,None,:],lever)[:,:,2]
        jz[self.prismatic]=axes[self.active[self.prismatic],2,None]
        jz*=self.downstream[self.active][:,link]
        effort=jac.T@(jz@(masses*G))
        known=jac.T@(jz[:,:len(self.parts)]@(masses[:len(self.parts)]*G))
        return dict(q=q,x=self.from_angles(q),states=states,effort=effort,known_effort=known,
                    transforms=tf,energy=float(np.sum(masses*G*world[:,2])),mass_kg=float(masses.sum()),state_jacobian=jac)
