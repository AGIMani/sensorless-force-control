"""Acknowledged group short hold over existing unicast firmware interfaces."""
from collections import deque
from dataclasses import dataclass, field
import math
import struct
import threading
import time

STATES=('ACTIVE','HIZ_HOLD','SHORT_HOLD','TRANSITION','DISABLED')
REASONS=('none','new_target','slip','inhibited','mode_change')
REASON_LABELS={'new_target':'目标位置改变','slip':'位置偏差超限',
               'inhibited':'保护或控制条件不满足','mode_change':'持位模式切换',
               'unknown':'未知退出原因'}
HOLD_LABELS={mid:f'{finger} {joint}'
    for finger,mids in (('食指',('S13','S12','S11')),('中指',('S10','S09','S08')),
                        ('无名指',('S05','S04','S03')),('小指',('S02','S01','S00')))
    for mid,joint in zip(mids,('MCP','PIP','DIP'))}


def hold_options(raw=None):
    raw={} if raw is None else raw
    if not isinstance(raw,dict): raise ValueError('短接持位设置必须为对象')
    mids=raw.get('motors',[raw.get('motor','S13')])
    if (not isinstance(mids,(list,tuple)) or
        any(not isinstance(mid,str) or mid not in HOLD_LABELS for mid in mids) or len(set(mids))!=len(mids)):
        raise ValueError('短接持位请选择四指 MCP/PIP/DIP，不能包含重复或无效电机')
    value=raw.get('exit_mm',.3)
    try:
        if isinstance(value,bool): raise ValueError()
        value=float(value)
        if not math.isfinite(value) or not .1<=value<=5.: raise ValueError()
    except (ValueError,TypeError,OverflowError):
        raise ValueError('短接退出误差必须是 0.10～5.00 mm 的有限数值') from None
    return dict(motors=[mid for mid in HOLD_LABELS if mid in mids],exit_mm=value)


def decode_hold(raw):
    if len(raw)<4:return None
    word=int.from_bytes(raw[:4],'little')
    if word>>16!=0x484C:return None
    state,reason=word&15,(word>>4)&15
    return dict(hold_state=STATES[state] if state<len(STATES) else 'UNKNOWN',
        hold_exit_reason=REASONS[reason] if reason<len(REASONS) else 'unknown',
        hold_event_mod256=(word>>8)&255,iq_observable=state==0,hold_status_word=word)


def settled(samples,now):
    rows=[s for s in samples if 0<=now-s['at']<=.6]
    if len(rows)<5 or now-rows[-1]['at']>.3 or rows[-1]['at']-rows[0]['at']<.3:return False
    if any(not s['online'] or not s['diag'] or s['diag']['hold_state']!='ACTIVE' or
        not math.isfinite(s['pos']) or not math.isfinite(s['ref']) or abs(s['pos']-s['ref'])>.1 for s in rows):return False
    return max(s['ref'] for s in rows)-min(s['ref'] for s in rows)<.0001 and max(s['pos'] for s in rows)-min(s['pos'] for s in rows)<=.1


@dataclass
class HoldAxis:
    samples: deque=field(default_factory=lambda:deque(maxlen=400))
    ack: object=None
    pending: object=None
    effective_mm: object=None
    unresolved: bool=False
    since: float=0.
    short_seen: bool=False
    confirmed_mode: object=None
    needs_restore: bool=False
    notice: str=''
    failure: str=''


class HoldController:
    """Methods may run on UI/RX threads; send is short, synchronous and unicast.

    send(client, fun, payload, audit) must reject a changed/blocked connection.
    The numerical/position sender and capture lifecycle are never owned here.
    """
    def __init__(self,send,*,clock=time.perf_counter,phase_ok=lambda:True,event=lambda *args:None):
        self.send,self.clock,self.phase_ok,self.event=send,clock,phase_ok,event
        self.lock=threading.RLock()
        self.axes={mid:HoldAxis() for mid in HOLD_LABELS}
        self.selected=('S13',)
        self.client=None;self.blocked=False;self.token=0;self.tick_key=None
        self.operation=None;self.notice='';self.readback=None;self.result=None

    def _locked(self):
        return self.operation is not None or any(a.unresolved or a.pending for a in self.axes.values())

    def select(self,motors):
        mids=tuple(hold_options({'motors':list(motors)})['motors'])
        with self.lock:
            if self._locked():raise ValueError('请先恢复本组闭环并等待确认，再修改选择或读取方案')
            self.selected=mids
            self.notice='';self.result=None

    def set_connection(self,client,blocked=False):
        with self.lock:
            if client is not self.client or (blocked and not self.blocked):
                if self.operation:self.notice='连接或升级状态已切换，未完成操作已取消；未确认轴仍锁定'
                self.operation=None;self.tick_key=None;self.readback=None;self.result=None
                for axis in self.axes.values():
                    axis.samples.clear();axis.ack=None;axis.pending=None;axis.effective_mm=None
                    axis.short_seen=False;axis.confirmed_mode=None
                    if axis.unresolved:axis.needs_restore=True
            self.client,self.blocked=client,blocked

    def _link_ok(self,client):
        if client is None or client is not self.client or self.blocked:
            raise ValueError('请保持正常连接，退出升级状态')

    def _ready(self,motors):
        if not motors:raise ValueError('请至少勾选一个直线电机')
        if not self.phase_ok():raise ValueError('请先停止往复并等待持续保持、稳定到位')
        now=self.clock()
        bad=[mid for mid in motors if not settled(self.axes[mid].samples,now)]
        if bad:raise ValueError('以下电机未在线稳定到位至少 0.3 秒：'+'、'.join(bad))

    def configure(self,exit_mm=.3,*,arm=False,read=False):
        cfg=hold_options({'motors':list(self.selected),'exit_mm':.3 if read else exit_mm})
        with self.lock:
            self._link_ok(self.client)
            if self._locked():raise ValueError('请先恢复本组闭环并等待确认')
            mids=tuple(cfg['motors'])
            if not mids:raise ValueError('请至少勾选一个直线电机')
            if arm:self._ready(mids)
            self.readback=None;self.result=None
            for mid in mids:
                self.axes[mid].notice='';self.axes[mid].failure=''
            self.operation=dict(phase='config',client=self.client,motors=mids,queue=deque(mids),
                current=None,arm=arm,read=read,exit_mm=cfg['exit_mm'],attempted=[],waiting=None)
            self.notice='正在逐轴确认退出误差'
            try:self._next_config()
            except Exception as exc:
                self.operation=None;self.notice=str(exc);raise

    def _next_config(self):
        op=self.operation
        if not op['queue']:
            op['current']=None
            if not op['arm']:
                if op['read']:self.readback={mid:self.axes[mid].effective_mm for mid in op['motors']}
                self.notice='全部所选电机参数已确认';self.operation=None;return
            self._ready(op['motors']);self._link_ok(op['client'])
            op.update(phase='arming',queue=deque(op['motors']))
            self._next_arm();return
        mid=op['queue'].popleft();bus,node=divmod(int(mid[1:]),8);node+=1
        self.token=(self.token+1)&255;cmd=0 if op['read'] else 1;stamp=self.clock()
        op['current']=dict(mid=mid,cmd=cmd,token=self.token,sent=stamp,deadline=stamp+.15,reply=None)
        self._link_ok(op['client'])
        try:self.send(op['client'],0x2E,bytes((bus,node,cmd,self.token))+struct.pack('<f',0. if op['read'] else op['exit_mm']),
                      dict(motor=mid,operation='query_exit_mm' if op['read'] else 'set_exit_mm',exit_mm=op['exit_mm']))
        except Exception as exc:raise RuntimeError(f'{mid} 参数发送失败：{exc}') from exc

    def _send_mode(self,mid,cmd,client):
        self._link_ok(client)
        axis=self.axes[mid];stamp=self.clock()
        # Set before writing: an exception can mean a partially delivered request.
        axis.pending=(cmd,stamp);axis.ack=None;axis.notice='等待短接确认' if cmd==3 else '等待恢复闭环确认'
        axis.confirmed_mode=None
        if cmd==3:
            axis.unresolved=True;axis.since=stamp;axis.short_seen=False;axis.failure=''
        bus,node=divmod(int(mid[1:]),8);node+=1
        self.send(client,0x21,bytes((bus,node,cmd,3)),dict(motor=mid,mode='short' if cmd==3 else 'active',exit_mm=axis.effective_mm))

    def _next_arm(self):
        op=self.operation
        if op['queue']:
            mid=op['queue'].popleft()
            try:
                self._ready((mid,))
                op['attempted'].append(mid);op['waiting']=mid;op['waiting_sent']=self.clock()
                self._send_mode(mid,3,op['client'])
            except Exception as exc:self._rollback(f'{mid} 开启失败：{exc}',preserve_confirmed=self.phase_ok())
        else:
            op['waiting']=None;op['phase']='confirming'

    def _rollback(self,reason,*,preserve_confirmed=False):
        op=self.operation
        attempted=tuple(op.get('attempted',())) if op else ()
        client=op['client'] if op else self.client
        kept=[];now=self.clock()
        if preserve_confirmed:
            for mid in attempted:
                axis=self.axes[mid];last=self._fresh(axis,now)
                if (axis.pending is None and axis.confirmed_mode==3 and last and
                    last['diag'] and last['diag']['hold_state']=='SHORT_HOLD'):
                    kept.append(mid)
        mids=tuple(mid for mid in attempted if mid not in kept)
        for mid in mids:
            if not self.axes[mid].failure:self.axes[mid].failure=reason
        self.notice=reason+'；已取消剩余开启，并请求恢复'+('未确认轴；已确认轴继续短接' if kept else '已尝试的轴')
        self.result=dict(kind='partial' if kept else 'restore',motors=mids,kept=tuple(kept),prefix=reason+'；') if attempted else None
        self.operation=dict(phase='restore',client=client,motors=mids,queue=deque(mids)) if mids else None

    def restore(self):
        with self.lock:
            mids=tuple(mid for mid in HOLD_LABELS if mid in self.selected or self.axes[mid].unresolved or self.axes[mid].pending)
            self.operation=None;self.readback=None
            self._link_ok(self.client)
            if not mids:raise ValueError('请至少勾选一个直线电机')
            self.notice='正在恢复所选电机闭环'
            self.result=dict(kind='restore',motors=mids,prefix='')
            self.operation=dict(phase='restore',client=self.client,motors=mids,queue=deque(mids))
            self._next_restore()

    def _next_restore(self):
        op=self.operation
        if op['queue']:
            mid=op['queue'].popleft()
            try:self._send_mode(mid,4,op['client'])
            except Exception as exc:
                self.axes[mid].notice=f'恢复发送失败：{exc}'
                self.notice+=f'；{mid} 恢复发送失败'
        else:self.operation=None

    def observe(self,fun,payload,at):
        with self.lock:
            if self.client is None or self.blocked:return
            if fun==0x2E and len(payload)==18:
                op=self.operation;p=op.get('current') if op and op['phase']=='config' else None
                if p:
                    bus,node=divmod(int(p['mid'][1:]),8);node+=1
                    if (p['sent']<=at<=p['deadline'] and payload[:5]==bytes((bus,node,node,2,1)) and
                        payload[6:10]==bytes((p['token'],p['cmd'],72,67))):
                        p['reply']=(payload[5],struct.unpack_from('<f',payload,10)[0],payload[17])
            elif fun==0x21 and len(payload)==5 and payload[2] in (3,4) and payload[3:]==bytes((3,2)):
                bus,node=payload[:2]
                mid=f'S{bus*8+node-1:02d}'
                if bus in (0,1) and 1<=node<=6 and mid in self.axes:
                    axis=self.axes[mid]
                    if axis.pending and payload[2]==axis.pending[0] and at>=axis.pending[1]:
                        axis.ack=(payload[2],at)
            elif fun==2 and len(payload) in (444,484):
                key=struct.unpack_from('<HHI',payload,0)
                if key==self.tick_key:return
                self.tick_key=key;mask=struct.unpack_from('<I',payload,8)[0]
                for mid,axis in self.axes.items():
                    slot=int(mid[1:]);raw=payload[12+slot*24:36+slot*24]
                    _,pos,iq,iqref,ref=struct.unpack_from('<5f',raw)
                    axis.samples.append(dict(at=at,online=bool(mask&(1<<slot)),diag=decode_hold(raw),pos=pos,ref=ref))

    def _fresh(self,axis,now):
        last=axis.samples[-1] if axis.samples else None
        if last and last['online'] and self.client is not None and not self.blocked and 0<=now-last['at']<.3:return last
        return None

    def _update_axes(self,now):
        failed=[]
        for mid,axis in self.axes.items():
            if mid not in self.selected and not axis.unresolved and not axis.pending:continue
            last=self._fresh(axis,now);diag=last['diag'] if last else None;state=diag['hold_state'] if diag else None
            if state and ((axis.confirmed_mode==3 and state!='SHORT_HOLD') or (axis.confirmed_mode==4 and state!='ACTIVE')):
                axis.confirmed_mode=None
            if state in ('SHORT_HOLD','TRANSITION'):
                axis.unresolved=True;axis.since=max(axis.since,last['at']);axis.short_seen=True
            if axis.pending:
                cmd,sent=axis.pending;ack=axis.ack
                expected='SHORT_HOLD' if cmd==3 else 'ACTIVE'
                if ack and ack[0]==cmd and ack[1]>=sent and state==expected and last['at']>=ack[1]:
                    axis.pending=None;axis.notice='';axis.confirmed_mode=cmd
                elif now-sent>2.:
                    axis.pending=None;axis.notice='命令未确认，选择仍锁定；可再次请求恢复'
                    if cmd==3:
                        detail=('未收到命令应答' if not ack else '未确认驱动短接状态')
                        if diag and diag['hold_exit_reason'] in REASON_LABELS:
                            detail+='，'+REASON_LABELS[diag['hold_exit_reason']]
                        axis.failure='2 秒内短接未确认：'+detail
                        failed.append(mid)
            if not axis.pending and diag and last['at']>=axis.since:
                restored=axis.confirmed_mode==4 and state=='ACTIVE'
                exited=restored if axis.needs_restore else state in ('HIZ_HOLD','DISABLED') or (state=='ACTIVE' and (axis.short_seen or restored))
                if exited:
                    axis.unresolved=False
                    axis.needs_restore=False
        return failed

    def _refresh_result(self,now):
        if not self.result:return
        kind=self.result['kind'];mids=self.result['motors'];mode=3 if kind=='short' else 4
        expected='SHORT_HOLD' if mode==3 else 'ACTIVE'
        confirmed=[]
        for mid in mids:
            axis=self.axes[mid];last=self._fresh(axis,now)
            if axis.confirmed_mode==mode and last and last['diag'] and last['diag']['hold_state']==expected:
                confirmed.append(mid)
        if kind=='short':
            self.notice=('全部所选电机短接已确认' if len(confirmed)==len(mids) else
                         '本组已全部退出短接' if not self._locked() else '部分电机已退出或反馈失效，请核对逐轴状态')
        elif not any(self.axes[mid].pending for mid in mids):
            self.notice=self.result['prefix']+('本组闭环恢复已确认' if len(confirmed)==len(mids) else
                '恢复尚未全部确认：'+'、'.join(mid for mid in mids if mid not in confirmed))
            if kind=='partial':
                self.notice=self.result['prefix']+('未确认轴已恢复闭环' if len(confirmed)==len(mids) else
                    '恢复尚未确认：'+'、'.join(mid for mid in mids if mid not in confirmed))
                holding=[]
                for mid in self.result['kept']:
                    axis=self.axes[mid];last=self._fresh(axis,now)
                    if axis.confirmed_mode==3 and last and last['diag'] and last['diag']['hold_state']=='SHORT_HOLD':
                        holding.append(mid)
                self.notice+=('；继续短接：'+'、'.join(holding)) if holding else '；其余轴已退出或反馈失效'

    def tick(self):
        with self.lock:
            now=self.clock();failed=self._update_axes(now);op=self.operation
            if op is None:
                self._refresh_result(now);return
            try:self._link_ok(op['client'])
            except ValueError:
                self.operation=None;self.notice='连接或升级状态已切换，未完成操作已取消';return
            if op['phase']=='config':
                p=op['current']
                try:
                    if p['reply'] is not None:
                        status,value,flags=p['reply']
                        if status or flags!=1 or not math.isfinite(value) or not .099999<=value<=5.000001:
                            raise ValueError(f"{p['mid']} 未接受参数或不支持配套固件")
                        if p['cmd']==1 and not math.isclose(value,op['exit_mm'],abs_tol=1e-6):
                            raise ValueError(f"{p['mid']} 参数回读不一致")
                        self.axes[p['mid']].effective_mm=value
                        self.event('short_hold_config_confirmed',dict(motor=p['mid'],exit_mm=value,command=p['cmd']))
                        self._next_config()
                    elif now>p['deadline']:raise ValueError(f"{p['mid']} 参数回读超时，未开启本组短接")
                except Exception as exc:
                    self.notice=str(exc);self.operation=None
            elif op['phase'] in ('arming','confirming'):
                if not self.phase_ok():self._rollback('运动状态改变，取消短接开启')
                elif failed:self._rollback('；'.join(mid+' '+self.axes[mid].failure for mid in failed),preserve_confirmed=True)
                elif op['phase']=='arming':
                    mid=op['waiting'];axis=self.axes[mid];ack=axis.ack
                    sent=op['waiting_sent']
                    if ack and ack[0]==3 and ack[1]>=sent:self._next_arm()
                else:
                    states=[self._fresh(self.axes[mid],now) for mid in op['motors']]
                    if all(row and row['diag'] and row['diag']['hold_state']=='SHORT_HOLD' and
                           self.axes[mid].pending is None and self.axes[mid].confirmed_mode==3 for mid,row in zip(op['motors'],states)):
                        self.operation=None;self.result=dict(kind='short',motors=op['motors'])
                        self._refresh_result(now)
                    elif all(self.axes[mid].pending is None for mid in op['motors']):
                        self._rollback('部分电机已退出或反馈失效，未确认全部短接',preserve_confirmed=True)
            elif op['phase']=='restore':self._next_restore()

    def view(self):
        with self.lock:
            now=self.clock();rows={};confirmed=0
            for mid in self.selected:
                axis=self.axes[mid];last=self._fresh(axis,now);diag=last['diag'] if last else None
                state=diag['hold_state'] if diag else None
                ok=state=='SHORT_HOLD' and axis.pending is None and axis.confirmed_mode==3
                confirmed+=int(ok)
                rows[mid]=dict(state=state,confirmed=ok,unresolved=axis.unresolved,pending=axis.pending,
                    effective_mm=axis.effective_mm,notice=axis.notice,failure=axis.failure,
                    reason=diag['hold_exit_reason'] if diag else None)
            return dict(selected=self.selected,axes=rows,confirmed_count=confirmed,locked=self._locked(),
                busy=self.operation is not None or any(a.pending for a in self.axes.values()),notice=self.notice,
                checked=bool(self.operation and self.operation.get('arm')) or any(a.unresolved for a in self.axes.values()))
