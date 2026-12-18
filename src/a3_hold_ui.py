"""Multi-selection short-hold UI; all device transactions belong to the controller."""
import time
import tkinter as tk
from tkinter import ttk,messagebox
from a3_hold_controller import HOLD_LABELS,HoldController,hold_options,REASON_LABELS


class HoldExperimentMixin:
    def _init_hold_controller(self,base):
        self._hold_base=base
        self._hold_controller=HoldController(self._hold_transport,clock=lambda:time.perf_counter(),
            phase_ok=lambda:not self._motion_active() or self._motion_report.get('phase') in ('hold','complete'),
            event=lambda name,data:self._cap.note_event(name,data))

    def _build_hold_experiment(self,parent,base):
        self._init_hold_controller(base)
        self._hold_vars={mid:tk.BooleanVar(value=mid=='S13') for mid in HOLD_LABELS}
        self._hold_threshold=tk.StringVar(value='0.30')
        self._hold_enabled=tk.IntVar(value=0)
        self._hold_status=tk.StringVar(value='勾选需要同时持位的直线电机')
        self._hold_axis_status={mid:tk.StringVar(value='未选') for mid in HOLD_LABELS}
        self._hold_setting_widgets=[]
        box=ttk.LabelFrame(parent,text='短接持位 · 四指直线电机多选',padding=8)
        box.pack(fill='x',padx=8,pady=8)
        for col in range(3):box.columnconfigure(col,weight=1)
        for i,(mid,label) in enumerate(HOLD_LABELS.items()):
            cell=ttk.Frame(box);cell.grid(row=i//3,column=i%3,sticky='w',padx=8,pady=3)
            check=ttk.Checkbutton(cell,text=f'{label} · {mid}',variable=self._hold_vars[mid],command=self._hold_select_targets)
            check.pack(side='left')
            ttk.Label(cell,textvariable=self._hold_axis_status[mid],wraplength=230).pack(side='left',padx=8)
            self._hold_setting_widgets.append(check)
        row=ttk.Frame(box);row.grid(row=4,column=0,columnspan=3,sticky='w',pady=8)
        for label,mids in (('全选',tuple(HOLD_LABELS)),('只选四指 MCP',('S13','S10','S05','S02')),('清空选择',())):
            button=ttk.Button(row,text=label,command=lambda selection=mids:self._hold_set_selection(selection))
            button.pack(side='left',padx=(0,6));self._hold_setting_widgets.append(button)
        ttk.Label(row,text='退出误差 mm（统一应用）').pack(side='left',padx=(12,0))
        entry=ttk.Entry(row,textvariable=self._hold_threshold,width=8);entry.pack(side='left',padx=6)
        query=ttk.Button(row,text='读取所选参数',command=lambda:self._hold_configure(read=True));query.pack(side='left',padx=6)
        self._hold_setting_widgets.extend((entry,query))
        ttk.Checkbutton(row,text='短接持位',variable=self._hold_enabled,command=self._hold_toggle).pack(side='left',padx=6)
        ttk.Label(box,textvariable=self._hold_status,wraplength=1100).grid(row=5,column=0,columnspan=3,sticky='w',pady=4)
        ttk.Label(box,text='可勾选多个电机：全部参数确认后逐轴开启，同时保持；未确认轴取消开启，已确认且反馈正常的轴继续短接。\n'
            '退出误差 0.10～5.00 mm，默认 0.30；相对目标或进入短接位置任一偏差超限即退出。\n'
            '取消短接会恢复本组闭环。短接时主动重力电流暂停；退出后，原前馈会话有效才渐进恢复。录制独立控制。',
            wraplength=1100).grid(row=6,column=0,columnspan=3,sticky='w')
        self._hold_threshold.trace_add('write',self._mark_capture_dirty)
        self.after(50,self._hold_poll)

    def _hold_sync_link(self):
        self._hold_controller.set_connection(self._client,bool(self._ota_busy or self._iap_busy))

    def _hold_transport(self,client,fun,payload,requested):
        if client is not self._client or client is None or self._ota_busy or self._iap_busy:
            raise ValueError('连接已切换或升级占用，未向新连接下发持位命令')
        self._audit_context.value={'source':'linear_group_short_hold','requested':requested}
        try:client.send(self._hold_base.pack_aa55(fun,payload))
        finally:self._audit_context.value=None

    def _hold_options(self):
        return hold_options({'motors':list(self._hold_controller.selected),'exit_mm':self._hold_threshold.get()})

    def _apply_hold_options(self,raw):
        cfg=hold_options(raw)
        self._hold_controller.select(cfg['motors'])
        for mid,var in self._hold_vars.items():var.set(mid in cfg['motors'])
        self._hold_threshold.set(f"{cfg['exit_mm']:g}")
        self._mark_capture_dirty()

    def _hold_set_selection(self,motors):
        try:
            self._hold_controller.select(motors)
            for mid,var in self._hold_vars.items():var.set(mid in self._hold_controller.selected)
            self._mark_capture_dirty()
        except Exception as exc:
            self._hold_controller.notice=str(exc)
            for mid,var in self._hold_vars.items():var.set(mid in self._hold_controller.selected)

    def _hold_select_targets(self):
        self._hold_set_selection([mid for mid,var in self._hold_vars.items() if var.get()])

    def _hold_configure(self,arm=False,read=False):
        self._hold_sync_link()
        try:self._hold_controller.configure(self._hold_threshold.get(),arm=arm,read=read)
        except Exception as exc:
            self._hold_controller.notice=str(exc)
            if arm:raise
        self._hold_render()

    def _hold_toggle(self):
        self._hold_sync_link()
        try:
            if self._hold_enabled.get()==1:self._hold_controller.configure(self._hold_threshold.get(),arm=True)
            else:self._hold_controller.restore()
        except Exception as exc:
            self._hold_controller.notice=str(exc)
            messagebox.showerror('短接持位',str(exc))
        self._hold_render()

    def _hold_observe(self,frame,mono):
        if hasattr(self,'_hold_controller') and len(frame)>=8 and frame[4]==3:
            self._hold_controller.observe(frame[5],frame[6:-2],mono)

    def _hold_disconnect(self):
        if hasattr(self,'_hold_controller'):self._hold_controller.set_connection(None)

    def _hold_render(self):
        view=self._hold_controller.view()
        names={'ACTIVE':'正常闭环','SHORT_HOLD':'短接中','HIZ_HOLD':'高阻','TRANSITION':'切换中','DISABLED':'输出关闭/故障'}
        for mid,var in self._hold_axis_status.items():
            data=view['axes'].get(mid)
            if data is None:label='未选'
            else:
                label=names.get(data['state'],'反馈未知')
                if data['pending']:label='等待短接确认' if data['pending'][0]==3 else '等待恢复确认'
                elif data['notice']:label=data['notice']
                elif data['failure']:label+=' · '+data['failure']
                elif data['state']=='ACTIVE' and data['reason'] in REASON_LABELS:
                    label+=' · '+REASON_LABELS[data['reason']]
                if data['effective_mm'] is not None:label+=f" · {data['effective_mm']:g} mm"
            var.set(label)
        for widget in self._hold_setting_widgets:widget.configure(state='disabled' if view['locked'] else 'normal')
        self._hold_enabled.set(int(view['checked']))
        count=len(view['selected'])
        summary=f"已选 {count} 轴 · 短接已确认 {view['confirmed_count']}/{count}"
        if view['locked'] and not view['busy'] and view['confirmed_count']<count:
            summary+=' · 部分轴已退出或状态未确认；可取消短接请求恢复本组'
        self._hold_status.set(summary+(' · '+view['notice'] if view['notice'] else ''))
        values=self._hold_controller.readback
        if values is not None:
            self._hold_controller.readback=None
            if len(set(values.values()))==1:self._hold_threshold.set(f'{next(iter(values.values())):g}')

    def _hold_poll(self):
        self._hold_sync_link()
        self._hold_controller.tick()
        self._hold_render()
        self.after(20 if self._hold_controller.view()['busy'] else 100,self._hold_poll)
