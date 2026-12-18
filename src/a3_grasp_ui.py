"""Force grasp page; model, inline poses and explicit parameter persistence."""
from __future__ import annotations
import copy
import json
import math
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from a3_motion import IDS, ROTARY, LABELS, WIRING, PosePlan, default_recipe, validate_recipe, group_settings
from a3_force_grasp import LINEAR_IDS, ForceGraspPlan, default_settings, validate_settings


class ForceGraspMixin:
    def _build_current_monitor(self, parent, base):
        from a3_current_monitor import CurrentMonitor, DEFAULT_MODEL, DEFAULT_DIRECTORY
        if not hasattr(self, '_current'):
            self._current = CurrentMonitor(base)
        self._current_pose_plan = None
        root = Path(sys.executable).resolve().parent.parent if getattr(sys,'frozen',False) else Path(__file__).resolve().parent.parent
        self._force_profile_path = root/'config'/'force_grasp_settings.json'
        self.current_model = tk.StringVar(value=DEFAULT_MODEL)
        self.current_directory = tk.StringVar(value=DEFAULT_DIRECTORY)
        self.current_duration = tk.StringVar(value='60')
        self.current_status = tk.StringVar(value=self._current.status)
        self.current_pose_info = tk.StringVar(value='参数保存在本机 config；启动自动恢复已保存参数，不会自动发送命令。')
        self.current_motion_status = tk.StringVar(value='未启动。先设置姿态、逐轴阈值与维稳目标，再加载模型。')
        defaults = default_settings()
        self.force_vars = {k:tk.StringVar(value=str(v)) for k,v in defaults.items() if k not in ('schema','recipe','axes')}
        r = defaults['recipe']
        self.grasp_vars = {k:(tk.BooleanVar(value=v) if isinstance(v,bool) else tk.StringVar(value='' if v is None else str(v))) for k,v in r.items() if k not in ('schema','motors')}
        self.grasp_rows = {m:{k:(tk.BooleanVar(value=v) if isinstance(v,bool) else tk.StringVar(value='' if v is None else str(v))) for k,v in row.items()} for m,row in r['motors'].items()}
        self.force_rows = {m:{k:(tk.BooleanVar(value=v) if isinstance(v,bool) else tk.StringVar(value=str(v))) for k,v in row.items()} for m,row in defaults['axes'].items()}
        self.force_live = {m:tk.StringVar(value='—') for m in LINEAR_IDS}
        self.grasp_live = {m:tk.StringVar(value='—') for m in IDS}
        self.grasp_preview = tk.StringVar(value='')
        self._force_edit_widgets = []
        ttk.Label(parent,text='力控抓握 · 逐电机电流残差导纳',font=('Microsoft YaHei UI',13,'bold')).pack(anchor='w',padx=14,pady=(14,8))
        ttk.Label(parent,text='iq_c = 实际电流 EMA − 神经网络基准电流 EMA。首次碰撞统一计时，到时整手平滑松开；维稳不延长计时。',wraplength=1400).pack(anchor='w',padx=14)
        paths = ttk.Frame(parent);paths.pack(fill='x',padx=14,pady=8);paths.columnconfigure(1,weight=1)
        def choose(var,directory=False):
            path = filedialog.askdirectory() if directory else filedialog.askopenfilename(filetypes=[('JSON','*.json'),('全部文件','*.*')])
            if path: var.set(path)
        for i,(name,var,directory) in enumerate((('基准模型',self.current_model,False),('保存目录',self.current_directory,True))):
            ttk.Label(paths,text=name).grid(row=i,column=0,padx=4,pady=5)
            e=ttk.Entry(paths,textvariable=var);e.grid(row=i,column=1,sticky='ew',padx=4);self._force_edit_widgets.append(e)
            b=ttk.Button(paths,text='浏览…',command=lambda v=var,d=directory:choose(v,d));b.grid(row=i,column=2,padx=4);self._force_edit_widgets.append(b)
        bar=ttk.Frame(parent);bar.pack(fill='x',padx=14,pady=5)
        self.btn_current_load=ttk.Button(bar,text='加载模型',command=self._current_load);self.btn_current_load.pack(side='left',padx=4)
        for text,command in [('保存全部参数（启动恢复）',self._force_save_profile),('重新读取已保存参数',self._force_reload_profile)]:
            b=ttk.Button(bar,text=text,command=command);b.pack(side='left',padx=4);self._force_edit_widgets.append(b)
        self.force_notebook=ttk.Notebook(parent);self.force_notebook.pack(fill='both',expand=True,padx=14,pady=8)
        pose=ttk.Frame(self.force_notebook);collision=ttk.Frame(self.force_notebook);advanced=ttk.Frame(self.force_notebook)
        self.force_notebook.add(pose,text='① 姿态与运动');self.force_notebook.add(collision,text='② 逐电机碰撞与维稳');self.force_notebook.add(advanced,text='③ 导纳调节参数')
        controls=ttk.Frame(pose);controls.pack(fill='x',padx=6,pady=5)
        for col,(label,key,width) in enumerate((('方案名','name',12),('无碰撞运行 s','duration_s',7),('命令发送 Hz','rate_hz',6))):
            ttk.Label(controls,text=label).grid(row=0,column=col*2,padx=4)
            e=ttk.Entry(controls,textvariable=self.grasp_vars[key],width=width);e.grid(row=0,column=col*2+1,padx=4);self._force_edit_widgets.append(e)
        for row,group in enumerate(('linear','rotary'),1):
            ttk.Label(controls,text='直线电机' if group=='linear' else '旋转电机').grid(row=row,column=0,sticky='w',pady=5)
            for col,mode,label,key in ((1,'speed','峰值速度 mm/s' if group=='linear' else '峰值速度 °/s',group+'_speed'),(3,'frequency','往复频率 Hz',group+'_frequency_hz')):
                b=ttk.Radiobutton(controls,text=label,variable=self.grasp_vars[group+'_mode'],value=mode,command=self._force_preview);b.grid(row=row,column=col,sticky='w');self._force_edit_widgets.append(b)
                e=ttk.Entry(controls,textvariable=self.grasp_vars[key],width=12);e.grid(row=row,column=col+1,padx=4);e.bind('<FocusOut>',lambda e:self._force_preview());self._force_edit_widgets.append(e)
        b=ttk.Checkbutton(controls,text='未碰撞时循环往复（不勾选为单次）；时间 0 为无限循环',variable=self.grasp_vars['cyclic']);b.grid(row=3,column=0,columnspan=6,sticky='w',pady=5);self._force_edit_widgets.append(b)
        ttk.Label(pose,textvariable=self.grasp_preview).pack(anchor='w',padx=10,pady=3)
        select=ttk.Frame(pose);select.pack(fill='x',padx=6)
        for text,flag in (('全部选择',True),('全部取消',False)):
            b=ttk.Button(select,text=text,command=lambda f=flag:self._force_select(f));b.pack(side='left',padx=4);self._force_edit_widgets.append(b)
        ttk.Label(select,text='起点=松手位置，终点=闭合位置；单位沿用往复页面，MIT 为输出轴角度。').pack(side='left',padx=10)
        table=ttk.Frame(pose);table.pack(anchor='w',padx=6,pady=5)
        for col,title in enumerate(('运动','手指 / 关节','物理地址','单位','起点 / 松手','终点 / 闭合','最小','最大','反馈 / 已下发')):
            ttk.Label(table,text=title,font=('Microsoft YaHei UI',9,'bold')).grid(row=0,column=col,padx=7,pady=5,sticky='w')
        for row,mid in enumerate(IDS,1):
            b=ttk.Checkbutton(table,variable=self.grasp_rows[mid]['selected'],command=self._force_preview);b.grid(row=row,column=0);self._force_edit_widgets.append(b)
            ttk.Label(table,text=LABELS[mid],width=22).grid(row=row,column=1,sticky='w')
            idx=IDS.index(mid);address=f'CAN{idx//8+1} M{idx%8+1}' if idx<18 else ('CAN3 MIT M1 横摆' if idx==18 else 'CAN3 MIT M2 向掌心')
            ttk.Label(table,text=address,width=21).grid(row=row,column=2,sticky='w')
            ttk.Label(table,text='deg' if mid in ROTARY else 'mm').grid(row=row,column=3)
            for col,key in enumerate(('start','end','min','max'),4):
                e=ttk.Entry(table,textvariable=self.grasp_rows[mid][key],width=9);e.grid(row=row,column=col,padx=3,pady=2);e.bind('<FocusOut>',lambda e:self._force_preview());self._force_edit_widgets.append(e)
            ttk.Label(table,textvariable=self.grasp_live[mid],width=22).grid(row=row,column=8,sticky='w',padx=5)
        general=ttk.Frame(collision);general.pack(anchor='w',padx=10,pady=8)
        for col,(text,key) in enumerate((('首次碰撞后松手倒计时 s','hold_s'),('持续越阈确认 s','confirm_s'))):
            ttk.Label(general,text=text).grid(row=0,column=col*2,padx=4)
            e=ttk.Entry(general,textvariable=self.force_vars[key],width=9);e.grid(row=0,column=col*2+1,padx=4);self._force_edit_widgets.append(e)
        ttk.Label(collision,text='只对“运动已勾选 + 检测已勾选”的直线轴检测。正阈值：iq_c ≥ 阈值；负阈值：iq_c ≤ 阈值。目标须与阈值同号。\n原始 |iq| 上限 0 = 未启用；超限会整手松开。示例阈值未标定，首次使用前请按空载残差设置。',wraplength=1350).pack(anchor='w',padx=10,pady=5)
        ct=ttk.Frame(collision);ct.pack(anchor='w',padx=8)
        for col,title in enumerate(('检测','手指 / 关节','碰撞阈值 iq_c','维稳目标 iq_c','稳定容差 ±','原始 |iq| 上限','实时 iq_c / 进程 / 状态')):
            ttk.Label(ct,text=title,font=('Microsoft YaHei UI',9,'bold')).grid(row=0,column=col,padx=6,pady=5,sticky='w')
        for row,mid in enumerate(LINEAR_IDS,1):
            b=ttk.Checkbutton(ct,variable=self.force_rows[mid]['enabled']);b.grid(row=row,column=0);self._force_edit_widgets.append(b)
            ttk.Label(ct,text=LABELS[mid],width=22).grid(row=row,column=1,sticky='w')
            for col,key in enumerate(('threshold','target','tolerance','raw_limit'),2):
                e=ttk.Entry(ct,textvariable=self.force_rows[mid][key],width=13);e.grid(row=row,column=col,padx=4,pady=3);self._force_edit_widgets.append(e)
            ttk.Label(ct,textvariable=self.force_live[mid],width=45).grid(row=row,column=6,sticky='w',padx=5)
        ttk.Label(collision,text='旋转电机仅参与姿态运动；当前网络没有旋转轴基准电流。碰撞后旋转轴保持触碰时位置，松手时一同平滑返回起点。\n同一手指的网络仍需要该手指完整的关节与旋转遥测特征；缺测不会用零或旧预测继续闭合。',wraplength=1350).pack(anchor='w',padx=10,pady=10)
        labels={'fast_kp':'快速 Kp %/(s·电流单位)','fast_kd':'快速 Kd %/电流单位','fast_speed':'快速最大速度 %/s',
            'fine_kp':'精细 Kp %/(s·电流单位)','fine_kd':'精细 Kd %/电流单位','fine_speed':'精细最大速度 %/s',
            'acceleration':'百分比加速度 %/s²','derivative_tau_s':'电流导数滤波 s','target_ramp_s':'维稳目标渐变 s',
            'open_window_pct':'碰撞点可后退百分点','close_window_pct':'碰撞点可前进百分点',
            'fresh_s':'预测最大有效年龄 s','warmup_timeout_s':'预热等待超时 s'}
        for row,(key,text) in enumerate(labels.items()):
            ttk.Label(advanced,text=text,width=35).grid(row=row,column=0,sticky='w',padx=10,pady=4)
            e=ttk.Entry(advanced,textvariable=self.force_vars[key],width=14);e.grid(row=row,column=1,padx=8);self._force_edit_widgets.append(e)
        ttk.Label(advanced,text='进程 0%=起点，100%=终点。残差不足时闭合，残差过大时回退；导数项提供阻尼。\n误差 ≤ 3 倍容差时切精细参数，容差内去掉比例项。没有积分电流误差项。\n参数仅为初始试验值，不是经过实机标定的力或力矩增益。',wraplength=850).grid(row=0,column=2,rowspan=8,padx=20,sticky='nw')
        motion=ttk.Frame(parent);motion.pack(fill='x',padx=14,pady=6,before=self.force_notebook)
        self.btn_current_initial=ttk.Button(motion,text='回到初始位置 / 松手',command=lambda:self._current_move_pose('start'));self.btn_current_initial.pack(side='left',padx=4)
        self.btn_current_grasp=ttk.Button(motion,text='开始力控抓握',command=lambda:self._current_move_pose('end'),style='Accent.TButton');self.btn_current_grasp.pack(side='left',padx=4)
        self.btn_current_motion_stop=ttk.Button(motion,text='停止位置发送',command=self._current_stop_pose);self.btn_current_motion_stop.pack(side='left',padx=4)
        ttk.Label(parent,textvariable=self.current_motion_status,wraplength=1450).pack(anchor='w',padx=18,pady=5,before=self.force_notebook)
        monitor=ttk.Frame(parent);monitor.pack(fill='x',padx=14,pady=6)
        self.btn_current_start=ttk.Button(monitor,text='只监测（不控制）',command=self._current_start);self.btn_current_start.pack(side='left',padx=4)
        ttk.Label(monitor,text='单独监测 s').pack(side='left');ttk.Entry(monitor,textvariable=self.current_duration,width=6).pack(side='left')
        self.btn_current_stop=ttk.Button(monitor,text='停止并保存监测',command=self._force_stop_monitor);self.btn_current_stop.pack(side='left',padx=4)
        ttk.Button(monitor,text='另存此次数据…',command=self._current_save).pack(side='left',padx=4)
        ttk.Button(monitor,text='打开 HTML 电流监测',command=lambda:self._current_open(base)).pack(side='left',padx=4)
        ttk.Label(parent,textvariable=self.current_status,wraplength=1450).pack(anchor='w',padx=18,pady=5)
        ttk.Label(parent,textvariable=self.current_pose_info,wraplength=1450).pack(anchor='w',padx=18,pady=5)
        self._force_reload_profile(silent=True)
        self._force_preview()

    def _force_select(self, flag):
        for row in self.grasp_rows.values(): row['selected'].set(flag)
        self._force_preview()

    def _current_read_pose(self):
        raw={'schema':'a3_reciprocation_v1',**{k:v.get() for k,v in self.grasp_vars.items()},
             'motors':{m:{k:v.get() for k,v in row.items()} for m,row in self.grasp_rows.items()}}
        return validate_recipe(raw)

    def _force_settings(self, require=False):
        return validate_settings({'schema':'a3_force_grasp_v1','recipe':self._current_read_pose(),
            **{k:v.get() for k,v in self.force_vars.items()},
            'axes':{m:{k:v.get() for k,v in row.items()} for m,row in self.force_rows.items()}},require_control=require)

    def _force_preview(self):
        try:
            recipe=self._current_read_pose();parts=[]
            for group in ('linear','rotary'):
                g=group_settings(recipe,group)
                if g['max_stroke']:
                    parts.append(f'{"直线" if group=="linear" else "旋转"}：最大行程 {g["max_stroke"]:g}，{g["frequency_hz"]:.4g} Hz，峰值速度 {g["peak_speed"]:.4g}')
            self.grasp_preview.set('；'.join(parts) or '请选择参与运动的电机')
        except Exception as exc: self.grasp_preview.set(str(exc))

    def _force_save_profile(self):
        try:
            from a3_current_monitor import atomic_json
            doc={'settings':self._force_settings(),'model_path':self.current_model.get(),
                 'directory':self.current_directory.get(),'monitor_duration_s':self.current_duration.get()}
            atomic_json(self._force_profile_path,doc)
            self.current_pose_info.set('已保存；下次启动自动恢复全部参数：'+str(self._force_profile_path))
        except Exception as exc: messagebox.showerror('保存力控参数',str(exc))

    def _force_reload_profile(self,silent=False):
        try:
            if not self._force_profile_path.is_file(): return
            doc=json.loads(self._force_profile_path.read_text(encoding='utf-8-sig'))
            settings=validate_settings(doc['settings'])
            for k,v in self.force_vars.items(): v.set(settings[k])
            for k,v in self.grasp_vars.items(): v.set('' if settings['recipe'][k] is None else settings['recipe'][k])
            for m,row in self.grasp_rows.items():
                for k,v in row.items(): v.set('' if settings['recipe']['motors'][m][k] is None else settings['recipe']['motors'][m][k])
            for m,row in self.force_rows.items():
                for k,v in row.items(): v.set(settings['axes'][m][k])
            self.current_model.set(doc.get('model_path',self.current_model.get()))
            self.current_directory.set(doc.get('directory',self.current_directory.get()))
            self.current_duration.set(doc.get('monitor_duration_s','60'))
            self.current_pose_info.set('已恢复上次保存的姿态与逐电机参数；未自动加载模型或发送运动。')
            self._force_preview()
        except Exception as exc:
            self.current_pose_info.set('保存参数读取失败，使用默认值：'+str(exc))
            if not silent: messagebox.showerror('读取力控参数',str(exc))

    def _current_load(self):
        try: self._current.load(self.current_model.get())
        except Exception as exc: messagebox.showerror('电流模型',str(exc))

    def _current_move_pose(self, action):
        try:
            if self._client is None or self._ota_busy or self._iap_busy:
                raise ValueError('请先连接设备并结束固件升级')
            if self._stream_thread and self._stream_thread.is_alive(): raise ValueError('请先停止下行页面连续发送')
            if self._motion_active() and self._motion_report.get('controller') != 'current_pose': raise ValueError('请先停止其他页面的运动发送')
            if action=='start' and self._motion_active() and isinstance(self._current_pose_plan,ForceGraspPlan):
                self._current_pose_plan.request_release();return
            if action!='start' and self._motion_active() and isinstance(self._current_pose_plan,ForceGraspPlan) and not self._current_pose_plan.complete:
                raise ValueError('本次力控仍在保持或松手，请先停止位置发送')
            settings=self._force_settings(require=action!='start');pose=settings['recipe']
            if action!='start':
                if self._current.model is None or self._current.loading: raise ValueError('请先加载基准模型')
                if self._current.active or self._current.busy(): raise ValueError('请先停止并保存上次监测')
            selected=[m for m in IDS if pose['motors'][m]['selected']]
            if not selected: raise ValueError('请先选择运动电机')
            feedback=self._feedback();missing=[m for m in selected if m not in feedback]
            if missing: raise ValueError('所选电机缺少有效位置反馈：'+'、'.join(missing))
            with self._lock:
                current={**dict(zip(IDS[:18],self._snap_self)),**dict(zip(IDS[18:],self._snap_mit_pos))}
            current.update(feedback)
            factory=(lambda c:PosePlan(pose,c,'start')) if action=='start' else (lambda c:ForceGraspPlan(settings,c,self._current.control_snapshot))
            factory(current)
            if self._motion_active():
                self._stop_motion()
                if self._motion_active(): raise ValueError('旧的位置发送尚未停止')
            with self._motion_guard: current.update(self._last_wire_positions)
            plan=factory(current)
            self._tap_client()
            if isinstance(plan,ForceGraspPlan):
                self._current.start(pose,0,self.current_directory.get())
                with self._current.lock:
                    self._current.session.update(policy='position_only_current_residual_admittance',
                        timing_source='first_collision_global_deadline',force_settings=copy.deepcopy(settings),
                        grasp_trajectory_id=plan.trajectory_id,force_events=[])
            self._current_pose_plan=plan
            self._motion_stop.clear();self._motion_hold.clear()
            self._motion_report={'phase':'starting','controller':'current_pose','force_control':isinstance(plan,ForceGraspPlan),'values':current}
            self._cap.note_event('force_grasp_start' if isinstance(plan,ForceGraspPlan) else 'grasp_position_start',
                {'trajectory_id':plan.trajectory_id,'recipe':pose,'settings':settings if isinstance(plan,ForceGraspPlan) else None})
            self._set_win_timer(True)
            self._motion_thread=threading.Thread(target=self._motion_worker,args=(plan,self._client),name='a3-force-grasp',daemon=True)
            self._motion_thread.start();self._sync_action_buttons()
        except Exception as exc: messagebox.showerror('力控抓握',str(exc))

    def _current_stop_pose(self):
        if self._motion_report.get('controller')=='current_pose':
            self._stop_motion()
            if self._current.active and self._current.session.get('force_settings'): self._current.stop()
            self.current_motion_status.set('已停止位置发送；停止发送本身不代表实机松手。')

    def _force_stop_monitor(self):
        if self._motion_active() and isinstance(self._current_pose_plan,ForceGraspPlan) and not self._current_pose_plan.complete:
            self._current_pose_plan.request_release()
            self.current_status.set('已请求先平滑松手；松手命令完成后自动保存监测')
        else: self._current.stop()

    def _current_start(self):
        try: self._current.start(self._current_read_pose(),float(self.current_duration.get()),self.current_directory.get())
        except Exception as exc: messagebox.showerror('电流监测',str(exc))

    def _current_save(self):
        if not self._current.samples: messagebox.showinfo('电流监测','暂无此次监测数据');return
        path=filedialog.asksaveasfilename(defaultextension='.json',initialfile='current_monitor.json',filetypes=[('电流监测 JSON','*.json')])
        if path: self._current.save_as(path)

    def _current_open(self,base):
        try: self._current.open_viewer(Path(base.APP_DIR)/'A3_Data_Viewer.html')
        except Exception as exc: messagebox.showerror('电流网页',str(exc))

    def _current_tick(self):
        monitor=self._current;self.current_status.set(monitor.status)
        active=self._motion_active();report=dict(self._motion_report);owned=report.get('controller')=='current_pose'
        stream=bool(self._stream_thread and self._stream_thread.is_alive())
        available=self._client is not None and not self._ota_busy and not self._iap_busy and not stream and (not active or owned)
        self.btn_current_initial.configure(state='normal' if available else 'disabled')
        self.btn_current_grasp.configure(state='normal' if available and not (active and report.get('force_control') and not getattr(self._current_pose_plan,'complete',False)) and monitor.model is not None and not monitor.busy() else 'disabled')
        self.btn_current_motion_stop.configure(state='normal' if active and owned else 'disabled')
        self.btn_current_start.configure(state='disabled' if monitor.active or monitor.loading or monitor.busy() or monitor.model is None else 'normal')
        self.btn_current_stop.configure(state='normal' if monitor.active else 'disabled')
        self.btn_current_load.configure(state='disabled' if monitor.active or monitor.loading or monitor.busy() else 'normal')
        for widget in self._force_edit_widgets: widget.configure(state='disabled' if active and owned else 'normal')
        feedback=self._feedback()
        for mid,var in self.grasp_live.items():
            a=feedback.get(mid);b=report.get('values',{}).get(mid) if owned else None
            var.set(('—' if a is None else f'{a:.3f}')+' / '+('—' if b is None else f'{b:.3f}'))
        status_names={'waiting':'等待','closing':'闭合','open_loop':'往复','fast':'快速调节','fine':'精细调节','stable':'容差内'}
        for mid,var in self.force_live.items():
            axis=report.get('axes',{}).get(mid,{}) if owned else {}
            iq=axis.get('iq_c');p=axis.get('pct')
            var.set('—' if iq is None else f'{iq:.2f} / {p:.2f}% / '+status_names.get(axis.get('mode'),axis.get('mode','')))
        if owned:
            phase=report.get('phase');labels={'starting':'启动','warmup':'保持当前位置，等待预测预热','approach':'平滑前往起点','outbound':'正弦闭合','return':'正弦松开','running':'分组往复','regulating':'逐电机残差维稳','releasing':'整手平滑松手','complete':'起点命令已到达，持续保持','error':'发送已停止'}
            suffix=f' · 整手松手倒计时 {report["remaining_s"]:.2f} s' if report.get('remaining_s') is not None else ''
            reason=' · '+str(report['release_reason']) if report.get('release_reason') else ''
            self.current_motion_status.set(labels.get(phase,str(phase))+suffix+reason+(' · '+report['error'] if report.get('error') else ''))
