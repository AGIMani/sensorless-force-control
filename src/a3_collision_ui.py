"""Collision experiment on the existing force-grasp tab."""
import copy
import math
import queue
import struct
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from a3_collision_detector import (CHANNELS, FINGERS, FINGER_MOTORS, CollisionStream,
                                   load_models, presets, validate_profile)
from a3_collision_live import FINGER_ORDER, LiveCurrentPanel, display_motors
from a3_collision_motion import CollisionPlan, ThumbOppositionPlan, THUMB_AXES, GRASP_FEEDBACK_AGE_S
from a3_grasp_ui import ForceGraspMixin
from a3_graded_grasp import GRASP_LEVELS_MA, INDEX_DIP_FRACTION, GradedGraspPlan, grasp_level_ma, parameter
from a3_collision_detector import INDEX_DIP, LINEAR_IQ_MA_PER_COUNT
from a3_motion import IDS, ROTARY, SDK_POSITION_LIMITS, WIRING, default_recipe


class ThresholdDialog(tk.Toplevel):
    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.title("碰撞阈值参数")
        self.transient(app)
        self.resizable(True, True)
        self.draft = copy.deepcopy(app.c_profiles)
        body = ttk.Frame(self, padding=12)
        body.pack(fill="both", expand=True)
        selector = ttk.Frame(body)
        selector.pack(fill="x")
        self.keys = list(app.c_models)
        self.keys.sort(key=lambda f: (f not in ("index","middle"), list(FINGERS).index(f)))
        self.choice = ttk.Combobox(selector,state="readonly",values=[FINGERS[f]["zh"] for f in self.keys],width=10)
        self.choice.pack(side="left")
        self.choice.current(0)
        self.finger = self.keys[0]
        self.choice.bind("<<ComboboxSelected>>", self.change)
        ttk.Button(selector,text="恢复本指预设",command=self.restore).pack(side="right")
        self.note = tk.StringVar()
        ttk.Label(body,textvariable=self.note).pack(anchor="w",pady=(8,3))
        timing = ttk.Frame(body)
        timing.pack(fill="x")
        self.knobs = {}
        for col,(key,label) in enumerate((("tau_s","滤波 ms"),("hold_s","确认 ms"),("max_gap_s","最大帧间隔 ms"),("assist","MCP 辅助比例"))):
            ttk.Label(timing,text=label).grid(row=0,column=col,sticky="w",padx=3)
            self.knobs[key] = tk.StringVar()
            ttk.Entry(timing,textvariable=self.knobs[key],width=12).grid(row=1,column=col,sticky="w",padx=3)
        ttk.Label(body,text="每行填写「带符号实测位置 mm  电流门槛 Iq 码」。表内线性插值，有效行程超出表时使用最近端点的阈值。").pack(anchor="w",pady=(10,4))
        panels = ttk.Frame(body)
        panels.pack(fill="both",expand=True)
        self.editors = []
        for col, joint in enumerate(("MCP 主判据","DIP 辅助判据")):
            panels.columnconfigure(col, weight=1)
            box = ttk.LabelFrame(panels,text=joint,padding=5)
            box.grid(row=0,column=col,padx=3,sticky="nsew")
            panels.rowconfigure(0,weight=1)
            entry = tk.Text(box,height=12,width=28,wrap="none")
            scroll = ttk.Scrollbar(box,command=entry.yview)
            entry.configure(yscrollcommand=scroll.set)
            ttk.Label(box,text="阈值倍率").grid(row=0,column=0,sticky="w")
            mult = tk.StringVar(value="1")
            ttk.Entry(box,textvariable=mult,width=8).grid(row=0,column=0,sticky="e")
            entry.grid(row=1,column=0,sticky="nsew")
            scroll.grid(row=1,column=1,sticky="ns")
            box.columnconfigure(0,weight=1)
            box.rowconfigure(1,weight=1)
            self.editors.append((entry,mult))
        actions = ttk.Frame(body)
        actions.pack(fill="x",pady=(8,0))
        ttk.Button(actions,text="应用到本次实验",command=self.apply).pack(side="right")
        ttk.Button(actions,text="取消",command=self.destroy).pack(side="right",padx=6)
        self.show()
        self.grab_set()

    def show(self):
        p = self.draft.get(self.finger, {})
        self.note.set(p.get("calibration","本手指尚无匹配预设，可填写实测门槛表。"))
        for key, default in (("tau_s",.02),("hold_s",.06),("max_gap_s",.03),("assist",.65)):
            value = p.get(key,default) * (1 if key == "assist" else 1000)
            self.knobs[key].set(f"{value:.12g}")
        channels = CHANNELS[self.finger]
        for i,(entry,mult) in enumerate(self.editors):
            if i==1:
                entry.master.configure(text="S16 PIP 辅助判据" if self.finger=="thumb" else "DIP 辅助判据")
            entry.configure(state="normal")
            entry.delete("1.0","end")
            row = p.get("tables",{}).get(channels[i],{}) if i<len(channels) else {}
            for pos,high in zip(row.get("position_mm",[]),row.get("high_iq_raw",[])):
                entry.insert("end",f"{pos!r}  {high!r}\n")
            mult.set(str(row.get("multiplier",1.)))
            if i >= len(channels):
                entry.configure(state="disabled")

    def save_current(self):
        tabs = {}
        for mid,(entry,mult) in zip(CHANNELS[self.finger],self.editors):
            lines = entry.get("1.0","end").strip().splitlines()
            if not lines:
                continue
            points = [line.replace(","," ").replace("，"," ").split() for line in lines if line.strip()]
            if any(len(point)!=2 for point in points):
                raise ValueError(f"{mid} 每行应为两个数值")
            tabs[mid] = dict(position_mm=[float(v[0]) for v in points],
                             high_iq_raw=[float(v[1]) for v in points],multiplier=float(mult.get()))
        if not tabs and self.finger not in self.draft:
            return
        values = {k:float(v.get())/(1 if k=="assist" else 1000) for k,v in self.knobs.items()}
        old = self.draft.get(self.finger,{})
        p = validate_profile(self.finger, dict(old, **values,tables=tabs,
                             model_sha256=self.app.c_hashes[self.finger]))
        if p != old:
            p["calibration"] = "本次实验临时参数"
        self.draft[self.finger] = p

    def restore(self):
        if self.finger in self.app.c_defaults:
            self.draft[self.finger] = copy.deepcopy(self.app.c_defaults[self.finger])
        else:
            self.draft.pop(self.finger,None)
        self.show()

    def change(self,_event):
        try:
            self.save_current()
        except (ValueError,TypeError) as exc:
            self.choice.current(self.keys.index(self.finger))
            messagebox.showerror("阈值参数",str(exc),parent=self)
            return
        self.finger = self.keys[self.choice.current()]
        self.show()

    def apply(self):
        try:
            self.save_current()
        except (ValueError,TypeError) as exc:
            messagebox.showerror("阈值参数",str(exc),parent=self)
            return
        self.app.c_profiles = self.draft
        self.app._collision_tick()
        self.destroy()


class ThumbOppositionPanel(ttk.LabelFrame):
    def __init__(self, parent, app):
        super().__init__(parent, text="独立对掌", padding=(7, 4))
        angles = ttk.Frame(self)
        angles.pack(anchor="w")
        self.axes = {}
        for mid, label in zip(THUMB_AXES, ("MIT1 向掌心", "MIT0 横摆")):
            enabled, target = app.c_thumb_axes[mid]
            check = ttk.Checkbutton(angles, text=label, variable=enabled, command=app._collision_tick)
            check.pack(side="left")
            entry = ttk.Entry(angles, textvariable=target, width=7)
            entry.pack(side="left", padx=(3, 1))
            ttk.Label(angles, text="°").pack(side="left", padx=(0, 8))
            self.axes[mid] = check, entry
        ttk.Label(angles, text="峰值 °/s").pack(side="left")
        self.speed = ttk.Entry(angles, textvariable=app.c_thumb_speed, width=6)
        self.speed.pack(side="left", padx=(3, 8))
        self.read = ttk.Button(angles, text="读取当前角度", command=app._collision_teach_thumb)
        self.read.pack(side="left")
        actions = ttk.Frame(self)
        actions.pack(anchor="w", pady=(4, 0))
        self.start = ttk.Button(actions, text="执行对掌", command=app._thumb_start)
        self.restore = ttk.Button(actions, text="恢复对掌前角度", command=lambda: app._thumb_start(restore=True))
        self.stop = ttk.Button(actions, text="停止对掌", command=app._thumb_stop)
        for button in (self.start, self.restore, self.stop):
            button.pack(side="left", padx=(0, 7))
        ttk.Label(self, textvariable=app.c_thumb_status, wraplength=900).pack(anchor="w", pady=(3, 0))

    def update_controls(self, selected, busy, available, can_restore, running):
        for mid, (check, entry) in self.axes.items():
            check.state(["disabled" if busy else "!disabled"])
            entry.state(["!disabled" if not busy and mid in selected else "disabled"])
        self.speed.state(["disabled" if busy else "!disabled"])
        for button, enabled in ((self.read, available and selected), (self.start, available and selected),
                                (self.restore, available and can_restore), (self.stop, running)):
            button.state(["!disabled" if enabled else "disabled"])


class CollisionGraspMixin(ForceGraspMixin):
    def _build_current_monitor(self,parent,base):
        from a3_current_monitor import CurrentMonitor
        self._current = CurrentMonitor(base)
        self._current_pose_plan = None
        self.c_base = base
        self.c_models, self.c_hashes, self.c_profiles, self.c_defaults = {}, {}, {}, {}
        self.c_plan = None
        self.c_plan_client = None
        self.c_manually_stopped = False
        self.c_loading = False
        self.c_result = queue.SimpleQueue()
        self.c_folder = None
        self.c_widgets = []
        self.c_modes = ttk.Notebook(parent)
        self.c_modes.pack(fill="both",expand=True,padx=4,pady=4)
        page = ttk.Frame(self.c_modes,padding=8)
        self.c_legacy = ttk.Frame(self.c_modes)
        self.c_modes.add(page,text="碰撞检测")
        self.c_modes.add(self.c_legacy,text="电流导纳抓握")
        self._legacy_built = False
        self.c_modes.bind("<<NotebookTabChanged>>",self._collision_tab)
        self.c_load = ttk.Button(page,text="加载模型文件夹…",command=self._collision_choose)
        self.c_load.grid(row=0,column=0,sticky="w")
        self.c_threshold = ttk.Button(page,text="加载阈值参数…",command=lambda:ThresholdDialog(self))
        self.c_threshold.grid(row=0,column=1,sticky="w",padx=5)
        self.c_model_label = tk.StringVar(value="请选择训练导出的模型文件夹")
        ttk.Label(page,textvariable=self.c_model_label,wraplength=640).grid(row=0,column=2,sticky="w")
        motion = ttk.Frame(page)
        motion.grid(row=1,column=0,columnspan=3,sticky="w",pady=(9,4))
        self.c_stop = tk.IntVar(value=1)
        for text,value in (("电流碰撞停该指",1),("电流碰撞后继续闭合",0),("碰撞后该指立即回到初始位置",2)):
            b=ttk.Radiobutton(motion,text=text,variable=self.c_stop,value=value)
            b.pack(side="left",padx=(0,10));self.c_widgets.append(b)
        self.c_speeds = {}
        for key,text,value in (("linear_speed","直线峰值 mm/s","2"),("rotary_speed","旋转峰值 °/s","10")):
            ttk.Label(motion,text=text).pack(side="left")
            var=tk.StringVar(value=value);self.c_speeds[key]=var
            e=ttk.Entry(motion,width=6,textvariable=var);e.pack(side="left",padx=(3,10));self.c_widgets.append(e)
        self.c_thumb_plan=None
        self.c_thumb_origin=None
        self.c_thumb_restoring=False
        self.c_thumb_axes={mid:(tk.BooleanVar(value=mid=="MIT1"), tk.StringVar(value=angle))
                           for mid,angle in (("MIT1","75"),("MIT0","90"))}
        self.c_thumb_speed=tk.StringVar(value="10")
        self.c_thumb_status=tk.StringVar(value="选择旋转轴并填写输出轴目标角度")
        self.c_thumb_panel=ThumbOppositionPanel(page,self)
        self.c_thumb_panel.grid(row=2,column=0,columnspan=3,sticky="w",pady=(2,3))
        self.c_help=tk.StringVar(value="自动回位时，电流碰撞或位置受阻会使该指返回本次起点，其他手指继续闭合。超过模型行程时停指。")
        ttk.Label(page,textvariable=self.c_help,wraplength=920).grid(row=3,column=0,columnspan=3,sticky="w",pady=3)
        grid=ttk.Frame(page); grid.grid(row=4,column=0,columnspan=3,sticky="w")
        for col,label in enumerate(("手指","MCP · mm","PIP · mm","DIP · mm","侧摆 · °","本次碰撞状态")):
            ttk.Label(grid,text=label).grid(row=0,column=col,sticky="w",padx=5,pady=2)
        self.c_rows,self.c_status={},{}
        defaults=default_recipe()
        wiring=dict(zip(IDS,WIRING))
        for row,f in enumerate(FINGER_ORDER,1):
            ttk.Label(grid,text=FINGERS[f]["zh"]).grid(row=row,column=0,sticky="w",padx=5)
            for mid in FINGER_MOTORS[f]:
                if mid in THUMB_AXES:
                    continue
                joint=wiring[mid][2].lower()
                col={"mcp":1,"pip":2,"dip":3,"swing":4,"rota_block":4,"rotaback_joint2":5}[joint]
                box=ttk.Frame(grid);box.grid(row=row,column=col,padx=4,pady=1,sticky="w")
                sel=tk.BooleanVar(value=False)
                value=min(SDK_POSITION_LIMITS[mid][1],defaults["motors"][mid]["end"])
                end=tk.StringVar(value=f"{value:g}" if value==round(value) else str(value))
                self.c_rows[mid]=(sel,end)
                b=ttk.Checkbutton(box,text=mid,variable=sel,command=self._collision_tick)
                b.pack(side="left")
                e=ttk.Entry(box,textvariable=end,width=8);e.pack(side="left")
                self.c_widgets.extend([b,e])
            var=tk.StringVar(value="未参与");self.c_status[f]=var
            ttk.Label(grid,textvariable=var,wraplength=265).grid(row=row,column=5,padx=5,sticky="w")
        actions=ttk.Frame(page);actions.grid(row=5,column=0,columnspan=3,sticky="w",pady=7)
        self.c_start=ttk.Button(actions,text="开始闭合与检测",style="Accent.TButton",command=self._collision_start)
        self.c_back=ttk.Button(actions,text="回到初始位置",command=self._collision_return)
        self.c_end=ttk.Button(actions,text="停止位置发送",command=self._collision_stop)
        for b in (self.c_start,self.c_back,self.c_end): b.pack(side="left",padx=(0,7))
        self.c_phase=tk.StringVar()
        ttk.Label(page,textvariable=self.c_phase,wraplength=1000).grid(row=6,column=0,columnspan=3,sticky="w")
        page.columnconfigure(2, weight=1)
        self.c_live = LiveCurrentPanel(page, base, self._collision_feedback_frame)
        self.c_live.grid(row=7, column=0, columnspan=3, sticky="ew", pady=(7, 0))
        if not getattr(type(self),"defer_secondary_pages",False):
            self._build_legacy_grasp()
        self._collision_tick()

    def _collision_feedback_frame(self, client):
        with self._motion_guard:
            if self._client is not client:
                return None, 0.
            return self._feedback_payload, self._feedback_at

    def _grasp_positions(self, client, axes):
        """Timestamped measured positions in command coordinates, never previously sent targets."""
        with self._motion_guard:
            now=time.perf_counter()
            if client is None or self._client is not client:
                return {}
            positions={}
            for mid in axes:
                record=self._position_feedback.get(mid)
                if record is not None and 0 <= now-record[1] <= GRASP_FEEDBACK_AGE_S:
                    value, stamp=record
                    if mid not in ROTARY:
                        value*=self._motion_feedback_polarities.get(mid,1.)
                    positions[mid]=(value,stamp)
            return positions

    def _thumb_selection(self):
        return tuple(mid for mid in THUMB_AXES if self.c_thumb_axes[mid][0].get())

    def _collision_teach_thumb(self):
        axes=self._thumb_selection()
        if not axes:
            return
        positions=self._grasp_positions(self._client,axes)
        missing=[mid for mid in axes if mid not in positions]
        if missing:
            messagebox.showerror("读取拇指角度","缺少新鲜实测角度："+"、".join(missing),parent=self)
            return
        for mid in axes:
            self.c_thumb_axes[mid][1].set(f"{positions[mid][0]:.3f}")

    def _build_legacy_grasp(self):
        if self._legacy_built:
            return
        page=self.c_legacy
        toolbar=ttk.Frame(page);toolbar.pack(anchor="w",pady=4)
        self.a_load=ttk.Button(toolbar,text="加载模型文件夹…",command=self._collision_choose)
        self.a_threshold=ttk.Button(toolbar,text="接触阈值…",command=lambda:ThresholdDialog(self))
        for b in (self.a_load,self.a_threshold): b.pack(side="left",padx=3)
        ttk.Label(page,textvariable=self.c_model_label).pack(anchor="w")
        self.a_thumb_panel=ThumbOppositionPanel(page,self)
        self.a_thumb_panel.pack(anchor="w",pady=(2,3))
        knobs=ttk.Frame(page);knobs.pack(anchor="w",pady=6)
        self.a_vars={}
        self.a_inputs=[]
        for col,(key,label,default) in enumerate((
                ("level","追加档位 (mA)","100"),("tolerance","MCP 容差 (mA)","20"),
                ("limit","实测电流上限 (mA)","1500"),("window","单向微调上限 (mm)","1"),
                ("speed","接近峰值 (mm/s)","2"))):
            ttk.Label(knobs,text=label).grid(row=0,column=col,padx=4,sticky="w")
            var=tk.StringVar(value=default);self.a_vars[key]=var
            if key=="level":
                self.a_level=ttk.Combobox(knobs,textvariable=var,values=GRASP_LEVELS_MA,width=9)
                widget=self.a_level
            else:
                widget=ttk.Entry(knobs,textvariable=var,width=10)
                self.a_inputs.append(widget)
            widget.grid(row=1,column=col,padx=4,sticky="w")
        self.a_apply=ttk.Button(knobs,text="应用档位",command=self._apply_grasp_level)
        self.a_apply.grid(row=1,column=5,padx=6)
        ttk.Label(page,text=f"接触停稳后，MCP 追加所选档位。勾选食指 DIP 时，S11 在自身基准上追加档位的 {INDEX_DIP_FRACTION:.0%}，容差按停稳时的波动自动设置。其余参与的 PIP、DIP 保持位置。",wraplength=850,justify="left").pack(anchor="w")
        grid=ttk.Frame(page);grid.pack(anchor="w",pady=5)
        for col,title in enumerate(("手指","MCP 目标 mm","PIP 目标 mm","DIP 目标 mm","抓握状态")):
            ttk.Label(grid,text=title).grid(row=0,column=col,padx=5,sticky="w")
        self.a_rows={};self.a_status={}
        joint_columns = {"MCP": 1, "PIP": 2, "DIP": 3}
        wiring = dict(zip(IDS, WIRING))
        for row,f in enumerate(FINGER_ORDER,1):
            enabled=tk.BooleanVar(value=False)
            check=ttk.Checkbutton(grid,text=FINGERS[f]["zh"],variable=enabled)
            check.grid(row=row,column=0,sticky="w");self.a_inputs.append(check)
            for mid in FINGERS[f]["ids"]:
                col = joint_columns[wiring[mid][2]]
                box=ttk.Frame(grid);box.grid(row=row,column=col,padx=2,sticky="w")
                joint=enabled if col==1 else tk.BooleanVar(value=True)
                end=tk.StringVar(value=self.c_rows[mid][1].get())
                self.a_rows[mid]=(enabled,joint,end)
                if col>1:
                    b=ttk.Checkbutton(box,variable=joint);b.pack(side="left");self.a_inputs.append(b)
                entry=ttk.Entry(box,textvariable=end,width=7);entry.pack(side="left");self.a_inputs.append(entry)
            var=tk.StringVar(value="未参与");self.a_status[f]=var
            ttk.Label(grid,textvariable=var,wraplength=540,justify="left").grid(row=row,column=4,padx=4,sticky="w")
        actions=ttk.Frame(page);actions.pack(anchor="w",pady=5)
        self.a_start=ttk.Button(actions,text="开始分档抓握",style="Accent.TButton",command=lambda:self._collision_start(graded=True))
        self.a_back=ttk.Button(actions,text="松手并回到抓前位置",command=self._collision_return)
        self.a_end=ttk.Button(actions,text="停止位置发送",command=self._collision_stop)
        for b in (self.a_start,self.a_back,self.a_end): b.pack(side="left",padx=3)
        self.a_phase=tk.StringVar(value="就绪")
        ttk.Label(page,textvariable=self.a_phase).pack(anchor="w",pady=3)
        self.a_table=ttk.Treeview(page,columns=("motor","pos","actual","pred","res","base","target","band"),show="headings",height=6)
        for key,label in zip(self.a_table["columns"],("调节电机","实测位置 mm¹","实测 mA","空载预测 mA","滤波残差 mA","停稳基准 mA","当前目标 mA","容差 mA")):
            self.a_table.heading(key,text=label)
            self.a_table.column(key,width=106,anchor="center",stretch=True)
        self.a_table.pack(fill="x",pady=4)
        for f in FINGER_ORDER:
            self.a_table.insert("","end",iid=f,values=(FINGERS[f]["zh"]+" MCP "+CHANNELS[f][0],*(["—"]*7)))
            if f=="index":
                self.a_table.insert("","end",iid=INDEX_DIP,values=("食指 DIP "+INDEX_DIP,*(["—"]*7)))
        ttk.Label(page,text="¹ 位置按闭合方向为正。残差 = 预测 − 实测；SELF 直线电机按 1.374 mA/Iq 码换算。").pack(anchor="w")
        self._legacy_built=True

    def _apply_grasp_level(self):
        try:
            value=grasp_level_ma(self.a_vars["level"].get())
            plan=self.c_plan
            if isinstance(plan,GradedGraspPlan) and self._motion_active() and plan.phase in ("waiting","closing"):
                plan.set_level(value)
                self._cap.note_event("grasp_level_changed",{"trajectory_id":plan.trajectory_id,"increment_ma":value})
            self.a_vars["level"].set(f"{value:g}")
        except ValueError as exc:
            messagebox.showerror("抓握档位",str(exc),parent=self)

    def _graded_tick(self,plan,active,available,states,can_return):
        own=isinstance(plan,GradedGraspPlan)
        running=own and active and self._motion_report.get("controller")==plan.controller
        selected=[m for m,(finger,joint,_) in self.a_rows.items() if finger.get() and joint.get()]
        ready=bool(selected) and all(f in self.c_profiles for f in FINGER_ORDER if CHANNELS[f][0] in selected)
        for b in self.a_inputs:b.state(["disabled" if active else "!disabled"])
        for b,on in ((self.a_load,not active and not self.c_loading),
                     (self.a_threshold,not active and bool(self.c_profiles)),
                     (self.a_start,available and ready and not self.c_loading),
                     (self.a_level,not active or running and plan.phase in ("waiting","closing")),
                     (self.a_apply,running and plan.phase in ("waiting","closing")),
                     (self.a_back,own and can_return),
                     (self.a_end,running)):
            b.state(["!disabled" if on else "disabled"])
        report=self._motion_report if own and self._motion_report.get("controller")==plan.controller else {}
        phase=report.get("phase","")
        phase_text={"waiting":"等待有效反馈","closing":"分指接近 / 导纳抓持","closed":"各指已停，可松手",
                    "returning":"正在松手","returned":"实测已回到抓前位置","paused":"已暂停"}.get(phase,"就绪")
        if report.get("error") or report.get("reason"):phase_text+=" · "+str(report.get("error") or report["reason"])
        if own and not active and phase not in ("returned",""):phase_text="已停止发送 · "+phase_text
        if own and not active and can_return:phase_text="已停止发送，可松手并回到抓前位置"
        if self.a_phase.get()!=phase_text:self.a_phase.set(phase_text)
        for f,var in self.a_status.items():
            mid=CHANNELS[f][0]
            state=states.get(f,{}) if own else {}
            row=report.get("grasp",{}).get(f,{})
            label=row.get("status","待抓握" if mid in selected else "未参与")
            if phase=="closing" and "dip" in row and not label.startswith("保护停指"):
                label="MCP "+label+" · DIP "+row["dip"]["status"]
            if state.get("coverage") and "外推" in state["coverage"] and phase=="closing":
                label+=" · "+state["coverage"]
            if phase in ("returning","returned") and f in plan.fingers:label=phase_text
            if self.a_status[f].get()!=label:var.set(label)
            self._update_grasp_row(f,mid,state,row)
            if f=="index":
                dip_state=state if own and INDEX_DIP in plan.selected else {}
                self._update_grasp_row(INDEX_DIP,INDEX_DIP,dip_state,row.get("dip",{}))

    def _update_grasp_row(self,item,mid,state,row):
        rd=state.get("readings",{}).get(mid,{})
        values=[state.get("positions",{}).get(mid)]
        values.extend(rd[k]*LINEAR_IQ_MA_PER_COUNT if k in rd else None for k in ("measured","predicted","residual"))
        values.extend(row.get(k) for k in ("contact_ma","target_ma","tolerance_ma"))
        previous=self.a_table.item(item,"values")
        cells=(previous[0],*["—" if x is None else f"{x:.2f}" for x in values])
        if tuple(previous)!=cells:self.a_table.item(item,values=cells)

    def _collision_tab(self,event):
        if event.widget == self.c_modes and self.c_modes.select() == str(self.c_legacy):
            self._build_legacy_grasp()
            self._collision_tick()

    def _collision_choose(self):
        initial=self.c_folder or self.c_base.DOWNLINK_INITIAL_CONFIG_PATH.parents[1] / "models"
        folder=filedialog.askdirectory(parent=self,title="选择五指空载电流模型文件夹",initialdir=str(initial) if initial.is_dir() else str(Path.home()))
        if folder:
            self._collision_load(folder)

    def _collision_load(self, folder):
        if self.c_loading or self._motion_active():
            return
        self.c_loading=True
        self.c_models,self.c_profiles,self.c_defaults,self.c_hashes={},{},{},{}
        self.c_model_label.set("正在加载并核对模型…")
        def work():
            try:
                directory,models,hashes=load_models(folder)
                default=presets(self.c_base.APP_DIR,hashes,directory)
                self.c_result.put((directory,models,hashes,default,None))
            except Exception as exc:
                self.c_result.put((None,{},{},{},str(exc)))
        threading.Thread(target=work,name="load-finger-models",daemon=True).start()
        self._collision_tick()

    def _collision_initial_positions(self, selected, *, for_return=False):
        with self._motion_guard:
            feedback=self._motion_feedback(selected)
            if for_return:
                fresh=self._grasp_positions(self._client,selected)
                missing=[mid for mid in selected if mid not in fresh]
                if missing:
                    raise ValueError("回位缺少最近 150 ms 的位置反馈："+"、".join(missing))
        missing=[mid for mid in selected if mid not in feedback]
        if missing:
            payload, received = self._collision_feedback_frame(self._client)
            detail = "尚未收到可解析的手部遥测帧"
            if payload is not None:
                _, mit_mask, _, self_mask = struct.unpack_from("<HHII", payload)
                age = max(0., time.perf_counter() - received)
                detail = f"末帧距今 {age:.2f} s，自研电机在线位 0x{self_mask:05X}，MIT 在线位 0x{mit_mask:X}"
            raise ValueError("缺少新鲜位置反馈："+"、".join(missing)+"。"+detail+"。请在“上行遥测”核对在线状态和位置。")
        with self._lock:
            current=dict(zip(IDS,(*self._snap_self,*self._snap_mit_pos)))
        with self._motion_guard:
            last_wire=dict(self._last_wire_positions)
            payload=self._feedback_payload
        # Full-hand packets require a holding target for unselected motors too.
        # On a new connection, use the device's existing reference when available.
        fresh=self._feedback()
        if payload is not None:
            mask=struct.unpack_from("<I",payload,8)[0]
            for i,mid in enumerate(IDS[:18]):
                if mid in fresh and mask & (1<<i) and mid not in last_wire:
                    ref=struct.unpack_from("<f",payload,28+i*24)[0]
                    target=ref if mid in ROTARY else abs(ref)
                    lo,hi=SDK_POSITION_LIMITS[mid]
                    if math.isfinite(target) and lo<=target<=hi:
                        current[mid]=target
            current.update({m:fresh[m] for m in IDS[18:] if m in fresh})
        current.update(last_wire)
        current.update(feedback)
        return current

    def _thumb_start(self, restore=False):
        try:
            client=self._client
            if client is None or self._ota_busy or self._iap_busy or self._motion_active() or (self._stream_thread and self._stream_thread.is_alive()):
                raise ValueError("请先连接设备并结束其他运动或升级")
            if restore:
                if self.c_thumb_origin is None or self.c_thumb_origin[0] is not client:
                    raise ValueError("本次连接尚未记录对掌前角度")
                targets=dict(self.c_thumb_origin[1])
            else:
                axes=self._thumb_selection()
                if not axes:
                    raise ValueError("请选择 MIT0 或 MIT1")
                targets={}
                for mid in axes:
                    try:
                        targets[mid]=float(self.c_thumb_axes[mid][1].get())
                    except ValueError:
                        raise ValueError(f"请填写或读取 {mid} 的目标输出角度（°）") from None
            measured=self._grasp_positions(client,targets)
            missing=[mid for mid in targets if mid not in measured]
            if missing:
                raise ValueError("缺少新鲜实测角度："+"、".join(missing))
            current=self._collision_initial_positions(targets)
            recipe=default_recipe()
            recipe.update(cyclic=False,rotary_speed=self.c_thumb_speed.get())
            for mid,target in targets.items():
                lo,hi=SDK_POSITION_LIMITS[mid]
                recipe["motors"][mid]=dict(selected=True,start=current[mid],end=target,min=lo,max=hi)
            plan=ThumbOppositionPlan(recipe,current,lambda axes:self._grasp_positions(client,axes))
            self._tap_client()
            self._cap.note_event("thumb_opposition_start",{"trajectory_id":plan.trajectory_id,
                "restore":restore,"targets_output_deg":targets,"recipe":plan.recipe})
            if not restore:
                self.c_thumb_origin=(client,{mid:current[mid] for mid in targets})
            self.c_thumb_plan,self.c_thumb_restoring=plan,restore
            self._motion_stop.clear();self._motion_hold.clear()
            self._motion_report={"controller":plan.controller,"phase":plan.phase,"values":current}
            self._set_win_timer(True)
            self._motion_thread=threading.Thread(target=self._motion_worker,args=(plan,client),name="thumb-opposition",daemon=True)
            self._motion_thread.start()
            self._collision_tick()
        except Exception as exc:
            if not self._motion_active():self._set_win_timer(False)
            messagebox.showerror("独立对掌",str(exc),parent=self)

    def _thumb_stop(self):
        if self._motion_report.get("controller")=="thumb_opposition" and self._motion_active():
            self._stop_motion()
            self._collision_tick()

    def _collision_start(self,graded=False):
        stream=None
        try:
            if self._client is None or self._ota_busy or self._iap_busy or self._motion_active() or (self._stream_thread and self._stream_thread.is_alive()):
                raise ValueError("请先连接设备并结束其他运动或升级")
            if self.c_loading or not self.c_models:
                raise ValueError("请先加载模型文件夹")
            if graded:
                selected=[m for m,(finger,joint,_) in self.a_rows.items() if finger.get() and joint.get()]
            else:
                selected=[mid for mid,(check,_) in self.c_rows.items() if check.get()]
            if not selected: raise ValueError("请选择参与闭合的电机")
            fingers=[f for f,ids in FINGER_MOTORS.items() if set(selected).intersection(ids)]
            for f in fingers:
                if f not in self.c_models or f not in self.c_profiles:
                    raise ValueError(FINGERS[f]["zh"]+"需要对应模型和已设置的阈值")
            current=self._collision_initial_positions(selected)
            recipe=default_recipe();recipe.update(cyclic=False,**{k:v.get() for k,v in self.c_speeds.items()})
            if graded:
                recipe["linear_speed"]=parameter(self.a_vars["speed"].get(),"接近峰值 mm/s",.1,4)
            for mid in selected:
                target=float(self.a_rows[mid][2].get() if graded else self.c_rows[mid][1].get())
                if mid not in ROTARY and target < current[mid]-1e-6:
                    raise ValueError(mid+" 的闭合目标小于当前位置")
                lo,hi=SDK_POSITION_LIMITS[mid]
                for model in self.c_models.values():
                    limit=model.closing_position_max_mm.get(mid)
                    if limit is not None:
                        hi=min(hi,limit)
                        if target>hi or current[mid]>hi+1e-9:
                            raise ValueError(f"{mid} 当前模型的闭合行程上限为 {hi:g} mm，请核对目标和实测起点")
                recipe["motors"][mid]=dict(selected=True,start=current[mid],end=target,min=lo,max=hi)
            profiles={f:self.c_profiles[f] for f in fingers}
            stream=CollisionStream(self.c_base,self.c_models,profiles)
            if graded:
                settings={k:self.a_vars[k].get() for k in ("level","tolerance","limit","window")}
                plan=GradedGraspPlan(recipe,current,stream,self._motion_feedback_polarities,**settings)
            else:
                mode=self.c_stop.get()
                plan=CollisionPlan(recipe,current,stream,mode!=0,self._motion_feedback_polarities,auto_return=mode==2)
            self._tap_client()
            self._cap.note_event("graded_current_grasp_start" if graded else "finger_collision_start",
                    {"grasp_settings":settings if graded else None,"trajectory_id":plan.trajectory_id,"recipe":plan.recipe,
                     "stop_on_contact":plan.stop_on_contact,"auto_return":plan.auto_return,
                     "profiles":profiles,"model_folder":str(self.c_folder)})
            self.c_plan=plan
            self.c_plan_client=self._client
            self._launch_collision_motion(plan,current)
        except Exception as exc:
            if stream is not None: stream.stop()
            if not self._motion_active(): self._set_win_timer(False)
            messagebox.showerror("电流导纳抓握" if graded else "碰撞检测",str(exc),parent=self)

    def _launch_collision_motion(self,plan,current):
        self._motion_stop.clear()
        self._motion_hold.clear()
        self._motion_report={"controller":plan.controller,"phase":plan.phase,"values":current}
        self._set_win_timer(True)
        self._motion_thread=threading.Thread(target=self._motion_worker,args=(plan,self._client),name="finger-collision-motion",daemon=True)
        plan.stream.thread.start()
        self._motion_thread.start()
        self.c_manually_stopped=False
        self._collision_tick()

    def _can_collision_return(self,active,available):
        plan=self.c_plan
        if (not plan or self._client is None or self._client is not self.c_plan_client
                or plan.phase=="returned" or getattr(plan,"release_failed",False)):
            return False
        if active:
            return (self._motion_report.get("controller")==plan.controller and not self._motion_stop.is_set()
                    and plan.phase!="returning")
        return available and self.c_manually_stopped

    def _collision_return(self):
        plan=self.c_plan
        active=self._motion_active()
        available=not (self._ota_busy or self._iap_busy or (self._stream_thread and self._stream_thread.is_alive()))
        if not self._can_collision_return(active,available):
            return
        if active:
            plan.request_return()
            return
        stream=None
        try:
            current=self._collision_initial_positions(plan.selected,for_return=True)
            stream=CollisionStream(self.c_base,{}, {})
            plan.prepare_stopped_return(current, stream, self._motion_feedback_polarities)
            self._cap.note_event("grasp_return_after_stop",{"trajectory_id":plan.trajectory_id,
                "from":{m:current[m] for m in plan.selected},"to":{m:plan.current[m] for m in plan.selected}})
            self._launch_collision_motion(plan,current)
        except Exception as exc:
            if stream is not None:stream.stop()
            if not self._motion_active():self._set_win_timer(False)
            messagebox.showerror("回到初始位置",str(exc),parent=self)

    def _collision_stop(self):
        if self.c_plan and self._motion_active() and self._motion_report.get("controller")==self.c_plan.controller:
            self.c_manually_stopped=True
            self._stop_motion()
            self._collision_tick()

    def _collision_tick(self):
        try:
            directory,models,hashes,defaults,error=self.c_result.get_nowait()
        except queue.Empty:
            pass
        else:
            self.c_loading=False
            self.c_folder,self.c_models,self.c_hashes,self.c_defaults=directory,models,hashes,defaults
            self.c_profiles=copy.deepcopy(defaults)
            for model in models.values():
                for mid,limit in model.closing_position_max_mm.items():
                    entries=[self.c_rows[mid][1]]
                    if self._legacy_built: entries.append(self.a_rows[mid][2])
                    for entry in entries:
                        try:
                            if float(entry.get()) <= limit: continue
                        except ValueError:
                            pass
                        entry.set(f"{limit:g}")
            self.c_model_label.set("加载失败 · "+error if error else f"已加载 {len(models)} 指模型 · {directory}")
        active=self._motion_active()
        stream_busy=bool(self._stream_thread and self._stream_thread.is_alive())
        plan=self.c_plan
        own=bool(plan and self._motion_report.get("controller")==plan.controller)
        closing=[mid for mid,(check,_) in self.c_rows.items() if check.get()]
        thumb_axes=self._thumb_selection()
        selected = {f for f,ids in FINGER_MOTORS.items() if set(closing).intersection(ids)}
        self.c_live.configure_source(self._client, self.c_models, display_motors(set(closing).union(thumb_axes)))
        available=self._client is not None and not self._ota_busy and not self._iap_busy and not active and not stream_busy
        can_return=self._can_collision_return(active,available)
        thumb_own=self._motion_report.get("controller")=="thumb_opposition"
        can_restore=self.c_thumb_origin is not None and self.c_thumb_origin[0] is self._client
        state=(active,self.c_loading,bool(self.c_models),bool(available and selected and selected<=self.c_profiles.keys()),
               own,plan.phase if plan else None,thumb_axes,available,can_restore,thumb_own,stream_busy,self._legacy_built,can_return)
        if state!=getattr(self,"_collision_controls",None):
            self._collision_controls=state
            for b in self.c_widgets: b.configure(state="disabled" if active else "normal")
            panels=(self.c_thumb_panel,self.a_thumb_panel) if self._legacy_built else (self.c_thumb_panel,)
            for panel in panels:
                panel.update_controls(thumb_axes,active or stream_busy,available,can_restore,active and thumb_own)
            for b,enabled in ((self.c_load,not active and not self.c_loading),
                    (self.c_threshold,not active and not self.c_loading and bool(self.c_models)),
                    (self.c_start,state[3]),(self.c_back,can_return),
                    (self.c_end,active and own)):
                b.configure(state="normal" if enabled else "disabled")
        states=plan.stream.snapshot()[1] if plan else {}
        if self._legacy_built and self.c_modes.select()==str(self.c_legacy):
            self._graded_tick(plan,active,available,states,can_return)
        for f,var in self.c_status.items():
            s=(plan.closing_states if plan and plan.closing_states is not None else states).get(f,{})
            if plan and f in plan.fingers and (active and own or not active):
                hit=plan.auto_hits.get(f) or s.get("hit")
                if hit and hit.get("safety"):
                    unit=hit["unit"]
                    label=(f"保护停指 · {hit['motor']} {hit['reason']} · 触发时指令 {hit['command']:.2f} / "
                           f"实测 {hit['position']:.2f} {unit}")
                elif isinstance(plan,GradedGraspPlan):
                    label=self._motion_report.get("grasp",{}).get(f,{}).get("status","导纳抓握")
                elif hit:
                    label="已碰撞 · "+hit["reason"]+f" · 触发位置 {hit['position']:.2f} mm"+(" · 停指" if plan.stop_on_contact else " · 继续闭合")
                    if hit.get("notices"): label+=" · "+" · ".join(hit["notices"])
                    if "confirmed_ms" in hit:
                        mids=CHANNELS[f] if hit["reason"] in ("MCP+DIP","MCP+PIP") else CHANNELS[f][:1]
                        ratios=[]
                        for mid in mids:
                            r=hit["readings"][mid]
                            fraction=hit.get("assist",self.c_profiles.get(f,{}).get("assist",1.)) if mid==mids[0] and len(mids)>1 else 1.
                            ratios.append(f"{mid} {r['residual']:.0f}/{r['high']*fraction:.0f}")
                        label+=f"\n确认 {hit['confirmed_ms']} ms，残差/触发门槛（Iq 码）"+"、".join(ratios)
                elif plan.phase=="paused" or (not active and plan.phase not in ("returned","closed")):
                    label="检测中断 · 未确认碰撞"
                elif plan.phase in ("closed","returning","returned") or not active:
                    label="未检出" if s.get("covered") or s.get("extrapolated") else "未能判定"
                    if s.get("extrapolated"): label+=" · 含外推判定"
                    if s.get("unknown"): label+=" · 部分行程未判定"
                else:
                    label=s.get("status","等待反馈")
                if f in plan.auto_status:
                    action = plan.auto_status[f]
                    if f in plan.auto_moves and (not active or plan.phase!="closing"):
                        action = "自动回位已中断"
                    label+=" · "+action
                if (hit and not isinstance(plan,GradedGraspPlan) and (hit.get("safety") or plan.stop_on_contact)
                        and plan.phase not in ("returning","returned") and self._client is self.c_plan_client):
                    mid=hit.get("motor") or CHANNELS[f][0]
                    label+="\n"+self.c_live.live_motor_text(mid)
            elif f in selected:
                label="待闭合" if f in self.c_profiles else "待设置阈值" if self.c_models else "待加载模型"
            elif f=="thumb" and thumb_axes:
                label="仅对掌"
            else:
                label="未参与"
            if var.get()!=label:var.set(label)
        phase="就绪"
        if own:
            descriptions={"waiting":"等待所选手指的有效电流、位置和温度","closing":"正在闭合并检测",
                          "closed":"闭合结束，保持当前位置，可点击「回到初始位置」",
                          "paused":"已保持当前位置，可点击「回到初始位置」","returning":"正在返回初始位置",
                          "returned":"已发至本次初始位置"}
            phase=descriptions.get(plan.phase,plan.phase)
            if plan.reason: phase+=" · "+plan.reason
            if not active and plan.phase!="returned":phase="已停止发送"
            if self._motion_report.get("error"):phase="发送已停止 · "+self._motion_report["error"]
        if can_return and not active:phase="已停止发送，可点击「回到初始位置」"
        if self.c_phase.get()!=phase:self.c_phase.set(phase)
        if thumb_own and self.c_thumb_plan is not None:
            thumb=self.c_thumb_plan
            label="正在恢复对掌前角度" if self.c_thumb_restoring else "正在对掌"
            if thumb.phase=="complete":
                label="已恢复对掌前角度" if self.c_thumb_restoring else "对掌已到位"
            elif thumb.phase=="paused":
                label="对掌已暂停 · "+thumb.reason
            elif not active:
                label="对掌发送已停止"
            if self._motion_report.get("error"):
                label="对掌发送已停止 · "+self._motion_report["error"]
            if self.c_thumb_status.get()!=label:self.c_thumb_status.set(label)

    def _current_tick(self):
        self._collision_tick()
