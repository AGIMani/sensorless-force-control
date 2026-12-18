"""Motion-page controls. Editing never writes to a device."""
import tkinter as tk
from tkinter import ttk, messagebox
from a3_feedforward import options, ROTARY_IDS, reference_angle_limits
from a3_motion import LABELS


class FeedforwardUiMixin:
    def _build_feedforward(self, parent):
        self._ff_settings = options()
        self.rec_gravity_enabled = tk.BooleanVar(value=False)
        self.rec_cogging_enabled = tk.BooleanVar(value=False)
        self.rec_ff_pose = [tk.StringVar(value=str(x)) for x in (0, 90, 0)]
        self.rec_ff_hint = tk.StringVar()
        box = ttk.LabelFrame(parent, text='前馈电流补偿 · 随往复运动／轨迹播放下发', padding=8)
        box.pack(fill=tk.X, pady=(0, 8))
        row = ttk.Frame(box)
        row.pack(fill=tk.X)
        self._ff_widgets = []
        for label, var in (('重力电流补偿', self.rec_gravity_enabled), ('齿槽力电流补偿（算法待接入）', self.rec_cogging_enabled)):
            widget = ttk.Checkbutton(row, text=label, variable=var, command=self._refresh_ff_hint)
            widget.pack(side=tk.LEFT, padx=(0, 18))
            self._ff_widgets.append(widget)
        button = ttk.Button(row, text='前馈参数…', command=self._feedforward_dialog)
        button.pack(side=tk.LEFT, padx=6)
        self._ff_widgets.append(button)
        button = ttk.Button(row, text='缺失姿态参考…', command=self._feedforward_reference_dialog)
        button.pack(side=tk.LEFT, padx=6)
        self._ff_widgets.append(button)
        row = ttk.Frame(box)
        row.pack(fill=tk.X, pady=6)
        ttk.Label(row, text='固定手腕姿态').pack(side=tk.LEFT, padx=(0, 10))
        for name, var in zip(('yaw °', 'pitch °', 'roll °'), self.rec_ff_pose):
            ttk.Label(row, text=name).pack(side=tk.LEFT)
            entry = ttk.Entry(row, textvariable=var, width=8)
            entry.pack(side=tk.LEFT, padx=(5, 12))
            self._ff_widgets.append(entry)
            var.trace_add('write', self._mark_capture_dirty)
        ttk.Label(row, text='默认 (0°, 90°, 0°)；按实测关节位置计算 Ig').pack(side=tk.LEFT)
        ttk.Label(box, textvariable=self.rec_ff_hint, wraplength=1120).pack(anchor='w')
        ttk.Label(box, text='只向本次参与运动的轴施加补偿；保持阶段继续补偿，“停止发送”清零。参数在开始时锁定。\n'
            '选择四指 MCP/PIP/DIP 直线电机时，只检查所选电机的实时反馈；同指其他关节缺失时沿用最近有效姿态，没有有效记录则使用参考角度（默认 0°）。\n'
            '需要配套 GLAB v2 H723 与直线电机固件；启动时逐电机确认，支持至 500 Hz 发包。旋转轴前馈暂未核验。齿槽算法未接入时，勾选该项会阻止开始。',
            wraplength=1120).pack(anchor='w', pady=(3, 0))
        self._refresh_ff_hint()

    def _feedforward_options(self):
        return options({**self._ff_settings, 'gravity_enabled': self.rec_gravity_enabled.get(),
            'cogging_enabled': self.rec_cogging_enabled.get(), 'pose_deg': [v.get() for v in self.rec_ff_pose]})

    def _apply_feedforward_options(self, settings):
        self._ff_settings = options(settings)
        self.rec_gravity_enabled.set(self._ff_settings['gravity_enabled'])
        self.rec_cogging_enabled.set(self._ff_settings['cogging_enabled'])
        for var, value in zip(self.rec_ff_pose, self._ff_settings['pose_deg']):
            var.set(f'{value:g}')
        self._refresh_ff_hint()

    def _refresh_ff_hint(self):
        self._mark_capture_dirty()
        cfg = self._ff_settings
        if self.rec_cogging_enabled.get():
            hint = '齿槽力算法待提供：当前不能启用运行，请先取消该项。'
        elif self.rec_gravity_enabled.get():
            hint = f"已选择重力前馈：比例 {cfg['gain']:g}，总限幅 ±{cfg['limit_a']:g} A，模型 {cfg['model_hz']:g} Hz；启动时核验固件能力。"
        else:
            hint = '前馈关闭：沿用原位置控制，不写入补偿电流。'
        self.rec_ff_hint.set(hint)

    def _feedforward_dialog(self):
        if self._motion_active():
            return
        dialog = tk.Toplevel(self)
        dialog.title('往复运动 · 前馈参数')
        dialog.transient(self)
        body = ttk.Frame(dialog, padding=16)
        body.pack(fill=tk.BOTH, expand=True)
        cfg = self._ff_settings
        variables = {}
        fields = [('gain', '重力补偿比例 (0～1)'), ('limit_a', '前馈电流限幅 A (≤1)'),
                  ('slew_a_s', '电流变化率 A/s'), ('ramp_s', '启动渐入 s'),
                  ('model_hz', '模型计算 Hz (20～100)'), ('tolerance_mm', '直线端点容差 mm'),
                  ('tolerance_deg', '旋转端点容差 °')]
        for i, (key, label) in enumerate(fields):
            ttk.Label(body, text=label).grid(row=i, column=0, sticky='w', pady=4)
            variables[key] = tk.StringVar(value=f'{cfg[key]:g}')
            ttk.Entry(body, textvariable=variables[key], width=14).grid(row=i, column=1, padx=12)
        convention = tk.StringVar(value=cfg['pose_convention'])
        ttk.Label(body, text='姿态约定').grid(row=7, column=0, sticky='w')
        ttk.Combobox(body, textvariable=convention, values=('A2', 'ZYX'), state='readonly', width=12).grid(row=7, column=1)
        ttk.Label(body, text='A2：Rz(yaw)·Rx(pitch)·Ry(roll)；与分析页面默认一致。\n'
            '已使用固定 MCP/PIP/DIP 推力系数和 640 g 已知电机质量。\n'
            'Ig 已包含推力系数方向，控制时加上 Ig；分析页 A−Ig 不改变下发方向。\n'
            '本版仅开放直线关节前馈；以下旋转系数仅保留方案配置，填入后也不会开放旋转轴前馈。',
            wraplength=650).grid(row=8, column=0, columnspan=4, sticky='w', pady=10)
        rotary = {}
        for i, mid in enumerate(ROTARY_IDS, 9):
            ttk.Label(body, text=LABELS[mid]).grid(row=i, column=0, sticky='w', pady=3)
            rotary[mid] = tk.StringVar(value=str(cfg['rotary_k'].get(mid, '')))
            ttk.Entry(body, textvariable=rotary[mid], width=14).grid(row=i, column=1)
        def apply():
            try:
                updated = options({**self._feedforward_options(), **{k: v.get() for k, v in variables.items()},
                    'pose_convention': convention.get(), 'rotary_k': {mid: v.get() for mid, v in rotary.items()}})
                if self._motion_active():
                    raise ValueError('请先停止发送再修改前馈参数')
                self._ff_settings = updated
                self._refresh_ff_hint()
                dialog.destroy()
            except Exception as exc:
                messagebox.showerror('前馈参数', str(exc), parent=dialog)
        ttk.Button(body, text='应用', command=apply).grid(row=15, column=1, pady=(14, 0))
        dialog.grab_set()

    def _feedforward_reference_dialog(self):
        if self._motion_active():
            return
        dialog = tk.Toplevel(self)
        dialog.title('四指直线电机 · 缺失姿态参考')
        dialog.transient(self)
        body = ttk.Frame(dialog, padding=16)
        body.pack(fill=tk.BOTH, expand=True)
        ttk.Label(body, text='选择四指 MCP/PIP/DIP 直线电机时生效。所选电机始终需要实时反馈。\n'
            '同指其他关节：使用有效反馈；缺失后沿用最近有效姿态；没有有效记录才使用下表。\n'
            '这里填写模型关节角度（°），不是电机行程 mm。默认 0°；请与实际固定姿态一致。',
            wraplength=700).grid(row=0, column=0, columnspan=5, sticky='w', pady=(0, 12))
        for col, label in enumerate(('手指', 'MCP °', '侧摆 °', 'PIP °', 'DIP °')):
            ttk.Label(body, text=label).grid(row=1, column=col, padx=10, pady=4)
        variables = {}
        groups = (('食指', ('S13','S15', 'S12', 'S11')), ('中指', ('S10','S14', 'S09', 'S08')),
                  ('无名指', ('S05','S07', 'S04', 'S03')), ('小指', ('S02','S06', 'S01', 'S00')))
        limits = reference_angle_limits()
        for row, (label, mids) in enumerate(groups, 2):
            ttk.Label(body, text=label).grid(row=row, column=0, sticky='w', pady=7)
            for col, mid in enumerate(mids, 1):
                cell = ttk.Frame(body)
                cell.grid(row=row, column=col, padx=10, pady=4)
                variables[mid] = tk.StringVar(value=f"{self._ff_settings['missing_pose_deg'][mid]:g}")
                ttk.Entry(cell, textvariable=variables[mid], width=10).pack()
                lo, hi = limits[mid]
                ttk.Label(cell, text=f'{mid}：{lo:.1f}～{hi:.1f}°').pack()
        def apply():
            try:
                if self._motion_active():
                    raise ValueError('请先停止发送再修改参考姿态')
                self._ff_settings = options({**self._feedforward_options(),
                    'missing_pose_deg': {mid: var.get() for mid, var in variables.items()}})
                self._refresh_ff_hint()
                dialog.destroy()
            except Exception as exc:
                messagebox.showerror('缺失姿态参考', str(exc), parent=dialog)
        ttk.Button(body, text='应用', command=apply).grid(row=6, column=3, pady=(12, 0))
        dialog.grab_set()
