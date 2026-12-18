"""Passive fixed-condition neural-network data collection page."""
from __future__ import annotations

import copy
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox


class NetworkDataMixin:
    def _build_network_data(self, parent):
        self.network_dir = tk.StringVar(value=self.var_cap_dir.get())
        self.network_split = tk.StringVar(value="train")
        self.network_index = tk.StringVar(value="1")
        self.network_condition = tk.StringVar(value="fixed_01")
        self.network_confirm = tk.BooleanVar(value=False)
        self.network_status = tk.StringVar(value="未采集 · 不改变运动命令")
        self.network_filename = tk.StringVar()
        self._network_seen_saved = None
        box = ttk.LabelFrame(parent, text="network_data · 空载基线训练数据", padding=18)
        box.pack(fill=tk.X, padx=4, pady=8)
        ttk.Label(box, text="保持固定手掌姿态；先开始采集，再到其他页面执行运动。电流保留原始值，训练时使用 60 ms 因果 EMA。", wraplength=1050).pack(anchor="w")
        form = ttk.Frame(box)
        form.pack(fill=tk.X, pady=14)
        form.columnconfigure(1, weight=1)
        ttk.Label(form, text="保存目录").grid(row=0, column=0, sticky="w")
        directory = ttk.Entry(form, textvariable=self.network_dir, width=65)
        directory.grid(row=0, column=1, padx=10, sticky="ew")
        browse = ttk.Button(form, text="浏览…", command=self._network_browse)
        browse.grid(row=0, column=2)
        ttk.Label(form, text="数据归属").grid(row=1, column=0, sticky="w", pady=14)
        choice = ttk.Frame(form)
        choice.grid(row=1, column=1, sticky="w", padx=10)
        train = ttk.Radiobutton(choice, text="训练集", variable=self.network_split, value="train")
        test = ttk.Radiobutton(choice, text="测试集", variable=self.network_split, value="test")
        train.pack(side=tk.LEFT)
        test.pack(side=tk.LEFT, padx=24)
        ttk.Label(form, text="序号").grid(row=2, column=0, sticky="w")
        index = ttk.Spinbox(form, from_=1, to=999999, textvariable=self.network_index, width=12)
        index.grid(row=2, column=1, padx=10, sticky="w")
        ttk.Label(form, text="固定工况标记").grid(row=3, column=0, sticky="w", pady=14)
        condition = ttk.Entry(form, textvariable=self.network_condition, width=30)
        condition.grid(row=3, column=1, padx=10, sticky="w")
        ttk.Label(box, text="同一姿态、装配与控制配置用同一工况标记；更换姿态或装配后另起标记。此标记不是重力补偿输入。", wraplength=1050).pack(anchor="w")
        confirm = ttk.Checkbutton(box, variable=self.network_confirm,
            text="确认本段为正常空载，未接触物体、自碰或限位，且采集期间保持同一手掌姿态")
        confirm.pack(anchor="w", pady=12)
        ttk.Label(box, textvariable=self.network_filename, font=("Microsoft YaHei UI", 12, "bold")).pack(anchor="w", pady=6)
        row = ttk.Frame(box)
        row.pack(fill=tk.X, pady=12)
        self.btn_network_start = ttk.Button(row, text="开始 network_data 采集", command=self._on_network_start, style="Accent.TButton")
        self.btn_network_start.pack(side=tk.LEFT)
        self.btn_network_stop = ttk.Button(row, text="停止并保存 JSON", command=self._on_cap_stop)
        self.btn_network_stop.pack(side=tk.LEFT, padx=10)
        ttk.Button(row, text="打开数据查看器", command=self._open_viewer).pack(side=tk.LEFT, padx=10)
        ttk.Label(box, textvariable=self.network_status, wraplength=1050).pack(anchor="w", pady=8)
        ttk.Label(box, text="文件示例：train_001.json / test_001.json。已存在的文件不会覆盖；保存成功后序号加 1，可自行修改。正常结束只保留一个 JSON；断电或写盘失败时保留恢复日志，避免丢失数据。", wraplength=1050).pack(anchor="w", pady=8)
        note = ttk.LabelFrame(parent, text="训练集与测试集怎么采", padding=18)
        note.pack(fill=tk.X, padx=4, pady=8)
        ttk.Label(note, text="建议按整段采集分配约 80% 训练、20% 测试，至少分别录制 3 段和 2 段。\n两侧到达同一点、慢速运动、换向、0.5/3/10/30 秒保持均应覆盖；测试集独立重新录制。\n训练程序不创建验证集，不把同一文件随机拆帧。测试集只在固定轮次训练完成后评估，不用于调学习率或选轮次。", wraplength=1050, justify=tk.LEFT).pack(anchor="w")
        self._network_editors = [directory, browse, train, test, index, condition, confirm]
        self.network_split.trace_add("write", self._network_name)
        self.network_index.trace_add("write", self._network_name)
        self._network_name()

    def _network_name(self, *_):
        try:
            n = int(self.network_index.get())
            if not 1 <= n <= 999999:
                raise ValueError()
            self.network_filename.set(f"将保存：{self.network_split.get()}_{n:03d}.json")
        except ValueError:
            self.network_filename.set("请输入 1-999999 的整数序号")

    def _network_browse(self):
        path = filedialog.askdirectory(initialdir=self.network_dir.get())
        if path:
            self.network_dir.set(path)

    def _on_network_start(self):
        if self._cap.active() or (self._saving_thread and self._saving_thread.is_alive()):
            return
        try:
            if not self.network_dir.get().strip():
                raise ValueError("请先选择保存目录")
            condition = self.network_condition.get().strip()
            if not condition or not self.network_confirm.get():
                raise ValueError("请填写工况标记并确认正常空载")
            index = int(self.network_index.get())
            spec = {"split": self.network_split.get(), "index": index,
                "condition_id": condition, "normal_free_confirmed": True}
            device = str(getattr(self._client, "port", "") or "") if self._client else None
            self._cap.mapping = copy.deepcopy(self._mapping)
            self._cap.start(Path(self.network_dir.get().strip()), "network", self._capture_param_values(), device, network=spec)
            self._capture_dirty = False
            self._capture_tick()
        except (ValueError, OSError, RuntimeError) as exc:
            messagebox.showerror("network_data", str(exc))

    def _network_tick(self, active, saving):
        locked = active or saving
        for widget in self._network_editors:
            widget.configure(state=tk.DISABLED if locked else tk.NORMAL)
        self.btn_network_start.configure(state=tk.DISABLED if locked else tk.NORMAL)
        network = getattr(self._cap, "network", None)
        self.btn_network_stop.configure(state=tk.NORMAL if active and network else tk.DISABLED)
        if network:
            st = self._cap.stats()
            self.network_status.set(f"{st['status']} · {st['samples']} 帧 · 丢弃 {st['dropped']} · {st['path']}" + (f"\n{st['error']}" if st['error'] else ""))
            if not locked and st["status"] == "已保存" and st["path"] != self._network_seen_saved:
                self._network_seen_saved = st["path"]
                self.network_index.set(str(min(999999, network["index"] + 1)))
        elif locked:
            self.network_status.set("普通数据采集正在录制或保存，完成后可开始 network_data")
        else:
            self.network_status.set("等待 network_data 采集 · 原始电流保留到 JSON")
