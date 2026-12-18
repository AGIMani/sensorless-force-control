"""Daxian application chrome only. No device, motion, model or page logic.

Wrap the existing app at its entry point, leaving all page builders and command
callbacks untouched. The supplied company logo is bundled without modification.
"""
from pathlib import Path
import sys
import tkinter as tk
from tkinter import ttk

APP_TITLE = '达显身手直驱灵巧手力位混合控制软件'
BLUE = '#008BCB'
BLUE_DARK = '#0075AD'
NAVY = '#15354B'
BACKGROUND = '#F3F6FA'
WHITE = '#FFFFFF'
BORDER = '#DAE4EC'
MUTED = '#64788B'
PALE = '#EAF5FB'
FONT = 'Microsoft YaHei UI'


def install_styles(app):
    style = ttk.Style(app)
    style.configure('.', background=BACKGROUND, foreground=NAVY, font=(FONT,10))
    style.configure('TFrame',background=BACKGROUND)
    style.configure('TLabel',background=BACKGROUND,foreground=NAVY)
    style.configure('Card.TFrame',background=WHITE)
    style.configure('Card.TLabel',background=WHITE,foreground=NAVY)
    style.configure('Muted.TLabel',background=WHITE,foreground=MUTED)
    style.configure('Card.TLabelframe',background=WHITE,relief='solid',borderwidth=1,bordercolor=BORDER)
    style.configure('Card.TLabelframe.Label',background=WHITE,foreground=BLUE_DARK,font=(FONT,10,'bold'))
    style.configure('TLabelframe',background=BACKGROUND,bordercolor=BORDER,relief='solid',borderwidth=1)
    style.configure('TLabelframe.Label',background=BACKGROUND,foreground=NAVY,font=(FONT,10,'bold'))
    style.configure('TButton',background=WHITE,foreground=NAVY,bordercolor=BORDER,
                    lightcolor=WHITE,darkcolor=WHITE,relief='flat',padding=(12,7),font=(FONT,10))
    style.map('TButton',background=[('disabled','#F0F3F6'),('pressed','#D7ECF7'),('active',PALE)],
              foreground=[('disabled','#98A6B4')],bordercolor=[('active',BLUE)])
    style.configure('Accent.TButton',background=BLUE,foreground=WHITE,bordercolor=BLUE,
                    lightcolor=BLUE,darkcolor=BLUE,font=(FONT,10,'bold'))
    style.map('Accent.TButton',background=[('disabled','#ACD7EC'),('pressed','#006A9D'),('active',BLUE_DARK)],
              foreground=[('disabled',WHITE),('!disabled',WHITE)],bordercolor=[('!disabled',BLUE)])
    style.configure('TEntry',fieldbackground=WHITE,foreground=NAVY,bordercolor=BORDER,
                    lightcolor=WHITE,darkcolor=WHITE,padding=5)
    style.map('TEntry',bordercolor=[('focus',BLUE)])
    style.configure('TCombobox',fieldbackground=WHITE,background=WHITE,foreground=NAVY,
                    bordercolor=BORDER,arrowcolor=MUTED,padding=5)
    style.map('TCombobox',fieldbackground=[('readonly',WHITE)],selectbackground=[('readonly',PALE)],
              selectforeground=[('readonly',NAVY)],bordercolor=[('focus',BLUE)])
    style.configure('TNotebook',background=BACKGROUND,borderwidth=0,tabmargins=(0,0,0,0))
    style.configure('TNotebook.Tab',background=WHITE,foreground=MUTED,
                    bordercolor=BORDER,lightcolor=WHITE,darkcolor=WHITE,
                    padding=(12,9),font=(FONT,10,'bold'))
    style.map('TNotebook.Tab',background=[('selected',BLUE_DARK),('active',PALE)],
              foreground=[('selected',WHITE),('active',BLUE_DARK)],
              lightcolor=[('selected',BLUE_DARK)],darkcolor=[('selected',BLUE_DARK)],
              bordercolor=[('selected',BLUE_DARK)])
    style.configure('Vertical.TScrollbar',background='#CFDDE8',troughcolor=BACKGROUND,
                    bordercolor=BACKGROUND,arrowcolor=MUTED,lightcolor='#CFDDE8',darkcolor='#CFDDE8')
    style.configure('Horizontal.TScrollbar',background='#CFDDE8',troughcolor=BACKGROUND,
                    bordercolor=BACKGROUND,arrowcolor=MUTED)
    style.configure('Status.TFrame',background='#EAF0F5')
    style.configure('Status.TLabel',background='#EAF0F5',foreground=MUTED,font=(FONT,9))
    style.configure('Brand.Footer.TLabel',background='#EAF0F5',foreground=BLUE_DARK,font=(FONT,9,'bold'))
    style.configure('Brand.Connection.TFrame',background=WHITE,bordercolor=BORDER,
                    relief='solid',borderwidth=1)
    style.configure('Telem.Treeview.Heading',background=NAVY,foreground=WHITE,
                    lightcolor=NAVY,darkcolor=NAVY,bordercolor=NAVY)
    style.map('Telem.Treeview.Heading',background=[('active','#21465E')])
    app.configure(background=BACKGROUND)


def decorate_shell(app):
    app.title(APP_TITLE)
    app.iconname('达显身手 · 力控抓握')
    # Replace only the old product header; keep its variables/callbacks alive.
    old_header = next(child for child in app.winfo_children()
                      if isinstance(child,ttk.Frame) and child.cget('style')=='Header.TFrame')
    connection = app.cmb_link.master.master
    old_header.pack_forget()
    header = tk.Frame(app,background=WHITE)
    header.pack(fill='x',before=connection)
    inner = tk.Frame(header,background=WHITE)
    inner.pack(fill='x',padx=22,pady=14)
    asset_root = Path(getattr(sys,'_MEIPASS',Path(__file__).resolve().parent))/'assets'
    app._brand_logo = tk.PhotoImage(file=str(asset_root/'daxian_header.png'),master=app)
    app.iconphoto(True,app._brand_logo)
    tk.Label(inner,image=app._brand_logo,background=WHITE,borderwidth=0).pack(side='left',padx=(0,22))
    ttk.Separator(inner,orient='vertical').pack(side='left',fill='y',padx=(0,22),pady=5)
    badge = tk.Frame(inner,background=NAVY,padx=16,pady=10)
    badge.pack(side='right',padx=(18,0))
    tk.Label(badge,text='设备连接  /  USB · ETH',background=NAVY,foreground='#B5CDDD',
             font=(FONT,9),anchor='w').pack(anchor='w')
    app.lbl_led = tk.Label(badge,textvariable=app.var_led,background=NAVY,foreground='#F87171',
                          font=(FONT,10,'bold'),anchor='w',wraplength=210)
    app.lbl_led.pack(anchor='w',pady=(3,0))
    words = tk.Frame(inner,background=WHITE)
    words.pack(side='left',fill='x',expand=True)
    title = tk.Label(words,text='直驱灵巧手力位混合控制软件',background=WHITE,foreground=NAVY,
                     font=(FONT,19,'bold'),anchor='w',justify='left')
    title.pack(anchor='w')
    subtitle = tk.Label(words,text='力与位置控制模式切换  ·  柔顺控制  ·  接触状态处理  ·  抓取力调节及输出限制',
                        background=WHITE,foreground=MUTED,font=(FONT,9),anchor='w',justify='left')
    subtitle.pack(anchor='w',pady=(7,0))
    def fit(event):
        available = max(250,event.width-app._brand_logo.width()-310)
        title.configure(wraplength=available,font=(FONT,19 if available>420 else 15,'bold'))
        subtitle.configure(wraplength=available)
    inner.bind('<Configure>',fit)
    tk.Frame(app,height=3,background=BLUE).pack(fill='x',before=connection)
    connection.configure(style='Brand.Connection.TFrame')
    connection.pack_configure(padx=16,pady=(12,0))
    app.nb.pack_configure(padx=16,pady=(12,12))
    # Presentation order/default view only. Existing page widgets, commands and
    # notebook page identities remain exactly the same.
    app.nb.insert(0,app.tab_current)
    app.nb.tab(app.tab_current,text='  力控抓握  ')
    app.nb.select(app.tab_current)
    status = next(child for child in app.winfo_children()
                  if isinstance(child,ttk.Frame) and child.cget('style')=='Status.TFrame')
    status.pack_configure(before=app.nb)
    ttk.Label(status,text='达显身手  ·  A3.2 力控抓握工作台',style='Brand.Footer.TLabel').pack(side='right',padx=16)
    app._brand_header = header
    app._brand_title_label = title
    app._brand_subtitle_label = subtitle


def branded_app(App):
    class BrandedApp(App):
        defer_secondary_pages = True
        def _setup_style(self):
            super()._setup_style()
            install_styles(self)

        def _build_ui(self):
            super()._build_ui()
            decorate_shell(self)
    return BrandedApp
