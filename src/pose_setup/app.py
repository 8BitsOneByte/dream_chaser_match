#!/usr/bin/env python3
"""Manual initial-pose setup over SSH; never auto-moves on connection."""
import json,os,queue,subprocess,threading,time
from pathlib import Path
import tkinter as tk
from tkinter import ttk,filedialog,messagebox


class App:
    def __init__(self,root):
        self.root=root;self.proc=None;self.events=queue.Queue();self.busy=False;self.connected=False;self.armed=False;self.request_id=0;self.pose=None
        self.status=tk.StringVar(value='连接只读取状态，不会转动。')
        self.display=[tk.StringVar(value='—'),tk.StringVar(value='—')]
        self.step=tk.StringVar(value='10');self.settle=tk.StringVar(value='1.0')
        self.host=tk.StringVar(value='alisa@192.168.55.1')
        root.title('云台初始姿态调整');root.geometry('740x720');root.minsize(700,690)
        root.configure(bg='#edf2f7');root.option_add('*Font',('Noto Sans CJK SC',-17))
        outer=ttk.Frame(root,padding=20);outer.pack(fill='both',expand=True)
        ttk.Label(outer,text='初始姿态',font=('Noto Sans CJK SC',-28,'bold')).pack(anchor='w')
        bar=ttk.Frame(outer);bar.pack(fill='x',pady=12)
        ttk.Entry(bar,textvariable=self.host,width=27).pack(side='left')
        self.connect_btn=ttk.Button(bar,text='连接树莓派',command=self.connect);self.connect_btn.pack(side='left',padx=10)
        self.enable=ttk.Button(outer,text='启用调整 · 使用当前PWM',command=lambda:self.send('enable'));self.enable.pack(fill='x',pady=4)
        ttk.Label(outer,text='允许范围 1000–2000 μs  ·  心跳 1秒 / 超时 3秒').pack(anchor='w',pady=8)
        self.motion=[]
        for i,label in enumerate(('水平 · 7号','竖直 · 8号')):
            row=ttk.LabelFrame(outer,text=label,padding=10);row.pack(fill='x',pady=6)
            minus=ttk.Button(row,text='−',width=7,command=lambda a=i:self.nudge(a,-1));minus.pack(side='left')
            ttk.Label(row,textvariable=self.display[i],anchor='center',font=('Noto Sans CJK SC',-26,'bold')).pack(side='left',fill='x',expand=True)
            plus=ttk.Button(row,text='+',width=7,command=lambda a=i:self.nudge(a,1));plus.pack(side='right');self.motion.extend((minus,plus))
        row=ttk.Frame(outer);row.pack(fill='x',pady=8)
        ttk.Label(row,text='步长 μs').pack(side='left')
        ttk.Combobox(row,textvariable=self.step,values=('5','10','25'),state='readonly',width=5).pack(side='left',padx=8)
        ttk.Label(row,text='初始化稳定等待 秒').pack(side='left',padx=(15,5))
        ttk.Entry(row,textvariable=self.settle,width=5).pack(side='left')
        row=ttk.Frame(outer);row.pack(fill='x',pady=8)
        self.hold=tk.Button(row,text='停止调整 · 保持当前位置',bg='#c53636',fg='white',command=lambda:self.send('hold',priority=True));self.hold.pack(side='left',fill='x',expand=True)
        self.export=ttk.Button(row,text='导出当前初始姿态',command=lambda:self.send('export'));self.export.pack(side='right',padx=(10,0))
        ttk.Label(outer,textvariable=self.status,wraplength=650).pack(anchor='w',pady=8)
        ttk.Label(outer,text='数值为STM32的PWM状态，不是角度反馈。导出不自动写入比赛配置。',wraplength=650).pack(anchor='w')
        root.protocol('WM_DELETE_WINDOW',self.close);root.bind('<Escape>',lambda _:self.send('hold',priority=True))
        self.render();root.after(100,self.tick)

    def connect(self):
        if self.proc and self.proc.poll() is None:return
        host=self.host.get().strip()
        if not host or host.startswith('-') or any(x.isspace() for x in host):
            self.status.set('主机格式应为 alisa@192.168.55.1');return
        env=os.environ.copy();env['SSH_ASKPASS']=str(Path(__file__).with_name('askpass.py'));env['SSH_ASKPASS_REQUIRE']='force'
        cmd=['ssh','-o','ControlPath=/tmp/dreamchaser-match.sock','-o','ConnectTimeout=8','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2',host,'python3 -u /home/alisa/dream_chaser_match_support/tools/pose_setup/bridge.py']
        self.proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1,env=env,start_new_session=True)
        self.busy=True;self.status.set('连接中；如提示认证，请输入树莓派密码。');self.render()
        process=self.proc
        def reader():
            for line in process.stdout:
                try:self.events.put(json.loads(line))
                except json.JSONDecodeError:pass
            self.events.put(dict(type='fatal',message='连接已关闭。'+process.stderr.read()[-400:]))
        threading.Thread(target=reader,daemon=True).start()

    def raw(self,msg):
        if self.proc and self.proc.poll() is None:
            try:self.proc.stdin.write(json.dumps(msg)+'\n');self.proc.stdin.flush();return True
            except (BrokenPipeError,OSError):pass
        return False

    def send(self,action,priority=False,**extra):
        if not self.connected or (self.busy and not priority):return
        self.request_id+=1
        if self.raw(dict(action=action,id=self.request_id,**extra)):
            self.busy=True;self.status.set('等待STM32确认…');self.render()

    def nudge(self,axis,direction):
        self.send('step',axis=axis,delta=direction*int(self.step.get()))

    def save(self,event):
        try:
            seconds=float(self.settle.get())
            if not .1<=seconds<=30:raise ValueError()
        except ValueError:
            self.status.set('稳定等待时间须为0.1–30秒。');return
        if not event.get('armed') or event.get('fault'):
            self.status.set('未启用或故障状态，不能导出为初始姿态。');return
        folder=Path(__file__).resolve().parents[2]/'calibration_exports';folder.mkdir(exist_ok=True)
        path=filedialog.asksaveasfilename(title='保存初始姿态',initialdir=str(folder),initialfile='initial_pose.json',defaultextension='.json',filetypes=[('JSON','*.json')])
        if not path:return
        record=dict(schema_version=1,created_at=time.strftime('%Y-%m-%dT%H:%M:%S%z'),source='manual_setup_stm32_pwm',
                    servo_channels={'horizontal':7,'vertical':8},limits_us=[1000,2000],
                    startup=dict(calibrated=True,horizontal_front_us=event['pwm'][0],vertical_front_us=event['pwm'][1],settle_seconds=seconds),
                    note='用户手动选择的姿态；PWM回读不等于机械角度反馈。')
        try:Path(path).write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
        except OSError as exc:messagebox.showerror('保存失败',str(exc));return
        self.status.set('已导出：'+path)

    def render(self):
        self.connect_btn.configure(state='disabled' if self.connected or self.busy else 'normal')
        self.enable.configure(state='normal' if self.connected and not self.busy else 'disabled')
        for button in self.motion+[self.export]:button.configure(state='normal' if self.connected and self.armed and not self.busy else 'disabled')
        self.hold.configure(state='normal' if self.connected else 'disabled')

    def tick(self):
        self.raw({'action':'alive'})
        while not self.events.empty():
            event=self.events.get();kind=event.get('type')
            if kind in ('connected','result'):
                self.connected=True
                if kind=='connected' or event.get('id')==self.request_id:self.busy=False
                self.armed=event.get('armed',False);self.pose=event.get('pwm')
                if self.pose:
                    for var,value in zip(self.display,self.pose):var.set(f'{value} μs')
                self.status.set('已连接，请点击“启用调整”。' if kind=='connected' else ('当前位置已确认。' if self.armed else '已停止调整，保持当前位置PWM。'))
                if event.get('action')=='export':self.save(event)
            elif kind in ('error','fatal'):
                self.busy=False;self.armed=False;self.status.set(event.get('message','连接失败'))
                if kind=='fatal':self.connected=False
            self.render()
        self.root.after(100,self.tick)

    def close(self):
        self.raw({'action':'hold','id':-1})
        if self.proc and self.proc.stdin:
            try:self.proc.stdin.close()
            except OSError:pass
        self.root.destroy()

if __name__=='__main__':
    root=tk.Tk();App(root);root.mainloop()
