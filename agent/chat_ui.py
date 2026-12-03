"""Standalone G1 desktop control center. Run: python -m agent.chat_ui"""
import json
import math
import queue
import re
import threading
import time
import tkinter as tk
from tkinter import ttk
from uuid import uuid4
from agent.chat_workers import Workers,settings
from agent.llm_agent import LLMAgent
from agent.tools import RobotTools,ROUTES,MOTION_TOOLS
from agent.providers import gemini_api_key

BG='#eef2f6'
INK='#182e43'
TEAL='#096854'
MUTED='#51677a'


def redact(value):
    text=str(value)
    key=gemini_api_key()
    if key: text=text.replace(key,'[ẩn]')
    return re.sub(r'(?i)(bearer\s+|api[_-]?key["\s:=]+)[^\s",}]+',r'\1[ẩn]',text)


def robot_state(s):
    if s.get('emergency_stop'): return 'SAFETY_FAULT' if s.get('safety_state')=='FAULT' else 'EMERGENCY_STOP'
    if s.get('avoidance_state')=='ACTIVE': return 'AVOIDING'
    state=s.get('navigation_state','—')
    if state=='WAITING_FOR_CLEAR_PATH': return 'WAITING_HUMAN' if s.get('human_in_path') else 'BLOCKED'
    if state.startswith('MOVING') or state in ('APPROACHING_TURN','TURNING'): return 'MOVING' if s.get('navigation_mode')=='SEMANTIC' else 'PATROLLING'
    return state


class ChatUI:
    def __init__(self,root):
        self.root=root
        self.cfg=settings()
        self.tools=RobotTools(self.cfg)
        self.agent=LLMAgent(self.cfg,self.tools)
        self.work=Workers(self.tools,self.cfg)
        self.cancel=threading.Event()
        self.busy=self.switching=self.acting=self.stopping=False
        self.stop_id=None
        self.stop_completed=None
        self.token=None
        self.count=0
        self.models=self.cfg['models']
        self.routes=list(ROUTES)
        root.title('Unitree G1 – Hybrid AI Control Center')
        root.geometry('1280x850')
        root.minsize(1000,640)
        root.configure(bg=BG)
        root.option_add('*Font',('Segoe UI',10))
        style=ttk.Style(root)
        style.theme_use('clam')
        style.configure('TButton',padding=(10,6))
        head=tk.Frame(root,bg=INK,padx=22,pady=14)
        head.pack(fill='x')
        tk.Label(head,text='Unitree G1',font=('Segoe UI',23,'bold'),bg=INK,fg='white').pack(side='left')
        tk.Label(head,text='Hybrid AI Control Center',font=('Segoe UI',13),bg=INK,fg='#bed3df',padx=18).pack(side='left')
        self.connection=tk.Label(head,text='●   ROBOT OFFLINE',bg=INK,fg='#e7bc78')
        self.connection.pack(side='right')
        toolbar=tk.Frame(root,bg='white',padx=20,pady=10)
        toolbar.pack(fill='x')
        tk.Label(toolbar,text='Chọn Model',bg='white',fg=INK).pack(side='left')
        self.combo=ttk.Combobox(toolbar,state='readonly',width=31,values=[m[0] for m in self.models])
        self.combo.pack(side='left',padx=10)
        self.combo.current(0)
        self.health=tk.Label(toolbar,bg='white',fg=MUTED)
        self.health.pack(side='left')
        self.combo.bind('<<ComboboxSelected>>',lambda e:self.switch())
        self.retry=ttk.Button(toolbar,text='Kết nối lại model',command=self.switch)
        self.retry.pack(side='right')
        cards=tk.Frame(root,bg=BG,padx=14,pady=8)
        cards.pack(fill='x')
        self.fields=[]
        for i,label in enumerate(['Trạng thái robot','Chế độ','Tuyến hiện tại','Đích đến','Tốc độ','Vị trí X / Y','Né vật cản','An toàn','Người cản đường','Cập nhật cuối']):
            tile=tk.Frame(cards,bg='white',padx=10,pady=3)
            tile.grid(row=i//5,column=i%5,sticky='nsew',padx=3,pady=2)
            cards.columnconfigure(i%5,weight=1)
            tk.Label(tile,text=label,bg='white',fg=MUTED,font=('Segoe UI',9)).pack(anchor='w')
            val=tk.Label(tile,text='—',bg='white',fg=INK,font=('Segoe UI',11,'bold'))
            val.pack(anchor='w')
            self.fields.append(val)
        pane=ttk.Panedwindow(root,orient='horizontal')

        left=tk.Frame(pane,bg='white'); right=tk.Frame(pane,bg='white')
        pane.add(left,weight=3); pane.add(right,weight=2)
        self.heading(left,'Hội thoại'); self.heading(right,'Chi tiết công cụ')
        self.log=tk.Text(left,height=6,wrap='word',state='disabled',borderwidth=0,padx=14,pady=8,font=('Segoe UI',11))
        self.scroll(left,self.log)
        for tag,color in [('Bạn','#1662a0'),('Unitree G1',TEAL),('G1 · Sự kiện','#9d5100'),('Hệ thống',MUTED),('⚠ Cảnh báo','#a12b2d')]:
            self.log.tag_configure(tag,foreground=color,font=('Segoe UI',10,'bold'),spacing1=6)
        self.tree=ttk.Treeview(right,height=6,show='tree',selectmode='browse')
        self.scroll(right,self.tree)
        self.tree.bind('<Double-1>',self.inspect_trace)
        actions=tk.Frame(root,bg=BG,padx=18,pady=6); actions.pack(fill='x')
        # Packed first so STOP keeps its space when the window is narrow.
        self.stop_button=tk.Button(actions,text='■   STOP · Dừng robot',bg='#b42538',fg='white',activebackground='#941e2a',activeforeground='white',font=('Segoe UI',12,'bold'),relief='flat',padx=16,pady=6,command=self.stop)
        self.stop_button.pack(side='right')
        tk.Button(actions,text='⟲  Về thang máy',bg=TEAL,fg='white',activebackground='#07513f',activeforeground='white',
                  font=('Segoe UI',11,'bold'),relief='flat',padx=12,pady=6,
                  command=lambda:self.action('return_to_elevator',{})).pack(side='right',padx=(0,10))
        ttk.Button(actions,text='Kiểm tra phòng trống',command=lambda:self.action('check_meeting_rooms',{})).pack(side='left')
        tk.Label(actions,text='Tuần tra:',bg=BG,fg=INK).pack(side='left',padx=(14,4))
        for idx,rid in enumerate(self.routes,1):
            ttk.Button(actions,text=f'Phòng {idx}',width=7,command=lambda r=rid:self.action('start_patrol',{'route_id':r})).pack(side='left',padx=2)
        # Simulation test row: uniformed people standing on the robot's path.
        sim=tk.Frame(root,bg=BG,padx=18,pady=2)
        tk.Label(sim,text='Mô phỏng:',bg=BG,fg=INK).pack(side='left',padx=(0,4))
        ttk.Button(sim,text='👤 Thêm người cản đường',command=lambda:self.simulate('spawn_blocker')).pack(side='left',padx=2)
        ttk.Button(sim,text='✕ Bỏ người cản đường',command=lambda:self.simulate('clear_blockers')).pack(side='left',padx=2)
        ttk.Button(sim,text='📦 Thêm thùng hàng',command=lambda:self.simulate('spawn_box')).pack(side='left',padx=2)
        ttk.Button(sim,text='✕ Bỏ thùng hàng',command=lambda:self.simulate('clear_boxes')).pack(side='left',padx=2)
        tk.Label(sim,text='Người đứng ngẫu nhiên trên đường robot sắp đi, cách robot ≥ 2,5 m',bg=BG,fg=MUTED).pack(side='left',padx=10)
        entry=tk.Frame(root,bg='white',padx=15,pady=8)
        entry.pack(fill='x',padx=18)
        self.input=tk.Text(entry,height=2,wrap='word',relief='flat',font=('Segoe UI',12))
        self.input.pack(side='left',fill='x',expand=True)
        self.input.bind('<Return>',self.enter)
        self.send_button=ttk.Button(entry,text='Gửi ↗',command=self.send)
        self.send_button.pack(side='right')
        self.footer=tk.Label(root,text='Enter để gửi   ·   Shift + Enter để xuống dòng',bg=BG,fg=MUTED,anchor='w',padx=19,pady=6)
        self.footer.pack(side='bottom',fill='x')
        entry.pack_forget(); entry.pack(side='bottom',fill='x',padx=18)
        actions.pack_forget(); actions.pack(side='bottom',fill='x')
        sim.pack(side='bottom',fill='x')
        pane.pack(fill='both',expand=True,padx=18,pady=4)
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.say('Hệ thống','Chọn một model để trò chuyện. Các nút kiểm tra phòng, tuần tra và STOP sử dụng kết nối Robot Bridge.')
        self.switch()
        self.timer=root.after(40,self.drain)

    def inspect_trace(self,event):
        item=self.tree.identify_row(event.y)
        if not item or self.tree.get_children(item): return
        dialog=tk.Toplevel(self.root)
        dialog.title('Chi tiết công cụ')
        dialog.geometry('700x400')
        view=tk.Text(dialog,wrap='word',padx=12,pady=12)
        self.scroll(dialog,view)
        view.insert('1.0',self.tree.item(item,'text'))
        view.configure(state='disabled')

    def heading(self,parent,text):
        tk.Label(parent,text=text,bg='white',fg=INK,font=('Segoe UI',14,'bold'),padx=12,pady=8).pack(anchor='w')

    def scroll(self,parent,widget):
        bar=ttk.Scrollbar(parent,command=widget.yview)
        bar.pack(side='right',fill='y')
        widget.configure(yscrollcommand=bar.set)
        widget.pack(fill='both',expand=True)

    def say(self,who,text,stamp=None):
        bottom=self.log.yview()[1]>.98
        self.log.configure(state='normal')
        self.count+=1
        self.log.mark_set(f'm{self.count}','end-1c')
        self.log.mark_gravity(f'm{self.count}','left')
        self.log.insert('end',time.strftime('%H:%M:%S',time.localtime(stamp))+'   '+who+'\n',who)
        self.log.insert('end',redact(text)[:20000]+'\n\n')
        old=self.count-self.cfg['max_chat_messages']
        if old>0:
            self.log.delete('1.0',f'm{old+1}')
            self.log.mark_unset(f'm{old}')
        self.log.configure(state='disabled')
        if bottom:self.log.see('end')

    def switch(self):
        if self.switching:return
        self.switching=True
        self.combo.configure(state='disabled')
        _,provider,model=self.models[self.combo.current()]
        self.health.configure(text='●  SWITCHING',fg='#8b6500')
        self.work.submit('model',lambda:self.agent.switch_model(provider,model))

    def enter(self,event):
        if event.state & 1:return None
        self.send()
        return 'break'

    def send(self):
        text=self.input.get('1.0','end').strip()
        if not text or self.busy or self.switching or self.acting or self.stopping:return
        provider=self.agent.provider
        if not provider:
            self.say('Hệ thống','Chưa kết nối model. Chọn model và bấm Kết nối lại.');return
        self.busy=True
        self.cancel=threading.Event()
        cancel,token=self.cancel,self.token
        rid=uuid4().hex
        self.input.delete('1.0','end')
        self.say('Bạn',text)
        self.footer.configure(text='Robot đang suy nghĩ…')
        self.work.submit('chat',lambda:self.agent.chat(text,provider,rid,token,cancel))

    def stop(self):
        self.cancel.set()
        self.token=None
        if self.stopping:return
        self.stopping=True
        self.footer.configure(text='Đang gửi lệnh dừng phần mềm…')
        self.work.submit('stop',lambda:self.tools.call('stop',{},None,uuid4().hex))

    def simulate(self,name):
        if self.acting:return
        self.acting=True
        self.work.submit('action',lambda:self.tools.simulate(name,uuid4().hex))

    def action(self,name,args):
        if self.acting or (name in MOTION_TOOLS and (self.busy or self.stopping)):return
        token=self.token
        self.acting=True
        self.work.submit('action',lambda:self.tools.call(name,args,token,uuid4().hex))

    def status(self,s):
        live=s.get('ready') and not s.get('stale')
        self.token=s.get('motion_token') if live and not self.stopping else None
        self.connection.configure(text='●   '+('CONNECTED' if live else 'STALE' if s.get('ready') else 'CHỜ DỮ LIỆU'),fg='#96e2ba' if live else '#e7bc78')
        if not s.get('ready'):return
        v=s.get('linear_velocity') or []
        pos=s.get('position') or []
        speed=f'{math.hypot(*v[:2]):.2f} m/s' if len(v)>=2 and None not in v[:2] else '—'
        xy=' / '.join(f'{n:.2f}' for n in pos[:2]) if len(pos)>=2 and None not in pos[:2] else '—'
        values=[robot_state(s),s.get('navigation_mode'),s.get('current_route'),s.get('display_name') or s.get('location_id'),
                speed,xy,s.get('avoidance_state'),s.get('safety_state'),
                f"{s['blocking_people']} người" if s.get('blocking_people') else 'Không',
                time.strftime('%H:%M:%S',time.localtime(s['snapshot_timestamp']))]
        for field,value in zip(self.fields,values):field.configure(text=value or '—')

    def received(self,kind,data):
        if kind=='status':return self.status(data)
        if kind=='offline':
            self.token=None
            self.connection.configure(text='●   ROBOT OFFLINE · STALE',fg='#e7bc78')
            return
        if kind=='notice':return self.say('Hệ thống',data)
        if kind=='event':
            meta=data.get('metadata',{})
            etype=data['event_type']
            if etype in ('ARRIVAL_GREETING','ARRIVED'):
                return self.say('Unitree G1',data['message'],data['timestamp'])
            if etype=='COMMAND_STATUS':
                cmd=meta.get('command','')
                status=meta.get('status','')
                reason=(meta.get('reason') or '').strip()
                if cmd=='stop' and status=='COMPLETED':
                    self.stop_completed=meta.get('command_id')
                    return self.say('Hệ thống','Robot đã dừng lại.',data['timestamp'])
                if status in ('REJECTED','FAILED'):
                    return self.say('⚠ Cảnh báo',reason or f'Lệnh {cmd} không thực hiện được.',data['timestamp'])
                if cmd in ('spawn_blocker','clear_blockers','spawn_box','clear_boxes') and status=='COMPLETED' and reason:
                    return self.say('Hệ thống',reason,data['timestamp'])
                # Hide internal EXECUTING / COMPLETED technical lines (arrival is shown by ARRIVED / ARRIVAL_GREETING)
                return
            text=data['message'] or etype
            return self.say('⚠ Cảnh báo' if data['severity'] in ('WARNING','CRITICAL') else 'G1 · Sự kiện',text,data['timestamp'])
        ok,value=data
        if kind=='model':
            self.switching=False
            self.combo.configure(state='readonly')
            active=self.agent.provider
            if active:
                self.combo.current(next(i for i,m in enumerate(self.models) if m[1:]==[active.name,active.model]))
            self.health.configure(text='●  READY' if active else '●  ERROR',fg=TEAL if active else '#ac2938')
        if kind=='stop':self.stopping=False
        if kind=='action':self.acting=False
        if kind=='chat':self.busy=False
        if not ok:
            self.say('⚠ Cảnh báo',('Chưa xác nhận dừng. ' if kind=='stop' else '')+value)
        elif kind=='chat':
            who='Unitree G1' if value['success'] else '⚠ Cảnh báo'
            self.say(who,f"{value['provider']} · {value['model']} · {value['latency_ms']} ms · {len(value['tool_calls_made'])} tool · {value['request_id']}\n{value['text']}")
            if value['tool_calls_made']:
                parent=self.tree.insert('','end',text=value['model']+' · '+value['request_id'][:8],open=True)
                for tool in value['tool_calls_made']:
                    item=self.tree.insert(parent,'end',text=f"{tool['name']} · {tool['status']} · {tool['latency_ms']} ms")
                    for k in ('args','result'):
                        self.tree.insert(item,'end',text=redact(json.dumps(tool[k],ensure_ascii=False))[:8000])
                roots=self.tree.get_children()
                if len(roots)>100:self.tree.delete(roots[0])
        elif kind in ('stop','action'):
            if 'rooms' in value:
                rooms=[r for r in value['rooms'] if str(r.get('location_id','')).startswith('Phong_Hop')] or value['rooms']
                lines=[f"{r['display_name']} · {'Khả dụng' if r['available'] else 'Không khả dụng'} · {r['status_source']} · {time.strftime('%H:%M:%S',time.localtime(r['last_updated']))}" for r in rooms]
                self.say('Hệ thống','Khả dụng theo dữ liệu bridge\n'+'\n'.join(lines))
            elif 'command_id' in value:self.say('Hệ thống',f"{value['command_id']} · {value['status']}")
            else:self.say('Hệ thống',value.get('message') or str(value.get('status')))
        self.footer.configure(text='Robot đang suy nghĩ…' if self.busy else 'Enter để gửi   ·   Shift + Enter để xuống dòng')

    def drain(self):
        for _ in range(40):
            try:kind,data=self.work.output.get_nowait()
            except queue.Empty:break
            self.received(kind,data)
        self.timer=self.root.after(40,self.drain)

    def close(self):
        self.cancel.set()
        self.work.closed.set()
        self.root.after_cancel(self.timer)
        self.root.destroy()


if __name__=='__main__':
    root=tk.Tk()
    ChatUI(root)
    root.mainloop()
