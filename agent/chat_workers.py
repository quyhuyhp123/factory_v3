"""Desktop-side workers and resumable event polling, independent of Tk."""
import json
import os
import queue
import threading
from pathlib import Path


def settings():
    cfg=json.loads(Path(__file__).with_name('chat_ui_config.json').read_text(encoding='utf-8-sig'))
    for k in ('robot_bridge_url','ollama_base_url','poll_interval_ms','http_timeout_seconds','llm_timeout_seconds'):
        if k.upper() in os.environ: cfg[k]=type(cfg[k])(os.environ[k.upper()])
    return cfg


class Cursor:
    def __init__(self):
        self.session=None
        self.last=0

    def consume(self,page):
        session=page['session_id']
        if self.session is None:
            self.session,self.last=session,page['latest_event_id']
            return [],''
        if self.session!=session:
            self.session,self.last=session,0
            return [],'Bridge đã khởi động lại'
        events=[e for e in page['events'] if e['event_id']>self.last]
        self.last=page['latest_event_id']
        return events,'Một phần lịch sử sự kiện đã hết hạn' if page['history_truncated'] else ''


class Workers:
    def __init__(self,tools,cfg):
        self.tools=tools
        self.interval=max(.1,cfg['poll_interval_ms']/1000)
        self.closed=threading.Event()
        self.output=queue.Queue(256)
        self.queues={}
        for name in ('chat','model','action','stop'):
            q=self.queues[name]=queue.Queue(1)
            threading.Thread(target=self.run,args=(name,q),daemon=True,name='ui-'+name).start()
        threading.Thread(target=self.poll,daemon=True,name='ui-monitor').start()

    def put(self,kind,data):
        while not self.closed.is_set():
            try: self.output.put((kind,data),timeout=.1); return
            except queue.Full: pass

    def run(self,name,q):
        while not self.closed.is_set():
            try: fn=q.get(timeout=.2)
            except queue.Empty: continue
            if self.closed.is_set(): break
            try: self.put(name,(True,fn()))
            except Exception as exc: self.put(name,(False,str(exc)))

    def submit(self,name,fn):
        try: self.queues[name].put_nowait(fn); return True
        except queue.Full: return False

    def poll(self):
        cursor=Cursor()
        delay=self.interval
        while not self.closed.is_set():
            try:
                self.put('status',self.tools.read('/status'))
                page=self.tools.read(f'/events?since={cursor.last}')
                events,note=cursor.consume(page)
                if note: self.put('notice',note)
                for e in events: self.put('event',e)
                delay=self.interval
            except Exception as exc:
                self.put('offline',str(exc))
                delay=min(8,max(self.interval,delay*2))
            self.closed.wait(delay)
