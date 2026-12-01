"""Measure actual app.update + runtime.tick cycles on the same running scene."""
import json
import statistics
import threading
import time
from urllib.request import Request,urlopen


def run(runtime,app,path,frames=200):
    import psutil
    process=psutil.Process()
    report={}
    for mode in ('off','idle','poll','commands'):
        if mode=='idle' and not runtime.enable_agent_bridge('127.0.0.1',0):
            raise RuntimeError('Benchmark bridge failed to start')
        overhead=[]
        if mode=='idle':
            session=runtime.agent_session
            before,publish=session.before,session.publish
            def timed_before():
                t=time.perf_counter()
                before()
                session.dispatch_ms=(time.perf_counter()-t)*1000
            def timed_publish():
                t=time.perf_counter()
                publish()
                overhead.append(session.dispatch_ms+(time.perf_counter()-t)*1000)
            session.before,session.publish=timed_before,timed_publish
        stop=threading.Event()
        http=[]
        def client():
            url='http://127.0.0.1:'+str(runtime.agent_session.bridge.port)
            while not stop.is_set():
                body=b'{"command":"update_room_status","params":{"location_id":"Phong_Hop_1","available":true}}'
                req=Request(url+'/command',data=body,headers={'Content-Type':'application/json'}) if mode=='commands' else url+'/status'
                t=time.perf_counter()
                try:
                    with urlopen(req,timeout=1) as r: r.read()
                    http.append((time.perf_counter()-t)*1000)
                except OSError: pass
                stop.wait(.005 if mode=='commands' else .05)
        thread=None
        if mode in ('poll','commands'):
            thread=threading.Thread(target=client); thread.start()
        samples=[]
        try:
            for _ in range(15): app.update(); runtime.tick()
            overhead.clear()
            step0=runtime.steps
            start=time.perf_counter()
            cpu=time.process_time()
            for _ in range(frames):
                t=time.perf_counter()
                app.update()
                runtime.tick()
                samples.append((time.perf_counter()-t)*1000)
            ordered=sorted(samples)
            report[mode]=dict(frames=frames,avg_ms=statistics.mean(samples),p95_ms=ordered[int(.95*frames)-1],
                              p99_ms=ordered[int(.99*frames)-1],max_ms=max(samples),over_20_ms=sum(x>20 for x in samples),
                              cpu_percent=100*(time.process_time()-cpu)/(time.perf_counter()-start),rss_mib=process.memory_info().rss/2**20)
        finally:
            stop.set()
            if thread: thread.join()
        report[mode]['physics_control_cycles']=runtime.steps-step0
        if overhead:
            report[mode]['bridge_avg_ms']=statistics.mean(overhead)
            report[mode]['bridge_p99_ms']=sorted(overhead)[int(len(overhead)*.99)-1]
        report[mode]['http_requests']=len(http)
        report[mode]['http_avg_ms']=statistics.mean(http) if http else None
        path.write_text(json.dumps(report,indent=2))
