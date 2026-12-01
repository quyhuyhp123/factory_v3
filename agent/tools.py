"""Shared HTTP tools for explicit actions and model calls."""
import os
import requests

FIELDS = {
    'check_meeting_rooms': ('Đọc trạng thái khả dụng đã cấu hình của các phòng.', {}),
    'robot_status': ('Đọc trạng thái robot.', {}),
    'navigate_to_location': ('Đi tới ID địa điểm được yêu cầu.', {'location_id': 'string'}),
    'start_patrol': ('Bắt đầu tuyến đã yêu cầu: room_1 hoặc room_2.', {'route_id': 'string'}),
    'stop': ('Dừng robot bằng phần mềm.', {}),
}
SCHEMAS = [dict(type='function',function=dict(name=name,description=desc,
           parameters=dict(type='object',properties={k:{'type':v} for k,v in fields.items()},required=list(fields))))
           for name,(desc,fields) in FIELDS.items()]


def request(method,url,timeout,**kwargs):
    """One finite request; do not retry writes or expose headers in exceptions."""
    try:
        with requests.request(method,url,timeout=timeout,allow_redirects=False,**kwargs) as r:
            if not r.ok:
                labels={400:'Yêu cầu không hợp lệ',401:'Sai API key',403:'Không có quyền hoặc API key không hợp lệ',
                        404:'Không tìm thấy model hoặc tài nguyên',429:'Vượt giới hạn hoặc hàng đợi đầy'}
                if r.status_code==400 and 'googleapis.com/' in url:
                    if 'API_KEY_INVALID' in r.text or 'API key not valid' in r.text:
                        raise ValueError('Gemini: API key không hợp lệ')
                detail=''
                if url.endswith('/command'):
                    try: detail=': '+str(r.json().get('error',''))[:200]
                    except ValueError: pass
                raise ValueError(f'HTTP {r.status_code} · {labels.get(r.status_code,"Lỗi dịch vụ")}{detail}')
            value=r.json()
            if not isinstance(value,dict): raise ValueError('Phản hồi JSON không hợp lệ')
            return value
    except requests.Timeout: raise ValueError('Hết thời gian chờ phản hồi') from None
    except requests.ConnectionError: raise ValueError('Không kết nối được dịch vụ') from None


class RobotTools:
    def __init__(self,cfg):
        self.base=cfg['robot_bridge_url'].rstrip('/')
        self.timeout=cfg['http_timeout_seconds']

    def read(self,path):
        return request('GET',self.base+path,self.timeout)

    def call(self,name,args,token,key):
        if name not in FIELDS or not isinstance(args,dict) or set(args)!=set(FIELDS[name][1]):
            raise ValueError('Tên công cụ hoặc tham số không hợp lệ')
        if name=='check_meeting_rooms': return self.read('/rooms')
        if name=='robot_status': return self.read('/status')
        headers={'Idempotency-Key':key}
        if name!='stop':
            if not token: raise ValueError('Robot offline hoặc chưa có trạng thái mới')
            headers['If-Motion-Token']=token
        return request('POST',self.base+'/command',self.timeout,headers=headers,
                       json=dict(command='navigate_to' if name=='navigate_to_location' else name,params=args))
