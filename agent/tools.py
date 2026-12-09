"""Shared HTTP tools for explicit actions and model calls."""
import json
import math
from pathlib import Path
import ssl
import requests
from requests.adapters import HTTPAdapter

CONFIGS = Path(__file__).resolve().parents[1]/'configs'


def route_ids():
    """Patrol route IDs in configured order (room_1 … room_5)."""
    return list(json.loads((CONFIGS/'patrol_routes.json').read_text(encoding='utf-8-sig'))['routes'])


def location_ids():
    return [row['location_id'] for row in json.loads((CONFIGS/'semantic_locations.json').read_text(encoding='utf-8-sig'))]


def elevator_position():
    return json.loads((CONFIGS/'patrol_routes.json').read_text(encoding='utf-8-sig'))['nodes']['ENTRY']


ROUTES = route_ids()
LOCATIONS = location_ids()
ELEVATOR = 'Thang_May'  # semantic location at ENTRY, reached over the return routes
ELEVATOR_XY = elevator_position()
MOTION_TOOLS = ('navigate_to_location','start_patrol','return_to_elevator','navigate_to_point')
# Robot must be standing still in one of these before a new motion is accepted.
IDLE_STATES = ('IDLE','STOPPED','ARRIVED')
SIM_COMMANDS = ('spawn_blocker','clear_blockers','spawn_box','clear_boxes')
FIELDS = {
    'check_meeting_rooms': ('Đọc trạng thái khả dụng đã cấu hình của các phòng.', {}),
    'robot_status': ('Đọc trạng thái robot.', {}),
    'navigate_to_location': (
        'Đi tới địa điểm được yêu cầu (Phong_Hop_1…Phong_Hop_5, Phong_Debug, Khu_Lam_Viec, Khu_Vuc_Cafe, Phong_Phu, Hanh_Lang, Sanh_Chinh, Thang_May). '
        'Truyền placement="outside_door" khi người dùng bảo đứng TRƯỚC CỬA / NGOÀI CỬA phòng; '
        'truyền placement="inside" khi người dùng bảo ĐI VÀO TRONG phòng; '
        'dẫn/đưa khách tới phòng họp thì KHÔNG truyền "inside" (robot đứng ngoài cửa mời khách vào); '
        'truyền placement="corridor" (hoặc location_id="Hanh_Lang") khi bảo đi ra hành lang/bên ngoài.',
        {'location_id': LOCATIONS},
    ),
    'navigate_to_point': ('Đi tới một toạ độ bất kỳ trên bản đồ (mét, hệ toạ độ bản đồ). Robot tự lập đường từ vị trí hiện tại '
                          'trên bản đồ đã quét, tự né người/vật cản nếu còn chỗ.', {'x': 'number', 'y': 'number'}),
    'describe_surroundings': ('Robot đang ở đâu và đang thấy gì: vị trí, địa điểm gần nhất, người/vật cản do lidar + camera '
                              'phát hiện (loại, khoảng cách, hướng so với mặt robot: + là bên trái), trạng thái hành vi.', {}),
    'start_patrol': ('Chạy tuyến tuần tra tới cửa phòng họp: '
                     + ', '.join(f'{r} = phòng họp {i}' for i,r in enumerate(ROUTES,1))
                     + '. Ở thang máy (ENTRY) robot chạy đúng tuyến; ở vị trí khác robot đi thẳng tới cửa phòng đó, không cần về thang máy.', {'route_id': ROUTES}),
    'return_to_elevator': ('Đưa robot (và khách đi cùng) về thang máy từ bất kỳ cửa phòng họp nào hoặc từ hành lang, '
                           'theo tuyến về đã kiểm tra. Dùng cho "về thang máy" và "dẫn khách về thang máy".', {}),
    'bow_greet': ('Cho robot cúi chào và đưa tay chào khách tại chỗ. Gọi bất cứ khi nào người dùng yêu cầu robot cúi chào, chào khách hoặc chào mọi người.', {}),
    'stop': ('Dừng robot bằng phần mềm.', {}),
}
OPTIONAL_TOOL_FIELDS = {
    'navigate_to_location': {'placement': ('outside_door', 'inside', 'corridor')},
}


def _schema_for(name, desc, fields):
    props = {k: ({'type': 'number'} if v == 'number' else {'type': 'string', 'enum': v}) for k, v in fields.items()}
    for k, v in OPTIONAL_TOOL_FIELDS.get(name, {}).items():
        props[k] = {'type': 'string', 'enum': list(v)}
    return dict(type='function', function=dict(name=name, description=desc,
                parameters=dict(type='object', properties=props, required=list(fields))))


SCHEMAS = [_schema_for(name, desc, fields) for name, (desc, fields) in FIELDS.items()]


class _SystemTLSAdapter(HTTPAdapter):
    """Use the OS trust store (e.g. Windows Root CAs) for HTTPS verification."""
    def init_poolmanager(self, *args, **kwargs):
        kwargs['ssl_context'] = ssl.create_default_context()
        return super().init_poolmanager(*args, **kwargs)


def request(method,url,timeout,**kwargs):
    """One finite request; do not retry writes or expose headers in exceptions."""
    try:
        with requests.Session() as session:
            session.mount('https://', _SystemTLSAdapter())
            with session.request(method,url,timeout=timeout,allow_redirects=False,**kwargs) as r:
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
    except requests.exceptions.SSLError: raise ValueError('Lỗi xác thực chứng chỉ SSL/TLS') from None
    except requests.ConnectionError: raise ValueError('Không kết nối được dịch vụ') from None


class RobotTools:
    def __init__(self,cfg):
        self.base=cfg['robot_bridge_url'].rstrip('/')
        self.timeout=cfg['http_timeout_seconds']

    def read(self,path):
        return request('GET',self.base+path,self.timeout)

    def simulate(self,name,key):
        """Simulation test buttons (not offered to the LLM): add/remove people on the path."""
        if name not in SIM_COMMANDS: raise ValueError('Lệnh mô phỏng không hợp lệ')
        return request('POST',self.base+'/command',self.timeout,headers={'Idempotency-Key':key},
                       json=dict(command=name,params={}))

    def call(self,name,args,token,key):
        opt=OPTIONAL_TOOL_FIELDS.get(name,{})
        if name not in FIELDS or not isinstance(args,dict) or not set(FIELDS[name][1])<=set(args)<=set(FIELDS[name][1])|set(opt):
            raise ValueError('Tên công cụ hoặc tham số không hợp lệ')
        for k,allowed in opt.items():
            if k in args and args[k] not in allowed:
                raise ValueError(f'Tham số {k} không hợp lệ')
        if name=='check_meeting_rooms': return self.read('/rooms')
        if name=='robot_status': return self.read('/status')
        if name=='describe_surroundings':
            s=self.read('/status')
            return {k:s.get(k) for k in ('position','current_zone','nearest_location','navigation_state','behavior_state','reason',
                                         'perceived','perception_source','location_id')}
        if name=='navigate_to_point':
            if not all(isinstance(args[k],(int,float)) and not isinstance(args[k],bool) and math.isfinite(args[k]) for k in ('x','y')):
                raise ValueError('Toạ độ không hợp lệ')
            args={'x':float(args['x']),'y':float(args['y'])}
        if name=='return_to_elevator':
            # Advisory pre-check so the user gets a clear answer at once; the
            # bridge/controller still make the authoritative decision.
            status=self.read('/status')
            if status.get('ready') and not status.get('stale'):
                pos=status.get('position') or []
                if len(pos)>=2 and None not in pos[:2] and math.dist(pos[:2],ELEVATOR_XY)<.13:
                    return {'status':'ALREADY_THERE','message':'Robot đã đứng ở thang máy.'}
                if status.get('navigation_state') not in IDLE_STATES:
                    raise ValueError('Robot đang di chuyển hoặc tạm dừng ('+str(status.get('navigation_state'))
                                     +'). Nhấn STOP, chờ robot đứng yên rồi gửi lại lệnh về thang máy.')
            name,args='navigate_to_location',{'location_id':ELEVATOR}
        headers={'Idempotency-Key':key}
        if name!='stop':
            if not token: raise ValueError('Robot offline hoặc chưa có trạng thái mới')
            headers['If-Motion-Token']=token
        return request('POST',self.base+'/command',self.timeout,headers=headers,
                       json=dict(command='navigate_to' if name=='navigate_to_location' else name,params=args))
