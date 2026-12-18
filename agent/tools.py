"""Shared HTTP tools for explicit actions and model calls."""
import json
import math
from pathlib import Path
import ssl
import time
import requests
from requests.adapters import HTTPAdapter

from agent.robot_bridge import FETCH_COMMANDS, PLACEMENTS
from controllers.manipulation_objects import DELIVER_HERE, RETURN_HOME

CONFIGS = Path(__file__).resolve().parents[1]/'configs'


def location_ids():
    return [row['location_id'] for row in json.loads((CONFIGS/'semantic_locations.json').read_text(encoding='utf-8-sig'))]


def manipulation():
    """(object ids, destination ids) the fetch_object tool offers; both empty while manipulation is off
    (configs/manipulation.json enabled=false: the tool is then not offered at all)."""
    try:
        cfg=json.loads((CONFIGS/'manipulation.json').read_text(encoding='utf-8-sig'))
    except (OSError,ValueError):
        return [],[]
    if not cfg.get('enabled'):
        return [],[]
    return [o['id'] for o in cfg.get('objects',())],list(cfg.get('place_spots',{}))


def elevator_position():
    return json.loads((CONFIGS/'patrol_routes.json').read_text(encoding='utf-8-sig'))['nodes']['ENTRY']


LOCATIONS = location_ids()
ELEVATOR = 'Thang_May'  # semantic location at ENTRY, reached over the return routes
ELEVATOR_XY = elevator_position()
OBJECTS, PLACE_SPOTS = manipulation()
MOTION_TOOLS = ('navigate_to_location','return_to_elevator','navigate_to_point',*FETCH_COMMANDS)
# Offered only while configs/manipulation.json has the water bottle (refresh_manipulation).
MANIPULATION_TOOLS = (*FETCH_COMMANDS,'handover_object')
# Robot must be standing still in one of these before a new motion is accepted.
IDLE_STATES = ('IDLE','STOPPED','ARRIVED')
SIM_COMMANDS = ('spawn_blocker','clear_blockers','spawn_box','clear_boxes')
FIELDS = {
    'check_meeting_rooms': ('Đọc trạng thái khả dụng đã cấu hình của các phòng.', {}),
    'robot_status': ('Đọc trạng thái robot.', {}),
    'navigate_to_location': (
        'Đi tới địa điểm được yêu cầu (Phong_Hop_1…Phong_Hop_5, Phong_Debug, Khu_Lam_Viec, Khu_Vuc_Cafe, Phong_Phu, Hanh_Lang, Sanh_Chinh, Thang_May, '
        'Ban_Anh_Phong, Ban_Anh_Vu, Ban_Anh_Khoi, Cua_1_Khu_Lam_Viec, Cua_2_Khu_Lam_Viec). '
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
    'return_to_elevator': ('Đưa robot (và khách đi cùng) về thang máy từ bất kỳ vị trí nào. Dùng cho "về thang máy" và "dẫn khách về thang máy".', {}),
    'give_directions': (
        'CHỈ ĐƯỜNG tại chỗ — robot KHÔNG đi tới đó: robot tính đường từ chỗ nó đang đứng tới địa điểm, quay người về '
        'hướng cần đi, giơ tay chỉ rồi quay lại. Trả về các bước chỉ dẫn (steps: hướng rẽ, quãng đường, cửa phòng đi qua), '
        'vị trí đích khi tới nơi (arrival) và summary. Gọi khi người dùng HỎI ĐƯỜNG: "X ở đâu", "chỉ đường tới X", '
        '"đường đến X", "đi X thế nào / bằng cách nào", "làm sao để tới X". '
        'Diễn đạt lại các bước theo đúng thứ tự, giữ nguyên rẽ trái/phải và khoảng cách, không tự thêm bước.',
        {'location_id': LOCATIONS},
    ),
    'bow_greet': ('Cho robot cúi chào và đưa tay chào khách tại chỗ. Gọi khi người dùng yêu cầu robot cúi chào, chào khách hoặc chào mọi người.', {}),
    'bow': ('Robot chỉ cúi người chào lại, KHÔNG đưa tay. Gọi khi người dùng chào robot (vd "chào bạn", "xin chào", "hello").', {}),
    'stop': ('Dừng robot bằng phần mềm.', {}),
}
FETCH_DESCRIPTION = (
    'Chuỗi lệnh mang chai nước, trọn vẹn trong một lệnh: robot tự đi tới bàn đang có chai, cầm chai lên bằng tay phải, '
    'hạ tay về tư thế cầm thoải mái rồi mang đi, tới nơi nâng tay lên và đặt chai xuống mặt bàn đích. '
    'location_id = bàn đích; location_id="Cho_Cu" = mang chai về chỗ cũ (chỗ ban đầu của chai; nếu chai đang ở đó thì '
    'robot cầm lên rồi đặt lại đúng chỗ). from_location_id (không bắt buộc) = bàn người dùng nói chai đang ở, vd '
    '"đến bàn anh Phong lấy chai nước sang bàn anh Vũ" -> from_location_id="Ban_Anh_Phong", location_id="Ban_Anh_Vu"; '
    'robot từ chối nếu chai không ở bàn đó. Gọi khi người dùng bảo lấy / mang / đưa / cầm chai nước tới bàn ai đó hoặc '
    'về chỗ cũ. Cần tay Inspire, chạy trên RL hoặc SONIC (mỗi bộ điều khiển có phần gắp riêng): nếu robot từ chối, đọc lại '
    'lý do cho người dùng. Trả về STARTED khi robot đã nhận việc (mất khoảng 1-3 phút), hoặc lỗi kèm lý do robot từ chối.')
DELIVER_DESCRIPTION = (
    'Mang chai nước tới CHO NGƯỜI NHẬN, KHÔNG đặt xuống: robot tự đi tới bàn đang có chai, cầm chai lên (nếu tay chưa cầm), '
    'mang tới địa điểm location_id (bất kỳ: phòng họp, khu cafe, thang máy, sảnh, bàn ai đó...) rồi đứng đó đưa tay ra cầm '
    'chai chờ người nhận. Gọi khi người dùng bảo mang / đưa chai nước tới một chỗ cho người ở đó nhận, hoặc mang chai '
    f'đang cầm sang chỗ khác. location_id="{DELIVER_HERE}" khi người dùng bảo mang LẠI ĐÂY / về đây / tới đây cho tôi: '
    'robot mang chai về đúng chỗ nó đang đứng lúc nhận lệnh. Tới một phòng thì robot đứng NGOÀI CỬA; chỉ truyền '
    'placement="inside" khi người dùng nói rõ đi VÀO TRONG phòng. Chai chỉ rời tay khi gọi handover_object. '
    'Cần tay Inspire (RL hoặc SONIC). Trả về STARTED khi robot đã nhận việc (mất khoảng 1-3 phút), hoặc lỗi kèm lý do '
    'robot từ chối: đọc đúng lý do cho người dùng.')
DELIVER_POINT_DESCRIPTION = (
    'Như deliver_object nhưng tới một toạ độ (x, y) trên bản đồ (mét): robot cầm chai tới đó, đưa tay ra chờ người nhận, '
    'không đặt xuống.')
HANDOVER_DESCRIPTION = (
    'Đưa chai robot đang cầm cho người đứng trước mặt: robot mở tay thả chai cho người nhận rồi hạ tay xuống. Gọi khi người '
    'dùng bảo đưa chai / thả chai / người nhận đã cầm chai (sau khi deliver_object đã tới nơi). Robot phải đang đứng yên '
    'cầm chai; trả về kết quả hoặc lý do từ chối.')
OPTIONAL_TOOL_FIELDS = {
    'navigate_to_location': {'placement': PLACEMENTS},
    'give_directions': {'placement': ('outside_door', 'inside')},
}
# Tools that wait for the robot's answer (RobotTools.answered): give_directions and handover_object for the result
# (route planning takes up to ~1 s), a fetch / delivery for its acceptance or refusal (agent/runtime_session.py).
ANSWERED_TOOLS = ('give_directions','handover_object',*FETCH_COMMANDS)
DIRECTIONS_TIMEOUT_S = 10.0
ACCEPT_TIMEOUT_S = 5.0
DIRECTIONS_FIELDS = ('location_id','display_name','from_zone','steps','arrival','summary','total_m','walk_s','robot_gesture')


def _schema_for(name, desc, fields):
    props = {k: ({'type': 'number'} if v == 'number' else {'type': 'string', 'enum': v}) for k, v in fields.items()}
    for k, v in OPTIONAL_TOOL_FIELDS.get(name, {}).items():
        props[k] = {'type': 'string', 'enum': list(v)}
    return dict(type='function', function=dict(name=name, description=desc,
                parameters=dict(type='object', properties=props, required=list(fields))))


SCHEMAS = []


def refresh_manipulation():
    """Offer the MANIPULATION_TOOLS exactly while configs/manipulation.json has manipulation enabled. Called before
    every chat turn, so switching the water bottle on in the control panel needs no restart of the chat. Updates
    FIELDS and SCHEMAS in place; returns the names of the manipulation tools offered."""
    global OBJECTS, PLACE_SPOTS
    OBJECTS, PLACE_SPOTS = manipulation()
    for name in MANIPULATION_TOOLS:
        FIELDS.pop(name, None)
        OPTIONAL_TOOL_FIELDS.pop(name, None)
    if OBJECTS and PLACE_SPOTS:
        FIELDS['fetch_object'] = (FETCH_DESCRIPTION, {'object_id': OBJECTS, 'location_id': [*PLACE_SPOTS, RETURN_HOME]})
        OPTIONAL_TOOL_FIELDS['fetch_object'] = {'from_location_id': tuple(PLACE_SPOTS)}
    if OBJECTS:
        FIELDS['deliver_object'] = (DELIVER_DESCRIPTION, {'object_id': OBJECTS, 'location_id': [*LOCATIONS, DELIVER_HERE]})
        OPTIONAL_TOOL_FIELDS['deliver_object'] = {'placement': PLACEMENTS}
        FIELDS['deliver_object_to_point'] = (DELIVER_POINT_DESCRIPTION, {'object_id': OBJECTS, 'x': 'number', 'y': 'number'})
        FIELDS['handover_object'] = (HANDOVER_DESCRIPTION, {})
    SCHEMAS[:] = [_schema_for(name, desc, fields) for name, (desc, fields) in FIELDS.items()]
    return tuple(name for name in MANIPULATION_TOOLS if name in FIELDS)


refresh_manipulation()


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
        if 'x' in FIELDS[name][1]:                                  # map point (navigate_to_point, delivery)
            if not all(isinstance(args[k],(int,float)) and not isinstance(args[k],bool) and math.isfinite(args[k]) for k in ('x','y')):
                raise ValueError('Toạ độ không hợp lệ')
            args=dict(args,x=float(args['x']),y=float(args['y']))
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
        if name in ANSWERED_TOOLS:
            return self.answered(name,args,headers)
        return request('POST',self.base+'/command',self.timeout,headers=headers,
                       json=dict(command='navigate_to' if name=='navigate_to_location' else name,params=args))

    def answered(self,name,args,headers):
        """Send a command whose answer the model needs: a fetch / delivery as soon as the robot accepts or refuses it
        (it then runs for minutes); give_directions and handover_object with their result."""
        cursor=self.read('/events?since=999999999').get('latest_event_id',0)
        cid=request('POST',self.base+'/command',self.timeout,headers=headers,json=dict(command=name,params=args)).get('command_id')
        if name in FETCH_COMMANDS:
            status,meta=self.wait_status(cid,cursor,('EXECUTING','COMPLETED'),ACCEPT_TIMEOUT_S,'mang chai')
            if status is None:
                return {'status':'QUEUED','message':'Robot chưa xác nhận lệnh (mô phỏng đang dừng?): chưa chắc robot sẽ làm.'}
            out={'status':'STARTED','message':'Robot đã nhận lệnh và đang làm (khoảng 1-3 phút).'}
            reply=(meta.get('result') or {}).get('reply')
            if reply: out['reply']=reply   # FetchTask.reply: the answer to give, word for word
            return out
        what='đưa chai' if name=='handover_object' else 'chỉ đường'
        status,meta=self.wait_status(cid,cursor,('COMPLETED',),DIRECTIONS_TIMEOUT_S,what)
        if status is None: raise ValueError(f'Robot chưa trả lời lệnh {what} (quá thời gian chờ)')
        if name=='handover_object': return {'status':'COMPLETED','message':meta.get('reason') or ''}
        data=meta.get('result') or {}
        return dict({k:data[k] for k in DIRECTIONS_FIELDS if k in data},status='COMPLETED')

    def wait_status(self,command_id,cursor,wanted,timeout,what,poll=.1):
        """First COMMAND_STATUS of command_id among wanted: (status, metadata), or (None, {}) after timeout. A refusal
        (REJECTED / FAILED / CANCELLED) raises ValueError with the robot's reason."""
        deadline=time.monotonic()+timeout
        while True:
            page=self.read(f'/events?since={int(cursor)}')
            for event in page.get('events',()):
                meta=event.get('metadata') or {}
                if event.get('event_type')!='COMMAND_STATUS' or meta.get('command_id')!=command_id: continue
                status=meta.get('status')
                if status in wanted: return status,meta
                if status in ('REJECTED','FAILED','CANCELLED'):
                    raise ValueError(meta.get('reason') or f'Robot không {what} được ({status})')
            cursor=max(int(cursor),int(page.get('latest_event_id',cursor)))
            if time.monotonic()>=deadline: return None,{}
            time.sleep(poll)
