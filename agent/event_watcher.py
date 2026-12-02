"""Transition-based Vietnamese notifications. Times for debounce are monotonic."""
import time
import math
from collections import deque
from threading import Lock
from uuid import uuid4

LABELS_VI = {"person": "người", "box": "thùng hàng", "chair": "ghế", "table": "bàn", "unknown": "vật cản", None: "vật cản", "": "vật cản"}


def label_vi(label):
    return LABELS_VI.get(label, label)


MESSAGES = {
    "HUMAN_BLOCKING": "Xin chào anh/chị! Phía trước có người đang chắn đường. Xin anh/chị nhường đường giúp tôi ạ!",
    "HUMAN_PASSING": "Xin chào anh/chị! Anh/chị vui lòng đứng yên giúp tôi một chút, tôi sẽ đi vòng qua ạ.",
    "OBJECT_BLOCKING": "Phía trước có {label} chắn hết lối đi, tôi không đi qua được. Ai đó có thể dời giúp tôi được không ạ?",
    "THANKS_HUMAN": "Cảm ơn anh/chị ạ!",
    "YIELD_MOVING": "Mời anh/chị đi trước ạ.",
    "THANKS_OBJECT": "Cảm ơn đã dời vật cản giúp tôi, tôi đi tiếp đây ạ!",
    "BYPASS_STARTED": "Tôi sẽ đổi hướng để tránh vật cản.",
    "BYPASS_DONE": "Tôi đã đi qua vật cản và sẽ tiếp tục di chuyển.",
    "ARRIVED": "Tôi đã đến {target} rồi ạ!",
    "PATH_BLOCKED": "Đường phía trước đang bị chặn, tôi chưa thể tiếp tục di chuyển.",
    "SAFETY_FAULT": "Tôi đã dừng vì vấn đề an toàn: {reason}.",
}


class EventWatcher:
    """One simulation writer for transitions, concurrent non-destructive readers."""
    def __init__(self, capacity=1000, cooldown=10., threshold=2.5, cooldowns=None, clock=time.monotonic):
        self.clock, self.threshold, self.cooldown = clock, threshold, cooldown
        self.cooldowns = cooldowns or {}
        if type(capacity) is not int or capacity<1: raise ValueError('Invalid event capacity')
        for value in (cooldown,threshold,*self.cooldowns.values()):
            if not math.isfinite(value) or value<0: raise ValueError('Invalid event timing')
        self.events = deque(maxlen=capacity)
        self.lock = Lock()
        self.session_id = uuid4().hex
        self.sequence = 0
        self.previous = {}
        self.sent = {}
        self.human_since = None

    def emit_event(self, kind: str, snapshot: dict, metadata: dict, message: str, severity='INFO', source='navigation') -> None:
        """Publish detached JSON values, keeping formatting outside the buffer lock."""
        event = dict(event_type=kind, timestamp=time.time(), severity=severity, source=source,
                     robot_state=snapshot.get('navigation_state'), location_id=snapshot.get('location_id'),
                     message=message, metadata=metadata)
        with self.lock:
            self.sequence += 1
            event['event_id'] = self.sequence
            self.events.append(event)

    def update(self, snapshot: dict) -> None:
        """Observe one control cycle without inference or I/O."""
        now = self.clock()
        state = snapshot.get('navigation_state')
        reason = snapshot.get('reason') or ''
        blocking = state == 'WAITING_FOR_CLEAR_PATH' and snapshot.get('human_in_path', False)
        if not blocking:
            self.human_since = None
        elif self.human_since is None:
            self.human_since = now
        bypass = snapshot.get('avoidance_state')
        conditions = {
            # Controllers with a behaviour layer announce HUMAN_BLOCKING themselves.
            'HUMAN_BLOCKING': self.human_since is not None and now-self.human_since >= self.threshold and 'behavior_state' not in snapshot,
            'BYPASS_STARTED': bypass == 'ACTIVE',
            'BYPASS_DONE': bypass == 'SUCCEEDED' and self.previous.get('bypass') == 'ACTIVE',
            'ARRIVED': (snapshot.get('location_id') or True) if state == 'ARRIVED' or snapshot.get('patrol_arrived') else False,
            # With a behaviour layer short safety waits are not "blocked": it
            # announces blockers itself and PATH_BLOCKED only when giving up.
            'PATH_BLOCKED': 'PATH_BLOCKED' in reason or (state == 'WAITING_FOR_CLEAR_PATH' and 'behavior_state' not in snapshot),
            'SAFETY_FAULT': (reason,snapshot.get('safety_severity','CRITICAL')) if state=='FAULT' or snapshot.get('emergency_stop') else False,
        }
        for kind, value in conditions.items():
            if not value or value == self.previous.get(kind):
                continue
            if kind!='SAFETY_FAULT' and now-self.sent.get(kind,float('-inf')) < self.cooldowns.get(kind,self.cooldown):
                continue
            severity = snapshot.get('safety_severity','CRITICAL') if kind=='SAFETY_FAULT' else 'WARNING' if kind in ('PATH_BLOCKED','HUMAN_BLOCKING') else 'INFO'
            message = MESSAGES[kind].format(target=snapshot.get('display_name') or 'đích',reason=reason)
            self.emit_event(kind,snapshot,{'reason':reason},message,severity,'SafetySupervisor' if kind=='SAFETY_FAULT' else 'navigation')
            self.sent[kind]=now
        self.previous=dict(conditions,bypass=bypass)

    def get_events_since(self, event_id: int) -> dict:
        """Return retained events and cursor metadata for one independent reader."""
        with self.lock:
            retained=tuple(self.events)
            latest=self.sequence
        oldest=retained[0]['event_id'] if retained else 0
        return dict(events=[e for e in retained if e['event_id']>event_id], latest_event_id=latest,
                    oldest_event_id=oldest,history_truncated=event_id<oldest-1,session_id=self.session_id)
