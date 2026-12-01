"""Gemini and Ollama adapters using their OpenAI-compatible chat endpoints."""
import os
from agent.tools import request,SCHEMAS


def gemini_api_key():
    """Read the process override or the current Windows user setting."""
    key = os.environ.get('GEMINI_API_KEY', '').strip()
    if key or os.name != 'nt':
        return key
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, 'Environment') as settings:
            value, _ = winreg.QueryValueEx(settings, 'GEMINI_API_KEY')
    except OSError:
        return ''
    return value.strip() if isinstance(value, str) else ''


class Provider:
    def __init__(self,provider,model,cfg):
        if provider not in ('gemini','ollama'): raise ValueError('Provider không hợp lệ')
        self.name,self.model=provider,model
        self.timeout=cfg['llm_timeout_seconds']
        self.base=('https://generativelanguage.googleapis.com/v1beta/openai' if provider=='gemini'
                   else cfg['ollama_base_url'].rstrip('/'))

    def headers(self):
        if self.name=='ollama': return {}
        key=gemini_api_key()
        if not key: raise ValueError('Thiếu GEMINI_API_KEY')
        return {'Authorization':'Bearer '+key}

    def check(self):
        if self.name=='ollama':
            if not self.base.endswith('/v1'): raise ValueError('Ollama URL cần kết thúc bằng /v1')
            model=request('POST',self.base[:-3]+'/api/show',5,json={'model':self.model})
            if 'capabilities' in model and 'tools' not in model['capabilities']:
                raise ValueError('Model không hỗ trợ gọi công cụ')
        else:
            data=request('GET',self.base+'/models',8,headers=self.headers())
            if self.model not in {m['id'].removeprefix('models/') for m in data.get('data',[])}:
                raise ValueError('Model chưa khả dụng với API key này')

    def reply(self,messages):
        data=request('POST',self.base+'/chat/completions',self.timeout,headers=self.headers(),
                     json=dict(model=self.model,messages=messages,tools=SCHEMAS,stream=False))
        return data['choices'][0]['message'],data.get('model') or self.model
