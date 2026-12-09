import threading
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock,patch
from agent.chat_workers import settings
from agent.llm_agent import LLMAgent
from agent.providers import Provider
class ModelTests(unittest.TestCase):
    def test_switch_rollback_history(self):
        agent=LLMAgent(settings(),Mock())
        agent.history.append({'role':'user','content':'xin chào'})
        with patch.object(Provider,'check'):
            for provider,name in [('gemini','flash'),('ollama','3b'),('ollama','7b'),('gemini','flash')]:
                self.assertEqual(agent.switch_model(provider,name).model,name)
        old=agent.provider
        with patch.object(Provider,'check',side_effect=ValueError('offline')),self.assertRaises(ValueError):agent.switch_model('ollama','7b')
        self.assertIs(agent.provider,old)
        self.assertEqual(len(agent.history),1)
    def test_missing_key(self):
        with patch('agent.providers.gemini_api_key',return_value=''),self.assertRaisesRegex(ValueError,'GEMINI_API_KEY'):
            Provider('gemini','flash',settings()).check()
    def test_stop_during_inference(self):
        agent=LLMAgent(settings(),Mock())
        cancel=threading.Event()
        def late(messages):
            cancel.set()
            return {'tool_calls':[{'id':'1','function':{'name':'navigate_to_location','arguments':'{"location_id":"Phong_Hop_1"}'}}]},'old-model'
        provider=Mock(model='old-model')
        provider.name='ollama'
        provider.reply.side_effect=late
        with tempfile.TemporaryDirectory() as tmp,patch('agent.llm_agent.ROOT',Path(tmp)):
            r=agent.chat('dẫn khách tới phòng họp 1',provider,'test','token',cancel)
        self.assertFalse(r['success'])
        self.assertEqual(r['model'],'old-model')
        agent.tools.call.assert_not_called()

    def test_switch_while_turn_in_flight_and_tool_trace(self):
        entered,resume=threading.Event(),threading.Event()
        tools=Mock()
        tools.call.return_value={'status':'QUEUED','command_id':'cmd-000123'}
        agent=LLMAgent(settings(),tools)
        old=Mock(model='qwen2.5:3b')
        old.name='ollama'
        def reply(messages):
            if not entered.is_set():
                entered.set()
                resume.wait(2)
                return {'tool_calls':[{'id':'call1','function':{'name':'navigate_to_location','arguments':'{"location_id":"Phong_Hop_3"}'}}]},'qwen2.5:3b'
            return {'content':'Đã xếp hàng.'},'qwen2.5:3b'
        old.reply.side_effect=reply
        result=[]
        with tempfile.TemporaryDirectory() as tmp,patch('agent.llm_agent.ROOT',Path(tmp)),patch.object(Provider,'check'):
            thread=threading.Thread(target=lambda:result.append(agent.chat('Đi đến phòng 3',old,'r1','t',threading.Event())))
            thread.start()
            try:
                self.assertTrue(entered.wait(1))
                agent.switch_model('gemini','gemini-2.5-flash')
            finally:resume.set();thread.join(2)
            self.assertEqual(len((Path(tmp)/'logs/agent_runs/chat_metrics.jsonl').read_text().splitlines()),1)
        self.assertEqual(agent.provider.name,'gemini')
        self.assertEqual(result[0]['model'],'qwen2.5:3b')
        self.assertEqual(result[0]['tool_calls_made'][0]['result']['command_id'],'cmd-000123')
        self.assertEqual(len(agent.history),2)

    def test_ollama_missing_or_no_tools(self):
        p=Provider('ollama','qwen2.5:3b',settings())
        with patch('agent.providers.request',side_effect=ValueError('HTTP 404')),self.assertRaisesRegex(ValueError,'404'):
            p.check()
        with patch('agent.providers.request',return_value={'capabilities':['completion']}),self.assertRaisesRegex(ValueError,'công cụ'):
            p.check()
