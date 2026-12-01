"""Tool-call robustness and the five patrol routes exposed to the model/UI."""
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock,patch
from agent.chat_workers import settings
from agent.llm_agent import LLMAgent,MAX_CALLS_PER_STEP
from agent.robot_bridge import loopback_host
from agent.tools import FIELDS,ROUTES,SCHEMAS


class ToolCallTests(unittest.TestCase):
    def run_turn(self,calls):
        tools=Mock()
        tools.call.return_value={'status':'SUCCESS'}
        agent=LLMAgent(settings(),tools)
        seen=[]
        def reply(messages):
            seen.append([dict(m) for m in messages])
            if len(seen)==1: return {'role':'assistant','tool_calls':calls},'m'
            return {'content':'Xong.'},'m'
        provider=Mock(model='m'); provider.name='ollama'; provider.reply.side_effect=reply
        with tempfile.TemporaryDirectory() as tmp,patch('agent.llm_agent.ROOT',Path(tmp)):
            result=agent.chat('x',provider,'r','t',threading.Event())
        return result,seen,tools

    def test_malformed_arguments_fail_only_that_call(self):
        calls=[{'id':'a','function':{'name':'robot_status','arguments':'{not json'}},
               {'id':'b','function':{'name':'robot_status','arguments':'{}'}}]
        result,seen,tools=self.run_turn(calls)
        self.assertTrue(result['success'])
        self.assertEqual([t['status'] for t in result['tool_calls_made']],['FAILED','SUCCESS'])
        self.assertEqual(tools.call.call_count,1)
        replies=[m['tool_call_id'] for m in seen[1] if m['role']=='tool']
        self.assertEqual(replies,['a','b'])

    def test_every_tool_call_gets_a_reply(self):
        calls=[{'id':str(i),'function':{'name':'robot_status','arguments':'{}'}} for i in range(MAX_CALLS_PER_STEP+2)]
        result,seen,tools=self.run_turn(calls)
        self.assertTrue(result['success'])
        self.assertEqual(len([m for m in seen[1] if m['role']=='tool']),len(calls))
        self.assertEqual(tools.call.call_count,MAX_CALLS_PER_STEP)

    def test_five_routes_in_schema(self):
        self.assertEqual(ROUTES,['room_1','room_2','room_3','room_4','room_5'])
        patrol=next(s for s in SCHEMAS if s['function']['name']=='start_patrol')
        self.assertEqual(patrol['function']['parameters']['properties']['route_id']['enum'],ROUTES)
        self.assertIn('Phong_Hop_5',FIELDS['navigate_to_location'][1]['location_id'])

    def elevator_call(self,status):
        from agent.tools import RobotTools,ELEVATOR_XY
        tools=RobotTools(settings())
        base=dict(ready=True,stale=False,position=[*ELEVATOR_XY,.8],navigation_state='ARRIVED')
        with patch.object(RobotTools,'read',return_value=dict(base,**status)),patch('agent.tools.request',return_value={'command_id':'cmd-1','status':'QUEUED'}) as post:
            return tools.call('return_to_elevator',{},'token','k'),post

    def test_return_to_elevator_sends_semantic_navigation(self):
        out,post=self.elevator_call({'position':[11.36,26.18,.8]})
        self.assertEqual(out['status'],'QUEUED')
        body=post.call_args.kwargs['json']
        self.assertEqual(body,{'command':'navigate_to','params':{'location_id':'Thang_May'}})
        self.assertEqual(post.call_args.kwargs['headers']['If-Motion-Token'],'token')

    def test_return_to_elevator_prechecks(self):
        out,post=self.elevator_call({})
        self.assertEqual(out['status'],'ALREADY_THERE'); post.assert_not_called()
        with self.assertRaisesRegex(ValueError,'STOP'):
            self.elevator_call({'position':[14.52,16,.8],'navigation_state':'MOVING_SEGMENT'})

    def test_return_to_elevator_is_a_motion_tool(self):
        from agent.tools import MOTION_TOOLS
        self.assertIn('return_to_elevator',MOTION_TOOLS)
        calls=[{'id':'a','function':{'name':'start_patrol','arguments':'{"route_id":"room_1"}'}},
               {'id':'b','function':{'name':'return_to_elevator','arguments':'{}'}}]
        result,seen,tools=self.run_turn(calls)
        self.assertEqual(tools.call.call_count,1)
        self.assertIn('Chỉ một lệnh di chuyển',result['tool_calls_made'][1]['result']['error'])

    def test_simulation_buttons_post_commands(self):
        from agent.tools import RobotTools,SIM_COMMANDS
        tools=RobotTools(settings())
        for name in SIM_COMMANDS:
            with patch('agent.tools.request',return_value={'command_id':'c','status':'QUEUED'}) as post:
                tools.simulate(name,'k')
            self.assertEqual(post.call_args.kwargs['json'],{'command':name,'params':{}})
        with self.assertRaises(ValueError): tools.simulate('stop','k')
        self.assertNotIn('spawn_blocker',[s['function']['name'] for s in SCHEMAS])  # not an LLM tool

    def test_loopback_host_header(self):
        for ok in ['127.0.0.1:8765','127.0.0.1:9000','localhost:8765','LOCALHOST','[::1]:8765','127.0.0.1']:
            self.assertTrue(loopback_host(ok),ok)
        for bad in [None,'','evil.example:8765','192.168.1.5:8765','[::2]:8765','127.0.0.1.evil.com:8765']:
            self.assertFalse(loopback_host(bad),bad)


if __name__=='__main__': unittest.main()
