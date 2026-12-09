"""Tool-call robustness and the five patrol routes exposed to the model/UI."""
import json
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
    def run_turn(self,calls,text='x'):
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
            result=agent.chat(text,provider,'r','t',threading.Event())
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

    def test_leading_guests_to_meeting_room_stays_outside_door(self):
        def placement_sent(text,location='Phong_Hop_3',model=('inside',None,'outside_door')):
            sent=set()
            for p in model:   # whatever the model chose, the user's words decide
                args={'location_id':location,**({'placement':p} if p else {})}
                calls=[{'id':'a','function':{'name':'navigate_to_location','arguments':json.dumps(args)}}]
                sent.add(self.run_turn(calls,text)[2].call.call_args.args[1].get('placement'))
            self.assertEqual(len(sent),1,(text,sent))
            return sent.pop()
        for text in ['dẫn mọi người đến phòng họp số 3','đưa khách vào phòng họp 3','dan moi nguoi den phong hop 3',
                     'đi tới phòng họp 3','đi vào phòng họp 3','đứng ngoài cửa phòng họp 3, đừng vào trong',
                     'không vào trong, dẫn khách tới phòng họp 3','dẫn khách tới phòng họp 3 rồi mời khách vào trong',
                     'dẫn khách đang ngồi trong phòng chờ tới phòng họp 3']:
            self.assertEqual(placement_sent(text),'outside_door',text)
        for text in ['đi vào trong phòng họp 3','vào bên trong phòng họp 3','VÀO TRONG PHÒNG HỌP 3','di vao trong phong hop 3',
                     'dẫn mọi người vào trong phòng họp 3','đứng vào trong phòng họp 3']:
            self.assertEqual(placement_sent(text),'inside',text)
        self.assertEqual(placement_sent('dẫn khách tới p3','phòng họp 3',('inside',)),'outside_door')   # alias, not ID
        self.assertEqual(placement_sent('vào phòng Debug','Phong_Debug',('inside',)),'inside')        # not a meeting room
        self.assertEqual(placement_sent('ra hành lang','Phong_Hop_3',('corridor',)),'corridor')

    def test_point_goal_inside_meeting_room_needs_explicit_request(self):
        calls=[{'id':'a','function':{'name':'navigate_to_point','arguments':'{"x":6.0,"y":28.7}'}}]   # inside Phòng họp 3
        result,_,tools=self.run_turn(calls,'dẫn khách tới đó')
        self.assertEqual(result['tool_calls_made'][0]['status'],'FAILED')
        tools.call.assert_not_called()
        result,_,tools=self.run_turn(calls,'đi vào trong phòng họp 3')
        self.assertEqual(tools.call.call_count,1)
        result,_,tools=self.run_turn([{'id':'a','function':{'name':'navigate_to_point','arguments':'{"x":6.2,"y":26.2}'}}],'x')
        self.assertEqual(tools.call.call_count,1)   # corridor point: allowed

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
