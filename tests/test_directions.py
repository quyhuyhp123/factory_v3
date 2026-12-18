"""Giving directions ("chỉ đường"): route wording, the chỉ đường / dẫn đường split in the agent, and the
tool that waits for the robot's answer. The MuJoCo end-to-end run is in test_mujoco_runtime."""
import json
import math
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from navigation.directions import describe_route, side_phrase, simplify_path, turn_phrase


class FakeZones:
    """Corridor along y=0..2 (x 0..30); room A north of it (x 10..16, y 2..8) with a door at x=13."""
    corridor_id = "Hanh_Lang"

    def __init__(self):
        self.zones = {"Hanh_Lang": {"display_name": "Hành lang", "kind": "corridor"},
                      "Room_A": {"display_name": "Phòng A", "kind": "room"},
                      "Room_B": {"display_name": "Phòng B", "kind": "room"}}
        self.doorways = {"Room_A": [{"center": (13.0, 2.0), "outward": (0.0, -1.0), "width_m": 1.0}],
                         "Room_B": [{"center": (25.0, 2.0), "outward": (0.0, -1.0), "width_m": 1.0}]}

    def locate(self, xy):
        x, y = xy
        if 10 <= x <= 16 and 2 < y <= 8:
            return {"zone_id": "Room_A", "display_name": "Phòng A", "relation": "inside"}
        if 0 <= x <= 30 and 0 <= y <= 2:
            return {"zone_id": "Hanh_Lang", "display_name": "Hành lang", "relation": "corridor"}
        return {"zone_id": None, "display_name": "Khu vực khác", "relation": "unknown"}


class DirectionsWordingTests(unittest.TestCase):
    def test_simplify_drops_jogs_and_keeps_real_corners(self):
        # East 10 m with a 0.2 m lane jog, then a real left turn north for 6 m.
        path = [(0, 1), (4, 1), (4.3, 1.2), (10, 1.2), (10.2, 1.4), (10.2, 7)]
        pts = simplify_path(path)
        self.assertEqual(len(pts), 3, pts)
        self.assertAlmostEqual(pts[1][0], 10.1, delta=0.4)

    def test_turn_and_side_words(self):
        self.assertEqual(turn_phrase(math.radians(10)), "đi thẳng")
        self.assertEqual(turn_phrase(math.radians(40)), "chếch sang trái")
        self.assertEqual(turn_phrase(math.radians(-90)), "rẽ phải")
        self.assertEqual(turn_phrase(math.radians(170)), "quay ngược lại")
        self.assertEqual(side_phrase(math.radians(90)), "bên tay trái")
        self.assertEqual(side_phrase(math.radians(-80)), "bên tay phải")
        self.assertEqual(side_phrase(0.0), "ngay phía trước")

    def test_corridor_then_turn_into_room_with_doors_and_arrival(self):
        zones = FakeZones()
        # Start at the west end facing north; walk east past Room_B's door? No: east to x=13, turn left
        # (north) into Room_A through its door. Room_B's door (x=25) is never passed.
        path = [(1, 1), (13, 1), (13, 5)]
        out = describe_route(path, zones, robot_yaw=math.pi / 2, goal_yaw=math.pi / 2,
                             target=dict(location_id="Room_A", display_name="Phòng A", zone_kind="room", placement="inside"))
        self.assertEqual(len(out["steps"]), 2)
        self.assertEqual(out["steps"][0]["action"], "đi theo hướng tay tôi chỉ")
        self.assertIn("khoảng 12 m", out["steps"][0]["text"])
        self.assertIn("dọc hành lang", out["steps"][0]["text"])
        self.assertEqual(out["steps"][1]["action"], "rẽ trái")
        self.assertIn("vào Phòng A", out["steps"][1]["text"])
        self.assertAlmostEqual(out["point_heading_rad"], 0.0, places=3)      # east, in the world frame
        self.assertEqual(out["first_direction"], "bên phải robot")            # robot faces north
        self.assertIn("ở trong Phòng A", out["arrival"]["text"])
        self.assertEqual(out["total_m"], 16.0)

    def test_door_passed_on_the_left_and_target_on_the_right(self):
        zones = FakeZones()
        # Walk east along the corridor past Room_A's door (north = left) to a desk south of the path.
        path = [(1, 1), (20, 1)]
        out = describe_route(path, zones, robot_yaw=0.0, goal_yaw=-math.pi / 2,
                             target=dict(location_id="Desk", display_name="Bàn chị Lan", zone_kind="point"))
        self.assertEqual(out["steps"][0]["doors"], [{"name": "cửa Phòng A", "side": "trái"}])
        self.assertIn("đi qua cửa Phòng A bên tay trái", out["steps"][0]["text"])
        self.assertEqual(out["arrival"]["text"], "Bàn chị Lan ở bên tay phải.")
        self.assertIn("đi bộ chưa tới 1 phút", out["summary"])

    def test_already_inside_the_room(self):
        zones = FakeZones()
        out = describe_route([(12, 4), (13, 2.5), (13, 1.2)], zones, robot_yaw=0.0, goal_yaw=math.pi / 2,
                             target=dict(location_id="Room_A", display_name="Phòng A", zone_kind="room",
                                         placement="outside_door"))
        self.assertEqual(out["steps"], [])
        self.assertIsNone(out["point_heading_rad"])
        self.assertIn("đang ở trong Phòng A", out["summary"])

    def test_without_pointing_the_first_leg_is_relative_to_the_robot(self):
        out = describe_route([(1, 1), (13, 1)], FakeZones(), robot_yaw=math.pi, goal_yaw=None,
                             target=dict(location_id="X", display_name="X", zone_kind="point"), pointing=False)
        self.assertTrue(out["steps"][0]["text"].startswith("Từ chỗ tôi đứng, đi về phía sau lưng tôi"), out["steps"][0]["text"])


class AgentDirectionsTests(unittest.TestCase):
    def run_turn(self, calls, text):
        from agent.chat_workers import settings
        from agent.llm_agent import LLMAgent
        tools = Mock()
        tools.call.return_value = {'status': 'COMPLETED', 'summary': '1. ...'}
        agent = LLMAgent(settings(), tools)
        seen = []

        def reply(messages):
            seen.append(messages)
            if len(seen) == 1: return {'role': 'assistant', 'tool_calls': calls}, 'm'
            return {'content': 'Xong.'}, 'm'
        provider = Mock(model='m'); provider.name = 'ollama'; provider.reply.side_effect = reply
        with tempfile.TemporaryDirectory() as tmp, patch('agent.llm_agent.ROOT', Path(tmp)):
            agent.chat(text, provider, 'r', 't', threading.Event())
        return tools

    def test_asking_the_way_is_not_leading(self):
        from agent.llm_agent import wants_directions
        for text in ['Phòng họp 3 ở đâu?', 'chỉ đường tới bàn anh Phong', 'đường đến khu cafe đi thế nào',
                     'làm sao để tới thang máy', 'phong hop 2 o dau', 'Đi phòng Debug như thế nào vậy',
                     'đi lối nào để tới phòng họp 5']:
            self.assertTrue(wants_directions(text), text)
        for text in ['dẫn tôi tới phòng họp 3', 'đưa khách tới bàn anh Vũ, nó ở đâu?', 'đi tới phòng họp 1',
                     'về thang máy', 'chào bạn']:
            self.assertFalse(wants_directions(text), text)

    def test_model_trip_for_a_question_becomes_give_directions(self):
        calls = [{'id': 'a', 'function': {'name': 'navigate_to_location',
                                          'arguments': json.dumps({'location_id': 'Phong_Hop_3', 'placement': 'outside_door'})}}]
        tools = self.run_turn(calls, 'phòng họp 3 ở đâu vậy?')
        self.assertEqual(tools.call.call_args.args[:2], ('give_directions', {'location_id': 'Phong_Hop_3'}))
        tools = self.run_turn([{'id': 'a', 'function': {'name': 'return_to_elevator', 'arguments': '{}'}}],
                              'thang máy ở đâu')
        self.assertEqual(tools.call.call_args.args[:2], ('give_directions', {'location_id': 'Thang_May'}))
        tools = self.run_turn(calls, 'dẫn khách tới phòng họp 3')                     # leading: unchanged
        self.assertEqual(tools.call.call_args.args[0], 'navigate_to_location')

    def test_give_directions_is_an_llm_tool_without_motion(self):
        from agent.tools import FIELDS, MOTION_TOOLS, SCHEMAS
        self.assertIn('give_directions', [s['function']['name'] for s in SCHEMAS])
        self.assertNotIn('give_directions', MOTION_TOOLS)
        self.assertIn('Ban_Anh_Phong', FIELDS['give_directions'][1]['location_id'])


class DirectionsToolWaitTests(unittest.TestCase):
    def test_tool_returns_the_robot_answer(self):
        from agent.chat_workers import settings
        from agent.tools import RobotTools
        tools = RobotTools(settings())
        answer = {'summary': '1. Đi thẳng.', 'steps': [{'text': 'Đi thẳng.'}], 'route': [[0, 0]], 'display_name': 'X'}
        pages = [{'events': [], 'latest_event_id': 7},
                 {'events': [{'event_type': 'COMMAND_STATUS', 'metadata': {'command_id': 'cmd-1', 'status': 'EXECUTING'}}],
                  'latest_event_id': 8},
                 {'events': [{'event_type': 'COMMAND_STATUS', 'metadata': {'command_id': 'cmd-9', 'status': 'COMPLETED'}},
                             {'event_type': 'COMMAND_STATUS',
                              'metadata': {'command_id': 'cmd-1', 'status': 'COMPLETED', 'result': answer}}],
                  'latest_event_id': 10}]
        with patch.object(RobotTools, 'read', side_effect=pages) as read, \
                patch('agent.tools.request', return_value={'command_id': 'cmd-1', 'status': 'QUEUED'}) as post, \
                patch('agent.tools.time.sleep'):
            out = tools.call('give_directions', {'location_id': 'Phong_Hop_3'}, 'tok', 'k')
        self.assertEqual(post.call_args.kwargs['json'], {'command': 'give_directions', 'params': {'location_id': 'Phong_Hop_3'}})
        self.assertEqual(read.call_args_list[1].args[0], '/events?since=7')
        self.assertEqual(out['status'], 'COMPLETED')
        self.assertEqual(out['summary'], '1. Đi thẳng.')
        self.assertNotIn('route', out)                                         # not sent to the model

    def test_rejection_is_raised(self):
        from agent.chat_workers import settings
        from agent.tools import RobotTools
        tools = RobotTools(settings())
        pages = [{'events': [], 'latest_event_id': 0},
                 {'events': [{'event_type': 'COMMAND_STATUS',
                              'metadata': {'command_id': 'cmd-2', 'status': 'REJECTED', 'reason': 'Robot đang có lỗi an toàn'}}],
                  'latest_event_id': 3}]
        with patch.object(RobotTools, 'read', side_effect=pages), \
                patch('agent.tools.request', return_value={'command_id': 'cmd-2', 'status': 'QUEUED'}), \
                self.assertRaisesRegex(ValueError, 'lỗi an toàn'):
            tools.call('give_directions', {'location_id': 'Phong_Hop_3'}, 'tok', 'k')


if __name__ == "__main__":
    unittest.main()
