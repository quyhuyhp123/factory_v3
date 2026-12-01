import unittest
from unittest.mock import Mock,patch
from agent.chat_ui import ChatUI,robot_state,redact
class DisplayTests(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(robot_state(dict(navigation_state='MOVING_TO_EXIT',navigation_mode='SEMANTIC')),'MOVING')
        self.assertEqual(robot_state(dict(navigation_state='WAITING_FOR_CLEAR_PATH',human_in_path=True)),'WAITING_HUMAN')
    def test_secret(self):
        with patch.dict('os.environ',{'GEMINI_API_KEY':'xyz123'}):self.assertNotIn('xyz123',redact('xyz123'))
    def test_shortcuts(self):
        ui=Mock()
        self.assertIsNone(ChatUI.enter(ui,Mock(state=1)))
        ui.send.assert_not_called()
        self.assertEqual(ChatUI.enter(ui,Mock(state=0)),'break')
        ui.send.assert_called_once()
    def test_empty_chat(self):
        ui=Mock()
        ui.input.get.return_value='  '
        ChatUI.send(ui)
        ui.work.submit.assert_not_called()
