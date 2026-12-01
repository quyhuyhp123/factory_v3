import unittest
from agent.chat_workers import Cursor
class PollTests(unittest.TestCase):
    def test_start_duplicate_restart_truncation(self):
        c=Cursor()
        def consume(s,n,cut=False):
            return c.consume(dict(session_id=s,latest_event_id=n,history_truncated=cut,events=[{'event_id':n}]))
        self.assertFalse(consume('a',100)[0])
        self.assertTrue(consume('a',101)[0])
        self.assertFalse(consume('a',101)[0])
        self.assertTrue(consume('b',1)[1])
        self.assertTrue(consume('b',1)[0])
        self.assertTrue(consume('b',90,True)[1])
