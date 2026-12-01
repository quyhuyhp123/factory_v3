import threading
import unittest
from unittest.mock import Mock
from agent.chat_workers import Workers
class WorkerTests(unittest.TestCase):
    def test_stop_runs_while_chat_and_switch_blocked(self):
        gate=threading.Event()
        tools=Mock()
        tools.read.side_effect=ValueError('offline')
        w=Workers(tools,{'poll_interval_ms':100})
        try:
            w.submit('chat',lambda:gate.wait(2))
            w.submit('model',lambda:gate.wait(2))
            w.submit('stop',lambda:'QUEUED')
            while True:
                kind,out=w.output.get(timeout=1)
                if kind=='stop':break
            self.assertEqual(out,(True,'QUEUED'))
            self.assertFalse(gate.is_set())
        finally:w.closed.set();gate.set()
