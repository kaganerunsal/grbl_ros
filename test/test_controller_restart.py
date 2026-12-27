# Copyright 2026 InspectNet contributors
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
"""A controller that restarts during a command ends the wait for its reply. No hardware needed."""
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

from builtin_interfaces.msg import Time
from grbl_ros import grbl
import pytest


def reply_to_homing(*lines):
    """Send $H to a controller that writes these lines and then stays silent."""
    replies = [line + b'\r\n' for line in lines]

    def readline():
        if replies:
            return replies.pop(0)
        time.sleep(0.05)
        return b''

    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    machine = grbl(SimpleNamespace(
        get_logger=MagicMock(), get_clock=lambda: clock, pub_state_=MagicMock()))
    machine.s = SimpleNamespace(in_waiting=0, write=lambda data: None, readline=readline)
    machine.HOMING_TIMEOUT = 0.5
    return machine.send('$H')


@pytest.mark.parametrize('lines, reply', [
    ((b'', b"Grbl 1.1h ['$' for help]", b"[MSG:'$H'|'$X' to unlock]"), 'error:reset'),
    ((b'\xff\xfe', b"[MSG:'$H'|'$X' to unlock]"), 'error:reset'),         # banner garbled
    ((b'ALARM:6', b'', b"Grbl 1.1h ['$' for help]"), 'ALARM:6'),          # a Ctrl-X
    ((b'', b'[MSG:Check Limits]', b'ok'), 'ok')])
def test_reply_to_homing(lines, reply):
    assert reply_to_homing(*lines) == reply
