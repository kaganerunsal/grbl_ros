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
"""Stop service: field names, and an answer for every request. No hardware needed."""
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

from grbl_msgs.srv import Stop
from grbl_ros.device import grbl_node
import pytest


def call(machine_id='cnc_001', command='s', reply='ok', busy=False):
    machine = SimpleNamespace(
        disableSteppers=MagicMock(return_value=reply),
        enableSteppers=MagicMock(return_value=reply),
        decodeStatus=lambda status: status,
        RESPONSE_TIMEOUT=0.05,
        _serial_lock=threading.Lock())
    if busy:
        machine._serial_lock.acquire()
    node = SimpleNamespace(machine=machine, machine_id='cnc_001', get_logger=MagicMock())
    response = grbl_node.stopCallback(
        node, Stop.Request(machine_id=machine_id, command=command), Stop.Response())
    return response.success, machine


@pytest.mark.parametrize('machine_id', ['cnc_001', ''])
def test_switches_the_motors(machine_id):
    success, machine = call(machine_id, 's')
    assert success and machine.disableSteppers.called and not machine.enableSteppers.called
    success, machine = call(machine_id, 'f')
    assert success and machine.enableSteppers.called and not machine.disableSteppers.called


@pytest.mark.parametrize('reply', ['error:20', 'error:timeout', 'ALARM:1', 'Sent: M18'])
def test_not_accepted_by_the_controller(reply):
    assert not call(reply=reply)[0]


@pytest.mark.parametrize('kwargs', [
    {'machine_id': 'cnc_002'}, {'command': 'x'}, {'command': ''}, {'busy': True}])
def test_refused_without_touching_the_controller(kwargs):
    success, machine = call(**kwargs)
    assert not success
    assert not machine.disableSteppers.called and not machine.enableSteppers.called
