# Copyright 2020 Evan Flynn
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
from threading import Event
import time

from geometry_msgs.msg import Pose

from grbl_msgs.action import SendGcodeCmd, SendGcodeFile
from grbl_msgs.msg import State
from grbl_msgs.srv import Stop
from grbl_ros import grbl

import rclpy
from rclpy.action import ActionClient, ActionServer

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from tf2_ros.transform_broadcaster import TransformBroadcaster


class grbl_node(Node):
    """
    A ROS2 node representing a single GRBL device.

    This nodes main function is to publish the real-time pose of the GRBL device as
    a ROS2 transform (tf).  Additionally it enables the ROS2 user to send GCODE commands
    and files to the GRBL device and monitor its status.

    """

    # how often to ask the machine where it is (seconds)
    STATUS_PERIOD = 0.2
    # give up on a goal whose motion never reports Idle again. Homing is the
    # longest legitimate move, so this has to clear a full homing cycle.
    MOTION_TIMEOUT = 180.0

    def __init__(self):
        # TODO(evanflynn): init node with machine_id param input or arg
        super().__init__('grbl_device')

        self.get_logger().info('Declaring ROS parameters')
        self.declare_parameters(
            namespace='',
            parameters=[
                ('machine_id', 'cnc_001'),
                ('port', '/dev/ttyUSB0'),
                ('baudrate', 115200),
                ('acceleration', 50),  # mm / min^2
                ('x_max', 300),  # mm
                ('y_max', 200),  # mm
                ('z_max', 150),  # mm
                ('default_v', 100),  # mm / min
                ('x_max_v', 150),  # mm / min
                ('y_max_v', 150),  # mm / min
                ('z_max_v', 150),  # mm / min
                ('x_steps', 100),  # mm
                ('y_steps', 100),  # mm
                ('z_steps', 100),  # mm
                # how often to poll the machine for its position (Hz)
                ('status_rate', 5.0),
                # seconds to wait after opening the port for GRBL to boot.
                # Opening the port toggles DTR, which resets the board.
                ('boot_delay', 2.0),
                # seconds to wait for a single line's 'ok' / 'error:'
                ('response_timeout', 5.0),
                # seconds to wait for $H, which does not answer until the
                # homing cycle has finished
                ('homing_timeout', 120.0),
                # seconds before a goal whose motion never returns to Idle
                # is given up on
                ('motion_timeout', 180.0),
            ])

        self.machine_id = self.get_parameter('machine_id').get_parameter_value().string_value
        self.get_logger().info('Initializing Publishers & Subscribers')
        # Initialize Publishers
        self.pub_tf_ = TransformBroadcaster(self)
        self.pub_mpos_ = self.create_publisher(Pose, self.machine_id + '/machine_position', 5)
        self.pub_wpos_ = self.create_publisher(Pose, self.machine_id + '/work_position', 5)
        self.pub_state_ = self.create_publisher(State, self.machine_id + '/state', 5)
        # Initialize Services
        self.srv_stop_ = self.create_service(
            Stop, self.machine_id + '/stop', self.stopCallback)
        # Initialize Actions
        self.action_done_event = Event()
        self.callback_group = ReentrantCallbackGroup()
        # both servers need the reentrant group: with the default (mutually
        # exclusive) group a send_gcode_file goal deadlocks waiting on the
        # send_gcode_cmd goals it spawns. Serial access itself is made safe by
        # the lock inside machine.send(), not by the callback group.
        self.action_send_gcode_ = ActionServer(
                self,
                SendGcodeCmd,
                self.machine_id + '/send_gcode_cmd',
                self.gcodeCallback,
                callback_group=self.callback_group)
        self.action_send_gcode_file_ = ActionServer(
                self,
                SendGcodeFile,
                self.machine_id + '/send_gcode_file',
                self.streamCallback,
                callback_group=self.callback_group)
        self.action_client_send_gcode_ = ActionClient(
                self,
                SendGcodeCmd,
                self.machine_id + '/send_gcode_cmd', callback_group=self.callback_group)

        self.action_done_event = Event()

        self.get_logger().info('Getting ROS parameters')
        port = self.get_parameter('port')
        baud = self.get_parameter('baudrate')
        acc = self.get_parameter('acceleration')    # axis acceleration (mm/s^2)
        max_x = self.get_parameter('x_max')           # workable travel (mm)
        max_y = self.get_parameter('y_max')           # workable travel (mm)
        max_z = self.get_parameter('z_max')           # workable travel (mm)
        default_speed = self.get_parameter('default_v')   # mm/min
        speed_x = self.get_parameter('x_max_v')     # mm/min
        speed_y = self.get_parameter('y_max_v')     # mm/min
        speed_z = self.get_parameter('z_max_v')     # mm/min
        steps_x = self.get_parameter('x_steps')      # axis steps per mm
        steps_y = self.get_parameter('y_steps')      # axis steps per mm
        steps_z = self.get_parameter('z_steps')      # axis steps per mm

        self.get_logger().warning('  machine_id: ' + str(self.machine_id))
        self.get_logger().warning('  port:       ' + str(port.get_parameter_value().string_value))
        self.get_logger().warning('  baudrate:   ' + str(baud.get_parameter_value().integer_value))

        # timings, overridable from the config yaml
        self.STATUS_PERIOD = 1.0 / max(
            0.1, self.get_parameter('status_rate').get_parameter_value().double_value)
        self.MOTION_TIMEOUT = self.get_parameter(
            'motion_timeout').get_parameter_value().double_value

        self.get_logger().info('Initializing GRBL Device')
        self.machine = grbl(self)
        self.machine.BOOT_DELAY = self.get_parameter(
            'boot_delay').get_parameter_value().double_value
        self.machine.RESPONSE_TIMEOUT = self.get_parameter(
            'response_timeout').get_parameter_value().double_value
        self.machine.HOMING_TIMEOUT = self.get_parameter(
            'homing_timeout').get_parameter_value().double_value
        self.get_logger().info('Starting up GRBL Device...')
        self.machine.startup(self.machine_id,
                             port.get_parameter_value().string_value,
                             baud.get_parameter_value().integer_value,
                             acc.get_parameter_value().integer_value,
                             max_x.get_parameter_value().integer_value,
                             max_y.get_parameter_value().integer_value,
                             max_z.get_parameter_value().integer_value,
                             default_speed.get_parameter_value().integer_value,
                             speed_x.get_parameter_value().integer_value,
                             speed_y.get_parameter_value().integer_value,
                             speed_z.get_parameter_value().integer_value,
                             steps_x.get_parameter_value().integer_value,
                             steps_y.get_parameter_value().integer_value,
                             steps_z.get_parameter_value().integer_value)
        if(self.machine.s):
            self.machine.getStatus()
            self.machine.getSettings()
        else:
            self.get_logger().warn('Could not detect GRBL device '
                                   'on serial port ' + self.machine.port)
            self.get_logger().warn('Are you sure the GRBL device '
                                   'is connected and powered on?')
            self.get_logger().warn(
                '[ TIP ] Change the serial port and machine ID parameters')
            self.get_logger().warn(
                '[ TIP ] in the `grbl_ros/config` yaml file and use it at run-time:')
            self.get_logger().warn(
                '[ TIP ]   ros2 run grbl_ros grbl_node '
                '--ros-args --params-file <path/to/config>.yaml')
            # TODO(evanflynn): set this to a different color so it stands out?
            self.get_logger().info('Node running in `debug` mode')
            self.get_logger().info('GRBL device operation may not function as expected')
            self.get_logger().info(
                'In `debug` mode no serial traffic happens: every gcode goal is '
                'accepted and echoed back, so the tray will not move')
            self.machine.mode = self.machine.MODE.DEBUG

        # Poll the machine for its status so position is published continuously.
        # Without this, `?` is only ever sent from inside a gcode goal, so
        # machine_position goes stale the moment the machine is idle.
        if(self.machine.mode == self.machine.MODE.NORMAL):
            self.status_timer_ = self.create_timer(
                self.STATUS_PERIOD,
                self.statusCallback,
                callback_group=self.callback_group)
            self.get_logger().info(
                'Publishing ' + self.machine_id + '/machine_position at ' +
                str(round(1.0 / self.STATUS_PERIOD)) + ' Hz')

    def poseCallback(self, request, response):
        self.machine.moveTo(request.position.x,
                            request.position.y,
                            request.position.z,
                            blockUntilComplete=True)
        return response

    def gcodeCallback(self, goal_handle):
        """
        Send GCODE ROS2 action callback.

        This is the callback called each time the ROS2 send_gcode_cmd action is called.

        """
        result = SendGcodeCmd.Result()
        cmd = str(goal_handle.request.command)
        status = self.machine.send(cmd)
        if(not status):
            # send() always returns a string, but never let a None slip through
            # into the string matching below and abort the goal with a traceback
            status = 'error:no response'
        if(status.find('error') > -1 or status.startswith('ALARM:')):
            # grbl device returned an error or dropped into alarm
            self.get_logger().error(
                'Command [ ' + cmd + ' ] rejected: ' + str(self.machine.decodeStatus(status)))
            goal_handle.abort()
            result.success = False
        elif(cmd.strip() in self.machine.REALTIME_CHARS):
            # ? ! ~ and soft reset act at once and queue no motion to wait for.
            # (Waiting below after a '!' would see the Hold it just caused.)
            goal_handle.succeed()
            result.success = True
        elif(status.find('ok') > -1):
            # grbl device accepted the command
            # 'ok' only means it was parsed and queued, so wait out the motion
            self.machine.send(str('?'))
            if(self.machine.state.name.upper() == self.machine.STATE.RUN.name):
                # machine still running command
                # wait until machine is idle
                status_msg = SendGcodeCmd.Feedback()
                deadline = time.monotonic() + self.MOTION_TIMEOUT
                while self.machine.state.name.upper() == self.machine.STATE.RUN.name:
                    if(goal_handle.is_cancel_requested):
                        self.get_logger().warn(
                            'Cancel requested during [ ' + cmd + ' ], feed holding')
                        self.machine.send('!')
                        goal_handle.canceled()
                        result.success = False
                        return result
                    if(time.monotonic() > deadline):
                        self.get_logger().error(
                            'Command [ ' + cmd + ' ] still running after ' +
                            str(self.MOTION_TIMEOUT) + 's, giving up')
                        goal_handle.abort()
                        result.success = False
                        return result
                    # poll status, publish position
                    time.sleep(0.01)
                    self.machine.send(str('?'))
                    status_msg.status = 'Running ' + cmd
                    goal_handle.publish_feedback(status_msg)
            end_state = self.machine.state.name.upper()
            if(end_state in (self.machine.STATE.HOLD.name, self.machine.STATE.ALARM.name)):
                # The motion did not run to its end: a feed hold ('!') is waiting
                # for a cycle start ('~'), or a limit switch / driver alarm stopped it.
                self.get_logger().error(
                    'Command [ ' + cmd + ' ] did not complete, machine is in ' + end_state +
                    (" (send '~' to resume)" if end_state == self.machine.STATE.HOLD.name
                     else ' (home with $H)'))
                goal_handle.abort()
                result.success = False
                return result
            goal_handle.succeed()
            result.success = True
        else:
            # grbl device returned something we do not recognise as terminal.
            # abort explicitly: returning without setting the goal state makes
            # rclpy log 'Goal state not set, assuming aborted' with no clue why.
            self.get_logger().warn(
                'Unrecognised response to [ ' + cmd + ' ]: "' + str(status) + '"')
            goal_handle.abort()
            result.success = False
        return result

    def statusCallback(self):
        """
        Poll the machine for its status on a timer.

        `?` is answered with a status report, which parse_status turns into the
        machine_position / state publications. Without this the position is only
        ever refreshed while a gcode goal happens to be running.
        """
        if(self.machine.mode != self.machine.MODE.NORMAL or not self.machine.s):
            return
        # A command is waiting for its reply ($H keeps the lock for the whole cycle).
        # A poll blocked here would hold an executor thread, and five of them per
        # second take them all: the feed hold or Ctrl-X of a STOP then waits too.
        if(not self.machine._serial_lock.acquire(blocking=False)):
            return
        try:
            self.machine.send('?')
        except Exception as err:  # noqa: BLE001 - a timer must never die
            self.get_logger().error('Status poll failed: ' + str(err))
        finally:
            self.machine._serial_lock.release()

    def streamCallback(self, goal_handle):
        """
        Send GCODE file ROS2 action callback.

        This is the callback called each time the ROS2 send_gcode_file action is called
        and calls the send_gcode_cmd action for each line in the given file.

        """
        result = SendGcodeFile.Result()
        # open file to read each line
        f = open(goal_handle.request.file_path, 'r')

        self.action_client_send_gcode_.wait_for_server()
        gcode_msg = SendGcodeCmd.Goal()

        file_length = len(open(goal_handle.request.file_path, 'r').read().split('\n'))
        line_num = 0

        for raw_line in f:
            self.action_done_event.clear()
            line = raw_line.strip()  # strip all EOL characters for consistency
            gcode_msg.command = line
            status_msg = SendGcodeFile.Feedback()
            # arm the event before sending: it is only ever set, so leaving it
            # set from the previous line made every later wait() return at once
            # and the file streamed without waiting for anything
            self.action_done_event.clear()
            # send gcode line to action server
            send_goal_future = self.action_client_send_gcode_.send_goal_async(
                    gcode_msg, feedback_callback=self.file_feedback)
            send_goal_future.add_done_callback(self.line_response_callback)
            # wait for send gcode action to be done
            if not self.action_done_event.wait(timeout=self.MOTION_TIMEOUT):
                self.get_logger().error(
                    'Timed out waiting for line ' + str(line_num) + ' [ ' +
                    str(line) + ' ], aborting file')
                goal_handle.abort()
                result.success = False
                f.close()
                return result

            status_msg = SendGcodeFile.Feedback()

            # dont send another line until its done running
            status_msg.status = '[ ' + str(line_num) + ' / ' + str(file_length) + \
                ' ] Running ' + str(line)
            goal_handle.publish_feedback(status_msg)
            line_num += 1

        goal_handle.succeed()
        result.success = True
        return result

    def file_feedback(self, feedback):
        """
        Feedback function during the send_gcode_file ROS2 aciton.

        This feedback callback can be called during the send_gcode_file in order to provide
        feedback to the user as the ROS2 action is executed.

        """
        # self.get_logger().info('received feedback')
        return

    def line_response_callback(self, future):
        goal_handle = future.result()
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.action_done_event.set()

    def stopCallback(self, request, response):
        """
        Switch the stepper drivers off ('s', M18) or on ('f', M17).

        success is true only if the controller answered 'ok'. Firmware without
        M17 / M18 (standard GRBL 1.1) answers 'error:20'. Not a way to stop a
        move: send '!' as a goal for that.
        """
        response.success = False
        actions = {'s': self.machine.disableSteppers, 'f': self.machine.enableSteppers}
        if request.machine_id not in ('', self.machine_id):
            self.get_logger().warn(
                "Stop request for machine '" + request.machine_id + "' ignored")
        elif request.command not in actions:
            self.get_logger().warn(
                "Unknown stop request '" + request.command + "', expected 's' or 'f'")
        # $H keeps the port for the whole homing cycle: refuse rather than switch
        # the motors long after the request.
        elif not self.machine._serial_lock.acquire(timeout=self.machine.RESPONSE_TIMEOUT):
            self.get_logger().warn('Stop request refused: the controller is busy')
        else:
            try:
                status = str(actions[request.command]())
            finally:
                self.machine._serial_lock.release()
            response.success = status.startswith('ok')
            self.get_logger().info(
                "Stop request '" + request.command + "': " + self.machine.decodeStatus(status))
        return response


def main(args=None):
    rclpy.init(args=args)
    node = grbl_node()
    # More than the 4 of a Pi 4: goals waiting behind a homing cycle each hold a thread,
    # and a STOP must still find one.
    executor = MultiThreadedExecutor(num_threads=8)
    rclpy.spin(node, executor)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
