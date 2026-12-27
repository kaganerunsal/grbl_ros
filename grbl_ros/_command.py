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
"""
Functions to command the GRBL device.

The grbl device command functions
"""

import time

from geometry_msgs.msg import Pose
from geometry_msgs.msg import TransformStamped

from grbl_msgs.msg import State

import serial


class command(object):
    """Command class to hold all command functions for the grbl device class."""

    # Opening the port toggles DTR, which resets the Arduino. GRBL then needs
    # a moment to boot before it prints its banner and starts listening.
    BOOT_DELAY = 2.0
    # Per-readline timeout. Without this pyserial blocks forever on a missing
    # response and stalls every caller of send().
    SERIAL_TIMEOUT = 2.0
    # Upper bound for a command to produce its terminal 'ok' / 'error:'.
    # GRBL acknowledges a motion line as soon as it is parsed and queued, not
    # when the motion finishes, so this only needs to cover parsing.
    RESPONSE_TIMEOUT = 5.0
    # $H is the exception: it does not answer until the homing cycle completes.
    HOMING_TIMEOUT = 120.0
    # After an 'ALARM:N' raised by the command itself (a $H that fails), how long
    # to keep reading for the terminal response that follows it.
    ALARM_SETTLE = 1.0
    # GRBL 1.1 real-time characters. These are single bytes with no terminator;
    # the firmware picks them out of the serial stream in its RX ISR (serial.c)
    # so they never reach the line parser and never produce an 'ok'.
    REALTIME_CHARS = ('?', '!', '~', '\x18')
    # Feed hold and soft reset are how a move or a homing cycle is stopped. They
    # are written at once, ahead of whatever holds the serial lock: $H keeps it
    # until the homing cycle ends.
    URGENT_CHARS = ('!', '\x18')

    def startup(self, machine_id, port, baud, acc, maxx, maxy, maxz,
                spdf, spdx, spdy, spdz, stepsx, stepsy, stepsz):
        """
        Startup the GRBL machine with the specified parameters.

        Args:
        ----
            self (obj): the grbl object
            machine_id (str): the name of the machine
            port (str): the serial port that connects to the grbl device
            baud (int): the baud rate to use for serial communication with the grbl device
            acc (int): the grbl device axis acceleration (mm/s^2)
            maxx (int): workable travel of the grbl device for its x axis (mm)
            maxy (int): workable travel of the grbl device for its y axis (mm)
            maxz (int): workable travel of the grbl device for tts z axis (mm)
            spdf (int): default speed of the grbl device (mm/min)
            spdx (int): maximum speed for x axis (mm/min)
            spdy (int): maximum speed for y axis (mm/min)
            spdz (int): maximum speed for z axis (mm/min)
            stepsx (int): number of steps per mm for x axis (steps)
            stepsy (int): number of steps per mm for y axis (steps)
            stepsz (int): number of steps per mm for z axis (steps)

        """
        # initiate all CNC parameters read from .launch file
        self.machine_id = machine_id
        self.baudrate = baud
        self.port = port
        self.acceleration = acc
        self.x_max = maxx
        self.y_max = maxy
        self.z_max = maxz
        self.defaultSpeed = spdf
        self.x_max_speed = spdx
        self.y_max_speed = spdy
        self.z_max_speed = spdz
        self.x_steps_mm = stepsx
        self.y_steps_mm = stepsy
        self.z_steps_mm = stepsz
        self.limits = [self.x_max, self.y_max, self.z_max]
        # initiates the serial port
        try:
            self.node.get_logger().info(
                'Opening GRBL serial port ' + str(self.port) +
                ' at ' + str(self.baudrate) + ' baud')
            # exclusive=True takes a lock on the tty so a stray screen session or
            # Arduino serial monitor cannot interleave reads with us
            self.s = serial.Serial(port=self.port,
                                   baudrate=self.baudrate,
                                   timeout=self.SERIAL_TIMEOUT,
                                   write_timeout=self.SERIAL_TIMEOUT,
                                   exclusive=True)
            # opening the port reset the board, so wait for GRBL to come back up
            # and drop its banner, otherwise it becomes the reply to our first command
            time.sleep(self.BOOT_DELAY)
            self.s.reset_input_buffer()
            self.node.get_logger().info(
                'GRBL device ready on ' + str(self.port))
            # set movement to Absolute coordinates
            self.ensureMovementMode(True)
            # try to get current position
            self.send('?')
            # NOTE: homing is driven by docking_control's state machine at
            # startup, not here, so that a failed home is visible to the
            # operator instead of silently swallowed during construction.
        except serial.serialutil.SerialException as err:
            self.node.get_logger().error(
                'Could not open GRBL device on ' + str(self.port) + ': ' + str(err))
            self.node.get_logger().error(
                'Check the device is connected and powered on, that the udev '
                'symlink exists, and that no other process holds the port '
                '(sudo fuser -v ' + str(self.port) + ')')
            return

    def shutdown(self):
        """Shutdown the GRBL machine."""
        # TODO(flynneva): probably should do some more serious shutdown logic here
        # close the serial connection
        self.s.close()

    def send(self, gcode, timeout=None):
        """
        Send some specified GCODE to the GRBL machine.

        Args:
        ----
            gcode (str): GCODE string to send
            timeout (float): seconds to wait for the terminal response.
                Defaults to RESPONSE_TIMEOUT, or HOMING_TIMEOUT for $H.

        Return:
        ------
            str: terminal response of the GRBL device ('ok', 'error:N', or a
                status report for '?')

        """
        # TODO(evanflynn): need to add some input checking to make sure its valid GCODE
        if(len(gcode) == 0):
            return 'MISSING_GCODE'
        if(self.mode == self.MODE.DEBUG):
            # in debug mode just return the GCODE that was input
            return 'Sent: ' + gcode
        if(self.mode != self.MODE.NORMAL):
            return 'UNDEFINED GRBL MODE'
        if(self.s is None):
            return 'error:no serial connection'

        cmd = gcode.strip()
        if(cmd in self.URGENT_CHARS):
            return self._send_urgent(cmd)
        reset_count = self._reset_count
        # one response per command only holds if nobody interleaves with us
        with self._serial_lock:
            if(cmd != '?' and reset_count != self._reset_count):
                # A Ctrl-X came while this line waited for the port (behind a homing
                # cycle). It clears everything queued: a $H still waiting here would
                # otherwise start right after the operator's STOP.
                return 'error:reset'
            try:
                if(cmd in self.REALTIME_CHARS):
                    return self._send_realtime(cmd)
                return self._send_line(cmd, timeout)
            except serial.serialutil.SerialException as err:
                self.node.get_logger().error(
                    'Serial error while sending [ ' + str(cmd) + ' ]: ' + str(err))
                return 'error:serial'

    def _send_urgent(self, cmd):
        """
        Send a feed hold or a soft reset without waiting for the serial lock.

        Neither is answered, so the single byte cannot be taken for part of
        another command's exchange. A thread waiting for a reply at that moment
        (a homing cycle, up to HOMING_TIMEOUT) gets the alarm the reset raises,
        or times out.
        """
        if(cmd == '\x18'):
            self._reset_count += 1
        try:
            self.s.write(str.encode(cmd))
        except serial.serialutil.SerialException as err:
            self.node.get_logger().error(
                'Serial error while sending [ ' + repr(cmd) + ' ]: ' + str(err))
            return 'error:serial'
        if(cmd == '\x18'):
            # soft reset reboots the firmware, so wait it out and drop the banner
            with self._serial_lock:
                time.sleep(self.BOOT_DELAY)
                try:
                    self.s.reset_input_buffer()
                except serial.serialutil.SerialException:
                    return 'error:serial'
        return 'ok'

    def _send_realtime(self, cmd):
        """
        Send a GRBL real-time command byte.

        Real-time characters carry no line terminator. GRBL's RX interrupt
        pulls them straight out of the stream, so they never reach the line
        parser and never produce an 'ok'. Appending a newline (as this used to)
        queues an empty line, which GRBL answers with a spurious 'ok' that
        every following command then reads as its own response.
        """
        self.s.write(str.encode(cmd))
        if(cmd != '?'):
            # ~ (cycle start) produces no output at all
            return 'ok'
        # ? is answered with a single status report line
        deadline = time.monotonic() + self.SERIAL_TIMEOUT
        while(time.monotonic() < deadline):
            line = self.s.readline().decode('utf-8', errors='replace').strip()
            if(len(line) == 0):
                continue
            self.handle_responses([line], cmd)
            if(line.startswith('<')):
                return line
        self.node.get_logger().warn(
            'Timed out waiting for a status report from the GRBL device')
        return 'error:timeout'

    def _send_line(self, cmd, timeout=None):
        """
        Send a line of GCODE and read until GRBL's terminal response.

        GRBL answers every accepted line with exactly one 'ok' or 'error:N'
        (see report_status_message in the firmware's report.c). Anything it
        emits in between -- status reports, [MSG:..] notices, alarms -- is
        informational, so it is handled as it arrives and the read continues.
        This is what keeps the response stream in sync with the commands.
        """
        if(timeout is None):
            # $H does not answer until the whole homing cycle has finished
            timeout = self.HOMING_TIMEOUT if cmd.startswith('$H') else self.RESPONSE_TIMEOUT
        # Lines the controller sent on its own since the last exchange (an alarm
        # from a limit switch, its [MSG:..], a banner). Read here they are logged
        # as what they are; left in the buffer, the first of them would be taken
        # for the reply to this command.
        while(self.s.in_waiting):
            line = self.s.readline().decode('utf-8', errors='replace').strip()
            if(len(line) > 0):
                self.handle_responses([line], cmd)
        self.s.write(str.encode(cmd + '\n'))
        homing = cmd.startswith('$H')
        if(homing):
            self._publish_homing()
        deadline = time.monotonic() + timeout
        alarm = None
        while(time.monotonic() < deadline):
            line = self.s.readline().decode('utf-8', errors='replace').strip()
            if(len(line) == 0):
                if(homing):
                    self._publish_homing()
                # GRBL frames with \r\n and its banner opens with a blank line
                if(alarm is not None):
                    break
                continue
            self.handle_responses([line], cmd)
            if(line.startswith('ok') or line.startswith('error:')):
                # an alarm raised by this command is the answer the caller needs
                return alarm if alarm is not None else line
            if(line.lower().startswith('grbl') or line.endswith('to unlock]')):
                # Boot banner: the controller has restarted and will never answer this
                # command. Waiting on, $H would report HOME for HOMING_TIMEOUT.
                return alarm if alarm is not None else 'error:reset'
            if(line.startswith('ALARM:') and alarm is None):
                # The command put the controller in alarm (a $H that cannot find
                # the switch). Its terminal response still follows: 'ok' on GRBL,
                # 'error:9' on grblX. Returning now left that line in the buffer
                # as the reply to the next command, so read it first.
                alarm = line
                deadline = min(deadline, time.monotonic() + self.ALARM_SETTLE)
        if(alarm is not None):
            return alarm
        self.node.get_logger().error(
            'Timed out after ' + str(timeout) + 's waiting for a response to [ ' +
            str(cmd) + ' ]')
        return 'error:timeout'

    def _publish_homing(self):
        """
        Report the HOME state while $H is waiting for its reply.

        The status poll cannot run during a homing cycle (this thread holds the
        serial lock), so without this the state topic goes silent and a
        subscriber cannot tell homing from a controller that is gone. Called at
        every read timeout: once per SERIAL_TIMEOUT.
        """
        self.node.pub_state_.publish(self.handle_state('Home'))

    def handle_responses(self, responses, cmd):
        # iterate over each response line
        for line in responses:
            if(len(line) == 0):
                continue
            if(line.startswith('<')):
                # grbl status report
                self.parse_status(line)
            elif(line.startswith('error:') or line.startswith('ALARM:')):
                self.node.get_logger().error(
                    '[ ' + str(cmd) + ' ] ' + str(self.decodeStatus(line)))
            elif(line.find('ok') == -1):
                self.node.get_logger().info('[ ' + str(cmd) + ' ] ' + str(line))

    def parse_status(self, status):
        try:
            # seperate fields using pipe delimeter |
            fields = status.split('|')
            # clean first and last field of '<>'
            fields[0] = fields[0][1:]
            last_field = len(fields) - 1
            fields[last_field] = fields[last_field][:-1]
            # for f in fields:
            #    self.node.get_logger().info(str(f))
            # followed grbl message construction docs
            # https://github.com/gnea/grbl/wiki/Grbl-v1.1-Interface#grbl-response-messages
            # The first (Machine State) and second (Current Position) data fields
            # are always included in every report.
            # handle machine state
            state_msg = self.handle_state(fields[0])
            # parse current position
            self.handle_current_pose(fields[1])
            # publish status
            self.node.pub_state_.publish(state_msg)
        except IndexError:
            self.node.get_logger().warn(
                'Received status from machine does not have required fields')
            self.node.get_logger().warn(
                'Status should always include machine state and current position')
            self.node.get_logger().warn('Received: ' + str(status))

    def handle_current_pose(self, pose):
        transforms = []
        machine_tf = TransformStamped()
        machine_tf.header.frame_id = 'base_link'
        machine_tf.header.stamp = self.node.get_clock().now().to_msg()
        machine_tf.child_frame_id = self.machine_id + '_machine'
        machine_pose = Pose()

        # parse coordinates from current position
        coords = pose.split(':')[1].split(',')
        x = float(coords[0]) / 1000.0
        y = float(coords[1]) / 1000.0
        z = float(coords[2]) / 1000.0

        machine_tf.transform.translation.x = x
        machine_tf.transform.translation.y = y
        machine_tf.transform.translation.z = z

        machine_pose.position.x = x
        machine_pose.position.y = y
        machine_pose.position.z = z

        transforms.append(machine_tf)
        self.node.pub_mpos_.publish(machine_pose)
        self.node.pub_tf_.sendTransform(transforms)
        return

    def handle_state(self, state):
        state_msg = State()
        state_msg.header.stamp = self.node.get_clock().now().to_msg()
        state_msg.header.frame_id = self.machine_id
        # GRBL 1.1 reports 'Hold:0' / 'Hold:1' and 'Door:0'..'Door:3'. Compared
        # whole, those matched nothing below and left self.state at its previous
        # value, so a feed hold during a move still read as RUN.
        state = state.split(':')[0]
        # TODO(flynneva): should probably be a switch/case?
        if(state.upper() == self.STATE.IDLE.name):
            state_msg.state = self.STATE.IDLE
            state_msg.state_name = self.STATE.IDLE.name
            self.state = self.STATE.IDLE
        elif(state.upper() == self.STATE.RUN.name):
            state_msg.state = self.STATE.RUN
            state_msg.state_name = self.STATE.RUN.name
            self.state = self.STATE.RUN
        elif(state.upper() == self.STATE.ALARM.name):
            state_msg.state = self.STATE.ALARM
            state_msg.state_name = self.STATE.ALARM.name
            self.state = self.STATE.ALARM
        elif(state.upper() == self.STATE.JOG.name):
            state_msg.state = self.STATE.JOG
            state_msg.state_name = self.STATE.JOG.name
            self.state = self.STATE.JOG
        elif(state.upper() == self.STATE.HOLD.name):
            state_msg.state = self.STATE.HOLD
            state_msg.state_name = self.STATE.HOLD.name
            self.state = self.STATE.HOLD
        elif(state.upper() == self.STATE.DOOR.name):
            state_msg.state = self.STATE.DOOR
            state_msg.state_name = self.STATE.DOOR.name
            self.state = self.STATE.DOOR
        elif(state.upper() == self.STATE.CHECK.name):
            state_msg.state = self.STATE.CHECK
            state_msg.state_name = self.STATE.CHECK.name
            self.state = self.STATE.CHECK
        elif(state.upper() == self.STATE.HOME.name):
            state_msg.state = self.STATE.HOME
            state_msg.state_name = self.STATE.HOME.name
            self.state = self.STATE.HOME
        elif(state.upper() == self.STATE.SLEEP.name):
            state_msg.state = self.STATE.SLEEP
            state_msg.state_name = self.STATE.SLEEP.name
            self.state = self.STATE.SLEEP
        return state_msg

    def stream(self, fpath):
        """
        Send an entire file of GCODE commands to the GRBL machine.

        Args:
        ----
            fpath (str): filepath to GCODE (.nc, .gcode) file to send

        Return:
        ------
            str: status of sending the file

        """
        f = open(fpath, 'r')
        for raw_line in f:
            line = raw_line.strip()  # strip all EOL characters for consistency
            status = self.send(line)
            if(self.mode == self.MODE.DEBUG):
                print('    ' + status)
        return 'ok'
