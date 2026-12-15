#!/usr/bin/env python3
"""Gentle keyboard drive for mapping. Works over plain ssh, no window needed.

    python3 ~/vn_teleop.py          (inside the container zsh, ROS sourced)

  w  go forward          s  go backward        x or SPACE  stop      q  quit
  a  steer left 20 deg   d  steer right 20 deg  c  wheels straight
  A  full left 28 deg    D  full right 28 deg
  1  slow 0.10 m/s       2  normal 0.15 m/s     3  fast 0.20 m/s

HOLD a key to drive. The robot moves only while keys keep coming in.
  Hold w: it drives. Let go: it stops by itself after 0.6 s.
  One short tap on w: one short move, about 8 cm.
  While it drives, hold a, d or c to steer. Any drive key keeps it moving.
  Steering and the speed step stay set until you change them.
  Hold ONE key at a time. If the robot stops while a key is down, let go and press it again.
If the Wi-Fi drops, the Mac sleeps or the tab closes, no keys come in, so it stops.
Never paste into this tab. Many keys at once (a paste, or keys a frozen link kept) are dropped:
  the line then says PASTE IGNORED. Press the key again.
Caps Lock is fine for w s x c q. With Caps Lock on, a and d steer the full 28 deg.
If it stutters while you hold a key, the Mac repeats keys too slowly:
  System Settings, Keyboard: Key repeat rate Fast, Delay until repeat Short.
Use the Mac's Terminal app, not the terminal inside VS Code (there a held letter does not repeat).
The line at the bottom shows "robot listening: 1" when the drivers are up.
"""
import math
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

SPEEDS = {'1': 0.10, '2': 0.15, '3': 0.20}
GENTLE = 20.0        # deg
FULL = 28.0          # deg, the controller's limit
WHEELBASE = 0.145    # m, the number Hiwonder's controller uses
TINY = 1e-6          # Hiwonder's controller only moves the steering servo when angular.z != 0
HOLD_S = 0.6         # s without a drive key = stop. Longer than the Mac's wait before a held key repeats
PERIOD = 0.1         # s between commands while it moves
ZERO_S = 1.0         # s of zero commands after a stop, then nothing is sent until the next key
BURST = 3            # this many keys in one read can be a paste, or old keys that a frozen link kept
DRIVE_KEYS = ('w', 's', 'a', 'd', 'A', 'D', 'c', '1', '2', '3')
STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGQUIT, signal.SIGTSTP)

_signal = []         # signals that asked us to stop


def wz_for(v, steer_deg):
    """angular.z that makes Hiwonder's controller steer by steer_deg at speed v (never exactly 0)."""
    w = v * math.tan(math.radians(steer_deg)) / WHEELBASE
    return w if abs(w) > TINY else TINY


class Drive:
    """Keys in, speed and steering out. No ROS and no clock in here, so it can be tested offline."""

    def __init__(self, hold_s=HOLD_S):
        self.hold_s = hold_s
        self.v, self.speed, self.steer = 0.0, SPEEDS['2'], 0.0
        self.key_t = 0.0         # time of the last drive key
        self.zero_until = 0.0    # zero commands are sent until then
        self.quit = False
        self.caps = False        # an upper-case W S X C Q came in: Caps Lock is on
        self.auto = False        # the last stop was the dead-man, not a key
        self.ignored = False     # the last read was dropped as a paste or as old keys

    def keys(self, typed, now):
        """Everything one read gave. A person sends one key at a time, and a held key repeats the same key.
        Three or more different keys at once is a paste. Three or more keys while the robot stands is a paste
        or what a frozen link kept. Both stop the robot and are dropped: they must never start a move."""
        if len(typed) >= BURST and (len(set(typed)) >= BURST or self.v == 0.0):
            self.stop(now)
            self.ignored = True
            return
        for k in typed:
            self.key(k, now)

    def key(self, k, now):
        self.ignored = False
        if k in ('W', 'S', 'X', 'C', 'Q'):      # Caps Lock: same as lower case. A and D keep their own meaning
            self.caps, k = True, k.lower()
        elif k in ('w', 's', 'x', 'c', 'q', 'a', 'd'):
            self.caps = False
        if k in ('q', '\x03'):
            self.quit = True
        elif k in ('x', ' '):
            self.stop(now)
        elif k in DRIVE_KEYS:
            if k == 'w':
                self.v = self.speed
            elif k == 's':
                self.v = -self.speed
            elif k in SPEEDS:
                self.speed = SPEEDS[k]
                self.v = math.copysign(self.speed, self.v) if self.v != 0.0 else 0.0
            elif k == 'c':
                self.steer = 0.0
            else:
                self.steer = {'a': GENTLE, 'd': -GENTLE, 'A': FULL, 'D': -FULL}[k]
            self.key_t = now                    # the robot may move for hold_s more
            self.auto = False
        # any other key does nothing and does not keep the robot moving

    def stop(self, now, auto=False):
        self.v = 0.0
        self.zero_until = now + ZERO_S
        self.auto = auto

    def tick(self, now):
        """The dead-man: no drive key for hold_s = stop."""
        if self.v != 0.0 and now >= self.key_t + self.hold_s:
            self.stop(now, auto=True)

    def time_left(self, now):
        """Seconds until the dead-man stops the robot. None when it stands still."""
        return max(0.0, self.key_t + self.hold_s - now) if self.v != 0.0 else None

    def sending(self, now):
        """True while commands go out: while moving, and for ZERO_S after a stop."""
        return self.v != 0.0 or now < self.zero_until

    def note(self):
        if self.v != 0.0:
            return 'let go = stop'
        if self.ignored:
            return 'PASTE IGNORED'
        if self.caps:
            return 'CAPS LOCK on'
        return 'no key = stop' if self.auto else ''


class KeyFilter:
    """Bytes from the terminal -> keys. Arrow keys and other escape codes are dropped, not read as A or D."""

    def __init__(self):
        self.state = 0       # 0 normal, 1 after ESC, 2 inside an escape code
        self.esc_t = 0.0

    def feed(self, data, now):
        out = []
        for b in data:
            if self.state and now - self.esc_t > 0.05:
                self.state = 0                   # a lone ESC key, long ago: it must not eat the next key
            if self.state == 0:
                if b == 0x1b:
                    self.state, self.esc_t = 1, now
                else:
                    out.append(chr(b))
            elif self.state == 1:
                if b in (0x5b, 0x4f):            # ESC [ or ESC O starts an escape code
                    self.state = 2
                else:
                    self.state = 0
                    out.append(chr(b))
            elif 0x40 <= b <= 0x7e:              # the last byte of the code
                self.state = 0
        return out


def hold_from(argv):
    """--hold 0.8 sets the stop time in seconds. It is kept between 0.3 and 1.0."""
    hold = HOLD_S
    if '--hold' in argv:
        try:
            hold = float(argv[argv.index('--hold') + 1])
        except (IndexError, ValueError):
            pass
    return min(1.0, max(0.3, hold))


def read_bytes(fd, timeout):
    """What was typed since the last call (b'' = nothing). None = the terminal is gone."""
    try:
        if not select.select([fd], [], [], timeout)[0]:
            return b''
        return os.read(fd, 256) or None
    except OSError:
        return None


def say(text):
    """Status line. Skipped when the terminal cannot take it, so the loop never waits on a print."""
    try:
        if select.select([], [sys.stdout], [], 0)[1]:
            sys.stdout.write(text)
            sys.stdout.flush()
    except Exception:
        pass


def twist(v, steer):
    t = Twist()
    t.linear.x = float(v)
    t.angular.z = wz_for(v, steer)
    return t


def send_stop(pub):
    """Five zero commands. One that fails must not stop the next."""
    for _ in range(5):
        try:
            pub.publish(twist(0.0, 0.0))
        except Exception:
            pass
        time.sleep(0.02)


def init_ros():
    # keep rclpy's own Ctrl+C handling out: it would shut ROS down before the stop command is sent
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()


def status(drive, subs, mission=False):
    warn = '' if subs > 0 else '   <- NO DRIVERS: start ros2 launch slam slam.launch.py in another tab'
    if mission:
        warn += '  TAB 3 RUNS: stop it'     # its arbiter writes the wheels too, 20 times a second
    return ('\r speed %+.2f m/s (set %.2f)  steer %+3.0f deg  robot listening: %d  %s%s\x1b[K'
            % (drive.v, drive.speed, drive.steer, subs, drive.note(), warn))


def mission_runs(node):
    """True when our arbiter (TAB 3) is alive. It must be stopped before the keyboard drives."""
    try:
        return 'vn_arbiter' in node.get_node_names()
    except Exception:
        return False


def loop(pub, fd, is_tty, drive, node=None):
    keys = KeyFilter()
    last_cmd, last_pub, last_say = None, 0.0, 0.0
    mission, last_look = False, 0.0
    while rclpy.ok() and not drive.quit and not _signal:
        now = time.monotonic()
        left = drive.time_left(now)
        data = read_bytes(fd, PERIOD if left is None else min(PERIOD, left))
        now = time.monotonic()
        if data is None or (not data and not is_tty):
            break                               # the terminal is gone, or there never was one
        typed = keys.feed(data, now)
        drive.keys(typed, now)
        drive.tick(now)
        # the command goes out before anything is printed
        cmd = (drive.v, drive.steer)
        if drive.sending(now) and (cmd != last_cmd or now - last_pub >= PERIOD - 0.005):
            pub.publish(twist(*cmd))
            last_pub = now
        changed = cmd != last_cmd
        last_cmd = cmd
        if typed or changed or now - last_say >= 1.0:
            try:
                subs = pub.get_subscription_count()
            except Exception:
                subs = -1
            if now - last_look >= 1.0:          # after the command went out, and only once a second
                mission, last_look = mission_runs(node), now
            say(status(drive, subs, mission))
            last_say = now


def main(argv=None):
    hold = hold_from(sys.argv[1:] if argv is None else argv)
    print(__doc__)
    if hold != HOLD_S:
        print('Stop time set to %.1f s.\n' % hold)
    fd = sys.stdin.fileno()
    is_tty = os.isatty(fd)
    old = termios.tcgetattr(fd) if is_tty else None
    pub = None
    try:
        init_ros()
        node = Node('vn_teleop')
        pub = node.create_publisher(Twist, '/controller/cmd_vel', 1)
        # Ctrl+C, Ctrl+Z, Ctrl+\\, kill and a closed terminal all end in the stop below.
        # The handler only makes a note, so nothing can cut the stop short.
        for s in STOP_SIGNALS:
            signal.signal(s, lambda signum, frame: _signal.append(signum))
        if is_tty:
            tty.setcbreak(fd)
            mode = termios.tcgetattr(fd)
            mode[0] &= ~(termios.IXON | termios.IXOFF)      # Ctrl+S must not freeze the output
            termios.tcsetattr(fd, termios.TCSANOW, mode)
        loop(pub, fd, is_tty, Drive(hold), node)
    except KeyboardInterrupt:
        pass
    finally:
        if pub is not None:
            send_stop(pub)                      # first of all, and before ROS is shut down
        if old is not None:
            try:
                termios.tcsetattr(fd, termios.TCSANOW, old)
            except Exception:
                pass
        say('\nstopped\n')
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
