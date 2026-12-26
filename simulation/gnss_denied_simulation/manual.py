"""Hold-to-drive keyboard window for Gazebo. No system-wide key hooks."""

import signal
import time
import tkinter as tk

import rclpy
from geometry_msgs.msg import Twist

KEYS = {'w': 'up', 's': 'down', 'a': 'left', 'd': 'right',
        'up': 'up', 'down': 'down', 'left': 'left', 'right': 'right'}


def ramp(current, target, step):
    return current + min(step, max(-step, target-current))


class Keyboard:
    def __init__(self, node, root):
        self.node, self.root = node, root
        speed = node.declare_parameter('speed', .18).value
        self.turn = node.declare_parameter('turn_speed', .9).value
        if not .01 <= speed <= .26 or not .1 <= self.turn <= 1.82:
            raise ValueError('speed 0.01–0.26 m/s, turn_speed 0.1–1.82 rad/s')
        self.pub = node.create_publisher(Twist, '/cmd_vel', 1)
        self.speed = tk.DoubleVar(root, speed)
        self.held = set()
        self.pending = {}
        self.blocked = set()
        self.running = True
        self.linear = self.angular = 0.
        self.last = time.monotonic()
        root.title('AMR-01  •  Manuel sürüş')
        root.configure(bg='#252B33', padx=18, pady=12)
        root.resizable(False, False)
        self.status = tk.StringVar(root, 'Sürüş için bu pencereye tıklayın')
        for text in ('W / ↑   İleri      S / ↓   Geri', 'A / ←   Sol       D / →   Sağ'):
            tk.Label(root, text=text, font=('DejaVu Sans', 11), bg='#252B33',
                     fg='white').pack(pady=2)
        tk.Scale(root, variable=self.speed, from_=.01, to=.26, resolution=.01,
                 label='Hız sınırı (m/s)', orient='horizontal', length=278,
                 bg='#252B33', troughcolor='#008C95', fg='white',
                 highlightthickness=0).pack(pady=6)
        tk.Label(root, textvariable=self.status, bg='#252B33', fg='#75E6DE').pack()
        tk.Button(root, text='DUR   •   BOŞLUK', command=self.stop, bg='#F5C518',
                  activebackground='#F5C518', takefocus=False).pack(fill='x', pady=7)
        root.bind('<KeyPress>', self.press)
        root.bind('<KeyRelease>', self.release)
        root.bind('<FocusOut>', lambda event: self.stop())
        root.protocol('WM_DELETE_WINDOW', self.close)

    def press(self, event):
        key = event.keysym.lower()
        if key in self.pending:
            self.root.after_cancel(self.pending.pop(key))
        if key == 'space':
            self.stop()
            self.held.add(key)
        elif key in KEYS and key not in self.blocked and 'space' not in self.held:
            self.held.add(key)
        return 'break'

    def release(self, event):
        # X11 can pair a synthetic release with an immediate repeat press.
        key = event.keysym.lower()

        def clear():
            self.held.discard(key)
            self.blocked.discard(key)
            self.pending.pop(key, None)

        if key not in self.pending:
            self.pending[key] = self.root.after(30, clear)
        return 'break'

    def publish(self):
        msg = Twist()
        msg.linear.x, msg.angular.z = self.linear, self.angular
        self.pub.publish(msg)

    def stop(self):
        self.blocked.update(self.held.intersection(KEYS))
        self.held.clear()
        self.linear = self.angular = 0.
        self.publish()

    def close(self):
        self.stop()
        self.running = False

    def tick(self):
        now = time.monotonic()
        dt, self.last = now-self.last, now
        if self.node.count_publishers('/cmd_vel') > 1:
            self.close()
            raise RuntimeError('Başka bir /cmd_vel yayıncısı var')
        if dt > .2 or not self.root.focus_displayof() or not self.node.count_subscribers('/cmd_vel'):
            self.stop()
        keys = {KEYS[k] for k in self.held if k in KEYS}
        forward = ('up' in keys) - ('down' in keys)
        left = ('left' in keys) - ('right' in keys)
        linear = ramp(self.linear, forward*self.speed.get(), dt*(.52 if forward else .95))
        angular = ramp(self.angular, left*self.turn, dt*(1.9 if left else 3.6))
        # Bound the largest wheel-speed step, including simultaneous steering.
        delta = abs(linear-self.linear) + .1435*abs(angular-self.angular)
        fraction = min(1., .95*min(dt, .05)/max(delta, 1e-9))
        self.linear += fraction*(linear-self.linear)
        self.angular += fraction*(angular-self.angular)
        self.publish()
        self.status.set('%+.2f m/s       %+.2f rad/s' % (self.linear, self.angular))


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('manual_drive')
    root = tk.Tk()
    keyboard = None
    try:
        keyboard = Keyboard(node, root)
        signal.signal(signal.SIGINT, signal.default_int_handler)
        deadline = time.monotonic()
        while keyboard.running and rclpy.ok():
            root.update()
            if keyboard.running:
                keyboard.tick()
                rclpy.spin_once(node, timeout_sec=0.)
                deadline = max(deadline+.025, time.monotonic())
                time.sleep(max(0., deadline-time.monotonic()))
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        if keyboard and rclpy.ok():
            for _ in range(3):
                keyboard.stop()
                time.sleep(.04)
        root.destroy()
        node.destroy_node()
        rclpy.shutdown()
