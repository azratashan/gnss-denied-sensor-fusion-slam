#!/usr/bin/env python3
"""Gazebo'yu sola, RViz'i sağa yerleştirir (ana sistemde çalışır, X11 + Wnck).

Alan, üst çubuk ve dock dışındaki çalışma alanıdır; 16:9 oranına indirilir ki
ekran kaydı 1080p'ye bozulmadan ölçeklensin. Son satırda "x y genişlik yükseklik"
olarak yazdırılır.

--record: Gazebo'nun sol panelini de kapatır. Bunun ayarı olmadığı için panel ile
görüntü arasındaki ayırıcı fareyle sürükleniyormuş gibi sola çekilir (XTest);
o sırada fareye dokunmayın.
"""

import ctypes
import sys
import time

import gi
gi.require_version('Gdk', '3.0')
gi.require_version('Gtk', '3.0')
gi.require_version('Wnck', '3.0')
from gi.repository import Gdk, Gtk, Wnck  # noqa: E402

GAZEBO_SHARE = 0.4
SPLITTER_X = 265  # panel ayırıcısının pencere içindeki yeri (piksel)
TIMEOUT = 90


def drag(x0, x1, y):
    """Fareyi (x0, y)'den (x1, y)'ye sol tuş basılı sürükler."""
    x11, xtst = ctypes.CDLL('libX11.so.6'), ctypes.CDLL('libXtst.so.6')
    x11.XOpenDisplay.restype = ctypes.c_void_p
    display = ctypes.c_void_p(x11.XOpenDisplay(None))

    def move(x):
        xtst.XTestFakeMotionEvent(display, -1, int(x), int(y), ctypes.c_ulong(0))
        x11.XSync(display, 0)
        time.sleep(.05)

    def button(down):
        xtst.XTestFakeButtonEvent(display, 1, down, ctypes.c_ulong(0))
        x11.XSync(display, 0)
        time.sleep(.2)

    move(x0)
    button(1)
    for i in range(1, 11):
        move(x0+(x1-x0)*i/10)
    button(0)
    x11.XCloseDisplay(display)


def main():
    Gtk.init([])
    screen = Wnck.Screen.get_default()
    area = Gdk.Display.get_default().get_primary_monitor().get_workarea()
    width = min(area.width, area.height*16//9) // 2*2
    height = width*9//16 // 2*2
    split = int(width*GAZEBO_SHARE)
    slots = {'gazebo': (area.x, split), 'rviz': (area.x+split, width-split)}

    deadline = time.monotonic()+TIMEOUT
    found = {}
    while len(found) < len(slots):
        if time.monotonic() > deadline:
            print('Pencere bulunamadı: ' + ', '.join(set(slots)-set(found)), file=sys.stderr)
            return 1
        time.sleep(.5)
        while Gtk.events_pending():
            Gtk.main_iteration()
        screen.force_update()
        for window in screen.get_windows():
            group = (window.get_class_group_name() or '').lower()
            for key, names in [('gazebo', ('gazebo', 'gzclient')), ('rviz', ('rviz', 'rviz2'))]:
                if group in names and window.get_window_type() == Wnck.WindowType.NORMAL:
                    found[key] = window
    time.sleep(3)  # uygulamalar açılırken kendi boyutlarını yeniden uygulayabiliyor
    mask = (Wnck.WindowMoveResizeMask.X | Wnck.WindowMoveResizeMask.Y
            | Wnck.WindowMoveResizeMask.WIDTH | Wnck.WindowMoveResizeMask.HEIGHT)
    for key, (x, w) in slots.items():
        window = found[key]
        window.unmaximize()
        window.set_geometry(Wnck.WindowGravity.STATIC, mask, x, area.y, w, height)
        window.activate(Gtk.get_current_event_time() or int(time.time()) & 0x7fffffff)
    while Gtk.events_pending():
        Gtk.main_iteration()
    Gdk.Display.get_default().sync()
    if '--record' in sys.argv[1:]:
        time.sleep(1)
        drag(area.x+SPLITTER_X, area.x+2, area.y+height//2)
    print(area.x, area.y, width, height)
    return 0


if __name__ == '__main__':
    sys.exit(main())
