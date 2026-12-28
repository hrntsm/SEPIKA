"""Linux の支援技術から SEPIKA のウィンドウ内の要素にアクセスできることを確認する。"""

import subprocess
import time

import dbus
from dbus.bus import BusConnection


ACCESSIBLE = "org.a11y.atspi.Accessible"


def children(bus, node):
    for name, path in node.GetChildren(dbus_interface=ACCESSIBLE, timeout=3):
        yield bus.get_object(name, path, introspect=False)


def check_gui(bus, gui):
    desktop = bus.get_object("org.a11y.atspi.Registry", "/org/a11y/atspi/accessible/root")
    deadline = time.monotonic() + 30
    last_error = None
    while time.monotonic() < deadline:
        if gui.poll() is not None:
            raise RuntimeError(f"SEPIKA が終了しました（終了コード {gui.returncode}）")
        try:
            for app in children(bus, desktop):
                name = app.Get(ACCESSIBLE, "Name", dbus_interface=dbus.PROPERTIES_IFACE, timeout=3)
                if name != "sepika":
                    continue
                for window in children(bus, app):
                    if any(children(bus, window)):
                        print("AT-SPI で SEPIKA のウィンドウと子要素を取得しました")
                        return
        except dbus.DBusException as error:
            # 登録直後は AccessKit がまだ各要素のインターフェースを公開していないことがある。
            last_error = error
        time.sleep(0.2)
    raise TimeoutError("AT-SPI で SEPIKA の子要素を取得できませんでした") from last_error


session = dbus.SessionBus()
launcher = session.get_object("org.a11y.Bus", "/org/a11y/bus")
launcher.Set("org.a11y.Status", "ScreenReaderEnabled", True, dbus_interface=dbus.PROPERTIES_IFACE)
bus = BusConnection(launcher.GetAddress(dbus_interface="org.a11y.Bus"))
with subprocess.Popen(["target/debug/sepika"]) as gui:
    try:
        check_gui(bus, gui)
    finally:
        gui.kill()
