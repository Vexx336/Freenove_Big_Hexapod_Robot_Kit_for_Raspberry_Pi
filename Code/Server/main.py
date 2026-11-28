# -*- coding: utf-8 -*-
"""Hexapod server entry point (Orange Pi 4 Pro / Debian port).

Headless by default: starts the TCP command (:5002) and video (:8002) servers
directly, exactly like the stock `main.py -n -t` behaviour. Pass `--ui`
(stock `-t`/`-n` flags are still accepted) to get the old PyQt5 window, which
is now an *optional* dependency: without PyQt5 installed the program falls
back to headless instead of crashing on a board with no display.
"""
import os
import sys
import time
import getopt
import threading

# --- opiport path bootstrap -------------------------------------------------
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
for _path in (_SERVER_DIR, _ROOT_DIR):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import Thread
from server import Server

USAGE = """Usage: python3 main.py [options]

  -t, --tcp        start the TCP servers (default: on)
  -n, --no-ui      run headless (default)
      --ui         show the PyQt5 control window (requires PyQt5 + a display)
  -h, --help       show this help
"""

def _pyqt_available():
    try:
        import PyQt5.QtCore  # noqa: F401
        import PyQt5.QtWidgets  # noqa: F401
        return True
    except Exception:
        return False


def parse_options(argv):
    """Return (start_tcp, use_ui, want_help).

    Defaults match the port contract: headless, servers started.
    """
    start_tcp = True
    use_ui = False
    want_help = False
    try:
        opts, _args = getopt.getopt(argv, "tnh", ["tcp", "no-ui", "ui", "help"])
    except getopt.GetoptError as error:
        print(error)
        print(USAGE)
        return start_tcp, use_ui, True
    for opt, _arg in opts:
        if opt in ("-t", "--tcp"):
            start_tcp = True
        elif opt in ("-n", "--no-ui"):
            use_ui = False
        elif opt == "--ui":
            use_ui = True
        elif opt in ("-h", "--help"):
            want_help = True
    return start_tcp, use_ui, want_help


def run_headless(server):
    """Start both server threads and block until interrupted."""
    server.start_server()
    server.tcp_flag = True
    video = threading.Thread(target=server.transmit_video, daemon=True)
    command = threading.Thread(target=server.receive_commands, daemon=True)
    video.start()
    command.start()
    print("Hexapod server running headless. Ctrl-C to stop.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\nStopping ...")
        try:
            Thread.stop_thread(video)
            Thread.stop_thread(command)
        except Exception as error:  # threads may already be gone
            print(error)
        server.stop_server()
    return 0


def _run_ui(server):
    """Optional PyQt5 window; returns an exit code or None if unavailable."""
    try:
        from ui_server import Ui_server
        from PyQt5.QtCore import QCoreApplication
        from PyQt5.QtWidgets import QApplication, QMainWindow
    except Exception as error:
        print("PyQt5 UI unavailable (%s); falling back to headless." % error)
        return None

    class MyWindow(QMainWindow, Ui_server):
        def __init__(self, srv):
            self.user_ui = True
            self.server = srv
            self.app = QApplication(sys.argv)
            super(MyWindow, self).__init__()
            self.setupUi(self)
            self.pushButton_On_And_Off.clicked.connect(self.on_and_off_server)
            self.on_and_off_server()

        def on_and_off_server(self):
            if self.pushButton_On_And_Off.text() == 'On':
                self.pushButton_On_And_Off.setText('Off')
                self.states.setText('On')
                self.server.start_server()
                self.server.tcp_flag = True
                self.video = threading.Thread(target=self.server.transmit_video)
                self.video.start()
                self.instruction = threading.Thread(target=self.server.receive_commands)
                self.instruction.start()
            else:
                self.pushButton_On_And_Off.setText('On')
                self.states.setText('Off')
                self.server.tcp_flag = False
                try:
                    Thread.stop_thread(self.video)
                    Thread.stop_thread(self.instruction)
                except Exception as error:
                    print(error)
                self.server.stop_server()
                print("close")

        def closeEvent(self, event):
            try:
                Thread.stop_thread(self.video)
                Thread.stop_thread(self.instruction)
            except Exception:
                pass
            try:
                self.server.stop_server()
            except Exception:
                pass
            QCoreApplication.instance().quit()
            os._exit(0)

    window = MyWindow(server)
    window.show()
    return window.app.exec_()


if __name__ == '__main__':
    start_tcp, use_ui, want_help = parse_options(sys.argv[1:])
    if want_help:
        print(USAGE)
        sys.exit(0)

    server = Server()
    # NOTE: Server.__init__ already starts the control condition monitor thread.

    if use_ui and not _pyqt_available():
        print("PyQt5 not installed; running headless.")
        use_ui = False

    if use_ui:
        exit_code = _run_ui(server)
        if exit_code is None:
            sys.exit(run_headless(server))
        sys.exit(exit_code)

    if not start_tcp:
        print("No servers requested (-t omitted). Exiting.")
        sys.exit(0)

    sys.exit(run_headless(server))