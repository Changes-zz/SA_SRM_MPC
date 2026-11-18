"""Start only the Gazebo interface, capture evidence, then reap the process group."""
import os, signal, subprocess, time, re, ctypes
from pathlib import Path

out = Path('/home/changes/科研/SA_SRM_MPC/results/r1_20261113')
with (out/'gui_after_launch.log').open('w') as log:
    process = subprocess.Popen(['ros2', 'launch', 'sa_srm_mpc_ros', 'r1_gazebo.launch.py',
        'stage1_root:=/home/changes/科研/SA_SRM_MPC', 'gui:=true', 'enable_control:=false'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(12)
        windows = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True, check=False).stdout
        # Capture only the Gazebo window, after raising its window-manager frame.
        match = re.search(r'0x[0-9a-fA-F]+ (?="Gazebo":)', windows)
        if match:
            window_id = int(match.group(0), 16)
            x11 = ctypes.CDLL('libX11.so.6')
            x11.XOpenDisplay.restype = ctypes.c_void_p
            x11.XQueryTree.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.POINTER(ctypes.c_ulong),
                                       ctypes.POINTER(ctypes.c_ulong), ctypes.POINTER(ctypes.c_void_p),
                                       ctypes.POINTER(ctypes.c_uint)]
            x11.XFree.argtypes = [ctypes.c_void_p]
            x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            x11.XFlush.argtypes = [ctypes.c_void_p]
            display = x11.XOpenDisplay(None)
            if display:
                current = window_id
                while True:
                    root, parent, children, count = ctypes.c_ulong(), ctypes.c_ulong(), ctypes.c_void_p(), ctypes.c_uint()
                    if not x11.XQueryTree(display, current, ctypes.byref(root), ctypes.byref(parent), ctypes.byref(children), ctypes.byref(count)):
                        break
                    if children.value:
                        x11.XFree(children)
                    if parent.value == root.value or not parent.value:
                        break
                    current = parent.value
                x11.XRaiseWindow(display, current)
                x11.XFlush(display)
                time.sleep(1)
            subprocess.run(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'x11grab',
                            '-window_id', str(window_id), '-i', os.environ['DISPLAY'],
                            '-frames:v', '1', str(out/'gazebo_window.png')], timeout=8, check=False)
        print('launch_alive', process.poll() is None)
    finally:
        try: os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError: pass
        try: process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
