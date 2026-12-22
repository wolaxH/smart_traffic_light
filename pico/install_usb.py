"""One-time installation on a user-selected MicroPython Pico 2 W."""
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
LIBS = HERE.parent / ".usb-libs"
sys.path.insert(0, str(LIBS))
from usb_host import candidates, serial


def install(port):
    import os
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join([str(LIBS), env.get("PYTHONPATH", "")])
    backup = "/traffic_backup_%d" % time.time()
    # Keep the original scripts and Wi-Fi credentials on the device.
    prepare = """
import os, sys
if sys.platform != 'rp2' or 'Pico 2 W' not in os.uname().machine:
    raise RuntimeError('Expected Raspberry Pi Pico 2 W MicroPython')
folder = '%s'
os.mkdir(folder)
for name in ('main.py', 'controller.py', 'config.py', 'siren.py', '.env'):
    if name in os.listdir('/'):
        with open('/'+name, 'rb') as src, open(folder+'/'+name, 'wb') as dest:
            while True:
                data = src.read(512)
                if not data:
                    break
                dest.write(data)
with open('/.env', 'a') as f:
    f.write('\\nTRANSPORT=usb\\nSIREN_MIC=0\\n')
""" % backup
    print("Installing on", port, "with backup on the board at", backup, flush=True)
    subprocess.run([sys.executable, "-m", "mpremote", "connect", port,
                    "exec", prepare, "+", "fs", "cp", "config.py", "controller.py",
                    "siren.py", "main.py", ":", "+", "reset"],
                   cwd=HERE / "Final", env=env, check=True)
    print("Select Auto - USB first in the simulator and click Connect.")


if __name__ == "__main__":
    if serial is None:
        sys.exit("Install the USB dependencies listed in README.md first.")
    ports = candidates()
    selected = sys.argv[1] if len(sys.argv) == 2 else ports[0] if len(ports) == 1 else None
    if selected not in ports:
        sys.exit("Connect one MicroPython Pico 2 W or specify its port. Detected: " +
                 (", ".join(ports) or "none"))
    install(selected)
