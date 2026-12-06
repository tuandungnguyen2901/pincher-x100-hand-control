"""Expose the U2D2 serial port over TCP (localhost only) for the Docker container.
Run on the Mac:  .venv-bridge/bin/python mac_serial_bridge.py
Container side:  socat pty,link=/dev/ttyDXL,raw,echo=0,mode=666 tcp:host.docker.internal:5555
"""
import glob, socket, sys, threading, serial

PORT = sys.argv[1] if len(sys.argv) > 1 else (glob.glob('/dev/cu.usbserial-*') or [None])[0]
BAUD = 1000000
if not PORT:
    sys.exit('U2D2 not found')
ser = serial.Serial(PORT, BAUD, timeout=0)
def reopen():
    global ser
    import time; time.sleep(0.2)
    try: ser.close()
    except Exception: pass
    for _ in range(50):
        try:
            ser = serial.Serial(PORT, BAUD, timeout=0); print('serial reopened', flush=True); return
        except Exception: time.sleep(0.2)
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', 5555)); srv.listen(1)
print(f'Bridging {PORT} @ {BAUD} -> 127.0.0.1:5555', flush=True)
while True:
    c, _ = srv.accept(); c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print('client connected', flush=True)
    stop = threading.Event()
    def s2c():
        while not stop.is_set():
            try:
                d = ser.read(4096)
            except (serial.SerialException, OSError):
                reopen(); continue
            if d:
                try: c.sendall(d)
                except OSError: break
            else: stop.wait(0.0005)
        stop.set()
    threading.Thread(target=s2c, daemon=True).start()
    try:
        while not stop.is_set():
            d = c.recv(4096)
            if not d: break
            try: ser.write(d)
            except (serial.SerialException, OSError): reopen()
    except OSError: pass
    stop.set(); c.close(); print('client disconnected', flush=True)
