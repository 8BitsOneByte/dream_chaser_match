"""One UART owner. Heartbeats require progress of the vision/control loop.

No movement or mode changes are sent by this module. STOP only freezes on exit.
"""
import threading
import time


class HeartbeatMonitor:
    def __init__(self, now, timeout=3.0):
        self.timeout = timeout
        self.last_ack = now
        self.pending = {}
        self.confirmed = False
        self.mode = None
        self.fault = False

    def sent(self, seq, now):
        self.pending = {s:t for s,t in self.pending.items() if now-t < self.timeout}
        self.pending[seq] = now

    def receive(self, line, now):
        if line.startswith('FAULT '):
            self.fault = True
            raise RuntimeError(line)
        if not line.startswith('HB,'):
            return False
        fields = line.split(',')
        if len(fields) not in (2, 4):
            return False
        try:
            seq, mode, fault = (int(fields[1]), 0, 0) if len(fields)==2 else map(int, fields[1:])
        except ValueError:
            return False
        if mode not in (0, 1) or fault not in (0, 1):
            return False
        sent = self.pending.pop(seq, None)
        if sent is None or now-sent >= self.timeout:
            return False
        self.last_ack = now
        self.confirmed = True
        self.mode, self.fault = mode, bool(fault)
        if fault:
            raise RuntimeError('STM32 fault latched; explicit mode re-entry required')
        return True

    def check(self, now):
        if now-self.last_ack >= self.timeout:
            raise TimeoutError('STM32 heartbeat reply timeout')


class HeartbeatLink:
    def __init__(self, device='/dev/ttyAMA0', interval=1.0, progress_timeout=2.5):
        import serial
        self.interval = interval
        self.progress_timeout = progress_timeout
        self.serial = serial.Serial(device, 115200, timeout=0, write_timeout=.1, exclusive=True)
        self.serial.reset_input_buffer()
        self.monitor = HeartbeatMonitor(time.monotonic())
        self.progress_at = time.monotonic()
        self.error = None
        self.closed = threading.Event()
        self.ready = threading.Event()
        self.thread = threading.Thread(target=self._run, name='stm32-heartbeat', daemon=True)
        self.thread.start()

    def progress(self):
        if self.error:
            raise RuntimeError(str(self.error))
        self.progress_at = time.monotonic()

    def wait_ready(self, timeout=3.5):
        deadline = time.monotonic()+timeout
        while not self.ready.wait(.05):
            self.progress()
            if time.monotonic() >= deadline:
                raise TimeoutError('STM32 heartbeat handshake failed')
        self.progress()

    def _run(self):
        seq = time.monotonic_ns() & 0xffffffff
        next_send = 0
        buffer = b''
        try:
            while not self.closed.is_set():
                now = time.monotonic()
                if now-self.progress_at >= self.progress_timeout:
                    raise TimeoutError('Main loop stopped making progress')
                if now >= next_send:
                    seq = (seq+1) & 0xffffffff
                    packet = f'HB,{seq}\n'.encode('ascii')
                    self.monitor.sent(seq, now)
                    if self.serial.write(packet) != len(packet):
                        raise OSError('Short heartbeat write')
                    next_send = now+self.interval
                buffer += self.serial.read(min(self.serial.in_waiting, 4096))
                if len(buffer) > 4096:
                    raise RuntimeError('UART receive overflow')
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1)
                    if self.monitor.receive(line.rstrip(b'\r').decode('ascii',errors='replace'),time.monotonic()):
                        self.ready.set()
                self.monitor.check(time.monotonic())
                self.closed.wait(.01)
        except Exception as exc:
            self.error = exc
        finally:
            # Shutdown or vision failure freezes motion immediately if link works.
            # If TX is broken, the MCU's independent 3s timeout is the fallback.
            if self.monitor.confirmed:
                try: self.serial.write(b'STOP\n')
                except Exception: pass
            self.serial.close()

    def close(self):
        self.closed.set()
        self.thread.join(timeout=1)
        if self.thread.is_alive():
            raise RuntimeError('Heartbeat worker did not stop')
