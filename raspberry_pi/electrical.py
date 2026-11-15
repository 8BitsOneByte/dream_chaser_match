"""Single-owner UART adapter for ELECTRICAL_SAFE_1; all targets require arming."""
import time
import serial


class ElectricalLink:
    def __init__(self, device='/dev/ttyAMA0'):
        self.port = serial.Serial(device, 115200, timeout=0, write_timeout=.2, exclusive=True)
        self.port.reset_input_buffer()
        self.buffer = b''
        self.sequence = time.monotonic_ns() & 0xffffffff
        self.pending = {}
        self.last_ack = time.monotonic()
        self.next_heartbeat = 0
        self.verified = False
        self.armed = False
        self.events = []
        self.fault = None

    def write(self, line):
        packet = (line+'\n').encode('ascii')
        if self.port.write(packet) != len(packet):
            raise OSError('Incomplete serial write')

    def poll(self, heartbeat=True, allow_fault=False):
        now = time.monotonic()
        if heartbeat and now >= self.next_heartbeat:
            self.sequence = (self.sequence+1) & 0xffffffff
            self.pending = {s:t for s,t in self.pending.items() if now-t < 3}
            self.pending[self.sequence] = now
            self.write(f'HB,{self.sequence}')
            self.next_heartbeat = now+1.0
        self.buffer += self.port.read(min(self.port.in_waiting,4096))
        if len(self.buffer)>4096:raise RuntimeError('UART receive overflow')
        lines = []
        while b'\n' in self.buffer:
            line,self.buffer = self.buffer.split(b'\n',1)
            line = line.rstrip(b'\r').decode('ascii',errors='replace')
            if line.startswith('HB,'):
                try: seq = int(line[3:])
                except ValueError: continue
                sent = self.pending.pop(seq,None)
                if sent is not None and now-sent<3:self.last_ack=now
            else:
                lines.append(line)
                if line.startswith('FAULT '):self.fault=line;self.armed=False
        self.events.extend(lines)
        self.events=self.events[-256:]
        if not allow_fault:
            if self.fault:raise RuntimeError(self.fault)
            if now-self.last_ack>=3:raise TimeoutError('STM32 heartbeat timeout')
        return lines

    def request(self, command, prefix, timeout=2):
        self.write(command)
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            for line in self.poll():
                if line.startswith(prefix):return line
                if line.startswith('ERR '):raise RuntimeError(line)
            time.sleep(.01)
        raise TimeoutError(f'No reply to {command}')

    def verify(self):
        assert self.request('VERSION','VERSION,')=='VERSION,ELECTRICAL_SAFE_1', 'Firmware mismatch'
        assert self.request('LIMITS','LIMITS,')=='LIMITS,500,2500,500,2500,1000,3000', 'Limits mismatch'
        self.verified=True

    def arm(self):
        if not self.verified:raise RuntimeError('Firmware not verified')
        self.request('MODE,MAZE','MODE,MAZE')
        # A fresh heartbeat is required AFTER explicit mode entry.
        self.next_heartbeat=0
        deadline=time.monotonic()+2
        previous=self.last_ack
        while self.last_ack<=previous:
            self.poll()
            if time.monotonic()>deadline:raise TimeoutError('Arming heartbeat failed')
            time.sleep(.01)
        self.armed=True

    def target(self, horizontal, vertical):
        if not self.armed or self.fault:raise RuntimeError('Session not armed')
        if any(type(v) is not int or not 500<=v<=2500 for v in (horizontal,vertical)):
            raise ValueError('PWM outside firmware bounds')
        return self.request(f'G,{horizontal},{vertical}','OK G')

    def close(self):
        try:
            if self.verified:self.write('STOP')
        finally:self.port.close()
