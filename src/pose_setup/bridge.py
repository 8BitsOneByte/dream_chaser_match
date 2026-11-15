"""Run on Pi via SSH. Single UART owner; UI liveness and MCU heartbeat supervision."""
import json,os,select,sys,time
import serial


def emit(kind, **values):
    print(json.dumps(dict(type=kind, **values),ensure_ascii=False),flush=True)


class Bridge:
    def __init__(self, port):
        self.port=port;self.buffer=b'';self.lines=[];self.seq=time.monotonic_ns() & 0xffffffff
        self.pending={};self.last_ack=time.monotonic();self.next_hb=0
        self.mode=0;self.fault=0;self.armed=False;self.pose=None

    def pump(self):
        now=time.monotonic()
        if now>=self.next_hb:
            self.seq=(self.seq+1)&0xffffffff
            self.pending={s:t for s,t in self.pending.items() if now-t<3}
            self.pending[self.seq]=now
            self.port.write(f'H,{self.seq}\n'.encode());self.next_hb=now+1
        self.buffer+=self.port.read(min(self.port.in_waiting,4096))
        if len(self.buffer)>4096:raise RuntimeError('串口数据过长')
        while b'\n' in self.buffer:
            raw,self.buffer=self.buffer.split(b'\n',1);line=raw.decode('ascii',errors='replace').strip()
            if line.startswith('HB,'):
                values=line.split(',')
                if len(values)!=4:continue
                seq,mode,fault=map(int,values[1:]);sent=self.pending.pop(seq,None)
                if sent is not None and now-sent<3:
                    self.last_ack=now;self.mode=mode;self.fault=fault
                    if fault:self.armed=False
            else:self.lines.append(line)
        if now-self.last_ack>=3:raise TimeoutError('STM32心跳回复超时')

    def request(self, text, prefix):
        self.lines.clear();self.port.write((text+'\n').encode())
        deadline=time.monotonic()+.8
        while time.monotonic()<deadline:
            self.pump()
            while self.lines:
                line=self.lines.pop(0)
                if line.startswith(prefix):return line
                if line.startswith(('ERR ','FAULT ')):raise RuntimeError(line)
            time.sleep(.01)
        raise TimeoutError('指令回复超时：'+text)

    def status(self):
        values=self.request('STATUS','STATE,').split(',')
        if len(values)!=6:raise RuntimeError('状态格式错误')
        self.mode,self.fault,seen,x,y=map(int,values[1:])
        if not all(1000<=p<=2000 for p in (x,y)):raise RuntimeError('PWM状态超出允许范围')
        if self.fault or not self.mode:self.armed=False
        self.pose=[x,y]
        return dict(pwm=self.pose,armed=self.armed,mode=self.mode,fault=self.fault)

    def command(self, msg):
        action=msg['action']
        if action=='enable':
            current=self.status()['pwm'][:]
            self.request('MODE,MAZE','MODE MAZE')
            start=time.monotonic();self.next_hb=0
            while self.last_ack<=start or self.mode!=1 or self.fault:
                self.pump();time.sleep(.01)
                if time.monotonic()-start>1:raise TimeoutError('等待新模式心跳确认超时')
            self.request(f'G,{current[0]},{current[1]}','OK G')
            self.armed=True
        elif action=='step':
            if not self.armed:raise RuntimeError('请先启用调整')
            axis=msg.get('axis');delta=msg.get('delta')
            if type(axis) is not int or axis not in (0,1) or type(delta) is not int or delta not in (-25,-10,-5,5,10,25):
                raise ValueError('只允许5/10/25微秒的小步调整')
            target=self.status()['pwm'][:]
            if not self.armed:raise RuntimeError('模式或心跳故障，请重新启用')
            target[axis]+=delta
            if not 1000<=target[axis]<=2000:raise ValueError('已到1000–2000微秒限幅')
            self.request(f'G,{target[0]},{target[1]}','OK G')
            deadline=time.monotonic()+1
            while True:
                self.pump();time.sleep(.03)
                if self.status()['pwm']==target:break
                if time.monotonic()>deadline:raise TimeoutError('PWM尚未到达目标')
        elif action=='hold':
            self.request('STOP','FAULT HOST_STOP' if self.mode else 'STOPPED')
            self.armed=False
        elif action=='export':
            if not self.armed:raise RuntimeError('请先启用调整并确认姿态')
        elif action!='status':raise ValueError('未知操作')
        return self.status()


def main():
    with serial.Serial('/dev/ttyAMA0',115200,timeout=0,write_timeout=.2,exclusive=True) as port:
        port.reset_input_buffer();bridge=Bridge(port)
        try:
            limits=bridge.request('LIMITS','LIMITS,')
            if limits!='LIMITS,1000,2000,1000,2000,1000,3000':raise RuntimeError('固件限幅或心跳版本不匹配')
            emit('connected',**bridge.status())
            last_client=time.monotonic();buffer=b''
            while True:
                bridge.pump()
                if bridge.fault and bridge.armed:bridge.armed=False
                if time.monotonic()-last_client>2.5:raise TimeoutError('调整窗口失去响应，已停止')
                readable,_,_=select.select([sys.stdin],[],[],.02)
                if not readable:continue
                data=os.read(sys.stdin.fileno(),4096)
                if not data:break
                buffer+=data
                if len(buffer)>4096:raise RuntimeError('客户端消息过长')
                while b'\n' in buffer:
                    line,buffer=buffer.split(b'\n',1);msg=json.loads(line);last_client=time.monotonic()
                    if msg['action']=='alive':continue
                    try:emit('result',id=msg.get('id'),action=msg['action'],**bridge.command(msg))
                    except Exception as exc:
                        bridge.armed=False
                        port.write(b'STOP\n')
                        emit('error',id=msg.get('id'),message=str(exc))
        finally:
            port.write(b'STOP\n');time.sleep(.05)

if __name__=='__main__':
    try:main()
    except Exception as exc:emit('fatal',message=str(exc));sys.exit(1)
