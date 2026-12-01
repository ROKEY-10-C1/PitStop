"""Independent local IPC remote. ROS2 publishing is never used."""
from dataclasses import replace
import hashlib,json,math,time
from pathlib import Path
from PySide6.QtCore import QTimer
from PySide6.QtNetwork import QLocalServer,QLocalSocket
from PySide6.QtWidgets import QApplication,QWidget,QVBoxLayout,QHBoxLayout,QGridLayout,QPushButton,QComboBox,QScrollArea,QCheckBox
from .model import defaults
from .cell_progress import MOUNT_FLOW,FASTEN_FLOW,TITLES
from .rail_positions import RailPositions,ACTORS

SERVER_NAME='cn7_monitor_test_'+hashlib.sha256(str(Path(__file__).resolve().parent).encode()).hexdigest()[:12]
TEST_TOPIC='/LOCAL_TEST_ONLY';TEST_TYPE='cn7_local_test/msg/Snapshot'
STRING='std_msgs/msg/String';CLOCK='rosgraph_msgs/msg/Clock'

def test_bindings():
    return [replace(b,topic=TEST_TOPIC,message_type=TEST_TYPE,field='signals.'+b.id.replace('.','_')) for b in defaults()]

def wire(topic,value):
    return dict(topic=topic,type=STRING,payload={'data':json.dumps(value,ensure_ascii=False) if isinstance(value,dict) else value})

def validate_packet(packet):
    if not isinstance(packet,dict) or packet.get('kind')!='CN7_LOCAL_TEST_V2':raise ValueError('리모컨을 최신 버전으로 다시 실행하세요.')
    messages=packet.get('messages')
    if not isinstance(messages,list) or len(messages)>64 or not isinstance(packet.get('reset',False),bool):raise ValueError('packet')
    allowed={(b.topic,b.message_type) for b in defaults() if b.id.startswith('wire.')}
    allowed.update((b.topic,b.message_type) for b in RailPositions().bindings)
    for m in messages:
        if not isinstance(m,dict) or (m.get('topic'),m.get('type')) not in allowed:raise ValueError('topic')
        payload=m.get('payload')
        if not isinstance(payload,dict):raise ValueError('payload')
        if m['type']==STRING:
            if not isinstance(payload.get('data'),str) or len(payload['data'])>8192:raise ValueError('String')
        else:
            stamp=payload.get('clock',{})
            if any(type(stamp.get(k)) is not int for k in ('sec','nanosec')) or not 0<=stamp['nanosec']<10**9:raise ValueError('clock')
    return packet

class TestReceiver(QLocalServer):
    def __init__(self,window):
        super().__init__(window);self.window=window;self.clients={}
        self.setSocketOptions(QLocalServer.SocketOption.UserAccessOption);self.newConnection.connect(self.accept_client)
    def accept_client(self):
        while self.hasPendingConnections():
            client=self.nextPendingConnection()
            if self.clients:client.disconnectFromServer();client.deleteLater();continue
            self.clients[client]=bytearray();client.readyRead.connect(lambda c=client:self.read_client(c));client.disconnected.connect(lambda c=client:self.remove_client(c))
    def remove_client(self,client):self.clients.pop(client,None);client.deleteLater()
    def read_client(self,client):
        buf=self.clients.get(client)
        if buf is None:return
        buf.extend(bytes(client.readAll()))
        while b'\n' in buf:
            line,_,rest=buf.partition(b'\n');buf[:]=rest
            try:
                if len(line)>65536:raise ValueError('packet too large')
                packet=validate_packet(json.loads(line));self.window.receive_test(packet)
                client.write(b'{"accepted":true}\n')
            except (ValueError,TypeError,KeyError,AttributeError) as exc:
                self.window.store.event('ERROR','로컬 테스트',str(exc));client.write(b'{"accepted":false}\n')
        if len(buf)>65536:client.disconnectFromServer()
    def stop(self):
        for client in list(self.clients):client.disconnectFromServer()
        self.close()

class RemoteWindow(QWidget):
    def __init__(self):
        super().__init__()
        from .ui import CSS,label,panel
        self.setStyleSheet(CSS+'\nRemoteWindow{background:#0b1220;} QPushButton:checked{background:#244f88;border-color:#60a5fa;}')
        self.setWindowTitle('CN7 가상 신호 리모컨 · 로컬 화면 테스트');self.resize(1000,730)
        self.socket=QLocalSocket(self);self.socket.connected.connect(self.connected);self.socket.disconnected.connect(self.disconnected)
        self.socket.errorOccurred.connect(lambda _:self.connection.setText('연결 대기 · 모니터에서 「로컬 테스트 켜기」를 눌러 주세요.'))
        self.socket.readyRead.connect(self.acknowledge)
        self.want_connection=False;self.acks=0;self.history=[];self.pending={};self.selected={'mount':'front_pick','fasten':'front_tighten'}
        self.started=time.monotonic();self.cycle=1;self.departed=False;self.docked=False
        self.rail_positions={a:2.72 for a in ACTORS};self.rail_motions={};self.motion_last=time.monotonic()
        outer=QVBoxLayout(self);outer.setContentsMargins(0,0,0,0);scroll=QScrollArea();scroll.setWidgetResizable(True);body=QWidget();scroll.setWidget(body);outer.addWidget(scroll)
        root=QVBoxLayout(body);root.setContentsMargins(18,14,18,14);root.setSpacing(9)
        root.addWidget(label('단일 차량 · 가상 신호 리모컨','title'))
        note=label('LOCAL TEST ONLY · ROS2·실제 장치·액추에이터 기록과 분리된 화면 시험입니다.');note.setStyleSheet('color:#fbbf24;');root.addWidget(note)
        row=QHBoxLayout();self.connection=label('모니터에서 로컬 테스트를 켠 뒤 연결하세요.','muted');row.addWidget(self.connection,1)
        self.connect_button=QPushButton('모니터 연결');self.connect_button.clicked.connect(self.connect_monitor);row.addWidget(self.connect_button);root.addLayout(row)
        card,box=panel('공통 신호 · 두 공정 줄에 동시에 반영')
        row=QHBoxLayout();self.dock_button=QPushButton('차량 도킹 완료');self.dock_button.clicked.connect(self.dock)
        self.exit_button=QPushButton('차량 출고 · 실제 출발');self.exit_button.clicked.connect(self.depart)
        self.reset_button=QPushButton('처음부터 초기화');self.reset_button.clicked.connect(self.reset)
        for b in (self.dock_button,self.exit_button,self.reset_button):row.addWidget(b)
        box.addLayout(row);root.addWidget(card)
        row=QHBoxLayout();row.addWidget(label('신호를 보낼 로봇'));self.side=QComboBox()
        for title,value in (('좌우 모두','both'),('좌측만','left'),('우측만','right')):self.side.addItem(title,value)
        row.addWidget(self.side);row.addWidget(label('한쪽만 완료 → 완료 1/2, 양쪽 완료 → 완료','muted'),1);root.addLayout(row)
        card,box=panel('가상 레일 위치 · 실제 ROS2 발행 없음');row=QHBoxLayout()
        self.rail_kind=QComboBox();self.rail_kind.addItem('장착 로봇','mount');self.rail_kind.addItem('체결 로봇','fasten');row.addWidget(self.rail_kind)
        self.rail_destination=QComboBox();self.rail_destination.addItem('전륜 작업 위치',2.72);self.rail_destination.addItem('후륜 작업 위치',0.);row.addWidget(self.rail_destination,1)
        move=QPushButton('선택한 좌우 로봇 이동');move.clicked.connect(lambda:self.move_rail());row.addWidget(move);box.addLayout(row);root.addWidget(card)
        self.stage_buttons={}
        for kind,title,flow in (('mount','장착 로봇팔 공정',MOUNT_FLOW),('fasten','체결 로봇팔 공정',FASTEN_FLOW)):
            card,box=panel(title);row=QHBoxLayout()
            for stage in flow:
                name=TITLES[stage]
                if stage=='front_reload':name+='\n전륜 체결 후'
                elif stage=='rear_reload':name+='\n후륜 체결 후'
                button=QPushButton(name);button.setCheckable(True);button.clicked.connect(lambda checked=False,k=kind,s=stage:self.select(k,s));row.addWidget(button)
                self.stage_buttons[kind,stage]=button
            box.addLayout(row);row=QHBoxLayout();row.addStretch()
            start=QPushButton('선택 단계 시작');start.clicked.connect(lambda checked=False,k=kind:self.start_stage(k));row.addWidget(start)
            done=QPushButton('선택 단계 완료');done.clicked.connect(lambda checked=False,k=kind:self.complete_stage(k));row.addWidget(done)
            box.addLayout(row);root.addWidget(card)
        self.result=label('도킹 전 전륜 파지부터 시험할 수 있습니다.','muted');root.addWidget(self.result)
        row=QHBoxLayout();self.heartbeat=QCheckBox('테스트 시계 유지 · 끄면 마지막 관측 표시');self.heartbeat.setChecked(True);row.addWidget(self.heartbeat,1)
        self.counter=label('모니터 수신 확인 0건','muted');row.addWidget(self.counter);root.addLayout(row);root.addStretch()
        self.timer=QTimer(self);self.timer.setInterval(1000);self.timer.timeout.connect(self.tick);self.timer.start()
        self.motion_timer=QTimer(self);self.motion_timer.setInterval(100);self.motion_timer.timeout.connect(self.motion_tick);self.motion_timer.start()
        for kind in self.selected:self.highlight(kind)
    def select(self,kind,stage):
        self.selected[kind]=stage;self.highlight(kind)
    def highlight(self,kind):
        for (k,s),b in self.stage_buttons.items():
            if k==kind:b.setChecked(self.selected[kind]==s)
    def connect_monitor(self):
        self.want_connection=True
        if self.socket.state()==QLocalSocket.LocalSocketState.ConnectedState:return
        if self.socket.state()!=QLocalSocket.LocalSocketState.UnconnectedState:self.socket.abort()
        self.connection.setText('로컬 모니터 연결 중…');self.socket.connectToServer(SERVER_NAME)
    def connected(self):
        self.connection.setText('● 로컬 테스트 연결됨 · 실제 ROS2 아님')
        self.send([],reset=True)
        for messages in self.history:self.send(messages)
        self.publish_positions()
        self.tick()
    def disconnected(self):self.connection.setText('연결 해제 · 모니터의 로컬 테스트를 켜면 자동 재연결합니다.')
    def acknowledge(self):
        while self.socket.canReadLine():
            try:
                ack=json.loads(bytes(self.socket.readLine()))
                if ack.get('accepted'):self.acks+=1
                else:self.result.setText('모니터가 신호를 거절했습니다. 모니터·리모컨을 모두 최신 버전으로 재실행하세요.')
            except ValueError:pass
        self.counter.setText(f'모니터 수신 확인 {self.acks}건')
    def send(self,messages,reset=False):
        if self.socket.state()!=QLocalSocket.LocalSocketState.ConnectedState:return
        packet={'kind':'CN7_LOCAL_TEST_V2','messages':messages,'reset':reset}
        self.socket.write((json.dumps(packet,ensure_ascii=False,allow_nan=False)+'\n').encode())
    def emit_action(self,messages):
        if len(self.history)>=2000:self.result.setText('시험 이력이 많습니다. 초기화 후 다시 시험하세요.');return
        self.history.append(messages);self.send(messages)
        if self.socket.state()!=QLocalSocket.LocalSocketState.ConnectedState:self.result.setText('시험 상태 저장됨 · 모니터 연결 후 반영됩니다.')
    def tick(self):
        if self.want_connection and self.socket.state()==QLocalSocket.LocalSocketState.UnconnectedState:self.connect_monitor()
        if self.heartbeat.isChecked():
            t=time.monotonic()-self.started
            self.send([dict(topic='/clock',type=CLOCK,payload={'clock':{'sec':int(t),'nanosec':int((t-int(t))*1e9)}})])
    def reset(self):
        self.cycle+=1;self.history=[];self.pending={};self.departed=False;self.docked=False;self.started=time.monotonic()
        self.rail_positions={a:2.72 for a in ACTORS};self.rail_motions={};self.motion_last=time.monotonic()
        self.send([],reset=True);self.publish_positions();self.result.setText('초기화 완료 · 새 단일 차량 시험');self.tick()
    def publish_positions(self):
        t=round(time.monotonic()-self.started,4);messages=[]
        for actor,value in self.rail_positions.items():
            raw={'t':t,'slot':actor}
            if actor.startswith('mount'):raw['rail_x']=value
            else:raw['rail']={'x':value,'moving':actor in self.rail_motions}
            messages.append(wire('/'+actor.replace('_','_robot/',1)+'/feedback',raw))
        self.send(messages)
    def move_rail(self,duration=4.):
        kind=self.rail_kind.currentData();side=self.side.currentData();target=self.rail_destination.currentData()
        for s in ('left','right') if side=='both' else (side,):
            actor=kind+'_'+s;self.rail_motions[actor]={'start':self.rail_positions[actor],'target':target,'elapsed':0.,'duration':duration}
        self.result.setText('가상 레일 이동 · '+self.rail_kind.currentText()+' · '+self.side.currentText()+' → '+self.rail_destination.currentText())
    def motion_tick(self):
        now=time.monotonic();dt=min(.25,max(0,now-self.motion_last));self.motion_last=now
        if not self.heartbeat.isChecked():return
        for actor,m in list(self.rail_motions.items()):
            m['elapsed']+=dt;f=min(1.,m['elapsed']/m['duration']);blend=f*f*f*(10+f*(-15+6*f))
            self.rail_positions[actor]=m['start']+(m['target']-m['start'])*blend
            if f>=1:self.rail_motions.pop(actor)
        self.publish_positions()
    def dock(self):
        self.docked=True
        self.emit_action([wire('/amr/work_station',dict(amr='amr_1',order='TEST-CAR-001',cycle=self.cycle,station='B')),wire('/amr/state','docked')])
        self.result.setText('공통 차량 도킹 완료 신호 전송')
    def depart(self):
        if not self.docked:self.result.setText('먼저 차량 도킹 신호를 보내 주세요.');return
        self.departed=True
        self.emit_action([wire('/amr/state','undocked'),wire('/amr/feedback',{'amrs':[dict(amr='amr_1',order='TEST-CAR-001',cycle=self.cycle,step='전방 출차',speed=.1)]})])
        self.result.setText('공통 차량 출고 시작 · 언도크 + 실제 전방 이동 피드백 전송')
    def jobs(self,kind):
        stage=self.selected[kind]
        if stage in ('dock','exit'):return stage,[]
        side=self.side.currentData();sides=('left','right') if side=='both' else (side,)
        result=[]
        for s in sides:
            wheel=('F' if stage.startswith('front') else 'R')+('L' if s=='left' else 'R')
            if kind=='mount':steps=['pick'] if stage.endswith('pick') else ['transfer','align','insert','release','home','judge']
            else:steps=['reload' if stage.endswith('reload') else 'tighten']
            result.append((f'/{kind}_robot/{s}',[wheel+':'+step for step in steps]))
        return stage,result
    def start_stage(self,kind):
        stage,jobs=self.jobs(kind)
        if stage=='dock':return self.dock()
        if stage=='exit':return self.depart()
        if self.departed:self.result.setText('출고 후에는 초기화해서 새 시험을 시작하세요.');return
        if any(base in self.pending and self.pending[base]!=steps[0] for base,steps in jobs):
            self.result.setText('진행 중인 이전 단계를 먼저 완료해 주세요.');return
        self.emit_action([wire(base+'/cmd',steps[0]) for base,steps in jobs])
        self.follow_operation(kind,stage)
        for base,steps in jobs:self.pending[base]=steps[0]
        self.result.setText(TITLES[stage]+' 시작 · '+self.side.currentText())
    def complete_stage(self,kind):
        stage,jobs=self.jobs(kind)
        if stage in ('dock','exit'):return self.start_stage(kind)
        if self.departed:self.result.setText('출고 후에는 초기화해서 새 시험을 시작하세요.');return
        if any(base in self.pending and self.pending[base]!=steps[0] for base,steps in jobs):
            self.result.setText('진행 중인 이전 단계를 먼저 완료해 주세요.');return
        messages=[]
        for base,steps in jobs:
            for index,job in enumerate(steps):
                if index or self.pending.get(base)!=job:messages.append(wire(base+'/cmd',job))
                messages.append(wire(base+'/state',job+':done'))
            self.pending.pop(base,None)
        self.emit_action(messages);self.result.setText(TITLES[stage]+' 완료 응답 · '+self.side.currentText())
        self.follow_operation(kind,stage,complete=True)
    def follow_operation(self,kind,stage,complete=False):
        rear=stage in ('rear_mount','rear_tighten','front_reload','rear_reload')
        target=0. if rear else 2.72
        side=self.side.currentData()
        for s in ('left','right') if side=='both' else (side,):
            actor=kind+'_'+s
            if complete:
                self.rail_motions.pop(actor,None);self.rail_positions[actor]=target
            else:self.rail_motions[actor]={'start':self.rail_positions[actor],'target':target,'elapsed':0.,'duration':2.}
        self.publish_positions()
    def closeEvent(self,event):self.want_connection=False;self.timer.stop();self.motion_timer.stop();self.socket.abort();event.accept()

def main():
    import argparse
    from .ui import configure_fonts
    parser=argparse.ArgumentParser(description='단일 차량 로컬 시험 리모컨');parser.add_argument('--connect',action='store_true');args=parser.parse_args()
    app=QApplication([]);configure_fonts(app);window=RemoteWindow();window.show()
    if args.connect:QTimer.singleShot(500,window.connect_monitor)
    raise SystemExit(app.exec())

if __name__=='__main__':main()
