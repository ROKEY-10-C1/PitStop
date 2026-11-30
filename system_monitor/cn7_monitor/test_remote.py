"""Explicit local-only test remote. Never publishes to ROS2 or TCP."""
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import uuid

from PySide6.QtCore import QTimer
from PySide6.QtNetwork import QLocalServer, QLocalSocket
from PySide6.QtWidgets import QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QPushButton, QComboBox, QLineEdit, QCheckBox, QScrollArea
from .model import defaults
from .process_view import STEPS, WORK_STATES

SERVER_NAME='cn7_monitor_test_'+hashlib.sha256(str(Path(__file__).resolve().parent).encode()).hexdigest()[:12]
TEST_TOPIC='/LOCAL_TEST_ONLY'
TEST_TYPE='cn7_local_test/msg/Snapshot'

def test_bindings():
    return [replace(b,topic=TEST_TOPIC,message_type=TEST_TYPE,field='signals.'+b.id.replace('.','_')) for b in defaults()]

class TestReceiver(QLocalServer):
    def __init__(self,window):
        super().__init__(window);self.window=window;self.clients={}
        self.setSocketOptions(QLocalServer.SocketOption.UserAccessOption)
        self.newConnection.connect(self.accept_client)

    def accept_client(self):
        while self.hasPendingConnections():
            client=self.nextPendingConnection()
            if self.clients:
                client.disconnectFromServer();client.deleteLater();continue
            self.clients[client]=bytearray()
            client.readyRead.connect(lambda c=client:self.read_client(c))
            client.disconnected.connect(lambda c=client:self.remove_client(c))

    def remove_client(self,client):
        self.clients.pop(client,None);client.deleteLater()

    def read_client(self,client):
        buf=self.clients.get(client)
        if buf is None:return
        buf.extend(bytes(client.readAll()))
        if len(buf)>65536:
            client.disconnectFromServer();return
        while b'\n' in buf:
            line,_,rest=buf.partition(b'\n');buf[:]=rest
            try:
                packet=json.loads(line)
                if packet.get('kind')!='CN7_LOCAL_TEST_V1' or not isinstance(packet.get('signals'),dict):
                    raise ValueError('지원하지 않는 테스트 메시지')
                allowed={b.id.replace('.','_') for b in defaults()}
                if not set(packet['signals'])<=allowed:raise ValueError('정의되지 않은 테스트 신호')
                if any(not isinstance(v,(str,bool,int,float,type(None))) for v in packet['signals'].values()):
                    raise ValueError('테스트 값은 단일 값만 허용합니다.')
                if any(isinstance(v,float) and not math.isfinite(v) for v in packet['signals'].values()):
                    raise ValueError('유한한 숫자만 허용합니다.')
                self.window.receive_test(packet)
                client.write(b'{"accepted":true}\n')
            except (ValueError,TypeError,AttributeError) as exc:
                self.window.store.event('ERROR','로컬 테스트',str(exc))
                client.write(b'{"accepted":false}\n')

    def stop(self):
        for client in list(self.clients):client.disconnectFromServer()
        self.close()

class RemoteWindow(QWidget):
    def __init__(self):
        super().__init__()
        from .ui import CSS,label,panel
        self.setStyleSheet(CSS+'\nRemoteWindow {background:#0b1220;}')
        self.setStyleSheet(self.styleSheet()+'\nQPushButton:checked {background:#244f88;border:1px solid #60a5fa;color:#eff6ff;font-weight:700;}')
        self.setWindowTitle('CN7 가상 신호 리모컨 · 로컬 화면 테스트');self.resize(900,760)
        self.socket=QLocalSocket(self);self.socket.connected.connect(self.connected)
        self.socket.disconnected.connect(self.disconnected)
        self.socket.errorOccurred.connect(lambda _:self.connection.setText('연결 안 됨 · 모니터에서 로컬 테스트를 먼저 켜 주세요.'))
        self.socket.readyRead.connect(self.acknowledge);self.acks=0
        self.values={};self.step_index=0;self.cars={};self.vehicle_count=0
        outer=QVBoxLayout(self);outer.setContentsMargins(0,0,0,0);scroll=QScrollArea();scroll.setWidgetResizable(True)
        content=QWidget();scroll.setWidget(content);outer.addWidget(scroll)
        root=QVBoxLayout(content);root.setContentsMargins(18,14,18,14);root.setSpacing(8)
        root.addWidget(label('가상 신호 리모컨','title'))
        note=label('LOCAL TEST ONLY · ROS2 토픽을 발행하지 않습니다. 실제 장치를 제어하지 않습니다.')
        note.setStyleSheet('color:#fbbf24;font-weight:700;');root.addWidget(note)
        row=QHBoxLayout();self.connection=label('모니터에서 로컬 테스트를 켠 뒤 연결하세요.','muted');row.addWidget(self.connection,1)
        self.connect_button=QPushButton('모니터 연결');self.connect_button.clicked.connect(self.connect_monitor);row.addWidget(self.connect_button)
        root.addLayout(row)
        row=QHBoxLayout();row.addWidget(label('조작할 차량','section'))
        self.vehicle_combo=QComboBox();self.vehicle_combo.setMinimumWidth(270);self.vehicle_combo.currentIndexChanged.connect(self.choose_vehicle);row.addWidget(self.vehicle_combo,1)
        add=QPushButton('차량 추가');add.clicked.connect(self.add_vehicle);row.addWidget(add);root.addLayout(row)
        card,box=panel('1. 원하는 작업 단계 선택');grid=QGridLayout();self.stage_buttons=[]
        for i,(_,name,_) in enumerate(STEPS):
            button=QPushButton(f'{i+1:02d}  {name}');button.setCheckable(True)
            button.clicked.connect(lambda checked=False,n=i:self.select_step(n));grid.addWidget(button,i//4,i%4);self.stage_buttons.append(button)
        box.addLayout(grid)
        nav=QHBoxLayout();prev=QPushButton('← 이전 단계');prev.clicked.connect(lambda:self.select_step(max(0,self.step_index-1)))
        nxt=QPushButton('다음 단계 →');nxt.clicked.connect(lambda:self.select_step(min(len(STEPS)-1,self.step_index+1)))
        reset=QPushButton('선택 차량 처음부터');reset.clicked.connect(self.reset)
        for w in (prev,nxt,reset):nav.addWidget(w)
        box.addLayout(nav);root.addWidget(card)
        card,box=panel('2. 현재 상태와 설명');row=QHBoxLayout()
        self.state=QComboBox()
        for code,(name,_) in WORK_STATES.items():self.state.addItem(name,code)
        self.state.currentIndexChanged.connect(self.change_state);row.addWidget(self.state)
        self.detail=QLineEdit();self.detail.setPlaceholderText('직접 입력: 우측 로봇 후퇴 신호 대기 등');row.addWidget(self.detail,1)
        send=QPushButton('상태 전송');send.setObjectName('primary');send.clicked.connect(self.send_current);row.addWidget(send);box.addLayout(row)
        self.detail.returnPressed.connect(self.send_current)
        presets=QHBoxLayout()
        for name,code,text in [('작업 중','RUNNING','선택한 작업을 수행하고 있습니다. [가상 테스트]'),
                               ('조건 대기','BLOCKED','로봇 안전 후퇴 신호를 기다리고 있습니다. [가상 테스트]'),
                               ('오류 발생','ERROR','타이어 파지 실패를 가정한 테스트입니다.'),
                               ('작업 완료','COMPLETE','선택 단계의 작업 완료를 가정한 테스트입니다.')]:
            b=QPushButton(name);b.clicked.connect(lambda checked=False,c=code,t=text:self.preset(c,t));presets.addWidget(b)
        box.addLayout(presets);root.addWidget(card)
        card,box=panel('3. 좌우 장치 독립 조작')
        row=QHBoxLayout();self.actor=QComboBox()
        for key,title in (('ml','좌 장착'),('mr','우 장착'),('fl','좌 체결'),('fr','우 체결'),('rail.left','좌 레일'),('rail.right','우 레일')):self.actor.addItem(title,key)
        row.addWidget(self.actor);self.task_input=QLineEdit('RL 정렬');self.task_input.setPlaceholderText('로봇 작업 설명');row.addWidget(self.task_input,1)
        self.device_state=QComboBox()
        for code,title in (('WAITING','대기'),('RUNNING','작업 중'),('COMPLETE','완료'),('BLOCKED','조건 대기'),('ERROR','오류')):self.device_state.addItem(title,code)
        self.device_state.setCurrentIndex(1);row.addWidget(self.device_state)
        self.rail_pos=QComboBox();self.rail_pos.addItems(['P0','P+','P-']);row.addWidget(self.rail_pos)
        button=QPushButton('장치 반영');button.clicked.connect(self.apply_device);row.addWidget(button);box.addLayout(row)
        box.addWidget(label('레일: 작업 중이면 목적지만, 완료이면 확인 위치를 변경합니다. 다른 쪽 장치는 유지됩니다.','muted'));root.addWidget(card)
        card,box=panel('4. 개별 신호 확인');row=QHBoxLayout();self.signal=QComboBox()
        for b in defaults():
            if not b.id.startswith('wire.'):self.signal.addItem(b.label+'  ['+b.id+']',b.id)
        self.signal.setMinimumWidth(330);row.addWidget(self.signal)
        self.value=QLineEdit('true');self.value.setPlaceholderText('JSON: true / false / 1 / "문자열"');row.addWidget(self.value)
        apply=QPushButton('신호 변경');apply.clicked.connect(self.change_signal);row.addWidget(apply);box.addLayout(row)
        self.signal_result=label('변경한 값은 다음 전체 전송에도 유지됩니다.','muted');box.addWidget(self.signal_result);root.addWidget(card)
        row=QHBoxLayout();self.heartbeat=QCheckBox('1초마다 모든 차량 신호 유지');self.heartbeat.setChecked(True)
        self.heartbeat.toggled.connect(self.heartbeat_changed);row.addWidget(self.heartbeat);row.addStretch()
        self.counter=label('모니터 수신 확인 0건','muted');self.counter.setMinimumWidth(180);row.addWidget(self.counter);root.addLayout(row)
        root.addWidget(label('체크를 끄면 수신 중단을 시험할 수 있습니다. 5초 후 단계가 만료되어 화살표가 사라집니다.\n차량을 추가한 뒤 선택하여 각 차량의 단계를 따로 바꿀 수 있습니다.','muted'))
        root.addStretch();self.timer=QTimer(self);self.timer.setInterval(1000);self.timer.timeout.connect(self.transmit)
        self.reset();self.timer.start()

    def connect_monitor(self):
        if self.socket.state()!=QLocalSocket.LocalSocketState.UnconnectedState:self.socket.abort()
        self.connection.setText('로컬 모니터 연결 중…');self.socket.connectToServer(SERVER_NAME)

    def connected(self):
        self.connection.setText('● 로컬 테스트 연결됨 · 실제 ROS2 아님');self.transmit()

    def disconnected(self):self.connection.setText('연결 해제 · 실제 ROS2 전송 없음')

    def acknowledge(self):
        while self.socket.canReadLine():
            try:
                if json.loads(bytes(self.socket.readLine())).get('accepted'):self.acks+=1
            except ValueError:pass
        self.counter.setText(f'모니터 수신 확인 {self.acks}건')

    def fresh_values(self,key):
        values={b.id:(False if b.mode=='bool' else '') for b in defaults()}
        values.update({'cycle_id':'TEST-'+uuid.uuid4().hex[:8],'vehicle_id':key,
                       'sim.state':'가상 공정 테스트 · 실제 시뮬레이션 상태 아님','central.ready':True})
        return values

    def add_vehicle(self):
        from .fleet import vehicle_color
        from PySide6.QtGui import QColor
        if len(self.cars)>=64:return
        self.vehicle_count+=1;key=f'TEST-CAR-{self.vehicle_count:03d}'
        self.cars[key]=self.fresh_values(key)
        self.vehicle_combo.blockSignals(True);self.vehicle_combo.addItem('● '+key,key)
        self.vehicle_combo.setItemData(self.vehicle_combo.count()-1,QColor(vehicle_color(len(self.cars)-1)),0x9)
        self.vehicle_combo.setCurrentIndex(self.vehicle_combo.count()-1);self.vehicle_combo.blockSignals(False)
        self.values=self.cars[key];self.select_step(0)

    def reset(self):
        key=self.vehicle_combo.currentData()
        if key not in self.cars:self.add_vehicle();return
        self.cars[key]=self.fresh_values(key);self.values=self.cars[key];self.select_step(0)

    def choose_vehicle(self):
        key=self.vehicle_combo.currentData()
        if key not in self.cars:return
        self.values=self.cars[key]
        self.step_index=next((i for i,s in enumerate(STEPS) if s[0]==self.values.get('phase')),0)
        for i,b in enumerate(self.stage_buttons):b.setChecked(i==self.step_index)
        self.state.blockSignals(True);self.state.setCurrentIndex(self.state.findData(self.values.get('central.work_state')));self.state.blockSignals(False)
        self.detail.setText(str(self.values.get('central.detail','')))

    def select_step(self,index):
        self.step_index=index
        for i,b in enumerate(self.stage_buttons):b.setChecked(i==index)
        code,_,desc=STEPS[index];self.values['phase']=code
        self.values['agv.zone']=('입고·B 도킹' if index==0 else '출고 구역' if code=='PLACED' else '충전 구역' if code=='COMPLETE' else 'B 작업 구역')
        self.values['agv.moving']=code in ('WAITING','EXIT','PLACED')
        for key in ('ml','mr','fl','fr'):
            self.values[key+'.task']='대기';self.values[key+'.state']='WAITING'
        pos=('P+' if code=='FRONT_MOUNT' else 'P-' if code=='REAR_FASTEN' else 'P0')
        moving=code in ('RAIL_PLUS','RAIL_ZERO','RAIL_MINUS','EXIT')
        target={'RAIL_PLUS':'P+','RAIL_ZERO':'P0','RAIL_MINUS':'P-','EXIT':'P0'}.get(code,'—')
        for side in ('left','right'):
            self.values['rail.'+side+'.position']='미확인' if moving else pos
            self.values['rail.'+side+'.target']=target
            self.values['rail.'+side+'.state']='RUNNING' if moving else 'COMPLETE'
        for side,wheels in (('l',('FL','RL')),('r',('FR','RR'))):
            for prefix,task in (('m', '전륜 파지' if code=='FRONT_PICK' else '전륜 장착' if code=='FRONT_MOUNT' else '후륜 장착' if code=='PARALLEL' else ''),
                                ('f', '전륜 체결' if code=='PARALLEL' else '너트 재장전' if code=='RELOAD' else '후륜 체결' if code=='REAR_FASTEN' else '')):
                if task:self.values[prefix+side+'.task']=task;self.values[prefix+side+'.state']='RUNNING'
        self.preset('WAITING' if index==0 else 'COMPLETE' if code=='COMPLETE' else 'RUNNING',desc+' [가상 테스트]')

    def preset(self,code,text):
        self.state.blockSignals(True);self.state.setCurrentIndex(self.state.findData(code));self.state.blockSignals(False)
        self.detail.setText(text);self.send_current()

    def change_state(self):self.send_current()

    def apply_device(self):
        actor=self.actor.currentData();state=self.device_state.currentData()
        self.values[actor+'.state']=state
        if actor.startswith('rail.'):
            pos=self.rail_pos.currentText()
            if state=='COMPLETE':self.values[actor+'.position']=pos;self.values[actor+'.target']='—'
            else:self.values[actor+'.target']=pos
        else:self.values[actor+'.task']=self.task_input.text()
        self.transmit()

    def send_current(self):
        self.values['central.work_state']=self.state.currentData();self.values['central.detail']=self.detail.text()
        self.transmit()

    def change_signal(self):
        try:
            value=json.loads(self.value.text())
            if not isinstance(value,(str,bool,int,float,type(None))):raise ValueError('단일 JSON 값이 필요합니다.')
            if isinstance(value,float) and not math.isfinite(value):raise ValueError('유한한 숫자만 허용합니다.')
            key=self.signal.currentData();self.values[key]=value
            if key=='central.detail':self.detail.setText(str(value))
            if key=='central.work_state' and self.state.findData(value)>=0:
                self.state.blockSignals(True);self.state.setCurrentIndex(self.state.findData(value));self.state.blockSignals(False)
            self.signal_result.setText(key+' = '+repr(value));self.transmit()
        except ValueError as exc:self.signal_result.setText('입력 오류: '+str(exc))

    def heartbeat_changed(self,enabled):
        if enabled:self.timer.start();self.transmit()
        else:self.timer.stop()

    def transmit(self):
        if self.socket.state()!=QLocalSocket.LocalSocketState.ConnectedState:return
        for values in self.cars.values():
            packet={'kind':'CN7_LOCAL_TEST_V1','signals':{k.replace('.','_'):v for k,v in values.items()}}
            self.socket.write((json.dumps(packet,ensure_ascii=False,allow_nan=False)+'\n').encode('utf-8'))

    def closeEvent(self,event):self.timer.stop();self.socket.abort();event.accept()

def main():
    import argparse
    parser=argparse.ArgumentParser(description='독립 실행 가상 신호 리모컨 · ROS2 발행 없음')
    parser.add_argument('--connect',action='store_true',help='실행 후 로컬 테스트 모니터에 연결')
    args=parser.parse_args()
    from .ui import configure_fonts
    app=QApplication([]);configure_fonts(app);window=RemoteWindow();window.show()
    # Start-Process Hidden suppresses the first native window; reveal the Qt UI.
    def reveal():window.hide();window.showNormal();window.raise_();window.activateWindow()
    QTimer.singleShot(400,reveal)
    if args.connect:QTimer.singleShot(700,window.connect_monitor)
    raise SystemExit(app.exec())

if __name__=='__main__':main()
