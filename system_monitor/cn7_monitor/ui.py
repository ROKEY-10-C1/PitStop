from __future__ import annotations
from dataclasses import replace
from pathlib import Path
import csv
import json
import os
import platform
import time

from PySide6.QtCore import Qt, QTimer, QRectF
from PySide6.QtGui import QColor, QFont, QFontDatabase, QPainter, QPen
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
    QFileDialog, QFormLayout, QFrame, QGridLayout, QHBoxLayout, QHeaderView,
    QLabel, QLineEdit, QMainWindow, QMessageBox, QPlainTextEdit, QPushButton,
    QScrollArea, QSizePolicy, QSpinBox, QSplitter, QStackedWidget, QTabWidget, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget)

from .model import Binding, CONTEXT_IDS, PHASES, Observation, Store, defaults, leaves, load_config, save_config
from .ros_bridge import RosWorker
from .system import SystemWorker
from .process_view import ProcessTimeline, STEPS, WORK_STATES, resolve_step
from .fleet import Fleet
from .fleet_widgets import FleetTimeline, FactoryMap
from .rail_observer import RailObserver, LABELS
from .cell_progress import CellProgress,TITLES
from .cell_widgets import CellMap,MapFrame,RobotFlows,STATUS_COLORS,STATUS_NAMES
from .actuator_view import ActuatorPage,config_root
from .rail_positions import default_map_config,validate_map_config
from .current_settings import load_current_config,save_current_config,settings_inventory,subscription_inventory,signal_title
from .db_view import DbPage

COLORS = {"UNBOUND":"#64748b","UNKNOWN":"#94a3b8","STALE":"#f59e0b","ERROR":"#fb7185",
          "TRUE":"#34d399","FALSE":"#fbbf24","VALUE":"#60a5fa"}
CSS = """
QMainWindow, QDialog {background:#0b1220; color:#dce5f3;}
QWidget {font-family:'Malgun Gothic','Noto Sans CJK KR','DejaVu Sans';font-size:12px;color:#dce5f3;}
QLabel {background:transparent;}
QFrame#card {background:#121e31;border:1px solid #26354e;border-radius:12px;}
QFrame#stage {background:#121e31;border:1px solid #2a3953;border-radius:10px;}
QLabel#eyebrow {font-size:10px;font-weight:700;color:#7186a5;letter-spacing:2px;}
QLabel#title {font-size:26px;font-weight:700;color:#f1f5f9;}
QLabel#section {font-size:15px;font-weight:700;color:#eef4ff;}
QLabel#muted {color:#8b9db8;}
QLabel#metric {font-size:23px;font-weight:700;color:#eaf2ff;}
QPushButton {background:#192840;border:1px solid #334762;border-radius:7px;padding:8px 14px;}
QPushButton:hover {background:#243954;border-color:#5d83ad;}
QPushButton:disabled {background:#111c2b;color:#4e627c;border-color:#243247;}
QPushButton#primary {background:#2563eb;border-color:#3b82f6;color:white;font-weight:700;}
QPushButton#primary:disabled {background:#111c2b;color:#4e627c;border-color:#243247;}
QLineEdit,QComboBox,QSpinBox,QDoubleSpinBox,QPlainTextEdit {
 background:#0e192a;border:1px solid #33445f;border-radius:6px;padding:6px;selection-background-color:#2563eb;}
QComboBox QAbstractItemView {background:#18283d;selection-background-color:#285289;}
QTabWidget::pane {border:0px;background:#0b1220;}
QTabBar::tab {background:#0b1220;color:#91a5c0;padding:8px 18px;border-bottom:2px solid transparent;}
QTabBar::tab:selected {color:#8abaff;border-bottom:2px solid #60a5fa;}
QTabBar::tab:hover {background:#121e31;}
QTableWidget {background:#111c2d;alternate-background-color:#152237;gridline-color:#24344b;border:1px solid #26354e;border-radius:7px;}
QTableWidget::item {padding:5px;}
QTableWidget::item:selected {background:#21436d;}
QHeaderView::section {background:#1a2a41;color:#9eb2cf;border:0px;border-bottom:1px solid #334762;padding:8px;font-weight:600;}
QScrollArea {border:0px;background:transparent;}
QScrollArea > QWidget > QWidget {background:#0b1220;}
QScrollBar:vertical {background:#0d1828;width:9px;}
QScrollBar::handle:vertical {background:#33465f;border-radius:4px;min-height:25px;}
QToolTip {color:#e5edfa;background:#1d3049;border:1px solid #425c7d;padding:6px;}
"""

def configure_fonts(app):
    if os.name=='nt':
        fonts=Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'
        for name in ('malgun.ttf','malgunbd.ttf'):
            path=fonts/name
            if path.exists():QFontDatabase.addApplicationFont(str(path))
    app.setFont(QFont('Malgun Gothic' if os.name=='nt' else 'Noto Sans CJK KR',10))

def label(text="", name=None):
    w = QLabel(text)
    if name: w.setObjectName(name)
    w.setWordWrap(True)
    return w

def panel(title=None):
    frame = QFrame();frame.setObjectName("card")
    layout = QVBoxLayout(frame);layout.setContentsMargins(18,16,18,16);layout.setSpacing(10)
    if title:layout.addWidget(label(title,"section"))
    return frame, layout

class CompactLabel(QLabel):
    """Keep long live values inside their own row; full value remains in tooltip."""
    def __init__(self,text='',lines=1):
        super().__init__();self.full_text='';self.lines=lines
        self.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Fixed)
        self.setFixedHeight(21*lines);self.setText(text)
    def setText(self,text):
        self.full_text=str(text);self.setToolTip(self.full_text);self.fit_text()
    def fit_text(self):
        parts=self.full_text.splitlines()[:self.lines]
        super().setText('\n'.join(self.fontMetrics().elidedText(x,Qt.TextElideMode.ElideRight,max(20,self.width()-4)) for x in parts))
    def resizeEvent(self,event):
        self.fit_text();super().resizeEvent(event)

def table(headers):
    w=QTableWidget(0,len(headers));w.setHorizontalHeaderLabels(headers)
    w.verticalHeader().setVisible(False);w.setAlternatingRowColors(True)
    w.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    w.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    w.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    w.horizontalHeader().setStretchLastSection(True)
    w.verticalHeader().setDefaultSectionSize(38)
    return w

def set_row(w,row,values,colors=None):
    if row>=w.rowCount():w.setRowCount(row+1)
    for col,value in enumerate(values):
        item=w.item(row,col)
        if item is None:item=QTableWidgetItem();w.setItem(row,col,item)
        item.setText(str(value))
        if colors and col in colors:item.setForeground(QColor(colors[col]))
        item.setToolTip(str(value))

def badge(w,text,color):
    w.setText(text);w.setStyleSheet(f"color:{color};font-weight:600;")

class VehicleView(QWidget):
    """Static process schematic; wheel indicators use only received observations."""
    def __init__(self,store):
        super().__init__();self.store=store;self.setMinimumHeight(220)
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        width,height=self.width(),self.height()
        cx,cy=width/2,height/2
        body=QRectF(cx-70,cy-88,140,176)
        p.setPen(QPen(QColor("#4a6588"),2));p.setBrush(QColor("#1d304a"));p.drawRoundedRect(body,28,28)
        p.setBrush(QColor("#13243a"));p.drawRoundedRect(QRectF(cx-48,cy-45,96,85),16,16)
        p.setPen(QColor("#a8bedb"));p.drawText(QRectF(cx-50,cy-15,100,30),Qt.AlignmentFlag.AlignCenter,"CN7")
        p.setPen(QColor("#6883a7"));p.drawText(QRectF(cx-70,cy-110,140,20),Qt.AlignmentFlag.AlignCenter,"차량 전방 ↑")
        for key,tag,x,y in [("ml","FL",cx-90,cy-55),("mr","FR",cx+90,cy-55),
                             ("ml","RL",cx-90,cy+55),("mr","RR",cx+90,cy+55)]:
            axle="front" if tag.startswith("F") else "rear"
            fastener="fl" if tag.endswith("L") else "fr"
            mount=self.store.status(f"{key}.{axle}")[0]
            fasten=self.store.status(f"{fastener}.{axle}")[0]
            color=COLORS["TRUE"] if fasten=="TRUE" else "#60a5fa" if mount=="TRUE" else "#33465f"
            p.setBrush(QColor(color));p.setPen(Qt.PenStyle.NoPen)
            p.drawRoundedRect(QRectF(x-12,y-23,24,46),6,6)
            p.setPen(QColor("#c5d4e8"))
            tx=x-113 if tag.endswith("L") else x+22
            p.drawText(QRectF(tx,y-20,90,20),Qt.AlignmentFlag.AlignCenter,tag)
            state="체결 완료" if fasten=="TRUE" else "장착 완료" if mount=="TRUE" else "상태 미확인"
            p.setPen(QColor(color if color!="#33465f" else "#8295b0"))
            p.drawText(QRectF(tx-10,y+1,110,22),Qt.AlignmentFlag.AlignCenter,state)
        p.end()

class BindingDialog(QDialog):
    def __init__(self,binding,window):
        super().__init__(window);self.binding=binding;self.window=window;self.result_binding=None
        self.setWindowTitle(f"신호 연결 · {binding.label}");self.resize(680,810)
        outer=QVBoxLayout(self);outer.setSpacing(10)
        outer.addWidget(label(binding.label,"section"))
        outer.addWidget(label("실제 토픽과 필드만 연결합니다. 공용 상태 토픽은 조건으로 차체·공정·구역을 구분하세요.","muted"))
        scroll=QScrollArea();scroll.setWidgetResizable(True);body=QWidget();scroll.setWidget(body)
        body_layout=QVBoxLayout(body);outer.addWidget(scroll,1)
        form=QFormLayout();form.setSpacing(10);body_layout.addLayout(form)
        self.topic=QComboBox();self.topic.setEditable(True)
        self.topic.addItem("")
        self.topic.addItems(sorted(t["name"] for t in window.graph_data.get("topics",[])))
        self.topic.setCurrentText(binding.topic)
        self.typ=QLineEdit(binding.message_type);self.typ.setPlaceholderText("package/msg/Message")
        self.field=QComboBox();self.field.setEditable(True);self.field.addItem(binding.field)
        self.mode=QComboBox();self.mode.addItems(["bool","text"]);self.mode.setCurrentText(binding.mode)
        self.expected=QLineEdit(json.dumps(binding.expected,ensure_ascii=False))
        self.expected.setToolTip('true, false, 1 또는 "COMPLETE"처럼 JSON 값으로 입력')
        self.filters=QPlainTextEdit(json.dumps(binding.filters,ensure_ascii=False,indent=2));self.filters.setFixedHeight(86)
        self.filters.setPlaceholderText('{"cycle_id":"$cycle_id","vehicle_id":"$vehicle_id","zone":2}')
        self.value_map=QPlainTextEdit(json.dumps(binding.value_map,ensure_ascii=False,indent=2));self.value_map.setFixedHeight(65)
        self.value_map.setPlaceholderText('예: {"FRONT_MOUNTING":"ZONE1","PARALLEL_OPERATION":"ZONE2"}')
        self.stale=QDoubleSpinBox();self.stale.setRange(.2,3600);self.stale.setValue(binding.stale_after);self.stale.setSuffix(" 초")
        self.reliability=QComboBox();self.reliability.addItems(["best_effort","reliable"]);self.reliability.setCurrentText(binding.reliability)
        self.durability=QComboBox();self.durability.addItems(["volatile","transient_local"]);self.durability.setCurrentText(binding.durability)
        self.depth=QSpinBox();self.depth.setRange(1,1000);self.depth.setValue(binding.depth)
        self.latch=QCheckBox("완료 이벤트 유지 · 차체/공정 ID 조건 필수");self.latch.setChecked(binding.latch)
        self.json_payload=QCheckBox("문자열 data 안의 JSON을 필드로 해석");self.json_payload.setChecked(binding.json_payload)
        self.enabled=QCheckBox("이 신호 사용");self.enabled.setChecked(binding.enabled)
        for title,w in [("토픽명",self.topic),("메시지 타입",self.typ),("필드 경로",self.field),
                        ("판정 방식",self.mode),("충족 값 JSON",self.expected),("수신 조건 JSON",self.filters),
                        ("값 변환 JSON",self.value_map),("수신 만료",self.stale),("QoS 신뢰성",self.reliability),
                        ("QoS 지속성",self.durability),("QoS depth",self.depth)]:
            form.addRow(title,w)
        body_layout.addWidget(self.latch);body_layout.addWidget(self.json_payload);body_layout.addWidget(self.enabled)
        row=QHBoxLayout();inspect=QPushButton("실제 타입 필드 조회");inspect.clicked.connect(self.inspect)
        row.addWidget(inspect);outer.addLayout(row)
        self.help=label("필드 예: data / status.done / wheels[0].mounted. 빈 토픽·타입은 미연결입니다.","muted");outer.addWidget(self.help)
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Save|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept_values);buttons.rejected.connect(self.reject);outer.addWidget(buttons)
        self.topic.currentTextChanged.connect(self.topic_selected)
        self.field_timer=QTimer(self);self.field_timer.setInterval(500)
        self.field_timer.timeout.connect(self.refresh_fields);self.field_timer.start()

    def topic_selected(self,topic):
        found=next((t for t in self.window.graph_data.get("topics",[]) if t["name"]==topic),None)
        if found and len(found["types"])==1:self.typ.setText(found["types"][0])

    def inspect(self):
        typ=self.typ.text().strip()
        if self.window.worker and self.window.worker.isRunning():
            self.window.worker.inspect_type(typ)
            self.help.setText("타입 조회 요청됨 · 결과가 도착하면 필드 목록이 자동으로 갱신됩니다.")
        else:self.help.setText("ROS2 연결 후 조회할 수 있습니다. 필드 경로는 직접 입력할 수도 있습니다.")
        self.refresh_fields()

    def refresh_fields(self):
        typ=self.typ.text().strip()
        fields=[]
        for (topic,kind),payload in self.window.latest_payloads.items():
            if topic==self.topic.currentText() and kind==typ:
                if self.json_payload.isChecked():
                    try:payload=json.loads(payload["data"])
                    except Exception:continue
                fields.extend(path for path,_ in leaves(payload))
        cached=self.window.interfaces.get(typ,{})
        fields.extend(x["path"] for x in cached.get("fields",[]))
        fields=sorted(set(fields))
        if fields!=getattr(self,'_fields',None):
            self._fields=fields
            old=self.field.currentText();self.field.clear();self.field.addItems(fields)
            self.field.setCurrentText(old)

    def accept_values(self):
        try:
            new=replace(self.binding,topic=self.topic.currentText().strip(),message_type=self.typ.text().strip(),
                        field=self.field.currentText().strip(),mode=self.mode.currentText(),
                        expected=json.loads(self.expected.text()),filters=json.loads(self.filters.toPlainText()),
                        value_map=json.loads(self.value_map.toPlainText()),stale_after=self.stale.value(),
                        latch=self.latch.isChecked(),reliability=self.reliability.currentText(),
                        durability=self.durability.currentText(),depth=self.depth.value(),
                        json_payload=self.json_payload.isChecked(),enabled=self.enabled.isChecked())
            new.validate();self.result_binding=new;self.accept()
        except Exception as exc:QMessageBox.warning(self,"설정 확인",str(exc))

class CurrentBindingDialog(QDialog):
    def __init__(self,binding,parent):
        super().__init__(parent);self.binding=binding;self.result_binding=None
        self.setWindowTitle('현재 공정 신호 연결');self.resize(610,480)
        outer=QVBoxLayout(self);outer.addWidget(label(signal_title(binding),'section'));outer.addWidget(label(binding.id,'muted'))
        outer.addWidget(label('실제로 사용하는 토픽·필드·QoS만 설정합니다. 공정 의미는 로봇 명령/응답 규격으로 해석합니다.','muted'))
        form=QFormLayout();form.setSpacing(12);outer.addLayout(form)
        self.topic=QLineEdit(binding.topic);self.typ=QLineEdit(binding.message_type);self.field=QLineEdit(binding.field)
        self.reliability=QComboBox();self.reliability.addItems(['best_effort','reliable']);self.reliability.setCurrentText(binding.reliability)
        self.durability=QComboBox();self.durability.addItems(['volatile','transient_local']);self.durability.setCurrentText(binding.durability)
        self.depth=QSpinBox();self.depth.setRange(1,1000);self.depth.setValue(binding.depth)
        self.enabled=QCheckBox('이 공정 신호 사용');self.enabled.setChecked(binding.enabled)
        for title,widget in (('토픽',self.topic),('메시지 타입',self.typ),('메시지 내 필드',self.field),('QoS 신뢰성',self.reliability),('QoS 지속성',self.durability),('QoS 큐 크기',self.depth)):
            form.addRow(title,widget)
        outer.addWidget(self.enabled);outer.addStretch()
        buttons=QDialogButtonBox(QDialogButtonBox.StandardButton.Ok|QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept_values);buttons.rejected.connect(self.reject);outer.addWidget(buttons)
    def accept_values(self):
        try:
            b=replace(self.binding,topic=self.topic.text().strip(),message_type=self.typ.text().strip(),field=self.field.text().strip(),
                      reliability=self.reliability.currentText(),durability=self.durability.currentText(),depth=self.depth.value(),enabled=self.enabled.isChecked(),
                      mode='text',filters={},value_map={},json_payload=False,latch=False)
            b.validate();self.result_binding=b;self.accept()
        except ValueError as exc:QMessageBox.warning(self,'신호 설정 확인',str(exc))

class MainWindow(QMainWindow):
    def __init__(self,config_path,*,auto_connect=True,db_url=None):
        os.environ.setdefault('ROS_DOMAIN_ID',os.getenv('CN7_ROS_DOMAIN','102'))
        super().__init__();self.config_path=Path(config_path);self.worker=None
        self.test_mode=False;self.test_receiver=None;self.test_received=0
        self.graph_data={"topics":[],"nodes":[]};self.latest_payloads={};self.interfaces={}
        self.topic_stats={};self.subscription_status={};self.dropped=0;self.total_received=0
        self.connection="DISCONNECTED";self.connection_text="ROS2 연결 전"
        self.local_metrics={};self.last_event_count=0;self.last_signal_filter=""
        self.bindings=load_current_config(self.config_path,migrate=True)
        self.store=Store(self.bindings);self.shared_store=Store(self.bindings);self.fleet=Fleet(self.bindings);self.rail_observer=RailObserver(self.bindings);self.cell_progress=CellProgress(self.bindings);self.logging_path=None
        self.setWindowTitle("CN7 중앙 시스템 모니터");self.setMinimumSize(1120,820)
        screen=QApplication.primaryScreen()
        available=screen.availableGeometry() if screen else QRectF(0,0,1536,960)
        self.resize(max(1120,min(1480,int(available.width())-32)),max(740,min(900,int(available.height())-56)))
        self.setStyleSheet(CSS)
        root=QWidget();self.setCentralWidget(root);layout=QVBoxLayout(root);layout.setContentsMargins(16,10,16,8);layout.setSpacing(6)
        self.header_widget=QWidget();header=QHBoxLayout(self.header_widget);header.setContentsMargins(0,0,0,0);left=QVBoxLayout()
        left.addWidget(label("CN7  /  OPERATIONS","eyebrow"));left.addWidget(label("중앙 시스템 모니터","title"))
        header.addLayout(left);header.addStretch()
        self.developer_button=QPushButton("개발자 페이지")
        self.developer_button.clicked.connect(self.toggle_developer_page)
        header.addWidget(self.developer_button)
        self.connection_label=label("● 연결 전");header.addWidget(self.connection_label)
        self.connect_button=QPushButton("ROS2 연결");self.connect_button.setObjectName("primary")
        self.connect_button.clicked.connect(self.connect_ros);header.addWidget(self.connect_button)
        self.disconnect_button=QPushButton("연결 해제");self.disconnect_button.setEnabled(False)
        self.disconnect_button.clicked.connect(self.disconnect_ros);header.addWidget(self.disconnect_button)
        self.test_button=QPushButton("로컬 테스트 켜기");self.test_button.clicked.connect(self.toggle_test)
        header.addWidget(self.test_button);layout.addWidget(self.header_widget)
        self.note=label("수신 모니터 · 공정/장치 명령은 발행하지 않습니다. 미수신 값을 정상·완료로 추정하지 않습니다.","muted")
        self.note.hide()
        self.tabs=QTabWidget()
        self.page_stack=QStackedWidget();self.page_stack.addWidget(self.tabs)
        layout.addWidget(self.page_stack,1)
        self.build_overview();self.build_explorer();self.build_system()
        self.db_page=DbPage(db_url);self.db_page.setParent(self);self.db_page.hide()
        self.build_settings()
        self.actuator_page=ActuatorPage(self);self.page_stack.addWidget(self.actuator_page)
        self.actuator_page.set_db_url(self.db_page.url_edit.text())
        self.db_page.url_edit.textChanged.connect(self.actuator_page.set_db_url)
        self.cell_progress=self.make_cell_progress(self.bindings)
        self.refresh_settings()
        self.actuator_page.reconnectRequested.connect(self.reconnect_actuator)
        self.actuator_page.adminRequested.connect(self.show_admin_page)
        self.footer=label("","muted");self.footer.hide()
        self.system_worker=SystemWorker();self.system_worker.metrics.connect(self.on_metrics);self.system_worker.start()
        self.timer=QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(200)
        if auto_connect:QTimer.singleShot(100,self.connect_ros)

    def show_developer_page(self):
        self.page_stack.setCurrentWidget(self.actuator_page)
        self.developer_button.setText("관리자 페이지")
        self.header_widget.hide()
        self.centralWidget().layout().setContentsMargins(0,0,0,0)

    def show_admin_page(self):
        self.tabs.setCurrentWidget(self.overview_page)
        self.page_stack.setCurrentWidget(self.tabs)
        self.developer_button.setText("개발자 페이지")
        self.header_widget.show()
        self.centralWidget().layout().setContentsMargins(16,10,16,8)

    def toggle_developer_page(self):
        if self.page_stack.currentWidget() is self.actuator_page:
            self.show_admin_page()
        else:
            self.show_developer_page()

    def build_overview(self):
        page=QWidget();outer=QVBoxLayout(page);outer.setContentsMargins(0,5,0,0);outer.setSpacing(7)
        self.cell_identity=CompactLabel('단일 차량 · 도킹 전 전륜 파지 신호 대기');self.cell_identity.setStyleSheet('font-size:12px;color:#afc3df;');self.cell_identity.hide()
        top=QHBoxLayout();top.setSpacing(8);self.side_widgets={}
        for side,side_title in (('left','좌측'),('right','우측')):
            card,box=panel(side_title+' 로봇 실시간 상태');box.setContentsMargins(12,10,12,10);box.setSpacing(7)
            for kind,title in (('mount','장착 로봇팔'),('fasten','체결 로봇팔')):
                actor=kind+'_'+side;section=QFrame();section.setObjectName('robotStatusCard')
                section.setStyleSheet('QFrame#robotStatusCard{background:#0e192a;border:1px solid #293d56;border-radius:10px;}')
                v=QGridLayout(section);v.setContentsMargins(14,12,14,12);v.setHorizontalSpacing(10);v.setVerticalSpacing(8)
                v.setColumnStretch(0,5);v.setColumnStretch(1,5)
                def field(text,style,right=False):
                    widget=label(text);widget.setMinimumWidth(0);widget.setSizePolicy(QSizePolicy.Policy.Ignored,QSizePolicy.Policy.Preferred)
                    widget.setStyleSheet(style);widget.setAlignment(Qt.AlignmentFlag.AlignVCenter|(Qt.AlignmentFlag.AlignRight if right else Qt.AlignmentFlag.AlignLeft));return widget
                name=field(title,'font-size:14px;font-weight:700;')
                ident=field(actor,'font-size:10px;color:#7d94b2;',True)
                ident.hide();section.setToolTip(actor)
                phase=field('작업 신호 대기','font-size:24px;font-weight:700;color:#eff6ff;')
                phase.setMaximumHeight(48)
                detail=field('대상 미확인','font-size:12px;color:#9fb6d0;')
                detail.setMaximumHeight(26)
                status=field('미수신','font-size:11px;font-weight:700;')
                status.setFixedSize(84,28);status.setAlignment(Qt.AlignmentFlag.AlignCenter);status.setWordWrap(False)
                signal=field('● 신호 미수신','font-size:11px;color:#8299b9;')
                age=field('마지막 수신 없음','font-size:10px;color:#8299b9;',True)
                v.addWidget(name,0,0);v.addWidget(status,0,1,Qt.AlignmentFlag.AlignRight)
                v.addWidget(phase,1,0,1,2);v.addWidget(detail,2,0,1,2)
                v.addWidget(signal,3,0,Qt.AlignmentFlag.AlignBottom);v.addWidget(age,3,1,Qt.AlignmentFlag.AlignBottom)
                v.setRowStretch(3,1)
                self.side_widgets[actor]=dict(phase=phase,status=status,detail=detail,age=age,name=name,ident=ident,signal=signal)
                box.addWidget(section,1)
            if side=='left':top.addWidget(card,1)
            else:right_card=card
        map_card=MapFrame();map_box=QVBoxLayout(map_card);map_box.setContentsMargins(8,8,8,8);map_box.setSpacing(4)
        map_title=label('장착 구역 · 레일 셀 지도','section');map_title.setAlignment(Qt.AlignmentFlag.AlignCenter);map_box.addWidget(map_title)
        self.factory_map=CellMap();map_box.addWidget(self.factory_map,1)
        top.addWidget(map_card);top.addWidget(right_card,1);outer.addLayout(top,1)
        card,box=panel();box.setContentsMargins(8,5,8,5);box.setSpacing(1)
        self.robot_flows=RobotFlows();box.addWidget(self.robot_flows);outer.addWidget(card)
        self.cell_note=CompactLabel('한쪽 시작 → 작업 중 / 양쪽 완료 → 완료 · 도킹과 출고는 공통 신호');self.cell_note.setStyleSheet('font-size:11px;color:#8da6c6;');self.cell_note.hide()
        self.overview_page=page;self.tabs.addTab(page,'공정 개요')

    def apply_observation(self,topic,typ,data,stamp):
        if not self.test_mode:self.cell_progress.apply(topic,typ,data,stamp)
        if not self.test_mode and self.rail_observer.handles(topic,typ):
            self.rail_observer.apply(topic,typ,data,stamp)
        matching=[b for b in self.fleet.bindings if not b.id.startswith('wire.') and b.configured and (b.topic,b.message_type)==(topic,typ)]
        if not matching:return
        self.shared_store.apply(topic,typ,data,stamp)
        if matching and all(b.group in ('시스템','컨베이어') for b in matching):return
        record=self.fleet.apply(topic,typ,data,stamp)
        if record:self.store=record.store
        elif not record and self.fleet.reason:
            if not self.store.events or self.store.events[0]['message']!=self.fleet.reason:
                self.store.event('WARN','차량 식별',self.fleet.reason)

    def reset_fleet(self,bindings):
        self.fleet=Fleet(bindings);self.rail_observer=RailObserver(bindings)
        self.cell_progress=self.make_cell_progress(defaults() if self.test_mode else bindings)
        self.store=Store(bindings);self.shared_store=Store(bindings)

    def make_cell_progress(self,bindings):
        self.map_config_path=config_root()/'rail_map.json';error=None;cfg=default_map_config()
        try:
            self.map_config_path.parent.mkdir(parents=True,exist_ok=True)
            if not self.map_config_path.exists():self.map_config_path.write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf-8')
            cfg=validate_map_config(json.loads(self.map_config_path.read_text(encoding='utf-8-sig')))
        except (OSError,ValueError,TypeError,KeyError) as exc:
            error='지도 위치 설정 오류 · 위치 표시 중지: '+str(exc)
        hub=getattr(getattr(self,'actuator_page',None),'hub',None)
        feedback_cfg=hub.config if hub and not self.test_mode else None
        return CellProgress(bindings,map_config=cfg,feedback_config=feedback_cfg,position_error=error)

    def refresh_overview(self,now):
        data=self.cell_progress.snapshot(now)
        identity=data['identity'];who=('차량 '+identity[1]+' · '+identity[0]+' · 사이클 '+identity[2]) if identity else '차량 미식별 · 도킹 전 관측'
        common='출고 시작 확인' if data['departed'] else '출발 준비 완료' if data['undocked'] else '도킹 완료' if data['docked'] else '도킹 대기'
        self.cell_identity.setText(('로컬 테스트 · ' if self.test_mode else '')+who+'  |  '+common+('  |  마지막 관측 · /clock 미수신 또는 중단' if data['stale'] else ''))
        for actor,fields in self.side_widgets.items():
            d=data['devices'][actor];stage=d['stage'];side=actor.split('_')[1]
            fields['phase'].setText(TITLES.get(stage,'작업 신호 대기'))
            code=data['stages'][stage]['sides'][side] if stage else 'WAITING'
            text=STATUS_NAMES[code]
            if d['status']=='COMPLETE' and code=='RUNNING':text='다음 동작 대기'
            if data['conflict']:text='식별 충돌';code='ERROR'
            badge_bg={'WAITING':'#26354a','RUNNING':'#176b58','COMPLETE':'#194c42','BLOCKED':'#664f25','ERROR':'#6c3042'}[code]
            fields['status'].setStyleSheet('font-size:11px;font-weight:700;color:#e6f2ff;background:'+badge_bg+';border-radius:7px;padding:3px;')
            fields['status'].setText('진행 중' if text=='작업 중' else text)
            wheel={'FL':'좌측 전륜','RL':'좌측 후륜','FR':'우측 전륜','RR':'우측 후륜'}.get(d['wheel'],'대상 미확인')
            fields['detail'].setText(wheel);fields['detail'].setToolTip(d['detail'])
            observed=d['last'] is not None;fresh=observed and not data['stale']
            fields['signal'].setText('● 신호 수신 중' if fresh else '● 마지막 관측' if observed else '● 신호 미수신')
            fields['signal'].setStyleSheet('font-size:11px;color:'+('#5fd3b1' if fresh else '#8299b9')+';')
            age='없음' if not observed else f"{max(0,now-d['last']):.1f}초 전"
            fields['age'].setText('마지막 수신: '+age)
        self.factory_map.set_observation(data);self.robot_flows.set_observation(data)
        self.cell_note.setText(('식별 충돌 · ' if data['conflict'] else '')+data['note'])

    def build_explorer(self):
        page=QWidget();v=QVBoxLayout(page);v.setContentsMargins(0,16,0,0)
        row=QHBoxLayout();row.addWidget(label("ROS2 그래프에서 찾은 실제 토픽","section"));row.addStretch()
        inspect=QPushButton("메시지 구조 조회");inspect.clicked.connect(self.inspect_topic);row.addWidget(inspect);v.addLayout(row)
        self.topic_table=table(["토픽","메시지 타입","발행 노드 수","수신 메시지 수","마지막 수신"])
        self.topic_table.setColumnWidth(0,320);self.topic_table.setColumnWidth(1,320)
        self.topic_table.itemSelectionChanged.connect(self.show_topic)
        self.schema_view=QPlainTextEdit(self);self.schema_view.setReadOnly(True);self.schema_view.hide()
        self.payload_view=QPlainTextEdit(self);self.payload_view.setReadOnly(True);self.payload_view.hide()
        v.addWidget(self.topic_table,1)
        self.topic_keys=[];self.explorer_page=page;self.tabs.addTab(page,"토픽 탐색")

    def build_system(self):
        page=QWidget();v=QVBoxLayout(page);v.setContentsMargins(0,16,0,0);v.setSpacing(14)
        v.addWidget(label("UI를 실행한 PC의 실제 자원과 ROS2 연결 상태","section"))
        grid=QGridLayout();self.system_labels={}
        for i,(key,title) in enumerate([("cpu","CPU"),("ram","RAM"),("gpu","GPU / VRAM"),("ros","ROS2 연결"),
                                        ("domain","ROS 네트워크 환경"),("queue","수신 처리"),("sim","시뮬레이션 상태"),("conv","컨베이어 자체 제어")]):
            card,box=panel(title);value=label("미수신");box.addWidget(value);grid.addWidget(card,i//2,i%2);self.system_labels[key]=value
        v.addLayout(grid);self.nodes_view=QPlainTextEdit();self.nodes_view.setReadOnly(True);self.nodes_view.setPlaceholderText("ROS2 연결 후 발견한 노드")
        v.addWidget(self.nodes_view,1)
        v.addWidget(label("GPU·CPU 수치는 이 PC 기준입니다. 다른 PC에서 실행하는 Isaac Sim의 자원·실시간 배율을 대신 추정하지 않습니다.","muted"))
        self.tabs.addTab(page,"시스템")

    def build_settings(self):
        page=QWidget();v=QVBoxLayout(page);v.setContentsMargins(0,16,0,0);v.setSpacing(12)
        row=QHBoxLayout();open_button=QPushButton("공정 신호 설정 파일 열기");open_button.clicked.connect(self.open_config)
        apply=QPushButton("저장하고 ROS2 재연결");apply.setObjectName("primary");apply.clicked.connect(self.apply_config)
        row.addWidget(open_button)
        map_settings=QPushButton('지도 위치 설정 파일 열기')
        analysis_settings=QPushButton('로봇 수집 설정 파일 열기')
        def open_file(path):
            from PySide6.QtCore import QUrl
            from PySide6.QtGui import QDesktopServices
            QDesktopServices.openUrl(QUrl.fromLocalFile(str(path)))
        map_settings.clicked.connect(lambda:open_file(self.map_config_path))
        analysis_settings.clicked.connect(lambda:open_file(self.actuator_page.config_path))
        row.addWidget(analysis_settings);row.addWidget(map_settings);row.addStretch();row.addWidget(apply);v.addLayout(row)
        self.config_label=label(str(self.config_path),'muted');v.addWidget(self.config_label)
        self.collection_config_label=label('','muted');self.collection_config_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse);v.addWidget(self.collection_config_label)
        self.settings_summary=label('','section');v.addWidget(self.settings_summary)
        v.addWidget(label('공정 신호: 더블클릭해서 편집 / 위치·관절·이벤트: 수집 설정 파일에서 편집. 저장·재연결하면 두 설정을 함께 다시 읽습니다.','muted'))
        self.settings_table=table(['사용처','신호 이름','토픽','메시지 타입','읽는 내용','적용 QoS','설정 원본'])
        for col,width in [(0,170),(1,210),(2,260),(3,210),(4,180),(5,200),(6,190)]:self.settings_table.setColumnWidth(col,width)
        self.settings_table.verticalHeader().setDefaultSectionSize(54)
        self.settings_table.setTextElideMode(Qt.TextElideMode.ElideNone)
        self.settings_table.setStyleSheet('QTableWidget::item{padding:3px;} QHeaderView::section{padding:6px;}')
        self.settings_table.cellDoubleClicked.connect(self.edit_current_setting)
        v.addWidget(self.settings_table);self.refresh_settings()
        v.addWidget(label('목록은 불러온 설정을 기준으로 한 다음 연결의 구독 목록입니다. 파일을 수정한 후에는 저장·재연결해야 실제 수신에 적용됩니다. 옛 구역 1·2·3 및 다중 차량용 신호는 제외했습니다.','muted'))
        self.settings_page=page;self.tabs.addTab(page,'연결 설정')

    def current_subscription_inputs(self):
        page=getattr(self,'actuator_page',None)
        if page is not None:analysis=page.bindings()
        else:
            from .actuator_web.live import subscriptions,default_config
            analysis=subscriptions(default_config())
        positions=self.cell_progress.position_tracker.bindings
        return positions,analysis

    def refresh_settings(self):
        positions,analysis=self.current_subscription_inputs()
        self.settings_rows=settings_inventory(self.bindings,positions,analysis)
        effective=subscription_inventory(self.bindings,positions,analysis)
        self.settings_summary.setText(f'현재 공정 신호 17개 · 위치·분석 포함 구독 {len(effective)}개 (중복 제외)')
        self.collection_config_label.setText('로봇 수집: '+str(config_root()/'actuator_topics.json')+'\n지도 기준 좌표: '+str(config_root()/'rail_map.json'))
        self.settings_table.setRowCount(len(self.settings_rows))
        for row,item in enumerate(self.settings_rows):
            b=item['binding'];field=b.field
            if b.id.startswith('map.'):
                actor=b.id[4:];field='data → JSON '+self.cell_progress.position_tracker.config['actors'][actor]['offset_field']
            elif b.topic.endswith('/joint_states'):field='name / position / velocity / effort'
            source='bindings.json' if item['edit_id'] else 'actuator_topics.json'
            if item['edit_id'] and '액추에이터 수집' in item['sources']:source+=' + 수집 설정'
            title=signal_title(b)+('\n'+b.id if item['edit_id'] else '')
            set_row(self.settings_table,row,['\n'.join(item['sources'])+(' (사용 안 함)' if not item['active'] else ''),title,b.topic or '미연결',b.message_type or '미설정',field,
                f'{b.reliability} / {b.durability}\ndepth {b.depth}',source])
            for col in range(7):self.settings_table.item(row,col).setToolTip(self.settings_table.item(row,col).text())

    def edit_current_setting(self,row,column):
        item=self.settings_rows[row]
        if item['edit_id']:return self.edit_binding(item['edit_id'])
        from PySide6.QtCore import QUrl
        from PySide6.QtGui import QDesktopServices
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.actuator_page.config_path)))

    def connect_ros(self):
        if self.test_mode:return
        if self.worker and self.worker.isRunning():return
        self.reset_fleet(self.bindings)
        self.refresh_settings()
        self.latest_payloads={};self.graph_data={"topics":[],"nodes":[]};self.topic_stats={}
        self.subscription_status={};self.total_received=0;self.dropped=0
        try:self.actuator_page.begin_connection()
        except Exception as exc:
            self.on_health('ERROR','분석 수집 준비 오류: '+str(exc));return
        positions,analysis=self.current_subscription_inputs()
        effective=subscription_inventory(self.bindings,positions,analysis)
        self.worker=RosWorker([item['binding'] for item in effective]);self.worker.health.connect(self.on_health)
        self.worker.graph.connect(self.on_graph);self.worker.interface.connect(self.on_interface)
        self.worker.finished.connect(self.worker_finished);self.worker.start()
        self.connect_button.setEnabled(False);self.disconnect_button.setEnabled(True)
        self.on_health("CONNECTING","ROS2 연결 중")

    def disconnect_ros(self):
        if self.worker:self.worker.stop()
        self.disconnect_button.setEnabled(False)

    def worker_finished(self):
        if self.test_mode:return
        self.connect_button.setEnabled(True);self.disconnect_button.setEnabled(False)
        if self.connection not in ("ERROR","DISCONNECTED"):self.on_health("DISCONNECTED","ROS2 실행 종료")
        last_cell=self.cell_progress;self.reset_fleet(self.bindings);self.cell_progress=last_cell;self.cell_progress.mark_connection(False)
        self.store.invalidate("연결 종료 · 현재 상태 불명")
        for key in CONTEXT_IDS:
            self.store.states[key].received=None

    def on_health(self,state,text):
        if self.test_mode:return
        self.connection=state;self.connection_text=text
        self.cell_progress.mark_connection(state=='CONNECTED')
        self.actuator_page.health(state,text)
        self.store.event("ERROR" if state=="ERROR" else "INFO","연결",text)
        self.connection_label.setToolTip(text)

    def on_graph(self,data):
        self.graph_data=data
        self.nodes_view.setPlainText("발견한 ROS2 노드\n\n"+"\n".join(data["nodes"]))
        current=self.selected_topic()
        self.topic_keys=[]
        self.topic_table.setRowCount(0)
        for topic in data["topics"]:
            for typ in topic["types"]:
                self.topic_keys.append((topic["name"],typ));row=len(self.topic_keys)-1
                set_row(self.topic_table,row,[topic["name"],typ,len(topic["publishers"]),"0","—"])
                if self.topic_keys[-1]==current:self.topic_table.selectRow(row)

    def on_interface(self,typ,data):
        self.interfaces[typ]=data
        self.show_topic()

    def on_metrics(self,data):self.local_metrics=data

    def reconnect_actuator(self):
        if self.test_mode:
            QMessageBox.information(self,'실제 ROS2 수집','먼저 위쪽의 로컬 테스트를 종료한 뒤 다시 연결하세요.');return
        if getattr(self,'_lab_reconnecting',False):return
        try:self.actuator_page.read_config()
        except Exception as exc:QMessageBox.warning(self,'수집 설정 오류',str(exc));return
        self._lab_reconnecting=True
        if self.worker:self.worker.stop()
        def finish():
            if self.worker and self.worker.isRunning():QTimer.singleShot(100,finish);return
            self._lab_reconnecting=False
            try:self.actuator_page.reload_config();self.refresh_settings();self.connect_ros()
            except Exception as exc:QMessageBox.warning(self,'수집 설정 오류',str(exc))
        QTimer.singleShot(100,finish)

    def selected_topic(self):
        row=self.topic_table.currentRow()
        return self.topic_keys[row] if 0<=row<len(self.topic_keys) else None

    def inspect_topic(self):
        key=self.selected_topic()
        if key and self.worker and self.worker.isRunning():self.worker.inspect_type(key[1])

    def probe_topic(self):
        key=self.selected_topic()
        if key and self.worker and self.worker.isRunning():
            self.worker.probe(*key);self.worker.inspect_type(key[1])
            self.store.event("INFO","토픽 탐색",f"{key[0]} 15초 실제 관측 요청")

    def show_topic(self):
        key=self.selected_topic()
        if not key:return
        topic,typ=key
        graph=next((x for x in self.graph_data["topics"] if x["name"]==topic),{})
        info={"topic":topic,"type":typ,"publishers":graph.get("publishers",[]),
              "interface":self.interfaces.get(typ,{"안내":"메시지 구조 조회를 누르세요."})}
        self.schema_view.setPlainText(json.dumps(info,ensure_ascii=False,indent=2,default=str))
        payload=self.latest_payloads.get(key)
        self.payload_view.setPlainText(json.dumps(payload,ensure_ascii=False,indent=2,default=str) if payload is not None else "실제 메시지 미수신")

    def edit_binding(self,key):
        if self.test_mode:
            QMessageBox.information(self,'로컬 테스트','테스트 중에는 가상 신호 연결을 사용합니다. 실제 설정을 바꾸려면 테스트를 종료하세요.');return
        b=next(b for b in self.bindings if b.id==key)
        dialog=CurrentBindingDialog(b,self) if key.startswith('wire.') else BindingDialog(b,self)
        if dialog.exec():
            self.bindings=[dialog.result_binding if x.id==key else x for x in self.bindings]
            self.refresh_settings()
            self.config_label.setText(str(self.config_path)+"  · 변경 사항 저장/재연결 필요")

    def apply_config(self):
        if self.test_mode:return
        try:self.actuator_page.read_config();save_current_config(self.config_path,self.bindings)
        except Exception as exc:QMessageBox.warning(self,"설정 저장 실패",str(exc));return
        if getattr(self, '_reconnecting', False):return
        if self.worker and self.worker.isRunning():
            self._reconnecting=True
            self.worker.stop()
            self._restart_timer=QTimer(self);self._restart_timer.setInterval(100)
            def restart():
                if not self.worker.isRunning():
                    self._restart_timer.stop();self._reconnecting=False;self.apply_current_sources()
            self._restart_timer.timeout.connect(restart);self._restart_timer.start()
        else:
            self.apply_current_sources()
        self.config_label.setText(str(self.config_path))

    def apply_current_sources(self):
        try:self.actuator_page.reload_config();self.connect_ros()
        except Exception as exc:QMessageBox.warning(self,'연결 설정 적용 실패',str(exc))

    def open_config(self):
        path,_=QFileDialog.getOpenFileName(self,"연결 설정 열기",str(self.config_path.parent),"JSON (*.json)")
        if not path:return
        try:bindings=load_current_config(path)
        except Exception as exc:QMessageBox.warning(self,"설정 오류",str(exc));return
        self.bindings=bindings;self.config_path=Path(path);self.refresh_settings()
        self.config_label.setText(str(self.config_path)+" · 저장/재연결 필요")

    def save_as(self):
        path,_=QFileDialog.getSaveFileName(self,"설정 사본 저장",str(self.config_path),"JSON (*.json)")
        if not path:return
        try:save_current_config(path,self.bindings);self.config_path=Path(path);self.config_label.setText(path)
        except Exception as exc:QMessageBox.warning(self,"설정 저장 실패",str(exc))

    def export_snapshot(self):
        path,_=QFileDialog.getSaveFileName(self,"관측 스냅샷 저장","cn7_observations.json","JSON (*.json)")
        if not path:return
        now=time.monotonic()
        data={"kind":"local_test_snapshot" if self.test_mode else "observed_snapshot","connection":self.connection,"signals":[
            {"id":b.id,"status":self.store.status(b.id,now)[0],"value":self.store.states[b.id].value,
             "age_seconds":now-self.store.states[b.id].received if self.store.states[b.id].received is not None else None,
             "error":self.store.states[b.id].error} for b in self.store.bindings],"events":list(self.store.events)}
        try:Path(path).write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding="utf-8")
        except OSError as exc:QMessageBox.warning(self,"저장 실패",str(exc))

    def refresh(self):
        now=time.monotonic()
        if self.worker and not self.test_mode:
            items,self.topic_stats,self.dropped,self.total_received,self.subscription_status=self.worker.drain()
            if self.actuator_page.hub:self.actuator_page.hub.upstream_dropped=self.dropped
            for kind,topic,typ,data,stamp in items:
                if kind=="message":
                    self.latest_payloads[(topic,typ)]=data
                    if self.connection=='CONNECTED':
                        self.actuator_page.observe(topic,typ,data,stamp)
                        self.apply_observation(topic,typ,data,stamp)
                else:
                    self.store.event("ERROR",topic,str(data))
                    affected=[self.store,self.shared_store]+[r.store for r in self.fleet.vehicles.values()]
                    for target in {id(s):s for s in affected}.values():
                        for b in target.bindings:
                            if b.configured and (b.topic,b.message_type)==(topic,typ):
                                old=target.states[b.id]
                                target.states[b.id]=Observation(count=old.count,error=str(data))
        self.store.expire_context(now)
        self.connection_label.setText({"CONNECTED":"● ROS2 연결됨","CONNECTING":"● 연결 중",
                                       "ERROR":"● ROS2 연결 오류","DISCONNECTED":"● 연결 해제","LOCAL_TEST":"● 가상 신호 테스트"}.get(self.connection,self.connection))
        self.connection_label.setStyleSheet("color:"+("#34d399" if self.connection=="CONNECTED" else "#fb7185" if self.connection=="ERROR" else "#94a3b8"))
        def text(key):
            state,value=(self.shared_store if key.startswith(('sim.','conv.')) else self.store).status(key,now)
            return value if state=="VALUE" else "미수신" if state in ("UNKNOWN","UNBOUND") else value
        self.refresh_overview(now)
        for i,key in enumerate(self.topic_keys):
            stat=self.topic_stats.get(key,{})
            self.topic_table.item(i,3).setText(str(stat.get("count",0)))
            self.topic_table.item(i,4).setText(f"{now-stat['last']:.1f}s 전" if "last" in stat else "미수신")
        if self.tabs.currentIndex()==self.tabs.indexOf(self.explorer_page):self.show_topic()
        m=self.local_metrics
        self.system_labels["cpu"].setText(f"{m['cpu']:.1f} %" if m.get("cpu") is not None else "측정 대기")
        self.system_labels["ram"].setText(f"{m['ram']:.1f} %  ·  {m.get('ram_used_gb',0):.1f} GiB" if m.get("ram") is not None else "측정 대기")
        self.system_labels["gpu"].setText("\n".join(f"GPU {i}: {g['util']:.0f}% · VRAM {g['used']:.0f}/{g['total']:.0f} MiB"
                                          for i,g in enumerate(m["gpu"])) if m.get("gpu") else "GPU 측정 불가 · nvidia-smi / 드라이버 확인")
        self.system_labels["ros"].setText(self.connection_text)
        self.system_labels["domain"].setText(f"ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID','0')} · RMW={os.getenv('RMW_IMPLEMENTATION','기본값')}\n호스트 {platform.node()}")
        self.system_labels["queue"].setText(f"누적 수신 {self.total_received}개 · 처리 큐 손실 {self.dropped}개")
        self.system_labels["sim"].setText(f"{text('sim.state')} · 시간 {text('sim.time')} · 배율 {text('sim.rtf')}")
        if not self.test_mode and self.rail_observer.sim_time is not None:
            age=now-self.rail_observer.clock_received
            self.system_labels['sim'].setText(f"시뮬레이션 {self.rail_observer.sim_time:.2f} s · /clock {age:.1f}초 전\n"+('수신 중' if age<=5 else '수신 중단·일시정지 여부 확인 필요'))
        self.system_labels["conv"].setText("좌  "+text("conv.left")+" / 우  "+text("conv.right")+"\n상태 토픽 미연결 시 확인 불가 · 중앙 작업 조건에 사용하지 않음")
        errors=[v for v in self.subscription_status.values() if v.startswith("구독 오류")]
        self.footer.setText(f"설정  {self.config_path.name}   ·   구독 오류 {len(errors)}개   ·   수신 화면 갱신 5Hz   ·   로컬 관측은 중앙 제어 상태의 대체 수단이 아닙니다.")
        if self.test_mode:
            self.connection_label.setStyleSheet('color:#fbbf24;font-weight:700;')
            self.system_labels['queue'].setText(f'가상 신호 {self.test_received}건 · ROS2 수신 0건')
            self.footer.setText(f'LOCAL TEST ONLY · 로컬 가상 신호 {self.test_received}건 · 실제 ROS2 구독·발행 없음 · 실제 설정 파일은 변경하지 않습니다.')
        self.footer.setText(self.footer.text()+f' · 단일 차량 · 해석 거절 {self.cell_progress.rejected}건')

    def toggle_test(self):
        if self.test_mode:self.end_test()
        else:self.enable_test()

    def enable_test(self):
        if self.test_mode:return True
        if (self.worker and self.worker.isRunning()) or getattr(self,'_reconnecting',False):
            QMessageBox.information(self,'ROS2 연결 중','ROS2 연결을 해제한 뒤 로컬 테스트를 켜 주세요.');return False
        from .test_remote import TestReceiver, SERVER_NAME, test_bindings
        receiver=TestReceiver(self)
        if not receiver.listen(SERVER_NAME):
            QMessageBox.warning(self,'로컬 테스트 시작 실패','다른 모니터가 테스트를 사용 중이거나 로컬 연결을 열 수 없습니다.\n'+receiver.errorString())
            receiver.deleteLater();return False
        self.worker=None;self.test_receiver=receiver;self.test_mode=True;self.test_received=0
        self.actuator_page.health('LOCAL_TEST','가상 신호 테스트는 실제 액추에이터 기록에 포함하지 않습니다.')
        self.reset_fleet(test_bindings());self.connection='LOCAL_TEST';self.connection_text='가상 신호 테스트 · ROS2 아님'
        self.latest_payloads={};self.topic_stats={};self.total_received=0;self.subscription_status={};self.dropped=0
        self.on_graph({'topics':[],'nodes':[]})
        self.test_button.setText('로컬 테스트 종료');self.connect_button.setEnabled(False);self.disconnect_button.setEnabled(False)
        self.tabs.setTabEnabled(self.tabs.indexOf(self.explorer_page),False);self.tabs.setTabEnabled(self.tabs.indexOf(self.settings_page),False)
        self.note.setText('[테스트] 가상 신호 테스트 중 · 별도 리모컨의 로컬 신호만 표시합니다. 실제 ROS2와 연결하지 않습니다.')
        self.note.setStyleSheet('color:#fbbf24;font-size:12px;font-weight:700;')
        self.store.event('TEST','로컬 테스트','테스트 모드 시작 · 실제 설정과 분리됨');self.refresh();return True

    def receive_test(self,packet):
        if not self.test_mode:return
        self.test_received+=1
        if packet.get('reset'):
            self.cell_progress=self.make_cell_progress(defaults())
        for message in packet.get('messages',[]):
            self.cell_progress.apply(message['topic'],message['type'],message['payload'],time.monotonic())
        self.refresh_overview(time.monotonic())

    def end_test(self):
        if not self.test_mode:return
        self.test_receiver.stop();self.test_receiver.deleteLater();self.test_receiver=None
        self.test_mode=False;self.test_received=0;self.reset_fleet(self.bindings)
        self.connection='DISCONNECTED';self.connection_text='로컬 테스트 종료 · 실제 ROS2 연결 전'
        self.actuator_page.health('DISCONNECTED',self.connection_text)
        self.connect_button.setEnabled(True);self.test_button.setText('로컬 테스트 켜기')
        self.tabs.setTabEnabled(self.tabs.indexOf(self.explorer_page),True);self.tabs.setTabEnabled(self.tabs.indexOf(self.settings_page),True)
        self.note.setText('수신 모니터 · 공정/장치 명령은 발행하지 않습니다. 미수신 값을 정상·완료로 추정하지 않습니다.')
        self.note.setStyleSheet('color:#8b9db8;');self.refresh()

    def closeEvent(self,event):
        self.timer.stop()
        if self.test_receiver:self.test_receiver.stop()
        if self.worker and self.worker.isRunning():
            self.worker.stop()
            if not self.worker.wait(5000):
                QMessageBox.warning(self,"종료 대기","ROS2 스레드 종료를 기다리는 중입니다. 잠시 후 다시 닫아주세요.")
                self.timer.start();event.ignore();return
        self.db_page.shutdown()
        self.actuator_page.shutdown()
        self.system_worker.requestInterruption()
        self.system_worker.wait(3500)
        event.accept()
