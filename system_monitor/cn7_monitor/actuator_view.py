"""Self-contained embedded actuator lab. Source paths are relative to this package."""
from pathlib import Path
from http.server import ThreadingHTTPServer
import json
import os
import threading

from PySide6.QtCore import QUrl, Signal, QTimer, Qt
from PySide6.QtGui import QDesktopServices
from PySide6.QtWidgets import QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,QFileDialog,QMessageBox
from .actuator_web.server import Store,handler
from .actuator_web.live import LiveHub,default_config,validate_config,subscriptions
from .remote_isaac.client import RemoteExperiments

def config_root():
    if os.name=='nt':return Path(os.getenv('APPDATA') or Path.home()/'AppData'/'Roaming')/'cn7_system_monitor'
    return Path(os.getenv('XDG_CONFIG_HOME') or Path.home()/'.config')/'cn7_system_monitor'

class ActuatorPage(QWidget):
    reconnectRequested=Signal()
    adminRequested=Signal()

    def __init__(self,parent=None):
        super().__init__(parent);self.browser=None;self.profile=None;self.server=None;self.server_thread=None;self.hub=None;self.experiments=None
        self.db_context={'url':os.getenv('CELL_DB_URL','')}
        self.config_path=config_root()/'actuator_topics.json'
        self.config_path.parent.mkdir(parents=True,exist_ok=True)
        if not self.config_path.exists():self.config_path.write_text(json.dumps(default_config(),ensure_ascii=False,indent=2),encoding='utf-8')
        layout=QVBoxLayout(self);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0);tools=QHBoxLayout()
        self.note=QLabel('공정 시간 분석 · 관절 시간 비교 · 관절 부하 분석 · 원격 파라미터 실험');self.note.setWordWrap(True)
        self.note.hide();tools.addStretch(1)
        edit=QPushButton('수집 설정 열기');edit.clicked.connect(lambda:QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.config_path))))
        edit.setToolTip(str(self.config_path));tools.addWidget(edit)
        reload=QPushButton('설정 적용 및 ROS2 재연결');reload.clicked.connect(self.reconnectRequested.emit);tools.addWidget(reload)
        self.tools_widget=QWidget(self);self.tools_widget.setLayout(tools);self.tools_widget.hide()
        self.content=QVBoxLayout();self.content.setContentsMargins(0,0,0,0);self.content.setSpacing(0);layout.addLayout(self.content,1)
        self.error_label=QLabel('분석 화면을 준비하고 있습니다.');self.error_label.setWordWrap(True);self.content.addWidget(self.error_label)
        try:
            cfg=self.read_config()
            data_dir=Path(os.getenv('CN7_LAB_DATA_DIR') or Path.home()/'.cn7-actuator-lab')
            self.store=Store(data_dir/'lab.sqlite3');self.hub=LiveHub(self.store,cfg);self.hub.start()
            self.experiments=RemoteExperiments(self.store,config_root()/'remote_isaac.json',cfg)
            self.server=ThreadingHTTPServer(('127.0.0.1',0),handler(self.store,self.hub,self.db_context,self.experiments));self.server.daemon_threads=True
            self.url=f'http://127.0.0.1:{self.server.server_port}/?embedded=1'
            self.server_thread=threading.Thread(target=self.server.serve_forever,name='actuator-web',daemon=True);self.server_thread.start()
        except Exception as e:
            self.error_label.setText('분석 화면 준비 실패: '+str(e));self.note.setText('분석 페이지 오류 · 기본 모니터는 계속 사용할 수 있습니다.')

    def read_config(self):
        return validate_config(json.loads(self.config_path.read_text(encoding='utf-8-sig')))

    def set_db_url(self,url):self.db_context['url']=url.strip()

    def reload_config(self):
        cfg=self.read_config()
        if not self.hub:raise ValueError('분석 서비스가 실행되지 않았습니다.')
        # Handler closes over this hub object; replace configuration only with receiver stopped.
        self.hub.reset_ordered('수집 설정 변경으로 관측 세션을 분리했습니다.')
        with self.hub.lock:
            self.hub.config=cfg
            self.hub.topics={s['base_topic']+'/'+suffix:(slot,suffix) for slot,s in cfg['slots'].items()
                             for suffix in ('joint_states','feedback','cmd','state')}
        if self.experiments:self.experiments.collection_config=cfg

    def bindings(self):return subscriptions(self.hub.config) if self.hub else []

    def begin_connection(self):
        if not self.hub:return
        self.hub.reset_ordered('새 ROS2 연결의 관측을 시작합니다.')

    def health(self,state,detail=''):
        if self.hub:self.hub.health(state,detail)

    def observe(self,topic,typ,data,stamp):
        if self.hub:self.hub.submit(topic,typ,data,stamp)

    def showEvent(self,event):
        super().showEvent(event)
        if self.server and not self.browser:QTimer.singleShot(0,self.open_browser)

    def open_browser(self):
        if self.browser or not self.server:return
        try:
            from PySide6.QtWebEngineWidgets import QWebEngineView
            from PySide6.QtWebEngineCore import QWebEnginePage,QWebEngineProfile
            owner=self
            class Page(QWebEnginePage):
                def acceptNavigationRequest(self,url,kind,is_main):
                    if url.host()=='127.0.0.1' and url.port()==owner.server.server_port and url.path()=='/__monitor_admin__':
                        QTimer.singleShot(0,owner.adminRequested.emit);return False
                    if url.toString()=='about:blank':return True
                    if url.scheme() in ('http','https') and url.host()=='127.0.0.1' and url.port()==owner.server.server_port:return True
                    if kind==QWebEnginePage.NavigationType.NavigationTypeLinkClicked and url.scheme() in ('https','http'):
                        QDesktopServices.openUrl(url)
                    return False
            self.browser=QWebEngineView(self)
            self.profile=QWebEngineProfile(self.browser)  # off-the-record, no credentials from DB tab
            self.profile.downloadRequested.connect(self.download)
            page=Page(self.profile,self.browser);page.newWindowRequested.connect(lambda req:QDesktopServices.openUrl(req.requestedUrl()) if req.requestedUrl().scheme() in ('http','https') else None)
            self.browser.setPage(page);self.content.addWidget(self.browser,1);self.error_label.hide()
            self.browser.setUrl(QUrl(self.url))
        except (ImportError,RuntimeError) as e:
            self.error_label.setText('내장 브라우저 패키지가 필요합니다. 이 폴더에서 pip install -e . 로 설치하세요.\n'+str(e))
            if self.browser:self.browser.deleteLater();self.browser=None

    def download(self,request):
        path,_=QFileDialog.getSaveFileName(self,'분석 기록 내보내기',str(Path.home()/'Downloads'/request.downloadFileName()),'JSON (*.json)')
        if not path:request.cancel();return
        p=Path(path);request.setDownloadDirectory(str(p.parent));request.setDownloadFileName(p.name);request.accept()

    def shutdown(self):
        if self.experiments:self.experiments.close()
        if self.hub:self.hub.health('DISCONNECTED','중앙 모니터 종료');self.hub.close()
        if self.browser:
            self.browser.stop();self.browser.setUrl(QUrl('about:blank'));self.browser.close()
            # Destroy the page before its profile. Keep Qt ownership and deferred deletion ordered.
            self.browser.page().deleteLater()
        if self.server:self.server.shutdown();self.server.server_close();self.server=None
        if self.server_thread:self.server_thread.join(timeout=2.)
