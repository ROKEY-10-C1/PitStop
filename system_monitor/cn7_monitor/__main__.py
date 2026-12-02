import argparse
import os
from pathlib import Path
from .model import defaults
from .current_settings import load_current_config,save_current_config

def main():
    parser = argparse.ArgumentParser(description='CN7 ROS2 수신 모니터')
    config_root=Path(os.getenv('APPDATA',str(Path.home()/'AppData/Roaming'))) if os.name=='nt' else Path(os.getenv('XDG_CONFIG_HOME',str(Path.home()/'.config')))
    parser.add_argument('--config', type=Path, default=config_root/'cn7_system_monitor'/'bindings.json')
    parser.add_argument('--no-connect', action='store_true')
    parser.add_argument('--analysis', action='store_true', help='액추에이터 분석 탭으로 열기')
    parser.add_argument('--check-config', action='store_true')
    parser.add_argument('--db-url', default=os.getenv('CELL_DB_URL'), help='DB 조회 탭의 PostgreSQL 주소(기본 CELL_DB_URL)')
    parser.add_argument('--domain-id', type=int, default=int(os.getenv('CN7_ROS_DOMAIN', os.getenv('ROS_DOMAIN_ID','102'))))
    args = parser.parse_args()
    if not 0 <= args.domain_id <= 232:parser.error('domain-id는 0~232 범위여야 합니다.')
    os.environ['ROS_DOMAIN_ID']=str(args.domain_id)
    if not args.config.exists():
        save_current_config(args.config, defaults())
    bindings = load_current_config(args.config)
    if args.check_config:
        print(f'설정 정상: 공정 신호 {sum(b.id.startswith("wire.") for b in bindings)}개, 연결 설정 {sum(b.configured for b in bindings)}개')
        return
    try:
        from PySide6.QtWidgets import QApplication
        from .ui import MainWindow, configure_fonts
    except ModuleNotFoundError as exc:
        parser.exit(1, f'필수 패키지 없음: {exc}. requirements.txt를 설치하세요.\n')
    from PySide6.QtCore import Qt
    QApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts)
    app = QApplication([])
    configure_fonts(app)
    window = MainWindow(args.config, auto_connect=not args.no_connect, db_url=args.db_url)
    window.show()
    if args.analysis:window.tabs.setCurrentWidget(window.actuator_page)
    raise SystemExit(app.exec())

if __name__ == '__main__':
    main()
