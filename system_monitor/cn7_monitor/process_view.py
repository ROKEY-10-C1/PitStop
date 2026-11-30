"""Single-vehicle sequential process presentation; no inferred stage advances."""
from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF, QFont
from PySide6.QtWidgets import QWidget

STEPS = [
    ('WAITING','적재·B 도킹','AMR 적재 후 B에 한 번 도킹 · 작업 중 차량 정지'),
    ('FRONT_PICK','전륜 집기','P0에서 타이어 파지 후 250 mm 들어 올리기'),
    ('RAIL_PLUS','P+ 이동','좌우 캐리지를 전륜 장착 위치로 이동'),
    ('FRONT_MOUNT','전륜 장착','정렬 · 삽입 · 파지 해제 · 후퇴 · 장착 판정'),
    ('RAIL_ZERO','P0 이동','캐리지를 P0로 이동 · 장착 판정과 이동은 병행 가능'),
    ('PARALLEL','후륜 장착\n전륜 체결','후륜 장착과 전륜 체결을 좌우 각각 병렬 수행'),
    ('RELOAD','너트 재장전','P0 레일 바깥 고정 매거진에서 새 너트 5개씩 장전'),
    ('RAIL_MINUS','P- 이동','캐리지를 후륜 체결 위치로 이동'),
    ('REAR_FASTEN','후륜 체결','후륜 너트 체결 · 소켓 분리 · PARK 복귀'),
    ('EXIT','출차·P0 복귀','차량 전방 출차와 캐리지 P0 복귀 병행'),
    ('PLACED','차량 출고','완성차를 출고 받침대에 내려놓음 · AMR 복귀는 별개'),
    ('COMPLETE','AMR 충전 복귀','빈 AMR 충전 칸 주차 · 전체 사이클 종료'),
]
ALIASES={'ZONE1':'FRONT_MOUNT','ZONE3':'REAR_FASTEN'}
WORK_STATES={'WAITING':('대기 중','#fbbf24'),'RUNNING':('작업 중','#60a5fa'),
             'PAUSED':('일시정지','#fbbf24'),'BLOCKED':('조건 대기','#fbbf24'),
             'ERROR':('작업 오류','#fb7185'),'COMPLETE':('완료','#34d399')}

def resolve_step(value):
    key=ALIASES.get(value,value)
    return next((i for i,(code,_,_) in enumerate(STEPS) if code==key),None)

class ProcessTimeline(QWidget):
    def __init__(self):
        super().__init__();self.current=None;self.color='#60a5fa';self.state='상태 미수신'
        self.setMinimumSize(960,210)

    def set_observation(self,index,color,state):
        self.current=index;self.color=color;self.state=state;self.update()

    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        margin=10;cell=(self.width()-2*margin)/len(STEPS);y=92
        p.setPen(QPen(QColor('#33465f'),3));p.drawLine(QPointF(margin+cell/2,y),QPointF(self.width()-margin-cell/2,y))
        for i,(_,title,_) in enumerate(STEPS):
            x=margin+cell*(i+.5);active=i==self.current
            color=self.color if active else '#34465f'
            if active:
                p.setPen(Qt.PenStyle.NoPen);p.setBrush(QColor(color))
                p.drawRoundedRect(QRectF(x-30,5,60,25),6,6)
                p.setPen(QColor('#0b1220'));p.drawText(QRectF(x-30,5,60,25),Qt.AlignmentFlag.AlignCenter,'현재 단계')
                p.setPen(Qt.PenStyle.NoPen)
                p.drawPolygon(QPolygonF([QPointF(x-6,38),QPointF(x+6,38),QPointF(x+6,53),QPointF(x+15,53),QPointF(x,70),QPointF(x-15,53),QPointF(x-6,53)]))
            p.setBrush(QColor('#111c2d'));p.setPen(QPen(QColor(color),3 if active else 2))
            p.drawEllipse(QPointF(x,y),15,15)
            p.setPen(QColor('#edf5ff' if active else '#8194ae'))
            p.drawText(QRectF(x-15,y-15,30,30),Qt.AlignmentFlag.AlignCenter,str(i+1).zfill(2))
            font=QFont(p.font());font.setBold(active);p.setFont(font)
            p.drawText(QRectF(x-cell/2+2,121,cell-4,40),Qt.AlignmentFlag.AlignCenter|Qt.TextFlag.TextWordWrap,title)
            p.setPen(QColor(color if active else '#60738f'))
            p.drawText(QRectF(x-cell/2+2,168,cell-4,35),Qt.AlignmentFlag.AlignCenter|Qt.TextFlag.TextWordWrap,self.state if active else '—')
        p.end()
