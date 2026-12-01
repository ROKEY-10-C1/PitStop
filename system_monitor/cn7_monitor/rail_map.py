"""Editable vector schematic, not an Isaac screenshot or measured map."""
from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtGui import QPainter, QColor, QPen, QFont
from PySide6.QtWidgets import QWidget, QSizePolicy

class FactoryMap(QWidget):
    def __init__(self, compact=False):
        super().__init__();self.rows=[]
        self.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding)
        self.setMinimumSize(420,225)

    def set_vehicles(self, rows):self.rows=rows;self.update()

    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(),QColor('#111c2d'))
        scale=min(self.width()/900,self.height()/330)
        p.translate((self.width()-900*scale)/2,(self.height()-330*scale)/2);p.scale(scale,scale)
        def text(x,y,w,h,title,color='#cad8ea',size=15):
            font=QFont(p.font());font.setPixelSize(size);font.setBold(False);p.setFont(font);p.setPen(QColor(color))
            p.drawText(QRectF(x,y,w,h),Qt.AlignmentFlag.AlignCenter|Qt.TextFlag.TextWordWrap,title)
        def box(x,y,w,h,title,key):
            p.setPen(QPen(QColor('#415974'),1.5));p.setBrush(QColor('#19283d'));p.drawRoundedRect(QRectF(x,y,w,h),8,8)
            cars=[r for r in self.rows if r.get('region')==key]
            for j,r in enumerate(cars):
                color=QColor(r['color']);fill=QColor(color);fill.setAlpha(35 if r.get('stale') else 90)
                p.setPen(QPen(color,2,Qt.PenStyle.DashLine if r.get('stale') else Qt.PenStyle.SolidLine));p.setBrush(fill)
                p.drawRect(QRectF(x+4+j*(w-8)/len(cars),y+4,(w-8)/len(cars),h-8))
            text(x,y+4,w,h-8,title)
        text(230,0,440,26,'P0 집기·후륜   R 후륜 체결   P+ 전륜 장착   F 전륜 체결',size=13)
        box(15,115,145,75,'입고·대기\nB 도킹 대기','WAIT')
        box(235,125,450,65,'B 도킹 차량 · 공정 중 정지','CELL')
        box(745,115,140,75,'완성차 출고\nplaced','DONE')
        box(15,250,145,57,'빈 AMR 충전\ncharging','CHARGE')
        p.setPen(QPen(QColor('#617a98'),2))
        for start,end in ((160,235),(685,745)):
            p.drawLine(QPointF(start,157),QPointF(end-8,157))
            p.drawLine(QPointF(end-16,151),QPointF(end-8,157));p.drawLine(QPointF(end-16,163),QPointF(end-8,157))
        text(745,198,140,45,'출고 후 서쪽 통로 → 충전',size=13)
        current=next((r for r in reversed(self.rows) if r.get('region')=='CELL'),self.rows[-1] if self.rows else {})
        xs={'P0':280,'R':430,'P+':520,'F':650}
        for side,y in (('left',65),('right',245)):
            p.setPen(QPen(QColor('#4a6483'),6));p.drawLine(QPointF(230,y),QPointF(690,y))
            text(165,y-13,66,26,'좌 레일' if side=='left' else '우 레일',size=13)
            rail=current.get('rails',{}).get(side,{})
            for pos,x in xs.items():
                p.setPen(QPen(QColor('#93a9c3'),1));p.setBrush(QColor('#111c2d'));p.drawEllipse(QPointF(x,y),6,6)
                text(x-30,y+9,60,22,pos,size=13)
            pos=rail.get('position');target=rail.get('target');color=QColor(current.get('color','#60a5fa'))
            if pos in xs:
                p.setPen(QPen(color,2));p.setBrush(QColor('#20354e'))
                p.drawRoundedRect(QRectF(xs[pos]-43,y-23,86,19),4,4)
                text(xs[pos]-43,y-23,86,19,'장착 캐리지',color.name(),12)
            if target in xs:
                p.setBrush(Qt.BrushStyle.NoBrush);p.setPen(QPen(color,2,Qt.PenStyle.DashLine))
                p.drawRect(QRectF(xs[target]-45,y-26,90,26))
            if pos not in xs and target not in xs:text(260,y-25,400,19,'캐리지 위치 미확인',size=12)
        text(300,290,590,27,'+X →  ·  실선: 확인 위치 / 점선: 이동 목적지  ·  실제 좌표·영상 아님',size=12)
        p.end()
