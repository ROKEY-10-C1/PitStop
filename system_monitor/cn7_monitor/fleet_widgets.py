"""Code-drawn map overlays preserve the original user-provided PNG."""
from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtGui import QPainter, QColor, QPen, QPolygonF
from PySide6.QtWidgets import QWidget, QSizePolicy
from .process_view import STEPS, resolve_step, WORK_STATES

class FleetTimeline(QWidget):
    def __init__(self):
        super().__init__();self.rows=[];self.current=None;self.setMinimumWidth(980);self.setMinimumHeight(114)

    def set_vehicles(self,rows):
        self.rows=rows
        valid=[resolve_step(r['phase']) for r in rows if r['phase'] is not None]
        self.current=valid[0] if len(valid)==1 else None
        counts={i:sum(resolve_step(r['phase'])==i for r in rows if r['phase'] is not None) for i in range(len(STEPS))}
        self.setMinimumHeight(70+max(1,max(counts.values()))*29);self.update()

    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        cell=(self.width()-24)/len(STEPS);baseline=self.height()-49
        p.setPen(QPen(QColor('#33465f'),2));p.drawLine(QPointF(12+cell/2,baseline),QPointF(self.width()-12-cell/2,baseline))
        for i,(_,title,_) in enumerate(STEPS):
            x=12+cell*(i+.5)
            occupants=[r for r in self.rows if r['phase'] is not None and resolve_step(r['phase'])==i]
            for lane,row in enumerate(occupants):
                y=3+lane*29;color=QColor(row['color'])
                p.setPen(QPen(color,1));p.setBrush(QColor('#18273d'))
                p.drawRoundedRect(QRectF(x-cell/2+5,y,cell-10,21),5,5)
                p.setPen(color);font=p.font();font.setBold(True);p.setFont(font)
                text=p.fontMetrics().elidedText(row['id'],Qt.TextElideMode.ElideMiddle,int(cell-18))
                p.drawText(QRectF(x-cell/2+8,y,cell-16,21),Qt.AlignmentFlag.AlignCenter,text)
                p.setBrush(color);p.setPen(Qt.PenStyle.NoPen)
                p.drawPolygon(QPolygonF([QPointF(x-6,y+23),QPointF(x+6,y+23),QPointF(x,y+30)]))
            p.setPen(QPen(QColor('#526880'),2));p.setBrush(QColor('#111c2d'));p.drawEllipse(QPointF(x,baseline),13,13)
            p.setPen(QColor('#d4e2f5'));p.drawText(QRectF(x-13,baseline-13,26,26),Qt.AlignmentFlag.AlignCenter,str(i+1))
            p.setPen(QColor('#c4d4e8'));font=p.font();font.setBold(bool(occupants));p.setFont(font)
            p.drawText(QRectF(x-cell/2+2,baseline+17,cell-4,29),Qt.AlignmentFlag.AlignCenter|Qt.TextFlag.TextWordWrap,title)
        p.end()

from .rail_map import FactoryMap
