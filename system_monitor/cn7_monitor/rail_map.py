"""User top-down map: observed zones, never inferred vehicle coordinates."""
import json
from pathlib import Path
from PySide6.QtCore import Qt, QRectF, QPointF
from PySide6.QtGui import QPainter, QColor, QPen, QFont, QPixmap, QTransform, QPolygonF
from PySide6.QtWidgets import QWidget, QSizePolicy

ASSETS=Path(__file__).resolve().parent/'assets'

class FactoryMap(QWidget):
    def __init__(self,compact=False):
        super().__init__();self.rows=[]
        self.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding)
        self.setMinimumSize(360,250)
        cfg=json.loads((ASSETS/'map_regions.json').read_text(encoding='utf-8'))
        self.crop=QRectF(*cfg['crop']);self.zones=dict(cfg['regions'])
        self.zones['CELL']={'label':'장착 구역 · 레일 셀','rect':[842,497,344,87]}
        self.zones['CHARGE']={'label':'충전 구역 · 위치 미확인','rect':None}
        self.image=QPixmap(str(ASSETS/'factory_topdown.png')).copy(self.crop.toRect()).transformed(QTransform().rotate(-90),Qt.TransformationMode.SmoothTransformation)
        self.setToolTip('사용자 제공 지도 · 왼쪽 90도 회전. 색은 관측 구역이며 실제 연속 좌표가 아닙니다. 레일 공정 차체는 장착 구역에 정지합니다. 충전 구역 위치는 원본 이미지에서 확정하지 않았습니다.')

    def set_vehicles(self,rows):self.rows=rows;self.update()

    def image_target(self):
        legend=170 if self.width()>=620 else 0
        area=QRectF(4,4,self.width()-legend-8,self.height()-25)
        scale=min(area.width()/self.image.width(),area.height()/self.image.height())
        return QRectF(area.center().x()-self.image.width()*scale/2,area.center().y()-self.image.height()*scale/2,self.image.width()*scale,self.image.height()*scale)

    def zone_rect(self,coords,target):
        x,y,w,h=coords;scale=target.width()/self.crop.height()
        return QRectF(target.x()+(y-self.crop.y())*scale,target.y()+(self.crop.width()-(x-self.crop.x())-w)*scale,h*scale,w*scale)

    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(),QColor('#111c2d'));target=self.image_target()
        p.drawPixmap(target,self.image,QRectF(self.image.rect()))
        font=QFont(p.font());font.setPixelSize(11);p.setFont(font)
        keys=['WAIT','CELL','DONE']+[k for k in ('ZONE1','ZONE2','ZONE3') if any(r.get('region')==k for r in self.rows)]
        for key in keys:
            zone=self.zones[key];rect=self.zone_rect(zone['rect'],target)
            p.setPen(QPen(QColor('#e1e7ec'),1));p.setBrush(QColor(12,24,38,45));p.drawRect(rect)
            occupants=[r for r in self.rows if r.get('region')==key]
            for i,row in enumerate(occupants):
                color=QColor(row['color']);fill=QColor(color);fill.setAlpha(45 if row.get('stale') else 110)
                stripe=QRectF(rect.x(),rect.y()+i*rect.height()/len(occupants),rect.width(),rect.height()/len(occupants))
                moving=str(row.get('phase','')).startswith('MOVE_') or row.get('phase')=='EXIT'
                p.setPen(QPen(color,2,Qt.PenStyle.DashLine if moving or row.get('stale') else Qt.PenStyle.SolidLine));p.setBrush(fill);p.drawRect(stripe)
                center=stripe.center();p.setBrush(color);p.setPen(Qt.PenStyle.NoPen)
                p.drawPolygon(QPolygonF([center+QPointF(-6,-7),center+QPointF(6,-7),center+QPointF(0,5)]))
            title=zone['label'];width=p.fontMetrics().horizontalAdvance(title)+12
            tag=QRectF(max(target.left(),min(rect.center().x()-width/2,target.right()-width)),max(target.top(),rect.top()-21),width,19)
            p.setPen(Qt.PenStyle.NoPen);p.setBrush(QColor('#102136'));p.drawRoundedRect(tag,3,3)
            p.setPen(QColor('#f3f7ff'));p.drawText(tag,Qt.AlignmentFlag.AlignCenter,title)
        if self.width()>=620:
            x=self.width()-165;y=14
            p.setPen(QColor('#e3edfa'));p.drawText(QRectF(x,y,160,24),'차량 색 = 단계 화살표 색');y+=34
            limit=max(1,int((self.height()-85)/55))
            for row in self.rows[:limit]:
                color=QColor(row['color']);p.setBrush(color);p.setPen(Qt.PenStyle.NoPen);p.drawEllipse(QPointF(x+5,y+8),4,4)
                p.setPen(color);text=p.fontMetrics().elidedText(str(row['id']),Qt.TextElideMode.ElideMiddle,140)
                p.drawText(QRectF(x+16,y-2,145,21),text)
                p.setPen(QColor('#b0c3d9'));zone=self.zones.get(row.get('region'),{}).get('label','구역 미확인')
                p.drawText(QRectF(x+16,y+17,145,32),Qt.TextFlag.TextWordWrap,zone+(' · 마지막 관측' if row.get('stale') else ''));y+=55
            if len(self.rows)>limit:
                p.drawText(QRectF(x,y,155,20),f'외 {len(self.rows)-limit}대 · 아래 차량 목록 확인')
            if not self.rows:p.setPen(QColor('#8b9db8'));p.drawText(QRectF(x,y,155,45),Qt.TextFlag.TextWordWrap,'차량 신호 수신 대기')
        p.setPen(QColor('#9bb0c9'));p.drawText(QRectF(0,self.height()-21,self.width(),20),Qt.AlignmentFlag.AlignCenter,'실제 지도 · 왼쪽 90° 회전 / 색: 관측 구역 · 점선: 이동 또는 마지막 관측')
        p.end()
