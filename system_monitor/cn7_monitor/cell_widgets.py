"""Compact one-car overview: side-specific devices and two shared-endpoint flows."""
from pathlib import Path
from PySide6.QtCore import Qt,QRectF,QPointF,QRect
from PySide6.QtGui import QPainter,QColor,QPen,QFont,QPixmap,QTransform,QPolygonF,QPainterPath,QImage
from PySide6.QtWidgets import QWidget,QSizePolicy,QFrame
from .cell_progress import TITLES,MOUNT_FLOW,FASTEN_FLOW
from .rail_positions import default_map_config

STATUS_COLORS={'WAITING':'#64748b','RUNNING':'#60a5fa','COMPLETE':'#34d399','BLOCKED':'#fbbf24','ERROR':'#fb7185'}
STATUS_NAMES={'WAITING':'미수신','RUNNING':'작업 중','COMPLETE':'완료','BLOCKED':'응답 대기','ERROR':'작업 오류'}

class MapFrame(QFrame):
    """Match panel width to the square image's available height, returning spare width to sides."""
    def __init__(self):
        super().__init__();self.setObjectName('card')
        self.setSizePolicy(QSizePolicy.Policy.Fixed,QSizePolicy.Policy.Expanding)
        self.setFixedWidth(340)
    def resizeEvent(self,event):
        wanted=max(284,min(640,round((self.height()-64)*435/455+28)))
        if wanted!=self.width():self.setFixedWidth(wanted)
        super().resizeEvent(event)

class RobotFlows(QWidget):
    def __init__(self):
        super().__init__();self.data=None;self.setFixedHeight(192);self.setMinimumWidth(860)
    def set_observation(self,data):self.data=data;self.update()
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing)
        font=QFont(p.font());font.setPixelSize(12);p.setFont(font)
        left=130;right=18;cell=(self.width()-left-right)/7
        def x(col):return left+cell*(col+.5)
        # Shared columns bind the same observation to both rows.
        for col in (1,6):
            p.setPen(QPen(QColor('#304965'),1,Qt.PenStyle.DashLine));p.setBrush(QColor(60,100,150,18))
            p.drawRoundedRect(QRectF(x(col)-cell*.44,1,cell*.88,189),6,6)
        for row,(kind,title,flow,cols) in enumerate((('mount','장착 로봇팔',MOUNT_FLOW,(0,1,2,3,4,6)),('fasten','체결 로봇팔',FASTEN_FLOW,(1,2,3,4,5,6)))):
            top=row*96
            p.setPen(QColor('#e5edf8'));font.setBold(True);p.setFont(font)
            p.drawText(QRectF(12,top+22,110,40),Qt.AlignmentFlag.AlignVCenter|Qt.TextFlag.TextWordWrap,title+'\n공정 과정')
            font.setBold(False);p.setFont(font)
            y=top+26
            p.setPen(QPen(QColor('#33465f'),2));p.drawLine(QPointF(x(cols[0]),y),QPointF(x(cols[-1]),y))
            for stage,col in zip(flow,cols):
                value=(self.data or {}).get('stages',{}).get(stage,{'status':'WAITING','done':0})
                status=value['status'];color=QColor(STATUS_COLORS[status]);cx=x(col)
                if status in ('RUNNING','BLOCKED','ERROR'):
                    p.setPen(Qt.PenStyle.NoPen);p.setBrush(color)
                    p.drawPolygon(QPolygonF([QPointF(cx-6,y-24),QPointF(cx+6,y-24),QPointF(cx,y-15)]))
                p.setBrush(QColor('#132238'));p.setPen(QPen(color,2));p.drawEllipse(QPointF(cx,y),10,10)
                p.setPen(QPen(color,2))
                if status=='COMPLETE':
                    p.drawLine(QPointF(cx-4,y),QPointF(cx-1,y+3));p.drawLine(QPointF(cx-1,y+3),QPointF(cx+5,y-4))
                else:p.drawPoint(QPointF(cx,y))
                font.setBold(status!='WAITING');p.setFont(font);p.setPen(QColor('#e4edf9') if status!='WAITING' else QColor('#90a4c1'))
                label=TITLES[stage]
                if stage in ('front_pick','rear_pick'):label=label.replace(' 타이어 ',' 타이어\n')
                elif stage=='front_reload':label+='\n전륜 체결 후'
                elif stage=='rear_reload':label+='\n후륜 체결 후'
                p.drawText(QRectF(cx-cell*.48,y+15,cell*.96,30),Qt.AlignmentFlag.AlignHCenter|Qt.TextFlag.TextWordWrap,label)
                font.setBold(False);font.setPixelSize(10);p.setFont(font);p.setPen(color)
                detail=('공통 · '+('확인' if status=='COMPLETE' else '대기')) if stage in ('dock','exit') else ('완료 · 2/2' if status=='COMPLETE' else STATUS_NAMES[status]+f' · 완료 {value["done"]}/2')
                p.drawText(QRectF(cx-cell*.49,y+48,cell*.98,15),Qt.AlignmentFlag.AlignCenter,detail)
                font.setPixelSize(12);p.setFont(font)
        p.end()

class CellMap(QWidget):
    """Original map cropped to the work area. Markers identify devices, not measured TCPs."""
    def __init__(self):
        super().__init__();self.data=None
        self.setSizePolicy(QSizePolicy.Policy.Expanding,QSizePolicy.Policy.Expanding);self.setMinimumSize(240,240)
        self.crop=QRectF(774,320,455,435)
        source=QPixmap(str(Path(__file__).resolve().parent/'assets/factory_topdown.png'))
        # Reuse the first white CN7 body visible in the original map's waiting bay.
        # The clip follows its silhouette, excluding the parking-bay background.
        self.vehicle_image=source.copy(797,55,74,190)
        # Lift the original robot pictures off the background, then draw each picture at
        # its observed carriage position. Keeping the old pictures underneath would
        # misleadingly leave a second, stationary robot in the map.
        regions={'mount_left':QRect(930,416,37,51),'fasten_left':QRect(1035,416,38,51),
                 'mount_right':QRect(930,613,38,52),'fasten_right':QRect(1037,613,40,52)}
        self.robot_images={}
        for actor,rect in regions.items():
            image=source.copy(rect).toImage().convertToFormat(QImage.Format.Format_ARGB32)
            for y in range(image.height()):
                for x in range(image.width()):
                    c=image.pixelColor(x,y);r,g,b=c.red(),c.green(),c.blue()
                    body=min(r,g,b)>178
                    base=r<130 and b>r+35 and g>r+20
                    if not (body or base):c.setAlpha(0);image.setPixelColor(x,y,c)
            self.robot_images[actor]=QPixmap.fromImage(image).transformed(QTransform().rotate(-90),Qt.TransformationMode.SmoothTransformation)
        background=source.copy(self.crop.toRect());clean=QPainter(background)
        for actor,rect in regions.items():
            erase=rect.adjusted(-10,-5,16,7)
            dest=QRectF(erase.x()-self.crop.x(),erase.y()-self.crop.y(),erase.width(),erase.height())
            clean.drawPixmap(dest,source,QRectF(867,414,63,63))
        clean.end()
        self.image=background.transformed(QTransform().rotate(-90),Qt.TransformationMode.SmoothTransformation)
        self.locations={'mount_left':(945,442),'fasten_left':(1050,442),'mount_right':(945,638),'fasten_right':(1050,638)}
        self.setToolTip('제공된 지도에서 장착 구역만 자른 이미지입니다. 장치 표시는 식별용이며 실제 레일·관절 좌표를 추정하지 않습니다. 레일 변경 후 최신 장면 이미지는 교체할 수 있습니다.')
    def set_observation(self,data):
        self.data=data
        lines=['제공 지도 위 상대 배치 · 실제 레일 피드백으로 이동합니다. 팔 관절 자세는 재현하지 않습니다.']
        for actor,pos in data.get('positions',{}).items():
            lines.append(actor+(': 위치 미수신' if pos is None else f': X {pos["world_x_m"]:+.3f} m · {pos["age_s"]:.1f}초 전'+(' · 마지막 관측' if pos['stale'] else '')))
        if data.get('position_error'):lines.append(data['position_error'])
        self.setToolTip('\n'.join(lines));self.update()
    def marker_position(self,actor,target=None):
        target=target or self.image_target();scale=target.width()/self.crop.height()
        data=self.data or {};pos=data.get('positions',{}).get(actor);cfg=data.get('map_config') or default_map_config()
        if pos:
            side=actor.split('_')[1];px=cfg['dock_image_x_px']+(pos['world_x_m']-cfg['dock_world_x_m'])*cfg['pixels_per_meter']
            py=cfg['side_image_y_px'][side]
        else:
            device=data.get('devices',{}).get(actor,{})
            stage=device.get('stage');kind,side=actor.split('_')
            if stage and not data.get('position_error'):
                # Explicit nominal location for a known operation, never a measured pose.
                rear=stage in ('rear_mount','rear_tighten','front_reload','rear_reload')
                offset=0. if rear else 2.72
                world=cfg['actors'][actor]['base_x_m']+offset
                px=cfg['dock_image_x_px']+(world-cfg['dock_world_x_m'])*cfg['pixels_per_meter'];py=cfg['side_image_y_px'][side]
            else:px,py=self.locations[actor]
        cx=target.x()+(py-self.crop.y())*scale;cy=target.y()+(self.crop.width()-(px-self.crop.x()))*scale
        clipped=not target.adjusted(14,20,-14,-25).contains(QPointF(cx,cy))
        cx=max(target.left()+14,min(target.right()-14,cx));cy=max(target.top()+20,min(target.bottom()-25,cy))
        return QPointF(cx,cy),bool(pos),bool(pos and pos['stale']),clipped
    def vehicle_visible(self):
        return bool(self.data and self.data.get('docked') and not self.data.get('departed'))
    def draw_vehicle(self,p,target):
        if not self.vehicle_visible() or self.vehicle_image.isNull():return
        scale=target.width()/self.crop.height()
        cfg=self.data.get('map_config') or default_map_config()
        center=QPointF(target.x()+(cfg['dock_image_y_px']-self.crop.y())*scale,
                      target.y()+(self.crop.width()-(cfg['dock_image_x_px']-self.crop.x()))*scale)
        h=220*scale;w=h*self.vehicle_image.width()/self.vehicle_image.height()
        car=QRectF(center.x()-w/2,center.y()-h/2,w,h)
        p.save();p.translate(car.x(),car.y());p.scale(w/74,h/190)
        path=QPainterPath();path.moveTo(10,9);path.cubicTo(24,-1,51,-1,64,9)
        path.lineTo(70,27);path.lineTo(70,43);path.lineTo(74,43);path.lineTo(74,70)
        path.lineTo(70,70);path.lineTo(70,160);path.cubicTo(70,181,62,189,51,189)
        path.lineTo(22,189);path.cubicTo(8,189,2,180,2,160);path.lineTo(2,70)
        path.lineTo(0,70);path.lineTo(0,43);path.lineTo(2,43);path.lineTo(2,27);path.closeSubpath()
        p.setClipPath(path);p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        if self.data.get('stale'):p.setOpacity(.65)
        p.drawPixmap(QRectF(0,0,74,190),self.vehicle_image,QRectF(self.vehicle_image.rect()));p.restore()
        title='마지막 관측' if self.data.get('stale') else '도킹 차량'
        font=QFont(p.font());font.setPixelSize(10);font.setBold(True);p.setFont(font)
        tag=QRectF(center.x()-43,car.bottom()+4,86,19)
        p.fillRect(tag,QColor('#14263c'));p.setPen(QColor('#f0f5fc'));p.drawText(tag,Qt.AlignmentFlag.AlignCenter,title)
    def image_target(self):
        scale=min((self.width()-12)/self.image.width(),(self.height()-28)/self.image.height())
        return QRectF((self.width()-self.image.width()*scale)/2,5,self.image.width()*scale,self.image.height()*scale)
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.RenderHint.Antialiasing);target=self.image_target()
        p.drawPixmap(target,self.image,QRectF(self.image.rect()))
        self.draw_vehicle(p,target)
        scale=target.width()/self.crop.height();font=QFont(p.font());font.setPixelSize(11);font.setBold(True);p.setFont(font)
        # A subdued guide is a map overlay, not a claim that the old photo contains today's rail.
        cfg=(self.data or {}).get('map_config') or default_map_config()
        for side in ('left','right'):
            x=target.x()+(cfg['side_image_y_px'][side]-self.crop.y())*scale
            p.setPen(QPen(QColor('#697f9770'),3));p.drawLine(QPointF(x,target.top()+32),QPointF(x,target.bottom()-28))
        for actor in self.locations:
            center,known,stale,clipped=self.marker_position(actor,target);cx,cy=center.x(),center.y()
            status=(self.data or {}).get('devices',{}).get(actor,{}).get('status','WAITING')
            color=QColor('#fbbf24' if stale or clipped else STATUS_COLORS[status] if known else '#8a9bb2')
            sprite=self.robot_images[actor];w=sprite.width()*scale*1.35;h=sprite.height()*scale*1.35
            icon=QRectF(cx-w/2,cy-h/2,w,h)
            p.setPen(QPen(color,1.5,Qt.PenStyle.DashLine if stale or not known or clipped else Qt.PenStyle.SolidLine));p.setBrush(QColor(15,31,49,70));p.drawRoundedRect(icon.adjusted(-2,-2,2,2),4,4)
            p.save();p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
            if stale:p.setOpacity(.65)
            p.drawPixmap(icon,sprite,QRectF(sprite.rect()));p.restore()
            label='장착' if actor.startswith('mount') else '체결'
            suffix=' · 범위 밖' if clipped else ' · 마지막' if stale else ' · 기준' if not known and (self.data or {}).get('devices',{}).get(actor,{}).get('stage') else ' · ?' if not known else ''
            small=QFont(font);small.setPixelSize(9);p.setFont(small);p.setPen(color)
            width=p.fontMetrics().horizontalAdvance(label+suffix)+8
            r=QRectF(cx-width/2,icon.bottom()+4,width,16);p.fillRect(r,QColor('#14263c'));p.drawText(r,Qt.AlignmentFlag.AlignCenter,label+suffix);p.setFont(font)
        p.setPen(QColor('#b2c4db'))
        for side,title,cx in (('left','좌측 로봇',target.left()+target.width()*.2),('right','우측 로봇',target.left()+target.width()*.8)):
            tag=QRectF(cx-45,target.top()+4,90,21);p.fillRect(tag,QColor('#13243a'));p.drawText(tag,Qt.AlignmentFlag.AlignCenter,title)
        font.setBold(False);font.setPixelSize(10);p.setFont(font);p.setPen(QColor('#91a7c2'))
        positions=(self.data or {}).get('positions',{});known=sum(v is not None for v in positions.values())
        text='위치 설정 오류 · 지도 설정 파일 확인' if (self.data or {}).get('position_error') else f'레일 위치 {known}/4 · 상대 배치 (실측 지도 아님)'
        p.drawText(QRectF(0,self.height()-23,self.width(),21),Qt.AlignmentFlag.AlignCenter,text)
        p.end()
