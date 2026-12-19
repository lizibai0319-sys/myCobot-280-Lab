"""myCobot 280 M5 控制台。启动时只枚举设备。"""
import codecs
import json
import os
from pathlib import Path
import re
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
for var in ("QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH", "QML2_IMPORT_PATH"):
    os.environ.pop(var, None)

from PySide6.QtCore import Qt, QProcess, QTimer, QEvent, QRectF, QPointF, QTime, QUrl
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPixmap, QIcon, QPolygonF, QDesktopServices
import launcher
from PySide6.QtWidgets import (QApplication, QWidget, QFrame, QLabel, QPushButton,
    QComboBox, QLineEdit, QPlainTextEdit, QVBoxLayout, QHBoxLayout, QGridLayout,
    QSizePolicy, QScrollArea, QStackedWidget, QMessageBox, QDialog)
from catalog import GROUPS, JOINTS, KEYS, FIELDS, ACTIONS

CENTER = Qt.AlignmentFlag.AlignCenter
TEAL = "#047e76"
INK = "#142d44"
GRAY = "#64798b"
CSS = """
QWidget { color: #172e45; font: 14px 'Microsoft YaHei UI', 'Segoe UI'; }
QWidget#root { background: #eef3f7; }
QFrame#nav { background:#102538; }
QLabel { background: transparent; }
QLabel#brand { color:#ffffff; font-size:18px; font-weight:700; }
QLabel#model { color:#a2bfce; font:12px 'Segoe UI'; }
QLabel#section { color:#87a7ba; font-size:12px; font-weight:600; padding-left:10px; }
QLabel#muted { color:#63788a; font-size:13px; }
QLabel#mini { color:#64798b; font-size:12px; }
QLabel#heading { font-size:25px; font-weight:700; }
QLabel#number { color:#087971; font:700 22px 'Segoe UI'; }
QLabel#title { font-size:16px; font-weight:700; }
QLabel#tag { color:#076e68; background:#e2f5f0; font-size:12px; border-radius:5px; padding:4px 9px; }
QLabel#warning { color:#a34d15; background:#fff0dc; font-size:12px; border-radius:5px; padding:4px 9px; }
QLabel#hint { color:#304e62; background:#f0f6f9; padding:10px; border-radius:7px; font-size:13px; }
QFrame#card { background:white; border:1px solid #d9e3ea; border-radius:12px; }
QFrame#device { background:white; border-bottom:1px solid #d9e3ea; }
QPushButton { background:#f7fafc; border:1px solid #cfdae3; padding:6px 12px; border-radius:7px; font-weight:500; }
QPushButton:hover { background:#e7f3f5; border-color:#6daaa9; }
QPushButton:pressed { background:#c8e8e6; }
QPushButton:disabled { color:#94a4ae; background:#edf2f5; border-color:#e3e9ee; }
QPushButton#side { text-align:left; color:#c5d7e6; padding:5px 12px; border:0; border-radius:7px; background:transparent; }
QPushButton#side:hover { background:#203e53; }
QPushButton#side:checked { background:#126d71; color:white; font-weight:700; }
QPushButton#side:disabled:!checked {color:#7894a7;}
QPushButton#help { background:#1b354b; color:#d6e7f0; border:0; padding:9px; }
QPushButton#run { color:white; background:#067b73; border:0; font-size:15px; font-weight:700; }
QPushButton#run:hover { background:#04665f; }
QPushButton#run:disabled {color:#718b90; background:#e4eeef;}
QPushButton#stop { color:white; background:#be3d43; border:1px solid #a92f35; font-weight:700; }
QPushButton#stop:disabled { color:#a8595a; background:#fff4f4; border-color:#efcece; }
QPushButton#small { font-size:13px; padding:5px 9px; }
QPushButton#jog { color:#0a6e70; font:600 14px 'Segoe UI'; padding:5px; background:#edf8f6; border-color:#b5ded7; }
QPushButton#jog:pressed { background:#a0dbd1; }
QPushButton#jog:disabled {color:#8595a4; background:#f4f6f8; border-color:#dee6eb;}
QComboBox, QLineEdit { background:white; border:1px solid #cbd8e2; border-radius:6px; padding:5px 9px; min-height:21px; }
QComboBox:focus, QLineEdit:focus, QPushButton:focus {border:1px solid #169b94;}
QComboBox:disabled, QLineEdit:disabled { color:#7490a0; background:#f1f5f8; }
QComboBox::drop-down { border:0; width:24px; }
QComboBox QAbstractItemView { background:white; color:#172e45; selection-background-color:#d9efed; selection-color:#074d4b; }
QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; border:0; }
QScrollBar:vertical { background:transparent; width:8px; margin:0; }
QScrollBar::handle:vertical { background:#b8cad7; border-radius:4px; min-height:22px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height:0; }
QPlainTextEdit { background:#132a3d; color:#daebf4; border-radius:8px; padding:8px; border:0; font:13px 'Consolas', 'Microsoft YaHei UI'; }
QLabel#feedback { color:#096f6c; font-size:13px; font-weight:600; }
QMessageBox, QDialog { background:#f6fafc; }
"""

def label(text, name="", wrap=False):
    b=QLabel(text)
    b.setTextFormat(Qt.PlainText)
    b.setObjectName(name)
    b.setWordWrap(wrap)
    return b


def button(text, fn, name="", height=34):
    b=QPushButton(text)
    b.setObjectName(name)
    b.setMinimumHeight(height)
    b.setCursor(Qt.PointingHandCursor)
    b.clicked.connect(fn)
    b.setAutoDefault(False)
    return b


def box(layout, margin=0, gap=10, name=""):
    w=QFrame()
    w.setObjectName(name)
    lay=layout(w)
    lay.setContentsMargins(margin,margin,margin,margin)
    lay.setSpacing(gap)
    return w,lay


def row(*items):
    lay=QHBoxLayout()
    lay.setSpacing(9)
    for item in items:
        if item is None:
            lay.addStretch()
        else:
            lay.addWidget(item)
    return lay


def mark():
    img=QPixmap(96,96)
    img.fill(Qt.transparent)
    p=QPainter(img)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor("#1bb6a6"))
    p.setPen(Qt.NoPen)
    p.drawRoundedRect(0,0,96,96,23,23)
    p.setPen(QPen(QColor("white"),8,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
    p.drawLine(21,76,61,76)
    p.drawPolyline(QPolygonF([QPointF(41,74),QPointF(25,44),QPointF(54,23),QPointF(71,40)]))
    for x,y in ((25,44),(54,23)):
        p.drawEllipse(QPointF(x,y),7,7)
    p.setPen(QPen(QColor("white"),5,Qt.SolidLine,Qt.RoundCap))
    p.drawPolyline(QPolygonF([QPointF(60,56),QPointF(63,45),QPointF(75,40),QPointF(81,47)]))
    p.end()
    return img


class Gauges(QWidget):
    """六轴独立刻度。未回读之前不绘制指针。"""
    def __init__(self):
        super().__init__()
        self.values=None
        self.setMinimumHeight(190)

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        cw,ch=self.width()/3,self.height()/2
        radius=min(cw*.37,ch*.405,72.)
        for i in range(6):
            x,y=cw*(i%3+.5),ch*(i//3+.50)
            rect=QRectF(x-radius,y-radius,2*radius,2*radius)
            p.setPen(QPen(QColor("#e4edf2"),7,Qt.SolidLine,Qt.RoundCap))
            p.drawArc(rect,215*16,-250*16)
            p.save()
            p.translate(x,y)
            for k in range(-5,6):
                p.save()
                p.rotate(25*k)
                p.setPen(QPen(QColor("#92aeba" if k else TEAL),1.6))
                p.drawLine(QPointF(0,-radius+7),QPointF(0,-radius+(12 if not k%5 else 9)))
                p.restore()
            p.restore()
            if self.values is not None:
                value=self.values[i]
                p.setPen(QPen(QColor("#0a968c"),7,Qt.SolidLine,Qt.RoundCap))
                p.drawArc(rect,90*16,int(-125*16*value/180))
                p.save()
                p.translate(x,y)
                p.rotate(125*value/180)
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(TEAL))
                p.drawEllipse(QPointF(0,-radius),5,5)
                p.restore()
            p.setPen(QColor(INK))
            f=QFont("Helvetica Neue" if launcher.MAC else "Segoe UI")
            f.setPixelSize(int(min(24,radius*.42)))
            f.setBold(True)
            p.setFont(f)
            text=f"{self.values[i]:.1f}°" if self.values is not None else "—"
            p.drawText(QRectF(x-cw/2,y-16,cw,31),CENTER,text)
            p.setPen(QColor(GRAY))
            p.setFont(QFont("PingFang SC" if launcher.MAC else "Microsoft YaHei UI",9))
            p.drawText(QRectF(x-cw/2,y+radius*.65,cw,22),CENTER,f"J{i+1}   {JOINTS[i]}")
        p.end()


class Preview(QWidget):
    def __init__(self):
        super().__init__()
        self.image=None
        self.setMinimumHeight(175)

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#10283a"))
        p.drawRoundedRect(self.rect(),8,8)
        if self.image is not None:
            im=self.image.scaled(self.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation)
            p.drawPixmap((self.width()-im.width())//2,(self.height()-im.height())//2,im)
        else:
            p.translate(self.rect().center())
            p.setPen(QPen(QColor("#81aabc"),2))
            p.drawRoundedRect(-25,-39,50,32,5,5)
            p.drawEllipse(QPointF(0,-23),9,9)
            p.drawLine(-12,-44,12,-44)
            p.setPen(QColor("#c4d8e4"))
            p.drawText(QRectF(-190,15,380,30),CENTER,"启动任务后在这里查看画面")
        p.end()


class Console(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("机械臂实验室  ·  myCobot 280 M5")
        self.setObjectName("root")
        self.setWindowIcon(QIcon(mark()))
        self.setMinimumSize(970,650)
        area=QApplication.primaryScreen().availableGeometry()
        self.resize(min(1240,area.width()-24),min(840,area.height()-48))
        self.process=None
        self.ready=False
        self.sim=False
        self.recovering=False
        self.choices={}
        self.saved={}
        self.editors={}
        self.index=None
        layout=QHBoxLayout(self)
        layout.setContentsMargins(0,0,0,0)
        layout.setSpacing(0)
        nav,n=box(QVBoxLayout,13,4,"nav")
        nav.setFixedWidth(203)
        brand,b=box(QVBoxLayout,0,1)
        b.addWidget(label("机械臂实验室","brand"))
        b.addWidget(label("myCobot 280  /  M5","model"))
        icon=QLabel()
        icon.setPixmap(mark().scaled(39,39,Qt.KeepAspectRatio,Qt.SmoothTransformation))
        n.addSpacing(7)
        n.addLayout(row(icon,brand,None))
        n.addSpacing(8)
        self.nav=[]
        for i,title in enumerate(GROUPS):
            if i in (0,4,7):
                n.addSpacing(6)
                n.addWidget(label({0:"基础控制",4:"视觉与标定",7:"抓取实验"}[i],"section"))
            item=button(f"{i+1:02d}    {title}",lambda checked=False,j=i:self.select(j),"side",33)
            item.setCheckable(True)
            item.setMaximumHeight(44)
            item.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Expanding)
            self.nav.append(item)
            n.addWidget(item,1)
        n.addStretch(1)
        n.addWidget(button("操作说明    F1",self.help,"help"))
        layout.addWidget(nav)

        area,outer=box(QVBoxLayout,0,0)
        layout.addWidget(area,1)
        devices,top=box(QHBoxLayout,12,9,"device")
        top.setContentsMargins(22,11,22,11)
        self.ports=QComboBox()
        self.cams=QComboBox()
        for name,cb in (("串口",self.ports),("相机",self.cams)):
            top.addWidget(label(name,"muted"))
            cb.setMinimumWidth(125)
            cb.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
            top.addWidget(cb,1)
        self.refresh=button("刷新设备",self.scan)
        top.addWidget(self.refresh)
        self.resumeBtn=button("解除暂停 / 清错",lambda:self.start(recovery=True),"small",36)
        self.resumeBtn.setToolTip("仅实机。先停止旧动作、核实静止，按需清除错误码并解除暂停，不启动任务。")
        top.addWidget(self.resumeBtn)
        self.stopBtn=button("■   停止任务   Esc",self.stop,"stop",36)
        self.stopBtn.setEnabled(False)
        top.addWidget(self.stopBtn)
        outer.addWidget(devices)
        main,m=box(QVBoxLayout,0,13)
        m.setContentsMargins(22,14,22,17)
        outer.addWidget(main,1)
        self.num=label("01","number")
        self.heading=label("","heading")
        self.state=label("待命","tag")
        self.folder=button("打开任务目录",self.open_folder,"small")
        m.addLayout(row(self.num,self.heading,None,self.state,self.folder))

        columns=QHBoxLayout()
        columns.setSpacing(14)
        m.addLayout(columns,4)
        monitor,v=box(QVBoxLayout,16,9,"card")
        columns.addWidget(monitor,6)
        self.displayTitle=label("关节角度","title")
        self.reading=label("尚未读取","mini")
        v.addLayout(row(self.displayTitle,None,self.reading))
        self.views=QStackedWidget()
        self.gauges=Gauges()
        self.preview=Preview()
        self.views.addWidget(self.gauges)
        self.views.addWidget(self.preview)
        v.addWidget(self.views,1)
        self.telemetry=label("","muted")
        self.telemetry.setAlignment(CENTER)
        v.addWidget(self.telemetry)
        self.feedback=label("","feedback",True)
        self.feedback.setAlignment(CENTER)
        v.addWidget(self.feedback)

        panel,r=box(QVBoxLayout,16,10,"card")
        panel.setMinimumWidth(317)
        columns.addWidget(panel,4)
        self.badge=label("","tag")
        r.addLayout(row(label("任务控制","title"),None,self.badge))
        self.selector=QComboBox()
        self.selector.setMinimumHeight(37)
        self.selector.currentIndexChanged.connect(self.changed)
        r.addWidget(self.selector)
        self.scroll=QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        r.addWidget(self.scroll,1)
        self.startBtn=button("启动任务",self.start,"run",41)
        self.simBtn=button("模拟运行",lambda:self.start(True),"",41)
        actions=row(self.startBtn,self.simBtn)
        actions.setStretch(0,1)
        r.addLayout(actions)

        logs,l=box(QVBoxLayout,12,7,"card")
        logs.setMinimumHeight(146)
        m.addWidget(logs,2)
        self.logbox=QPlainTextEdit()
        self.logbox.setReadOnly(True)
        self.logbox.setMaximumBlockCount(700)
        self.logbox.setMinimumHeight(72)
        self.logbox.setTabChangesFocus(True)
        self.context={}
        controls=row(label("运行记录","title"),None)
        for text,k in [("状态 P","p"),("拍照 C","c"),("回零 X","x"),("取消 Q","q"),("继续 Enter","+")]:
            bt=button(text,lambda checked=False,ch=k:self.send(ch),"small",29)
            self.context[k]=bt
            controls.addWidget(bt)
        controls.addWidget(button("清空",self.logbox.clear,"small",29))
        l.addLayout(controls)
        l.addWidget(self.logbox,1)
        self.scan()
        self.select(0)
        self.log("控制台就绪。已枚举设备，尚未打开串口和相机。")
        self.log("建议先运行通信诊断，或选择模拟运行检查脚本流程。")
        QApplication.instance().installEventFilter(self)

    @property
    def task(self):
        return ACTIONS[self.index]

    def log(self,text):
        self.logbox.appendPlainText(QTime.currentTime().toString("HH:mm:ss")+"   "+text)

    def scan(self):
        if self.process:
            return
        self.ports.clear()
        self.cams.clear()
        try:
            ports=launcher.serial_ports()
        except Exception as exc:
            ports=[]
            self.log(f"串口枚举失败 {exc}")
        for port in ports:
            description=port.description.removesuffix(f" ({port.device})")
            self.ports.addItem(f"{port.device}   {description}",port.device)
        if not ports:
            self.ports.addItem("未发现串口",None)
        elif len(ports)>1:
            self.ports.insertItem(0,"选择机械臂串口",None)
            self.ports.setCurrentIndex(0)
        try:
            cameras=launcher.camera_devices()
            for c in cameras:
                self.cams.addItem(f"{c.index}   {c.name}",[c.index,c.name,c.path])
            usb=[i for i,c in enumerate(cameras) if "usb" in c.name.lower()]
            if not cameras:
                self.cams.addItem("未发现相机",None)
            elif len(usb)==1 and not launcher.MAC:
                self.cams.setCurrentIndex(usb[0])
            elif len(cameras)>1:
                self.cams.insertItem(0,"选择末端相机",None)
                self.cams.setCurrentIndex(0)
        except Exception as exc:
            self.cams.addItem("相机枚举失败",None)
            self.log(str(exc))
        if self.index is not None:
            self.log("已刷新设备，请核对选中的串口和相机。")

    def select(self,i):
        if self.process:
            return
        self.num.setText(f"{i+1:02d}")
        self.heading.setText(GROUPS[i])
        for j,b in enumerate(self.nav):
            b.setChecked(j==i)
        self.selector.blockSignals(True)
        self.selector.clear()
        for index,a in enumerate(ACTIONS):
            if int(a.group)==i+1:
                self.selector.addItem(a.title,index)
        self.selector.setCurrentIndex(self.choices.get(i,0))
        self.selector.blockSignals(False)
        self.changed()

    def changed(self):
        if self.index is not None:
            self.saved[self.index]={f:e.text() for f,e in self.editors.items()}
        self.index=self.selector.currentData()
        a=self.task
        self.choices[int(a.group)-1]=self.selector.currentIndex()
        self.armed(False)
        self.gauges.values=None
        self.preview.image=None
        self.views.setCurrentIndex(int("C" in a.devices or a.key=="15"))
        self.displayTitle.setText("相机画面" if self.views.currentIndex() else "六轴关节角度")
        self.telemetry.setText("XYZ  ·  等待位姿数据" if a.moving else "本次操作不会驱动机械臂")
        self.feedback.setText("等待启动  ·  鼠标点击或按 F5")
        self.reading.setText("尚未读取")
        self.state.setText("待命")
        self.views.currentWidget().update()
        self.mode_badge()
        self.simBtn.setVisible(a.group<="06")
        self.folder.setText("打开数据目录" if a.group >= "08" and a.command in ("measure","manual","export") else "打开任务目录")
        self.startBtn.setText("启动实机   F5" if a.moving else "运行任务   F5")
        self.editors={}
        self.populate()

    def mode_badge(self):
        a=self.task
        virtual=bool(self.process and self.sim)
        self.badge.setObjectName("warning" if a.moving and not virtual else "tag")
        self.badge.setText("实机检查" if self.recovering else "虚拟设备" if virtual else "实机会动" if a.moving else
                           "只读" if a.devices=="S" else "仅相机" if a.devices else "离线")
        self.badge.style().unpolish(self.badge)
        self.badge.style().polish(self.badge)

    def populate(self):
        a=self.task
        contents,form=box(QVBoxLayout,0,8)
        form.setContentsMargins(0,0,5,0)
        self.jogButtons={}
        self.runChoice=None
        if self.recovering:
            form.addWidget(label("正在检查实机暂停状态。解除暂停后不会启动选中的实验。","hint",True))
        elif self.process and a.jog:
            grid=QGridLayout()
            grid.setSpacing(5)
            for i,pair in enumerate(KEYS):
                grid.addWidget(label(f"J{i+1}   {JOINTS[i]}","muted"),i,0)
                for j,letter in enumerate(pair[::-1]):
                    cmd=("−  " if j==0 else "+  ")+letter.upper()
                    b=button(cmd,lambda checked=False,k=letter:self.send(k),"jog",30)
                    self.jogButtons[letter]=b
                    grid.addWidget(b,i,j+1)
            form.addLayout(grid)
            form.addWidget(label("每次点击或按键点动一次。按 Esc 停止任务。","mini",True))
        else:
            form.addWidget(label(a.hint,"hint",True))
            self.editors={}
            for f,val in self.saved.get(self.index,a.defaults()).items():
                editor=QLineEdit(val)
                editor.setMaximumWidth(160)
                editor.setToolTip(f"{FIELDS[f][2]} – {FIELDS[f][3]}")
                editor.setEnabled(not self.process)
                self.editors[f]=editor
                form.addLayout(row(label(FIELDS[f][0],"muted"),None,editor))
            if a.key=="1":
                form.addWidget(label("连接检查","title"))
                for text in ("01    底座上电，屏幕显示 Atom:ok",
                             "02    确认顶部串口，关闭其他控制程序",
                             "03    运行后核对六轴角度和应答"):
                    form.addWidget(label(text,"muted",True))
            if a.group >= "08" and a.command in ("measure", "export") and not self.process:
                self.batch_options(form, a)

            if a.group=="07" and a.command!="sample":
                form.addWidget(label("新数据与随包样本分开保存。","muted",True))
            if a.group<="06" and not self.process:
                form.addWidget(label("模拟运行可手动练习点动，不连接设备。" if a.jog else "模拟运行按默认参数自动演练，不接设备。","mini",True))
        form.addStretch(1)
        self.scroll.setWidget(contents)

    def batch_options(self,form,a):
        measure = a.command == "measure"
        combo = self.runChoice = QComboBox()
        combo.addItem("新建独立批次" if measure else "最近批次", None)
        root = a.path.parent / "data" / ".state"
        for path in sorted(root.glob("*/config.json"), reverse=True):
            try:
                cfg=json.loads(path.read_text(encoding="utf-8"))
                p=cfg["parameters"]
                state=json.loads((path.parent/"progress.json").read_text(encoding="utf-8"))
                if cfg["group"]!=a.group or p.get("csv") or p.get("trace_csv"):
                    continue
                if measure and (any(k.replace("-","_") not in p for k in self.editors) or p["cmd"]!="measure" or state["state"] in ("complete","early")):
                    continue
                if not measure and not any((path.parent/"records").glob("*.json")):
                    continue
                name=path.parent.name
                combo.addItem(f'{name[:8]} {name[9:15]}  ·  {state["completed"]}/{state["planned"]}', (name,p))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        form.addWidget(label("新建或续跑本实验" if measure else "选择本实验批次", "muted"))
        form.addWidget(combo)
        if measure:
            previous={k:e.text() for k,e in self.editors.items()}
            def change():
                selected=combo.currentData()
                for k,e in self.editors.items():
                    e.setText(str(selected[1][k.replace("-","_")]) if selected else previous[k])
                    e.setReadOnly(bool(selected))
            combo.currentIndexChanged.connect(change)
            def preset(full):
                combo.setCurrentIndex(0)
                values=a.defaults()
                if full and a.group=="09":
                    values.update(offsets="0,1,3,5", trials="8")
                if not full:
                    values["trials"]="1"
                    if a.group=="08":
                        values["heights"]="120"
                    if a.group=="10":
                        values.update(gains="0.8",modes="1")
                for key,val in values.items():
                    if key in ("trials","heights","offsets","gains","modes"):
                        self.editors[key].setText(val)
            form.addLayout(row(button("小样试跑",lambda: preset(False),"small",29),
                               button("正式分组",lambda: preset(True),"small",29)))
        form.addWidget(label("原始 CSV 保存在本实验 data / runs 的独立批次中。","mini",True))

    def armed(self,enabled):
        self.ready=enabled
        for b in getattr(self,"jogButtons",{}).values():
            b.setEnabled(enabled)
        a=self.task
        self.context["x"].setText(("对中 X" if a.command=="probe" else "自动抓取 X") if a.group=="11" else "回零 X")
        needs_confirm=(a.group=="08" and a.command=="measure"
                       or a.group in ("09","10","11") and a.command in ("probe","measure"))
        for k,btn in self.context.items():
            show=(a.jog and k=="p" or a.key in ("12","14") and k=="c"
                  or k=="x" and (a.key=="7" or a.group=="11" and a.moving)
                  or k in ("+","q") and needs_confirm
                  or k=="q" and a.group=="08" and a.command.startswith("probe"))
            btn.setVisible(bool(show))
            btn.setEnabled(enabled)

    def open_folder(self):
        path = self.task.path.parent
        if self.task.group >= "08" and self.task.command in ("manual","measure","export"):
            runs = path / "data" / "runs"
            selected = self.runChoice.currentData() if self.runChoice else None
            if runs.is_dir():
                path = runs / selected[0] if selected else runs
        if not QDesktopServices.openUrl(QUrl.fromLocalFile(str(path))):
            self.log(f"无法打开实验目录 {self.task.path.parent}")

    def help(self):
        QMessageBox.information(self,"操作说明",
            "F5  启动当前操作     Esc  请求停止     F1  查看说明\n"
            "解除暂停  结束当前任务后使用，先停止旧动作，再核实静止并解除暂停。\n"
            "Ctrl（Mac 用 ⌘）+ ↑ / ↓  切换任务     Tab  切换焦点\n\n"
            "03、06、07 以及 11 手动定位模式支持关节点动。\n"
            "Q/A、W/S、E/D、R/F、T/G、Y/H 分别控制 J1–J6 加减。\n"
            "C 拍照，P 看状态。X 在 03 回零，在 11 切换到自动抓取。\n"
            "实验等待时点「继续」或按 Enter，Q 取消本轮。\n\n"
            "01–06 的模拟运行只调用虚拟设备，使用脚本默认值。\n"
            "07 可用随包样本验证。08–11 独立采集原始 CSV，恢复 CSV 无需连接设备。\n"
            "软件停止需要通信正常。异常时请使用现场急停或断电。")

    def confirm(self,text):
        dlg=QMessageBox(QMessageBox.Warning,"实机动作确认",text,
                        QMessageBox.Ok|QMessageBox.Cancel,self)
        dlg.button(QMessageBox.Ok).setText("已清场，执行动作")
        dlg.button(QMessageBox.Cancel).setText("取消")
        dlg.setDefaultButton(QMessageBox.Cancel)
        return dlg.exec()==QMessageBox.Ok

    def start(self,simulation=False,recovery=False):
        if self.process:
            return
        a=self.task
        params={f:e.text() for f,e in self.editors.items()}
        if self.runChoice is not None and self.runChoice.currentData():
            params["_batch"]=self.runChoice.currentData()[0]
        port=self.ports.currentData()
        cam=self.cams.currentData()
        if recovery:
            if simulation or not port:
                self.log("请先刷新设备并选择机械臂串口。")
                return
            if not self.confirm(f"实机解除暂停与清错   ·   {port}\n\n"
                    "先检查上电、静止和错误码。已暂停时先停止旧动作、核实停稳，仅允许清除 32–34 号错误，再解除暂停。"
                    "无异常则不操作。不会归零或启动实验。\n\n"
                    "预期各轴保持原位，但恢复指令可能使旧动作继续。"
                    "请确认工作区和线缆已清空，人在活动范围外且能随时断电。"):
                return
        elif not simulation or a.jog:
            try:
                a.arguments(params)
                if not simulation and (a.moving or a.devices=="S") and not port:
                    raise ValueError("请连接并选择机械臂串口，然后刷新设备。")
                if not simulation and "C" in a.devices and not cam:
                    raise ValueError("请连接并选择末端相机，然后刷新设备。")
            except ValueError as exc:
                self.log(str(exc))
                return
            if a.moving and not simulation:
                info=f"{a.group}  {a.title}    ·    {port}\n\n{a.hint}\n"
                if params:
                    info+="\n"+"   ".join(FIELDS[k][0]+" "+v for k,v in params.items() if k in FIELDS)+"\n"
                if params.get("_batch"):
                    info+=f"续跑 {params['_batch']}，跳过已完成项目。请先处理上次中断并确认设备静止、夹爪空载。\n"
                if a.command=="measure":
                    count=int(params["trials"].strip())
                    for k in ("heights","gains","modes","offsets"):
                        if k in params:
                            count*=len(params[k].replace("，",",").split(","))
                    info+=f"本实验完整计划 {count*(2 if a.group=='08' else 1)} 次，组内自动重复。\n"
                if a.group in ("09","11") and a.claw:
                    info+="确认相机安装与手眼标定一致，夹爪空载，抓取高度适合当前物体。\n"
                if cam:
                    info+=f"\n相机 {cam[0]}   {cam[1]}\n"
                if not self.confirm(info+"\n启动前会检查暂停和错误。仅处理静止时的暂停及 32–34 号错误。\n请确认底座固定、工作区和线缆无干涉，人员在活动范围外且能随时断电。"):
                    return
        self.saved[self.index]={k:v for k,v in params.items() if k in FIELDS}
        self.recovering=recovery
        self.sim=simulation
        self.cancelled=False
        self.stop_unconfirmed=False
        self.pending=""
        self.decoder=codecs.getincrementaldecoder("utf-8")("replace")
        self.gauges.values=None
        self.preview.image=None
        self.views.currentWidget().update()
        self.reading.setText("模拟设备" if simulation else "等待读取")
        self.telemetry.setText("使用临时目录，不写入实验数据" if simulation else a.title)
        self.feedback.setText("正在启动…")
        self.state.setText("模拟运行" if simulation else "实机运行" if a.moving else "运行中")
        if recovery:
            self.state.setText("解除暂停中")
            self.telemetry.setText("实机状态检查  ·  "+port)
            self.log("解除暂停  ·  "+port)
        else:
            self.log(f"{a.group}   {a.title}   /   {self.state.text()}")
        p=QProcess(self)
        self.process=p
        self.lock_controls(True)
        p.setProcessChannelMode(QProcess.MergedChannels)
        p.readyReadStandardOutput.connect(self.consume)
        p.finished.connect(self.done)
        p.errorOccurred.connect(self.failure)
        p.setWorkingDirectory(str(HERE.parent))
        request=dict(index=self.index,params=params,port=port,camera=cam,simulation=simulation,recovery=recovery)
        p.start(sys.executable,["-B","-X","utf8","-u",str(HERE/"task_worker.py"),json.dumps(request)])

    def lock_controls(self,running):
        self.mode_badge()
        for b in self.nav+[self.selector,self.startBtn,self.simBtn,self.ports,self.cams,self.refresh,self.resumeBtn]:
            b.setEnabled(not running)
        self.stopBtn.setEnabled(running)
        self.populate()
        self.armed(False)
        self.setFocus()

    def failure(self,err):
        if err==QProcess.FailedToStart:
            self.log("无法启动运行环境，请完整解压安装包。")
            self.done(1)

    def consume(self):
        if not self.process:
            return
        data=self.decoder.decode(bytes(self.process.readAllStandardOutput()))
        lines=(self.pending+data).replace("\r","\n").split("\n")
        self.pending=lines.pop()
        for line in lines:
            if line.startswith("@@GUI "):
                try:
                    event,value=json.loads(line[6:])
                    self.update_event(event,value)
                except (ValueError,TypeError) as exc:
                    self.log("界面消息读取失败 "+str(exc))
            elif line.strip():
                line=re.sub(r"\x1b\[[0-9;]*[a-zA-Z]","",line)
                if "Ctrl+C" in line and "只有它" in line:
                    line="C 保存照片，P 查看状态，Esc 请求停止。"
                elif "只能在终端" in line or "只能 Ctrl+C" in line:
                    line=line.split("（只能")[0].split("先点一下")[0]+"按 Esc 或点击停止任务。"
                else:
                    line=line.replace("Ctrl+C","Esc").replace("终端回车","继续按钮")
                if "停止未确认" in line:
                    self.stop_unconfirmed=True
                self.log(line[:900])

    def update_event(self,event,value):
        if event=="ready" and not self.cancelled:
            self.armed(True)
            self.feedback.setText("运行中，请留意下方操作提示")
        elif event=="image":
            import base64
            pix=QPixmap()
            if pix.loadFromData(base64.b64decode(value)):
                self.preview.image=pix
                self.preview.update()
                self.reading.setText(("模拟  " if self.sim else "")+f"{pix.width()} × {pix.height()}    {QTime.currentTime().toString()}")
        elif event=="angles":
            self.gauges.values=value
            self.gauges.update()
            if self.views.currentIndex()==0:
                self.reading.setText(("模拟  " if self.sim else "回读  ")+QTime.currentTime().toString())
            else:
                self.telemetry.setText("   ".join(f"J{i+1} {v:.1f}°" for i,v in enumerate(value)))
        elif event=="coords":
            self.telemetry.setText("末端坐标    "+"     ".join(f"{k}  {v:.1f}" for k,v in zip("XYZ",value))+"  mm")
        elif event=="motion":
            self.feedback.setText(value)
            self.log(value)

    def send(self,k):
        if not self.process or not self.ready or self.cancelled:
            return
        if k=="x" and not self.sim:
            action=("六轴将向零位转动。" if self.task.key=="7" else
                    "机械臂会对中金桔，检查夹爪，不下降抓取。" if self.task.command=="probe" else
                    "机械臂会自动对中、下降并抓取金桔。")
            if not self.confirm(action+"\n请确认工作区已清空。"):
                return
        if self.process and self.ready:
            self.process.write((k+"\n").encode("ascii"))

    def stop(self):
        if self.process and not self.cancelled:
            self.cancelled=True
            self.armed(False)
            self.stopBtn.setEnabled(False)
            self.feedback.setText("正在请求停止，异常时请立即使用现场急停或断电。")
            self.state.setText("停止中")
            self.log("已请求停止，等待程序释放设备。")
            self.process.write(b"stop\n")
            if not self.recovering and (self.sim or not self.task.moving):
                proc=self.process
                QTimer.singleShot(2500,lambda:proc.kill() if proc is self.process else None)

    def done(self,code,*args):
        if not self.process:
            return
        self.consume()
        if self.pending.strip():
            self.log(self.pending[:900])
        self.process.deleteLater()
        self.process=None
        recovery=self.recovering
        self.recovering=False
        status=("模拟已结束" if self.cancelled and self.sim else "任务已中止" if self.cancelled else "模拟通过" if not code and self.sim
                else "已确认未暂停" if recovery and not code else "请核对暂停状态" if recovery
                else "任务完成" if not code else f"未完成 · {code}")
        if self.stop_unconfirmed:
            status="停止未确认，请检查现场"
        elif code==2 and self.task.command=="measure" and not self.cancelled:
            status="未完成，请查看待补测项目"
        self.state.setText(status)
        self.feedback.setText(status+("，请查看运行记录" if code else ""))
        self.log(status)
        self.lock_controls(False)

    def eventFilter(self,obj,event):
        if event.type()!=QEvent.KeyPress or not self.isActiveWindow() or QApplication.activeModalWidget():
            return False
        k=event.key()
        if k==Qt.Key_Escape:
            self.stop()
            return True
        if self.process:
            if not self.ready or event.isAutoRepeat() or event.modifiers()!=Qt.NoModifier:
                return False
            ch=chr(k).lower() if 65<=k<=90 else "+" if k in (Qt.Key_Return,Qt.Key_Enter,Qt.Key_Space) else ""
            btn=self.context.get(ch)
            if ch in self.jogButtons or (btn and btn.isVisible() and btn.isEnabled()):
                self.send(ch)
                return True
        elif not event.isAutoRepeat():
            if k==Qt.Key_F1:
                self.help()
                return True
            if k==Qt.Key_F5:
                self.start()
                return True
            if event.modifiers()==Qt.ControlModifier and k in (Qt.Key_Up,Qt.Key_Down):
                self.select((int(self.task.group)-1+(1 if k==Qt.Key_Down else -1))%11)
                return True
        return False

    def closeEvent(self,event):
        if self.process:
            self.stop()
            event.ignore()
            self.log("等待任务退出后请再次关闭窗口。")
        else:
            QApplication.instance().removeEventFilter(self)
            event.accept()


def main():
    app=QApplication(sys.argv)
    app.setStyle("Fusion")
    style = CSS
    if launcher.MAC:
        style = style.replace("Microsoft YaHei UI","PingFang SC").replace(
            "Segoe UI","Helvetica Neue").replace("Consolas","Menlo")
    app.setStyleSheet(style)
    ui=Console()
    ui.show()
    return app.exec()


if __name__=="__main__":
    sys.exit(main())


