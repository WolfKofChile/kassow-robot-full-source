
import sys
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QLabel, QPushButton, QTextEdit,
    QGroupBox, QMessageBox, QComboBox,
    QDialog,
    QLineEdit,
    QSlider,
    QSpinBox,
    QDoubleSpinBox,
    QCheckBox
)


class RobotGUI(QMainWindow):
    completed_signal = Signal(str)

    def __init__(self, ros):
        super().__init__()
        
        self.ros = ros
        self.custom_speed = 30
        self.joint_labels = []
        self.custom_dialog = None
        self.setWindowTitle("KASSOW KR0810 CONTROL")
        self.resize(1400, 850)
        self.completed_signal.connect(self.show_completed)
        self.setStyleSheet("""
        QMainWindow{background:#1b1d23;}
        QLabel{color:white;font-size:14px;}
        QGroupBox{
            border:2px solid #3d8bfd;
            border-radius:12px;
            margin-top:22px;
            padding-top:12px;
            color:white;
            font-size:15px;
            font-weight:bold;
        }
        QGroupBox::title{
            subcontrol-origin:margin;
            subcontrol-position:top left;
            left:15px;
            padding:0 10px;
            background:#1b1d23;
        }
        QPushButton{
            background:#2979ff;
            color:white;
            border-radius:8px;
            min-height:40px;
            font-size:14px;
        }
        QPushButton:hover{background:#4da3ff;}
        QTextEdit{
            background:#111;
            color:#00ff66;
            border-radius:8px;
        }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        title = QLabel("KASSOW KR0810 CONTROL SYSTEM")
        title.setAlignment(Qt.AlignCenter)
        title.setFont(QFont("Arial", 20, QFont.Bold))
        root.addWidget(title)

        middle = QHBoxLayout()

        # Left
        left = QVBoxLayout()

        status = QGroupBox("Robot Status")
        sv = QVBoxLayout(status)
        sv.addWidget(QLabel("Robot : Connected"))
        sv.addWidget(QLabel("ROS2 : Running"))
        sv.addWidget(QLabel("Mode : Manual"))
        sv.addWidget(QLabel("Speed : 50%"))
        left.addWidget(status)

        joint = QGroupBox("Joint Position")
        gv = QVBoxLayout(joint)
        for i in range(7):
            lbl = QLabel(f"Joint {i+1} : 0.00°")
            self.joint_labels.append(lbl)
            gv.addWidget(lbl)
        left.addWidget(joint)
        middle.addLayout(left, 2)

        # Center
        center = QVBoxLayout()
        robot = QLabel("🤖\n\nKASSOW KR0810")
        robot.setAlignment(Qt.AlignCenter)
        robot.setStyleSheet("background:#2a2d35;border-radius:15px;font-size:28px;")
        center.addWidget(robot)
        middle.addLayout(center, 4)

        # Right
        right = QVBoxLayout()

        motion = QGroupBox("Motion")
        mg = QGridLayout(motion)

        names = ["HOME","START","STOP","RESET","ENABLE","DISABLE"]
        r = c = 0
        for name in names:
            b = QPushButton(name)

            if name == "HOME" and hasattr(self.ros, "home"):
                b.clicked.connect(self.ros.home)

            if name == "STOP" and hasattr(self.ros, "stop_jog"):
                b.clicked.connect(self.ros.stop_jog)

            mg.addWidget(b, r, c)
            c += 1
            if c == 2:
                c = 0
                r += 1

        right.addWidget(motion)

        jog = QGroupBox("Jog Control")
        joggrid = QGridLayout(jog)

        for i in range(7):
            plus = QPushButton(f"J{i+1}+")
            minus = QPushButton(f"J{i+1}-")

            plus.pressed.connect(
                lambda j=i: self.ros.jog_joint(j, 10.0)
            )
            plus.released.connect(self.ros.stop_jog)

            minus.pressed.connect(
                lambda j=i: self.ros.jog_joint(j, -10.0)
            )
            minus.released.connect(self.ros.stop_jog)

            joggrid.addWidget(plus, i, 0)
            joggrid.addWidget(minus, i, 1)

        right.addWidget(jog)
        middle.addLayout(right, 2)

        root.addLayout(middle)

       # ================= PROGRAM =================

        prog = QGroupBox("Program")
        ph = QHBoxLayout(prog)

        btn_pick = QPushButton("Pick & Place")
        btn_inspection = QPushButton("Inspection")
        btn_home = QPushButton("Home")
        btn_custom = QPushButton("Custom")
        btn_custom.clicked.connect(self.open_custom)
        ph.addWidget(btn_custom)
        btn_pick.clicked.connect(self.open_pick_place)

        btn_inspection.clicked.connect(self.open_inspection)
        

        btn_home.clicked.connect(
            self.ros.home
        )

        btn_custom.clicked.connect(
            self.open_custom
        )

        ph.addWidget(btn_pick)
        ph.addWidget(btn_inspection)
        ph.addWidget(btn_home)
        ph.addWidget(btn_custom)

        root.addWidget(prog)

        # ================= LOG =================

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(100)

        self.log.append("Robot Ready...")
        self.log.append("Waiting ROS2 Connection...")

        root.addWidget(self.log)
   
    def update_joint_position(self, pos):

        print("GUI:", pos)

        for i in range(min(7, len(pos))):
            self.joint_labels[i].setText(
                f"Joint {i+1}: {pos[i]:.2f}"
            )

    def add_log(self, text):
        self.log.append(text)
    def open_custom(self):

        print("========== CUSTOM PRESSED ==========", flush=True)

        try:

            if not hasattr(self, "custom_dialog") or self.custom_dialog is None:

                print("Creating CustomMotionDialog...", flush=True)

                self.custom_dialog = CustomMotionDialog(
                    self.ros,
                    self
                )

                print("CustomMotionDialog created", flush=True)

            # Mở lại dialog
            self.custom_dialog.show()
            self.custom_dialog.raise_()
            self.custom_dialog.activateWindow()

            print("CustomMotionDialog shown", flush=True)

        except Exception as e:

            print("========== CUSTOM ERROR ==========", flush=True)
            print(type(e).__name__, ":", e, flush=True)
    def show_completed(self, text):

        msg = QMessageBox(self)
        msg.setWindowTitle("Completed")
        msg.setText(f"✓  {text}")
        msg.setIcon(QMessageBox.Information)

        msg.setStyleSheet("""
            QMessageBox {
                background-color: #1b1d23;
                border: 2px solid #3d8bfd;
            }

            QMessageBox QLabel {
                color: white;
                font-size: 16px;
                font-weight: bold;
                padding: 10px;
                min-width: 250px;
            }

            QMessageBox QPushButton {
                background-color: #2979ff;
                color: white;
                border: none;
                border-radius: 7px;
                padding: 8px 25px;
                min-width: 70px;
                min-height: 35px;
                font-size: 14px;
                font-weight: bold;
            }

            QMessageBox QPushButton:hover {
                background-color: #4da3ff;
            }
        """)

        msg.exec()
    def open_inspection(self):

        print("========== INSPECTION PRESSED ==========", flush=True)

        if not hasattr(self, "inspection_dialog") or self.inspection_dialog is None:

            self.inspection_dialog = QDialog(self)
            self.inspection_dialog.setWindowTitle("Inspection")
            self.inspection_dialog.setFixedSize(350, 180)

            layout = QVBoxLayout(self.inspection_dialog)

            title = QLabel("GRIPPER CONTROL")
            title.setAlignment(Qt.AlignCenter)

            btn_open = QPushButton("OPEN")
            btn_close = QPushButton("CLOSE")

            btn_open.clicked.connect(self.ros.gripper_open)
            btn_close.clicked.connect(self.ros.gripper_close)

            layout.addWidget(title)
            layout.addWidget(btn_open)
            layout.addWidget(btn_close)

        self.inspection_dialog.show()
        self.inspection_dialog.raise_()
        self.inspection_dialog.activateWindow()

    def open_pick_place(self):

        print("========== PICK & PLACE PRESSED ==========", flush=True)

        if not hasattr(self, "pick_place_dialog") or self.pick_place_dialog is None:

            self.pick_place_dialog = QDialog(self)
            self.pick_place_dialog.setWindowTitle("Pick & Place")
            self.pick_place_dialog.setFixedSize(350, 220)

            layout = QVBoxLayout(self.pick_place_dialog)

            title = QLabel("PICK & PLACE")
            title.setAlignment(Qt.AlignCenter)

            # Pick from
            pick_layout = QHBoxLayout()

            pick_label = QLabel("Pick from:")
            self.pick_combo = QComboBox()
            self.pick_combo.addItems(["A", "B"])

            pick_layout.addWidget(pick_label)
            pick_layout.addWidget(self.pick_combo)

            # Place to
            place_layout = QHBoxLayout()

            place_label = QLabel("Place to:")
            self.place_combo = QComboBox()
            self.place_combo.addItems(["A", "B"])

            place_layout.addWidget(place_label)
            place_layout.addWidget(self.place_combo)

            # Start
            start_btn = QPushButton("START")
            start_btn.clicked.connect(self.start_pick_place)

            layout.addWidget(title)
            layout.addLayout(pick_layout)
            layout.addLayout(place_layout)
            layout.addWidget(start_btn)

        self.pick_place_dialog.show()
        self.pick_place_dialog.raise_()
        self.pick_place_dialog.activateWindow()

    def start_pick_place(self):

        print("========== START PICK PLACE ==========", flush=True)

        try:
            pick = self.pick_combo.currentText()
            place = self.place_combo.currentText()

            print("Pick from:", pick, flush=True)
            print("Place to:", place, flush=True)

            if pick == place:
                QMessageBox.warning(
                    self.pick_place_dialog,
                    "Invalid",
                    "Pick from và Place to phải khác nhau!"
                )
                return

            # =========================
            # LẤY A / B TỪ CUSTOM
            # =========================

            if not hasattr(self, "custom_dialog") or self.custom_dialog is None:
                self.add_log("✗ Custom chưa được mở")
                return

            pointA = [
                box.value()
                for box in self.custom_dialog.pointA
            ]

            pointB = [
                box.value()
                for box in self.custom_dialog.pointB
            ]

            speed = self.custom_dialog.speed.value()
            repeat = self.custom_dialog.repeat.value()
            loop = self.custom_dialog.loop.isChecked()

            print("Point A:", pointA, flush=True)
            print("Point B:", pointB, flush=True)
            print("Speed:", speed, flush=True)
            print("Repeat:", repeat, flush=True)
            print("Loop:", loop, flush=True)

            self.add_log(
                f"Pick & Place: {pick} → {place}"
            )

            print(
                "========== CALL ROS PICK PLACE ==========",
                flush=True
            )

            self.ros.pick_and_place(
                pointA,
                pointB,
                pick,
                place,
                speed,
                repeat,
                loop
            )

        except Exception as e:

            print(
                "========== PICK PLACE GUI ERROR ==========",
                flush=True
            )

            print(
                type(e).__name__,
                ":",
                str(e),
                flush=True
            )

            self.add_log(
                f"✗ Pick & Place ERROR: {e}"
            )
class CustomMotionDialog(QDialog):

    def __init__(self, ros, parent=None):
        super().__init__(parent)
        self.ros = ros

        self.setWindowTitle("Custom Motion")
        self.resize(700, 420)

        layout = QVBoxLayout(self)


        # ================= Point A =================

        groupA = QGroupBox("Point A")
        gridA = QGridLayout(groupA)

        self.pointA = []

        for i in range(7):
            gridA.addWidget(QLabel(f"Joint {i+1}"), i, 0)

            box = QDoubleSpinBox()
            box.setDecimals(2)
            box.setRange(-360, 360)
            box.setSingleStep(1.0)

            self.pointA.append(box)
            gridA.addWidget(box, i, 1)

        btnA = QPushButton("Get Current Position")
        btnA.clicked.connect(self.getA)
        gridA.addWidget(btnA, 7, 0, 1, 2)

       

        # ================= Point B =================

        groupB = QGroupBox("Point B")
        gridB = QGridLayout(groupB)

        self.pointB = []

        for i in range(7):
            gridB.addWidget(QLabel(f"Joint {i+1}"), i, 0)

            box = QDoubleSpinBox()
            box.setDecimals(2)
            box.setRange(-360, 360)
            box.setSingleStep(1.0)

            self.pointB.append(box)
            gridB.addWidget(box, i, 1)

        btnB = QPushButton("Get Current Position")
        btnB.clicked.connect(self.getB)
        gridB.addWidget(btnB, 7, 0, 1, 2)

        
        top = QHBoxLayout()

        top.addWidget(groupA)
        top.addWidget(groupB)

        layout.addLayout(top)
        # ================= SPEED =================

        speedBox = QGroupBox("Speed")
        speedLayout = QVBoxLayout(speedBox)

        line = QHBoxLayout()

        lblSlow = QLabel("🐢 Slow")
        lblFast = QLabel("Fast 🚀")

        self.speed = QSlider(Qt.Horizontal)
        self.speed.setRange(1, 100)
        

        self.speed.setStyleSheet("""
        QSlider::groove:horizontal{
            border:1px solid #555;
            background:#444;
            height:10px;
            border-radius:5px;
        }

        QSlider::sub-page:horizontal{
            background:#2979ff;
            border-radius:5px;
        }

        QSlider::add-page:horizontal{
            background:#777;
            border-radius:5px;
        }

        QSlider::handle:horizontal{
            background:white;
            border:2px solid #2979ff;
            width:20px;
            height:20px;
            margin:-7px 0;
            border-radius:10px;
        }

        QSlider::handle:horizontal:hover{
            background:#eeeeee;
        }
        """)

        self.speedValue = QLabel("30 %")
        self.speedValue.setAlignment(Qt.AlignCenter)
        self.speedValue.setStyleSheet("""
        font-size:20px;
        font-weight:bold;
        color:#2979ff;
        """)
        self.speedValue.setFixedWidth(80)

        self.speed.valueChanged.connect(self.update_speed)

        line.addWidget(lblSlow)
        line.addWidget(self.speed)
        line.addWidget(lblFast)
        line.addWidget(self.speedValue)

        speedLayout.addLayout(line)

        layout.addWidget(speedBox)
        
        
        # ================= Repeat =================

        repeatBox = QGroupBox("Repeat")

        repeatLayout = QHBoxLayout(repeatBox)

        self.repeat = QSpinBox()
        self.repeat.setRange(1, 100)
        self.repeat.setValue(3)

        self.loop = QCheckBox("Loop forever")

        repeatLayout.addWidget(QLabel("Repeat"))
        repeatLayout.addWidget(self.repeat)
        repeatLayout.addStretch()
        repeatLayout.addWidget(self.loop)

        layout.addWidget(repeatBox)

        # ================= Buttons =================

        btnLayout = QHBoxLayout()

        moveA = QPushButton("Move A")
        moveB = QPushButton("Move B")
        run = QPushButton("Run A → B")
        close = QPushButton("Close")

        moveA.clicked.connect(self.moveA)
        moveB.clicked.connect(self.moveB)
        print("MOVE B BUTTON CONNECTED", flush=True)
        run.clicked.connect(self.runAB)
        close.clicked.connect(self.hide)

        btnLayout.addWidget(moveA)
        btnLayout.addWidget(moveB)
        btnLayout.addWidget(run)
        btnLayout.addWidget(close)

        layout.addLayout(btnLayout)

    # ======================================================

    def getA(self):

        pos=self.ros.get_current_joint()

        for i in range(7):
            self.pointA[i].setValue(pos[i])

        self.parent().add_log("Capture Point A")

    # ======================================================

    def getB(self):

        pos=self.ros.get_current_joint()

        for i in range(7):
            self.pointB[i].setValue(pos[i])

        self.parent().add_log("Capture Point B")
    # ======================================================

    def moveA(self):
        print("========== MOVE A PRESSED ==========", flush=True)

        point = [box.value() for box in self.pointA]
        speed = self.speed.value()

        print("Point A:", point, flush=True)

        self.ros.move_point(point, speed)

        self.parent().add_log("Moving to Point A...")


    def moveB(self):
        print("========== MOVE B PRESSED ==========", flush=True)

        point = [box.value() for box in self.pointB]
        speed = self.speed.value()

        print("Point B:", point, flush=True)

        self.ros.move_point(point, speed, "Move B")

        self.parent().add_log("Moving to Point B...")

    def runAB(self):
        print("========== RUN A -> B PRESSED ==========", flush=True)

        try:
            pointA = [box.value() for box in self.pointA]
            pointB = [box.value() for box in self.pointB]

            speed = self.speed.value()
            repeat = self.repeat.value()
            loop = self.loop.isChecked()

            print("Point A:", pointA, flush=True)
            print("Point B:", pointB, flush=True)
            print("Speed:", speed, flush=True)
            print("Repeat:", repeat, flush=True)
            print("Loop:", loop, flush=True)

            self.parent().add_log("Running A -> B")

            self.ros.run_ab(
                pointA,
                pointB,
                speed,
                repeat,
                loop
            )

        except Exception as e:
            print("RUN AB ERROR:", type(e).__name__, str(e), flush=True)
            self.parent().add_log(
                f"RUN AB ERROR: {type(e).__name__}: {e}"
        )
    def get_speed(self):
        return self.speed.value()
    def update_speed(self, value):

        self.speedValue.setText(f"{value} %")

        self.parent().set_speed(value)

        self.parent().add_log(f"Speed = {value}%")
