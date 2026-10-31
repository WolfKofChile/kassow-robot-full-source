#!/usr/bin/env python3
import sys
import rclpy
from PySide6.QtWidgets import QApplication
from PySide6.QtCore import QTimer
from GUI import RobotGUI
from ros_node import RosNode

def main():
    rclpy.init()
    app=QApplication(sys.argv)
    ros=RosNode()
    gui=RobotGUI(ros)
    ros.set_gui(gui)
    gui.show()

    timer=QTimer()
    timer.timeout.connect(lambda: rclpy.spin_once(ros, timeout_sec=0.0))
    timer.start(20)

    rc=app.exec()
    ros.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)

if __name__=="__main__":
    main()  
