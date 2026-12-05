#!/usr/bin/env python

from distutils.version import LooseVersion
import math
from threading import Lock

import python_qt_binding
import python_qt_binding.QtCore as QtCore
from python_qt_binding.QtCore import QEvent
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtCore import qWarning
from python_qt_binding.QtCore import Slot
from python_qt_binding.QtGui import QBrush
from python_qt_binding.QtGui import QColor
from python_qt_binding.QtGui import QFont
from python_qt_binding.QtGui import QIcon
from python_qt_binding.QtGui import QPainter
from python_qt_binding.QtGui import QPen

from jsk_rqt_plugins.compat import ros_compat, ROS_VERSION
from jsk_rqt_plugins.compat import qt_enum
from rqt_gui_py.plugin import Plugin
from std_msgs.msg import Bool
if ROS_VERSION == 2:
    # std_msgs/Time does not exist on ROS 2, builtin_interfaces/Time is the
    # time itself
    from builtin_interfaces.msg import Time
else:
    from std_msgs.msg import Time

if LooseVersion(python_qt_binding.QT_BINDING_VERSION).version[0] >= 5:
    if LooseVersion(python_qt_binding.QT_BINDING_VERSION).version[0] >= 6:
        from python_qt_binding.QtGui import QAction  # QtGui since Qt6
    else:
        from python_qt_binding.QtWidgets import QAction
    from python_qt_binding.QtWidgets import QMenu
    from python_qt_binding.QtWidgets import QWidget

else:
    from python_qt_binding.QtGui import QAction
    from python_qt_binding.QtGui import QMenu
    from python_qt_binding.QtGui import QWidget


class DRCEnvironmentViewer(Plugin):
    def __init__(self, context):
        super(DRCEnvironmentViewer, self).__init__(context)
        self.setObjectName("DRCEnvironmentViewer")
        self._widget = DRCEnvironmentViewerWidget(getattr(context, 'node', None))
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()


class DRCEnvironmentViewerWidget(QWidget):
    _SMILEY = ":)"
    _FROWN = ":("
    _OK_COLOR = QColor("#18FFFF")
    _DISABLED_COLOR = QColor("#BDBDBD")
    _BLACKOUT_COLOR = QColor("#F44336")

    def __init__(self, node=None):
        self.lock = Lock()
        super(DRCEnvironmentViewerWidget, self).__init__()
        self._node = node
        self.is_disabled = False
        self.is_blackout = False
        self.next_whiteout_time = ros_compat.now_sec(self._node)
        self.blackout_time = ros_compat.now_sec(self._node)
        self.event = None
        self.sub_is_disabled = ros_compat.create_subscription(self._node,
            "/drc_2015_environment/is_disabled",
            Bool, self.isDisabledCallback)
        self.sub_is_blackout = ros_compat.create_subscription(self._node,
            "/drc_2015_environment/is_blackout",
            Bool, self.isBlackoutCallback)
        self.sub_next_whiteout_time = ros_compat.create_subscription(self._node,
            "/drc_2015_environment/next_whiteout_time",
            Time, self.nextWhiteoutTimeCallback)
        self._update_plot_timer = QTimer(self)
        self._update_plot_timer.timeout.connect(self.redraw)
        self._update_plot_timer.start(int(1000 / 15))

    def shutdown(self):
        # The Qt timer outlives the rclpy context otherwise (ROS 2)
        self._update_plot_timer.stop()

    def isDisabledCallback(self, msg):
        with self.lock:
            self.is_disabled = msg.data

    def isBlackoutCallback(self, msg):
        with self.lock:
            if not self.is_blackout and msg.data:
                self.blackout_time = ros_compat.now_sec(self._node)
            self.is_blackout = msg.data

    def nextWhiteoutTimeCallback(self, msg):
        with self.lock:
            self.next_whiteout_time = ros_compat.stamp_to_sec(
                msg if ROS_VERSION == 2 else msg.data)

    def redraw(self):
        self.update()
        # if self.event:
        #     self.paintEvent(self.event)

    def paintEvent(self, event):
        with self.lock:
            self.event = event
            rect = event.rect()
            qp = QPainter()
            qp.begin(self)
            radius = min(rect.width(), rect.height()) - 50
            qp.setFont(QFont('Helvetica', 100))
            qp.setPen(QPen(QBrush(QColor(255, 255, 255)), 20))

            if self.is_disabled:
                qp.fillRect(rect, self._DISABLED_COLOR)
                qp.drawText(rect, qt_enum(QtCore.Qt, 'AlignmentFlag', 'AlignCenter'), self._FROWN)
            elif self.is_blackout:
                qp.fillRect(rect, self._BLACKOUT_COLOR)
                qp.drawText(rect, qt_enum(QtCore.Qt, 'AlignmentFlag', 'AlignCenter'), self._FROWN)
                time_diff = (
                    self.next_whiteout_time - ros_compat.now_sec(self._node))
                if time_diff < 0:
                    time_diff = 0
                time_ratio = time_diff / (
                    self.next_whiteout_time - self.blackout_time)
                qp.setFont(QFont('Helvetica', 30))
                qp.drawText(
                    0, rect.height() - 150, rect.width(), 150,
                    qt_enum(QtCore.Qt, 'AlignmentFlag', 'AlignCenter'), "%.1f sec" % time_diff)
                # 0-360
                if time_ratio > 0:
                    rad = int(math.fmod(time_ratio * 360 + 90*16, 360) * 16)
                    qp.drawArc(
                        int((rect.width() - radius) / 2),
                        int((rect.height() - radius) / 2), radius, radius,
                        90*16, rad)
            else:
                qp.fillRect(rect, self._OK_COLOR)
                qp.drawText(rect, qt_enum(QtCore.Qt, 'AlignmentFlag', 'AlignCenter'), self._SMILEY)
            qp.end()
