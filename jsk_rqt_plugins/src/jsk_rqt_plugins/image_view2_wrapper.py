from distutils.version import LooseVersion
import math
import os
import sys
from threading import Lock, Thread

import cv2
import numpy as np
import python_qt_binding
from python_qt_binding.QtCore import pyqtSignal
from python_qt_binding.QtCore import pyqtSlot
from python_qt_binding.QtCore import QEvent
from python_qt_binding.QtCore import QSize
from python_qt_binding.QtCore import Qt
import python_qt_binding.QtCore as QtCore
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtCore import qWarning
from python_qt_binding.QtCore import Slot
from python_qt_binding.QtGui import QBrush
from python_qt_binding.QtGui import QColor
from python_qt_binding.QtGui import QFont
from python_qt_binding.QtGui import QIcon
from python_qt_binding.QtGui import QImage
from python_qt_binding.QtGui import QPainter
from python_qt_binding.QtGui import QPen
from python_qt_binding.QtGui import QPixmap
from python_qt_binding.QtGui import qRgb
import python_qt_binding.QtGui as QtGui
import yaml

from cv_bridge import CvBridge
from cv_bridge import CvBridgeError
from image_view2.msg import MouseEvent
from jsk_rqt_plugins.compat import ros_compat, ROS_VERSION
from jsk_rqt_plugins.compat import qt_enum, exec_dialog
from resource_retriever import get_filename
if ROS_VERSION == 1:
    import rospy
from rqt_gui_py.plugin import Plugin
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from .dialogs import ComboBoxDialog

if LooseVersion(python_qt_binding.QT_BINDING_VERSION).version[0] >= 5:
    if LooseVersion(python_qt_binding.QT_BINDING_VERSION).version[0] >= 6:
        from python_qt_binding.QtGui import QAction  # QtGui since Qt6
    else:
        from python_qt_binding.QtWidgets import QAction
    from python_qt_binding.QtWidgets import QComboBox
    from python_qt_binding.QtWidgets import QDialog
    from python_qt_binding.QtWidgets import QMenu
    from python_qt_binding.QtWidgets import QMessageBox
    from python_qt_binding.QtWidgets import QLabel
    from python_qt_binding.QtWidgets import QPushButton
    from python_qt_binding.QtWidgets import QSizePolicy
    from python_qt_binding.QtWidgets import QVBoxLayout
    from python_qt_binding.QtWidgets import QWidget

else:
    from python_qt_binding.QtGui import QAction
    from python_qt_binding.QtGui import QComboBox
    from python_qt_binding.QtGui import QDialog
    from python_qt_binding.QtGui import QMenu
    from python_qt_binding.QtGui import QMessageBox
    from python_qt_binding.QtGui import QLabel
    from python_qt_binding.QtGui import QPushButton
    from python_qt_binding.QtGui import QSizePolicy
    from python_qt_binding.QtGui import QVBoxLayout
    from python_qt_binding.QtGui import QWidget


class ImageView2Plugin(Plugin):
    """
    rqt wrapper for image_view2
    """
    def __init__(self, context):
        super(ImageView2Plugin, self).__init__(context)
        self.setObjectName("ImageView2Plugin")
        self._widget = ImageView2Widget(getattr(context, 'node', None))
        context.add_widget(self._widget)

    def save_settings(self, plugin_settings, instance_settings):
        self._widget.save_settings(plugin_settings, instance_settings)

    def restore_settings(self, plugin_settings, instance_settings):
        self._widget.restore_settings(plugin_settings, instance_settings)

    def trigger_configuration(self):
        self._widget.trigger_configuration()


class ScaledLabel(QLabel):
    def __init__(self, *args, **kwargs):
        QLabel.__init__(self)
        self._pixmap = QPixmap(self.pixmap())

    def resizeEvent(self, event):
        self.setPixmap(self._pixmap.scaled(
            self.width(), self.height(),
            qt_enum(QtCore.Qt, 'AspectRatioMode', 'KeepAspectRatio')))


class ImageView2Widget(QWidget):
    """
    Qt widget to communicate with image_view2
    """
    cv_image = None
    pixmap = None
    repaint_trigger = pyqtSignal()

    def __init__(self, node=None):
        super(ImageView2Widget, self).__init__()
        self._node = node
        self.left_button_clicked = False

        self.repaint_trigger.connect(self.redraw)
        self.lock = Lock()
        self.need_to_rewrite = False
        self.bridge = CvBridge()
        self.image_sub = None
        self.event_pub = None
        self.label = ScaledLabel()
        self.label.setAlignment(qt_enum(Qt, 'AlignmentFlag', 'AlignCenter'))
        self.label.setSizePolicy(
            QSizePolicy(qt_enum(QSizePolicy, 'Policy', 'Ignored'), qt_enum(QSizePolicy, 'Policy', 'Ignored')))
        # self.label.installEventFilter(self)
        vbox = QVBoxLayout(self)
        vbox.addWidget(self.label)
        self.setLayout(vbox)

        self._image_topics = []
        self._active_topic = None
        self.setMouseTracking(True)
        self.label.setMouseTracking(True)
        self._dialog = ComboBoxDialog()

        self._update_topic_thread = Thread(target=self.updateTopics)
        self._update_topic_thread.start()

        self.show()

    def trigger_configuration(self):
        # list the image topics again: the list made at startup is empty on
        # ROS 2 (discovery has not found any topic yet) and stale on ROS 1
        self.updateTopics()
        exec_dialog(self._dialog)
        number = self._dialog.combo_box.currentIndex()
        if not 0 <= number < len(self._image_topics):
            ros_compat.logwarn(self._node, "No image topic is found")
            return
        self.setupSubscriber(self._image_topics[number])

    def setupSubscriber(self, topic):
        if self.image_sub:
            if ROS_VERSION == 2:
                self._node.destroy_subscription(self.image_sub)
            else:
                self.image_sub.unregister()
        if ROS_VERSION == 2 and self.event_pub:
            self._node.destroy_publisher(self.event_pub)
        ros_compat.loginfo(self._node, "Subscribing %s" % (topic + "/marked"))
        self.image_sub = ros_compat.create_subscription(self._node, topic + "/marked",
                                          Image, 
                                          self.imageCallback)
        self.event_pub = ros_compat.create_publisher(
            self._node, topic + "/event", MouseEvent, queue_size=1)
        self._active_topic = topic

    def onActivated(self, number):
        self.setupSubscriber(self._image_topics[number])

    def imageCallback(self, msg):
        with self.lock:
            if msg.width == 0 or msg.height == 0:
                ros_compat.logdebug(self._node, "Looks input images is invalid")
                return
            cv_image = self.bridge.imgmsg_to_cv2(msg, msg.encoding)
            if msg.encoding == "bgr8":
                self.cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2RGB)
            elif msg.encoding == "rgb8":
                self.cv_image = cv_image
            self.numpy_image = np.asarray(self.cv_image)
            self.need_to_rewrite = True
            self.repaint_trigger.emit()

    def updateTopics(self):
        if ROS_VERSION == 2:
            published_topics = [
                (topic, topic_type) for topic, topic_types
                in self._node.get_topic_names_and_types()
                for topic_type in topic_types]
        else:
            published_topics = rospy.get_published_topics()
        # the topics published now, so that the ones which are gone are dropped
        image_topics = sorted(set(
            topic for (topic, topic_type) in published_topics
            if topic_type in ("sensor_msgs/Image", "sensor_msgs/msg/Image")))
        with self.lock:
            if image_topics != self._image_topics:
                self._image_topics = image_topics
                self._dialog.combo_box.clear()
                for topic in self._image_topics:
                    self._dialog.combo_box.addItem(topic)
                if self._active_topic in self._image_topics:
                    self._dialog.combo_box.setCurrentIndex(
                        self._image_topics.index(self._active_topic))

    @pyqtSlot()
    def redraw(self):
        with self.lock:
            if not self.need_to_rewrite:
                return
            if np.all(self.cv_image) is not None:
                size = self.cv_image.shape
                img = QImage(self.cv_image.data,
                             size[1], size[0], size[2] * size[1],
                             qt_enum(QImage, 'Format', 'Format_RGB888'))
                # convert to QPixmap
                self.pixmap = QPixmap(size[1], size[0])
                self.pixmap.convertFromImage(img)
                self.label.setPixmap(self.pixmap.scaled(
                    self.label.width(), self.label.height(),
                    qt_enum(QtCore.Qt, 'AspectRatioMode', 'KeepAspectRatio')))
                # self.label.setPixmap(self.pixmap)

    def mousePosition(self, e):
        label_x = self.label.x()
        label_y = self.label.y()
        label_width = self.label.width()
        label_height = self.label.height()
        pixmap_width = self.label.pixmap().width()
        pixmap_height = self.label.pixmap().height()
        x_offset = (label_width - pixmap_width) / 2.0 + label_x
        y_offset = (label_height - pixmap_height) / 2.0 + label_y
        return (e.x() - x_offset, e.y() - y_offset)

    def mouseMoveEvent(self, e):
        msg = MouseEvent()
        msg.header.stamp = ros_compat.stamp_now(self._node)
        msg.type = MouseEvent.MOUSE_MOVE
        msg.width = self.label.pixmap().width()
        msg.height = self.label.pixmap().height()
        x, y = self.mousePosition(e)
        msg.x = int(x)
        msg.y = int(y)
        if self.event_pub:
            self.event_pub.publish(msg)

    def mousePressEvent(self, e):
        msg = MouseEvent()
        msg.header.stamp = ros_compat.stamp_now(self._node)
        if e.button() == qt_enum(Qt, 'MouseButton', 'LeftButton'):
            msg.type = MouseEvent.MOUSE_LEFT_DOWN
            self.left_button_clicked = True
        elif e.button() == qt_enum(Qt, 'MouseButton', 'RightButton'):
            msg.type = MouseEvent.MOUSE_RIGHT_DOWN
        msg.width = self.label.pixmap().width()
        msg.height = self.label.pixmap().height()
        x, y = self.mousePosition(e)
        msg.x = int(x)
        msg.y = int(y)
        if self.event_pub:
            self.event_pub.publish(msg)

    def mouseReleaseEvent(self, e):
        if e.button() == qt_enum(Qt, 'MouseButton', 'LeftButton'):
            self.left_button_clicked = False
            msg = MouseEvent()
            msg.header.stamp = ros_compat.stamp_now(self._node)
            msg.width = self.label.pixmap().width()
            msg.height = self.label.pixmap().height()
            msg.type = MouseEvent.MOUSE_LEFT_UP
            x, y = self.mousePosition(e)
            msg.x = int(x)
            msg.y = int(y)
            if self.event_pub:
                self.event_pub.publish(msg)

    def save_settings(self, plugin_settings, instance_settings):
        if self._active_topic:
            instance_settings.set_value("active_topic", self._active_topic)

    def restore_settings(self, plugin_settings, instance_settings):
        if instance_settings.value("active_topic"):
            topic = instance_settings.value("active_topic")
            self._dialog.combo_box.addItem(topic)
            self.setupSubscriber(topic)
