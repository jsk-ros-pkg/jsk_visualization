#!/usr/bin/env python

import argparse
import array
try:
    from collections.abc import Sequence  # Python >= 3.3
except ImportError:
    from collections import Sequence  # Python 2
import os
import sys

# https://stackoverflow.com/questions/11914472/stringio-in-python3
# https://stackoverflow.com/questions/50797043/string-argument-expected-got-bytes-in-buffer-write
try:
    from cStringIO import StringIO ## for Python 2
except ImportError:
    from io import BytesIO as StringIO ## for Python 3
import cv2
from cv_bridge import CvBridge
from distutils.version import LooseVersion
from matplotlib.figure import Figure
import numpy as np
import python_qt_binding
from python_qt_binding import loadUi
from python_qt_binding.QtCore import Qt
from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtCore import Slot
from python_qt_binding.QtGui import QIcon
from jsk_rqt_plugins.compat import ros_compat, ROS_VERSION
from jsk_rqt_plugins.compat import qt_enum
if ROS_VERSION == 2:
    from ament_index_python.packages import get_package_share_directory
else:
    import rospkg
    import rospy
from rqt_gui_py.plugin import Plugin
from rqt_plot.rosplot import RosPlotException
from rqt_py_common.topic_completer import TopicCompleter
from sensor_msgs.msg import Image

from jsk_recognition_msgs.msg import HistogramWithRange

from .util import next_data
from .util import ROSData

# qt5 in kinetic
if LooseVersion(python_qt_binding.QT_BINDING_VERSION).version[0] >= 5:
    from python_qt_binding.QtWidgets import QSizePolicy
    from python_qt_binding.QtWidgets import QVBoxLayout
    from python_qt_binding.QtWidgets import QWidget
    try:
        from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg \
            as FigureCanvas
    except ImportError:
        # work around bug in dateutil
        import thread
        sys.modules['_thread'] = thread
        from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg \
            as FigureCanvas
    try:
        from matplotlib.backends.backend_qt5agg import NavigationToolbar2QTAgg \
            as NavigationToolbar
    except ImportError:
        from matplotlib.backends.backend_qt5agg import NavigationToolbar2QT \
            as NavigationToolbar
else:
    from python_qt_binding.QtGui import QSizePolicy
    from python_qt_binding.QtGui import QVBoxLayout
    from python_qt_binding.QtGui import QWidget
    try:
        from matplotlib.backends.backend_qt4agg import FigureCanvasQTAgg \
            as FigureCanvas
    except ImportError:
        # work around bug in dateutil
        import thread
        sys.modules['_thread'] = thread
        from matplotlib.backends.backend_qt4agg import FigureCanvasQTAgg \
            as FigureCanvas
    try:
        from matplotlib.backends.backend_qt4agg import NavigationToolbar2QTAgg \
            as NavigationToolbar
    except ImportError:
        from matplotlib.backends.backend_qt4agg import NavigationToolbar2QT \
            as NavigationToolbar


class HistogramPlot(Plugin):
    def __init__(self, context):
        super(HistogramPlot, self).__init__(context)
        self.setObjectName('HistogramPlot')
        self._args = self._parse_args(context.argv())
        self._widget = HistogramPlotWidget(
            self._args.topics, getattr(context, 'node', None))
        context.add_widget(self._widget)

    def shutdown_plugin(self):
        self._widget.shutdown()

    def _parse_args(self, argv):
        parser = argparse.ArgumentParser(
            prog='rqt_histogram_plot', add_help=False)
        HistogramPlot.add_arguments(parser)
        args = parser.parse_args(argv)
        return args

    @staticmethod
    def add_arguments(parser):
        group = parser.add_argument_group('Options for rqt_histogram plugin')
        group.add_argument(
            'topics', nargs='?', default=[], help='Topics to plot')


class HistogramPlotWidget(QWidget):
    _redraw_interval = 40

    def __init__(self, topics, node=None):
        super(HistogramPlotWidget, self).__init__()
        self._node = node
        self.setObjectName('HistogramPlotWidget')
        if ROS_VERSION == 2:
            package_path = get_package_share_directory('jsk_rqt_plugins')
        else:
            rp = rospkg.RosPack()
            package_path = rp.get_path('jsk_rqt_plugins')
        ui_file = os.path.join(package_path,
                               'resource', 'plot_histogram.ui')
        loadUi(ui_file, self)
        self.cv_bridge = CvBridge()
        self.subscribe_topic_button.setIcon(QIcon.fromTheme('add'))
        self.pause_button.setIcon(QIcon.fromTheme('media-playback-pause'))
        self.clear_button.setIcon(QIcon.fromTheme('edit-clear'))
        self.data_plot = MatHistogramPlot(self)
        self.data_plot_layout.addWidget(self.data_plot)
        self._topic_completer = TopicCompleter(self.topic_edit)
        # the topics are listed through the node on ROS 2
        if ROS_VERSION == 2:
            self._topic_completer.update_topics(self._node)
        else:
            self._topic_completer.update_topics()
        self.topic_edit.setCompleter(self._topic_completer)
        self.data_plot.dropEvent = self.dropEvent
        self.data_plot.dragEnterEvent = self.dragEnterEvent
        self._start_time = ros_compat.now_sec(self._node)
        self._rosdata = None
        if len(topics) != 0:
            self.subscribe_topic(topics)
        self._is_shutdown = False
        self._update_plot_timer = QTimer(self)
        self._update_plot_timer.timeout.connect(self.update_plot)
        self._update_plot_timer.start(self._redraw_interval)

    @Slot('QDropEvent*')
    def dropEvent(self, event):
        if event.mimeData().hasText():
            topic_name = str(event.mimeData().text())
        else:
            droped_item = event.source().selectedItems()[0]
            topic_name = str(droped_item.data(0, qt_enum(Qt, 'ItemDataRole', 'UserRole')))
        self.subscribe_topic(topic_name)

    @Slot()
    def on_topic_edit_returnPressed(self):
        if self.subscribe_topic_button.isEnabled():
            self.subscribe_topic(str(self.topic_edit.text()))

    @Slot()
    def on_subscribe_topic_button_clicked(self):
        self.subscribe_topic(str(self.topic_edit.text()))

    def subscribe_topic(self, topic_name):
        self.topic_with_field_name = topic_name
        self.pub_image = ros_compat.create_publisher(
            self._node, topic_name + "/histogram_image", Image, queue_size=1)
        if not self._rosdata:
            self._rosdata = self._ros_data(topic_name)
        else:
            if self._rosdata != topic_name:
                self._rosdata.close()
                self.data_plot.clear()
                self._rosdata = self._ros_data(topic_name)
            else:
                ros_compat.logwarn(
                    self._node, "%s is already subscribed" % topic_name)

    def _ros_data(self, topic_name):
        # rqt_plot's ROSData subscribes through the node on ROS 2
        if ROS_VERSION == 2:
            return ROSData(self._node, topic_name, self._start_time)
        return ROSData(topic_name, self._start_time)

    def _resubscribe_unresolved(self):
        """
        ROS 2's rqt_plot ROSData needs the type of the topic when it
        subscribes, so a topic whose publisher is not discovered yet (e.g.
        given on the command line) is subscribed again until it resolves;
        ROS 1 subscribed lazily.
        """
        if ROS_VERSION == 2 and not hasattr(self._rosdata, 'sub'):
            self._rosdata = self._ros_data(self._rosdata.name)
            return hasattr(self._rosdata, 'sub')
        return True

    def shutdown(self):
        # The Qt timer outlives the rclpy context otherwise (ROS 2)
        self._update_plot_timer.stop()
        self._is_shutdown = True

    def enable_timer(self, enabled=True):
        if enabled:
            self._update_plot_timer.start(self._redraw_interval)
        else:
            self._update_plot_timer.stop()

    @Slot()
    def on_clear_button_clicked(self):
        self.data_plot.clear()

    @Slot(bool)
    def on_pause_button_clicked(self, checked):
        self.enable_timer(not checked)

    def update_plot(self):
        if not self._rosdata:
            return
        if not self._resubscribe_unresolved():
            return
        data_x, data_y = next_data(self._rosdata)

        if len(data_y) == 0:
            return
        canvas = self.data_plot._canvas
        if canvas.width() <= 0 or canvas.height() <= 0:
            # Qt has not sized the canvas yet, and savefig() of a figure of
            # zero size raises (PIL: "tile cannot extend outside image")
            return
        axes = self.data_plot._canvas.axes
        axes.cla()
        if isinstance(data_y[-1], HistogramWithRange):
            xs = [y.count for y in data_y[-1].bins]
            pos = [y.min_value for y in data_y[-1].bins]
            widths = [y.max_value - y.min_value for y in data_y[-1].bins]
            axes.set_xlim(xmin=pos[0], xmax=pos[-1] + widths[-1])
        # rclpy gives the arrays of numbers as numpy arrays or array.array
        elif isinstance(data_y[-1], (Sequence, np.ndarray, array.array)):
            xs = data_y[-1]
            pos = np.arange(len(xs))
            widths = [1] * len(xs)
            axes.set_xlim(xmin=0, xmax=len(xs))
        else:
            ros_compat.logerr(
                self._node,
                "Topic/Field name '%s' has unsupported '%s' type."
                "List of float values and "
                "jsk_recognition_msgs/HistogramWithRange are supported."
                % (self.topic_with_field_name,
                   type(data_y[-1]) if ROS_VERSION == 2
                   else self._rosdata.sub.data_class))
            return
        # axes.xticks(range(5))
        for p, x, w in zip(pos, xs, widths):
            axes.bar(p, x, color='r', align='center', width=w)
        axes.legend([self.topic_with_field_name], prop={'size': '8'})
        self.data_plot._canvas.draw()
        buffer = StringIO()
        self.data_plot._canvas.figure.savefig(buffer, format="png")
        buffer.seek(0)
        img_array = np.asarray(bytearray(buffer.read()), dtype=np.uint8)
        if LooseVersion(cv2.__version__).version[0] < 3:
            iscolor = cv2.CV_LOAD_IMAGE_COLOR
        else:
            iscolor = cv2.IMREAD_COLOR
        img = cv2.imdecode(img_array, iscolor)
        # rqt's SIGINT handler may run while the plot is drawn above, and
        # shut the plugin down and destroy the node (and pub_image) before
        # update_plot() goes on (InvalidHandle on ROS 2)
        if self._is_shutdown:
            return
        try:
            self.pub_image.publish(self.cv_bridge.cv2_to_imgmsg(img, "bgr8"))
        except Exception:
            if not self._is_shutdown:
                raise


class MatHistogramPlot(QWidget):
    class Canvas(FigureCanvas):
        def __init__(self, parent=None):
            super(MatHistogramPlot.Canvas, self).__init__(Figure())
            self.axes = self.figure.add_subplot(111)
            try:
                self.figure.tight_layout()
            except Exception:
                pass
            self.setSizePolicy(qt_enum(QSizePolicy, 'Policy', 'Expanding'), qt_enum(QSizePolicy, 'Policy', 'Expanding'))
            self.updateGeometry()

        def resizeEvent(self, event):
            super(MatHistogramPlot.Canvas, self).resizeEvent(event)
            try:
                self.figure.tight_layout()
            except Exception:
                pass

    def __init__(self, parent=None):
        super(MatHistogramPlot, self).__init__(parent)
        self._canvas = MatHistogramPlot.Canvas()
        self._toolbar = NavigationToolbar(self._canvas, self._canvas)
        vbox = QVBoxLayout()
        vbox.addWidget(self._toolbar)
        vbox.addWidget(self._canvas)
        self.setLayout(vbox)

    def redraw(self):
        pass

    def clear(self):
        self._canvas.axes.cla()
        self._canvas.draw()
