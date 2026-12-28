"""A small window with one button per algorithm. A press switches the running mppi_node."""

import signal
import sys

from mppi_control.algorithms import ALGORITHMS
from python_qt_binding.QtWidgets import QApplication, QHBoxLayout, QPushButton, QWidget
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.parameter import Parameter


def main():
    rclpy.init()
    node = rclpy.create_node('algorithm_buttons')
    client = node.create_client(SetParameters, '/mppi_node/set_parameters')
    app = QApplication(sys.argv[:1])
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    window = QWidget()
    window.setWindowTitle('MPC algorithm')
    row = QHBoxLayout(window)

    def select(name):
        if not client.wait_for_service(timeout_sec=1.0):
            window.setWindowTitle('mppi_node is not running')
            return
        value = Parameter('algorithm', value=name).to_parameter_msg()
        future = client.call_async(SetParameters.Request(parameters=[value]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        done = future.done() and future.result().results[0].successful
        window.setWindowTitle(f'Running: {name}' if done else f'Failed: {name}')

    for name in ALGORITHMS:
        button = QPushButton(name)
        button.setMinimumSize(130, 50)
        button.clicked.connect(lambda _, name=name: select(name))
        row.addWidget(button)
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()