#!/usr/bin/env python3
"""Quest app buttons -> sobits_vla recorder services, for hands-free data collection.

Subscribes  quest/record (std_msgs/String): record | pause | resume | save | delete (the app's
            Record / Save / Discard buttons: hand tracking leaves no controller buttons).
            quest/task (std_msgs/String): a new task label.
Calls       <recorder>/command (sobits_interfaces/VlaCommand) and <recorder>/vla_task_update
            (VlaUpdateTask); sets the `task` parameter as the label once the recorder is up.
Names are relative to the node namespace (the robot namespace).
"""

import rclpy
from rclpy.node import Node
from sobits_interfaces.srv import VlaCommand, VlaUpdateTask
from std_msgs.msg import String

COMMANDS = {
    'record': VlaCommand.Request.RECORD,
    'pause': VlaCommand.Request.PAUSE,
    'resume': VlaCommand.Request.RESUME,
    'save': VlaCommand.Request.SAVE,
    'delete': VlaCommand.Request.DELETE,
}


class QuestRecordBridge(Node):
    def __init__(self):
        super().__init__('quest_record_bridge')
        rec = self.declare_parameter('recorder', 'vla_rosbag_collection').value
        self.task = self.declare_parameter('task', '').value
        self.command = self.create_client(VlaCommand, f'{rec}/command')
        self.task_update = self.create_client(VlaUpdateTask, f'{rec}/vla_task_update')
        self.create_subscription(String, 'quest/record', self.on_record, 10)
        self.create_subscription(String, 'quest/task', self.on_task, 10)
        self.task_sent = not self.task
        self.create_timer(1.0, self.send_initial_task)

    def send_initial_task(self):
        if self.task_sent or not self.task_update.service_is_ready():
            return
        self.task_sent = True
        self.set_task(self.task)

    def on_task(self, msg):
        self.set_task(msg.data.strip())

    def set_task(self, label):
        if not label:
            return
        if not self.task_update.service_is_ready():
            self.get_logger().warn(f'recorder not up, task {label!r} dropped')
            return
        fut = self.task_update.call_async(VlaUpdateTask.Request(label=label))
        fut.add_done_callback(lambda f: self.done(f'task {label!r}', f))

    def on_record(self, msg):
        name = msg.data.strip().lower()
        if name not in COMMANDS:
            self.get_logger().warn(f'unknown command {msg.data!r} (one of {", ".join(COMMANDS)})')
            return
        if not self.command.service_is_ready():
            self.get_logger().warn(f'recorder not up, {name!r} dropped')
            return
        fut = self.command.call_async(VlaCommand.Request(command=COMMANDS[name]))
        fut.add_done_callback(lambda f: self.done(name, f))

    def done(self, what, fut):
        r = fut.result()
        if r is None or not r.success:
            msg = r.message if r is not None else fut.exception()
            self.get_logger().warn(f'{what}: failed ({msg})')
        else:
            self.get_logger().info(f'{what}: {r.message}')


def main():
    rclpy.init()
    node = QuestRecordBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
