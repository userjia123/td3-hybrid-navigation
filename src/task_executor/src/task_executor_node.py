#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
任务执行器节点
订阅 /task_command 话题，执行巡检或运输任务，发布 /task_status 状态更新
"""

import rospy
import threading
import time
import uuid
from datetime import datetime

from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from move_base_msgs.msg import MoveBaseActionResult
from task_msgs.msg import TaskCommand, TaskStatus, TaskPoint

class TaskExecutor:
    def __init__(self):
        rospy.init_node('task_executor', anonymous=True)

        # 发布任务状态
        self.status_pub = rospy.Publisher('/task_status', TaskStatus, queue_size=10)

        # 发布目标点
        self.goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=10)

        # 订阅任务命令
        rospy.Subscriber('/task_command', TaskCommand, self.task_command_callback)

        # 订阅导航结果
        rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.navigation_result_callback)

        # 任务队列
        self.task_queue = []
        self.current_task = None
        self.task_lock = threading.Lock()

        # 任务状态
        self.task_states = {}  # task_id -> state dict

        # 巡检任务状态
        self.patrol_state = {
            'current_point_index': 0,
            'current_round': 1,
            'total_points': 0,
            'total_rounds': 1,
            'interval_sec': 0
        }

        rospy.loginfo("任务执行器节点已启动，等待任务...")

    def task_command_callback(self, msg):
        """处理接收到的任务命令"""
        rospy.loginfo(f"收到任务命令: ID={msg.task_id}, 类型={msg.task_type}, 车辆={msg.vehicle_name}")

        with self.task_lock:
            # 添加到任务队列
            self.task_queue.append(msg)
            rospy.loginfo(f"任务已加入队列，队列长度: {len(self.task_queue)}")

        # 如果当前没有任务在执行，开始执行
        if self.current_task is None:
            self.process_next_task()

    def process_next_task(self):
        """从队列中取出下一个任务并执行"""
        with self.task_lock:
            if not self.task_queue:
                self.current_task = None
                return

            self.current_task = self.task_queue.pop(0)

        task = self.current_task

        # 初始化任务状态
        self.task_states[task.task_id] = {
            'status': 'running',
            'progress': 0,
            'current_point': '',
            'message': '任务开始执行'
        }

        # 发布任务开始状态
        self.publish_task_status(task.task_id, 'running', 0, '任务开始执行')

        # 根据任务类型执行
        if task.task_type == 'patrol':
            self.execute_patrol_task(task)
        elif task.task_type == 'transport':
            self.execute_transport_task(task)
        else:
            rospy.logwarn(f"未知任务类型: {task.task_type}")
            self.publish_task_status(task.task_id, 'failed', 0, f'未知任务类型: {task.task_type}')
            self.current_task = None
            self.process_next_task()

    def execute_patrol_task(self, task):
        """执行巡检任务"""
        rospy.loginfo(f"开始执行巡检任务: {task.task_id}")

        # 提取巡检点
        points = task.points
        total_rounds = task.total_rounds if task.total_rounds > 0 else 1
        interval_sec = task.interval_sec

        if not points:
            rospy.logwarn("巡检任务没有巡检点")
            self.publish_task_status(task.task_id, 'failed', 0, '没有巡检点')
            self.current_task = None
            self.process_next_task()
            return

        # 初始化巡检状态
        self.patrol_state = {
            'current_point_index': 0,
            'current_round': 1,
            'total_points': len(points),
            'total_rounds': total_rounds,
            'interval_sec': interval_sec,
            'points': points,
            'task_id': task.task_id
        }

        # 发送第一个点
        self.send_patrol_point(0)

    def send_patrol_point(self, point_index):
        """发送巡检点目标"""
        if point_index >= len(self.patrol_state['points']):
            # 当前轮次完成，检查是否还有下一轮
            if self.patrol_state['current_round'] >= self.patrol_state['total_rounds']:
                # 所有轮次完成
                rospy.loginfo(f"巡检任务完成: {self.patrol_state['task_id']}")
                self.publish_task_status(
                    self.patrol_state['task_id'],
                    'completed',
                    100,
                    '巡检任务完成'
                )
                self.current_task = None
                self.process_next_task()
                return
            else:
                # 开始下一轮
                self.patrol_state['current_round'] += 1
                self.patrol_state['current_point_index'] = 0
                rospy.loginfo(f"开始第{self.patrol_state['current_round']}轮巡检")
                self.send_patrol_point(0)
                return

        point = self.patrol_state['points'][point_index]

        # 发布状态
        progress = (point_index / len(self.patrol_state['points'])) * 100
        self.publish_task_status(
            self.patrol_state['task_id'],
            'running',
            progress,
            f'第{self.patrol_state["current_round"]}轮，第{point_index + 1}个点: {point.name}'
        )

        # 发送目标点
        self.send_goal(point.x, point.y, point.yaw, point.name)

        rospy.loginfo(f"发送巡检点: {point.name} (x={point.x}, y={point.y}, yaw={point.yaw})")

    def execute_transport_task(self, task):
        """执行运输任务"""
        rospy.loginfo(f"开始执行运输任务: {task.task_id}")

        # 提取目的地
        destinations = task.destinations

        if not destinations:
            rospy.logwarn("运输任务没有目的地")
            self.publish_task_status(task.task_id, 'failed', 0, '没有目的地')
            self.current_task = None
            self.process_next_task()
            return

        # 发送第一个目的地
        dest = destinations[0]
        self.publish_task_status(
            task.task_id,
            'running',
            0,
            f'运输任务开始: {task.goods} ({task.weight}kg) 到 {dest.name}'
        )

        self.send_goal(dest.x, dest.y, dest.yaw, dest.name)

        # 简单处理：只发送第一个目的地
        # 实际实现中可能需要处理多个目的地
        rospy.loginfo(f"发送运输目的地: {dest.name} (x={dest.x}, y={dest.y})")

    def send_goal(self, x, y, yaw, point_name):
        """发送目标点到导航栈"""
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = rospy.Time.now()

        goal.pose.position = Point(x, y, 0)

        # 计算四元数
        import math
        qx = 0
        qy = 0
        qz = math.sin(yaw / 2)
        qw = math.cos(yaw / 2)

        goal.pose.orientation = Quaternion(qx, qy, qz, qw)

        self.goal_pub.publish(goal)

        # 记录当前目标点
        if hasattr(self, 'current_goal_point'):
            self.current_goal_point = point_name

    def navigation_result_callback(self, msg):
        """处理导航结果"""
        # status: 3 = SUCCEEDED
        if msg.status.status == 3:
            rospy.loginfo("导航到目标点成功")

            # 如果是巡检任务，发送下一个点
            if self.current_task and self.current_task.task_type == 'patrol':
                # 检查当前巡检状态
                if hasattr(self, 'patrol_state') and 'current_point_index' in self.patrol_state:
                    current_idx = self.patrol_state['current_point_index']

                    # 如果有停留间隔，等待
                    if self.patrol_state['interval_sec'] > 0:
                        rospy.loginfo(f"在点停留 {self.patrol_state['interval_sec']} 秒")
                        time.sleep(self.patrol_state['interval_sec'])

                    # 发送下一个点
                    next_idx = current_idx + 1
                    self.patrol_state['current_point_index'] = next_idx
                    self.send_patrol_point(next_idx)

            # 如果是运输任务，标记完成
            elif self.current_task and self.current_task.task_type == 'transport':
                rospy.loginfo("运输任务完成")
                self.publish_task_status(
                    self.current_task.task_id,
                    'completed',
                    100,
                    '运输任务完成'
                )
                self.current_task = None
                self.process_next_task()

        elif msg.status.status == 4:  # ABORTED
            rospy.logwarn("导航到目标点失败")
            # 发布失败状态
            if self.current_task:
                self.publish_task_status(
                    self.current_task.task_id,
                    'failed',
                    0,
                    f'导航失败: {msg.status.text}'
                )
                self.current_task = None
                self.process_next_task()

    def publish_task_status(self, task_id, status, progress, message):
        """发布任务状态"""
        status_msg = TaskStatus()
        status_msg.task_id = task_id
        status_msg.status = status
        status_msg.progress = progress
        status_msg.message = message
        status_msg.timestamp = rospy.Time.now()

        self.status_pub.publish(status_msg)
        rospy.logdebug(f"发布任务状态: {task_id} - {status} - {message}")

    def run(self):
        """主循环"""
        rate = rospy.Rate(1)  # 1Hz

        while not rospy.is_shutdown():
            # 定期检查任务状态
            with self.task_lock:
                if not self.current_task and self.task_queue:
                    self.process_next_task()

            rate.sleep()

if __name__ == '__main__':
    try:
        executor = TaskExecutor()
        executor.run()
    except rospy.ROSInterruptException:
        pass
