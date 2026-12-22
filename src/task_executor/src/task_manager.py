#!/usr/bin/env python
# -*- coding: utf-8 -*-

"""
任务管理器辅助类
"""

import rospy
import threading
import time
from collections import deque

class TaskManager:
    def __init__(self):
        self.task_queue = deque()
        self.current_task = None
        self.task_history = []
        self.lock = threading.Lock()

    def add_task(self, task_msg):
        """添加任务到队列"""
        with self.lock:
            self.task_queue.append(task_msg)
            rospy.loginfo(f"任务已添加到队列: {task_msg.task_id}")
            return True

    def get_next_task(self):
        """获取下一个任务"""
        with self.lock:
            if not self.task_queue:
                return None
            self.current_task = self.task_queue.popleft()
            return self.current_task

    def complete_current_task(self):
        """标记当前任务完成"""
        with self.lock:
            if self.current_task:
                self.task_history.append({
                    'task': self.current_task,
                    'completion_time': time.time(),
                    'status': 'completed'
                })
                self.current_task = None

    def fail_current_task(self, reason=""):
        """标记当前任务失败"""
        with self.lock:
            if self.current_task:
                self.task_history.append({
                    'task': self.current_task,
                    'completion_time': time.time(),
                    'status': 'failed',
                    'reason': reason
                })
                self.current_task = None

    def cancel_current_task(self):
        """取消当前任务"""
        with self.lock:
            if self.current_task:
                self.task_history.append({
                    'task': self.current_task,
                    'completion_time': time.time(),
                    'status': 'cancelled'
                })
                self.current_task = None

    def get_queue_size(self):
        """获取队列大小"""
        with self.lock:
            return len(self.task_queue)

    def get_task_history(self, limit=10):
        """获取任务历史"""
        with self.lock:
            return self.task_history[-limit:]

    def clear_queue(self):
        """清空任务队列"""
        with self.lock:
            self.task_queue.clear()
            rospy.loginfo("任务队列已清空")

    def prioritize_task(self, task_id):
        """优先处理指定任务"""
        with self.lock:
            for i, task in enumerate(self.task_queue):
                if task.task_id == task_id:
                    # 移动到队列前端
                    del self.task_queue[i]
                    self.task_queue.appendleft(task)
                    rospy.loginfo(f"任务 {task_id} 已优先处理")
                    return True
            return False
