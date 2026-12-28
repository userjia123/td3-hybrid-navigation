"""
lidar_env.py
2D激光雷达训练环境，适配 /scan 话题（360度，450采样点）
替换原版 velodyne_env.py
"""
import atexit
import math
import os
import random
import shutil
import signal
import subprocess
import time

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion
from gazebo_msgs.srv import SetModelState, SpawnModel, DeleteModel
from gazebo_msgs.msg import ModelState
import geometry_msgs.msg

# ==================== 环境参数 ====================
GOAL_REACHED_DIST   = 0.3    # 到达目标的距离阈值（米）
COLLISION_DIST      = 0.25   # 碰撞检测阈值（米），略大于机器人半径
TIME_DELTA          = 0.1    # 每步仿真时间（秒）
MAX_LASER_RANGE     = 10.0   # 激光最大有效距离（截断值）
MAX_LINEAR_SPEED    = 0.4    # 与部署端保持一致（m/s）
MAX_ANGULAR_SPEED   = 0.6    # 与部署端保持一致（rad/s）
REWARD_DISCOUNT     = 0.99   # 势函数塑形使用的折扣因子

# 目标点随机范围（根据你的地图调整） 默认地图 地图尺寸：480×480 格 × 0.05m = 24m × 24m
GOAL_X_RANGE = (-4.0, 4.0)
GOAL_Y_RANGE = (-4.0, 4.0)

# 机器人初始位置范围
ROBOT_INIT_X_RANGE = (-1.0, 1.0)
ROBOT_INIT_Y_RANGE = (-1.0, 1.0)

# 小仓库通道中的安全采样点。采用离散通道点而不是矩形全域随机，避免机器人
# 或目标生成在货架内部。切换回其它地图时可设置 TD3_TRAINING_LAYOUT=range。
COMPACT_TRAINING_POINTS = (
    (-3.0, -3.0), (0.0, -3.0), (3.0, -3.0),
    (-3.0,  0.0), (0.0,  0.0), (3.0,  0.0),
    (-3.0,  3.0), (0.0,  3.0), (3.0,  3.0),
)
COMPACT_POINT_JITTER = 0.20
MIN_START_GOAL_DIST = 2.0


class GazeboEnv:
    """
    2D激光雷达 Gazebo 训练环境
    接口与原版 velodyne_env.py 完全兼容：
        env = GazeboEnv(launch_file, environment_dim)
        state = env.reset()
        next_state, reward, done, target = env.step(action)
    """

    def __init__(self, launchfile: str, environment_dim: int = 20):
        """
        Args:
            launchfile: 启动仿真的 launch 文件名（相对路径或绝对路径）
            environment_dim: 激光雷达分区数量，决定状态空间中激光维度
        """
        self.environment_dim = environment_dim
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.goal_x = 1.0
        self.goal_y = 0.0
        self.angle   = 0.0
        self.linear_vel  = 0.0
        self.angular_vel = 0.0
        self.previous_distance = None
        self.previous_action = np.zeros(2, dtype=np.float32)
        self.rng = random.Random()

        # 激光数据：初始化为最大值
        self.laser_data = np.full(self.environment_dim, MAX_LASER_RANGE)

        # 启动 ROS 节点
        os.environ.setdefault("ROS_MASTER_URI", "http://127.0.0.1:11311")
        os.environ.setdefault("GAZEBO_MASTER_URI", "http://127.0.0.1:11345")
        roslaunch = shutil.which("roslaunch")
        if roslaunch is None:
            raise RuntimeError("roslaunch was not found; source scripts/setup_env.sh")
        launchfile = os.path.abspath(os.path.expanduser(launchfile))
        if not os.path.isfile(launchfile):
            raise FileNotFoundError(f"Training launch file not found: {launchfile}")
        launch_command = [roslaunch, launchfile]
        world_file = os.getenv("TD3_WORLD_FILE")
        if world_file:
            launch_command.append(
                "world_file:=" + os.path.abspath(os.path.expanduser(world_file))
            )
        self._roslaunch = subprocess.Popen(
            launch_command,
            start_new_session=True,
        )
        self._closed = False
        atexit.register(self.close)
        print("Roslaunch started, waiting for Gazebo...")
        time.sleep(5)

        if self._roslaunch.poll() is not None:
            raise RuntimeError(
                f"Training roslaunch exited early with code {self._roslaunch.returncode}"
            )

        rospy.init_node("lidar_train_env", anonymous=True)

        # 发布速度指令
        self.vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)

        # 仿真控制服务
        self.unpause = rospy.ServiceProxy("/gazebo/unpause_physics", Empty)  # 相当于创建了一个"快捷方式"，之后调用 self.unpause() 就等于调用这个服务
        self.pause   = rospy.ServiceProxy("/gazebo/pause_physics",   Empty) # 同理，self.pause() 暂停仿真
        self.reset_proxy = rospy.ServiceProxy("/gazebo/reset_world",  Empty)# self.reset_proxy() 重置世界

        # 目标点模型（在 Gazebo 中显示一个小球作为目标）
        self.set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

        # 订阅话题
        self.laser_sub = rospy.Subscriber("/scan",  LaserScan, self._laser_callback, queue_size=1)
        self.odom_sub  = rospy.Subscriber("/odom",  Odometry,  self._odom_callback,  queue_size=1)

        # 等待 Gazebo 服务和传感器数据就绪
        print("Waiting for Gazebo services...")
        rospy.wait_for_service("/gazebo/set_model_state", timeout=30)
        rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
        rospy.sleep(2.0)

        # 在 Gazebo 中生成目标点标记
        self._spawn_goal_marker()

        print("Environment initialized.")

    def close(self):
        """Stop the roslaunch process group exactly once."""
        if getattr(self, "_closed", True):
            return
        self._closed = True
        process = getattr(self, "_roslaunch", None)
        if process is None or process.poll() is not None:
            return
        # On the private training master, stop ROS callbacks before Gazebo
        # unloads the drive and sensor plugins. Leave shared masters alone.
        private_master = os.getenv("TD3_PRIVATE_MASTER")
        if (private_master and private_master == os.getenv("ROS_MASTER_URI")
                and hasattr(self, "laser_sub") and not rospy.is_shutdown()):
            try:
                subprocess.run(["rosnode", "kill", "/gazebo"], timeout=4, check=True)
                time.sleep(0.7)
            except (OSError, subprocess.SubprocessError) as exc:
                rospy.logwarn("Falling back to roslaunch shutdown: %s", exc)
        try:
            # Let roslaunch stop its children in dependency order. Sending
            # SIGINT to the entire group at once can make Gazebo Classic abort
            # inside a plugin shutdown mutex.
            process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            if process.poll() is None:
                os.killpg(os.getpgid(process.pid), signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except ProcessLookupError:
            return

    # ==================== ROS 回调 ====================

    def _laser_callback(self, msg: LaserScan):
        """处理激光数据，分区取最小值"""
        ranges = np.array(msg.ranges, dtype=np.float32)

        # 将 inf / nan / 超出范围的值替换为最大值
        ranges = np.where(np.isfinite(ranges), ranges, MAX_LASER_RANGE)
        ranges = np.clip(ranges, msg.range_min, MAX_LASER_RANGE)

        angle_min = msg.angle_min
        angle_inc = msg.angle_increment

        angles = angle_min + np.arange(ranges.size) * angle_inc
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
        sector_indices = np.floor(
            (angles + math.pi) * self.environment_dim / (2.0 * math.pi)
        ).astype(np.int32)
        sector_indices = np.clip(sector_indices, 0, self.environment_dim - 1)
        new_data = np.full(
            self.environment_dim, MAX_LASER_RANGE, dtype=np.float32
        )
        np.minimum.at(new_data, sector_indices, ranges)
        self.laser_data = new_data

    def _odom_callback(self, msg: Odometry):
        """更新里程计数据"""
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.linear_vel  = msg.twist.twist.linear.x
        self.angular_vel = msg.twist.twist.angular.z
        q = msg.pose.pose.orientation
        euler = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.angle = euler[2]

    # ==================== 核心接口 ====================

    def step(self, action):
        """
        执行一步动作
        Args:
            action: [linear_vel(0~1), angular_vel(-1~1)]
        Returns:
            state, reward, done, target_reached
        """
        # 发布速度指令
        cmd = Twist()
        cmd.linear.x = float(action[0]) * MAX_LINEAR_SPEED
        cmd.angular.z = float(action[1]) * MAX_ANGULAR_SPEED
        self.vel_pub.publish(cmd)

        # 等待一步时间，不需要pause/unpause
        time.sleep(TIME_DELTA)
        # 运行仿真一步
        # self.unpause()
        # time.sleep(TIME_DELTA)
        # self.pause()

        # 读取当前状态
        laser_state = np.copy(self.laser_data)
        done, collision, min_laser = self._check_collision(laser_state)
        target_reached = self._check_goal_reached()

        if target_reached:
            done = True

        # 计算奖励
        reward = self._compute_reward(
            target_reached, collision, min_laser, action
        )

        # 构建状态向量
        state = self._build_state(laser_state)

        if done:
            stop = Twist()
            self.vel_pub.publish(stop)

        return state, reward, done, int(target_reached)

    def reset(self):
        """
        重置环境，随机设置机器人位置和目标点
        Returns:
            初始状态向量
        """

        # 重置仿真世界
        self.reset_proxy = rospy.ServiceProxy("/gazebo/reset_world", Empty)
        self.set_state   = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)

        self.reset_proxy()
        rospy.sleep(0.5)

        # 小仓库默认使用经过验证的通道点；其它地图仍可使用连续矩形采样。
        compact_layout = os.getenv(
            "TD3_TRAINING_LAYOUT", "compact_warehouse"
        ).lower() == "compact_warehouse"
        if compact_layout:
            start_point = self.rng.choice(COMPACT_TRAINING_POINTS)
            robot_x = start_point[0] + self.rng.uniform(
                -COMPACT_POINT_JITTER, COMPACT_POINT_JITTER
            )
            robot_y = start_point[1] + self.rng.uniform(
                -COMPACT_POINT_JITTER, COMPACT_POINT_JITTER
            )
        else:
            robot_x = self.rng.uniform(*ROBOT_INIT_X_RANGE)
            robot_y = self.rng.uniform(*ROBOT_INIT_Y_RANGE)
        robot_yaw = self.rng.uniform(-math.pi, math.pi)
        self._set_robot_pose(robot_x, robot_y, robot_yaw)

        # 随机生成目标点（确保与机器人保持最小距离）
        while True:
            if compact_layout:
                goal_point = self.rng.choice(COMPACT_TRAINING_POINTS)
                gx = goal_point[0] + self.rng.uniform(
                    -COMPACT_POINT_JITTER, COMPACT_POINT_JITTER
                )
                gy = goal_point[1] + self.rng.uniform(
                    -COMPACT_POINT_JITTER, COMPACT_POINT_JITTER
                )
            else:
                gx = self.rng.uniform(*GOAL_X_RANGE)
                gy = self.rng.uniform(*GOAL_Y_RANGE)
            dist = math.hypot(gx - robot_x, gy - robot_y)
            if dist > MIN_START_GOAL_DIST:
                break
        self.goal_x = gx
        self.goal_y = gy
        self.previous_distance = math.hypot(gx - robot_x, gy - robot_y)
        self.previous_action = np.zeros(2, dtype=np.float32)

        # 更新目标点标记位置
        self._move_goal_marker(gx, gy)

        # 运行仿真让数据更新
        # rospy.ServiceProxy("/gazebo/unpause_physics", Empty)()
        # time.sleep(0.5)
        # rospy.ServiceProxy("/gazebo/pause_physics", Empty)()

        # self.unpause()
        rospy.sleep(0.5)
        # self.pause()

        laser_state = np.copy(self.laser_data)
        return self._build_state(laser_state)

    # ==================== 辅助方法 ====================

    def _build_state(self, laser_state: np.ndarray) -> np.ndarray:
        """
        构建24维状态向量
        [laser(20), distance, theta, linear_vel, angular_vel]
        """
        # 归一化激光数据
        laser_norm = laser_state / MAX_LASER_RANGE

        # 到目标的距离和角度偏差
        skew_x = self.goal_x - self.odom_x
        skew_y = self.goal_y - self.odom_y
        distance = math.hypot(skew_x, skew_y)

        # 目标方向角（世界坐标系）
        dot   = skew_x
        mag1  = math.sqrt(skew_x**2 + skew_y**2) + 1e-6
        beta  = math.acos(np.clip(dot / mag1, -1.0, 1.0))
        if skew_y < 0:
            beta = -beta

        # 转换到机器人坐标系
        theta = beta - self.angle
        theta = (theta + math.pi) % (2 * math.pi) - math.pi  # 归一化到[-π, π]

        robot_state = [
            distance / 10.0,          # 归一化距离
            theta / math.pi,          # 归一化角度
            self.linear_vel / MAX_LINEAR_SPEED,
            self.angular_vel / MAX_ANGULAR_SPEED,
        ]
        return np.concatenate([laser_norm, robot_state])

    def _check_collision(self, laser_state: np.ndarray):
        """碰撞检测"""
        min_laser = float(np.min(laser_state))
        collision = min_laser < COLLISION_DIST
        return collision, collision, min_laser

    def _check_goal_reached(self) -> bool:
        """目标到达检测"""
        dist = math.hypot(self.goal_x - self.odom_x,
                          self.goal_y - self.odom_y)
        return dist < GOAL_REACHED_DIST

    def _compute_reward(self, target_reached: bool,
                        collision: bool, min_laser: float,
                        action) -> float:
        """
        奖励函数设计：
        - 到达目标：+100
        - 碰撞：-100
        - 距离奖励：越近越大
        - 激光惩罚：距障碍物太近时惩罚
        """
        if target_reached:
            return 100.0

        if collision:
            return -100.0

        # 基于势函数差的进度奖励，避免绝对距离每步重复惩罚绕行动作。
        dist = math.hypot(self.goal_x - self.odom_x,
                          self.goal_y - self.odom_y)
        if self.previous_distance is None:
            self.previous_distance = dist
        progress_reward = 5.0 * (
            self.previous_distance - REWARD_DISCOUNT * dist
        )
        self.previous_distance = dist

        # 激光惩罚：距障碍物小于0.5m时开始惩罚
        if min_laser < 0.5:
            laser_penalty = -2.0 * (0.5 - min_laser)
        else:
            laser_penalty = 0.0

        action_array = np.asarray(action, dtype=np.float32)
        smoothness_penalty = -0.05 * float(
            np.sum(np.square(action_array - self.previous_action))
        )
        turn_penalty = -0.02 * abs(float(action_array[1]))
        self.previous_action = action_array.copy()
        time_penalty = -0.01

        return (
            progress_reward
            + laser_penalty
            + smoothness_penalty
            + turn_penalty
            + time_penalty
        )

    def get_rng_state(self):
        return self.rng.getstate()

    def set_rng_state(self, state):
        self.rng.setstate(state)

    def _set_robot_pose(self, x: float, y: float, yaw: float):
        """在 Gazebo 中设置机器人位置"""
        import geometry_msgs.msg
        from gazebo_msgs.msg import ModelState
        state = ModelState()
        state.model_name = "my_robot"
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = 0.0
        # yaw → quaternion
        state.pose.orientation.z = math.sin(yaw / 2)
        state.pose.orientation.w = math.cos(yaw / 2)
        try:
            self.set_state(state)
        except rospy.ServiceException as e:
            print(f"SetModelState failed: {e}")

    def _spawn_goal_marker(self):
        """在 Gazebo 中生成目标点小球（红色）"""
        rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=10)
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        sdf = """
        <sdf version='1.6'>
          <model name='goal_marker'>
            <static>true</static>
            <link name='link'>
              <visual name='visual'>
                <geometry><sphere><radius>0.15</radius></sphere></geometry>
                <material>
                  <ambient>1 0 0 1</ambient>
                  <diffuse>1 0 0 1</diffuse>
                </material>
              </visual>
            </link>
          </model>
        </sdf>"""
        pose = geometry_msgs.msg.Pose()
        pose.position.x = self.goal_x
        pose.position.y = self.goal_y
        pose.position.z = 0.2
        try:
            spawn("goal_marker", sdf, "", pose, "world")
        except Exception as e:
            print(f"Spawn goal marker failed (may already exist): {e}")

    def _move_goal_marker(self, x: float, y: float):
        """移动目标点标记"""
        state = ModelState()
        state.model_name = "goal_marker"
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = 0.2
        state.pose.orientation.w = 1.0
        try:
            self.set_state(state)
        except rospy.ServiceException as e:
            print(f"Move goal marker failed: {e}")
