"""
train_td3.py
TD3 训练脚本，适配2D激光雷达环境
用法：python train_td3.py
"""
import os
import random
import shutil
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
import rospy
from numpy import inf
from torch.utils.tensorboard import SummaryWriter

from replay_buffer import ReplayBuffer
from lidar_env import GazeboEnv   # 替换为2D激光雷达环境


# ==================== 网络结构 ====================

class Actor(nn.Module):
    def __init__(self, state_dim: int, action_dim: int):
        super().__init__()
        # Keep names identical to the runtime Actor checkpoint schema.
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2 = nn.Linear(800, 600)
        self.layer_3 = nn.Linear(600, action_dim)

    def forward(self, s):
        s = F.relu(self.layer_1(s))
        s = F.relu(self.layer_2(s))
        return torch.tanh(self.layer_3(s))


class Critic(nn.Module):
    """双Q网络，标准写法"""
    def __init__(self, state_dim: int, action_dim: int):
        super().__init__()
        # Q1
        self.q1_fc1 = nn.Linear(state_dim, 800)
        self.q1_fc2 = nn.Linear(800 + action_dim, 600)
        self.q1_fc3 = nn.Linear(600, 1)
        # Q2
        self.q2_fc1 = nn.Linear(state_dim, 800)
        self.q2_fc2 = nn.Linear(800 + action_dim, 600)
        self.q2_fc3 = nn.Linear(600, 1)

    def forward(self, s, a):
        # Q1
        s1 = F.relu(self.q1_fc1(s))
        s1 = F.relu(self.q1_fc2(torch.cat([s1, a], dim=1)))
        q1 = self.q1_fc3(s1)
        # Q2
        s2 = F.relu(self.q2_fc1(s))
        s2 = F.relu(self.q2_fc2(torch.cat([s2, a], dim=1)))
        q2 = self.q2_fc3(s2)
        return q1, q2


# ==================== TD3 算法 ====================

class TD3:
    def __init__(self, state_dim: int, action_dim: int, max_action: float):
        self.actor         = Actor(state_dim, action_dim).to(device)
        self.actor_target  = Actor(state_dim, action_dim).to(device)
        self.actor_target.load_state_dict(self.actor.state_dict())
        self.actor_optimizer = torch.optim.Adam(self.actor.parameters(), lr=3e-4)

        self.critic        = Critic(state_dim, action_dim).to(device)
        self.critic_target = Critic(state_dim, action_dim).to(device)
        self.critic_target.load_state_dict(self.critic.state_dict())
        self.critic_optimizer = torch.optim.Adam(self.critic.parameters(), lr=3e-4)

        self.max_action = max_action
        self.writer     = SummaryWriter()
        self.iter_count = 0

    def get_action(self, state: np.ndarray) -> np.ndarray:
        state = torch.FloatTensor(state.reshape(1, -1)).to(device)
        return self.actor(state).cpu().data.numpy().flatten()

    def train(
        self,
        replay_buffer,
        iterations:    int,
        batch_size:    int   = 100,
        discount:      float = 0.99,
        tau:           float = 0.005,
        policy_noise:  float = 0.2,
        noise_clip:    float = 0.5,
        policy_freq:   int   = 2,
    ):
        av_Q    = 0.0
        max_Q   = -inf
        av_loss = 0.0

        for it in range(iterations):
            batch_s, batch_a, batch_r, batch_d, batch_ns = \
                replay_buffer.sample_batch(batch_size)

            s  = torch.FloatTensor(batch_s).to(device)
            a  = torch.FloatTensor(batch_a).to(device)
            r  = torch.FloatTensor(batch_r).to(device)
            d  = torch.FloatTensor(batch_d).to(device)
            ns = torch.FloatTensor(batch_ns).to(device)

            # 目标策略噪声
            with torch.no_grad():
                noise  = (torch.randn_like(a) * policy_noise).clamp(-noise_clip, noise_clip)
                na     = (self.actor_target(ns) + noise).clamp(-self.max_action, self.max_action)
                tQ1, tQ2 = self.critic_target(ns, na)
                target_Q = r + (1 - d) * discount * torch.min(tQ1, tQ2)

            av_Q  += torch.mean(target_Q).item()
            max_Q  = max(max_Q, torch.max(target_Q).item())

            # Critic 更新
            cQ1, cQ2 = self.critic(s, a)
            critic_loss = F.mse_loss(cQ1, target_Q) + F.mse_loss(cQ2, target_Q)
            self.critic_optimizer.zero_grad()
            critic_loss.backward()
            self.critic_optimizer.step()

            av_loss += critic_loss.item()

            # 延迟 Actor 更新
            if it % policy_freq == 0:
                actor_loss = -self.critic(s, self.actor(s))[0].mean()
                self.actor_optimizer.zero_grad()
                actor_loss.backward()
                self.actor_optimizer.step()

                # 软更新目标网络
                for p, tp in zip(self.actor.parameters(),  self.actor_target.parameters()):
                    tp.data.copy_(tau * p.data + (1 - tau) * tp.data)
                for p, tp in zip(self.critic.parameters(), self.critic_target.parameters()):
                    tp.data.copy_(tau * p.data + (1 - tau) * tp.data)

        self.iter_count += 1
        self.writer.add_scalar("Loss/critic",  av_loss / iterations, self.iter_count)
        self.writer.add_scalar("Q/average",    av_Q    / iterations, self.iter_count)
        self.writer.add_scalar("Q/max",        max_Q,                self.iter_count)

    def save(self, filename: str, directory: str, epoch: int = None):
        suffix = f"_epoch{epoch}" if epoch is not None else ""
        torch.save(self.actor.state_dict(),
                   f"{directory}/{filename}{suffix}_actor.pth")
        torch.save(self.critic.state_dict(),
                   f"{directory}/{filename}{suffix}_critic.pth")

    def load(self, filename: str, directory: str):
        self.actor.load_state_dict(
            torch.load(f"{directory}/{filename}_actor.pth", map_location=device))
        self.critic.load_state_dict(
            torch.load(f"{directory}/{filename}_critic.pth", map_location=device))


# ==================== 评估函数 ====================

def evaluate(network: TD3, epoch: int, eval_episodes: int = 10) -> float:
    avg_reward = 0.0
    col_count  = 0

    # 每次评估使用相同场景，同时不扰乱训练环境的随机序列。
    training_rng_state = env.get_rng_state()
    eval_rng = random.Random(SEED + 10_000)
    env.set_rng_state(eval_rng.getstate())
    try:
        for _ in range(eval_episodes):
            try:
                state = env.reset()
            except Exception as e:
                print(f"Reset failed: {e}, 等待Gazebo恢复...")
                rospy.sleep(3.0)
                state = env.reset()
            done = False
            step = 0
            while not done and step < MAX_EP:
                action = network.get_action(np.array(state))
                a_in = [(action[0] + 1) / 2, action[1]]
                state, reward, done, _ = env.step(a_in)
                avg_reward += reward
                step += 1
                if reward < -90:
                    col_count += 1
    finally:
        env.set_rng_state(training_rng_state)

    avg_reward /= eval_episodes
    avg_col     = col_count / eval_episodes
    print("=" * 50)
    print(f"Eval Epoch {epoch:3d} | Avg Reward: {avg_reward:8.2f} | Avg Collision: {avg_col:.2f}")
    print("=" * 50)
    return avg_reward


# ==================== 超参数 ====================

device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
print(f"Using device: {device}")

SEED              = 0
EVAL_FREQ         = 5_000      # 每隔多少步评估一次
MAX_EP            = int(os.getenv("TD3_MAX_EPISODE_STEPS", "500"))
EVAL_EP           = int(os.getenv("TD3_EVAL_EPISODES", "10"))
MAX_TIMESTEPS     = int(os.getenv("TD3_MAX_TIMESTEPS", "1000000"))
if min(MAX_EP, EVAL_EP, MAX_TIMESTEPS) < 1:
    raise ValueError("Episode length, evaluation count and training steps must be positive")
EXPL_NOISE        = 1.0        # 初始探索噪声
EXPL_DECAY_STEPS  = 200_000    # 噪声衰减步数（改小，加快收敛）
EXPL_MIN          = 0.1        # 最小探索噪声
BATCH_SIZE        = 100        # 批量大小（从40改为100）
DISCOUNT          = 0.99       # 折扣因子（从0.99999改为0.99）
TAU               = 0.005      # 软更新系数
POLICY_NOISE      = 0.2        # 目标策略噪声
NOISE_CLIP        = 0.5        # 噪声截断
POLICY_FREQ       = 2          # Actor 更新频率
BUFFER_SIZE       = 1_000_000  # 经验回放缓冲区大小
FILE_NAME         = "TD3_lidar"
SAVE_MODEL        = True
LOAD_MODEL        = False
SAVE_ON_INTERRUPT = os.getenv("TD3_SAVE_ON_INTERRUPT", "1") == "1"
DEPLOY_ON_INTERRUPT = os.getenv("TD3_DEPLOY_ON_INTERRUPT", "0") == "1"
RANDOM_NEAR_OBS   = True       # 近障碍物随机探索

# 状态和动作维度
ENVIRONMENT_DIM = 20   # 激光分区数
ROBOT_DIM       = 4    # distance, theta, vx, wz
STATE_DIM       = ENVIRONMENT_DIM + ROBOT_DIM
ACTION_DIM      = 2
MAX_ACTION      = 1.0

# launch 文件（填写你的训练 launch 文件路径,也可以手动启动）
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(BASE_DIR, "launch", "train.launch")
RESULTS_DIR = os.path.join(BASE_DIR, "results")
MODEL_DIR = os.path.join(BASE_DIR, "pytorch_models")
DEPLOY_MODEL_DIR = os.path.abspath(
    os.path.join(BASE_DIR, "..", "drl_navigator", "scripts", "models")
)

# ==================== 初始化 ====================

os.makedirs(RESULTS_DIR, exist_ok=True)
os.makedirs(MODEL_DIR, exist_ok=True)
os.makedirs(DEPLOY_MODEL_DIR, exist_ok=True)

env = GazeboEnv(LAUNCH_FILE, ENVIRONMENT_DIM)
time.sleep(5)

torch.manual_seed(SEED)
np.random.seed(SEED)
random.seed(SEED)
env.rng.seed(SEED)

network       = TD3(STATE_DIM, ACTION_DIM, MAX_ACTION)
replay_buffer = ReplayBuffer(BUFFER_SIZE, SEED)

if LOAD_MODEL:
    try:
        network.load(FILE_NAME, MODEL_DIR)
        print("Model loaded successfully.")
    except Exception as e:
        print(f"Could not load model: {e}. Starting from scratch.")

evaluations = []
timestep            = 0
timesteps_since_eval = 0
episode_num         = 0
epoch               = 1
done                = True
expl_noise          = EXPL_NOISE

count_rand_actions = 0
random_action      = np.zeros(ACTION_DIM)

# ==================== 训练主循环 ====================

while timestep < MAX_TIMESTEPS and not rospy.is_shutdown():

    # episode 结束，执行训练和评估
    if done:
        if timestep != 0:
            network.train(
                replay_buffer, episode_timesteps,
                BATCH_SIZE, DISCOUNT, TAU,
                POLICY_NOISE, NOISE_CLIP, POLICY_FREQ,
            )
            network.writer.add_scalar(
                "Episode/reward", episode_reward, episode_num)
            network.writer.add_scalar(
                "Episode/length", episode_timesteps, episode_num)

        if timesteps_since_eval >= EVAL_FREQ:
            timesteps_since_eval %= EVAL_FREQ
            evaluations.append(evaluate(network, epoch, EVAL_EP))
            # 保存当前模型 + 带 epoch 编号的备份
            network.save(FILE_NAME, MODEL_DIR)
            network.save(FILE_NAME, MODEL_DIR, epoch=epoch)
            shutil.copy2(
                os.path.join(MODEL_DIR, f"{FILE_NAME}_actor.pth"),
                os.path.join(DEPLOY_MODEL_DIR, f"{FILE_NAME}_actor.pth"),
            )
            np.save(os.path.join(RESULTS_DIR, FILE_NAME), evaluations)
            epoch += 1

        try:
            state = env.reset()
        except rospy.ServiceException:
            if rospy.is_shutdown():
                break
            raise
        done             = False
        episode_reward   = 0.0
        episode_timesteps = 0
        episode_num      += 1

    # 探索噪声线性衰减
    if expl_noise > EXPL_MIN:
        expl_noise -= (1.0 - EXPL_MIN) / EXPL_DECAY_STEPS

    # 获取动作
    action = network.get_action(np.array(state))
    action = (action + np.random.normal(0, expl_noise, size=ACTION_DIM)
              ).clip(-MAX_ACTION, MAX_ACTION)

    # 近障碍物强制随机探索（使用正确的激光索引：前20维）
    if RANDOM_NEAR_OBS:
        if (np.random.uniform() > 0.85
                and min(state[:ENVIRONMENT_DIM]) < 0.6   # 修正：使用前20维激光
                and count_rand_actions < 1):
            count_rand_actions = np.random.randint(8, 15)
            random_action = np.random.uniform(-1, 1, ACTION_DIM)

        if count_rand_actions > 0:
            count_rand_actions -= 1
            action = random_action.copy()
            action[0] = -1  # 映射到零线速度

    # 映射动作：线速度[0,1]，角速度[-1,1]
    a_in = [(action[0] + 1) / 2, action[1]]
    next_state, reward, done, target = env.step(a_in)

    done_bool = 0 if episode_timesteps + 1 == MAX_EP else int(done)
    done      = 1 if episode_timesteps + 1 == MAX_EP else int(done)

    episode_reward += reward
    replay_buffer.add(state, action, reward, done_bool, next_state)

    state             = next_state
    episode_timesteps += 1
    timestep          += 1
    timesteps_since_eval += 1

# ==================== 训练结束 ====================

interrupted = rospy.is_shutdown()
print("Training interrupted." if interrupted else "Training finished.")
if not interrupted:
    evaluations.append(evaluate(network, epoch, EVAL_EP))
if SAVE_MODEL and timestep > 0 and (not interrupted or SAVE_ON_INTERRUPT):
    network.save(FILE_NAME, MODEL_DIR)
    if not interrupted or DEPLOY_ON_INTERRUPT:
        shutil.copy2(
            os.path.join(MODEL_DIR, f"{FILE_NAME}_actor.pth"),
            os.path.join(DEPLOY_MODEL_DIR, f"{FILE_NAME}_actor.pth"),
        )
np.save(os.path.join(RESULTS_DIR, FILE_NAME), evaluations)
network.writer.close()
env.close()
