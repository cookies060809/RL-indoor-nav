"""Run from the develop repository root. CPU-only 2D screening, no ROS required."""
import sys, csv, json, math, hashlib
from pathlib import Path
import numpy as np
import torch
import yaml
from stable_baselines3 import PPO
sys.path.insert(0, str(Path.cwd() / 'training/envs'))
from navrl.env import IndoorNavEnv
from navrl.geometry import plan_path, clearance_at
from navrl.guidance import choose_local_goal

MAPS = {
    'home': ('experiments/home_layout/home_layout.json','experiments/ppo_v2/linux_home/multi_4x6_ppo'),
    'rooms': ('maps/custom/rooms_narrow_layout.json','experiments/multi_map/rooms_narrow_5x_ppo'),
    'clutter': ('maps/custom/clutter_open_layout.json','experiments/multi_map/clutter_open_5x_ppo'),
}

def fixed_start(env, row, seed):
    # Reuse the environment's counters. Replace all sampled task state and reset sensor RNG.
    env.reset(seed=seed)
    env.np_random = np.random.default_rng(seed)
    env.pose = np.array(row['start_map'], dtype=float)
    env.goal = np.array(row['goal_map'], dtype=float)
    env.path = plan_path(env.pose[:2],env.goal,env.rectangles,env.cfg)
    if env.path is None:
        return None
    env.arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(env.path,axis=0),axis=1))]
    env.reference_length = float(env.arc[-1])
    env.trajectory = [env.pose.copy()]
    env.min_clearance = clearance_at(env.pose,env.rectangles,env.cfg['robot']['radius'])
    env.max_steps = round(140 / env.cfg['robot']['dt'])
    env.ranges = env._scan()
    env.local_goal,env.local_goal_index = choose_local_goal(env.pose,env.path,env.arc,0,env.rectangles,env.cfg)
    env.previous_heading_error = env._heading_error()
    return env._observation()

def run(model, env, row, seed, factor):
    obs = fixed_start(env,row,seed)
    if obs is None:
        return {'reason':'no_path'}
    while True:
        action,_ = model.predict(obs,deterministic=True)
        # In this bundle w_max=1 rad/s. Only cap speed, leave the steering and safety layer intact.
        action[0] = min(action[0], 1 - 2 * factor * abs(float(action[1])))
        obs,_,done,truncated,info = env.step(action)
        if done or truncated:
            s = info['summary']
            return {key:s[key] for key in ['reason','sim_time','path_length','min_clearance','intervention_duration']}

if __name__=='__main__':
    torch.set_num_threads(1)
    folder = Path('models/ppo_v2_recommended')
    policy = folder/'policy.zip'
    if hashlib.sha256(policy.read_bytes()).hexdigest() != 'aefe0c94a1480d9ed5ebcff3689aae4b311bc2c8c6efc240db36baef53c29fc5':
        raise ValueError('Unexpected model version')
    model = PPO.load(policy,device='cpu')
    cfg = yaml.safe_load((folder/'config.yaml').read_text(encoding='utf-8'))
    with open(sys.argv[1],'x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames='map episode seed lookahead factor reason sim_time path_length min_clearance intervention_duration'.split())
        writer.writeheader()
        for name,(layout,folder) in MAPS.items():
            cfg['environment'].update(layout_file=layout,room_half_size=6.0)
            env = IndoorNavEnv(cfg)
            cases = json.loads((Path(folder)/'summary.json').read_text())['results']
            for i,row in enumerate(cases):
                for seed in range(7200,7200+int(sys.argv[2])):
                    for lookahead,factor in [(1.2,0.0),(1.2,0.75),(0.8,0.0),(0.8,0.75)]:
                        env.cfg['environment']['lookahead'] = lookahead
                        stats = run(model,env,row,seed,factor)
                        writer.writerow(dict(map=name,episode=i,seed=seed,lookahead=lookahead,factor=factor,**stats))
                        f.flush()
                        print(name,i,seed,factor,stats,flush=True)
