"""New start/goal samples on the same three layouts, not Gazebo trials."""
from compare import MAPS, IndoorNavEnv, PPO, Path, yaml, csv, torch, sys
import json, hashlib

def main():
    torch.set_num_threads(1)
    hashes=json.loads(Path('review/results/hashes.json').read_text())
    policies={}
    for label,bundle in [('original','ppo_v2_recommended'),('s103','ppo_s103_500k')]:
        weights=Path('models',bundle,'policy.zip')
        if hashlib.sha256(weights.read_bytes()).hexdigest()!=hashes[label]:
            raise ValueError('Model hash mismatch')
        policies[label]=PPO.load(weights,device='cpu')
    cfg=yaml.safe_load(Path('models/ppo_v2_recommended/config.yaml').read_text())
    with open(sys.argv[1],'x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('map seed label lookahead start_x start_y yaw goal_x goal_y reason sim_time path_length min_clearance intervention_duration'.split())
        for name,(layout,_) in MAPS.items():
            cfg['environment'].update(layout_file=layout,room_half_size=6.,min_goal_distance=3.,max_goal_distance=8.)
            env=IndoorNavEnv(cfg)
            for seed in range(97000,97032):
                for label,dist in [('original',1.2),('s103',0.8)]:
                    env.cfg['environment']['lookahead']=dist
                    obs,_=env.reset(seed=seed)
                    start=env.pose.copy()
                    while True:
                        obs,_,done,trunc,info=env.step(policies[label].predict(obs,deterministic=True)[0])
                        if done or trunc:
                            s=info['summary']
                            writer.writerow([name,seed,label,dist,*start,*env.goal,s['reason'],s['sim_time'],s['path_length'],s['min_clearance'],s['intervention_duration']])
                            f.flush()
                            break
if __name__=='__main__':
    main()
