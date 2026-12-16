"""Offline assessment of large-heading-error speed caps on identical fresh poses."""
from compare import MAPS, IndoorNavEnv, PPO, Path, yaml, csv, torch, sys, fixed_start
from concurrent.futures import ProcessPoolExecutor
import json

def test(job):
    label,bundle,dist,align,out=job
    torch.set_num_threads(1)
    folder=Path('models',bundle)
    policy=PPO.load(folder/'policy.zip',device='cpu')
    cfg=yaml.safe_load((folder/'config.yaml').read_text())
    with (out/(label+'.csv')).open('x',newline='') as f:
        writer=csv.writer(f)
        writer.writerow('layout case seed start_x start_y yaw goal_x goal_y reason sim_time path_length min_clearance intervention_duration'.split())
        for name,(layout,src) in MAPS.items():
            cfg['environment'].update(layout_file=layout,room_half_size=6.,min_goal_distance=3.,max_goal_distance=8.,lookahead=dist)
            env=IndoorNavEnv(cfg)
            rows=json.loads((Path(src)/'summary.json').read_text())['results']
            for i,seed in [(i,7400) for i in range(len(rows))]+[(-1,s) for s in range(98000,98032)]:
                obs=fixed_start(env,rows[i],seed) if i>=0 else env.reset(seed=seed)[0]
                start=env.pose.copy()
                while True:
                    action=policy.predict(obs,deterministic=True)[0]
                    if align:
                        cap=max(0., min(1.,float(obs[-8])/0.80))
                        action[0]=min(action[0],2*cap-1)
                    obs,_,done,trunc,info=env.step(action)
                    if done or trunc:
                        s=info['summary']
                        writer.writerow([name,i,seed,*start,*env.goal,s['reason'],s['sim_time'],s['path_length'],s['min_clearance'],s['intervention_duration']])
                        f.flush()
                        break

if __name__=='__main__':
    out=Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(max_workers=4) as pool:
        list(pool.map(test,[(label+suffix,bundle,dist,align,out)
            for label,bundle,dist in [('original','ppo_v2_recommended',1.2),('s103','ppo_s103_500k',0.8)]
            for suffix,align in [('',False),('_align',True)]]))
