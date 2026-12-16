from compare import *
from concurrent.futures import ProcessPoolExecutor

def evaluate(job):
    label, model_file, out, repetitions = job
    torch.set_num_threads(1)
    model=PPO.load(model_file, device='cpu')
    cfg=yaml.safe_load(Path('models/ppo_v2_recommended/config.yaml').read_text(encoding='utf8'))
    other=yaml.safe_load((model_file.parent/'config.yaml').read_text(encoding='utf8'))
    assert all(cfg[k]==other[k] for k in ('robot','sensor','safety','spec_version','observation','environment'))
    with (out/(label+'.csv')).open('x', newline='') as f:
        writer=csv.DictWriter(f,fieldnames='model map episode seed lookahead reason sim_time path_length min_clearance intervention_duration'.split())
        writer.writeheader()
        for name,(layout,folder) in MAPS.items():
            cfg['environment'].update(layout_file=layout,room_half_size=6.0)
            env=IndoorNavEnv(cfg)
            cases=json.loads((Path(folder)/'summary.json').read_text())['results']
            for i,row in enumerate(cases):
                for seed in range(7300,7300+repetitions):
                    for dist in (1.2,0.8):
                        env.cfg['environment']['lookahead']=dist
                        stats=run(model,env,row,seed,0.0)
                        writer.writerow(dict(model=label,map=name,episode=i,seed=seed,lookahead=dist,**stats))
                        f.flush()
    return label

if __name__=='__main__':
    source=Path(sys.argv[1])
    out=Path(sys.argv[2])
    out.mkdir(parents=True,exist_ok=False)
    models={'original':Path('models/ppo_v2_recommended/policy.zip')}
    for seed,step in [(101,900000),(102,400000),(103,500000)]:
        models[f's{seed}']=source/f'home_v2_scratch_s{seed}'/f'checkpoint_{step}.zip'
    (out/'hashes.json').write_text(json.dumps({k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in models.items()},indent=2))
    with ProcessPoolExecutor(max_workers=4) as pool:
        print(list(pool.map(evaluate,[(k,v,out,5) for k,v in models.items()])))
