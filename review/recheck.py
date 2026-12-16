"""Run from repository root with system Python. No writes to original experiments."""
import argparse, csv, json, os, statistics, subprocess, itertools
from datetime import datetime
from pathlib import Path

MAPS = {
    'home':'ppo_v2/linux_home/multi_4x6',
    'rooms_narrow':'multi_map/rooms_narrow_5x',
    'clutter_open':'multi_map/clutter_open_5x',
}

def original(name,stack):
    f=Path('experiments',MAPS[name]+'_'+stack,'summary.json')
    return json.loads(f.read_text(encoding='utf8'))['results']

def row(name,idx,run,trial,record):
    r=record
    duration=r.get('safety_sim_s_est')
    if duration is None and r['reason'] in ('goal_reached','timeout'):
        with open(r['csv'],encoding='utf8') as f:
            data=list(csv.DictReader(f))
        duration=round(sum(float(b['sim'])-float(a['sim']) for a,b in zip(data,data[1:])
                         if a['safety_reason'] in ('footprint_overlap','braking_sweep','braking',
                             'clearance','no_valid_scan','sensor_timeout')
                         or a['safety_reason'].startswith('scan_unknown_')),3)
    return dict(map=name,episode=idx,run=run,trial=trial,start=r['start_map'],goal=r['goal_map'],
                confirmed=bool(r['reached'] and r['reached_world']),reason=r['reason'],
                world_final_m=r['final_distance_world_m'],time_s=r['sim_seconds'],
                odom_m=r['path_length_m'],interventions=r['safety_interventions'],
                safety_sim_s_est=duration,source=r['csv'])

def run_test(name,ids,trial,run,out,execute):
    cases=[original(name,'ppo')[i] for i in ids]
    def points(key):
        return ';'.join(','.join(map(str,r[key])) for r in cases)
    dest=out/f'{name}_{run}_{trial}'
    stack='nav2' if run=='nav2' else 'ppo'
    cmd=['bash','setup/run_eval_home.sh','--stack',stack,'--pair','zip',
         '--starts='+points('start_map'),'--goals='+points('goal_map'),
         '--sim-timeout=140','--wall-timeout=280','--out',str(dest),'--tag',dest.name]
    if name!='home':
        cmd.extend(['--world',str(Path('ros2_ws/src/project_bringup/worlds',name+'.world').resolve()),
                    '--map-yaml',str(Path('maps/custom',name+'.yaml').resolve()),'--furniture=false'])
    dist='0.8' if run in ('short','candidate') else '1.2'
    model='ppo_s103_500k' if run in ('candidate','s103_long') else 'ppo_v2_recommended'
    if stack=='ppo':
        cmd.extend(['--model-id',model])
    print(name,ids,trial,run,model if stack=='ppo' else 'nav2',dist if stack=='ppo' else '',flush=True)
    if not execute:
        return []
    subprocess.run(cmd,check=True,env=dict(os.environ,NAV_LOOKAHEAD_M=dist))
    summary=json.loads((dest/'summary.json').read_text())
    if summary.get('protocol')!='first_goal_sim_hold_v1' or (stack=='ppo' and summary.get('model_id')!=model):
        raise RuntimeError('Unverified protocol or model')
    if stack=='ppo':
        for r in summary['results']:
            log=Path(r['csv']).with_suffix('.log').read_text(errors='replace')
            if f'[review] model={model} lookahead={dist} m' not in log:
                raise RuntimeError('Check the launch log and rebuild rl_nav_pkg, lookahead unverified')
    assert len(ids)==len(summary['results'])
    return [row(name,i,run,trial,r) for i,r in zip(ids,summary['results'])]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['archive','corner','check','full','pair','ablate'])
    p.add_argument('--execute',action='store_true',help='launch Gazebo in a dedicated VM; stop if other ROS/Gazebo sessions are detected')
    p.add_argument('--repeat',type=int,default=1)
    p.add_argument('--out',default='experiments/review_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    args=p.parse_args()
    if args.repeat<1:
        p.error('--repeat must be positive')
    out=Path(args.out).resolve()
    write=args.mode=='archive' or args.execute
    if write:
        print('Saving results under',out,flush=True)
        out.mkdir(parents=True,exist_ok=False)
    if args.mode=='archive':
        runs=['ppo','nav2']
    elif args.mode=='pair':
        runs=['candidate','nav2']
    elif args.mode=='ablate':
        runs=['base','short','s103_long','candidate']
    elif args.mode in ('full','check'):
        runs=['base','candidate','nav2']
    else:
        runs=['base','candidate']
    records=[]
    for name in MAPS:
        ref=original(name,'ppo')
        ids=list(range(len(ref)))
        if args.mode in ('corner','check','ablate'):
            if name!='home':
                continue
            ids=[19] if args.mode=='corner' else [19,16,18,0]
        for trial in range(1,1+(1 if args.mode=='archive' else args.repeat)):
            for run in (runs if trial%2 else runs[::-1]):
                if args.mode=='archive':
                    results=original(name,run)
                    assert len(ref)==len(results)
                    for i,r in enumerate(results):
                        assert (ref[i]['start_map'],ref[i]['goal_map'])==(r['start_map'],r['goal_map'])
                        records.append(row(name,i,run,trial,r))
                else:
                    records.extend(run_test(name,ids,trial,run,out,args.execute))
    if not records:
        print('Dry run only')
        return
    with (out/'paired.csv').open('x',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=records[0])
        w.writeheader()
        w.writerows(records)
    print('Output',out)
    for x in runs:
        a=[r for r in records if r['run']==x]
        print(x,'confirmed',sum(r['confirmed'] for r in a),'/',len(a),
              'episodes with intervention',sum(r['interventions']>0 for r in a),
              'interventions',sum(r['interventions'] for r in a),
              'estimated safety s (recorded only)',round(sum(r['safety_sim_s_est'] or 0 for r in a),2))
    for x,y in itertools.combinations(runs,2):
        pairs=[{(r['map'],r['episode'],r['trial']):r for r in records if r['run']==k and r['confirmed']} for k in (x,y)]
        common=set(pairs[0]) & set(pairs[1])
        if common:
            print(x,y,len(common),'paired confirmed, means (s,m)',
                  [[round(statistics.mean(a[i][k] for i in common),3) for k in ['time_s','odom_m']] for a in pairs])
if __name__=='__main__':
    main()
