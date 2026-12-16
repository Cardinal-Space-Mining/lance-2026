"""Use Rocklabel's real training sample generator on one or more LunarSim runs."""
import argparse
import json
import sys
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('runs',type=Path,nargs='+')
    p.add_argument('--repo',type=Path,default=Path.home()/'Documents/Rocklabel/rocklabel')
    p.add_argument('--every',type=float,default=.5)
    args=p.parse_args()
    sim=args.repo/'training/sim'
    sys.path[:0]=[str(args.repo),str(sim)]
    from fable_to_dataset import export_run
    from rocklabel.config import config_hash
    from rocklabel import __version__
    original=json.loads((args.repo/'datasets/full-sweep/volleyball/manifest.json').read_text())
    cfg=original['config']
    assert config_hash(cfg)==original['config_hash']
    out=args.out.resolve()
    if len({run.name for run in args.runs})!=len(args.runs):
        p.error('choose distinct run names')
    out.mkdir(parents=True)
    manifest=dict(tool_version=__version__,profile='full-sweep',config=cfg,
                  config_hash=config_hash(cfg),runs={},source='LunarSim')
    for i,run in enumerate(args.runs):
        name='lunarsim-'+run.name
        result=export_run(dict(run_dir=str(run.resolve()),run_id=name,index=i,
            out=str(out),gcfg=cfg['generator'],sim_root=str(sim/'campaign'),
            seed=0,every_s=args.every,max_range=8.))
        manifest['runs'][name]=result
        manifest['generated']=result['generated']
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
        print(name,result['sample_labels'])


if __name__=='__main__':
    main()
