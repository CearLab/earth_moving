"""Frozen-plan, serial, independent mode comparison with fresh-process runs.

Run --prepare once, inspect the plan, then --run-plan. Existing run records are
never overwritten. This module does not modify the simulator or run on import.
"""
from pathlib import Path
import argparse
import contextlib
import copy
import hashlib
import importlib.metadata
import json
import os
import platform
import subprocess
import sys
import time
import traceback
import zipfile

from sequence_analysis import ROOT,comparison_configs,solve,provenance,TargetProblem,validate_sequence


def dump(path,value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')
    os.replace(temporary,path)


def source_hashes():
    hashes=provenance()
    relative=Path(__file__).resolve().relative_to(ROOT).as_posix()
    hashes[relative]=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    return hashes


def check_plan(plan):
    if source_hashes()!=plan['source_sha256']:
        raise RuntimeError('Frozen source hashes changed. Stop and prepare a distinct comparison.')
    scenario=ROOT/plan['scenario_file']
    if hashlib.sha256(scenario.read_bytes()).hexdigest()!=plan['scenario_sha256']:
        raise RuntimeError('Frozen scene changed.')


def prepare(scenario,output,seconds,seeds):
    if output.exists():raise FileExistsError('Choose a fresh output folder.')
    output.mkdir(parents=True)
    scene=json.loads(scenario.read_text(encoding='utf-8'))
    scene['pickup_mode']='cell_intersections'
    scene.setdefault('spillage',{})['enabled']=False
    dump(output/'scene.json',scene)
    modes=['hybrid','annealing','bound']
    arms=['narrow_scope','narrow_hull','wide_scope','wide_hull']
    configs=comparison_configs(scene,45.,3.,True)
    runs=[]
    for block,seed in enumerate(seeds):
        order=arms[block%4:]+arms[:block%4]
        for arm_index,arm in enumerate(order):
            offset=(block+arm_index)%3
            for mode in modes[offset:]+modes[:offset]:
                runs.append(dict(index=len(runs),run_id=f'{arm}_{mode}_seed{seed}',arm=arm,
                                 mode=mode,seed=seed,config=copy.deepcopy(configs[arm]),
                                 source_rule='hull' if arm.endswith('_hull') else 'all'))
    versions={name:importlib.metadata.version(name) for name in ['numpy','scipy','shapely','pygame','matplotlib']}
    plan=dict(schema_version=1,client_date='2026-11-23',source_sha256=source_hashes(),
              scenario_file=(output/'scene.json').resolve().relative_to(ROOT).as_posix(),
              scenario_sha256=hashlib.sha256((output/'scene.json').read_bytes()).hexdigest(),
              initial_position=[.5,.5],objective='total',seconds=seconds,seeds=seeds,
              max_expansions=10000,stochastic_iterations=100000,sharing_enabled=False,
              environment=dict(python=sys.version,executable=sys.executable,platform=platform.platform(),packages=versions),
              design='One scene, four arm definitions, paired seed blocks, rotating mode/arm order, serial fresh processes.',
              limits='Development comparison on one scene and three seeds; no general superiority claim. Bound seeds are timing repeats.',
              runs=runs)
    dump(output/'plan.json',plan)
    with zipfile.ZipFile(output/'frozen_sources.zip','x',compression=zipfile.ZIP_DEFLATED) as archive:
        for relative in plan['source_sha256']:archive.write(ROOT/relative,relative)
    print('Prepared',len(runs),'runs:',output/'plan.json',flush=True)


def worker(plan_file,index):
    folder=plan_file.parent
    plan=json.loads(plan_file.read_text(encoding='utf-8'));check_plan(plan)
    run=plan['runs'][index]
    destination=folder/'runs'/f"{run['run_id']}.json"
    if destination.exists():raise FileExistsError(destination)
    destination.parent.mkdir(parents=True,exist_ok=True)
    started=time.monotonic();engine_result=None
    trace_file=destination.with_suffix('.progress.jsonl')
    with trace_file.open('x',encoding='utf-8',buffering=1) as trace:
        def progress(value):
            keys=['status','phase','elapsed_seconds','lower_bound','upper_bound','absolute_gap',
                  'relative_bound_gap','expanded_states','target_builds','stochastic_attempts',
                  'stochastic_completions','stochastic_improvements','worse_moves_accepted','incumbent_origin']
            trace.write(json.dumps({key:value.get(key) for key in keys},allow_nan=False)+'\n')
        with destination.with_suffix('.planner.log').open('x',encoding='utf-8') as log,contextlib.redirect_stdout(log):
            try:
                engine_result=solve(run['config'],plan['initial_position'],objective=plan['objective'],
                                    time_limit=plan['seconds'],max_expansions=plan['max_expansions'],
                                    source_rule=run['source_rule'],search_mode=run['mode'],random_seed=run['seed'],
                                    stochastic_iterations=plan['stochastic_iterations'],progress=progress)
                validation_started=time.monotonic()
                if engine_result['best'] is not None:
                    problem=TargetProblem(run['config'],source_rule=run['source_rule'])
                    validate_sequence(problem,engine_result['best'],plan['initial_position'])
                    validation=dict(status='passed',seconds=time.monotonic()-validation_started)
                else:validation=dict(status='no complete solution',seconds=0.)
                outcome='recorded'
            except Exception:
                traceback.print_exc()
                outcome='error';validation=dict(status='error',traceback=traceback.format_exc())
    record=dict(run=run,source_sha256=plan['source_sha256'],sharing_enabled=False,
                outcome=outcome,result=engine_result,validation=validation,
                total_worker_seconds=time.monotonic()-started,
                search_overshoot_seconds=max(0.,engine_result['elapsed_seconds']-plan['seconds']) if engine_result else None)
    dump(destination,record)
    print(run['run_id'],outcome,'upper',engine_result.get('upper_bound') if engine_result else None,flush=True)


def run_plan(plan_file):
    plan=json.loads(plan_file.read_text(encoding='utf-8'));check_plan(plan)
    folder=plan_file.parent;started=time.monotonic()
    for run in plan['runs']:
        check_plan(plan)
        destination=folder/'runs'/f"{run['run_id']}.json"
        if destination.exists():
            existing=json.loads(destination.read_text(encoding='utf-8'))
            if existing['run']!=run or existing['source_sha256']!=plan['source_sha256']:
                raise RuntimeError('Existing result does not match the frozen plan.')
            continue
        dump(folder/'status.json',dict(status='running',completed=run['index'],total=len(plan['runs']),
                                     active=run['run_id'],elapsed_seconds=time.monotonic()-started))
        flags=getattr(subprocess,'CREATE_NO_WINDOW',0)
        with (folder/f"worker_{run['index']:02}.log").open('x',encoding='utf-8') as log:
            child=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--worker',str(plan_file),str(run['index'])],
                                   stdout=log,stderr=log,stdin=subprocess.DEVNULL,creationflags=flags)
            try:code=child.wait(timeout=max(30,plan['seconds']*3+20))
            except subprocess.TimeoutExpired:
                child.kill();child.wait();code=-1
        if not destination.exists():
            dump(destination,dict(run=run,source_sha256=plan['source_sha256'],sharing_enabled=False,
                                  outcome='worker failure',exit_code=code,result=None,
                                  validation=dict(status='not validated')))
        result=json.loads(destination.read_text(encoding='utf-8'))
        upper=(result.get('result') or {}).get('upper_bound')
        print(f"{run['index']+1}/{len(plan['runs'])} {run['run_id']}: {upper}",flush=True)
    dump(folder/'status.json',dict(status='complete',completed=len(plan['runs']),total=len(plan['runs']),
                                  elapsed_seconds=time.monotonic()-started))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--prepare',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--seconds',type=float,default=10.);p.add_argument('--seeds',nargs='+',type=int,default=[0,1,2])
    p.add_argument('--run-plan',type=Path);p.add_argument('--worker',nargs=2)
    a=p.parse_args()
    if a.worker:worker(Path(a.worker[0]).resolve(),int(a.worker[1]));return
    if a.run_plan:run_plan(a.run_plan.resolve());return
    if a.prepare and a.output:
        if a.seconds<=0 or len(a.seeds)!=len(set(a.seeds)):p.error('Use a positive budget and distinct seed labels.')
        prepare(a.prepare,a.output.resolve(),a.seconds,a.seeds);return
    p.error('Use --prepare SCENE --output FOLDER or --run-plan PLAN.')


if __name__=='__main__':main()
