"""Stage a reviewed simulator distribution in an existing publishing checkout.

This updates only earth_moving/2D_Algorithm_Simulator, never commits or pushes.
The standalone build and isolation checks must finish first.
"""
from pathlib import Path
import argparse
import hashlib
import importlib.metadata
import json
import shutil

ROOT=Path(__file__).resolve().parents[2]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--checkout',type=Path,required=True)
parser.add_argument('--app',type=Path,required=True)
parser.add_argument('--release-record',type=Path,help='Release verification/docs directory; defaults from BUILD_INFO date')
args=parser.parse_args()
repo=args.checkout.resolve();app=args.app.resolve()
release=(repo/'earth_moving/2D_Algorithm_Simulator').resolve()
if not (repo/'.git').exists() or not release.is_relative_to(repo):raise ValueError('Invalid publishing checkout')
info=json.loads((app/'BUILD_INFO.json').read_text(encoding='utf-8'))
date=info['build_date'];stamp=date.replace('-','')
release_record=(args.release_record or ROOT/('research/release_'+stamp)).resolve()
verification=release_record/'standalone_verification.json'
checked=json.loads(verification.read_text(encoding='utf-8'))
assert checked['frozen_self_test_passed'] and checked['analysis_worker_and_replay_passed']
assert checked['release_date']==date
if date>='2026-11-28':assert checked.get('latest_features_passed')
for relative,digest in info['source_sha256'].items():
    assert hashlib.sha256((ROOT/relative).read_bytes()).hexdigest()==digest,relative

exe=(release/'exe').resolve()
assert exe.parent==release and exe.is_relative_to(repo)
if exe.exists():shutil.rmtree(exe)
shutil.copytree(app,exe,ignore=shutil.ignore_patterns('Logs','Saved Scenarios','__pycache__','*.pyc'))
python=release/'python';python.mkdir(parents=True,exist_ok=True)
scripts=['interactive_scenario','seminar_scenario','simulator_paths','standalone_entry','simulator_smoke',
         'analysis_job','sequence_analysis','sequence_replay','sequence_material','sequence_cost','source_hull','scene_geometry',
         'build_standalone_windows','write_simulator_guides','compare_search_modes','report_search_comparison',
         'search_comparison_records','repeat_search_caps','audit_source_containment',
         'test_analysis_ui','test_sequence_analysis','test_highway_analysis','test_highway_length_limit',
         'test_stochastic_analysis','test_anytime_analysis','test_cell_contact','test_sequence_replay','test_deployment_spillage','test_action_costs']
paths=['thesis/scripts/'+name+'.py' for name in scripts]
paths+=['Hybrid Orchestrator/'+name+'.py' for name in ['env','search','cell','spillage_model','pickup_geometry',
        'target_zones','scenario_configs','pebble_profiles',
        'test_material_transfer','test_heatmap_self_contribution','test_selective_recalculation']]
paths.append('thesis/scripts/prepare_simulator_release.py')
for relative in paths:
    target=python/relative;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(ROOT/relative,target)
for name in ['SIMULATOR_QUICK_GUIDE.html','SIMULATOR_ALGORITHM_GUIDE.html']:
    shutil.copy2(ROOT/'thesis/seminar'/name,python/'thesis/seminar'/name)
for name in ['scenarios','live_demo','assets']:
    shutil.copytree(ROOT/'thesis/seminar'/name,python/'thesis/seminar'/name,dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
versions={name:importlib.metadata.version(name) for name in ['numpy','scipy','pygame','shapely','matplotlib','pillow']}
(python/'requirements.txt').write_text(''.join(f'{name}=={version}\n' for name,version in versions.items()),encoding='utf-8')
(python/'requirements-build.txt').write_text('-r requirements.txt\nPyInstaller=='+info['packages']['pyinstaller']+'\n',encoding='utf-8')
launcher=r'''@echo off
setlocal
cd /d "%~dp0"
set "SIMULATOR_PYTHON=python"
if exist "%~dp0.venv\Scripts\python.exe" set "SIMULATOR_PYTHON=%~dp0.venv\Scripts\python.exe"
if "%~1"=="" (
 "%SIMULATOR_PYTHON%" thesis\scripts\interactive_scenario.py --scenario thesis\seminar\scenarios\seminar_live_55.json
) else (
 "%SIMULATOR_PYTHON%" thesis\scripts\interactive_scenario.py --scenario "%~f1"
)
if errorlevel 1 pause
'''
(python/'Start simulator.cmd').write_text(launcher,encoding='utf-8')
(python/'thesis/seminar/Open interactive editor.cmd').write_text('@echo off\npushd "%~dp0..\\.."\ncall "Start simulator.cmd" %*\npopd\n',encoding='utf-8')
(python/'thesis/seminar/Start seminar demo.cmd').write_text('@echo off\npushd "%~dp0..\\.."\ncall "Start simulator.cmd" "%~dp0scenarios\\seminar_live_55.json"\npopd\n',encoding='utf-8')

docs=release_record/'docs'
assert (docs/'README.md').is_file() and (docs/'docs/VERIFICATION.md').is_file()
for source in docs.rglob('*'):
    if source.is_file():
        target=release/source.relative_to(docs);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
maintenance=python/('research/release_'+stamp);maintenance.mkdir(parents=True,exist_ok=True)
shutil.copytree(docs,maintenance/'docs',dirs_exist_ok=True)
shutil.copy2(verification,maintenance/'standalone_verification.json')
shutil.copy2(release_record/'verify_standalone.py',maintenance/'verify_standalone.py')
(release/'validation').mkdir(exist_ok=True)
shutil.copy2(verification,release/('validation/standalone_'+stamp+'.json'))

def manifest(folder,name):
    records=[]
    for path in sorted(folder.rglob('*')):
        if not path.is_file() or path.name==name or any(part in ('__pycache__','interactive_saved','Logs','Saved Scenarios','.venv') for part in path.relative_to(folder).parts):continue
        records.append(dict(path=path.relative_to(folder).as_posix(),bytes=path.stat().st_size,
                            sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    (folder/name).write_text(json.dumps(dict(date=date,files=records),indent=2),encoding='utf-8')
manifest(python,'SOURCE_MANIFEST.json');manifest(exe,'FILE_MANIFEST.json')
for path in release.rglob('*'):
    if path.is_file() and path.stat().st_size>=100*1024*1024:raise ValueError('File exceeds GitHub regular-file limit: '+str(path.relative_to(release)))
print('Staged current Python and standalone distributions:',release)
