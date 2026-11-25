"""Relocate and test the standalone release without a development search path."""
from pathlib import Path
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
BUILD=ROOT/'build/standalone_windows_20261125'
APP=BUILD/'dist/2D Algorithm Simulator'
TEST=BUILD/'isolated test with spaces'/'2D Algorithm Simulator'
OUT=ROOT/'research/release_20261125/frozen_smoke'
if TEST.exists():raise FileExistsError('Use a fresh test destination.')
shutil.copytree(APP,TEST)
env={k:v for k,v in os.environ.items() if not k.upper().startswith(('PYTHON','CONDA','MAMBA','_CE_')) and k.upper()!='VIRTUAL_ENV'}
env['PATH']=str(Path(env.get('SystemRoot','C:/Windows'))/'System32')
started=time.monotonic()
startup=subprocess.STARTUPINFO();startup.dwFlags|=subprocess.STARTF_USESHOWWINDOW;startup.wShowWindow=0
run=subprocess.run([str(TEST/'2D Algorithm Simulator.exe'),'--self-test','--test-output',str(OUT)],
                   cwd=TEST,env=env,stdin=subprocess.DEVNULL,creationflags=subprocess.CREATE_NO_WINDOW,
                   startupinfo=startup,timeout=120)
if run.returncode:
    logs=sorted((TEST/'Logs').glob('*.log'))
    if logs:print(logs[-1].read_text(encoding='utf-8')[-12000:])
    raise RuntimeError(f'Frozen smoke failed: {run.returncode}')
full=json.loads((OUT/'self_test.json').read_text(encoding='utf-8'))
analysis=json.loads((OUT/'analysis_self_test.json').read_text(encoding='utf-8'))
assert full['frozen'] and full['save_reload_passed'] and full['action_check']['passed']
assert analysis['passed'] and analysis['highway_factor_default']==1.25
relative={}
for name,value in full['module_paths'].items():
    path=Path(value).resolve();assert path.is_relative_to(TEST.resolve()),(name,value)
    relative[name]=path.relative_to(TEST.resolve()).as_posix()
info=json.loads((APP/'BUILD_INFO.json').read_text(encoding='utf-8'))
for relative_path,digest in info['source_sha256'].items():
    assert hashlib.sha256((ROOT/relative_path).read_bytes()).hexdigest()==digest,relative_path
record=dict(release_date='2026-11-25',windows_x64=True,frozen_self_test_passed=True,
            analysis_worker_and_replay_passed=True,clean_search_path='Windows System32 only',
            python_conda_environment_removed=True,relocated_path_contains_spaces=True,
            all_checked_modules_from_bundle=True,module_paths_relative_to_app=relative,
            material_and_fresh_rebuild_agreement=full['action_check']['passed'],
            save_reload_passed=full['save_reload_passed'],analysis=analysis,
            seconds=time.monotonic()-started,
            limitations='Development Windows machine only; no separate clean Windows PC/VM or native visible-window check in this release run.')
(ROOT/'research/release_20261125/standalone_verification.json').write_text(json.dumps(record,indent=2),encoding='utf-8')
print(json.dumps(record,indent=2))
