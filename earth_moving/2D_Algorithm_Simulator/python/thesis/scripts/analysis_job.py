"""Non-blocking worker-process lifecycle and atomic progress snapshots for the UI."""
import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time


def fingerprint(request):
    effective=copy.deepcopy(request)
    # Saving/loading adds editor metadata without changing the analyzed scene.
    for key in ['analysis_settings','focus_source','action_source','action_type']:
        effective.get('config',{}).pop(key,None)
    return hashlib.sha256(json.dumps(effective, sort_keys=True, allow_nan=False).encode()).hexdigest()


def atomic_json(path, payload):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(payload, allow_nan=False), encoding='utf-8')
    # Windows readers can briefly deny replacing an open destination. Retry in
    # the worker instead of turning a harmless progress-read race into failure.
    for attempt in range(25):
        try:
            os.replace(temp, path)
            return
        except PermissionError:
            if attempt==24:raise
            time.sleep(.01)


class AnalysisJob:
    """Only construction explicitly starts analysis. poll/cancel never wait on search."""
    def __init__(self, request):
        self.request = copy.deepcopy(request)
        self.identity = fingerprint(request)
        self.folder = tempfile.TemporaryDirectory(prefix='simulator_analysis_')
        self.path = Path(self.folder.name)
        self.started = time.monotonic()
        self.cancel_at = None
        self.done = False
        self.payload = dict(active_method=None, methods={}, status='starting')
        self.last_read = -1.0
        self.result_loaded = False
        atomic_json(self.path/'request.json', request)
        if getattr(sys, 'frozen', False):
            command = [sys.executable, '--analysis-worker', str(self.path/'request.json'), str(self.path)]
        else:
            command = [sys.executable, str(Path(__file__).with_name('interactive_scenario.py')),
                       '--analysis-worker', str(self.path/'request.json'), str(self.path)]
        flags = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
        try:
            with (self.path/'worker.log').open('w', encoding='utf-8') as log:
                self.process = subprocess.Popen(command, stdout=log, stderr=log, creationflags=flags,
                                                stdin=subprocess.DEVNULL)
        except Exception:
            self.folder.cleanup()
            raise

    def cancel(self):
        if not self.done and self.cancel_at is None:
            self.cancel_at = time.monotonic()
            (self.path/'cancel').touch()

    def poll(self):
        if self.done:
            return
        now = time.monotonic()
        code = self.process.poll()
        if self.cancel_at is not None and now-self.cancel_at > 1.0 and code is None:
            # The root planner can be inside a non-preemptible build. Kill ONLY
            # this owned worker after a grace period; keep its last safe bounds.
            self.process.kill()
        if now-self.last_read >= .1 or code is not None:
            self.last_read = now
            for name in ['progress.json', 'result.json']:
                try:
                    value = json.loads((self.path/name).read_text(encoding='utf-8'))
                except (OSError, ValueError):
                    continue
                self.payload = value
                if name == 'result.json':
                    self.result_loaded = True
        if code is not None:
            self.done = True
            if not self.result_loaded:
                status = 'cancelled' if self.cancel_at is not None else 'error'
                self.payload['status'] = status
                names=['narrow_scope','narrow_hull','wide_scope','wide_hull'] if self.request.get('compare_hull') else ['narrow_scope','wide_scope']
                if self.request.get('compare_wide'):
                    names=['narrow_scope','wide_target','wide_scope']
                    if self.request.get('compare_hull'):names=[variant for name in names for variant in (name,name.replace('_scope','')+'_hull')]
                for name in names:
                    item = self.payload.setdefault('methods', {}).setdefault(name, {})
                    if item.get('status') not in ['optimal', 'infeasible', 'time_limit', 'expansion_limit', 'error']:
                        item['status'] = status
                if status == 'error':
                    self.payload['error'] = 'Analysis worker stopped unexpectedly. Try a smaller scene or shorter limit.'
                    try:self.payload['diagnostic']=(self.path/'worker.log').read_text(encoding='utf-8')[-4000:]
                    except OSError:pass

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        # Reap off the rendering loop (only at close/replacing a finished job).
        self.process.wait(timeout=5)
        self.folder.cleanup()


def run_worker(request_path, directory):
    """Runs in the child process, never on the Pygame thread or editor executor."""
    from sequence_analysis import comparison_configs, comparison_route_mode,solve, provenance,share_hull_solution
    directory = Path(directory)
    request = json.loads(Path(request_path).read_text(encoding='utf-8'))
    names=['narrow_scope','narrow_hull','wide_scope','wide_hull'] if request.get('compare_hull') else ['narrow_scope','wide_scope']
    if request.get('compare_wide'):
        names=['narrow_scope','wide_target','wide_scope']
        if request.get('compare_hull'):names=[variant for name in names for variant in (name,name.replace('_scope','')+'_hull')]
    state = dict(status='running', request=request, active_method=None,
                 independent_methods={},shared_incumbents=[],
                 sharing_enabled=request.get('share_incumbents',False),
                 comparison_policy='independent searches' if not request.get('share_incumbents',False) else 'explicit validated hull-to-all sharing',
                 methods={name: dict(status='waiting') for name in names})
    try:
        state['source_sha256'] = provenance()
    except OSError:
        state['source_sha256'] = None  # Future frozen builds have BUILD_INFO.json instead.
    def publish():
        atomic_json(directory/'progress.json', state)
    cancelled = lambda: (directory/'cancel').exists()
    try:
        methods = comparison_configs(request['config'], request['wide_angle'],request.get('narrow_angle',0.0),request.get('compare_hull',False),
                                     respect_scene_settings=request.get('respect_scene_settings',False),route_mode=request.get('routes','target'),compare_wide=request.get('compare_wide',False))
        state['route_modes']={name:comparison_route_mode(name,request.get('routes','target'),request.get('compare_wide',False)) for name in methods}
        for name, config in methods.items():
            route_mode=state['route_modes'][name]
            if cancelled():
                state['methods'][name] = dict(status='cancelled',route_mode=route_mode)
                continue
            state['active_method'] = name
            state['method_started_monotonic'] = time.monotonic()
            state['methods'][name] = dict(status='running',route_mode=route_mode,
                                         phase='Preparing target / heat / highway routes' if route_mode=='target_highway' else 'Preparing target routes', elapsed_seconds=0)
            publish()
            def progress(value):
                state['methods'][name] = value
                publish()
            state['methods'][name] = solve(config, request['start'], objective=request['objective'],
                                            time_limit=request['seconds'], max_expansions=request['max_expansions'],
                                            cancel=cancelled, progress=progress,
                                            source_rule='hull' if name.endswith('_hull') else 'all',
                                            search_mode=request.get('search_mode','hybrid'),
                                            random_seed=request.get('random_seed',0),
                                            stochastic_iterations=request.get('stochastic_iterations',256),route_mode=route_mode)
            state['independent_methods'][name]=copy.deepcopy(state['methods'][name])
            if name.endswith('_hull') and request.get('share_incumbents',False) and not cancelled():
                receiver='wide_target' if name=='wide_target_hull' else name.replace('_hull','_scope')
                try:
                    event=share_hull_solution(state['methods'][receiver],state['methods'][name],cancelled)
                    state['shared_incumbents'].append(dict(receiver=receiver,donor=name,**event))
                except InterruptedError:
                    pass  # Keep the last independently valid incumbent on cancellation.
            publish()
        state['status'] = 'cancelled' if cancelled() else 'complete'
    except Exception as exc:
        import traceback
        traceback.print_exc()
        state['status'] = 'error'
        state['error'] = str(exc)
        if state['active_method']:
            state['methods'][state['active_method']]['status'] = 'error'
    atomic_json(directory/'result.json', state)
