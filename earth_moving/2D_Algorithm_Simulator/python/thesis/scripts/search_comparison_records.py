"""Read raw comparison evidence and explicitly declared resource-cap repeats."""
import json


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def selected_record(folder,plan,run):
    """A repeat replaces a capped run by rule, never by the better route cost."""
    limits=plan
    path=folder/'runs'/f"{run['run_id']}.json"
    manifest_path=folder/'full_budget_repeats.json'
    if manifest_path.exists():
        manifest=read_json(manifest_path)
        if run['run_id'] in manifest['selected_run_ids']:
            limits=read_json(folder/manifest['plan_file'])
            assert limits['source_sha256']==plan['source_sha256']
            assert limits['scenario_sha256']==plan['scenario_sha256']
            assert limits['seconds']==plan['seconds']
            assert limits['runs'][run['index']]==run
            path=folder/manifest['folder']/'runs'/path.name
    record=read_json(path)
    assert record['run']==run and record['source_sha256']==plan['source_sha256']
    return record,limits,path
