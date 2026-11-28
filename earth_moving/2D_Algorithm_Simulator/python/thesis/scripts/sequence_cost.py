"""Distance-equivalent setup fees, separate from measured rover travel."""
import math

APPROACH_EPSILON=1e-9  # Map units; a zero-length approach has no setup fee.
MODES=('push','approach','both')


def penalty_settings(config):
    raw=config.get('action_penalties',{})
    if not isinstance(raw,dict):raise ValueError('Action penalties must be a settings object')
    mode=raw.get('mode','push')
    if mode not in MODES:raise ValueError('Action penalty mode must be push, approach or both')
    settings=dict(mode=mode)
    for field in ('per_push','per_approach'):
        value=raw.get(field,0.)
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<0:
            raise ValueError('Action penalties must be finite nonnegative distances')
        settings[field]=float(value)
    return settings


def enabled_fees(config):
    s=penalty_settings(config)
    return (s['per_push'] if s['mode'] in ('push','both') else 0.,
            s['per_approach'] if s['mode'] in ('approach','both') else 0.)


def has_approach(distance):return distance>APPROACH_EPSILON


def penalty_components(approach,push_fee,approach_fee):
    return push_fee,approach_fee if has_approach(approach) else 0.


def objective_value(record,objective):
    # Old records without score fields retain their distance-only meaning.
    return record[objective+'_score'] if objective+'_score' in record else record[objective]
