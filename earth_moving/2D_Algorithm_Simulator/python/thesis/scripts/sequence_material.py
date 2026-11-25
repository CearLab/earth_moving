"""Canonical material identities and compact display-only heatmap snapshots."""
import base64
import hashlib
import json
import math
import struct
import zlib


def material_identity(items):
    state=tuple(sorted((x,y,n) for x,y,n in items if n))
    return hashlib.sha256(json.dumps(state,separators=(',',':')).encode()).hexdigest()


def heat_snapshot(size,state,env=None):
    values=[0.]*(size*size)
    if env is not None:
        for cell in env.all_cells:values[cell.x*size+cell.y]=float(cell.heat_map)
    return dict(encoding='zlib-f32-le-xy',grid_size=size,material_sha256=material_identity(state),
                data=base64.b64encode(zlib.compress(struct.pack(f'<{len(values)}f',*values))).decode('ascii'))


def heat_values(snapshot,size,material):
    if snapshot['encoding']!='zlib-f32-le-xy' or snapshot['grid_size']!=size:
        raise ValueError('Heatmap encoding or grid size does not match replay.')
    if snapshot['material_sha256']!=material_identity(material):
        raise ValueError('Heatmap does not belong to this material distribution.')
    raw=zlib.decompress(base64.b64decode(snapshot['data'],validate=True))
    if len(raw)!=4*size*size:raise ValueError('Invalid heatmap data size.')
    values=struct.unpack(f'<{size*size}f',raw)
    if any(not math.isfinite(v) or v<0 for v in values):raise ValueError('Invalid heatmap values.')
    return values
