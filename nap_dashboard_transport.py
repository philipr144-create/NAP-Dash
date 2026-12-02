"""Lossless display transport helpers. No vehicle interfaces or recording changes."""
import gzip
import json
import zlib

MODULE_COLUMNS = ('voltage_coverage', 'voltage_status', 'voltage_observed_at_oldest',
                  'voltage_observed_at_newest', 'series_voltage_v', 'min_brick_mv',
                  'max_brick_mv', 'brick_spread_mv', 'weakest_voltage_brick_index')


def compact_battery(state, modules, cac):
    return {**{k: state.get(k, {}) for k in ('car', 'drive', 'control_modes', 'lead1', 'settings', 'health', 'engagement', 'navigation')},
            'ts': state.get('ts'), 'bms': state.get('bms', {}), 'cac_live': cac or None,
            'module_voltage': {'columns': MODULE_COLUMNS,
                              'rows': [[m.get(k) for k in MODULE_COLUMNS] for m in modules]}}


def accepts_gzip(value):
    for part in (value or '').lower().split(','):
        bits = [x.strip() for x in part.split(';')]
        if bits[0] != 'gzip':
            continue
        try:
            return all(float(x[2:]) > 0 for x in bits[1:] if x.startswith('q='))
        except ValueError:
            return False
    return False


def compressed_body(body, accept_encoding):
    if len(body) < 1024 or not accepts_gzip(accept_encoding):
        return body, False
    packed = gzip.compress(body, compresslevel=3, mtime=0)
    return (packed, True) if len(packed) < len(body) else (body, False)


class GzipEvents:
    """Flush each event immediately, retaining compression across frames."""
    def __init__(self):
        self.compressor = zlib.compressobj(3, zlib.DEFLATED, 31)

    def encode(self, body):
        return self.compressor.compress(body) + self.compressor.flush(zlib.Z_SYNC_FLUSH)
