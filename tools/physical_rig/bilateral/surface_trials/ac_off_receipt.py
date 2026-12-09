"""Bind the terminal producer receipt without waiting for artifact finalization."""
import math


def validate_receipt(row,source,sent,acquired,now):
    if not isinstance(row,dict) or row.get('type')!='OFF_RECEIVED' or row.get('client_id')!=source:
        raise ValueError('A terminal OFF receipt identity differs')
    values=(sent,acquired,now,row.get('release_trigger'),row.get('release_received'))
    if any(type(x)not in(int,float) or not math.isfinite(x)for x in values):
        raise ValueError('A terminal OFF receipt clock invalid')
    received=row['release_received']
    if row['release_trigger']!=acquired or not acquired<=sent<=received<=now or now-acquired>=.020:
        raise ValueError('A terminal OFF receipt not bound within20ms')
    return received
