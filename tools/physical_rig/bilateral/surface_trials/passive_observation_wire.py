"""Join passive A output observations to original TX/RX acquisition times.

No I/O. Each supervisor owns its own instance. Delivered typed observations
cannot qualify the initial enable fence before both raw records are joined.
"""
from collections import deque
import struct


class PassiveObservationWire:
    def __init__(self, identity, profile='j4310_v12'):
        self.identity=dict(identity)
        self.profile=profile
        self.tx={};self.rx={};self.pending={};self.joined=[]
        self.order={'tx':deque(), 'rx':deque()}

    def frame(self, kind, frame):
        data=bytes(frame['data'])
        selected=(kind=='tx' and frame['can_id']==2047 and data==bytes.fromhex('0100335100000000')
                  or kind=='rx' and frame['can_id']==self.identity['master_id']
                  and data[:4]==bytes.fromhex('01003351'))
        if not selected:return
        if frame['length']!=8 or len(data)!=8 or any(frame[k]for k in ('fd','error','extended','rtr')):
            raise ValueError('Malformed passive output raw transaction')
        stamp=frame['received_steady'];records=getattr(self,kind)
        if type(stamp)is not int or stamp<=0 or stamp in records:
            raise ValueError('Passive raw transaction clock replay')
        records[stamp]=data;order=self.order[kind];order.append(stamp)
        if len(order)>2048:records.pop(order.popleft())
        self._join()

    def observe(self,row):
        expected=dict(profile=self.profile,direction=self.identity['direction'],
                      software_offset=self.identity['software_offset'],mapping_p=self.identity['pmax'],
                      mapping_v=self.identity['vmax'],mapping_t=self.identity['tmax'])
        if any(row[k]!=v for k,v in expected.items()):
            raise ValueError('Passive output profile/mapping changed')
        key=row['rx_steady']
        if key in self.pending or any(v['rx_steady']==key for v in self.joined):
            raise ValueError('Passive output raw join replay')
        self.pending[key]=dict(row)
        self._join()

    def _join(self):
        for key,row in list(self.pending.items()):
            tx=self.tx.get(row['tx_steady']);rx=self.rx.get(row['rx_steady'])
            if tx is None or rx is None:continue
            if rx[4:]!=struct.pack('<I',row['raw_value']):
                raise ValueError('Passive output differs from raw RX bits')
            self.joined.append(dict(tx_steady=row['tx_steady'],rx_steady=key,
                                    completed_count=row['completed_count'],raw_value=row['raw_value']))
            del self.pending[key]

    def ready(self,row,now):
        return bool(row is not None and self.joined and self.joined[-1]['rx_steady']==row['rx_steady']
                    and 0<=now-row['rx_steady']*1e-9<.020)

    def tick(self,now):
        if any(now-row['completed_steady']*1e-9>=.020 for row in self.pending.values()):
            raise ValueError('Passive output raw TX/RX join20ms missing')

    def report(self):
        return dict(joined=len(self.joined),pending=len(self.pending),transactions=list(self.joined),
                    scope='Original host TX/RX times and RX bits; not device sampling time or torque calibration')
