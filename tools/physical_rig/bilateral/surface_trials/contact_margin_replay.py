"""Read-only margin detector replay, including an independent observer."""
import argparse
import ast
import dataclasses
import json
from pathlib import Path

import contact_motion_replay as harness
import contact_release_witness as base
from contact_release_trigger import Observation, MovingUnloadTrigger
from contact_release_margin import MarginUnloadTrigger, derive_witness, margin_packets
from large_release_measure import checked_json, ref


def main():
    p=argparse.ArgumentParser();p.add_argument('binary',type=Path);p.add_argument('output',type=Path)
    p.add_argument('reviews',nargs='+',type=Path);a=p.parse_args()
    # The subprocess harness is unchanged; substitute only its reference
    # detector in this isolated analysis process, never a motor process.
    harness.MovingUnloadTrigger=MarginUnloadTrigger
    Witness,_=derive_witness(base)
    cases=[]
    for path in a.reviews:
        review=checked_json(ref(path));previous=checked_json(review['actual'])
        assert ref(review['feedback']['path'])==review['feedback']
        records=sorted(map(json.loads,Path(review['feedback']['path']).open()),key=lambda r:r['host_time'])
        observations=[Observation(r['axis'],r['feedback_count'],r['receive_time'],r['host_time'],
            r['position'],r['absolute_position_valid'],r['target_active']) for r in records]
        compared=harness.compare(a.binary,previous['start'],review['face'],observations)
        event=compared['first_event'];proofs=[]
        if event is not None:
            for delay in (0.,.001,.003):
                witness=Witness(previous['start'],review['face'])
                proof=None
                for observation in observations:
                    own=dataclasses.replace(observation,arrival_time=observation.arrival_time+delay)
                    if own.arrival_time>event['host_time']+.004:break
                    witness.observe(own)
                    if own.arrival_time>=event['host_time']:
                        proof=witness.verify(event,own.arrival_time)
                        if proof is not None:break
                assert proof is not None
                for axis,pair in proof['motion_margin'].items():
                    for zero in (event['host_time'],event['host_time']+.001,event['host_time']+.004):
                        assert zero-.020 < pair['first_receive_time'] < pair['last_receive_time'] < zero
                proofs.append(dict(artificial_delay=delay,proof=proof))
            assert event['host_time']>=review['recorder_causal_scan']['clusters'][0]['first']['host_time']
        cases.append(dict(review=ref(path),feedback=review['feedback'],first_event=event,
            old_first=review['recorder_causal_scan']['clusters'][0]['first'],independent_proofs=proofs))
    synthetic=[dict(name=name,**harness.compare(a.binary,0.,face,rows)) for name,face,rows in harness.synthetic()]
    with a.output.open('x') as f:json.dump(dict(historical=cases,synthetic=synthetic,
        binary=ref(a.binary),script=ref(__file__),margin=ref(Path(__file__).with_name('contact_release_margin.py')),
        hardware_admission=False,scope='Artificial independent delay only. Interior signed pair stays in prezero20ms; future net movement still requires actual audit.'),f,indent=2,allow_nan=False)
    print([(r['review']['path'].split('/')[-2],None if r['first_event'] is None else r['first_event']['relative_time']) for r in cases])


if __name__=='__main__':main()
