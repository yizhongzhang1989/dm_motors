"""Check real ROS serialization and saved snapshots across mutable reuse."""
import json
from pathlib import Path
import sys
import time
import statistics
from builtin_interfaces.msg import Time
from dm_motor_interfaces.msg import MotorSetpoint, MotorTarget
from rclpy.serialization import serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from onset_messages import PairedMessages
from onset_policy import Policy


def main():
    binary,digest,output=sys.argv[1:]
    frames=0;cached_times=[];new_times=[]
    for direction in(-1,1):
        for reserve in(False,True):
            messages=PairedMessages('session287-AC-onset',MotorSetpoint,MotorTarget)
            identities=tuple(id(v)for _,v in messages.pair)
            saved=None
            with Policy(binary,digest,0.,None,direction,axis=1,sensor='output81_motion')as policy:
                for tick in range(1793):
                    if reserve and tick==1371:policy.brake_for_travel_reserve()
                    point=policy.at(tick)
                    if point.phase==3:break
                    stamp=Time(sec=1,nanosec=tick*2000000)
                    start=time.perf_counter_ns();pair=messages.prepare(point,tick+1,stamp)
                    cached_times.append(time.perf_counter_ns()-start)
                    assert tuple(id(v)for _,v in pair)==identities
                    if saved is not None:
                        assert saved[0]['sequence']==tick and saved[0]['header']['stamp']['nanosec']==(tick-1)*2000000
                    saved=[]
                    for axis,message in pair:
                        start=time.perf_counter_ns()
                        expected=MotorSetpoint(client_id='session287-AC-onset',request_id=tick+1,sequence=tick+1,valid_for=.03,target=MotorTarget(**point.parameters(axis)))
                        expected.header.stamp=stamp;new_times.append(time.perf_counter_ns()-start)
                        assert serialize_message(message)==serialize_message(expected)
                        snapshot=message_to_ordereddict(message)
                        assert snapshot==message_to_ordereddict(expected)
                        saved.append(snapshot);frames+=1
    result=dict(passed=True,serialized_messages=frames,cached_pair_median_ns=statistics.median(cached_times),fresh_single_message_median_ns=statistics.median(new_times),
                scope='Exact ROS CDR and dictionary snapshots for both directions, timer brake and odd-tick reserve brake; ordinary-process timing is descriptive, not a real-time guarantee.',hardware_io=False)
    with Path(output).open('x')as f:json.dump(result,f,indent=2)
    print(result)


if __name__=='__main__':main()
