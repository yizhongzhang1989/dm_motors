"""Generate all-field C++ JSON overloads from the exact installed ROS schema."""
import argparse,json
from pathlib import Path
from rosidl_runtime_py.utilities import get_message
from rosidl_parser.definition import NamespacedType,AbstractSequence,Array
from can_bus.msg import TxCompletion,Status
from frozen_message_encoder import FrozenMessageEncoder

def generate(out):
    pin='69835ce38dbff4e9f679dfab9648c78f07da8aad4ff663676ca89f07f5861756'
    encoder=FrozenMessageEncoder(TxCompletion,pin)
    found={}
    def visit(cls):
        cpp=cls.__module__.split('.')[0]+'::msg::'+cls.__name__
        if cpp in found:return
        fields=cls.get_fields_and_field_types()
        assert tuple('_'+k for k in fields)==tuple(cls.__slots__)
        for slot in cls.SLOT_TYPES:
            while isinstance(slot,(AbstractSequence,Array)):slot=slot.value_type
            if isinstance(slot,NamespacedType):visit(get_message('/'.join((*slot.namespaces,slot.name))))
        found[cpp]=list(fields.items())
    visit(TxCompletion);visit(Status)
    lines=['#pragma once','#include <can_bus/msg/tx_completion.hpp>','#include <can_bus/msg/status.hpp>','#include "completion_json_writer.hpp"','#include <exception>','namespace witness_json {']
    for typ in found:lines.append(f'inline void write(std::ostream& s,const {typ}& v);')
    for typ,fields in found.items():
        lines += [f'inline void write(std::ostream& s,const {typ}& v)'+' {'," s<<'{';"]
        for i,(name,_) in enumerate(fields):
            prefix=(','if i else '')+json.dumps(name)+':'
            lines += [f' s<<{json.dumps(prefix)};write(s,v.{name});']
        lines += [" s<<'}';",'}']
    lines += ['class Object {',' std::ostream& s;bool comma=false;',' void key(const char* k){if(comma)s<<\',\';comma=true;write(s,k);s<<\':\';}','public:',' explicit Object(std::ostream& out):s(out){s<<\'{\';}',' ~Object() noexcept(false){if(std::uncaught_exceptions()==0)s<<\'}\';}',' template<class T>void field(const char* k,const T& v){key(k);write(s,v);}',' template<class F>void raw(const char* k,F fn){key(k);fn(s);}','};','}']
    with(out/'completion_messages_json.hpp').open('x')as f:f.write('\n'.join(lines)+'\n')
    with(out/'SCHEMA.json').open('x')as f:json.dump(dict(completion_schema_sha256=pin,schema=encoder.schema,cpp_fields=found),f,indent=2)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);a=p.parse_args();generate(a.output)
