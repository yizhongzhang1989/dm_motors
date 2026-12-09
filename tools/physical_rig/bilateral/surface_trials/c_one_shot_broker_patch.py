"""Frozen-source staging for the private C single-pulse cutoff prototype.

Domain209 + virtual backend + empty port are mandatory. Never use as a real
hardware build. The timer is serviced by the broker executor, not hardware.
Default off, one high code2043/2052, then registered C FD and permanent fence.
The physical delay/zero-friction matrix has failures: no hardware admission.
See docs/bilateral-one-shot-cutoff-20261125.md.
"""
import hashlib

SOURCE_HASHES = {'include/can_bus/router.hpp': '398111186ef670a50b046555f1eb7cf4a1a77ad373e058064f42ebda33ea03ca',
 'include/can_bus/send_completion.hpp': '7b8f9771acc6f3af1d724ac8e5daa939b904d1032807d29ad09a655d4d420b93',
 'src/bus_node.cpp': '88c03479a00d90ccdd09e1f96e84bd9f08f57a2eae5276bd4529fb18c93ad2ee',
 'src/router.cpp': '662b78f20cd5525f01395333285ef40182d7693bb62b6df781dc45054c9677a1'}

OUTPUT_HASHES = {'include/can_bus/router.hpp': 'f5001cb96fe5a5a1561404dea7dc13135ab37dd4601f3768d320c92c5ec3979f',
 'include/can_bus/send_completion.hpp': '6206046e384128bafe6b994e59f20fe45897b4b6cc302cea7ba5968c12118adf',
 'src/bus_node.cpp': '212d838ba9fc56fac321c9d42d0b0e74b0e24b2af1ce2e1e524113c73bcbf3bd',
 'src/router.cpp': '80a6aaf2c1418c87d7e2b984a5fa08025f84bc70f9a108892d234dc0dd1315b3'}

CHANGES = [{'file': 'include/can_bus/router.hpp',
  'before': 'Shutdown=2',
  'after': 'Shutdown=2,PulseCutoff=3'},
 {'file': 'include/can_bus/router.hpp',
  'before': '  void shutdown();',
  'after': '  void shutdown();\n  void pulse_cutoff(const std::string& token, uint32_t axis);'},
 {'file': 'include/can_bus/send_completion.hpp',
  'before': 'd.origin!=DispatchOrigin::Shutdown))',
  'after': 'd.origin!=DispatchOrigin::Shutdown && d.origin!=DispatchOrigin::PulseCutoff) ||\n'
           '       (d.origin==DispatchOrigin::PulseCutoff &&\n'
           '        (d.frame.id!=3 || d.frame.length!=8 || d.priority!=1 || d.active ||\n'
           '         d.frame.data!=std::array<uint8_t,64>{255,255,255,255,255,255,255,253})))'},
 {'file': 'src/router.cpp',
  'before': 'void Router::withdraw() {',
  'after': 'void Router::pulse_cutoff(const std::string& token, uint32_t axis)\n'
           '{\n'
           '  if(axis!=3)throw std::invalid_argument("Private cutoff only supports C");\n'
           '  auto found=clients.find(token);\n'
           '  if(found==clients.end())throw std::invalid_argument("Cutoff owner missing");\n'
           '  auto& c=found->second;\n'
           '  const auto stop=std::find_if(c.stops.begin(),c.stops.end(),[&](const Frame& '
           'f){return f.id==axis && dm_disable(f);});\n'
           '  if(stop==c.stops.end())throw std::invalid_argument("Exact registered C STOP '
           'required");\n'
           '  // Preserve authenticated feedback/read routes. Remove pending control frames,\n'
           "  // while the node's one-shot fence rejects every subsequent C control target.\n"
           '  for(auto it=c.pending.begin();it!=c.pending.end();) {\n'
           '    if(it->frame.id==axis && '
           '!dm_disable(it->frame)){it=c.pending.erase(it);++rejected;}\n'
           '    else ++it;\n'
           '  }\n'
           '  emergency_.push_back(generated(c,*stop,DispatchOrigin::PulseCutoff));\n'
           '  c.activity_requires_stop=true;c.stop_dispatched_steady=0;\n'
           '}\n'
           'void Router::withdraw() {'},
 {'file': 'src/bus_node.cpp',
  'before': '  uint64_t rx_{0}, tx_{0};',
  'after': '  uint64_t rx_{0}, tx_{0};\n'
           '  bool '
           'pulse_mode_{false},pulse_enabled_{false},pulse_started_{false},pulse_closed_{false};\n'
           '  uint64_t pulse_deadline_{0};\n'
           '  std::string pulse_owner_;\n'
           '  static bool pulse_special(const can_bus::Frame& f,uint8_t opcode) {\n'
           '    return f.id==3 && f.length==8 && f.data[7]==opcode &&\n'
           '      std::all_of(f.data.begin(),f.data.begin()+7,[](uint8_t v){return v==255;});\n'
           '  }\n'
           '  bool pulse_reject(const can_bus::Frame& f) const {\n'
           '    return pulse_mode_ && f.id==3 && !pulse_special(f,0xfd) &&\n'
           '      (pulse_started_ || pulse_closed_ || (pulse_enabled_ && pulse_special(f,0xfc)));\n'
           '  }\n'
           '  void validate_pulse(const can_bus::Dispatch& d) {\n'
           '    if(!pulse_mode_ || d.frame.id!=3 || pulse_special(d.frame,0xfc) || '
           'pulse_special(d.frame,0xfd))return;\n'
           '    const auto& f=d.frame;const std::array<uint8_t,6> prefix{127,255,127,240,0,0};\n'
           '    if(f.length!=8 || !std::equal(prefix.begin(),prefix.end(),f.data.begin()) || '
           '(f.data[6]&0xf0))\n'
           '      throw can_bus::FfGuardFault("Private C pulse requires P0/D0 and exact fixed '
           'codec");\n'
           '    const int signed_code=2*int(((f.data[6]&15)<<8)|f.data[7])-4095;\n'
           '    if(std::abs(signed_code)!=1 && std::abs(signed_code)!=9)\n'
           '      throw can_bus::FfGuardFault("Private pulse code outside neutral or exact bounded '
           'high pair");\n'
           '    if(!pulse_enabled_ && signed_code!=-1)throw can_bus::FfGuardFault("Neutral preload '
           'required");\n'
           '    if(std::abs(signed_code)==9) {\n'
           '      const auto& c=d.context;\n'
           '      if(pulse_started_ || pulse_closed_ || !c.origin.present || c.origin.held || '
           'c.origin.source_id!="ramp-source" ||\n'
           '         c.mapping_p!=12.5 || c.mapping_v!=50. || c.mapping_t!=10. ||\n'
           '         c.origin.valid_until_steady<=uint64_t(can_bus::steady_seconds()*1e9))\n'
           '        throw can_bus::FfGuardFault("Bound live C pulse provenance required");\n'
           '      const auto '
           'inspected=can_bus::inspect_mit_context(f,c,uint64_t(can_bus::steady_seconds()*1e9),.025,20000000);\n'
           '      if(!inspected.eligible)throw can_bus::FfGuardFault(inspected.reason);\n'
           '    }\n'
           '  }\n'
           '  void pulse_sent(const can_bus::Dispatch& d,uint64_t completed) {\n'
           '    if(!pulse_mode_ || d.frame.id!=3)return;\n'
           '    if(pulse_special(d.frame,0xfc)){pulse_enabled_=true;return;}\n'
           '    if(pulse_special(d.frame,0xfd)){if(pulse_enabled_)pulse_closed_=true;return;}\n'
           '    const int signed_code=2*int(((d.frame.data[6]&15)<<8)|d.frame.data[7])-4095;\n'
           '    '
           'if(std::abs(signed_code)==9){pulse_started_=true;pulse_owner_=d.token;pulse_deadline_=completed+1000000;}\n'
           '  }\n'
           '  void service_pulse() {\n'
           '    if(pulse_mode_ && pulse_started_ && !pulse_closed_ && '
           'uint64_t(can_bus::steady_seconds()*1e9)>=pulse_deadline_) {\n'
           '      pulse_closed_=true;router_.pulse_cutoff(pulse_owner_,3);\n'
           '    }\n'
           '  }'},
 {'file': 'src/bus_node.cpp',
  'before': '    Wire observed;\n    const auto outcome=',
  'after': '    validate_pulse(selected);\n    Wire observed;\n    const auto outcome='},
 {'file': 'src/bus_node.cpp',
  'before': '    const auto& completion=outcome.completion;\n    ++tx_;',
  'after': '    const auto& completion=outcome.completion;\n'
           '    pulse_sent(selected,completion.completed_steady);\n'
           '    ++tx_;'},
 {'file': 'src/bus_node.cpp',
  'before': '  void drain_transmit()\n  {',
  'after': '  void drain_transmit()\n  {\n    service_pulse();'},
 {'file': 'src/bus_node.cpp',
  'before': '    const char * domain = std::getenv("ROS_DOMAIN_ID");',
  'after': '    const char * domain = std::getenv("ROS_DOMAIN_ID");\n'
           '    if(!domain || std::string(domain)!="209")throw std::invalid_argument("Private '
           'pulse broker requires domain209");'},
 {'file': 'src/bus_node.cpp',
  'before': '    port_ = port;',
  'after': '    port_ = port;\n'
           '    pulse_mode_=declare_parameter<bool>("private_C_pulse_cutoff",false,startup);\n'
           '    if(backend_!="virtual" || !port_.empty())throw std::invalid_argument("Private '
           'pulse broker requires virtual backend and empty port");'},
 {'file': 'src/bus_node.cpp',
  'before': '          const auto f = decode(m->frame);',
  'after': '          const auto f = decode(m->frame);\n'
           '          if(pulse_reject(f)){++router_.rejected;return;} // Expected fence; preserve '
           'healthy read/feedback routes.'}]

def stage(sources):
    """Return patched copies only; never edits files or launches a process."""
    result = dict(sources)
    for name, digest in SOURCE_HASHES.items():
        assert hashlib.sha256(result[name].encode()).hexdigest() == digest, name
    for change in CHANGES:
        name = change['file']
        assert result[name].count(change['before']) == 1, name
        result[name] = result[name].replace(change['before'], change['after'])
    for name, digest in OUTPUT_HASHES.items():
        assert hashlib.sha256(result[name].encode()).hexdigest() == digest, name
    return result
