#include "command_journal.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <new>
#include <type_traits>
static size_t allocations=0;
void* operator new(size_t n){++allocations;auto p=std::malloc(n);if(!p)throw std::bad_alloc();return p;}
void operator delete(void*p)noexcept{std::free(p);}
void operator delete(void*p,size_t)noexcept{std::free(p);}
int main(int argc,char**argv){
  static_assert(std::is_trivially_copyable<b_journal::Record>::value);
  b_journal::Store<> full;
  b_journal::Record r;r.axis=2;
  const size_t before=allocations;
  for(size_t i=0;i<b_journal::capacity-1;++i){r.sequence=i+1;full.require_target_room();full.append(r);}
  assert(allocations==before);
  bool rejected=false;try{full.require_target_room();}catch(const std::runtime_error&){rejected=true;}
  assert(rejected);r.neutral=true;full.append(r);assert(full.size()==b_journal::capacity);
  assert(full.at(full.size()-1).neutral);
  assert(b_journal::capacity>501+15001+1);
  if(argc==1)return 0;
  assert(argc==2);std::ifstream input(argv[1]);assert(input);std::string source;
  while(input>>std::quoted(source)){
    b_journal::Record x;
    input>>x.axis>>x.sequence>>x.request_id>>x.operation>>x.elapsed>>x.arm_elapsed>>x.sample_elapsed
      >>x.before>>x.after>>x.stamp_sec>>x.stamp_nanosec
      >>x.target.position>>x.target.velocity>>x.target.kp>>x.target.kd>>x.target.torque
      >>x.governor_ticks>>x.accumulator>>x.force_code>>x.feedback_ns>>x.velocity>>x.age>>x.neutral>>x.preparing;
    assert(input);b_journal::serialize(std::cout,x,'"'+source+'"');
  }
}
