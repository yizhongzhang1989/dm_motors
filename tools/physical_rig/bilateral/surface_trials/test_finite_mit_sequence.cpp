#include "finite_mit_sequence.hpp"
#include <functional>
#include <iostream>
using dm_motor::FiniteMitSequence;
void check(bool b){if(!b)throw std::runtime_error("test failed");}
void reject(std::function<void()> f){bool b=false;try{f();}catch(const std::exception&){b=true;}check(b);}
int main(){FiniteMitSequence s;
 reject([&]{s.configure({});});reject([&]{s.configure(std::vector<std::pair<int,int>>(3001,{491,2049}));});
 for(auto p:std::vector<std::pair<int,int>>{{163,2048},{492,2049},{491,2050},{164,1900}})reject([&]{s.configure({p});});
 s.configure({{491,2049},{475,2044},{164,2048}});s.arm();
 check(s.next(1)==std::make_pair(491,2049));check(s.next(1.002)==std::make_pair(475,2044));
 check(s.next(1.004)==std::make_pair(164,2048));check(s.complete());reject([&]{s.next(1.006);});
 s.arm();s.next(2);reject([&]{s.next(2);});
 s.arm();s.next(3);reject([&]{s.next(3.006);});
 s.arm();s.next(4);reject([&]{s.next(std::numeric_limits<double>::quiet_NaN());});
 std::cout<<"{\"passed\":true,\"finite_sequence_scenarios\":11}\n";
}
