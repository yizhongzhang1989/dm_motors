#include "finite_loading_publish_window.hpp"
#include <iostream>
#include <limits>
using Window=surface_research::FiniteLoadingPublishWindow;
void require(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
int main(){try {
  // Actual AB423 regression: old before-only guard accepted the call.
  const double start=3679182.091087554,before=3679208.091049546,after=3679208.091093595;
  require(before<start+26. && after>=start+26.,"actual crossing fixture");
  require(!Window::may_begin(start,before),"actual late call must be withheld");
  require(!Window::completed_in_time(start,before,after),"actual late return must fail");
  for(double origin:{0.,start}) {
    const double end=origin+26.;
    require(Window::may_begin(origin,origin),"start target allowed");
    require(Window::may_begin(origin,end-.002),"nominal final500Hz tick allowed");
    require(!Window::may_begin(origin,end-.001),"reserve begins at1ms");
    require(!Window::may_begin(origin,end),"endpoint target forbidden");
    require(Window::completed_in_time(origin,end-.002,end-.0015),"timely completion");
    require(!Window::completed_in_time(origin,end-.002,end+.001),"preemption may exceed reserve and must fail");
    require(!Window::completed_in_time(origin,end-.002,end),"strict final inequality");
    require(!Window::completed_in_time(origin,end-.001,end-.002),"reversed clocks rejected");
  }
  bool bad=false;try{Window::may_begin(1.,.9);}catch(const std::invalid_argument&){bad=true;}
  require(bad,"before-start clock rejected");
  require(!Window::completed_in_time(0.,1.,std::numeric_limits<double>::infinity()),"nonfinite return rejected");
  std::cout<<"PASS actual AB423 crossing, unchanged nominal final tick, reserve and completion clocks\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
