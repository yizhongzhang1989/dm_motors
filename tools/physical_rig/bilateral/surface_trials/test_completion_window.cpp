#define main native_witness_entry_for_test
#include "completion_witness.cpp"
#undef main
// Pure tests; this main never initializes ROS or creates a node.
int main(int argc,char**argv){
 if(argc==2&&std::string(argv[1])=="json"){
  Object o(std::cout);
  o.field("floats",std::vector<double>{0.,-0.,.1,std::numeric_limits<double>::denorm_min(),std::numeric_limits<double>::min(),std::numeric_limits<double>::max(),1.0000000000000002});
  o.field("float32",std::vector<float>{0.f,-0.f,.1f,std::numeric_limits<float>::denorm_min(),std::numeric_limits<float>::max()});
  o.field("u64",std::numeric_limits<uint64_t>::max());o.field("i64",std::numeric_limits<int64_t>::min());o.field("bytes",std::vector<uint8_t>{0,127,255});
  o.field("string",std::string("quote\" slash\\ newline\n tab\t nul\0",31)+"中文");return 0;
 }
 if(argc==2&&std::string(argv[1])=="nonfinite"){
  for(double v:{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){
   try{std::ostringstream s;write(s,v);return 2;}catch(const std::runtime_error&){}
  }std::cout<<"three nonfinite values rejected\n";return 0;
 }
 U boot;if(!(std::cin>>boot))return 2;Window w(boot);U at,count;int64_t last,status;
 while(std::cin>>at>>count>>last>>status){bool accepted=true,value=false;std::string error;
  try{value=w.observe(Poll{at,count,last<0?std::nullopt:std::optional<U>(last),status<0?std::nullopt:std::optional<U>(status)});}catch(const std::exception&e){accepted=false;error=e.what();}
  {Object o(std::cout);o.field("accepted",accepted);o.field("ready",value);o.field("error",error);o.raw("report",[&](auto&s){w.json(s);});}std::cout<<'\n';
 }
 return 0;
}
