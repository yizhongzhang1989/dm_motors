// Finite, subscription-only complete-message witness. No motor control APIs.
#include "completion_messages_json.hpp"
#include "native_completion_freshness.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_set.hpp>
#include <openssl/evp.h>
#include <ext/stdio_filebuf.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>
#include <unistd.h>
namespace {
using U=uint64_t;using Completion=can_bus::msg::TxCompletion;using Status=can_bus::msg::Status;
using witness_json::write;using witness_json::Object;
constexpr U FRESH=20000000,STATUS=2000000000,HOLD=250000000,STARTUP=8000000000;
U ns(){timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t))throw std::runtime_error("host clock");return U(t.tv_sec)*1000000000+t.tv_nsec;}
U cpu(){timespec t{};if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t))throw std::runtime_error("thread clock");return U(t.tv_sec)*1000000000+t.tv_nsec;}
double seconds(U t){return double(t)/1e9;}
void require(bool yes,const char* why){if(!yes)throw std::runtime_error(why);}
template<class T>void append(std::deque<T>& q,T row,size_t cap){if(q.size()==cap)q.pop_front();q.push_back(std::move(row));}
template<class T>void array(std::ostream& s,const T& rows){s<<'[';bool comma=false;for(const auto& r:rows){if(comma)s<<',';comma=true;write(s,r);}s<<']';}
class File {
 std::vector<char> memory;std::unique_ptr<__gnu_cxx::stdio_filebuf<char>> buf;
public:
 std::unique_ptr<std::ostream> stream;
 explicit File(const std::filesystem::path& p):memory(1024*1024){
  int fd=open(p.c_str(),O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC,0600);require(fd>=0,"exclusive output open failed");
  buf=std::make_unique<__gnu_cxx::stdio_filebuf<char>>(fd,std::ios::out,memory.size());
  stream=std::make_unique<std::ostream>(buf.get());stream->exceptions(std::ios::failbit|std::ios::badbit);
 }
 void close(){stream->flush();stream.reset();require(buf->close()!=nullptr,"output close failed");}
};
std::string sha(const std::filesystem::path& p){
 auto* ctx=EVP_MD_CTX_new();require(ctx,"digest allocation");EVP_DigestInit_ex(ctx,EVP_sha256(),nullptr);
 std::ifstream f(p,std::ios::binary);require(bool(f),"digest input");std::array<char,65536>b;
 while(f){f.read(b.data(),b.size());EVP_DigestUpdate(ctx,b.data(),f.gcount());}
 require(f.eof(),"digest read");unsigned char md[EVP_MAX_MD_SIZE];unsigned n=0;EVP_DigestFinal_ex(ctx,md,&n);EVP_MD_CTX_free(ctx);
 std::ostringstream s;for(unsigned i=0;i<n;++i)s<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(md[i]);return s.str();
}
struct Poll{U at,count;std::optional<U> last,status;};
void poll_array(std::ostream& s,const std::deque<Poll>& q){s<<'[';bool comma=false;for(auto r:q){if(comma)s<<',';comma=true;s<<'[';write(s,r.at);s<<',';write(s,r.count);s<<',';write(s,r.last);s<<',';write(s,r.status);s<<']';}s<<']';}
struct Window {
 U boot,polls=0,resets=0,maxgap=0,lastcount=0;std::optional<U> lastpoll,stable,ready;
 explicit Window(U stamp):boot(stamp){}
 bool observe(Poll p){
  require(p.at>=boot&&(!lastpoll||p.at>=*lastpoll)&&p.count>=lastcount,"startup clocks or count");
  require((!p.last||*p.last<=p.at)&&(!p.status||*p.status<=p.at),"future startup evidence");
  if(ready)return true;
  require(p.at<boot+STARTUP,"witness READY deadline");
  U gap=lastpoll?p.at-*lastpoll:0;maxgap=std::max(maxgap,gap);lastpoll=p.at;lastcount=p.count;++polls;
  bool healthy=p.count>=30&&p.last&&p.status&&p.at-*p.last<FRESH&&p.at-*p.status<STATUS;
  if(!healthy||gap>=FRESH){if(stable)++resets;stable.reset();}
  if(healthy){if(!stable)stable=p.at;if(p.at-*stable>=HOLD)ready=p.at;}
  return ready.has_value();
 }
 void json(std::ostream& s)const{Object o(s);o.field("boot_ns",boot);o.field("required_stable_ns",HOLD);o.field("freshness_ns",FRESH);o.field("ready_deadline_ns",boot+STARTUP);o.field("stable_since_ns",stable);o.field("ready_ns",ready);o.field("last_poll_ns",lastpoll);o.field("polls",polls);o.field("resets",resets);o.field("max_poll_gap_ns",maxgap);}
};
struct Options{std::filesystem::path out;U epoch=0;double duration=60.;std::optional<double> finite;std::string bus="/can/main",source_sha,binary_sha;};
Options options(int argc,char** argv){
 Options a;for(int i=1;i<argc;i+=2){require(i+1<argc,"missing argument value");std::string k=argv[i],v=argv[i+1];size_t n=0;
  if(k=="--output")a.out=v;else if(k=="--bus")a.bus=v;else if(k=="--source-sha")a.source_sha=v;else if(k=="--binary-sha")a.binary_sha=v;
  else if(k=="--epoch"){a.epoch=std::stoull(v,&n);require(n==v.size(),"invalid epoch");}
  else if(k=="--duration"||k=="--finite-readonly"){double d=std::stod(v,&n);require(n==v.size()&&std::isfinite(d),"invalid duration");if(k=="--duration")a.duration=d;else a.finite=d;}
  else throw std::runtime_error("unknown argument");
 }
 require(a.epoch&&a.duration>0&&a.duration<=60&&(!a.finite||(*a.finite>0&&*a.finite<=5)),"finite witness arguments");
 require(std::filesystem::is_directory(a.out),"output directory required");require(a.source_sha.size()==64&&a.binary_sha.size()==64,"source pins required");
 std::string domain=getenv("ROS_DOMAIN_ID")?getenv("ROS_DOMAIN_ID"):"";
 require(!getenv("LD_PRELOAD")||!getenv("LD_PRELOAD")[0],"preload forbidden");
 require((domain=="0"&&a.bus=="/can/main")||(domain=="209"&&a.bus.rfind("/session271/",0)==0),"observer domain/bus mismatch");
 return a;
}
}
int main(int argc,char**argv){
 Options a;try{a=options(argc,argv);require(sha("/proc/self/exe")==a.binary_sha,"binary pin mismatch");}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
 const auto path=a.out/"tx-completions.jsonl";std::unique_ptr<File> records;
 std::optional<U> first,last,last_dispatch,ready,finish;U count=0,typed=0,maxdelivery=0;std::string error,inputs;bool passed=false;
 completion_freshness::Diagnostics catchup;
 std::vector<std::pair<U,Status>> statuses;std::deque<std::array<U,5>> callbacks,spins;std::deque<Poll> polls;bool frozen=false;
 // The double seconds field and integer report share exactly the same rounded boot.
 double boot_seconds=seconds(ns());Window window{U(std::nearbyint(boot_seconds*1e9))};
 std::shared_ptr<rclcpp::Node> node;std::shared_ptr<rclcpp::Subscription<Completion>> ts;std::shared_ptr<rclcpp::Subscription<Status>> ss;
 try{
  rclcpp::init(0,nullptr);
  auto opt=rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
  node=std::make_shared<rclcpp::Node>("finite_completion_witness",opt);
  records=std::make_unique<File>(path);
  // As in the original, include subscription construction/discovery in the8s gate.
  boot_seconds=seconds(ns());window.boot=U(std::nearbyint(boot_seconds*1e9));
  ts=node->create_subscription<Completion>(a.bus+"/tx_completed",rclcpp::QoS(8192).reliable(),[](Completion::ConstSharedPtr){});
  ss=node->create_subscription<Status>(a.bus+"/status",rclcpp::QoS(32).reliable().transient_local(),[](Status::ConstSharedPtr){});
  rclcpp::WaitSet wait;wait.add_subscription(ts);wait.add_subscription(ss);rclcpp::MessageInfo info;Completion t;Status st;unsigned next=0;
  int flags=fcntl(STDIN_FILENO,F_GETFL);require(flags>=0&&fcntl(STDIN_FILENO,F_SETFL,flags|O_NONBLOCK)==0,"nonblocking stdin");
  auto take_completion=[&]()->bool{
   if(!ts->take(t,info))return false;U cb=ns(),cc=cpu();
     try{
      U now=ns();require(t.epoch==a.epoch,"epoch changed");
      require(!last_dispatch||t.dispatch_id==*last_dispatch+1,"completion dispatch gap/replay");
      require(t.selected_steady>0&&t.selected_steady<=t.send_started_steady&&t.send_started_steady<=t.send_completed_steady&&t.send_completed_steady<=now,"completion clocks");
      last_dispatch=t.dispatch_id;if(!first)first=t.send_completed_steady;last=t.send_completed_steady;maxdelivery=std::max(maxdelivery,now-*last);++count;typed+=t.context.present;
      {Object row(*records->stream);row.field("at",now);row.field("value",t);}*records->stream<<'\n';
     }catch(...){append(callbacks,std::array<U,5>{cb,ns(),cpu()-cc,t.dispatch_id,t.send_completed_steady},512);throw;}
     append(callbacks,std::array<U,5>{cb,ns(),cpu()-cc,t.dispatch_id,t.send_completed_steady},512);

   return true;
  };
  while(rclcpp::ok()){
   require(seconds(ns())-boot_seconds<a.duration,"fixed witness duration exceeded");
   U begin=ns(),work=cpu(),oldcount=count,oldstatus=statuses.size();bool got=false;
   for(unsigned attempt=0;attempt<2&&!got;++attempt){unsigned lane=next;next=1-next;
    if(lane==0&&take_completion()){got=true;    }else if(lane==1&&ss->take(st,info)){got=true;statuses.emplace_back(ns(),st);}
   }
   append(spins,std::array<U,5>{begin,ns(),cpu()-work,count-oldcount,statuses.size()-oldstatus},2048);
   if(!got){auto wake=wait.wait(std::chrono::microseconds(100));(void)wake;}
   if(!statuses.empty()){const auto& s=statuses.back().second;require(s.epoch==a.epoch&&s.ready&&s.error.empty()&&s.observer_dropped==0,"broker witness error");}
   U now=ns();
   if(!ready){
    Poll p{ns(),count,last,statuses.empty()?std::nullopt:std::optional<U>(statuses.back().first)};append(polls,p,8192);
    if(window.observe(p)){
     require(polls.front().at<=*window.stable,"Readiness proof capacity exceeded");frozen=true;ready=ns();
     {Object o(std::cout);o.field("type","READY");o.field("at",seconds(*ready));o.field("pid",getpid());o.field("epoch",a.epoch);o.field("count",count);o.field("source_sha256",a.source_sha);o.raw("startup_stability",[&](auto&s){window.json(s);});}std::cout<<std::endl;
    }
   }else{require(completion_freshness::check(last,ns,take_completion,catchup),"completion delivery age20ms");require(ns()-statuses.back().first<STATUS,"broker status age");}
   if(a.finite){if(ready&&now>=*ready+U(*a.finite*1e9)&&!finish)finish=now;}
   else{
    char b[128];auto n=read(STDIN_FILENO,b,sizeof(b));
    if(n<0)require(errno==EAGAIN||errno==EWOULDBLOCK,"stdin read error");
    else{
     require(n>0||finish,"supervisor EOF");if(n>0){inputs.append(b,n);require(inputs.size()<=128,"witness input bound");auto pos=inputs.find('\n');
      if(pos!=std::string::npos){require(inputs=="FINISH\n"&&!finish,"invalid witness input");inputs.clear();finish=now;}
     }
    }
   }
   if(finish&&now>=*finish+200000000){passed=true;break;}
  }
  require(passed,"Signal or ROS shutdown");
 }catch(const std::exception& e){error=std::string("RuntimeError('")+e.what()+"')";passed=false;}
 try{if(records)records->close();}catch(const std::exception&e){error=std::string("OutputError('")+e.what()+"')";passed=false;}
 ts.reset();ss.reset();node.reset();if(rclcpp::ok())rclcpp::shutdown();U closed=ns();
 try{
  File result(a.out/"RESULT.json");{
   Object o(*result.stream);o.field("passed",passed);o.field("error",error.empty()?std::optional<std::string>{}:error);o.field("source_sha256",a.source_sha);o.field("native_binary_sha256",a.binary_sha);
   o.field("boot",boot_seconds);o.field("ready",ready?std::optional<double>(seconds(*ready)):std::nullopt);o.field("finish",finish?std::optional<double>(seconds(*finish)):std::nullopt);o.field("closed",seconds(closed));o.field("epoch",a.epoch);o.field("count",count);o.field("typed_count",typed);o.field("first",first);o.field("last",last);o.field("last_dispatch",last_dispatch);o.field("max_delivery_s",seconds(maxdelivery));
   o.raw("status",[&](auto&s){s<<'[';bool comma=false;for(auto&r:statuses){if(comma)s<<',';comma=true;Object x(s);x.field("at",r.first);x.field("value",r.second);}s<<']';});
   o.raw("records",[&](auto&s){Object x(s);x.field("path",path.string());x.field("sha256",sha(path));});
   o.raw("runtime_catchup",[&](auto&s){Object x(s);x.field("attempts",catchup.attempts);x.field("records",catchup.records);x.field("recovered",catchup.recovered);x.field("max_work_ns",catchup.max_work_ns);x.field("limit_ns",completion_freshness::catchup_ns);x.field("record_limit",completion_freshness::catchup_records);});
   o.field("readonly",true);o.field("full_bilateral_qualification",false);o.field("completion_schema_sha256","69835ce38dbff4e9f679dfab9648c78f07da8aad4ff663676ca89f07f5861756");
   o.raw("startup_stability",[&](auto&s){window.json(s);});
   o.raw("startup_poll_proof",[&](auto&s){if(!frozen){s<<"null";return;}Object x(s);x.field("columns",std::vector<std::string>{"at_ns","count","last_completed_ns","status_at_ns"});x.field("capacity",8192);x.raw("rows",[&](auto&v){poll_array(v,polls);});});
   o.raw("runtime_diagnostics",[&](auto&s){Object x(s);x.field("valid",true);x.raw("fault",[](auto&v){v<<"null";});x.field("callback_columns",std::vector<std::string>{"begin_ns","end_ns","cpu_ns","dispatch_id","send_completed_ns"});x.raw("callbacks",[&](auto&v){array(v,callbacks);});x.field("spin_columns",std::vector<std::string>{"begin_ns","end_ns","cpu_ns","completions","statuses"});x.raw("spins",[&](auto&v){array(v,spins);});x.field("callback_capacity",512);x.field("spin_capacity",2048);x.field("scope","C++ direct round-robin takes and100us bounded wait. 20ms freshness retained with at most256 sequential records/2ms archival catch-up; source and control guards separate. Wall/threadCPU diagnostics include serialization; no device timing claim.");});
  }result.close();
  {Object o(std::cout);o.field("type","DONE");o.field("passed",passed);o.field("error",error.empty()?std::optional<std::string>{}:error);o.field("count",count);o.field("typed_count",typed);}std::cout<<std::endl;
 }catch(const std::exception&e){std::cerr<<"result write failed: "<<e.what()<<'\n';return 2;}
 return passed?0:1;
}
