#include "withdrawal_progress_journal.hpp"
#include <limits>
using G=surface_research::WithdrawalProgressGovernor;
using Reader=surface_research::WithdrawalJournalReader;
namespace {thread_local std::string error;}
extern "C" {
const char* wp_error(){return error.c_str();}
void* wp_create(int anchor,double clearance,std::uint64_t epoch,double go){try{return new G(anchor,clearance,epoch,go);}catch(const std::exception& e){error=e.what();return nullptr;}}
void wp_destroy(void* p){delete static_cast<G*>(p);}
int wp_preview(void* p,int index,double now,std::uint64_t epoch,std::uint64_t ns,const unsigned char* raw,double* out){
  try {G::Input in;in.index=index;in.now=now;in.epoch=epoch;in.frame_ns=ns;std::memcpy(in.raw.data(),raw,8);
    const auto q=static_cast<G*>(p)->preview(in);
    const double values[]={double(q.revision),double(q.index),double(q.position_code),double(q.velocity_code),double(q.p_code),q.alpha,q.progress,q.increment,q.nominal_increment,q.position,q.velocity,q.kp,q.kd,q.bound,q.age,q.planning_bound,q.planning_age};
    std::copy(std::begin(values),std::end(values),out);return 0;
  }catch(const std::exception& e){error=e.what();return -1;}
}
int wp_commit(void* p,int index,double now,std::uint64_t epoch,std::uint64_t ns,const unsigned char* raw){
  try{G::Input in;in.index=index;in.now=now;in.epoch=epoch;in.frame_ns=ns;std::memcpy(in.raw.data(),raw,8);auto q=static_cast<G*>(p)->preview(in);static_cast<G*>(p)->commit(in,q);return 0;}
  catch(const std::exception& e){error=e.what();return -1;}
}
double wp_bound(double p,double v,double kp,double kd,double ff,double q,double w,double age){try{return surface_research::static_loading_bound(p,v,kp,kd,ff,q,w,age);}catch(const std::exception& e){error=e.what();return std::numeric_limits<double>::quiet_NaN();}}
void* wp_reader(const char* p){try{return new Reader(p);}catch(const std::exception& e){error=e.what();return nullptr;}}
void wp_reader_destroy(void* p){delete static_cast<Reader*>(p);}
int wp_read(void* p,std::uint64_t index,unsigned char* out){try{surface_research::WithdrawalReceipt row{};int n=static_cast<Reader*>(p)->read(index,row);if(n)std::memcpy(out,&row,sizeof(row));return n;}catch(const std::exception& e){error=e.what();return -1;}}
}
