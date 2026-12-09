#pragma once
#include "withdrawal_progress_governor.hpp"
#include <atomic>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace surface_research {
struct WithdrawalReceipt {
  std::uint64_t state,sequence,index,revision,epoch,frame_ns;
  unsigned char raw[8];
  double go,preview_at,alpha,progress,increment,nominal_increment;
  double position,velocity,kp,kd,bound,age,planning_bound,planning_age;
  double final_at,final_bound,publish_before,publish_after;
};
static_assert(sizeof(WithdrawalReceipt)==200);
static_assert(offsetof(WithdrawalReceipt,final_at)==168);
class WithdrawalJournal {
 public:
  static constexpr std::size_t header_size=4096,capacity=5251;
  static constexpr std::size_t size=header_size+capacity*sizeof(WithdrawalReceipt);
  WithdrawalJournal(const std::string& path,const std::string& header) {
    if(header.size()+1>header_size)throw std::runtime_error("Withdrawal journal header too long");
    fd_=::open(path.c_str(),O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC,0600);
    if(fd_<0)throw std::runtime_error("Withdrawal journal create failed");
    if(::ftruncate(fd_,size)!=0){::close(fd_);throw std::runtime_error("Withdrawal journal allocation failed");}
    data_=static_cast<char*>(::mmap(nullptr,size,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0));
    if(data_==MAP_FAILED){data_=nullptr;::close(fd_);throw std::runtime_error("Withdrawal journal mmap failed");}
    std::memset(data_,0,size);std::memcpy(data_,header.data(),header.size());data_[header.size()]='\n';
  }
  WithdrawalJournal(const WithdrawalJournal&)=delete;
  WithdrawalJournal& operator=(const WithdrawalJournal&)=delete;
  ~WithdrawalJournal(){if(data_)::munmap(data_,size);if(fd_>=0)::close(fd_);}
  void propose(std::uint64_t sequence,double go,const WithdrawalProgressGovernor::Input& in,
               const WithdrawalProgressGovernor::Proposal& p) {
    if(pending_ || count_>=capacity || p.revision!=count_ || sequence==0)
      throw std::runtime_error("Withdrawal journal sequence/storage boundary");
    auto& r=row();if(__atomic_load_n(&r.state,__ATOMIC_ACQUIRE)!=0)
      throw std::runtime_error("Withdrawal receipt cannot be overwritten");
    r.sequence=sequence;r.index=in.index;r.revision=p.revision;r.epoch=in.epoch;r.frame_ns=in.frame_ns;
    std::memcpy(r.raw,in.raw.data(),8);r.go=go;r.preview_at=in.now;
    r.alpha=p.alpha;r.progress=p.progress;r.increment=p.increment;r.nominal_increment=p.nominal_increment;
    r.position=p.position;r.velocity=p.velocity;r.kp=p.kp;r.kd=p.kd;r.bound=p.bound;r.age=p.age;
    r.planning_bound=p.planning_bound;r.planning_age=p.planning_age;
    __atomic_store_n(&r.state,1ULL,__ATOMIC_RELEASE);pending_=true;
  }
  void commit(double final_at,double final_bound,double before,double after) {
    if(!pending_ || final_at>before || before>after || final_bound>.70)
      throw std::runtime_error("Withdrawal receipt commit boundary");
    auto& r=row();r.final_at=final_at;r.final_bound=final_bound;r.publish_before=before;r.publish_after=after;
    __atomic_store_n(&r.state,2ULL,__ATOMIC_RELEASE);pending_=false;++count_;
  }
  std::size_t committed()const{return count_;}
 private:
  WithdrawalReceipt& row(){return reinterpret_cast<WithdrawalReceipt*>(data_+header_size)[count_];}
  int fd_=-1;char* data_=nullptr;std::size_t count_=0;bool pending_=false;
};

class WithdrawalJournalReader {
 public:
  explicit WithdrawalJournalReader(const char* path) {
    fd_=::open(path,O_RDONLY|O_CLOEXEC);struct stat st{};
    if(fd_<0 || ::fstat(fd_,&st)!=0 || st.st_size!=WithdrawalJournal::size){if(fd_>=0)::close(fd_);throw std::runtime_error("Invalid journal size or path");}
    data_=static_cast<const char*>(::mmap(nullptr,WithdrawalJournal::size,PROT_READ,MAP_SHARED,fd_,0));
    if(data_==MAP_FAILED){data_=nullptr;::close(fd_);throw std::runtime_error("Journal read mmap failed");}
  }
  ~WithdrawalJournalReader(){if(data_)::munmap(const_cast<char*>(data_),WithdrawalJournal::size);if(fd_>=0)::close(fd_);}
  int read(std::size_t index,WithdrawalReceipt& out)const {
    if(index>=WithdrawalJournal::capacity)throw std::runtime_error("Receipt index out of bounds");
    const auto& r=reinterpret_cast<const WithdrawalReceipt*>(data_+WithdrawalJournal::header_size)[index];
    const auto state=__atomic_load_n(&r.state,__ATOMIC_ACQUIRE);
    if(state==0)return 0;
    if(state!=1 && state!=2)throw std::runtime_error("Invalid receipt state");
    std::memset(&out,0,sizeof(out));std::memcpy(&out,&r,state==1 ? offsetof(WithdrawalReceipt,final_at) : sizeof(out));
    if(__atomic_load_n(&r.state,__ATOMIC_ACQUIRE)!=state)return 0;
    return static_cast<int>(state);
  }
 private:
  int fd_=-1;const char* data_=nullptr;
};
} // namespace surface_research
