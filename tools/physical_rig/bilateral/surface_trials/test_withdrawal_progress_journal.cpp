#include "withdrawal_progress_journal.hpp"
#include <filesystem>
#include <iostream>
#include <sys/wait.h>

using namespace surface_research;
namespace {
void check(bool value) {if(!value)throw std::runtime_error("journal check failed");}
template<class F> void rejects(F f) {
  bool rejected=false;try{f();}catch(const std::exception&){rejected=true;}check(rejected);
}
}
int main() {
  char pattern[]="/tmp/withdrawal-journal-XXXXXX";
  const char* dir=::mkdtemp(pattern);check(dir);
  const std::string path=std::string(dir)+"/receipts.bin";
  try {
    WithdrawalJournal writer(path,"{\"schema\":1}");
    WithdrawalJournalReader reader(path.c_str());
    WithdrawalReceipt row{};
    check(reader.read(0,row)==0);
    rejects([&]{WithdrawalJournal duplicate(path,"{}");});
    rejects([&]{reader.read(WithdrawalJournal::capacity,row);});
    rejects([&]{writer.commit(1,.2,1,1);});
    WithdrawalProgressGovernor::Input in;
    in.index=7750;in.now=100.;in.epoch=42;in.frame_ns=99999000000ULL;
    in.raw={0x13,0x80,0x00,0x7f,0xf7,0xff,25,25};
    WithdrawalProgressGovernor::Proposal p;
    p.index=7750;p.position=1.;p.kp=15.;p.kd=2.;p.age=.001;
    p.planning_age=.006;p.planning_bound=.6;
    int ready[2],release[2];check(::pipe(ready)==0&&::pipe(release)==0);
    const pid_t child=::fork();check(child>=0);
    if(child==0) {
      try {
        ::close(ready[0]);::close(release[1]);
        WithdrawalJournalReader other(path.c_str());char c='r';
        check(::write(ready[1],&c,1)==1);
        check(::read(release[0],&c,1)==1);
        WithdrawalReceipt got{};check(other.read(0,got)==1);
        check(got.sequence==91&&got.index==7750&&got.epoch==42&&got.raw[0]==0x13);
        check(got.final_at==0&&got.final_bound==0&&got.publish_after==0);
        check(::write(ready[1],&c,1)==1);
        check(::read(release[0],&c,1)==1);
        check(other.read(0,got)==2&&got.final_at==100.001&&got.final_bound==.61);
        check(got.publish_before==100.001&&got.publish_after==100.0011);
        ::_exit(0);
      }catch(...){::_exit(1);}
    }
    ::close(ready[1]);::close(release[0]);char c{};
    check(::read(ready[0],&c,1)==1);
    writer.propose(91,84.5,in,p);
    check(reader.read(0,row)==1&&writer.committed()==0);
    rejects([&]{writer.propose(92,84.5,in,p);});
    rejects([&]{writer.commit(100.001,.71,100.001,100.0011);});
    check(::write(release[1],&c,1)==1);
    check(::read(ready[0],&c,1)==1);
    writer.commit(100.001,.61,100.001,100.0011);
    check(writer.committed()==1&&reader.read(0,row)==2);
    check(::write(release[1],&c,1)==1);
    int status{};check(::waitpid(child,&status,0)==child&&WIFEXITED(status)&&WEXITSTATUS(status)==0);
    ::close(ready[0]);::close(release[1]);
    rejects([&]{writer.propose(92,84.5,in,p);});
    p.revision=1;writer.propose(92,84.5,in,p);
    check(reader.read(1,row)==1&&writer.committed()==1);
    // An abandoned proposal remains visible and cannot become committed by
    // the reader; later slots are empty and the offline verifier rejects it.
    check(reader.read(2,row)==0);
    std::filesystem::remove_all(dir);
    std::cout<<"journal process handoff, pending/committed states and rejection checks passed\n";
  }catch(...){std::filesystem::remove_all(dir);throw;}
}
