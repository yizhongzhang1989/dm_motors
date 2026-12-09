// Deterministic original event replay. No ROS, device access or plant model.
#include "feedback_pose_preparation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
namespace p=surface_research::feedback_pose;
int main(int argc,char** argv) {
  try {
    if(argc!=3)throw std::runtime_error("Expected event input and new result CSV");
    std::ifstream in(argv[1]);std::ofstream out(argv[2]);
    if(!in||!out)throw std::runtime_error("Replay files unavailable");
    out<<std::setprecision(17)<<"event,time,phase,position,kp,kd,bound,limited,residual,done\n";
    p::Observation observations;std::unique_ptr<p::Controller> control;size_t event=0,published=0;std::string line;
    while(std::getline(in,line)) {
      ++event;std::istringstream row(line);std::string kind;row>>kind;
      if(kind=="A"||kind=="C") {
        p::Sample s;if(!(row>>s.ns>>s.code>>s.velocity>>s.status>>s.mos>>s.rotor))throw std::runtime_error("Malformed feedback event");
        (kind=="A"?observations.a:observations.c).observe(s);
      } else if(kind=="GO") {
        double go,now,a,c,reference;if(control||!(row>>go>>now>>a>>c>>reference))throw std::runtime_error("Malformed/repeated GO");
        control=std::make_unique<p::Controller>(go,a,c,observations,reference,now);
      } else if(kind=="PUBLISH"||kind=="DEFER"||kind=="WITHDRAW") {
        double now;if(!control||!(row>>now))throw std::runtime_error("Missing GO or event time");
        const auto proposal=control->propose(now,observations);
        if(kind=="PUBLISH"&&proposal.done)throw std::runtime_error("Effort after completion");
        if(kind=="WITHDRAW"&&!proposal.done)throw std::runtime_error("Premature successful withdrawal");
        if(kind!="DEFER")control->commit(proposal);
        published+=kind=="PUBLISH";
        out<<event<<','<<now<<','<<int(proposal.next.phase)<<','<<proposal.position<<','<<proposal.kp<<','<<proposal.kd<<','<<proposal.bound<<','<<proposal.limited<<','<<proposal.next.residual<<','<<proposal.done<<'\n';
      } else throw std::runtime_error("Unknown replay event");
      std::string extra;if(row>>extra)throw std::runtime_error("Extra event fields");
    }
    if(!in.eof()||!event||!control)throw std::runtime_error("Incomplete replay input");
    std::cout<<"{\"events\":"<<event<<",\"published\":"<<published<<",\"complete\":"<<(control->state().phase==p::Phase::Done?"true":"false")<<",\"hardware_admission\":false}\n";
    return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 2;}
}
