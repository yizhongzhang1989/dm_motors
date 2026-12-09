#include "driven_transmission.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
using namespace driven_transmission;
namespace {
void need(bool ok,const char* message){if(!ok)throw std::invalid_argument(message);}
std::vector<double> numbers(const std::string& row,size_t count){
 std::vector<double> out;std::istringstream stream(row);std::string cell;
 while(std::getline(stream,cell,',')){size_t used=0;double x=std::stod(cell,&used);need(used==cell.size()&&std::isfinite(x),"Invalid finite numeric CSV cell");out.push_back(x);}
 need(out.size()==count,"Wrong numeric CSV field count");return out;
}
struct Accumulator {double squared=0,peak_error=0,peak_v=0,peak_t=0,work=0,loss=0,numerical=0,residual=0;size_t count=0;bool failed=false;double failure_time=-1;};
}
int main(int argc,char**argv){try{
 need(argc==5,"Require parameterCSV inputCSV traceCSV 32000|64000");
 const std::string rate=argv[4];need(rate=="32000"||rate=="64000","Selected integration rate required");double hz=std::stoi(rate);
 std::ifstream parameters(argv[1]),input(argv[2]);std::string row;
 need(bool(parameters)&&bool(std::getline(parameters,row))&&row=="id,inertia,stiffness,damping,half_gap,viscosity,coulomb,stiction,offset","Exact parameter header required");
 std::vector<int> ids;std::vector<Parameters> pars;
 while(std::getline(parameters,row)){auto v=numbers(row,9);need(v[0]>=0&&v[0]==int(v[0]),"Nonnegative integer case ID required");for(int id:ids)need(id!=int(v[0]),"Duplicate case ID");ids.push_back(int(v[0]));pars.push_back({v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]});pars.back().validate();}
 need(!pars.empty()&&pars.size()<=108,"One to108 selected cases required");
 need(bool(input)&&bool(std::getline(input,row))&&row=="time,motor,output,score","Exact boundary header required");
 std::vector<std::vector<double>> samples;
 while(std::getline(input,row)){auto v=numbers(row,4);need(v[0]>=0&&(v[3]==0||v[3]==1),"Invalid boundary row");if(!samples.empty())need(v[0]>samples.back()[0]&&v[0]-samples.back()[0]<.02,"Boundary chronology/gap invalid");samples.push_back(v);}
 need(samples.size()>2&&samples.front()[0]==0&&samples.back()[0]<=70,"Finite<=70s boundary required");
 std::ifstream existing(argv[3]);need(!existing.good(),"Output already exists");std::ofstream out(argv[3]);need(bool(out),"Cannot open trace");
 out<<std::setprecision(17)<<"id,time,motor,output,measured_output,score,velocity,transmission_torque,storage\n";
 std::vector<OutputLoad> loads;std::vector<Accumulator> acc(pars.size());std::vector<double> initial;
 for(size_t j=0;j<pars.size();++j){loads.emplace_back(pars[j],samples[0][1],samples[0][2]);initial.push_back(loads.back().storage());out<<ids[j]<<",0,"<<samples[0][1]<<','<<samples[0][2]<<','<<samples[0][2]<<",0,0,0,"<<initial.back()<<'\n';}
 std::vector<Step> last(pars.size());size_t steps=0;
 for(size_t i=1;i<samples.size();++i){const auto&a=samples[i-1];const auto&b=samples[i];int sub=static_cast<int>(std::ceil((b[0]-a[0])*hz));double dt=(b[0]-a[0])/sub;
  for(int k=1;k<=sub;++k){double motor=a[1]+(b[1]-a[1])*double(k)/sub;
   for(size_t j=0;j<loads.size();++j){auto&v=acc[j];if(v.failed)continue;auto s=loads[j].step(motor,dt);v.peak_v=std::max(v.peak_v,std::abs(s.v));v.peak_t=std::max(v.peak_t,std::abs(s.transmission_torque));v.work+=s.boundary_work;v.loss+=s.friction_loss+s.damping_loss;v.numerical+=s.numerical_loss;v.residual=std::max(v.residual,std::abs(s.energy_residual));last[j]=s;if(!(std::abs(s.q-motor)<.3&&v.peak_v<2.&&v.peak_t<5.)){v.failed=true;v.failure_time=a[0]+dt*k;}}
   ++steps;
  }
  if(b[3]==1||i+1==samples.size())for(size_t j=0;j<loads.size();++j){const auto&s=last[j];auto&v=acc[j];if(v.failed)continue;if(b[3]==1){double e=s.q-b[2];v.squared+=e*e;v.peak_error=std::max(v.peak_error,std::abs(e));++v.count;}out<<ids[j]<<','<<b[0]<<','<<b[1]<<','<<s.q<<','<<b[2]<<','<<b[3]<<','<<s.v<<','<<s.transmission_torque<<','<<s.storage<<'\n';}
 }
 std::cout<<std::setprecision(17)<<"{\"complete\":true,\"boundary_steps\":"<<steps<<",\"cases\":[";
 for(size_t j=0;j<loads.size();++j){auto&v=acc[j];need(v.failed||v.count>1,"Insufficient scoring observations");double balance=last[j].storage-initial[j]-v.work+v.loss+v.numerical;need(std::abs(balance)<1e-8,"Cumulative energy balance failed");if(j)std::cout<<',';std::cout<<"{\"id\":"<<ids[j]<<",\"completed\":"<<(v.failed?"false":"true")<<",\"failure_time\":"<<v.failure_time<<",\"samples\":"<<v.count<<",\"RMS_error_rad\":"<<(v.count?std::to_string(std::sqrt(v.squared/v.count)):"null")<<",\"peak_error_rad\":"<<v.peak_error<<",\"peak_velocity\":"<<v.peak_v<<",\"peak_transmission_torque\":"<<v.peak_t<<",\"boundary_work\":"<<v.work<<",\"physical_dissipation\":"<<v.loss<<",\"numerical_dissipation\":"<<v.numerical<<",\"energy_balance_error\":"<<balance<<"}";}
 std::cout<<"],\"scope\":\"prescribed observed rotor boundary only; no rotor/actuator/closed-loop prediction or hardware admission\"}\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
