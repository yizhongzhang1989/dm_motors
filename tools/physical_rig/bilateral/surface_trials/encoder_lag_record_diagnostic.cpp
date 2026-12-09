// Recorded-input helper evaluation only: no motor, allocator or plant model.
#include "encoder_lag_assist.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

int main(int argc,char **argv) {
  if(argc!=3) return 2;
  std::ifstream input(argv[1]);
  std::ofstream output(argv[2],std::ios::out|std::ios::trunc);
  if(!input || !output) return 3;
  output<<std::setprecision(17);
  surface_research::EncoderLagAssist helper;
  std::string line;
  std::size_t count=0;
  while(std::getline(input,line)) {
    std::istringstream row(line);
    double t,a,difference;int direction;std::string extra;
    if(!(row>>t>>a>>difference>>direction) || (row>>extra)) return 4;
    const auto value=helper.update(t,a,difference,direction);
    output<<t<<' '<<value[0]<<' '<<value[1]<<' '<<helper.permission()
      <<' '<<helper.washed_difference()<<' '<<helper.events()<<'\n';
    ++count;
  }
  output.close();
  if(!input.eof() || !output || !count) return 5;
  std::cout<<count<<" saved-input diagnostic samples evaluated\n";
}
