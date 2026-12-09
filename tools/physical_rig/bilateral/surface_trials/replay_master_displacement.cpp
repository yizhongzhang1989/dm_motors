#include "master_displacement_feedforward.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <stdexcept>
int main(int argc,char**argv) {
  try {
    if(argc!=3)throw std::invalid_argument("input.csv output.csv required");
    std::ifstream input(argv[1]);if(!input)throw std::runtime_error("input open failed");
    std::ifstream existing(argv[2]);if(existing)throw std::runtime_error("output exists");
    std::ofstream output(argv[2]);if(!output)throw std::runtime_error("output open failed");
    std::string line;std::getline(input,line);
    if(line!="time,qa,weight,direction")throw std::invalid_argument("wrong header");
    output<<std::setprecision(17)<<"time,output,filtered,target,displacement,history_ready\n";
    surface_research::MasterDisplacementFeedforward helper;std::size_t count=0;
    while(std::getline(input,line)) {
      for(char&c:line)if(c==',')c=' ';
      std::istringstream row(line);double t,q,w;int direction;
      if(!(row>>t>>q>>w>>direction))throw std::invalid_argument("bad input row");
      row>>std::ws;if(!row.eof())throw std::invalid_argument("extra input column");
      const auto s=helper.update(t,q,w,direction);
      output<<t<<','<<s.output<<','<<s.filtered<<','<<s.target<<','<<s.displacement<<','<<s.history_ready<<'\n';++count;
    }
    output.close();if(!output)throw std::runtime_error("output write failed");
    std::cout<<count<<" observations replayed\n";
  } catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
