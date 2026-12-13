#include "bench.h"
#include <sstream>
#include <fstream>

int main(int argc, char** argv) {
  std::cout<<std::setprecision(10)<<"sequence,profile,method,n,age_ms,pos_rmse_m,vel_rmse_mps,pos_p95_m,vel_p95_mps\n";
  for (int file=1;file<argc;++file) {
    std::string name=argv[file];
    name=name.substr(name.find_last_of('/')+1);
    std::ifstream in(argv[file]);
    std::string line;
    std::vector<State> data;
    long long start=0;
    while(std::getline(in,line)) {
      if(line.empty() || line[0]=='#') continue;
      std::replace(line.begin(),line.end(),',',' ');
      std::istringstream row(line);
      State s;
      long long ns;
      double q;
      if(!(row>>ns>>s.p.x()>>s.p.y()>>s.p.z()>>q>>q>>q>>q>>s.v.x()>>s.v.y()>>s.v.z()))
        throw std::runtime_error("bad EuRoC row");
      if(!start) start=ns;
      s.t=1e-9*(ns-start);
      if(std::abs(s.t-.005*data.size())>1e-6) throw std::runtime_error("unexpected timestamp gap");
      data.push_back(s);
    }
    if(data.size()<1000) throw std::runtime_error("short sequence");
    for(auto schedule:schedules) for(auto method:methods) {
      Predictor f(mode(method));
      Channel link(1987,schedule);
      Errors p,v,age;
      for (int i=0;i<int(data.size());++i) {
        int ms=5*i;
        link.push(ms,data[i]);
        link.deliver(ms,f);
        if(ms<2000) continue;
        const State y=f.predict(data[i].t);
        age.add(1000*(data[i].t-f.stamp()));
        p.add((y.p-data[i].p).norm());
        v.add((y.v-data[i].v).norm());
      }
      std::cout<<name<<','<<schedule.name<<','<<method<<','<<p.values.size()<<','<<age.mean()<<','
               <<p.rms()<<','<<v.rms()<<','<<p.p95()<<','<<v.p95()<<'\n';
    }
  }
}
