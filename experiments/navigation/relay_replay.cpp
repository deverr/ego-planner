// Reuse logged delivery order for all predictors. The subscriber clock is
// the logger's, not the SO3 callback's. Truth at evaluation time is score-only.
#include "../age/bench.h"
#include <fstream>
#include <sstream>
#include <map>

using Rows=std::vector<std::vector<double>>;
Rows readRows(const std::string& file) {
  std::ifstream in(file);
  Rows rows;
  std::string line;
  std::getline(in,line);
  while(std::getline(in,line)) {
    std::replace(line.begin(),line.end(),',',' ');
    std::istringstream row(line);
    std::vector<double> values;
    double x;
    while(row>>x) values.push_back(x);
    rows.push_back(values);
  }
  if(rows.empty()) throw std::runtime_error("empty input "+file);
  return rows;
}

int main(int argc, char** argv) {
  std::cout << std::setprecision(10)<<"run,method,n,missing_source,mean_age_ms,position_rmse_cm,velocity_rmse_cm_s\n";
  for(int i=1;i<argc;++i) {
    std::string path=argv[i], name=path.substr(path.find_last_of('/')+1);
    const Rows truth=readRows(path+"/truth.csv"), relay=readRows(path+"/relay.csv"),
      cmd=readRows(path+"/command.csv");
    const double origin=truth.front().at(0);
    std::map<double, State> history;
    for(const auto& o:truth) {
      if(o.size()!=7) throw std::runtime_error("bad odometry");
      history.emplace(o[0],State{o[0]-origin,V(o[1],o[2],o[3]),V(o[4],o[5],o[6])});
    }
    double stop=0.;
    for(const auto& c:cmd) if(V(c.at(4),c.at(5),c.at(6)).norm()>1e-4) stop=c.at(0);
    for(const auto& method:{"raw","cv","ca5","ca20","ca50","ca100","kf1","kf10","kf100","single","multi"}) {
      Predictor f(mode(method));
      Errors p,v,age;
      size_t next=0,missing=0;
      for(const auto& row:history) {
        const double now=row.first;
        if(now>stop) break;
        while(next<relay.size() && relay[next].at(0)<=now) {
          const double stamp=relay[next++].at(1);
          if(stamp>now) throw std::runtime_error("noncausal sample");
          const auto it=history.find(stamp);
          if(it==history.end()) { ++missing; continue; }
          f.observe(it->second);
        }
        if(now<cmd.front().at(0) || !f.ready()) continue;
        const auto& y=row.second;
        const auto pred=f.predict(y.t);
        age.add((y.t-f.stamp())*1000.);
        p.add((pred.p-y.p).norm());
        v.add((pred.v-y.v).norm());
      }
      if(p.values.empty()) throw std::runtime_error("no predictions");
      std::cout<<name<<','<<method<<','<<p.values.size()<<','<<missing<<','<<age.mean()
               <<','<<p.rms()*100<<','<<v.rms()*100<<'\n';
    }
  }
}
