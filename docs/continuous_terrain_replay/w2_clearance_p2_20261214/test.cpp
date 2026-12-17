#include "distance.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>
int main(){
    audit::begin(1,true);
    auto &q=dual::plan;
    auto require=[](bool value,const char*name){if(!value)throw std::runtime_error(name);std::cout<<"PASS "<<name<<"\n";};
    auto close=[](double a,double b){return std::abs(a-b)<1e-8;};
    std::vector<int8_t> raw(10000,0);
    raw[50*100+53]=99;
    q.init(raw,raw,-15,-15,.3,0,0,0);
    q.select(3,true);
    require(q.active && close(q.target,.15),"15 cm layer");
    require(close(q.gap(.1,.1,.3,.6),.5),"cell edge, not center");
    require(close(q.gap(.6,-.4,.3,.6),.2),"corner, Euclidean");
    require(close(q.gap(0,0,.3,.6),.6),"clearance cost cap");
    require(close(q.gap(1,.1,.3,.6),-.3),"inside hard cell");
    require(q.hit(.12,.325,.3,.18,.1,0,0,0,false),"exact native guard");
    require(!q.hit(.12,.325,.3,.18,0,0,0,0,false),"separation retained");
    raw[50*100+53]=100;
    q.init(raw,raw,-15,-15,.3,.1,0,M_PI/2);
    require(close(q.gap(.1,-.4,.3,.6),.1),"transform to unrotated frame");
    q.select(3,false);
    require(!q.active,"missing layer falls back");
    q.select(0,true);
    require(!q.active,"P1 control bypasses P2 layer");
}
