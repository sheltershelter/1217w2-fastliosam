#include <iostream>
#include "lattice_planner/alignment_probe.hpp"
using namespace scout_hardware;
int main(int argc,char**argv){
    const std::string tag=argv[1];
    double x,y,h,turn,nx,ny,res;
    while(std::cin>>x>>y>>h>>turn>>nx>>ny>>res){
        std::vector<int8_t> a(10000);
        for(auto &p:a){int v; if(!(std::cin>>v))return 1;p=v;}
        auto run=[&](const auto &grid,bool skip=false){
            SweepDiagnostics out; AlignmentProbe pr;
            return alignmentClear(grid,100,100,-15,-15,res,x,y,h,turn,.905,true,out,pr,.50,.50,nx,ny,true,skip);
        };
        const bool actual=run(a);
        std::cout<<actual<<" "<<run(a,true);
        for(int option=1;option<=3;++option){
            auto b=a;
            auto restore=[&](int id,int group){if(b[id]==-1 && (option&group)) b[id]=30;};
            if(tag=="151545"){
                for(int j:{48,49,50}) {restore(100*j+48,1);restore(100*j+49,2);}
            }else if(tag=="151323"){
                restore(4948,1);restore(5048,2);
            }else{
                restore(5051,1);restore(5151,1);restore(5050,2);restore(5150,2);
            }
            std::cout<<" "<<run(b);
        }
        bool pass=true;
        auto point=[&](double cx,double cy){
            auto disk=[&](double a1,double a2,int step,int side){
                SweepDiagnostics d;
                knownClearDisk(a,100,100,-15,-15,res,a1,a2,.30,50,&d);
                if(d.high_cost || 4*d.unknown_cells_inside>d.clear_cells){
                    std::cout<<" "<<step<<" "<<side<<" "<<a1<<" "<<a2<<" "<<d.unknown_cells_inside<<" "<<d.clear_cells<<" "<<d.high_cost;
                    pass=false;
                    return false;
                }
                return true;
            };
            if(!disk(cx,cy,-1,0))return;
            int count=std::max(1,int(std::ceil(std::abs(turn)/(M_PI/180))));
            for(int i=0;i<=count;++i){
                double theta=h+turn*i/count;
                int side=0;
                for(double a:{-.174,.174})for(double b:{-.145,.145}){
                    if(!disk(cx+a*cos(theta)-b*sin(theta),cy+a*sin(theta)+b*cos(theta),i,++side))return;
                }
            }
        };
        point(x,y);
        auto seg=[&](double x0,double y0,double x1,double y1){
            int n=int(std::ceil(std::hypot(x0-x1,y0-y1)/.10));
            for(int i=1;i<=n&&pass;++i)point(x0+(x1-x0)*i/n,y0+(y1-y0)*i/n);
        };
        seg(x,y,0,0);seg(0,0,nx,ny);
        if(pass)std::cout<<" -2 0 0 0 0 0 0";
        std::cout<<"\n";
    }
}
