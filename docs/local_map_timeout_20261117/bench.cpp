// Offline harness. Preprocessor::Run is never called: no sensor subscriptions/publishers.
#include "lidar_preprocess/preprocess.h"
#include <fstream>
#include <iostream>
#include <string>
#include <chrono>
#include <cstdio>
#include <cstdlib>

int main(int argc, char **argv)
{
    ros::init(argc, argv, "preprocess_offline_benchmark");
    {
    Preprocessor app;
    for (int repeat=0; repeat<3; ++repeat) {
        for (int frame=0; frame<12; ++frame) {
            const std::string path="/tmp/local_map_timeout_bench/frame_"+std::to_string(frame)+".bin";
            std::ifstream input(path,std::ios::binary);
            if (!input) return 2;
            auto cloud=std::make_shared<Preprocessor::PointCloudT>();
            float raw[4];
            while (input.read(reinterpret_cast<char *>(raw),sizeof(raw))) {
                Preprocessor::PointT p;
                p.x=raw[0];p.y=raw[1];p.z=raw[2];p.intensity=raw[3];
                cloud->push_back(p);
            }
            app.TransformCloud2TargetLink(cloud,app.T_middle2veh);
            auto all=std::make_shared<Preprocessor::PointCloudT>();
            auto obstacles=std::make_shared<Preprocessor::PointCloudT>();
            auto ground=std::make_shared<Preprocessor::PointCloudT>();
            const auto begin=std::chrono::steady_clock::now();
            app.ClipCloud(cloud,all,obstacles,ground);
            const auto & timing=app.filter_timings();
            const double total=std::chrono::duration<double,std::milli>(
                std::chrono::steady_clock::now()-begin).count();
            std::printf("PROFILE,%zu,%zu,%zu,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                cloud->size(),obstacles->size(),ground->size(),timing.split_ms,
                timing.obstacle_ms,timing.ground_ms,timing.voxel_ms,total);
            if(repeat==0) {
                const std::string mode=std::getenv("FILTER_MODE");
                int part=0;
                for(const auto & output:{all,obstacles,ground}) {
                    std::ofstream file("/tmp/local_map_timeout_bench/"+mode+"_"+
                        std::to_string(frame)+"_"+std::to_string(part++)+".out",std::ios::binary);
                    for(const auto & p:*output) {
                        const float values[]={p.x,p.y,p.z,p.intensity};
                        file.write(reinterpret_cast<const char *>(values),sizeof(values));
                    }
                }
            }
        }
    }
    }
    ros::global_node().reset();
    rclcpp::shutdown();
    return 0;
}
