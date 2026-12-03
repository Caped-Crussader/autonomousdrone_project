#include <iostream>
#include <fstream>
#include <vector>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdio>
#include "SdsFalcon.h"
using namespace Sds::Falcon;
using clk = std::chrono::steady_clock;
static long long now_ns(clk::time_point t0){ return std::chrono::duration_cast<std::chrono::nanoseconds>(clk::now()-t0).count(); }
int main(int ac, char** av){
    if(ac<3){ std::cerr<<"usage: replay <bin> <outdir>\n"; return 1; }
    std::string outd = av[2];
    auto t0 = clk::now();
    std::cout << "SdsFalcon version: " << getVersion().getString() << std::endl;
    auto fm = createFalconManager();
    std::mutex mx; std::atomic<bool> eof{false};
    FILE* fmsg = fopen((outd+"/msgs.csv").c_str(),"w");
    FILE* fpose = fopen((outd+"/pose_cb.csv").c_str(),"w");
    FILE* frel = fopen((outd+"/rel_cb.csv").c_str(),"w");
    FILE* ffov = fopen((outd+"/fov_cb.csv").c_str(),"w");
    FILE* fhb = fopen((outd+"/hb_cb.csv").c_str(),"w");
    fprintf(fpose,"t_ns,n,valid,x,y,z,qw,qx,qy,qz,var_x,var_y,var_z,var_h,var_p,var_r\n");
    fprintf(frel,"t_ns,n,beacon_id,x_angle,z_angle,intensity,width,p_valid,px,py,pz,qw,qx,qy,qz\n");
    fprintf(ffov,"t_ns,n,beacon_id,sensor_count\n");
    long long npose=0,nrel=0,nfov=0;
    fm->registerMessageCallback([&](const StatusMessage& m){ std::lock_guard<std::mutex> l(mx);
        fprintf(fmsg,"%lld,%d,%d,%d,\"%s\"\n", now_ns(t0),(int)m.severity,(int)m.layer,(int)m.event_code,m.message.c_str());
        if(m.layer==CallingLayer::SdsFalcon && m.event_code==(uint8_t)FalconEventCode::PlaybackReachedEndOfFile) eof=true; });
    fm->registerPose6DofCallback([&](const Pose6Dof& p){ long long t=now_ns(t0); std::lock_guard<std::mutex> l(mx); ++npose;
        fprintf(fpose,"%lld,%lld,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",t,npose,(int)p.valid,p.x,p.y,p.z,p.qw,p.qx,p.qy,p.qz,p.var_x,p.var_y,p.var_z,p.var_h,p.var_p,p.var_r); });
    fm->registerRelativeAngleCallback([&](const RelativeAngleCollection& c){ long long t=now_ns(t0); Pose6Dof p = fm->getPose6Dof(); std::lock_guard<std::mutex> l(mx); ++nrel;
        for(auto& a: c) fprintf(frel,"%lld,%lld,%u,%.9g,%.9g,%.9g,%.9g,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",t,nrel,a.id,a.x_angle,a.z_angle,a.intensity,a.width,(int)p.valid,p.x,p.y,p.z,p.qw,p.qx,p.qy,p.qz);
        if(c.empty()) fprintf(frel,"%lld,%lld,0,,,,,%d,,,,,,,\n",t,nrel,(int)p.valid); });
    fm->registerFieldOfViewReportCallback([&](const FieldOfViewReport& r){ long long t=now_ns(t0); std::lock_guard<std::mutex> l(mx); ++nfov;
        for(auto& kv: r.seenBeacons) fprintf(ffov,"%lld,%lld,%u,%d\n",t,nfov,kv.first,kv.second); if(r.seenBeacons.empty()) fprintf(ffov,"%lld,%lld,0,0\n",t,nfov);});
    fm->registerHeartbeatCallback([&](const Heartbeat& h){ std::lock_guard<std::mutex> l(mx); fprintf(fhb,"%lld,%d,%s\n",now_ns(t0),(int)h.sensor_communication_ok,to_string(h.current_tracking_state).c_str()); });
    Config cfg;
    DataPlaybackSettings ps{DataPlaybackMode::PLAYBACK, av[1]};
    bool ok = fm->initialize(cfg, ps);
    std::cout << "initialize: " << ok << std::endl;
    if(!ok) return 2;
    try { std::cout << "firmware version (from recording?): " << fm->getFirmwareVersion().getString() << std::endl; } catch(...) { std::cout<<"getFirmwareVersion threw\n"; }
    fm->start();
    auto start = clk::now();
    while(!eof.load() && clk::now()-start < std::chrono::seconds(240)) std::this_thread::sleep_for(std::chrono::milliseconds(25));
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    fm->stop();
    { std::lock_guard<std::mutex> l(mx); fflush(fmsg); fflush(fpose); fflush(frel); fflush(ffov); fflush(fhb);
      std::cout << "pose cb " << npose << " rel cb " << nrel << " fov cb " << nfov << " eof " << eof.load() << " elapsed s " << std::chrono::duration<double>(clk::now()-start).count() << std::endl; }
    std::_Exit(0);
}
