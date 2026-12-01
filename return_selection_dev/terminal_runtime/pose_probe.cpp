// Read-only monitoring receiver. Never requests authority, servo, mode or motion.
#include "DRFLEx.h"
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>

std::mutex sample_mutex;
std::condition_variable sample_ready;
std::array<float,6> tcp_pose{}, flange_pose{}, joint_pose{};
double received_at = 0.;
unsigned long sequence = 0;
int robot_state = -1;
volatile std::sig_atomic_t stopping = 0;

double epoch_seconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
void receive(const ROBOT_MONITORING_TASK& task, const ROBOT_MONITORING_JOINT& joint) {
    std::lock_guard<std::mutex> guard(sample_mutex);
    for(int i=0;i<6;i++) {
        tcp_pose[i]=task._fActualPos[0][i];
        flange_pose[i]=task._fActualPos[1][i];
        joint_pose[i]=joint._fActualPos[i];
    }
    received_at=epoch_seconds();
    sequence++;
    sample_ready.notify_all();
}
int main(int argc,char**argv) {
    bool watch=argc==3 && std::string(argv[2])=="--watch";
    if(argc<2 || argc>3 || (argc==3 && !watch)) {
        std::cerr << "Usage: pose_probe ROBOT_IP [--watch]\n";return 2;
    }
    std::signal(SIGINT,[](int){stopping=1;});
    std::signal(SIGTERM,[](int){stopping=1;});
    DRAFramework::CDRFLEx robot;
    robot.set_on_monitoring_data([](const LPMONITORING_DATA p){receive(p->_tCtrl._tTask,p->_tCtrl._tJoint);});
    robot.set_on_monitoring_data_ex([](const LPMONITORING_DATA_EX p){receive(p->_tCtrl._tTask,p->_tCtrl._tJoint);});
    robot.set_on_monitoring_state([](const ROBOT_STATE state){
        std::lock_guard<std::mutex> guard(sample_mutex);robot_state=state;
    });
    std::cerr << "Opening read-only monitoring connection\n";
    if(!robot.open_connection(argv[1],12345)) {std::cerr<<"Connection failed\n";return 2;}
    const std::string name=robot.get_tcp();
    if(name.empty() || name.find_first_of("\"\\\r\n")!=std::string::npos) {
        robot.close_connection();return 3;
    }
    std::cerr << "Active TCP: " << name << "; waiting for actual monitoring poses\n";
    unsigned long previous=0;
    do {
        std::unique_lock<std::mutex> lock(sample_mutex);
        bool fresh=sample_ready.wait_for(lock,std::chrono::seconds(5),[&]{return sequence>previous || stopping;});
        if(stopping)break;
        if(!fresh || epoch_seconds()-received_at>1.) {
            std::cerr<<"No fresh monitoring pose received\n";lock.unlock();robot.close_connection();return 3;
        }
        auto task=tcp_pose,flange=flange_pose,joints=joint_pose;
        double stamp=received_at;
        int state=robot_state;
        previous=sequence;
        lock.unlock();
        bool nonzero=false,valid=true;
        for(int i=0;i<6;i++) {
            valid=valid && std::isfinite(task[i]) && std::isfinite(flange[i]) && std::isfinite(joints[i]);
            if(i<3)nonzero=nonzero || std::abs(task[i])>.001;
        }
        if(!valid || !nonzero){std::cerr<<"Invalid monitoring pose\n";robot.close_connection();return 3;}
        std::cout<<std::setprecision(12)<<"LOCKERBOT_POSE {\"tcp_name\":\""<<name<<"\",\"received_at_unix\":"<<stamp;
        const std::array<std::array<float,6>,3> values={task,flange,joints};
        const char* keys[]={"tcp_pos_mm_zyz_deg","flange_pos_mm_zyz_deg","joint_pos_deg"};
        for(int k=0;k<3;k++) {
            std::cout<<",\""<<keys[k]<<"\":[";
            for(int i=0;i<6;i++)std::cout<<(i?",":"")<<values[k][i];
            std::cout<<"]";
        }
        std::cout<<",\"robot_state\":"<<state<<",\"source\":\"actual_robot_monitoring\",\"robot_motion_enabled\":false}"<<std::endl;
        if(watch)std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } while(watch && !stopping);
    robot.close_connection();
    return 0;
}
