// Read-only, manufacturer IK/FK check for a same-height key approach.
// Default: IK/FK only. Explicit --execute-hover: one same-height MoveL after
// the full checks below. Normal servo ON is allowed only from state 3;
// never sends gripper IO or protective-stop/recovery/reset commands.
#define main monitoring_probe_main
#include "pose_probe.cpp"
#undef main
#include <algorithm>
#include <cstdlib>
#include <cstring>

double orientation_error(const float*a,const float*b) {
    auto rotation=[](const float*p) {
        double a=p[3]*M_PI/180,b=p[4]*M_PI/180,c=p[5]*M_PI/180;
        return std::array<double,9>{cos(a)*cos(b)*cos(c)-sin(a)*sin(c),-cos(a)*cos(b)*sin(c)-sin(a)*cos(c),cos(a)*sin(b),
            sin(a)*cos(b)*cos(c)+cos(a)*sin(c),-sin(a)*cos(b)*sin(c)+cos(a)*cos(c),sin(a)*sin(b),-sin(b)*cos(c),sin(b)*sin(c),cos(b)};
    };
    auto ra=rotation(a),rb=rotation(b);double trace=0;for(int i=0;i<9;i++)trace+=ra[i]*rb[i];
    return acos(std::clamp((trace-1)/2,-1.,1.))*180/M_PI;
}

int main(int argc,char**argv) {
    bool segment=argc==17 && std::string(argv[4])=="--execute-segment";
    bool execute=(argc==12 && std::string(argv[4])=="--execute-hover")||segment;
    bool take_control=(argc==5&&std::string(argv[4])=="--take-control")||execute;
    if(argc!=4&&!take_control) {std::cerr<<"Usage: hover_plan_probe IP X Y [--take-control | --execute-hover EXPECTED_START_6 SPEED_MM_S]\n";return 2;}
    float speed=execute?std::stof(argv[11]):10.f;
    if(!std::isfinite(speed)||speed<5||speed>30)return 2;
    float x=std::stof(argv[2]),y=std::stof(argv[3]);
    if(!std::isfinite(x)||!std::isfinite(y))return 2;
    DRAFramework::CDRFLEx robot;
    std::signal(SIGINT,[](int){stopping=1;});std::signal(SIGTERM,[](int){stopping=1;});
    robot.set_on_log_alarm([](LPLOG_ALARM p){std::cerr<<"SDK alarm level="<<int(p->_iLevel)<<" code="<<p->_iIndex;
        for(int i=0;i<3;i++)std::cerr<<" param="<<std::string(p->_szParam[i],strnlen(p->_szParam[i],MAX_STRING_SIZE));
        std::cerr<<"\n";});
    static bool authority=false;
    robot.set_on_monitoring_access_control([](MONITORING_ACCESS_CONTROL access){
        std::lock_guard<std::mutex> g(sample_mutex);authority=access==MONITORING_ACCESS_CONTROL_GRANT;
        std::cerr<<"ACCESS_EVENT "<<int(access)<<"\n";sample_ready.notify_all();
    });
    robot.set_on_monitoring_data([](const LPMONITORING_DATA p){receive(p->_tCtrl._tTask,p->_tCtrl._tJoint);});
    robot.set_on_monitoring_data_ex([](const LPMONITORING_DATA_EX p){receive(p->_tCtrl._tTask,p->_tCtrl._tJoint);});
    robot.set_on_monitoring_state([](ROBOT_STATE state){std::lock_guard<std::mutex> g(sample_mutex);robot_state=state;});
    std::cerr<<"CONNECT\n";
    if(!robot.open_connection(argv[1],12345))return 3;
    std::cerr<<"CONNECTED; GET_TCP\n";
    if(robot.get_tcp()!="grip"){std::cerr<<"TCP mismatch\n";robot.close_connection();return 3;}
    std::cerr<<"TCP_OK; WAIT_MONITOR\n";
    std::cerr<<(take_control?"VENDOR_CONTROL_HANDOVER_REQUEST":"REQUEST_NORMAL_ACCESS")<<"\n";
    if(!robot.manage_access_control(take_control?MANAGE_ACCESS_CONTROL_FORCE_REQUEST:MANAGE_ACCESS_CONTROL_REQUEST)){
        robot.close_connection();return 5;
    }
    std::cerr<<"ACCESS_REQUEST_SENT\n";
    std::unique_lock<std::mutex> lock(sample_mutex);
    if(!sample_ready.wait_for(lock,std::chrono::seconds(take_control?10:120),[]{return authority;})){
        std::cerr<<"Normal control access not granted; pendant may require transfer approval; NO MOTION\n";
        lock.unlock();robot.close_connection();return 5;
    }
    if(!sample_ready.wait_for(lock,std::chrono::seconds(5),[]{return sequence>1 && robot_state>=0;}))return 3;
    auto start=tcp_pose,previous=joint_pose;
    int state=robot_state;
    lock.unlock();
    if(execute) {
        std::array<float,6> expected;for(int i=0;i<6;i++){expected[i]=std::stof(argv[5+i]);if(!std::isfinite(expected[i]))return 2;}
        double delta=0;for(int i=0;i<3;i++)delta+=std::pow(start[i]-expected[i],2);
        if(std::sqrt(delta)>2.||orientation_error(start.data(),expected.data())>1.){
            std::cerr<<"Actual start differs from operator-reviewed approach; NO MOTION\n";robot.close_connection();return 6;
        }
    }
    if((state!=1&&state!=3)||start[2]<(segment?19:150)||start[2]>250||std::hypot(x-start[0],y-start[1])>150) {
        std::cerr<<"Expected standby, TCP Z 150..250mm and horizontal displacement <=150mm\n";robot.close_connection();return 3;
    }
    auto target=start;target[0]=x;target[1]=y;
    if(segment) {
        for(int i=2;i<6;i++)target[i]=std::stof(argv[10+i]);
        float floor=std::stof(argv[16]);
        if(!std::isfinite(floor)||floor<20||target[2]<floor||target[2]>250||start[2]<floor-1)return 2;
        for(float v:target)if(!std::isfinite(v))return 2;
        if(std::abs(std::abs(start[4])-180)>1||std::abs(target[4]-start[4])>1)return 2;
        auto yaw=[](const std::array<float,6>& p){double a=p[3]*M_PI/180,b=p[4]*M_PI/180,c=p[5]*M_PI/180;
            return atan2(sin(a)*cos(b)*cos(c)+cos(a)*sin(c),cos(a)*cos(b)*cos(c)-sin(a)*sin(c))*180/M_PI;};
        auto desired=target;double delta=std::remainder(yaw(target)-yaw(start),360.);
        if(std::abs(delta)>50)return 2;
        target[3]=start[3];target[4]=start[4];target[5]=start[5]-delta;
        if(orientation_error(target.data(),desired.data())>1.)return 2;
    }
    std::cerr<<"MONITOR_OK; GET_SOLUTION\n";
    auto sol=robot.get_solution_space(previous.data());
    std::cout<<"Solution "<<int(sol)<<"; checking same-height MoveL\n"<<std::flush;
    double max_step=0.,min_wrist=180.;
    const double limits[]={360,360,150,360,360,360};
    for(int n=0;n<=20;n++) {
        auto waypoint=start;
        for(int i=0;i<6;i++)waypoint[i]+=(target[i]-start[i])*n/20;
        auto ik=robot.ikin(waypoint.data(),sol,COORDINATE_SYSTEM_BASE);
        if(!ik){std::cerr<<"IK failed\n";robot.close_connection();return 4;}
        std::array<float,6> joints;
        for(int i=0;i<6;i++) {
            joints[i]=previous[i]+std::remainder(ik->_fPosition[i]-previous[i],360.f);
            double delta=std::abs(joints[i]-previous[i]);max_step=std::max(max_step,delta);
            if(!std::isfinite(joints[i])||std::abs(joints[i])>limits[i]||delta>8.) {
                std::cerr<<"Joint range/discontinuity rejected at sample "<<n<<" joint "<<i<<" delta "<<delta<<"\n";
                robot.close_connection();return 4;
            }
        }
        double wrist=std::abs(std::remainder(joints[4],180.f));min_wrist=std::min(min_wrist,wrist);
        if(wrist<15.){std::cerr<<"Wrist singularity margin rejected\n";robot.close_connection();return 4;}
        auto fk=robot.fkin(joints.data(),COORDINATE_SYSTEM_BASE);
        if(!fk){robot.close_connection();return 4;}
        double distance=0.;for(int i=0;i<3;i++)distance+=std::pow(fk->_fPosition[i]-waypoint[i],2);
        if(std::sqrt(distance)>2.||orientation_error(fk->_fPosition,waypoint.data())>1.) {
            std::cerr<<"FK pose mismatch\n";robot.close_connection();return 4;}
        previous=joints;
        std::cout<<"SAMPLE "<<n<<" xyz ["<<waypoint[0]<<","<<waypoint[1]<<","<<waypoint[2]<<"] joints [";
        for(int i=0;i<6;i++)std::cout<<(i?",":"")<<joints[i];
        std::cout<<"]\n"<<std::flush;
    }
    std::cout<<"IK_FK_PASS samples=21 max_joint_step_deg="<<max_step<<" min_wrist_margin_deg="<<min_wrist
             <<"; environment clearance supplied by operator, not by IK\n"<<std::flush;
    if(!execute){std::cout<<"NO MOTION\n";robot.close_connection();return 0;}
    // Control handover normally powers the servo off. Enable normal operation
    // only from ordinary SAFE_OFF (3); never recover SAFE_OFF2 (10), SAFE_STOP,
    // emergency stop, recovery or any other protective state.
    bool normal_servo_off;
    {std::lock_guard<std::mutex> g(sample_mutex);normal_servo_off=robot_state==STATE_SAFE_OFF;}
    if(normal_servo_off) {
        std::cerr<<"NORMAL_SERVO_ON after operator-authorized handover; no protective reset\n";
        if(!robot.set_robot_control(CONTROL_SERVO_ON)){robot.close_connection();return 6;}
        std::unique_lock<std::mutex> g(sample_mutex);
        bool ready=sample_ready.wait_for(g,std::chrono::seconds(5),[]{return robot_state==STATE_STANDBY;});
        if(!ready){g.unlock();std::cerr<<"SERVO_NOT_READY; NO MOTION\n";robot.close_connection();return 6;}
    }
    // Conservative diagnostic only: preserve current orientation/height and
    // refuse any drift while checking. Existing workflow execution stays off.
    {
        std::lock_guard<std::mutex> g(sample_mutex);
        double drift=0;for(int i=0;i<3;i++)drift+=std::pow(tcp_pose[i]-start[i],2);
        if(robot_state!=STATE_STANDBY||!authority||epoch_seconds()-received_at>.5||std::sqrt(drift)>1.||
            orientation_error(tcp_pose.data(),start.data())>.5){std::cerr<<"START_STATE_CHANGED state="<<robot_state<<" authority="<<authority<<" age="<<epoch_seconds()-received_at<<" drift="<<std::sqrt(drift)<<"; NO MOTION\n";return 6;}
    }
    auto mode=robot.get_robot_mode();
    if(mode==ROBOT_MODE_MANUAL){
        if(!robot.set_robot_mode(ROBOT_MODE_AUTONOMOUS)){robot.close_connection();return 6;}
    }else if(mode!=ROBOT_MODE_AUTONOMOUS){robot.close_connection();return 6;}
    if(stopping){robot.close_connection();return 6;}
    {
        std::lock_guard<std::mutex> g(sample_mutex);
        if(robot_state!=STATE_STANDBY||!authority||epoch_seconds()-received_at>.5)return 6;
    }
    float velocity[2]={speed,5},acceleration[2]={speed*2,10};
    std::cout<<"EXECUTING_SAME_HEIGHT_HOVER speed="<<speed<<"mm/s gripper_io=NONE target="<<target[0]<<","<<target[1]<<","<<target[2]<<"\n"<<std::flush;
    if(!robot.amovel(target.data(),velocity,acceleration)) {
        robot.stop(STOP_TYPE_QUICK);robot.close_connection();return 7;
    }
    const double deadline=epoch_seconds()+25.;int settled=0;bool arrived=false;
    while(epoch_seconds()<deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::array<float,6> current;int state_now;bool access_now;double stamp;
        {std::lock_guard<std::mutex> g(sample_mutex);current=tcp_pose;state_now=robot_state;access_now=authority;stamp=received_at;}
        double dist=0;for(int i=0;i<3;i++)dist+=std::pow(current[i]-target[i],2);dist=std::sqrt(dist);
        double length2=0.,dot=0.;for(int i=0;i<3;i++){length2+=std::pow(target[i]-start[i],2);dot+=(current[i]-start[i])*(target[i]-start[i]);}
        double t=length2>1e-6?std::clamp(dot/length2,0.,1.):0.;
        double side=0.;for(int i=0;i<3;i++)side+=std::pow(current[i]-start[i]-t*(target[i]-start[i]),2);side=std::sqrt(side);
        if(stopping||!access_now||epoch_seconds()-stamp>.5||
           (state_now!=STATE_STANDBY&&state_now!=STATE_MOVING)||side>3||
           orientation_error(current.data(),start.data())>orientation_error(target.data(),start.data())+2.) {
            std::cerr<<"MOTION_STOP state="<<state_now<<" distance="<<dist<<"\n";break;
        }
        std::cout<<"ACTUAL "<<current[0]<<","<<current[1]<<","<<current[2]<<" remaining_mm="<<dist<<" state="<<state_now<<"\n"<<std::flush;
        settled=(state_now==STATE_STANDBY&&dist<1.&&orientation_error(current.data(),target.data())<1.)?settled+1:0;
        if(settled>=3){arrived=true;break;}
    }
    if(!arrived){robot.stop(STOP_TYPE_QUICK);std::cerr<<"HOVER_FAILED; no automatic retry\n";robot.close_connection();return 7;}
    {std::lock_guard<std::mutex> g(sample_mutex);std::cout<<"FINAL_POSE";for(float v:tcp_pose)std::cout<<" "<<v;std::cout<<"\n";}
    std::cout<<(segment?"SEGMENT_ARRIVED; gripper unchanged":"HOVER_ARRIVED; gripper unchanged; no descent; no grasp")<<"\n"<<std::flush;
    robot.close_connection();return 0;
}
