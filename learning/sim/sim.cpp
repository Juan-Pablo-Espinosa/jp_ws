// NOVA simulator: the REAL nova::Controller + simulated motors (FakeBus), with just enough ROS
// (observations, diagnostics, actions, services) for tools/move.py, bench_check.py, slow_test.py.
// No CAN at all. args: <config.yaml> <knee wall deg> [prismatic_state.yaml]
// real nova::Controller + simulated motors (no CAN). args: config wall_deg [prismatic_state.yaml]
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nova_msgs/msg/actions.hpp>
#include <nova_msgs/msg/observation.hpp>
#include <thread>
#include <atomic>
#include "fake_bus.hpp"
#include "nova_motor_core/controller.hpp"
using namespace nova; using namespace nova::test; using namespace std::chrono_literals; using T=std_srvs::srv::Trigger;
int main(int c,char**v){ rclcpp::init(c,v); auto n=std::make_shared<rclcpp::Node>("sim");
 auto cfg=loadRobotConfig(v[1]); double wall_deg=atof(v[2]); auto cal=loadCalibration(cfg.calibration_file);
 FakeBus L("can1"),R("can0");
 for(auto&m:cfg.motors){ double x=0.1; auto z=cal.get(m.name); if(z) x=*z; if(m.name=="right_knee_pitch") x-=0.103; if(m.name=="right_hip_pitch") x-=0.082; (m.bus=="left_leg"?L:R).add(m.id,m.model,x);}
 for(int i:{9,10,11,13}) R.motor(i).inertia=0.6;
 std::map<std::string,PrismaticState> ps; if(c>3){ ps=loadPrismaticStates(v[3]); for(auto&[nm,st]:ps) if(st.homed){ int id=nm=="right_upperleg_prismatic"?12:nm=="right_lowerleg_prismatic"?14:0; if(id){ R.motor(id).x=st.theta_abs; R.motor(id).powerOn(); } } }
 std::vector<CanTransport*> tr; for(auto&b:cfg.buses) tr.push_back(b.name=="left_leg"?(CanTransport*)&L:&R);
 Controller ctl(cfg,tr,cal,ps); double wall=*cal.get("right_knee_pitch")+wall_deg*M_PI/180;
 auto op=n->create_publisher<nova_msgs::msg::Observation>("/nova/observations",rclcpp::QoS(1).reliable());
 auto dp=n->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
 auto as=n->create_subscription<nova_msgs::msg::Actions>("/nova/actions",rclcpp::SensorDataQoS().keep_last(1),[&](nova_msgs::msg::Actions::SharedPtr m){ctl.submitActions(m->name,m->position);});
 std::vector<rclcpp::ServiceBase::SharedPtr> sv;
 auto add=[&](const char*nm,Command k){ sv.push_back(n->create_service<T>(std::string("/nova/control/")+nm,[&ctl,k](const T::Request::SharedPtr,T::Response::SharedPtr r){auto f=ctl.request(k,{});f.wait();auto x=f.get();r->success=x.ok;r->message=x.message;}));};
 add("enable",Command::Enable);add("arm",Command::Arm);add("disarm",Command::Disarm);add("damp",Command::Damp);add("disable",Command::Disable);
 std::atomic<bool> run{true};
 std::thread th([&]{ auto t=std::chrono::steady_clock::now(); int k=0; while(run){ for(int i=0;i<10;i++){ auto&m=R.motor(13); double p=m.x-wall; m.ext_torque=p>0?-(500*p+10*std::max(0.0,m.v)):0; R.step(0.0005);L.step(0.0005);} ctl.tick(std::chrono::steady_clock::now());
   auto s=ctl.snapshot(); nova_msgs::msg::Observation o; o.source="motors"; o.controller_mode=modeName(s.mode); o.last_event=s.last_event;
   for(auto&j:s.joints){ nova_msgs::msg::JointObservation q; q.name=j.name;q.position=j.position;q.velocity=j.velocity;q.effort=j.effort;q.target=j.target;q.valid=j.valid;o.joints.push_back(q);} op->publish(o);
   if(++k%100==0){ diagnostic_msgs::msg::DiagnosticArray d; d.status.resize(1); diagnostic_msgs::msg::KeyValue kv; kv.key="config_hash"; kv.value=cfg.config_hash; d.status[0].values.push_back(kv); dp->publish(d);}
   for(auto&e:ctl.drainEvents()) printf("EVENT %s\n",e.c_str()); fflush(stdout); t+=5ms; std::this_thread::sleep_until(t);} });
 rclcpp::spin(n); run=false; th.join(); }
