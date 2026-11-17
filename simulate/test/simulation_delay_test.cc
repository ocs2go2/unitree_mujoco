// No DDS, network, GUI or robot connection. Exercise FIFO semantics and a real
// MuJoCo actuator stepping with full-command delay and current-state local PD.
#include "simulation_delay.h"
#include <mujoco/mujoco.h>
#include <iostream>
#include <stdexcept>

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
struct Command { double q=0, dq=0, ff=0, kp=0, kd=0; int sequence=0; };
struct State { double time=0, q=0, dq=0, torque=0; };

int main(int argc, char** argv) {
  try {
    require(argc==2,"Expected model path");
    simulation_delay::Queue<int> zero, fractional(.0055), reset(.004);
    int output=-1;
    require(zero.update(0,42,output) && output==42,"Zero delay changed value");
    for (int i=0; i<20; ++i) {
      bool ready=fractional.update(i*.002,i,output);
      require(ready==(i>=3),"Fractional delay did not round up to next physics step");
      if(ready) require(output==i-3,"Incorrect delayed sequence");
    }
    reset.update(1,1,output);reset.update(1.004,2,output);
    require(!reset.update(0,3,output),"Reset retained stale future sample");
    require(reset.update(.004,4,output) && output==3,"Reset timing failed");

    char error[1024]{};
    mjModel* model=mj_loadXML(argv[1],nullptr,error,sizeof(error));
    require(model!=nullptr,error);
    mjData* data=mj_makeData(model);
    simulation_delay::Queue<Command> commands(.006);
    simulation_delay::Queue<State> states(.004);
    Command active;State observed;
    for (int i=0; i<30; ++i) {
      Command input{.1*i, .01*i, .2*i, 2, 3, i};
      const bool ready=commands.update(data->time,input,active);
      if (ready) {
        require(active.sequence==i-3,"Full command did not mature after 6ms");
        require(active.kd==3 && active.kp==2 && active.ff==.2*(i-3),"Command fields were not delayed together");
        data->ctrl[0]=active.ff+active.kp*(active.q-data->qpos[0])+active.kd*(active.dq-data->qvel[0]);
      } else data->ctrl[0]=0;
      mj_step(model,data);
      const State sample{data->time,data->qpos[0],data->qvel[0],data->ctrl[0]};
      const bool stateReady=states.update(data->time,sample,observed);
      require(stateReady==(i>=2),"State startup delay incorrect");
      if (stateReady) {
        require(std::abs(data->time-observed.time-.004)<1e-10,"State packet was not delayed 4ms");
        require(std::isfinite(observed.q+observed.dq+observed.torque),"Bad delayed state");
      }
    }
    mj_deleteData(data);mj_deleteModel(model);
    std::cout<<"PASS: zero/fractional/reset delay and headless MuJoCo full-command/current-PD/state delay\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';return 1;
  }
}
