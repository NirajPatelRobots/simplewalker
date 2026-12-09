/* Monitor diagnostic messages on base station machine
TODO:
    send controllerStateMsg?
    combine with monitor_controller
    create common shared code:
        - RobotMicroComms
*/
#include "communication_timer.hpp"
#include "logger.hpp"
#include "messages.h"
#include "settings.hpp"
#include "comm_serial.hpp"
#include "comm_tcp.hpp"


const static unsigned MSG_WAIT_TIME_US {1000000};  //wait this long before skipipng
const static unsigned IMU_DATA_SKIP_EVERY {49};  // 200Hz -> 4Hz


// Group micro messages, forward to base_comm.
class RobotMicroComms {
public:
    unique_ptr<CommTimer>          timer;
    unique_ptr<SerialCommunicator> controller_comm;
    unique_ptr<TCPCommunicator> base_comm;
    MessageInbox<IMUDataMsg>       IMUDataInbox;
    MessageInbox<IMUInfoMsg>      IMUInfoInbox;
    MessageInbox<ControlStateMsg> controlInbox;
    MessageInbox<ControllerInfoMsg> controllerInfoInbox;
    MessageOutbox<IMUDataMsg>      IMUDataOutbox;
    MessageOutbox<IMUInfoMsg>      IMUInfoOutbox;
    // MessageOutbox<ControlStateMsg> controlOutbox;
    MessageOutbox<ControllerInfoMsg> controllerInfoOutbox;
    unique_ptr  <IMUDataMsg>      IMUData;
    unique_ptr  <IMUInfoMsg>      IMUInfo;
    unique_ptr  <ControlStateMsg> controlState;
    unique_ptr  <ControllerInfoMsg> controllerInfo;
    RobotMicroComms(unsigned timestep_us, unsigned single_message_timestep_us) :
            timer(make_unique<CommTimer>(timestep_us, MSG_WAIT_TIME_US, single_message_timestep_us)),
            controller_comm(new SerialCommunicator(string("Controller_serial"))),
            base_comm(make_unique<TCPCommunicator>("Base_TCP")),
            IMUDataInbox(IMUDataMsgID, *controller_comm),
            IMUInfoInbox(IMUInfoMsgID, *controller_comm),
            controlInbox(ControlStateMsgID, *controller_comm),
            controllerInfoInbox(ControllerInfoMsgID, *controller_comm),
            IMUDataOutbox(IMUDataMsgID, *base_comm),
            IMUInfoOutbox(IMUInfoMsgID, *base_comm),
            // controlOutbox(ControlStateMsgID, *base_comm),
            controllerInfoOutbox(ControllerInfoMsgID, *base_comm),
            IMUData(new IMUDataMsg({})),
            IMUInfo(new IMUInfoMsg({})),
            controlState{new ControlStateMsg({})},
            controllerInfo(new ControllerInfoMsg({}))
    {}
    void wait_receive_messages() {
        IMUDataInbox.clear();
        timer->wait_receive_message(IMUDataInbox, *IMUData);

        IMUDataOutbox.send(*IMUData);
        if (IMUInfoInbox.get_newest(*IMUInfo) >= 0) {
            IMUInfoOutbox.send(*IMUInfo);
        }
        if (controllerInfoInbox.get_newest(*controllerInfo) >= 0) {
            controllerInfoOutbox.send(*controllerInfo);
        }
    }
};


int main() {
    WalkerSettings settings("settings/settings.xml");
    unsigned timestep_us = static_cast<unsigned>(1e6 * settings.f({"General", "IMU_timestep"})
                                                 * (IMU_DATA_SKIP_EVERY + 1)  // downsample for display and wi-fi
                                                 * 1.0025);  // hack, was going too fast
    unsigned single_message_timestep_us = static_cast<unsigned>(1e6 * settings.f("General.main_timestep"));

    // auto timer = make_unique<CommTimer>(timestep_us, MSG_WAIT_TIME_US, single_message_timestep_us);

    RobotMicroComms microInterface{timestep_us, single_message_timestep_us};

    microInterface.base_comm->start_server(settings.f("General.state_send_port"));
    microInterface.controller_comm->flush_message_queue(settings.i("General.initial_flush_controller_queue"), true);

    int logger_skip_every = settings.f("Logger.skip_every");
    cout << "Timestep: " << timestep_us << " us\nPrint interval: " << timestep_us * (logger_skip_every + 1) << " us\n";

    while (true) {
        auto last_t = microInterface.IMUData->timestamp_us;
        microInterface.wait_receive_messages();

        stdlogger->log("t", microInterface.IMUData->timestamp_us);
        stdlogger->log("dt", microInterface.IMUData->timestamp_us - last_t);
        stdlogger->log("accel[3]", microInterface.IMUData->accel, 3);
//        stdlogger->log("gyro[3]", microInterface.IMUData->gyro, 3);
        stdlogger->log("unexpected comm data", microInterface.controller_comm->unexpected_bytes_in);
        stdlogger->print(logger_skip_every);
    }
}
