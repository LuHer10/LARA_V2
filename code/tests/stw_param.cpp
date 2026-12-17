#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <cmath>
#include <memory>
#include <stdexcept>

#include "../robot/steadywin.h"
#include "../robot/arm.h"


int main() {

    SocketCAN can("can0");
    bool canOk = can.open();
    if (!canOk) {
        std::cerr << "Failed to open CAN: running base only, arm disabled\n";
    } else {
        std::cout << "CAN OK\n";
        can.setNonBlocking(true);
    }

    Steadywin motor(&can, SMALL_ID, GIM3505_8);

    //motor.set_KP_position(10);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    //motor.refresh_config();

    std::cout << "KP current: " << motor.get_KP_current() << "\n";
    std::cout << "KI current: " << motor.get_KI_current() << "\n";
    std::cout << "KP position: " << motor.get_KP_position() << "\n";
    std::cout << "KI position: " << motor.get_KI_position() << "\n";
    std::cout << "KD position: " << motor.get_KD_position() << "\n";
    std::cout << "KP speed: " << motor.get_KP_speed() << "\n";
    std::cout << "KI speed: " << motor.get_KI_speed() << "\n";

    return 0;
}
