#include "socketcan.h"
#include <iostream>
#include <thread>
#include <mutex>
#include <chrono>
#include <stdint.h>
#include <string.h>
#include "steadywin.h"
#include <stdio.h>


int main() {
    SocketCAN can("can0");

    if (!can.open()) {
        std::cerr << "Failed to open CAN\n";
        return 1;
    }

    can.setNonBlocking(true);

    //Steadywin m1(&can, 0x02, GIM4310_36);
    Steadywin m1(&can, 0x01, GIM3505_8);

    //m1.start_motor();
    m1.stop_motor();

    //m1.pos_control_rad(6.0f, 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    //while (true) {
        
    float current_angle = m1.get_position_rad(); // Get the current position in degrees
    std::cout << current_angle << "\n";
        //m1.start_motor();
        //m1.pos_control_deg(angle);
        //std::this_thread::sleep_for(std::chrono::milliseconds(500));
        //m1.stop_motor();
    //}

    //pos_thread.join();
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    m1.stop_motor();

    return 0;

}
