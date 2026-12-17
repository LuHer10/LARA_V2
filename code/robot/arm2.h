#ifndef _ARM2_H_
#define _ARM2_H_

#include "steadywin2.h"
#include "GIM6010.h"
#include "socketcan.h"
#include <atomic>
#include <iostream>

using namespace steadywin2;

#define BIG_ID 11
#define MEDIUM_ID 2
#define SMALL_ID 1

class Arm
{
private:
    SocketCAN* can;

    Motor *smallMotor;
    Motor *mediumMotor;
    GIM6010 *bigMotor;
    
    std::atomic<float> m1, m2, m3;
    std::atomic<float> q1, q2, q3;

    float l1, l2, l3;

    std::atomic<float> x, y, th;

public:
    Arm(float l1, float l2, float l3)
    {
        this->l1 = l1;
        this->l2 = l2;
        this->l3 = l3;

        smallMotor = new Motor(can, SMALL_ID);
        mediumMotor = new Motor(can, MEDIUM_ID);
        smallMotor->init();
        mediumMotor->init();

        smallMotor->stop();
        mediumMotor->stop();

        smallMotor->position_rad(m3);
        mediumMotor->position_rad(m2);

        std::cout << "m3: " << m3.load() << " , m2: " << m2.load() << " \n";

    }

};

#endif