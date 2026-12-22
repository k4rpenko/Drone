#pragma once
#include "drone/Drone.h"

class DroneAction : public Drone {
public:
    void missionTakeoffAndLand(mjData* d);
};