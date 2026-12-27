#pragma once

#include "drone/Drone.h"
#include <algorithm>
#include <cmath>
#include <numbers>

using namespace std;

class DroneAction : public Drone {
public:
    void missionTakeoffAndLand(mjData* d);
	void missionGoToBox(mjData* d, mjModel* block, float fast);
	float GetDistance(mjData* d, mjModel* block);
	void ChangeDiraction(mjData* d, mjModel* block);
};