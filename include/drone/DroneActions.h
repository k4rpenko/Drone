#pragma once

#include "drone/Drone.h"
#include <algorithm>
#include <cmath>
#include <numbers>

using namespace std;

enum InPosition
{
	proces,
	on,
	end_proc,
};

class DroneAction : public Drone {
public:
	bool rotationFinished = false;
	InPosition ActionProces = proces;

    void missionTakeoffAndLand(mjData* d);
	void missionGoToBox(mjData* d, mjModel* block, float fast);
	float GetDistance(mjData* d, int objectId);
	bool ChangeDiraction(mjData* d, int objectId);
	bool GoTo(mjData* d, double error_x, double error_y, double error_z);
};