#pragma once
#include <mujoco/mujoco.h>
#include <algorithm>

using namespace std;

class Drone {
private:
    float fast;
    float Roll;
    float Pitch;
    float Yaw;

public:
    Drone();
    void setControls(float f, float r, float p, float y);
    void getControls(float& f, float& r, float& p, float& y) const;

    void setFast(float f);
    void setRoll(float r);
    void setPitch(float p);
    void setYaw(float y);

    void applyControls(mjData* d) const;

    void hoverAt(double targetZ, mjData* d);
    void hoverTo(double targetZ, mjData* d, double distance);
};