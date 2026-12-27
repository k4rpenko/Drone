/*
	drone
	0 - fast
	1 - Roll
	2 - Pitch
	3 - Yaw

	d->ctrl[0] — газ / тяга вгору (для зависання ≈ 0.26487, для зльоту 0.27–0.30)
	d->ctrl[1] — крен вліво/вправо (щоб летіти рівно — став 0.0)
	d->ctrl[2] — тангаж вперед/назад (щоб летіти рівно — став 0.0)
	d->ctrl[3] — поворот навколо своєї осі (щоб не крутився — став 0.0)
*/

#include "drone/Drone.h"

Drone::Drone() : fast(0), Roll(0), Pitch(0), Yaw(0) {}

void Drone::setControls(float f, float r, float p, float y) {
    fast = f;
    Roll = r;
    Pitch = p;
    Yaw = y;
}

void Drone::getControls(float& f, float& r, float& p, float& y) const {
    f = fast;
    r = Roll;
    p = Pitch;
    y = Yaw;
}

void Drone::setFast(float f) { fast = f; }
void Drone::setRoll(float r) { Roll = r; }
void Drone::setPitch(float p) { Pitch = p; }
void Drone::setYaw(float y) { Yaw = y; }

void Drone::applyControls(mjData* d) const {
    d->ctrl[0] = fast;
    d->ctrl[1] = Roll;
    d->ctrl[2] = Pitch;
    d->ctrl[3] = Yaw;
}

void Drone::hoverAt(double targetZ, mjData* d) {
    double z = d->qpos[2];
    double vz = d->qvel[2];
    double error = targetZ - z;

    fast = static_cast<float>(0.26487 + 0.4 * error - 0.2 * vz);
    Roll = 0.0f;
    Pitch = 0.0f;
    Yaw = 0.0f;

    applyControls(d);
}

void Drone::hoverTo(double targetZ, mjData* d, double distance) {
    double z = d->qpos[2];
    double vz = d->qvel[2];
    double error = targetZ - z;

    fast = static_cast<float>(0.26487 + 0.4 * error - 0.2 * vz);
    Roll = 0.0f;
    Pitch = 0.0f;
    Yaw = 0.0f;

    applyControls(d);
}