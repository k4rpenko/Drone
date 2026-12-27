
#include "drone/DroneActions.h"

void DroneAction::missionTakeoffAndLand(mjData* d) {
    if (d->time < 3.0) {
        hoverAt(0.25, d);
    }
    else if (d->time < 6.0) {
        hoverAt(0.02, d);
    }
    else {
        setControls(0, 0, 0, 0);
        applyControls(d);
    }
}

void DroneAction::missionGoToBox(mjData* d, mjModel* block, float fast) {
	float distance = GetDistance(d, block);

	hoverAt(0.25, d);
	ChangeDiraction(d, block);

  //  if (d->qvel[5] == 0.0) 
  //  {
		//hoverTo(0.25, d, distance);
  //  }

	applyControls(d);
}


float DroneAction::GetDistance(mjData* d, mjModel* block) 
{
    int boxId = mj_name2id(block, mjOBJ_BODY, "obstacle");

	if (boxId == -1) return -1.0f;

	double dx = d->xpos[boxId * 3 + 0] - d->qpos[0];
	double dy = d->xpos[boxId * 3 + 1] - d->qpos[1];
	double dz = d->xpos[boxId * 3 + 2] - d->qpos[2];

	return static_cast<float>(sqrt(dx * dx + dy * dy + dz * dz));
}


void DroneAction::ChangeDiraction(mjData* d, mjModel* block)
{
    int boxId = mj_name2id(block, mjOBJ_BODY, "obstacle");
    if (boxId == -1) return;

    double dx = d->xpos[boxId * 3] - d->qpos[0];
    double dy = d->xpos[boxId * 3 + 1] - d->qpos[1];

    double w = d->qpos[3];
    double x = d->qpos[4];
    double y = d->qpos[5];
    double z = d->qpos[6];

    double targetYaw = atan2(dy, dx);
    double currentYaw = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    double error = atan2(sin(targetYaw - currentYaw), cos(targetYaw - currentYaw));

    double maxSpeed = 0.5;

    double kv = 30.0;

    // Відхилення кута в градусах
    double errorDeg = abs(error) * 180.0 / numbers::pi;

    // Поступове зменшення швидкості в межах 10 градусів
    double progress = clamp(errorDeg / 25.0, 0.0, 1.0);

    // Бажана кутова швидкість
    double targetSpeed = maxSpeed * progress;

    // Визначення напрямку повороту
    targetSpeed = copysign(targetSpeed, error);

    // Поточна кутова швидкість
    double currentSpeed = d->qvel[5];

    // Прискорення або гальмування
    double yawCmd = kv * (targetSpeed - currentSpeed);

    setYaw(static_cast<float>(-yawCmd));
}