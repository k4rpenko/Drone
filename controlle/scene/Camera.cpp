#include "scene/Camera.h"


void Camera::FocusCamera(mjvCamera& cam, mjData* d)
{
	cam.lookat[0] = d->qpos[0];
	cam.lookat[1] = d->qpos[1];
	cam.lookat[2] = d->qpos[2];

	cam.distance = 0.5;
}