#pragma once
#include <mujoco/mujoco.h>


class Camera {
private:

public:
	void FocusCamera(mjvCamera& cam, mjData* d);
};