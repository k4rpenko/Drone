#include "FirstRobots.h"
#include "scene/Scene.h"
#include "drone/Drone.h"
#include "drone/ActionsDrone.h"

int main() {
    Scene scene("models/bitcraze_crazyflie_2/scene.xml", "Crazyflie 2 - MuJoCo C++");
    if (!scene.isValid()) {
        return 1;
    }

    Drone drone;
    DroneAction droneAction;

    scene.run([&droneAction](mjModel* m, mjData* d) {
        droneAction.missionTakeoffAndLand(d);
    });

    return 0;
}