#include "FirstRobots.h"
#include "scene/Scene.h"
#include "drone/Drone.h"
#include "drone/ActionsDrone.h"
#include <imgui.h>

int main() {
    Scene scene("models/bitcraze_crazyflie_2/scene.xml", "Crazyflie 2 - MuJoCo C++");
    if (!scene.isValid()) {
        return 1;
    }

    Drone drone;
    float targetZ = 1.0f;

    scene.run(
        [&](mjModel* m, mjData* d) {
            drone.hoverAt(targetZ, d);
        },
        [&](mjModel* m, mjData* d) {
            ImGui::SliderFloat("Target Z", &targetZ, 0.1f, 3.0f);
            ImGui::Text("Height z: %.3f m", d->qpos[2]);
        }
    );

    return 0;
}
