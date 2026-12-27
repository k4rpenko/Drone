#include "FirstRobots.h"
#include "scene/Scene.h"
#include "drone/Drone.h"
#include "drone/DroneActions.h"
#include <imgui.h>
#include <scene/Camera.h>

int main() {
    Scene scene("models/bitcraze_crazyflie_2/scene.xml", "MuJoCo C++");
    if (!scene.isValid()) {
        return 1;
    }

    Drone drone;
    DroneAction droneAction;
    Camera camera;


    float targetZ = 1.0f;

    scene.run(
        [&](mjModel* m, mjData* d) {
            camera.FocusCamera(scene.camera(), d);

            // drone.hoverAt(targetZ, d);
			droneAction.missionGoToBox(d, scene.model(), 1.0f);
        },
        [&](mjModel* m, mjData* d) {
            ImGui::SliderFloat("Target Z", &targetZ, 0.1f, 3.0f);
            ImGui::Text("Height z: %.3f m", d->qpos[2]);
            ImGui::Text("Speed: %.3f m/s", d->qvel[2]);
            ImGui::Text("rotation speed z: %.3f rad/s", d->qvel[5]);
        }
    );

    return 0;
}
