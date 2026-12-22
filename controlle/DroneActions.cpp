
#include "drone/ActionsDrone.h"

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