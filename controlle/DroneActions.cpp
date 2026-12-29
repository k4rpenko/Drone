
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

void DroneAction::missionGoToBox(mjData* d, mjModel* block, float fast)
{
    if (d->time == 0.0)
        rotationFinished = false;

    int boxId = mj_name2id(block, mjOBJ_BODY, "obstacle");

    if (boxId < 0) return;
    if (block->body_geomnum[boxId] == 0) return;

    int geomId = block->body_geomadr[boxId];

    double halfHeight = block->geom_size[geomId * 3 + 2];

    double dx = d->xpos[boxId * 3 + 0];
    double dy = d->xpos[boxId * 3 + 1];
    double dz = d->geom_xpos[geomId * 3 + 2] + halfHeight + 0.1;

    if (ActionProces == proces)
    {
        if (!rotationFinished)
        {
            hoverAt(dz, d);
            rotationFinished = ChangeDiraction(d, boxId);
        }
        else if (rotationFinished)
        {
            setYaw(0.0f);
            bool res = GoTo(d, dx, dy, dz);
            if (res) ActionProces = on;
        }
    }

    if (ActionProces == on)
    {
        ActionProces = end_proc;
        hoverAt(0, d);
    }

    applyControls(d);
}


float DroneAction::GetDistance(mjData* d, int objectId)
{
	if (objectId == -1) return -1.0f;

	double dx = d->xpos[objectId * 3 + 0] - d->qpos[0];
	double dy = d->xpos[objectId * 3 + 1] - d->qpos[1];
	double dz = d->xpos[objectId * 3 + 2] - d->qpos[2];

	return static_cast<float>(sqrt(dx * dx + dy * dy + dz * dz));
}


bool DroneAction::GoTo(mjData* d, double error_x, double error_y, double error_z)
{
    // =====================================================
    // 1. ПАРАМЕТРИ КЕРУВАННЯ
    // =====================================================

    // Фізичні параметри Crazyflie
    constexpr double mass           = 0.027; // кг
    constexpr double gravity        = 9.81;  // м/с²
    constexpr double maxThrust      = 0.35;  // Н

    // Горизонтальний рух
    constexpr double maxSpeed       = 2.0;  // м/с на кожну вісь
    constexpr double brakeAccel     = 0.5;  // м/с²
    constexpr double maxTilt        = 0.25; // рад ≈ 14.32°

    // Регулятори позиції та швидкості
    constexpr double kp             = 1.5;
    constexpr double kvFly          = 0.4;

    // PD-регулятор Pitch
    constexpr double kpPitch        = 25.0;
    constexpr double kdPitch        = 3.5;

    // PD-регулятор Roll
    constexpr double kpRoll         = 25.0;
    constexpr double kdRoll         = 3.5;

    // PD-регулятор висоти Z
    constexpr double kpZ            = 4.0;
    constexpr double kdZ            = 1.5;

    // Допустимі похибки завершення польоту
    constexpr double distanceTolerance = 0.02; // м
    constexpr double speedTolerance    = 0.01; // м/с


    // =====================================================
    // 2. ПОТОЧНИЙ СТАН ДРОНА
    // =====================================================

    // Поточна позиція
    double posX = d->qpos[0];
    double posY = d->qpos[1];
    double posZ = d->qpos[2];

    // Кватерніон орієнтації
    // q = (w, x, y, z)
    // w² + x² + y² + z² = 1
    double w = d->qpos[3];
    double x = d->qpos[4];
    double y = d->qpos[5];
    double z = d->qpos[6];

    // Лінійні швидкості (м/с)
    double vx = d->qvel[0];
    double vy = d->qvel[1];
    double vz = d->qvel[2];

    // Кутові швидкості (рад/с)
    double rollSpeed  = d->qvel[3];
    double pitchSpeed = d->qvel[4];

    // Перетворення кватерніона в кути Ейлера
    // φ — Roll, θ — Pitch, ψ — Yaw

    // φ = atan2(2(wx + yz), 1 - 2(x² + y²))
    double roll = atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y)
    );

    // θ = arcsin(2(wy - zx))
    double pitch = asin(clamp(
        2.0 * (w * y - z * x),
        -1.0,
        1.0
    ));

    // ψ = atan2(2(wz + xy), 1 - 2(y² + z²))
    double yaw = atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z)
    );


    // =====================================================
    // 3. ПОХИБКА ПОЗИЦІЇ ТА ШВИДКІСТЬ
    // =====================================================

    // ΔP = P_target - P_current
    double dx = error_x - posX;
    double dy = error_y - posY;
    double dz = error_z - posZ;

    // Евклідова горизонтальна відстань
    // D = √(dx² + dy²)
    double distance = sqrt(dx * dx + dy * dy);

    // Модуль горизонтальної швидкості
    // V = √(Vx² + Vy²)
    double speed = sqrt(vx * vx + vy * vy);


    // =====================================================
    // 4. ПЕРЕТВОРЕННЯ У ЛОКАЛЬНІ КООРДИНАТИ
    // =====================================================

    double cosYaw = cos(yaw);
    double sinYaw = sin(yaw);

    // Поворот вектора на кут -ψ
    //
    // V_forward = Vx*cos(ψ) + Vy*sin(ψ)
    // V_left    = -Vx*sin(ψ) + Vy*cos(ψ)

    double vForward =  vx * cosYaw + vy * sinYaw;
    double vLeft    = -vx * sinYaw + vy * cosYaw;

    // Проєкція похибки позиції на локальні осі
    //
    // e_forward = dx*cos(ψ) + dy*sin(ψ)
    // e_left    = -dx*sin(ψ) + dy*cos(ψ)

    double errorForward =  dx * cosYaw + dy * sinYaw;
    double errorLeft    = -dx * sinYaw + dy * cosYaw;


    // =====================================================
    // 5. ГАЛЬМІВНИЙ ШЛЯХ І БАЖАНА ШВИДКІСТЬ
    // =====================================================

    // Формула гальмівного шляху з напрямком
    // S = V * |V| / (2 * a)

    double stopForward =
        vForward * abs(vForward) / (2.0 * brakeAccel);

    double stopLeft =
        vLeft * abs(vLeft) / (2.0 * brakeAccel);

    // P-регулятор позиції
    // V_target = Kp * (e_position - S)

    double targetVForward = clamp(kp * errorForward, -maxSpeed, maxSpeed);
    double targetVLeft    = clamp(kp * errorLeft,    -maxSpeed, maxSpeed);

    // Похибка швидкості
    // e_v = V_target - V_current

    double speedErrorForward = targetVForward - vForward;
    double speedErrorLeft    = targetVLeft - vLeft;


    // =====================================================
    // 6. РОЗРАХУНОК БАЖАНИХ КУТІВ
    // =====================================================

    // P-регулятор швидкості
    //
    // θ_target = Kv * e_forward
    // φ_target = -Kv * e_left

    double targetPitch = clamp(
        kvFly * speedErrorForward,
        -maxTilt,
        maxTilt
    );

    double targetRoll = clamp(
        -kvFly * speedErrorLeft,
        -maxTilt,
        maxTilt
    );


    // =====================================================
    // 7. PD-РЕГУЛЯТОРИ PITCH ТА ROLL
    // =====================================================

    // Загальна формула PD-регулятора
    //
    // e = angle_target - angle_current
    // P = Kp * e
    // D = -Kd * ω
    // u = P + D


    // ---------------- PITCH ----------------

    double pitchError = targetPitch - pitch;

    double pPitch =  kpPitch * pitchError;
    double dPitch = -kdPitch * pitchSpeed;

    double pitchCmd = clamp(
        pPitch + dPitch,
        -1.0,
        1.0
    );


    // ---------------- ROLL ----------------

    double rollError = targetRoll - roll;

    double pRoll =  kpRoll * rollError;
    double dRoll = -kdRoll * rollSpeed;

    double rollCmd = clamp(
        pRoll + dRoll,
        -1.0,
        1.0
    );


    // =====================================================
    // 8. PD-РЕГУЛЯТОР ВИСОТИ ТА КОМПЕНСАЦІЯ ТЯГИ
    // =====================================================

    // Бажане вертикальне прискорення
    // az = Kp * dz - Kd * Vz

    double accelZ = kpZ * dz - kdZ * vz;

    // Другий закон Ньютона
    //
    // Fz - mg = m * az
    // Fz = m * (g + az)
    //
    // Компенсація нахилу:
    // Fz = F * cos(θ) * cos(φ)
    //
    // F = m * (g + az) / (cos(θ) * cos(φ))

    double thrust =
        mass * (gravity + accelZ) / (cos(pitch) * cos(roll));

    thrust = clamp(thrust, 0.0, maxThrust);


    // =====================================================
    // 9. ПЕРЕДАЧА КОМАНД І ПЕРЕВІРКА ЗАВЕРШЕННЯ
    // =====================================================

    // Мінуси компенсують від'ємний gear актуаторів.
    setPitch(static_cast<float>(-pitchCmd));
    setRoll(static_cast<float>(-rollCmd));
    setFast(static_cast<float>(thrust));

    // Перевірка досягнення заданої точки
    //
    // D    < ε_distance
    // V    < ε_speed
    // |dz| < ε_distance
    // |Vz| < ε_speed

    return distance < distanceTolerance &&
           speed < speedTolerance &&
           abs(dz) < distanceTolerance &&
           abs(vz) < speedTolerance;
}

bool DroneAction::ChangeDiraction(mjData* d, int objectId)
{
    // Перевірка існування об'єкта
    if (objectId == -1) return false;

    // =====================================================
    // 1. ВИЗНАЧЕННЯ НАПРЯМКУ ДО ЦІЛІ
    // =====================================================

    // Вектор напрямку до цілі у площині XY
    // ΔP = P_target - P_current
    //
    // dx = X_target - X_current
    // dy = Y_target - Y_current
    double dx = d->xpos[objectId * 3] - d->qpos[0];
    double dy = d->xpos[objectId * 3 + 1] - d->qpos[1];

    // Кватерніон поточної орієнтації дрона
    // q = (w, x, y, z)
    double w = d->qpos[3];
    double x = d->qpos[4];
    double y = d->qpos[5];
    double z = d->qpos[6];

    // Бажаний кут Yaw
    // ψ_target = atan2(dy, dx)
    //
    // atan2 визначає кут вектора відносно осі X.
    double targetYaw = atan2(dy, dx);

    // Поточний кут Yaw із кватерніона
    //
    // ψ_current = atan2(
    //     2 * (w*z + x*y),
    //     1 - 2 * (y² + z²)
    // )
    double currentYaw = atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z)
    );

    // Нормалізація кутової похибки
    // e = ψ_target - ψ_current
    // e_normalized = atan2(sin(e), cos(e))
    //
    // -π ≤ e_normalized ≤ π
    //
    // Дозволяє вибирати найкоротший напрямок повороту
    double error = atan2(
        sin(targetYaw - currentYaw),
        cos(targetYaw - currentYaw)
    );

    // =====================================================
    // 2. ПАРАМЕТРИ КЕРУВАННЯ
    // =====================================================

    constexpr double maxSpeed = 2.0; // Максимальна кутова швидкість (рад/с)

    constexpr double drive = 0.5;         // Максимальний розгін — 50%
    constexpr double brake = drive * 2.0; // Максимальне гальмування — 100%

    constexpr double kp = 25.0; // Коефіцієнт регулятора кута
    constexpr double kv = 15.0; // Коефіцієнт регулятора швидкості

    // =====================================================
    // 3. ДИНАМІКА ОБЕРТАЛЬНОГО РУХУ
    // =====================================================

    // Другий закон Ньютона для обертального руху
    //
    // M = I * α
    // α = M / I
    //
    // M — крутний момент (Н·м)
    // I — момент інерції (кг·м²)
    // α — кутове прискорення (рад/с²)
    //
    // M_max = 0.0002 Н·м
    // I_z = 3.2347e-5 кг·м²
    //
    // α_brake = brake * M_max / I_z
    // α_brake ≈ 6.18 рад/с²
    //
    // Фізичні параметри взяті з cf2.xml.
    constexpr double brakeAccel = brake * (0.0002 / 3.2347e-5);

    // Поточна кутова швидкість навколо локальної осі Z
    // ω_z (рад/с)
    double speed = d->qvel[5];

    // =====================================================
    // 4. РОЗРАХУНОК КУТОВОГО ГАЛЬМІВНОГО ШЛЯХУ
    // =====================================================

    // Рівняння кінематики обертального руху
    //
    // ω_final² = ω_initial² - 2 * α * θ
    //
    // При повній зупинці ω_final = 0:
    // θ_stop = ω² / (2 * α)
    //
    // Зберігаємо напрямок обертання:
    // θ_stop = ω * |ω| / (2 * α)
    //
    // θ_stop — кут до повної зупинки (рад)
    double stopAngle = speed * abs(speed) / (2.0 * brakeAccel);

    // =====================================================
    // 5. БАЖАНА КУТОВА ШВИДКІСТЬ
    // =====================================================

    // P-регулятор кута з компенсацією гальмівного шляху
    //
    // ω_target = Kp * (e - θ_stop)
    //
    // e — залишковий кут до цілі
    // θ_stop — прогнозований кут до зупинки
    //
    // -maxSpeed ≤ ω_target ≤ maxSpeed
    double targetSpeed = clamp(
        kp * (error - stopAngle),
        -maxSpeed,
        maxSpeed
    );

    // Похибка кутової швидкості
    // Δω = ω_target - ω_current
    double delta = targetSpeed - speed;

    // =====================================================
    // 6. ВИБІР РОЗГОНУ АБО ГАЛЬМУВАННЯ
    // =====================================================

    // Перевірка напрямку поточного обертання
    // та необхідної зміни швидкості:
    //
    // ω * Δω < 0 — гальмування
    // ω * Δω > 0 — розгін
    // Δω = 0 — швидкість досягнута
    //
    // Гальмування вдвічі сильніше за розгін
    double power = speed * delta < 0 ? brake : drive;

    // =====================================================
    // 7. КЕРУВАННЯ АКТУАТОРОМ YAW
    // =====================================================

    // P-регулятор кутової швидкості
    // u = Kv * Δω
    //
    // Команда актуатора:
    // yawCmd = -power * clamp(u, -1, 1)
    //
    // Мінус компенсує від'ємний gear у cf2.xml.
    setYaw(static_cast<float>(
        -power * clamp(kv * delta, -1.0, 1.0)
    ));

    // =====================================================
    // 8. ПЕРЕВІРКА ЗАВЕРШЕННЯ ПОВОРОТУ
    // =====================================================

    constexpr double epsilon = 1e-8;

    return abs(error) < epsilon;
}