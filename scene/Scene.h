#pragma once

#include <functional>
#include <string>

#include <mujoco/mujoco.h>

struct GLFWwindow;

class Scene {
public:
    using StepCallback = std::function<void(mjModel*, mjData*)>;
    using UiCallback = std::function<void(mjModel*, mjData*)>;

    void run(const StepCallback& onStep = nullptr, const UiCallback& onUi = nullptr);

    explicit Scene(const std::string& modelPath,
                   const std::string& title = "FirstRobots - MuJoCo C++",
                   int width = 1200,
                   int height = 800);
    ~Scene();

    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;

    bool isValid() const;
    mjModel* model() const { return model_; }
    mjData* data() const { return data_; }

    mjvCamera& camera() { return cam_; }

private:
    static void keyboardCallback(GLFWwindow* window, int key, int scancode, int act, int mods);
    static void mouseButtonCallback(GLFWwindow* window, int button, int act, int mods);
    static void mouseMoveCallback(GLFWwindow* window, double xpos, double ypos);
    static void scrollCallback(GLFWwindow* window, double xoffset, double yoffset);

    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;
    GLFWwindow* window_ = nullptr;

    mjvCamera cam_{};
    mjvOption opt_{};
    mjvScene scn_{};
    mjrContext con_{};

    bool buttonLeft_ = false;
    bool buttonMiddle_ = false;
    bool buttonRight_ = false;
    double lastX_ = 0.0;
    double lastY_ = 0.0;
    bool paused_ = false;

    float speed_ = 1.0f;
};
