#include "Scene.h"

#include <iostream>
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

Scene::Scene(const std::string& modelPath, const std::string& title, int width, int height) {
    char error[1000] = "";
    model_ = mj_loadXML(modelPath.c_str(), nullptr, error, sizeof(error));
    if (!model_) {
        std::cerr << "Failed to load " << modelPath << ": " << error << "\n";
        return;
    }
    data_ = mj_makeData(model_);
    mj_forward(model_, data_);

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return;
    }

    window_ = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
    if (!window_) {
        std::cerr << "Failed to create GLFW window\n";
        glfwTerminate();
        return;
    }


    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);
    glfwSetWindowUserPointer(window_, this);

    mjv_defaultCamera(&cam_);
    mjv_defaultOption(&opt_);
    mjv_defaultScene(&scn_);
    mjr_defaultContext(&con_);


    mjv_makeScene(model_, &scn_, 2000);
    mjr_makeContext(model_, &con_, mjFONTSCALE_150);

    cam_.azimuth = 130.0;
    cam_.elevation = -25.0;
    cam_.distance = (model_->stat.extent > 0.01) ? 2.5 * model_->stat.extent : 3.0;
    cam_.lookat[0] = model_->stat.center[0];
    cam_.lookat[1] = model_->stat.center[1];
    cam_.lookat[2] = model_->stat.center[2];

    glfwSetKeyCallback(window_, keyboardCallback);
    glfwSetCursorPosCallback(window_, mouseMoveCallback);
    glfwSetMouseButtonCallback(window_, mouseButtonCallback);
    glfwSetScrollCallback(window_, scrollCallback);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window_, true);
    ImGui_ImplOpenGL3_Init("#version 130");
}

Scene::~Scene() {
    if (window_) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        mjv_freeScene(&scn_);
        mjr_freeContext(&con_);
        glfwDestroyWindow(window_);
        glfwTerminate();
    }
    if (data_) mj_deleteData(data_);
    if (model_) mj_deleteModel(model_);
}

bool Scene::isValid() const {
    return model_ != nullptr && data_ != nullptr && window_ != nullptr;
}

void Scene::run(const StepCallback& onStep, const UiCallback& onUi) {
    if (!isValid()) return;

    while (!glfwWindowShouldClose(window_)) {
        if (!paused_) {
            mjtNum simStart = data_->time;
            while (data_->time - simStart < 1.0 / 60.0 * speed_) {
                if (onStep) {
                    onStep(model_, data_);
                }
                mj_step(model_, data_);
            }
        }

        mjrRect viewport = { 0, 0, 0, 0 };
        glfwGetFramebufferSize(window_, &viewport.width, &viewport.height);

        //line drone
        mjv_updateScene(model_, data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
        // ... твій код бірюзової лінії ...
        mjr_render(viewport, &scn_, &con_);

        ImGui_ImplOpenGL3_NewFrame();

        //line drone
        mjv_updateScene(model_, data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);

        // Отримання позиції та орієнтації дрона
        mjtNum* pos = data_->qpos;
        mjtNum* quat = data_->qpos + 3;

        // Розрахунок вектора напрямку вперед (осі X дрона)
        mjtNum forward[3] = {
            1 - 2 * quat[2] * quat[2] - 2 * quat[3] * quat[3],
            2 * quat[1] * quat[2] + 2 * quat[0] * quat[3],
            2 * quat[1] * quat[3] - 2 * quat[0] * quat[2]
        };

        // Кінцева точка лінії на відстані 1 метр
        mjtNum to[3];
        for (int i = 0; i < 3; ++i) {
            to[i] = pos[i] + forward[i] * 1.0;
        }

        // Малювання лінії напрямку
        if (scn_.ngeom < scn_.maxgeom) {
            mjvGeom* g = scn_.geoms + scn_.ngeom;
            float rgba[4] = { 0.0f, 1.0f, 0.5f, 1.0f };
            mjv_initGeom(g, mjGEOM_LINE, nullptr, nullptr, nullptr, rgba);
            mjv_connector(g, mjGEOM_LINE, 5.0, pos, to);
            scn_.ngeom++;
        }

        mjr_render(viewport, &scn_, &con_);


        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        ImGui::Begin("Simulation");
        if (ImGui::Button(paused_ ? "Run" : "Pause")) paused_ = !paused_;
        ImGui::SameLine();
        if (ImGui::Button("Reset")) {
            mj_resetData(model_, data_);
            mj_forward(model_, data_);
        }
        ImGui::SliderFloat("Speed", &speed_, 0.1f, 2.0f);
        ImGui::Text("Time: %.2f s", data_->time);

        if (onUi) {
            ImGui::Separator();
            onUi(model_, data_);
        }
        ImGui::End();

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window_);
        glfwPollEvents();
    }
}

void Scene::keyboardCallback(GLFWwindow* window, int key, int /*scancode*/, int act, int /*mods*/) {
    if (act != GLFW_PRESS) return;
    auto* self = static_cast<Scene*>(glfwGetWindowUserPointer(window));
    if (!self) return;

    if (key == GLFW_KEY_BACKSPACE) {
        mj_resetData(self->model_, self->data_);
        mj_forward(self->model_, self->data_);
    } else if (key == GLFW_KEY_SPACE) {
        self->paused_ = !self->paused_;
    } else if (key == GLFW_KEY_ESCAPE) {
        glfwSetWindowShouldClose(window, GLFW_TRUE);
    }
}

void Scene::mouseButtonCallback(GLFWwindow* window, int /*button*/, int /*act*/, int /*mods*/) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    auto* self = static_cast<Scene*>(glfwGetWindowUserPointer(window));
    if (!self) return;

    self->buttonLeft_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
    self->buttonMiddle_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
    self->buttonRight_ = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
    glfwGetCursorPos(window, &self->lastX_, &self->lastY_);
}

void Scene::mouseMoveCallback(GLFWwindow* window, double xpos, double ypos) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    auto* self = static_cast<Scene*>(glfwGetWindowUserPointer(window));
    if (!self || (!self->buttonLeft_ && !self->buttonMiddle_ && !self->buttonRight_)) return;

    double dx = xpos - self->lastX_;
    double dy = ypos - self->lastY_;
    self->lastX_ = xpos;
    self->lastY_ = ypos;

    int width = 0, height = 0;
    glfwGetWindowSize(window, &width, &height);
    if (height <= 0) return;

    bool modShift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                     glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

    mjtMouse action;
    if (self->buttonRight_) {
        action = modShift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    } else if (self->buttonLeft_) {
        action = modShift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    } else {
        action = mjMOUSE_ZOOM;
    }

    mjv_moveCamera(self->model_, action, dx / height, dy / height, &self->cam_);
}

void Scene::scrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    auto* self = static_cast<Scene*>(glfwGetWindowUserPointer(window));
    if (!self) return;

    mjv_moveCamera(self->model_, mjMOUSE_ZOOM, 0.0, -0.05 * yoffset, &self->cam_);
}
