#pragma once

#include "Scene.h"

class Scene2 : public Scene {
public:
    using Scene::simulateStep;

    void init() override;

    void simulateStep() override;

    void onDraw(Renderer &renderer) override;

    void onGUI() override;

private:
    // Simulation parameter
    float dt = 0.01f;
    int stepsPerFrame = 1;
    bool paused = false;

    // Keyboard controls
    float keyForce = 5.0f;
    bool forceAtCenter = false; // true: force in center of mass (translation only)
    glm::vec3 lastForce = glm::vec3(0.0f);
};