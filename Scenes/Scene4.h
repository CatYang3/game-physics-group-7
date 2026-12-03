#pragma once

#include "Scene.h"

class Scene4 : public Scene {
public:
    using Scene::simulateStep;
    using Scene::resolveCollision;

    void init() override;
    void simulateStep() override;
    void onDraw(Renderer& renderer) override;
    void onGUI() override;

private:
    // Simulation parameters
    float dt = 0.002f;
    int stepsPerFrame = 8;
    bool paused = false;
    float restitution = 1.0f; // Slightly damped so boxes do not bounce indefinitely

    // Gravity
    bool enableGravity = true;
    float gravityY = -9.81f;

    // Interaction (keyboard forces applied to the selected box)
    int selectedBody = 0;
    float keyForce = 15.0f;
    bool forceAtCenter = false;
    glm::vec3 lastForce = glm::vec3(0.0f);
};