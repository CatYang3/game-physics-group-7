#pragma once

#include "Scene.h"

class Scene3 : public Scene {
public:
    using Scene::simulateStep;

    void init() override;

    void simulateStep() override;

    void onDraw(Renderer &renderer) override;

    void onGUI() override;

private:
    void resolveCollision(RigidBody &bodyA, RigidBody &bodyB,
                          const glm::vec3 &collisionPoint,
                          const glm::vec3 &normal);

    float dt = 0.002f;
    int stepsPerFrame = 1; // how many physics updates happen per onDraw() call
    bool paused = false;
    float restitution = 1.0f; // c = 1.0 (elastic)
    bool hasCollided = false;
};