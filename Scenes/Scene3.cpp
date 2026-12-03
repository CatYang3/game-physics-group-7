#include "Scene3.h"
#include "util/CollisionDetection.h"
#include "util/CollisionInfo.h"
#include <imgui.h>
#include <glm/gtc/matrix_transform.hpp>
#include <iostream>
#include <algorithm>

void Scene3::init() {
    bodies.clear();
    hasCollided = false;

    float mass = 1.0f;
    glm::vec3 extent(1.0f, 1.0f, 1.0f);

    // Box A: rotated 45 deg around Z, then 45 deg around Y so strictly ONE corner leads in +X
    RigidBody boxA;
    glm::quat rotZ = glm::angleAxis(glm::radians(45.0f), glm::vec3(0.0f, 0.0f, 1.0f));
    glm::quat rotY = glm::angleAxis(glm::radians(45.0f), glm::vec3(0.0f, 1.0f, 0.0f));
    glm::quat rA = rotY * rotZ; // this ensures that the rotation around Z is applied before the rotation around Y

    initializeBox(boxA, mass, extent,
                  glm::vec3(-1.6f, 0.2f, 0.2f),
                  glm::vec3(2.0f, 0.0f, 0.0f),
                  rA, glm::vec3(0.0f));
    bodies.push_back(boxA);

    // Box B: stationary unrotated target at origin
    RigidBody boxB;
    glm::quat rB(1.0f, 0.0f, 0.0f, 0.0f);

    initializeBox(boxB, mass, extent,
                  glm::vec3(0.0f),
                  glm::vec3(0.0f),
                  rB, glm::vec3(0.0f));
    bodies.push_back(boxB);
}

void Scene3::simulateStep() {
    if (paused || bodies.size() < 2) return;

    for (int s = 0; s < stepsPerFrame; ++s) {
        // 1. Advance rigid bodies
        for (auto &body: bodies) {
            Scene::simulateStep(body, dt);
        }

        // 2. Build model matrices (Translate * Rotate * Scale) for SAT collision check
        auto buildTransform = [](const RigidBody &b) {
            glm::mat4 T = glm::translate(glm::mat4(1.0f), b.x_cm);
            glm::mat4 R = glm::mat4_cast(b.r);
            glm::mat4 S = glm::scale(glm::mat4(1.0f), b.extent);
            return T * R * S;
        };

        glm::mat4 worldFromObjA = buildTransform(bodies[0]);
        glm::mat4 worldFromObjB = buildTransform(bodies[1]);

        // 3. Check collision and resolve
        // 3. Check collision and resolve
        CollisionInfo info = collisionTools::checkCollisionSAT(worldFromObjA, worldFromObjB);
        if (info.isColliding) {
            if (resolveCollision(&bodies[0], &bodies[1], info.collisionPointWorld, info.normalWorld, restitution) && !hasCollided) {
                hasCollided = true;
                std::cout << "=== Scene 3: Collision Detected ===\n";
                std::cout << "Collision Point: (" << info.collisionPointWorld.x << ", " << info.collisionPointWorld.y << ", " << info.collisionPointWorld.z << ")\n";
                std::cout << "Normal (B -> A): (" << info.normalWorld.x << ", " << info.normalWorld.y << ", " << info.normalWorld.z << ")\n";
                std::cout << "Box A post v_cm: (" << bodies[0].v_cm.x << ", " << bodies[0].v_cm.y << ", " << bodies[0].v_cm.z << ")\n";
                std::cout << "Box A post L:    (" << bodies[0].L.x << ", " << bodies[0].L.y << ", " << bodies[0].L.z << ")\n";
                std::cout << "Box A post w:    (" << bodies[0].w.x << ", " << bodies[0].w.y << ", " << bodies[0].w.z << ")\n";
                std::cout << "Box B post v_cm: (" << bodies[1].v_cm.x << ", " << bodies[1].v_cm.y << ", " << bodies[1].v_cm.z << ")\n";
                std::cout << "Box B post L:    (" << bodies[1].L.x << ", " << bodies[1].L.y << ", " << bodies[1].L.z << ")\n";
                std::cout << "Box B post w:    (" << bodies[1].w.x << ", " << bodies[1].w.y << ", " << bodies[1].w.z << ")\n";
            }
        }
    }
}

void Scene3::onDraw(Renderer &renderer) {
    Scene::onDraw(renderer);

    if (bodies.size() >= 1) {
        renderer.drawCube(bodies[0].x_cm, bodies[0].r, bodies[0].extent, glm::vec4(0.2f, 0.7f, 1.0f, 1.0f));
    }
    if (bodies.size() >= 2) {
        renderer.drawCube(bodies[1].x_cm, bodies[1].r, bodies[1].extent, glm::vec4(1.0f, 0.5f, 0.2f, 1.0f));
    }
}

void Scene3::onGUI() {
    ImGui::Begin("Scene 3: Collision");
    ImGui::InputFloat("dt", &dt, 0.0005f, 0.005f, "%.5f");
    dt = std::max(dt, 1e-5f);
    ImGui::SliderInt("Steps per Frame", &stepsPerFrame, 1, 20);
    ImGui::SliderFloat("Restitution (c)", &restitution, 0.0f, 1.0f);
    ImGui::Checkbox("Pause", &paused);
    ImGui::SameLine();
    if (ImGui::Button("Reset")) init();

    for (size_t i = 0; i < bodies.size(); ++i) {
        ImGui::Separator();
        ImGui::Text("Box %zu", i);
        ImGui::Text("x_cm: %.3f %.3f %.3f", bodies[i].x_cm.x, bodies[i].x_cm.y, bodies[i].x_cm.z);
        ImGui::Text("v_cm: %.3f %.3f %.3f", bodies[i].v_cm.x, bodies[i].v_cm.y, bodies[i].v_cm.z);
        ImGui::Text("w:    %.3f %.3f %.3f", bodies[i].w.x, bodies[i].w.y, bodies[i].w.z);
        ImGui::Text("L:    %.3f %.3f %.3f", bodies[i].L.x, bodies[i].L.y, bodies[i].L.z);
    }
    ImGui::End();
}