#include "Scene4.h"
#include "util/CollisionDetection.h"
#include "util/CollisionInfo.h"
#include <imgui.h>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>

void Scene4::init() {
    bodies.clear();
    lastForce = glm::vec3(0.0f);

    // ---------------------------------------------------------
    // 4 Dynamic Boxes (indices 0..3)
    // ---------------------------------------------------------
    {
        RigidBody box0;
        glm::quat r0 = glm::normalize(glm::quat(glm::vec3(0.0f)));//glm::angleAxis(glm::radians(25.0f), glm::normalize(glm::vec3(1.0f, 0.0f, 0.0f)));
        initializeBox(box0, 1.0f, glm::vec3(0.7f, 0.7f, 0.7f),
                      glm::vec3(-0.7f, 0.5f, -0.3f), glm::vec3(0.8f, 0.0f, 0.2f),
                      r0, glm::vec3(0.0f));
        bodies.push_back(box0);
    }
    {
        RigidBody box1;
        glm::quat r1 = glm::angleAxis(glm::radians(-35.0f), glm::normalize(glm::vec3(0.2f, 1.0f, 0.4f)));
        initializeBox(box1, 1.5f, glm::vec3(0.9f, 0.5f, 0.6f),
                      glm::vec3(0.6f, 1.1f, 0.2f), glm::vec3(-0.6f, 0.0f, -0.1f),
                      r1, glm::vec3(0.0f));
        bodies.push_back(box1);
    }
    {
        RigidBody box2;
        glm::quat r2 = glm::angleAxis(glm::radians(45.0f), glm::normalize(glm::vec3(0.0f, 0.3f, 1.0f)));
        initializeBox(box2, 0.8f, glm::vec3(0.5f, 0.8f, 0.5f),
                      glm::vec3(0.0f, 1.8f, -0.4f), glm::vec3(0.0f, -0.5f, 0.4f),
                      r2, glm::vec3(0.0f));
        bodies.push_back(box2);
    }
    {
        RigidBody box3;
        glm::quat r3 = glm::angleAxis(glm::radians(15.0f), glm::normalize(glm::vec3(1.0f, 0.0f, 1.0f)));
        initializeBox(box3, 1.2f, glm::vec3(0.6f, 0.6f, 0.8f),
                      glm::vec3(-0.2f, -0.4f, 0.5f), glm::vec3(0.3f, 0.2f, -0.5f),
                      r3, glm::vec3(0.0f));
        bodies.push_back(box3);
    }


    // ---------------------------------------------------------
    // 4 Invisible Static Walls matching the 5x5x5 wireframe cube ([-2.5, 2.5])
    // ---------------------------------------------------------
    const glm::vec3 wallPositions[4] = {
        glm::vec3(-3.5f, 0.0f,  0.0f), // Left wall  (inner face at x = -2.5)
        glm::vec3( 3.5f, 0.0f,  0.0f), // Right wall (inner face at x = +2.5)
        glm::vec3( 0.0f, 0.0f, -3.5f), // Back wall  (inner face at z = -2.5)
        glm::vec3( 0.0f, 0.0f,  3.5f)  // Front wall (inner face at z = +2.5)
    };
    const glm::vec3 wallExtents[4] = {
        glm::vec3(2.0f, 6.0f, 6.0f),
        glm::vec3(2.0f, 6.0f, 6.0f),
        glm::vec3(6.0f, 6.0f, 2.0f),
        glm::vec3(6.0f, 6.0f, 2.0f)
    };

        RigidBody wall;
        initializeBox(wall, 100000.0f, wallExtents[2], wallPositions[2], glm::vec3(0.0f),
                      glm::quat(1.0f, 0.0f, 0.0f, 0.0f), glm::vec3(0.0f));
        wall.isStatic = true;
        bodies.push_back(wall);

    selectedBody = 0;
}

void Scene4::simulateStep() {
    if (paused || bodies.empty()) return;

    // Read keyboard input for the currently selected box
    glm::vec3 userForce(0.0f);
    if (!ImGui::GetIO().WantTextInput) {
        if (ImGui::IsKeyDown(ImGuiKey_W)) userForce.y += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_S)) userForce.y -= keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_D)) userForce.x += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_A)) userForce.x -= keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_E)) userForce.z += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_Q)) userForce.z -= keyForce;
    }
    lastForce = userForce;

    auto buildTransform = [](const RigidBody& b) {
        glm::mat4 T = glm::translate(glm::mat4(1.0f), b.x_cm);
        glm::mat4 R = glm::mat4_cast(b.r);
        glm::mat4 S = glm::scale(glm::mat4(1.0f), b.extent);
        return T * R * S;
    };

    for (int s = 0; s < stepsPerFrame; ++s) {
        // 1. Apply forces and integrate motion (dynamic bodies only)
        for (size_t i = 0; i < bodies.size(); ++i) {
            if (bodies[i].isStatic) continue;

            if (enableGravity) {
                applyForce(bodies[i], glm::vec3(0.0f, 0.0f, bodies[i].M * gravityY), bodies[i].x_cm);
            }

            if (static_cast<int>(i) == selectedBody && userForce != glm::vec3(0.0f)) {
                glm::vec3 attackPoint = forceAtCenter
                                        ? bodies[i].x_cm
                                        : bodies[i].x_cm + bodies[i].getRot_r() * (bodies[i].extent * 0.5f);
                applyForce(bodies[i], userForce, attackPoint);
            }

            Scene::simulateStep(bodies[i], dt);
        }

        // 2. All-pairs collision detection and response
        for (size_t i = 0; i < bodies.size(); ++i) {
            for (size_t j = i + 1; j < bodies.size(); ++j) {
                if (bodies[i].isStatic && bodies[j].isStatic) continue;

                glm::mat4 worldFromObjA = buildTransform(bodies[i]);
                glm::mat4 worldFromObjB = buildTransform(bodies[j]);

                CollisionInfo info = collisionTools::checkCollisionSAT(worldFromObjA, worldFromObjB);
                if (info.isColliding) {
                    resolveCollision(&bodies[i], &bodies[j], info.collisionPointWorld, info.normalWorld, restitution);
                }
            }
        }
    }
}

void Scene4::onDraw(Renderer& renderer) {
    Scene::onDraw(renderer);

    const glm::vec4 colors[4] = {
        glm::vec4(0.2f, 0.7f, 1.0f, 1.0f), // Blue
        glm::vec4(1.0f, 0.5f, 0.2f, 1.0f), // Orange
        glm::vec4(0.3f, 0.85f, 0.4f, 1.0f), // Green
        glm::vec4(0.9f, 0.3f, 0.6f, 1.0f)  // Pink
    };

    for (size_t i = 0; i < bodies.size(); ++i) {
        if (bodies[i].isStatic) {
            // Only draw the floor (index 4); keep outer walls invisible so you can see inside
            if (i == 4) {
                renderer.drawCube(bodies[i].x_cm, bodies[i].r, bodies[i].extent,
                                  glm::vec4(0.35f, 0.35f, 0.38f, 1.0f));
            }
        } else {
            renderer.drawCube(bodies[i].x_cm, bodies[i].r, bodies[i].extent,
                              colors[i % 4]);
        }
        renderer.drawLine(bodies[i].x_cm, bodies[i].v_cm, glm::vec3(255.0f, 0.0f, 0.0f));
    }

    // Render the force application point on the selected box as a small red cube
    if (selectedBody >= 0 && selectedBody < static_cast<int>(bodies.size()) && !bodies[selectedBody].isStatic) {
        const RigidBody& sel = bodies[selectedBody];
        glm::vec3 point = forceAtCenter
                          ? sel.x_cm
                          : sel.x_cm + sel.getRot_r() * (sel.extent * 0.5f);
        renderer.drawCube(point, glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                          glm::vec3(0.06f), glm::vec4(1.0f, 0.1f, 0.1f, 1.0f));
    }
}

void Scene4::onGUI() {
    ImGui::Begin("Scene 4: Complex Simulation");

    ImGui::InputFloat("dt", &dt, 0.0005f, 0.005f, "%.5f");
    dt = std::max(dt, 1e-5f);
    ImGui::SliderInt("Steps per Frame", &stepsPerFrame, 1, 20);
    ImGui::SliderFloat("Restitution (c)", &restitution, 0.0f, 1.0f);
    ImGui::Checkbox("Pause", &paused);
    ImGui::SameLine();
    if (ImGui::Button("Reset")) init();

    ImGui::Separator();
    ImGui::Checkbox("Enable Gravity", &enableGravity);
    ImGui::SliderFloat("g_y", &gravityY, -20.0f, 0.0f);

    ImGui::Separator();
    ImGui::SliderInt("Selected Box (0-3)", &selectedBody, 0, 3);
    ImGui::SliderFloat("Keyboard Force", &keyForce, 1.0f, 50.0f);
    ImGui::Checkbox("Apply at Center of Mass", &forceAtCenter);
    ImGui::TextUnformatted("W/S: +y/-y | D/A: +x/-x | E/Q: +z/-z");
    ImGui::Text("Current Force: %.1f %.1f %.1f", lastForce.x, lastForce.y, lastForce.z);

    if (ImGui::Button("Launch All Boxes Upward")) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            if (!bodies[i].isStatic) {
                bodies[i].v_cm.y += 3.5f;
            }
        }
    }

    ImGui::End();
}