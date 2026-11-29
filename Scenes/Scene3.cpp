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

void Scene3::resolveCollision(RigidBody &bodyA, RigidBody &bodyB,
                              const glm::vec3 &collisionPoint,
                              const glm::vec3 &normal) {
    // Lever arms from centers of mass to collision point (x_a, x_b in lecture slides); x_a, x_b are in world space
    glm::vec3 x_a = collisionPoint - bodyA.x_cm;
    glm::vec3 x_b = collisionPoint - bodyB.x_cm;

    // Instantaneous velocities at the collision point
    glm::vec3 v_a_point = bodyA.v_cm + glm::cross(bodyA.w, x_a);
    glm::vec3 v_b_point = bodyB.v_cm + glm::cross(bodyB.w, x_b);

    // Relative velocity and scalar projection along normal (points from B into A)
    glm::vec3 v_r = v_a_point - v_b_point;
    float v_rel = glm::dot(v_r, normal);

    // Only resolve if bodies are moving toward each other (Slide 5 Collision 2D: colliding contact v_rel < 0)
    if (v_rel >= 0.0f) {
        return;
    }

    // World-space inverse inertia tensors I^{-1} = R * I_0^{-1} * R^T
    glm::mat3 rotA = bodyA.getRot_r();
    glm::mat3 I_Ainv = rotA * bodyA.I_0_inv * glm::transpose(rotA);

    glm::mat3 rotB = bodyB.getRot_r();
    glm::mat3 I_Binv = rotB * bodyB.I_0_inv * glm::transpose(rotB);

    // 3D impulse denominator (Slide 27)
    glm::vec3 angTermA = glm::cross(I_Ainv * glm::cross(x_a, normal), x_a);
    glm::vec3 angTermB = glm::cross(I_Binv * glm::cross(x_b, normal), x_b);
    float denom = (1.0f / bodyA.M) + (1.0f / bodyB.M) + glm::dot(angTermA + angTermB, normal);

    // Scalar impulse J (Slide 27) and vector impulse J * n
    float J = -(1.0f + restitution) * v_rel / denom;
    glm::vec3 impulse = J * normal;

    // Update linear velocities (Slide 20)
    bodyA.v_cm += impulse / bodyA.M;
    bodyB.v_cm -= impulse / bodyB.M;

    // Update angular momenta L and angular velocities w (Slides 19 & 20)
    bodyA.L += glm::cross(x_a, impulse);
    bodyB.L -= glm::cross(x_b, impulse);

    bodyA.w = I_Ainv * bodyA.L;
    bodyB.w = I_Binv * bodyB.L;

    if (!hasCollided) {
        hasCollided = true;
        std::cout << "=== Collision Detected ===\n";
        std::cout << "Collision Point: (" << collisionPoint.x << ", " << collisionPoint.y << ", " << collisionPoint.z
                  << ")\n";
        std::cout << "Normal (B -> A): (" << normal.x << ", " << normal.y << ", " << normal.z << ")\n";
        std::cout << "v_r: (" << v_r.x << ", " << v_r.y << ", " << v_r.z << "), v_rel: " << v_rel << "\n";
        std::cout << "Impulse J: " << J << " -> Jn: (" << impulse.x << ", " << impulse.y << ", " << impulse.z << ")\n";
        std::cout << "Box A post v_cm: (" << bodyA.v_cm.x << ", " << bodyA.v_cm.y << ", " << bodyA.v_cm.z << ")\n";
        std::cout << "Box A post L:    (" << bodyA.L.x << ", " << bodyA.L.y << ", " << bodyA.L.z << ")\n";
        std::cout << "Box A post w:    (" << bodyA.w.x << ", " << bodyA.w.y << ", " << bodyA.w.z << ")\n";
        std::cout << "Box B post v_cm: (" << bodyB.v_cm.x << ", " << bodyB.v_cm.y << ", " << bodyB.v_cm.z << ")\n";
        std::cout << "Box B post L:    (" << bodyB.L.x << ", " << bodyB.L.y << ", " << bodyB.L.z << ")\n";
        std::cout << "Box B post w:    (" << bodyB.w.x << ", " << bodyB.w.y << ", " << bodyB.w.z << ")\n";
    }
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
        CollisionInfo info = collisionTools::checkCollisionSAT(worldFromObjA, worldFromObjB);
        if (info.isColliding) {
            resolveCollision(bodies[0], bodies[1], info.collisionPointWorld, info.normalWorld);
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