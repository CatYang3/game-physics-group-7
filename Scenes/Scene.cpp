#include "Scene.h"
#include <imgui.h>
#include <cmath>

void Scene::onDraw(Renderer &renderer)
{
    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void Scene::initializeBox(Scene::RigidBody &body, float M, const glm::vec3 &extent, const glm::vec3 &x_cm, const glm::vec3 &v_cm,
                          const glm::quat &r, const glm::vec3& L) {
    body.M = M;
    body.extent = extent;
    body.x_cm = x_cm;
    body.v_cm = v_cm;
    body.r = glm::normalize(r);
    body.L = L;
    body.F = glm::vec3(0.0f);
    body.q = glm::vec3(0.0f);
    body.I_0_inv = glm::inverse(calculateIntertia(M, extent));
    body.w = calculateWorldInverseInertia(body) * L;
}

glm::mat3 Scene::calculateIntertia(float mass, const glm::vec3 &extent) {
    glm::mat3 I_0(0.0f);
    I_0[0][0] = mass/12 * (std::pow(extent[1], 2)+ std::pow(extent[2], 2)); // M/12 * (b^2+c^2)
    I_0[1][1] = mass/12 * (std::pow(extent[0], 2)+ std::pow(extent[2], 2)); // M/12 * (a^2+c^2)
    I_0[2][2] = mass/12 * (std::pow(extent[0], 2)+ std::pow(extent[1], 2)); // M/12 * (a^2+b^2)
    return I_0;
}

glm::mat3 Scene::calculateWorldInverseInertia(const Scene::RigidBody &body) {
    glm::mat3 I_0_inv = body.I_0_inv;
    glm::mat3 rot_r = body.getRot_r();
    glm::mat3 I_inv = rot_r *I_0_inv * glm::transpose(rot_r);
    return I_inv;
}

void Scene::applyForce(Scene::RigidBody& body, const glm::vec3& force, const glm::vec3& worldPoint) {
    // Add force to total force F
    body.F += force;

    // Calculate the lever arm from the center of mass to the point of application and add the torque
    glm::vec3 r_i = worldPoint - body.x_cm; // r_i is the lever arm and not the rotation
    body.q += glm::cross(r_i, force);
}


void Scene::simulateStep(Scene::RigidBody &body, float dt)
{
    // 1. Update position (x = x + dt * v) -> for dt=2 => (2, 2, 0)
    body.x_cm += dt * body.v_cm;


    // 2. Update linear velocity (v = v + dt * F / M) -> for dt=2, F=(1,1,0), M=2 => (1, 1, 0)
    body.v_cm += dt * (body.F / body.M);

    // 5. Update orientation quaternion
    glm::quat w_quat(0.0f, body.w.x, body.w.y, body.w.z);
    body.r += dt * 0.5f * (w_quat * body.r);
    body.r = glm::normalize(body.r);


    // 3. Update angular momentum (L = L + dt * q) -> for dt=2 => (-0.5, 0.5, -0.4)
    body.L += dt * body.q;

    // 4. Update angular velocity (w = I^-1 * L) -> (-2.4, 4.91803, -1.76471)
    glm::mat3 I_inv = calculateWorldInverseInertia(body);
    body.w = I_inv * body.L;


    // 6. Reset forces and torque
    body.F = glm::vec3(0.0f);
    body.q = glm::vec3(0.0f);
}

bool Scene::resolveCollision(Scene::RigidBody* bodyA, Scene::RigidBody* bodyB,
                             const glm::vec3& collisionPoint,
                             const glm::vec3& normal,
                             float restitution)
{
    if (bodyA->isStatic && bodyB->isStatic) {
        return false;
    }

    // Lever arms in world space
    glm::vec3 x_a = collisionPoint - bodyA->x_cm;
    glm::vec3 x_b = collisionPoint - bodyB->x_cm;

    // Instantaneous velocities at the collision point
    glm::vec3 v_a_point = bodyA->isStatic ? glm::vec3(0.0f) : (bodyA->v_cm + glm::cross(bodyA->w, x_a));
    glm::vec3 v_b_point = bodyB->isStatic ? glm::vec3(0.0f) : (bodyB->v_cm + glm::cross(bodyB->w, x_b));

    // Relative velocity along the collision normal (pointing from B to A)
    glm::vec3 v_r = v_a_point - v_b_point;
    float v_rel = glm::dot(v_r, normal);

    // Only resolve if the bodies are moving toward each other
    if (v_rel >= 0.0f) {
        return false;
    }

    // Inverse masses and world-space inverse inertia tensors (zero for static bodies)
    float invMassA = bodyA->isStatic ? 0.0f : (1.0f / bodyA->M);
    float invMassB = bodyB->isStatic ? 0.0f : (1.0f / bodyB->M);

    glm::mat3 I_Ainv = calculateWorldInverseInertia(*bodyA);
    glm::mat3 I_Binv = calculateWorldInverseInertia(*bodyB);

    glm::vec3 angTermA = glm::cross(I_Ainv * glm::cross(x_a, normal), x_a);
    glm::vec3 angTermB = glm::cross(I_Binv * glm::cross(x_b, normal), x_b);

    float denom = invMassA + invMassB + glm::dot(angTermA, normal)+ glm::dot(angTermB, normal);
    if (denom <= 1e-6f) {
        return false;
    }

    // Scalar impulse J and vector impulse J * n
    float J = -(1.0f + restitution) * v_rel / denom;
    glm::vec3 impulse = J * normal;

    // Update linear and angular quantities for dynamic bodies only
    if (!bodyA->isStatic) {
        bodyA->v_cm += impulse * invMassA;
        bodyA->L += glm::cross(x_a, impulse);
        bodyA->w = I_Ainv * bodyA->L;
    }
    if (!bodyB->isStatic) {
        bodyB->v_cm -= impulse * invMassB;
        bodyB->L -= glm::cross(x_b, impulse);
        bodyB->w = I_Binv * bodyB->L;
    }

    return true;
}