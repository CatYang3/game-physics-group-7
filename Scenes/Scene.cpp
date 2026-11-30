#include "Scene.h"
#include <imgui.h>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtx/quaternion.hpp>

#include <iostream>

void Scene::onDraw(Renderer &renderer)
{
    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void RigidBody::calculateInertia()
{
    const float a = extent.x;
    const float b = extent.y;
    const float c = extent.z;

    inertiaBody = glm::mat3(0.0f);

    inertiaBody[0][0] =
        mass / 12.0f * (b * b + c * c);

    inertiaBody[1][1] =
        mass / 12.0f * (a * a + c * c);

    inertiaBody[2][2] =
        mass / 12.0f * (a * a + b * b);
}


// --------------------------------------------------
// Integrate one time step
// --------------------------------------------------

void RigidBody::integrate(
    const glm::vec3& force,
    const glm::vec3& forcePosition,
    float dt
)
{
    // Save old angular velocity.
    // Explicit Euler uses the old state to update orientation.
    const glm::vec3 oldAngularVelocity = angularVelocity;

    // Calculate torque around the center of mass.
    const glm::vec3 r = forcePosition - position;
    const glm::vec3 torque = glm::cross(r, force);

    // Linear acceleration.
    const glm::vec3 acceleration = force / mass;

    // Explicit Euler: update position using old velocity.
    position += velocity * dt;

    // Update linear velocity.
    velocity += acceleration * dt;

    // Update orientation using old angular velocity.
    const glm::quat omegaQuat(
        0.0f,
        oldAngularVelocity.x,
        oldAngularVelocity.y,
        oldAngularVelocity.z
    );

    const glm::quat qDot =
        0.5f * omegaQuat * orientation;

    orientation += qDot * dt;

    // Normalize quaternion.
    orientation = glm::normalize(orientation);

    // Update angular momentum.
    angularMomentum += torque * dt;

    // Convert body-space inertia to world-space inertia.
    const glm::mat3 rotation =
        glm::mat3_cast(orientation);

    const glm::mat3 inertiaWorld =
        rotation *
        inertiaBody *
        glm::transpose(rotation);

    // Calculate angular velocity from angular momentum.
    angularVelocity =
        glm::inverse(inertiaWorld) * angularMomentum;
}


// --------------------------------------------------
// Draw rigid body
// --------------------------------------------------

void RigidBody::onDraw(Renderer& renderer) const
{
    renderer.drawCube(
        position,
        orientation,
        extent,
        glm::vec4(0.2f, 0.7f, 0.9f,1.0f)
    );
}
