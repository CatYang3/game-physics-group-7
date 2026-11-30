#include "Scene1.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtx/quaternion.hpp>

#include <iostream>


void Scene1::init()
{
    // --------------------------------------------------
    // 1. Initialize rigid body
    // --------------------------------------------------
    body.color = glm::vec4(0.1f,0.7f, 0.17f, 1.0f);
    body.mass = 2.0f;

    body.extent = glm::vec3(
        1.0f, 0.6f, 0.5f
    );

    body.position = glm::vec3(0.0f);

    body.velocity = glm::vec3(0.0f);

    body.orientation = glm::angleAxis(
        glm::radians(90.0f),
        glm::vec3(0.0f, 0.0f, 1.0f)
    );

    body.angularVelocity = glm::vec3(0.0f);

    body.angularMomentum = glm::vec3(0.0f);

    // Calculate inertia tensor.
    body.calculateInertia();


    // --------------------------------------------------
    // 2. External force
    // --------------------------------------------------

    const glm::vec3 force(
        1.0f, 1.0f, 0.0f
    );

    const glm::vec3 forcePosition(
        0.3f, 0.5f, 0.25f
    );

    const float dt = 2.0f;


    // --------------------------------------------------
    // 3. Integrate one time step
    // --------------------------------------------------

    body.integrate(
        force,
        forcePosition,
        dt
    );


    // --------------------------------------------------
    // 4. Calculate world position of the given local point
    // --------------------------------------------------

    const glm::vec3 localPoint(
        -0.3f, -0.5f, -0.25f
    );

    const glm::vec3 worldPoint =
        body.position +
        body.orientation * localPoint;


    // --------------------------------------------------
    // 5. Calculate velocity at this point
    // --------------------------------------------------

    const glm::vec3 rPoint =
        worldPoint - body.position;

    const glm::vec3 pointVelocity =
        body.velocity +
        glm::cross(body.angularVelocity, rPoint);


    // --------------------------------------------------
    // 6. Print results
    // --------------------------------------------------

    std::cout << "\n===== Scene 1: Single Step =====\n";

    std::cout << "Position: "
              << body.position.x << ", "
              << body.position.y << ", "
              << body.position.z << "\n";

    std::cout << "Linear velocity: "
              << body.velocity.x << ", "
              << body.velocity.y << ", "
              << body.velocity.z << "\n";

    std::cout << "Orientation (w, x, y, z): "
              << body.orientation.w << ", "
              << body.orientation.x << ", "
              << body.orientation.y << ", "
              << body.orientation.z << "\n";

    std::cout << "Angular momentum: "
              << body.angularMomentum.x << ", "
              << body.angularMomentum.y << ", "
              << body.angularMomentum.z << "\n";

    std::cout << "Angular velocity: "
              << body.angularVelocity.x << ", "
              << body.angularVelocity.y << ", "
              << body.angularVelocity.z << "\n";

    std::cout << "World point position: "
              << worldPoint.x << ", "
              << worldPoint.y << ", "
              << worldPoint.z << "\n";

    std::cout << "World point velocity: "
              << pointVelocity.x << ", "
              << pointVelocity.y << ", "
              << pointVelocity.z << "\n";

    std::cout << "================================\n";
}


// --------------------------------------------------
// Draw Scene 1
// --------------------------------------------------

void Scene1::onDraw(Renderer& renderer)
{
    // Draw the default wireframe scene boundary.
    Scene::onDraw(renderer);

    // Draw the rigid body.
    body.onDraw(renderer);
}