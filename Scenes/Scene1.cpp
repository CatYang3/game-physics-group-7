#include "Scene1.h"
#include <iostream>
#include <glm/gtc/constants.hpp>

void Scene1::init()
{
    // Clear existing bodies in case the scene is re-initialized
    bodies.clear();

    // Set up the rigid body with the given initial conditions
    RigidBody box;
    float mass = 2.0f;
    glm::vec3 extent(1.0f, 0.6f, 0.5f);
    glm::vec3 x_cm(0.0f, 0.0f, 0.0f);
    glm::vec3 v_cm(0.0f, 0.0f, 0.0f);

    // Initial orientation: rotated by 90 degrees around the z-axis
    glm::quat r = glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
    glm::vec3 L(0.0f, 0.0f, 0.0f);

    initializeBox(box, mass, extent, x_cm, v_cm, r, L);
    applyForce(box, glm::vec3(1, 1, 0), glm::vec3(0.3, 0.5, 0.25));

    // Integrate for one single time step with dt = 2
    float dt = 2.0f;
    simulateStep(box, dt);

    // Store the body for rendering
    bodies.push_back(box);

    // Evaluate world space position and velocity of point [-0.3, -0.5, -0.25]^T on the body
    glm::vec3 p_local(-0.3f, -0.5f, -0.25f);
    glm::vec3 p_world = box.x_cm + box.getRot_r() * p_local;
    glm::vec3 v_point = box.v_cm + glm::cross(box.w, p_world - box.x_cm);

    // Print updated state and point velocity to the terminal
    std::cout << "=== Scene 1: Single Step (dt = 2) ===\n";
    std::cout << "Updated x_cm: (" << box.x_cm.x << ", " << box.x_cm.y << ", " << box.x_cm.z << ")\n";
    std::cout << "Updated v_cm: (" << box.v_cm.x << ", " << box.v_cm.y << ", " << box.v_cm.z << ")\n";
    std::cout << "Updated r (w, x, y, z): (" << box.r.w << ", " << box.r.x << ", " << box.r.y << ", " << box.r.z << ")\n";
    std::cout << "Updated w: (" << box.w.x << ", " << box.w.y << ", " << box.w.z << ")\n";
    std::cout << "Point World Pos: (" << p_world.x << ", " << p_world.y << ", " << p_world.z << ")\n";
    std::cout << "Point World Vel: (" << v_point.x << ", " << v_point.y << ", " << v_point.z << ")\n";
}

void Scene1::onDraw(Renderer& renderer)
{
    // Draw the bounding wireframe cube from the base Scene class
    Scene::onDraw(renderer);

    // Render all rigid bodies in the scene
    for (const auto& body : bodies)
    {
        renderer.drawCube(
                body.x_cm,                        // position
                body.r,                           // rotation (directly as glm::quat!)
                body.extent,                      // scale (side lengths x, y, z)
                glm::vec4(0.2f, 0.7f, 1.0f, 1.0f) // color (r, g, b, alpha)
        );
    }
}
