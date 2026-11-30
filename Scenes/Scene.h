#pragma once
#include "Renderer.h"

/// @brief Scene base class. **Run `cmake . -B build` after adding new files to the scenes folder**
///
/// This class is the base class for all scenes in the application.
/// When creating a new scene, derive from this class.
/// Add the new scene to the SceneIndex.h file.
///
/// Feel free to modify the non virtual functions for functionality shared between scenes.
class Scene
{
public:
    /// @brief Initialize the scene. Gets called every time the scene is switched to.
    virtual void init() {};
    /// @brief Simulate a step in the scene. Gets called every frame before onDraw.
    ///
    /// This is where you should update the physics of the scene.
    virtual void simulateStep() {};
    /// @brief Draw the scene. Gets called every frame after simulateStep.
    ///
    /// This is where you should call the Renderer draw functions.
    virtual void onDraw(Renderer &renderer);
    /// @brief Define the GUI for the scene. Gets called every frame after onDraw.
    virtual void onGUI() {};
    virtual ~Scene() = default;
};

#include "Renderer.h"

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

class RigidBody
{
public:
    // Physical properties
    float mass = 1.0f;

    glm::vec3 extent = glm::vec3(1.0f);

    // Linear state
    glm::vec3 position = glm::vec3(0.0f);
    glm::vec3 velocity = glm::vec3(0.0f);

    // Rotational state
    glm::quat orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

    glm::vec3 angularVelocity = glm::vec3(0.0f);
    glm::vec3 angularMomentum = glm::vec3(0.0f);

    // Inertia tensor in body coordinates
    glm::mat3 inertiaBody = glm::mat3(1.0f);

    // Color
    glm::vec4 color = glm::vec4(0.2f, 0.7f, 0.9f,1.0f);
    // Calculate inertia tensor of a cuboid
    void calculateInertia();

    // Integrate one time step using explicit Euler
    void integrate(
        const glm::vec3& force,
        const glm::vec3& forcePosition,
        float dt
    );

    // Draw this rigid body
    void onDraw(Renderer& renderer) const;
};
