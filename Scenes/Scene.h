#pragma once
#include "Renderer.h"
#include <vector>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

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

    // ---------------------------------------------------------
    // Rigid Body
    // ---------------------------------------------------------

    struct RigidBody
    {
        // physical properties
        float M; // total mass
        glm::vec3 extent; // describes length, width and height of the rigid body
        bool isStatic = false; // true for immovable objects like floors or walls

        // position and velocity of center of mass in world space
        glm::vec3 x_cm;
        glm::vec3 v_cm;

        // orientation and rotation
        glm::quat r; // orientation quaternion
        glm::vec3 L; // angular momentum
        glm::vec3 w; // angular velocity

        // inertia tensor
        glm::mat3 I_0_inv; // inverse inertia tensor (body space)

        // external forces
        glm::vec3 F; // total external forces
        glm::vec3 q; // total torque

        // Get current rotation matrix from quaternion
        [[nodiscard]] glm::mat3 getRot_r() const
        {
            return glm::mat3_cast(r);
        }
    };

    // multiple rigid bodies
    std::vector<RigidBody> bodies;

    // initialize physical properties of a box
    void initializeBox(
            RigidBody& body,
            float M,
            const glm::vec3& extent,
            const glm::vec3& x_cm,
            const glm::vec3 &v_cm,
            const glm::quat& r,
            const glm::vec3& L
    );

    // perform one simulation step
    void simulateStep(RigidBody& body, float dt);

    // update F and q for simulateStep
    void applyForce(RigidBody &body, const glm::vec3 &force, const glm::vec3 &worldPoint);

    // resolve collision between two rigid bodies using impulse-based response
    bool resolveCollision(RigidBody* bodyA, RigidBody* bodyB,
                          const glm::vec3& collisionPoint,
                          const glm::vec3& normal,
                          float restitution);

private:
    // calculate inertia tensor body space
    glm::mat3 calculateIntertia(float mass, const glm::vec3& extent);

    // calculate world-space inverse inertia tensor world space
    glm::mat3 calculateWorldInverseInertia(const RigidBody& body);

};
