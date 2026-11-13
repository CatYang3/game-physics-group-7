
#pragma once

#include "Renderer.h"

#include <vector>
#include <string>
#include <functional>
#include <algorithm>
#include <cmath>

class Scene
{
public:
    /// @brief Initialize the scene. Gets called every time the scene is switched to.
    virtual void init() {};

    /// @brief Simulate a step in the scene. Gets called every frame before onDraw.
    virtual void simulateStep() {};

    /// @brief Draw the scene.
    virtual void onDraw(Renderer &renderer);

    /// @brief Define the GUI for the scene.
    virtual void onGUI() {};

    virtual ~Scene() = default;

    // ---------------------------------------------------------
    // State
    // ---------------------------------------------------------

    struct State
    {
        std::vector<glm::vec3> positions;
        std::vector<glm::vec3> velocities;
    };

    // ---------------------------------------------------------
    // System
    // ---------------------------------------------------------

    struct Spring
    {
        int a, b; // Indices of the connected mass points
        float springConstant;
        float restLength;
    };

    using ForceTerm =
            std::function<void(float, const State&, std::vector<glm::vec3>&)>;

    struct System
    {
        std::vector<float> masses;
        std::vector<ForceTerm> forces;

        /// @brief Computes the time derivative of the system state.
        [[nodiscard]] State computeDerivative(float t, const State& state) const
        {
            State derivative;

            derivative.positions = state.velocities;

            derivative.velocities.resize(
                    state.velocities.size(),
                    glm::vec3(0.0f)
            );

            for (const auto& force : forces)
            {
                std::vector<glm::vec3> forceOutput(
                        state.velocities.size(),
                        glm::vec3(0.0f)
                );

                force(t, state, forceOutput);

                for (size_t i = 0; i < derivative.velocities.size(); ++i)
                {
                    if (masses[i] > 0.0f)
                    {
                        derivative.velocities[i] +=
                                forceOutput[i] / masses[i];
                    }
                }
            }

            return derivative;
        }
    };

    // ---------------------------------------------------------
    // Force terms
    // ---------------------------------------------------------

    ForceTerm springForce(std::vector<Spring> springs)
    {
        return [springs](float, const State& state,
                         std::vector<glm::vec3>& force)
        {
            for (const auto& spring : springs)
            {
                glm::vec3 direction =
                        state.positions[spring.b] - state.positions[spring.a];

                float length = glm::length(direction);

                if (length > 0.0f)
                {
                    glm::vec3 forceOnA =
                            spring.springConstant
                            * (length - spring.restLength)
                            * direction / length;

                    force[spring.a] += forceOnA;
                    force[spring.b] -= forceOnA;
                }
            }
        };
    }

    ForceTerm gravityForce(float g)
    {
        return [g](float, const State&, std::vector<glm::vec3>& force)
        {
            for (size_t i = 0; i < force.size(); ++i)
            {
                force[i] += glm::vec3(0.0f, 0.0f, -g);
            }
        };
    }

    // ---------------------------------------------------------
    // State helper
    // ---------------------------------------------------------

    /// @brief Returns state + scale * derivative.
    State addScaledState(
            const State& state,
            const State& derivative,
            float scale)
    {
        State result;

        result.positions.resize(state.positions.size());
        result.velocities.resize(state.velocities.size());

        for (size_t i = 0; i < state.positions.size(); ++i)
        {
            result.positions[i] =
                    state.positions[i] + scale * derivative.positions[i];

            result.velocities[i] =
                    state.velocities[i] + scale * derivative.velocities[i];
        }

        return result;
    }

    // ---------------------------------------------------------
    // Integration methods
    // ---------------------------------------------------------

    State integrateEuler(
            float t,
            const State& state,
            float dt,
            const System& system)
    {
        State derivative = system.computeDerivative(t, state);

        return addScaledState(state, derivative, dt);
    }

    State integrateMidpoint(
            float t,
            const State& state,
            float dt,
            const System& system)
    {
        State k1 = system.computeDerivative(t, state);

        State midState =
                addScaledState(state, k1, 0.5f * dt);

        State k2 =
                system.computeDerivative(t + 0.5f * dt, midState);

        return addScaledState(state, k2, dt);
    }

    State integrateRK4(
            float t,
            const State& state,
            float dt,
            const System& system)
    {
        State k1 = system.computeDerivative(t, state);

        State k2State =
                addScaledState(state, k1, 0.5f * dt);

        State k2 =
                system.computeDerivative(t + 0.5f * dt, k2State);

        State k3State =
                addScaledState(state, k2, 0.5f * dt);

        State k3 =
                system.computeDerivative(t + 0.5f * dt, k3State);

        State k4State =
                addScaledState(state, k3, dt);

        State k4 =
                system.computeDerivative(t + dt, k4State);

        State result = state;

        for (size_t i = 0; i < state.positions.size(); ++i)
        {
            result.positions[i] += (dt / 6.0f) *
                                   (k1.positions[i]
                                    + 2.0f * k2.positions[i]
                                    + 2.0f * k3.positions[i]
                                    + k4.positions[i]);

            result.velocities[i] += (dt / 6.0f) *
                                    (k1.velocities[i]
                                     + 2.0f * k2.velocities[i]
                                     + 2.0f * k3.velocities[i]
                                     + k4.velocities[i]);
        }

        return result;
    }

    enum class IntegrationMethod
    {
        Euler,
        Midpoint,
        RK4
    };

    const std::vector<std::string> integrationMethodNames =
            {
                    "Euler",
                    "Midpoint",
                    "RK4"
            };

    // ---------------------------------------------------------
    // Collision detection
    // ---------------------------------------------------------

    /// @brief Represents a plane in 3D space for collision detection.
    struct Plane
    {
        glm::vec3 point{0.0f};
        glm::vec3 normal{0.0f, 1.0f, 0.0f};

        float restitution = 0.8f;
        float friction = 0.05f;

        Plane(
                glm::vec3 p,
                glm::vec3 n,
                float e = 0.8f,
                float mu = 0.05f)
                : point(p),
                  normal(glm::normalize(n)),
                  restitution(e),
                  friction(mu)
        {}

        float signedDistance(const glm::vec3& p) const
        {
            return glm::dot(normal, p - point);
        }
    };

    struct PlaneCollision
    {
        std::vector<Plane> planes;

        float radius = 0.0f;
        float restSpeed = 0.05f;

        void resolve(State& s) const
        {
            for (size_t i = 0; i < s.positions.size(); ++i)
            {
                for (const Plane& pl : planes)
                {
                    glm::vec3& pos = s.positions[i];
                    glm::vec3& vel = s.velocities[i];

                    float d = pl.signedDistance(pos) - radius;

                    if (d >= 0.0f)
                        continue;

                    pos -= d * pl.normal;

                    float vn = glm::dot(vel, pl.normal);

                    if (vn >= 0.0f)
                        continue;

                    glm::vec3 vTan = vel - vn * pl.normal;

                    float newVn = -pl.restitution * vn;

                    if (newVn < restSpeed)
                        newVn = 0.0f;

                    float tanSpeed = glm::length(vTan);

                    if (tanSpeed > 1e-6f)
                    {
                        float drop =
                                pl.friction
                                * (1.0f + pl.restitution)
                                * (-vn);

                        float scale =
                                std::max(0.0f, 1.0f - drop / tanSpeed);

                        vTan *= scale;
                    }

                    vel = vTan + newVn * pl.normal;
                }
            }
        }
    };
};
