#pragma once
#include "Renderer.h"

#include <random>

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

    class TemperatureField2D 
    {
        public:
            float velocity = 0.1f; // diffusion coefficient
            float m, n; // domain size
            int dof_m, dof_n; // degrees of freedom size
            float dx, dy; // grid spacing
            std::vector<float> state; // state vector of size dof_m * dof_n
            void initialize(float m, float n, int dof_m, int dof_n, float velocity = 0.1f);
            void setState(const std::vector<float> &state);
            std::vector<float> getState() const;
            float getStateAt(int i , int j) const;
            void implicitStep(float dt);
            void explicitStep(float dt);
            void resizeGrid(int new_dof_m, int new_dof_n);
            void resizeDomain(float new_m, float new_n);
    };

    std::random_device rd;
    std::mt19937 gen;
    std::uniform_real_distribution<float> dis;

    std::vector<float> generateInitialState(int dof_m, int dof_n);
};
