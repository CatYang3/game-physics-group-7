
#pragma once

#include <random>

#include "Renderer.h"
#include "util/pcgsolver.h"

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

    std::random_device rd;
    std::mt19937 gen;
    std::uniform_real_distribution<float> dis;

    Scene() : gen(rd()), dis(0.f, 1.f) {}

    std::vector<float> particles;
    float dt = 0.01f;
    float v = 0.1f;

    float m_o = 0.0f, n_o = 0.0f;
    int m = 0.0f, n = 0.0f;

    float dx = 0.0f, dy = 0.0f;

    SparseMatrix<float> A;

    void initializeField(float m_o, float n_o, int m, int n);
    void initializeMatrix();
    void initializeParticles(int mode); //0 = noise, 1 = gaussian blob

    void implicitStep();
    void explicitStep();
};
