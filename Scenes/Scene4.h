
#pragma once

#include "Scene.h"
#include <random>

class Scene4 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer& renderer) override;
    void onGUI() override;

private:
    struct RandomConfig
    {
        unsigned int num_points = 10;
        unsigned int num_springs = 10;
        unsigned int seed = 4;

        float posMean = 0.0f, posStdDev = 2.0f;
        float velMean = 0.0f, velStdDev = 2.0f;
        float massMean = 10.0f, massStdDev = 2.0f, massMin = 1.0f;
        float stiffnessMean = 40.0f, stiffnessStdDev = 10.0f, stiffnessMin = 1.0f;
        float restLengthMean = 1.0f, restLengthStdDev = 0.5f, restLengthMin = 0.1f;
    };

    struct RandomSystem
    {
        State state;
        System system;
        std::vector<Spring> springs;
    };

    RandomSystem generateRandomSystem(const RandomConfig& config);
    void resetSimulation(unsigned int seed = 4);

    float dt = 0.005f;

    State currentState;
    float currentTime = 0.0f;

    System system;
    std::vector<Spring> springs;
    std::vector<glm::vec4> pointColors;

    bool enableGravity = true;
    int gravityIndex = -1;
    IntegrationMethod integrationMethod = IntegrationMethod::Euler;

    PlaneCollision collision;
    float boxSize = 5.0f;

    // User interaction
    float randomForceStrength = 2.0f;

    glm::mat4 cameraMatrix = glm::mat4(1.0f);
    glm::vec3 right = glm::vec3(1, 0, 0);
    glm::vec3 up = glm::vec3(0, 1, 0);

    std::mt19937 interactionGenerator{
            std::random_device{}()
    };
};
