/** 
 * Complex simulation
 * Features:
 * - Randomly generated mass-spring system of 11 mass points and 10 springs
 * - User can enter a random seed to generate different systems
 * - User can apply a random impulse to all mass points
 * - User can click and drag the first mass point to apply a velocity
 * - User can choose between Euler, Midpoint, and RK4 integration methods
 * - User can enable or disable gravity
*/


#include "Scene4.h"
#include <imgui.h>
#include <set>

Scene4::RandomSystem Scene4::generateRandomSystem(
    const RandomConfig &config)
{
    std::mt19937 gen(config.seed);

    std::normal_distribution<float> posDist(
        config.posMean, config.posStdDev);

    std::normal_distribution<float> velDist(
        config.velMean, config.velStdDev);

    std::normal_distribution<float> massDist(
        config.massMean, config.massStdDev);

    std::normal_distribution<float> stiffnessDist(
        config.stiffnessMean, config.stiffnessStdDev);

    std::normal_distribution<float> restLengthDist(
        config.restLengthMean, config.restLengthStdDev);

    std::uniform_real_distribution<float> colorDist(0.0f, 1.0f);

    RandomSystem randomSystem;

    const unsigned int numPoints = config.num_points;

    // Resize state and mass vectors
    randomSystem.state.positions.resize(numPoints);
    randomSystem.state.velocities.resize(numPoints);
    randomSystem.system.masses.resize(numPoints);

    // ---------------------------------------------------------
    // Generate central mass point
    // ---------------------------------------------------------

    randomSystem.state.positions[0] = glm::vec3(0.0f);

    randomSystem.state.velocities[0] = glm::vec3(
        velDist(gen),
        velDist(gen),
        velDist(gen));

    randomSystem.system.masses[0] =
        std::max(massDist(gen), config.massMin);

    // ---------------------------------------------------------
    // Generate outer mass points
    // ---------------------------------------------------------

    for (unsigned int i = 1; i < numPoints; ++i)
    {
        // Distribute points evenly around the center
        float angle = 2.0f * glm::pi<float>() *
                      static_cast<float>(i - 1) /
                      static_cast<float>(numPoints - 1);

        // Random distance from the center
        float radius = std::max(posDist(gen), 0.5f);

        randomSystem.state.positions[i] = glm::vec3(
            radius * std::cos(angle),
            radius * std::sin(angle),
            0.0f);

        // Random initial velocity
        randomSystem.state.velocities[i] = glm::vec3(
            velDist(gen),
            velDist(gen),
            velDist(gen));

        // Random mass
        randomSystem.system.masses[i] =
            std::max(massDist(gen), config.massMin);
    }

    // ---------------------------------------------------------
    // Generate springs (center -> outer points only)
    // ---------------------------------------------------------

    for (unsigned int i = 1; i < numPoints; ++i)
    {
        Spring spring;

        spring.a = 0;
        spring.b = static_cast<int>(i);

        spring.springConstant =
            std::max(stiffnessDist(gen), config.stiffnessMin);

        // Use initial distance as basis for rest length
        float initialDistance = glm::length(
            randomSystem.state.positions[i] -
            randomSystem.state.positions[0]);

        spring.restLength = std::max(
            restLengthDist(gen),
            config.restLengthMin);

        randomSystem.springs.push_back(spring);
    }

    // Register spring forces in the physical system
    randomSystem.system.forces.push_back(
        springForce(randomSystem.springs));

    // ---------------------------------------------------------
    // Generate random point colors
    // ---------------------------------------------------------

    pointColors.resize(numPoints);

    for (auto &color : pointColors)
    {
        color = glm::vec4(
            colorDist(gen),
            colorDist(gen),
            colorDist(gen),
            1.0f);
    }

    return randomSystem;
}

void Scene4::init()
{
    collision.planes.emplace_back(glm::vec3(-boxSize / 2, 0, 0), glm::vec3(1, 0, 0));
    collision.planes.emplace_back(glm::vec3(boxSize / 2, 0, 0), glm::vec3(-1, 0, 0));
    collision.planes.emplace_back(glm::vec3(0, 0, -boxSize / 2), glm::vec3(0, 0, 1));
    collision.planes.emplace_back(glm::vec3(0, 0, boxSize / 2), glm::vec3(0, 0, -1));
    collision.planes.emplace_back(glm::vec3(0, -boxSize / 2, 0), glm::vec3(0, 1, 0));
    collision.planes.emplace_back(glm::vec3(0, boxSize / 2, 0), glm::vec3(0, -1, 0));
    resetSimulation();
}

void Scene4::resetSimulation(unsigned int seed)
{
    State initialState;
    RandomConfig config;
    config.seed = seed;
    RandomSystem randomSystem = generateRandomSystem(config);
    currentState = randomSystem.state;
    system = randomSystem.system;
    springs = randomSystem.springs;
    if (enableGravity)
    {
        system.forces.push_back(gravityForce(9.81f));
        gravityIndex = static_cast<int>(system.forces.size()) - 1;
    }

    currentTime = 0.0f; // Reset the simulation time
}

void Scene4::simulateStep()
{
    // User interaction: apply velocity to the first mass point
    if (!currentState.positions.empty() &&
        ImGui::IsMouseReleased(ImGuiMouseButton_Right))
    {
        auto drag = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);

        if (drag.x != 0.0f || drag.y != 0.0f)
        {
            glm::vec3 dx = drag.x * right;
            glm::vec3 dy = -drag.y * up;

            currentState.velocities[0] +=
                (dx + dy) * 0.005f;
        }

        ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
    }

    if (enableGravity)
    {
        // Ensure gravity force is present
        if (gravityIndex < 0 || gravityIndex >= static_cast<int>(system.forces.size()))
        {
            system.forces.push_back(gravityForce(9.81f));
            gravityIndex = static_cast<int>(system.forces.size()) - 1;
        }
    }
    else
    {
        // Remove gravity force if present
        if (gravityIndex >= 0 && gravityIndex < static_cast<int>(system.forces.size()))
        {
            system.forces.erase(system.forces.begin() + gravityIndex);
            gravityIndex = -1; // Reset index
        }
    }

    // Integration
    switch (integrationMethod)
    {
    case IntegrationMethod::Euler:
        currentState = integrateEuler(
            currentTime, currentState, dt, system);
        break;

    case IntegrationMethod::Midpoint:
        currentState = integrateMidpoint(
            currentTime, currentState, dt, system);
        break;

    case IntegrationMethod::RK4:
        currentState = integrateRK4(
            currentTime, currentState, dt, system);
        break;

    default:
        throw std::runtime_error("Unknown integration method");
    }

    // Collision detection
    collision.resolve(currentState);

    currentTime += dt;
}

void Scene4::onDraw(Renderer &renderer)
{
    // Draw mass points
    for (size_t i = 0; i < currentState.positions.size(); ++i)
    {
        renderer.drawSphere(
            currentState.positions[i],
            0.1f,
            pointColors[i]);
    }

    // Draw springs
    for (const auto &spring : springs)
    {
        const glm::vec3 &posA = currentState.positions[spring.a];
        const glm::vec3 &posB = currentState.positions[spring.b];

        renderer.drawLine(
            posA,
            posB,
            glm::vec4(1, 0, 0, 1));
    }

    // Draw simulation box
    renderer.drawWireCube(
        glm::vec3(0),
        glm::vec3(boxSize),
        glm::vec3(1));

    // Update camera directions for mouse interaction
    glm::mat4 inverseCamera = glm::inverse(renderer.camera.viewMatrix);

    right = glm::vec3(
        inverseCamera * glm::vec4(1, 0, 0, 0));

    up = glm::vec3(
        inverseCamera * glm::vec4(0, 1, 0, 0));
}

void Scene4::onGUI()
{
    if (ImGui::Button("Reset Simulation"))
    {
        resetSimulation();
    }

    static char buffer[256] = "4";

    ImGui::InputText(
        "Random Seed",
        buffer,
        sizeof(buffer),
        ImGuiInputTextFlags_CharsDecimal);

    if (ImGui::Button("Generate Random System"))
    {
        try
        {
            unsigned int newSeed = std::stoul(buffer);
            resetSimulation(newSeed);
        }
        catch (const std::exception &)
        {
            // Invalid seed
        }
    }

    ImGui::Separator();

    ImGui::DragFloat(
        "Time step",
        &dt,
        0.0005f,
        0.0001f,
        0.05f,
        "%.4f");

    ImGui::Text("Integration Method");

    const char *currentMethod =
        integrationMethodNames[static_cast<int>(integrationMethod)].c_str();

    if (ImGui::BeginCombo("##IntegrationMethod", currentMethod))
    {
        if (ImGui::Selectable("Euler"))
            integrationMethod = IntegrationMethod::Euler;

        if (ImGui::Selectable("Midpoint"))
            integrationMethod = IntegrationMethod::Midpoint;

        if (ImGui::Selectable("RK4"))
            integrationMethod = IntegrationMethod::RK4;

        ImGui::EndCombo();
    }

    ImGui::Separator();

    // Random force interaction
    if (ImGui::Button("Apply random impulse"))
    {
        std::uniform_real_distribution<float> distribution(-1.0f, 1.0f);

        for (auto &velocity : currentState.velocities)
        {
            velocity += randomForceStrength * glm::vec3(
                                                  distribution(interactionGenerator),
                                                  distribution(interactionGenerator),
                                                  distribution(interactionGenerator));
        }
    }

    ImGui::DragFloat(
        "Random force strength",
        &randomForceStrength,
        0.05f,
        0.5f,
        10.0f,
        "%.2f");

    ImGui::Checkbox("Enable Gravity", &enableGravity);

    ImGui::Text(
        "Simulation time: %.2f",
        currentTime);
}
