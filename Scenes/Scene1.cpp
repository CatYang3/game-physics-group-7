#include "Scene1.h"

#include <iostream>
#include <glm/gtx/string_cast.hpp>

void Scene1::init() {
    glm::vec3 pointAInitialPosition = glm::vec3(0, 0, 0);
    glm::vec3 pointBInitialPosition = glm::vec3(0, 2, 0);
    glm::vec3 pointAInitialVelocity = glm::vec3(-1, 0, 0);
    glm::vec3 pointBInitialVelocity = glm::vec3(1, 0, 0);
    State initialState;
    initialState.positions = { pointAInitialPosition, pointBInitialPosition };
    initialState.velocities = { pointAInitialVelocity, pointBInitialVelocity };
    Spring spring = {0, 1, 40.0f, 1.0f}; // Connect point A and point B with a spring
    system.masses = { 10.0f, 10.0f }; // Set masses for point A and point B
    system.forces.push_back(springForce({ spring })); // Add spring force to the system

    std::cout << "Initial Values:" << std::endl;
    std::cout << "Masspoint 0 \n"
              << "position: " << glm::to_string(initialState.positions[0]) << "\n"
              << "Velocity: " << glm::to_string(initialState.velocities[0]) << "\n" << std::endl;
    std::cout << "Masspoint 1 \n"
              << "position: " << glm::to_string(initialState.positions[1]) << "\n"
              << "Velocity: " << glm::to_string(initialState.velocities[1]) << "\n" << std::endl;


    State eulerState = integrateEuler(0.0f, initialState, 0.1f, system);
    std::cout << "After 0.1s using Euler Method:" << std::endl;
    std::cout << "Masspoint 0 \n"
              << "position: " << glm::to_string(eulerState.positions[0]) << "\n"
              << "Velocity: " << glm::to_string(eulerState.velocities[0]) << "\n" << std::endl;
    std::cout << "Masspoint 1 \n"
              << "position: " << glm::to_string(eulerState.positions[1]) << "\n"
              << "Velocity: " << glm::to_string(eulerState.velocities[1]) << "\n" << std::endl;

    State midpointState = integrateMidpoint(0.0f, initialState, 0.1f, system);
    std::cout << "After 0.1s using Midpoint Method:" << std::endl;
    std::cout << "Masspoint 0 \n"
              << "position: " << glm::to_string(midpointState.positions[0]) << "\n"
              << "Velocity: " << glm::to_string(midpointState.velocities[0]) << "\n" << std::endl;
    std::cout << "Masspoint 1 \n"
              << "position: " << glm::to_string(midpointState.positions[1]) << "\n"
              << "Velocity: " << glm::to_string(midpointState.velocities[1]) << "\n" << std::endl;

}

