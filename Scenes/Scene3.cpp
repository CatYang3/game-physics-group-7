#include "Scene3.h"
#include <imgui.h>

void Scene3::init()
{
    x0 = glm::vec3(0.0f, 0.0f, 0.0f);
    v0 = glm::vec3(-1.0f, 0.0f, 0.0f);

    x1 = glm::vec3(0.0f, 2.0f, 0.0f);
    v1 = glm::vec3(1.0f, 0.0f, 0.0f);

    dt = 0.005f;

    State initialState;
    initialState.positions = { x0, x1 };
    initialState.velocities = { v0, v1 };
    currentState = initialState;
    system.masses = { m_0, m_1 };
    Spring spring = {0, 1, k, L};
    system.forces.push_back(springForce({spring}));
}

void Scene3::simulateStep()
{
    State newState = integrateMidpoint(currentTime, currentState, dt, system);
    currentState = newState;
    currentTime += dt;
}


void Scene3::onDraw(Renderer& renderer)
{
    // Draw the two masses
    renderer.drawSphere(currentState.positions[0], 0.1f, glm::vec4(1, 0, 0, 1));
    renderer.drawSphere(currentState.positions[1], 0.1f, glm::vec4(0, 0, 1, 1));

    // Draw the spring connecting the masses
    renderer.drawLine(currentState.positions[0], currentState.positions[1], glm::vec3(1, 1, 1));

    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void Scene3::onGUI()
{
    ImGui::DragFloat(
            "Time step",
            &dt,
            0.0005f,
            0.0001f,
            0.05f,
            "%.4f"
    );
}