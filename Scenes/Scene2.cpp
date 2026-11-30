#include "Scene2.h"

#include <imgui.h>
#include <glm/gtc/quaternion.hpp>

void Scene2::init()
{
    // Mass and box dimensions
    body.mass = 2.0f;
    body.extent = glm::vec3(1.0f, 0.6f, 0.5f);

    // Initial position and velocity
    body.position = glm::vec3(0.0f);
    body.velocity = glm::vec3(0.0f);

    // Initial orientation: 90 degrees around Z axis
    body.orientation = glm::angleAxis(
        glm::radians(90.0f),
        glm::vec3(0.0f, 0.0f, 1.0f)
    );

    // Initial angular state
    body.angularVelocity = glm::vec3(0.0f);
    body.angularMomentum = glm::vec3(0.0f);

    // Calculate inertia tensor
    body.calculateInertia();

    // Default time step
    dt = 0.01f;

    keyboardForce = glm::vec3(0.0f);
}

void Scene2::simulateStep()
{
    // Apply the keyboard force at the center of mass.
    // Applying it at the center produces no additional torque.
    glm::vec3 force = keyboardForce;

    const glm::vec3 forcePosition =
    body.position + body.orientation * glm::vec3(0.25f, 0.0f, 0.0f);

    body.integrate(keyboardForce, forcePosition, dt);
}

void Scene2::onGUI()
{
    ImGui::Text("Single Rigid Body Simulation");

    // Time step control
    ImGui::SliderFloat(
        "Time Step",
        &dt,
        0.001f,
        0.05f,
        "%.4f"
    );

    ImGui::Separator();

    ImGui::Text("Keyboard Controls:");
    ImGui::Text("Arrow Left / Right: Force along X");
    ImGui::Text("Arrow Up / Down: Force along Y");
    ImGui::Text("Page Up / Page Down: Force along Z");

    // Reset force every GUI frame.
    keyboardForce = glm::vec3(0.0f);

    // Avoid reading keyboard input while ImGui is using it.
    if (!ImGui::GetIO().WantCaptureKeyboard)
    {
        const float forceMagnitude = 5.0f;

        if (ImGui::IsKeyDown(ImGuiKey_RightArrow))
            keyboardForce.x += forceMagnitude;

        if (ImGui::IsKeyDown(ImGuiKey_LeftArrow))
            keyboardForce.x -= forceMagnitude;

        if (ImGui::IsKeyDown(ImGuiKey_UpArrow))
            keyboardForce.y += forceMagnitude;

        if (ImGui::IsKeyDown(ImGuiKey_DownArrow))
            keyboardForce.y -= forceMagnitude;

        if (ImGui::IsKeyDown(ImGuiKey_PageUp))
            keyboardForce.z += forceMagnitude;

        if (ImGui::IsKeyDown(ImGuiKey_PageDown))
            keyboardForce.z -= forceMagnitude;
    }

    ImGui::Separator();

    ImGui::Text(
        "Current Force: (%.2f, %.2f, %.2f)",
        keyboardForce.x,
        keyboardForce.y,
        keyboardForce.z
    );

    ImGui::Text(
        "Position: (%.2f, %.2f, %.2f)",
        body.position.x,
        body.position.y,
        body.position.z
    );

    ImGui::Text(
        "Velocity: (%.2f, %.2f, %.2f)",
        body.velocity.x,
        body.velocity.y,
        body.velocity.z
    );
}

void Scene2::onDraw(Renderer& renderer)
{
    body.onDraw(renderer);
}