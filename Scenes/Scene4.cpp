#include "Scene4.h"
#include "imgui.h"

void Scene4::init()
{
    field.initialize(1, 1, dof_m, dof_n, velocity);
    field.setState(generateInitialState(dof_m, dof_n));

    viewport = ImGui::GetMainViewport();
}

void Scene4::simulateStep()
{
    if (!isPaused) {
        if (useImplicit)
            field.implicitStep(dt);
        else
            field.explicitStep(dt);
    }

    indexAtMousePosition = getIndexFromMousePosition();
    if (mouseInteractionEnabled) {
        if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            field.state[indexAtMousePosition] = 1.0f; // Set the clicked cell to a high temperature
        } else if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
            field.state[indexAtMousePosition] = 0.0f; // Set the clicked cell to a low temperature
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Space)) {
        isPaused = !isPaused; // Toggle pause state when spacebar is pressed
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F)) {
        mouseInteractionEnabled = !mouseInteractionEnabled; // Toggle mouse interaction when 'F' key is pressed
    }
}

void Scene4::onDraw(Renderer &renderer)
{
    Scene::onDraw(renderer);

    renderer.drawImage(field.getState(), field.dof_m, field.dof_n);
}

void Scene4::onGUI()
{
    ImGui::Checkbox("Pause Simulation (also Space key)", &isPaused);
    ImGui::Text("Click on the grid to set the temperature at that point. ");
    ImGui::Text("Left click sets high temperature, right click sets low temperature.");
    ImGui::Checkbox("Enable Mouse Interaction (also F key)", &mouseInteractionEnabled);
    ImGui::SliderFloat("dt", &dt, 0.001f, 0.1f);
    ImGui::SliderFloat("velocity", &velocity, 0.01f, 1.0f);
    ImGui::Checkbox("Use Implicit Method", &useImplicit);
    ImGui::Value("Temperature at Mouse Position", field.state[indexAtMousePosition]);

    ImGui::Text("Grid Size: %d x %d", field.dof_m, field.dof_n);

    ImGui::SliderInt("Grid Size (dof_m)", &dof_m, 4, 32);
    ImGui::SliderInt("Grid Size (dof_n)", &dof_n, 4, 32);
    if (ImGui::Button("Resize Grid")) {
        field.resizeGrid(dof_m, dof_n);
    }

    ImGui::SliderFloat("Domain Size (m)", &field.m, 1.0f, 10.0f);
    ImGui::SliderFloat("Domain Size (n)", &field.n, 1.0f, 10.0f);
    if (ImGui::Button("Resize Domain")) {
        field.resizeDomain(field.m, field.n);
    }
    ImGui::Text("delta x: %.4f, delta y: %.4f", field.dx, field.dy);
}

int Scene4::getIndexFromMousePosition()
{
    ImVec2 mousePos = ImGui::GetMousePos();
    float mouseX = mousePos.x / viewport->Size.x;
    float mouseY = mousePos.y / viewport->Size.y;

    int i = static_cast<int>(mouseY * field.dof_m);
    int j = static_cast<int>(mouseX * field.dof_n);

    // Clamp the indices to be within bounds
    i = std::max(0, std::min(i, field.dof_m - 1));
    j = std::max(0, std::min(j, field.dof_n - 1));

    return i * field.dof_n + j;
}