#include "Scene2.h"
#include "imgui.h"

void Scene2::init()
{
    field.initialize(1, 1, 16, 16, velocity);
    field.setState(generateInitialState(16, 16));
}

void Scene2::simulateStep()
{
    field.explicitStep(dt);
}

void Scene2::onDraw(Renderer &renderer)
{
    Scene::onDraw(renderer);

    renderer.drawImage(field.getState(), 16, 16);
}

void Scene2::onGUI()
{
    ImGui::SliderFloat("dt", &dt, 0.001f, 0.1f);
    ImGui::SliderFloat("velocity", &velocity, 0.01f, 1.0f);
}