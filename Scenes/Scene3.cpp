#include "Scene3.h"
#include "imgui.h"

void Scene3::init()
{
    field.initialize(1, 1, 16, 16, velocity);
    field.setState(generateInitialState(16, 16));
}

void Scene3::simulateStep()
{
    field.implicitStep(dt);
}

void Scene3::onDraw(Renderer &renderer)
{
    Scene::onDraw(renderer);

    renderer.drawImage(field.getState(), 16, 16);
}

void Scene3::onGUI()
{
    ImGui::SliderFloat("dt", &dt, 0.001f, 0.1f);
    ImGui::SliderFloat("velocity", &velocity, 0.01f, 1.0f);
}