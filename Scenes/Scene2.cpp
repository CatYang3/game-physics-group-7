#include "Scene2.h"

#include "imgui.h"

void Scene2::init() {
    initializeField(1, 1, 16, 16);
    initializeParticles(0);
}

void Scene2::simulateStep() {
    explicitStep();
}

void Scene2::onDraw(Renderer &renderer) {
    Scene::onDraw(renderer);

    renderer.drawImage(particles, 16, 16);
}

void Scene2::onGUI() {
    ImGui::DragFloat(
            "Time step",
            &dt,
            0.0005f,
            0.001f,
            0.1f,
            "%.3f"
    );

    ImGui::DragFloat(
            "Diffusivity",
            &v,
            0.005f,
            0.01f,
            1.f,
            "%.2f"
    );
}

