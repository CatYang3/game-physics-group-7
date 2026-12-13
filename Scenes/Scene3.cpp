#include "Scene3.h"

#include "imgui.h"

void Scene3::init() {
    initializeField(1, 1, 16, 16);
    initializeParticles(0);
    initializeMatrix();
}

void Scene3::simulateStep() {
    implicitStep();
}

void Scene3::onDraw(Renderer &renderer) {
    Scene::onDraw(renderer);

    renderer.drawImage(particles, 16, 16);
}

void Scene3::onGUI() {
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
