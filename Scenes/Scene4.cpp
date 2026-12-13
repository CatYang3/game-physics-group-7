#include "Scene4.h"


void Scene4::init() {
    dt = 0.0001f; //very low timestep so the explicit method works
    initializeField(1, 1, 256, 256);
    initializeParticles(0);
    initializeMatrix();

    viewport = ImGui::GetMainViewport();
}

void Scene4::simulateStep() {
    if (method == 0) {
        explicitStep();
    } else {
        implicitStep();
    }

    if (ImGui::IsKeyDown(ImGuiKey_MouseLeft)) {
        int index = getIndexFromMousePos();

        if (particles[index] < 1.f) {
            particles[index] += 0.001f;
        }
    } else if (ImGui::IsKeyDown(ImGuiKey_MouseRight)) {
        int index = getIndexFromMousePos();

        if (particles[index] > 0.f) {
            particles[index] -= 0.001f;
        }
    }
}

int Scene4::getIndexFromMousePos() const {
    ImVec2 mousePos = ImGui::GetMousePos();

    int i = n * mousePos.x / viewport->Size.x;
    int j = m * mousePos.y / viewport->Size.y;
    return i + j * n;
}

void Scene4::onDraw(Renderer &renderer) {
    Scene::onDraw(renderer);

    renderer.drawImage(particles, m, n);
}

void Scene4::onGUI() {
    ImGui::DragFloat(
            "Time step",
            &dt,
            0.0005f,
            0.0001f,
            0.01f,
            "%.4f"
    );

    ImGui::DragFloat(
            "Diffusivity",
            &v,
            0.005f,
            0.01f,
            1.f,
            "%.2f"
    );

    const char* methodLabel;
    if (method == 0) {
        methodLabel = "Explicit";
    } else {
        methodLabel = "Implicit";
    }

    ImGui::Text("Integration Scheme");
    if (ImGui::BeginCombo("##", methodLabel)) {
        if (ImGui::Selectable("Explicit")) {
            method = 0;
        }
        if (ImGui::Selectable("Implicit")) {
            method = 1;
        }
        ImGui::EndCombo();
    }

    ImGui::InputFloat2("Domain Extent", inputExtent);

    if (ImGui::Button("Apply Domain Extent")) {
        if (inputExtent[0] > 0 && inputExtent[1] > 0) {
            initializeField(inputExtent[0], inputExtent[1], m, n);
        }
        initializeMatrix();
    }

    ImGui::InputInt2("Resolution", inputResolution);

    if (ImGui::Button("Apply Resolution")) {
        if (inputResolution[0] > 0 || inputResolution[1] > 0) {
            initializeField(m_o, n_o, inputResolution[0], inputResolution[1]);
        }
        initializeMatrix();

        particles.clear();
        initializeParticles(0);
    }
}
