#include "Scene2.h"
#include <imgui.h>
#include <algorithm>

void Scene2::init() {
    bodies.clear();

    RigidBody box;
    float mass = 2.0f;
    glm::vec3 extent(1.0f, 0.6f, 0.5f);
    glm::quat r = glm::angleAxis(glm::radians(90.0f), glm::vec3(0, 0, 1));

    initializeBox(box, mass, extent, glm::vec3(0.0f), glm::vec3(0.0f), r, glm::vec3(0.0f));
    applyForce(box, glm::vec3(1, 1, 0), glm::vec3(0.3, 0.5, 0.25));

    bodies.push_back(box);

    lastForce = glm::vec3(0.0f);
}

void Scene2::simulateStep() {
    if (paused || bodies.empty()) return;
    RigidBody &body = bodies[0];

    // Process keyboard input only when the user is not currently typing in a GUI field
    glm::vec3 f(0.0f);
    if (!ImGui::GetIO().WantTextInput) {
        if (ImGui::IsKeyDown(ImGuiKey_W)) f.y += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_S)) f.y -= keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_D)) f.x += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_A)) f.x -= keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_E)) f.z += keyForce;
        if (ImGui::IsKeyDown(ImGuiKey_Q)) f.z -= keyForce;
    }
    lastForce = f;

    for (int s = 0; s < stepsPerFrame; ++s) {
        if (f != glm::vec3(0.0f)) {
            // Attack point: Center of mass or corner (+,+,+) of the cuboid (world coordinates)
            glm::vec3 point = forceAtCenter
                              ? body.x_cm
                              : body.x_cm + body.getRot_r() * (body.extent * 0.5f);
            applyForce(body, f, point);
        }
        Scene::simulateStep(body, dt);
    }
}

void Scene2::onDraw(Renderer &renderer) {
    Scene::onDraw(renderer);
    if (bodies.empty()) return;
    const RigidBody &body = bodies[0];

    renderer.drawCube(body.x_cm, body.r, body.extent, glm::vec4(0.2f, 0.7f, 1.0f, 1.0f));

    // Point of application of the keyboard force, represented as a small red cube
    glm::vec3 point = forceAtCenter
                      ? body.x_cm
                      : body.x_cm + body.getRot_r() * (body.extent * 0.5f);
    glm::quat id(1.0f, 0.0f, 0.0f, 0.0f);
    renderer.drawCube(point, id, glm::vec3(0.06f), glm::vec4(1.0f, 0.2f, 0.2f, 1.0f));
}

void Scene2::onGUI() {
    ImGui::Begin("Simulation");

    ImGui::InputFloat("dt", &dt, 0.001f, 0.01f, "%.4f");
    dt = std::max(dt, 1e-5f);
    ImGui::SliderInt("Steps pro Frame", &stepsPerFrame, 1, 20);
    ImGui::Checkbox("Pause", &paused);
    ImGui::SameLine();
    if (ImGui::Button("Reset")) init();

    ImGui::Separator();
    ImGui::SliderFloat("Tastaturkraft", &keyForce, 0.5f, 30.0f);
    ImGui::Checkbox("Kraft im Schwerpunkt (nur Translation)", &forceAtCenter);
    ImGui::TextUnformatted("W/S: +y/-y | D/A: +x/-x | E/Q: +z/-z");
    ImGui::Text("Aktuelle Kraft: %.2f %.2f %.2f", lastForce.x, lastForce.y, lastForce.z);

    if (!bodies.empty()) {
        const RigidBody &b = bodies[0];
        glm::vec3 P = b.M * b.v_cm;
        float Ekin = 0.5f * b.M * glm::dot(b.v_cm, b.v_cm);
        float Erot = 0.5f * glm::dot(b.w, b.L);

        ImGui::Separator();
        ImGui::Text("x_cm: %.3f %.3f %.3f", b.x_cm.x, b.x_cm.y, b.x_cm.z);
        ImGui::Text("v_cm: %.3f %.3f %.3f", b.v_cm.x, b.v_cm.y, b.v_cm.z);
        ImGui::Text("w:    %.3f %.3f %.3f", b.w.x, b.w.y, b.w.z);
        ImGui::Text("Impuls P: %.3f %.3f %.3f", P.x, P.y, P.z);
        ImGui::Text("Drehimpuls L: %.3f %.3f %.3f (|L|=%.4f)", b.L.x, b.L.y, b.L.z, glm::length(b.L));
        ImGui::Text("E_kin=%.4f  E_rot=%.4f  Summe=%.4f", Ekin, Erot, Ekin + Erot);
        ImGui::Text("|r| = %.6f", glm::length(b.r));
    }
    ImGui::End();
}