#pragma once
#include "imgui.h"
#include "Scene.h"

class Scene4 : public Scene {
public:
    void init() override;

    void simulateStep() override;

    void onDraw(Renderer &renderer) override;

    void onGUI() override;
private:
    int method = 0; //0 = explicit, 1 = implicit
    ImGuiViewport* viewport = nullptr;
    float inputExtent[2] = {};
    int inputResolution[2] = {};

    int getIndexFromMousePos() const;
};
