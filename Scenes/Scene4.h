#include "Scene.h"
#include "imgui.h"

class Scene4 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer &renderer) override;
    void onGUI() override;

private:
    TemperatureField2D field;
    int dof_m = 16; // only used for GUI and initialization, actual grid size is stored in field.dof_m and field.dof_n
    int dof_n = 16;
    bool useImplicit = true;
    float dt = 0.01f;
    float velocity = 0.1f;

    ImGuiViewport* viewport = nullptr;

    int getIndexFromMousePosition();
    int indexAtMousePosition = 0;
    bool mouseInteractionEnabled = false;
    bool isPaused = false;
};