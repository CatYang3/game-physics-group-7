#include "Scene.h"

class Scene2 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer &renderer) override;
    void onGUI() override;

private:
    TemperatureField2D field;
    float dt = 0.01f;
    float velocity = 0.1f;
};