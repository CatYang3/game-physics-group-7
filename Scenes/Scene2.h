#include "Scene.h"

class Scene2 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer& renderer) override;
    void onGUI() override;

private:
    RigidBody body;

    float dt = 0.01f;

    glm::vec3 keyboardForce = glm::vec3(0.0f);
};