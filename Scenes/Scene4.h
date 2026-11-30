#include "Scene.h"

#include <array>

class Scene4 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer& renderer) override;
    void onGUI() override;

private:
    std::array<RigidBody, 4> bodies;
    float dt = 0.01f;
    bool gravityEnabled = true;
    int selectedBody = 0;
    glm::vec3 forceInput = glm::vec3(8.0f, 0.0f, 0.0f);
    glm::vec3 forceOffset = glm::vec3(0.0f);
    glm::vec3 pendingForce = glm::vec3(0.0f);
    bool forcePending = false;
};
