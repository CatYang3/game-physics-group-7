#include "Scene.h"

class Scene3 : public Scene
{
public:
    virtual void init() override;
    virtual void simulateStep() override;
    virtual void onDraw(Renderer& renderer) override;
    virtual void onGUI() override;
private:
private:
    glm::vec3 x0, x1;
    glm::vec3 v0, v1;

    float m_0 = 10.0f;
    float m_1 = 10.0f;
    float k = 40.0f; // stiffness

    float L = 1.0f; // rest length
    float dt = 0.005f;

    State currentState;
    float currentTime = 0.0f;
    System system;
};