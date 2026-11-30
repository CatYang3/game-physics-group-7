#include "Scene.h"

class Scene3 : public Scene
{
public:
    void init() override;
    void simulateStep() override;
    void onDraw(Renderer& renderer) override;
    void onGUI() override;

private:
    RigidBody bodyA;
    RigidBody bodyB;
    float dt = 0.01f;
    bool collisionReported = false;
};
