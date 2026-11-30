#include "Scene.h"

class Scene1 : public Scene
{
public:
    void init() override;

    void onDraw(Renderer& renderer) override;


private:
    RigidBody body;
};