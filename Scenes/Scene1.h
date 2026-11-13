#include "Scene.h"

class Scene1 : public Scene
{
public:
    virtual void init() override;
private:
    System system;
};