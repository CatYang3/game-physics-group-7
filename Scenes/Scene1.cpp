#include "Scene1.h"

void Scene1::init()
{
    // Initialize the temperature field with grid size 2x4 and degrees of freedom 3x6
    TemperatureField2D field;
    field.initialize(2, 4, 3, 6, 0.1f);
    float dt = 0.1f;

    std::cout << field.dx << std::endl;
    std::cout << field.dy << std::endl;

    // Set an initial state for the temperature field
    // Note: rotated the table from the assignment to match the grid layout:
    // m : horizontal axis, n : vertical axis
    std::vector<float> initialState = {
        6.0f, 4.0f, 3.0f,
        5.0f, 3.0f, 2.0f,
        1.0f, 0.0f, -1.0f,
        -1.0f, -1.0f, -2.0f,
        -2.0f, -3.0f, -4.0f,
        -1.0f, -1.0f, -2.0f,
    };
    field.setState(initialState);

    // Perform an explicit step in the simulation
    field.explicitStep(dt);

    std::cout << field.getStateAt(1, 3) << std::endl;
    std::cout << field.getStateAt(0, 3) << std::endl;
    std::cout << field.getStateAt(0, 5) << std::endl;
}