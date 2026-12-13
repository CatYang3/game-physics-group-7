#include "Scene1.h"


void Scene1::init() {
    particles = {6, 5, 1, -1, -2, -1,
                 4, 3, 0, -1, -3, -1,
                 3, 2, -1, -2, -4, -2};
    initializeField(2, 4, 3, 6);
    explicitStep();

    std::cout << "T_{1,3} = " << particles[9] << std::endl;
    std::cout << "T_{0,3} = " << particles[3] << std::endl;
    std::cout << "T_{0,5} = " << particles[5] << std::endl;
}
