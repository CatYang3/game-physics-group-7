#include "Scene.h"

#include "util/pcgsolver.h"

void Scene::onDraw(Renderer &renderer) {
    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void Scene::initializeField(float m_o, float n_o, int m, int n) {
    // dimensions in physical domain -> Omega(0, m_0) x Omega(0, n_o)
    this->m_o = m_o;
    this->n_o = n_o;

    // array dimensions
    this->m = m;
    this->n = n;

    dx = n_o / (n + 1);
    dy = m_o / (m + 1);
}

void Scene::initializeMatrix() {
    float l_x = (v * dt) / (dx * dx);
    float l_y = (v * dt) / (dy * dy);

    float l_xy = 1 + 2 * l_x + 2 * l_y;

    A = SparseMatrix<float>(n * m, 5);

    std::vector<int> indices;
    std::vector<float> values;

    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < n; ++j) {
            if (i > 0) {
                indices.push_back(j + i * n - n);
                values.push_back(-l_y); //will be multiplied with T_i-1,j
            }
            if (j > 0) {
                indices.push_back(j + i * n - 1);
                values.push_back(-l_x); //will be multiplied with T_i,j-1
            }

            indices.push_back(j + i * n);
            values.push_back(l_xy); //main diagonal, will be multiplied with T_i,j

            if (j < n - 1) {
                indices.push_back(j + i * n + 1);
                values.push_back(-l_x);
            }
            if (i < m - 1) {
                indices.push_back(j + i * n + n);
                values.push_back(-l_y);
            }

            A.add_sparse_row(j + i * n, indices, values);

            /*
            for (int k = 0; k < indices.size(); ++k) {
                std::cout << "(" << indices[k] << " " << values[k] << ")";
            }

            std::cout << std::endl;
            */

            indices.clear();
            values.clear();
        }
    }
}


void Scene::initializeParticles(int mode) {
    switch (mode) {
        case 0:
            for (int i = 0; i < m * n; ++i) {
                particles.push_back(dis(gen));
            }
            break;
        case 1:
        default:
            std::cout << "not implemented yet :(" << std::endl;
    }
}


void Scene::implicitStep() {
    std::vector<float> x;
    x.resize(m * n);
    SparsePCGSolver<float> solver;

    float resout = 0.f; // i don't really know what these are for tbh
    int itout = 0.f;

    solver.solve(A, particles, x, resout, itout);
    particles = x;
}

void Scene::explicitStep() {
    std::vector<float> x;
    x.reserve(m * n);

    float T_ij; //T_i,j

    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < n; ++j) {
            float T_pi = 0.f; //T_i+1,j
            float T_ni = 0.f; //T_i-1,j

            float T_pj = 0.f; //T_i,j+1
            float T_nj = 0.f; //T_i,j-1

            if (i > 0) {
                T_ni = particles[j + i * n - n];
            }
            if (j > 0) {
                T_nj = particles[j + i * n - 1];
            }

            T_ij = particles[j + i * n];

            if (j < n - 1) {
                T_pj = particles[j + i * n + 1];
            }
            if (i < m - 1) {
                T_pi = particles[j + i * n + n];
            }

            float term_x = (T_pj - 2 * T_ij + T_nj)/(dx * dx);
            float term_y = (T_pi - 2 * T_ij + T_ni)/(dy * dy);

            x.push_back(v * dt * (term_x + term_y) + T_ij);
        }
    }
    particles = x;
}
