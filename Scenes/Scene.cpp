#include "Scene.h"
#include <imgui.h>
#include "util/pcgsolver.h"

void Scene::onDraw(Renderer &renderer)
{
    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void Scene::TemperatureField2D::initialize(int m, int n, int dof_m, int dof_n, float velocity)
{
    this->m = m;
    this->n = n;
    this->dof_m = dof_m;
    this->dof_n = dof_n;
    this->velocity = velocity;
    this->dx = (float)(m) / (dof_m + 1);
    this->dy = (float)(n) / (dof_n + 1);
}

void Scene::TemperatureField2D::setState(const std::vector<float> &state)
{
    if (state.size() != dof_m * dof_n)
    {
        throw std::invalid_argument("State vector size does not match degrees of freedom.");
    }
    this->state = state;
}

std::vector<float> Scene::TemperatureField2D::getState() const
{
    return this->state;
}

float Scene::TemperatureField2D::getStateAt(int i, int j) const
{
    if (i < 0 || i >= dof_m || j < 0 || j >= dof_n)
    {
        throw std::out_of_range("Index out of bounds.");
    }
    return state[i * dof_n + j];
}

void Scene::TemperatureField2D::implicitStep(float dt)
{
    auto A = SparseMatrixf(dof_m * dof_n, 5);
    float inv_dx2 = 1.0f / (dx * dx);
    float inv_dy2 = 1.0f / (dy * dy);
    float diagonal = 1.0f + 2.0f * velocity * dt * (inv_dx2 + inv_dy2);
    float off_diagonal_x = -velocity * dt * inv_dx2;
    float off_diagonal_y = -velocity * dt * inv_dy2;

    for (int i = 0; i < dof_m; ++i)
    {
        for (int j = 0; j < dof_n; ++j)
        {
            int index = i * dof_n + j;
            std::vector<int> indices;
            std::vector<float> values;

            // Add neighbors in ascending flattened-index order.
            if (i > 0) {
                indices.push_back(index - dof_n);
                values.push_back(off_diagonal_x);
            }
            if (j > 0) {
                indices.push_back(index - 1);
                values.push_back(off_diagonal_y);
            }

            indices.push_back(index);
            values.push_back(diagonal);

            if (j < dof_n - 1) {
                indices.push_back(index + 1);
                values.push_back(off_diagonal_y);
            }
            if (i < dof_m - 1) {
                indices.push_back(index + dof_n);
                values.push_back(off_diagonal_x);
            }

            A.add_sparse_row(index, indices, values);
        }
    }
    SparsePCGSolver<float> solver;
    std::vector<float> newState(dof_m * dof_n, 0.0f);
    float relative_residual;
    int iterations;
    solver.solve(A, state, newState, relative_residual, iterations);
    setState(newState);
}

void Scene::TemperatureField2D::explicitStep(float dt)
{
    std::vector<float> newState(dof_m * dof_n, 0.0f);
    for (int i = 0; i < dof_m; ++i)
    {
        for (int j = 0; j < dof_n; ++j)
        {
            float tij = getStateAt(i, j);
            float ti_minus1_j = (i > 0) ? getStateAt(i - 1, j) : 0;
            float ti_plus1_j = (i < dof_m - 1) ? getStateAt(i + 1, j) : 0;
            float tij_minus1 = (j > 0) ? getStateAt(i, j - 1) : 0;
            float tij_plus1 = (j < dof_n - 1) ? getStateAt(i, j + 1) : 0;
            float x_component = (ti_minus1_j - 2 * tij + ti_plus1_j) / (dx * dx);
            float y_component = (tij_minus1 - 2 * tij + tij_plus1) / (dy * dy);

            newState[i * dof_n + j] = tij + dt * velocity * (x_component + y_component);
        }
    }
    setState(newState);
}

std::vector<float> Scene::generateInitialState(int dof_m, int dof_n)
{
    std::vector<float> initialState(dof_m * dof_n, 0.0f);
    for (int i = 0; i < dof_m; ++i)
    {
        for (int j = 0; j < dof_n; ++j)
        {
            initialState[i * dof_n + j] = dis(gen);
        }
    }
    return initialState;
}
