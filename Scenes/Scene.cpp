#include "Scene.h"
#include <imgui.h>
#include "util/pcgsolver.h"

void Scene::onDraw(Renderer &renderer)
{
    renderer.drawWireCube(glm::vec3(0), glm::vec3(5), glm::vec3(1));
}

void Scene::TemperatureField2D::initialize(float m, float n, int dof_m, int dof_n, float velocity)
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
        return 0.0f; // Return 0 for out-of-bounds access
    }
    return state[j * dof_m + i];
}

void Scene::TemperatureField2D::implicitStep(float dt)
{
    auto A = SparseMatrixf(dof_m * dof_n, 5);
    float inv_dx2 = 1.0f / (dx * dx);
    float inv_dy2 = 1.0f / (dy * dy);
    float diagonal = 1.0f + 2.0f * velocity * dt * (inv_dx2 + inv_dy2);
    float off_diagonal_x = -velocity * dt * inv_dx2;
    float off_diagonal_y = -velocity * dt * inv_dy2;

    for (int j = 0; j < dof_n; ++j)
    {
        for (int i = 0; i < dof_m; ++i)
        {
            int index = j * dof_m + i;
            std::vector<int> indices;
            std::vector<float> values;

            // Add neighbors in ascending flattened-index order.
            if (j > 0) {
                indices.push_back(index - dof_m);
                values.push_back(off_diagonal_y);
            }
            if (i > 0) {
                indices.push_back(index - 1);
                values.push_back(off_diagonal_x);
            }

            indices.push_back(index);
            values.push_back(diagonal);

            if (i < dof_m - 1) {
                indices.push_back(index + 1);
                values.push_back(off_diagonal_x);
            }
            if (j < dof_n - 1) {
                indices.push_back(index + dof_m);
                values.push_back(off_diagonal_y);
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
    for (int j = 0; j < dof_n; ++j)
    {
        for (int i = 0; i < dof_m; ++i)
        {
            float tij = getStateAt(i, j);
            float ti_minus1_j = (i > 0) ? getStateAt(i - 1, j) : 0;
            float ti_plus1_j = (i < dof_m - 1) ? getStateAt(i + 1, j) : 0;
            float tij_minus1 = (j > 0) ? getStateAt(i, j - 1) : 0;
            float tij_plus1 = (j < dof_n - 1) ? getStateAt(i, j + 1) : 0;
            float x_component = (ti_minus1_j - 2 * tij + ti_plus1_j) / (dx * dx);
            float y_component = (tij_minus1 - 2 * tij + tij_plus1) / (dy * dy);

            newState[j * dof_m + i] = tij + dt * velocity * (x_component + y_component);
        }
    }
    setState(newState);
}

void Scene::TemperatureField2D::resizeGrid(int new_dof_m, int new_dof_n)
{
    // Update the degrees of freedom and grid spacing while keeping the original state
    std::vector<float> newState(new_dof_m * new_dof_n, 0.0f);
    for (int i = 0; i < new_dof_m; ++i)
    {
        float s = static_cast<float>(i + 1) * (dof_m + 1) / (new_dof_m + 1) - 1.0f;
        int i_old = std::min(static_cast<int>(s), dof_m);
        float fx = s - i_old;
        for (int j = 0; j < new_dof_n; ++j)
        {
            float t = static_cast<float>(j + 1) * (dof_n + 1) / (new_dof_n + 1) -1.0f;
            int j_old = std::min(static_cast<int>(t), dof_n);
            float fy = t - j_old;

            // Bilinear interpolation
            float v00 = getStateAt(i_old, j_old);
            float v01 = getStateAt(i_old, j_old + 1);
            float v10 = getStateAt(i_old + 1, j_old);
            float v11 = getStateAt(i_old + 1, j_old + 1);

            newState[j * new_dof_m + i] = (1 - fx) * (1 - fy) * v00 +
                                           (1 - fx) * fy * v01 +
                                           fx * (1 - fy) * v10 +
                                           fx * fy * v11;
        }
    }
    state = newState;
    dof_m = new_dof_m;
    dof_n = new_dof_n;
    dx = (float)(m) / (dof_m + 1);
    dy = (float)(n) / (dof_n + 1);
}

void Scene::TemperatureField2D::resizeDomain(float new_m, float new_n)
{
    m = new_m;
    n = new_n;
    dx = (float)(m) / (dof_m + 1);
    dy = (float)(n) / (dof_n + 1);
}

std::vector<float> Scene::generateInitialState(int dof_m, int dof_n)
{
    std::vector<float> initialState(dof_m * dof_n, 0.0f);
    for (int j = 0; j < dof_n; ++j)
    {
        for (int i = 0; i < dof_m; ++i)
        {
            initialState[j * dof_m + i] = dis(gen);
        }
    }
    return initialState;
}
