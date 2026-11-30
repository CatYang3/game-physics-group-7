#include "Scene4.h"

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include <util/CollisionDetection.h>

namespace
{
constexpr float groundHeight = -2.4f;
constexpr float restitution = 0.2f;
constexpr float penetrationSlop = 0.001f;
constexpr float correctionPercent = 0.8f;
const glm::vec3 gravity(0.0f, 0.0f, -9.81f);

glm::mat4 makeWorldTransform(const RigidBody& body)
{
    return glm::translate(glm::mat4(1.0f), body.position) *
           glm::mat4_cast(body.orientation) *
           glm::scale(glm::mat4(1.0f), body.extent);
}

glm::mat3 inverseInertiaWorld(const RigidBody& body)
{
    const glm::mat3 rotation = glm::mat3_cast(body.orientation);
    const glm::mat3 inertiaWorld =
        rotation * body.inertiaBody * glm::transpose(rotation);
    return glm::inverse(inertiaWorld);
}

glm::vec3 velocityAtPoint(const RigidBody& body, const glm::vec3& point)
{
    return body.velocity +
           glm::cross(body.angularVelocity, point - body.position);
}

void applyImpulse(RigidBody& bodyA, RigidBody& bodyB,
                  const glm::vec3& point, const glm::vec3& normal,
                  float contactRestitution)
{
    const glm::vec3 rA = point - bodyA.position;
    const glm::vec3 rB = point - bodyB.position;
    const glm::vec3 relativeVelocity =
        velocityAtPoint(bodyA, point) - velocityAtPoint(bodyB, point);
    const float normalSpeed = glm::dot(relativeVelocity, normal);

    if (normalSpeed >= 0.0f)
        return;

    const float inverseMassA = 1.0f / bodyA.mass;
    const float inverseMassB = 1.0f / bodyB.mass;
    const glm::vec3 angularA = glm::cross(rA, normal);
    const glm::vec3 angularB = glm::cross(rB, normal);
    const glm::mat3 inverseInertiaA = inverseInertiaWorld(bodyA);
    const glm::mat3 inverseInertiaB = inverseInertiaWorld(bodyB);
    const float effectiveInverseMass =
        inverseMassA + inverseMassB +
        glm::dot(angularA, inverseInertiaA * angularA) +
        glm::dot(angularB, inverseInertiaB * angularB);

    if (effectiveInverseMass <= 0.0f)
        return;

    const float impulseMagnitude =
        -(1.0f + contactRestitution) * normalSpeed / effectiveInverseMass;
    const glm::vec3 impulse = impulseMagnitude * normal;

    bodyA.velocity += impulse * inverseMassA;
    bodyB.velocity -= impulse * inverseMassB;
    bodyA.angularMomentum += glm::cross(rA, impulse);
    bodyB.angularMomentum -= glm::cross(rB, impulse);
    bodyA.angularVelocity = inverseInertiaA * bodyA.angularMomentum;
    bodyB.angularVelocity = inverseInertiaB * bodyB.angularMomentum;
}

glm::vec3 lowestPoint(const RigidBody& body)
{
    const glm::mat3 rotation = glm::mat3_cast(body.orientation);
    const glm::vec3 halfExtent = 0.5f * body.extent;
    glm::vec3 localPoint;
    for (int axis = 0; axis < 3; ++axis)
        localPoint[axis] = rotation[axis][2] > 0.0f
                               ? -halfExtent[axis]
                               : halfExtent[axis];
    return body.position + rotation * localPoint;
}

void correctPenetration(RigidBody& bodyA, RigidBody& bodyB,
                        const glm::vec3& normal, float depth)
{
    const float inverseMassA = 1.0f / bodyA.mass;
    const float inverseMassB = 1.0f / bodyB.mass;
    const float totalInverseMass = inverseMassA + inverseMassB;
    if (totalInverseMass <= 0.0f)
        return;

    const float correctionDepth =
        glm::max(depth - penetrationSlop, 0.0f) * correctionPercent;
    const glm::vec3 correction = correctionDepth / totalInverseMass * normal;
    bodyA.position += correction * inverseMassA;
    bodyB.position -= correction * inverseMassB;
}
}

void Scene4::init()
{
    const std::array<glm::vec3, 4> startPositions = {
        glm::vec3(-0.25f, 0.0f, 0.5f),
        glm::vec3(0.25f, 0.0f, 1.3f),
        glm::vec3(-0.25f, 0.0f, 2.1f),
        glm::vec3(0.25f, 0.0f, 2.9f)
    };

    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        RigidBody& body = bodies[i];
        body.mass = 2.0f;
        body.extent = glm::vec3(1.0f, 0.6f, 0.5f);
        body.position = startPositions[i];
        body.velocity = glm::vec3(0.0f);
        body.orientation = glm::angleAxis(
            glm::radians((i % 2 == 0) ? 0.0f : 12.0f),
            glm::vec3(0.0f, 0.0f, 1.0f));
        body.angularVelocity = glm::vec3(0.0f);
        body.angularMomentum = glm::vec3(0.0f);
        body.calculateInertia();
    }

    dt = 0.01f;
    gravityEnabled = true;
    selectedBody = 0;
    forceInput = glm::vec3(8.0f, 0.0f, 0.0f);
    forceOffset = glm::vec3(0.0f);
    pendingForce = glm::vec3(0.0f);
    forcePending = false;
}

void Scene4::simulateStep()
{
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        RigidBody& body = bodies[i];
        glm::vec3 force = gravityEnabled ? body.mass * gravity : glm::vec3(0.0f);
        glm::vec3 forcePosition = body.position;

        if (forcePending && static_cast<int>(i) == selectedBody)
        {
            force += pendingForce;
            forcePosition += body.orientation * forceOffset;
        }

        body.integrate(force, forcePosition, dt);
    }

    // Resolve each body pair with the supplied oriented-box SAT detector.
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        for (std::size_t j = i + 1; j < bodies.size(); ++j)
        {
            glm::mat4 worldFromA = makeWorldTransform(bodies[i]);
            glm::mat4 worldFromB = makeWorldTransform(bodies[j]);
            const CollisionInfo collision =
                collisionTools::checkCollisionSAT(worldFromA, worldFromB);
            if (!collision.isColliding)
                continue;

            const glm::vec3 normal = glm::normalize(collision.normalWorld);
            applyImpulse(bodies[i], bodies[j], collision.collisionPointWorld,
                         normal, restitution);
            correctPenetration(bodies[i], bodies[j], normal, collision.depth);
        }
    }

    // The world uses +Z as up; the floor is a plane at z = groundHeight.
    for (RigidBody& body : bodies)
    {
        const glm::vec3 contactPoint = lowestPoint(body);
        const float depth = groundHeight - contactPoint.z;
        if (depth <= 0.0f)
            continue;

        const glm::vec3 floorNormal(0.0f, 0.0f, 1.0f);
        const glm::vec3 contactVelocity = velocityAtPoint(body, contactPoint);
        const float normalSpeed = glm::dot(contactVelocity, floorNormal);
        if (normalSpeed < 0.0f)
        {
            const glm::vec3 r = contactPoint - body.position;
            const glm::vec3 angularTerm = glm::cross(r, floorNormal);
            const glm::mat3 inverseInertia = inverseInertiaWorld(body);
            const float effectiveInverseMass =
                1.0f / body.mass +
                glm::dot(angularTerm, inverseInertia * angularTerm);
            const float impulseMagnitude =
                -(1.0f + restitution) * normalSpeed / effectiveInverseMass;
            const glm::vec3 impulse = impulseMagnitude * floorNormal;

            body.velocity += impulse / body.mass;
            body.angularMomentum += glm::cross(r, impulse);
            body.angularVelocity = inverseInertia * body.angularMomentum;
        }

        body.position.z += glm::max(depth - penetrationSlop, 0.0f) * correctionPercent;
    }

    forcePending = false;
    pendingForce = glm::vec3(0.0f);
}

void Scene4::onGUI()
{
    ImGui::Text("Four-body gravity and collision simulation");
    ImGui::SliderFloat("Time Step", &dt, 0.001f, 0.03f, "%.4f");
    ImGui::Checkbox("Gravity", &gravityEnabled);
    ImGui::Separator();

    const char* bodyNames[] = {"Body 1", "Body 2", "Body 3", "Body 4"};
    ImGui::Combo("Apply force to", &selectedBody, bodyNames, 4);
    ImGui::InputFloat3("Force", &forceInput.x);
    ImGui::InputFloat3("Local force offset", &forceOffset.x);
    if (ImGui::Button("Apply force for one step"))
    {
        pendingForce = forceInput;
        forcePending = true;
    }
    ImGui::Text("Forces are applied at the selected body's local offset.");

    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const RigidBody& body = bodies[i];
        ImGui::Text("Body %d: position (%.2f, %.2f, %.2f), velocity (%.2f, %.2f, %.2f)",
                    static_cast<int>(i + 1),
                    body.position.x, body.position.y, body.position.z,
                    body.velocity.x, body.velocity.y, body.velocity.z);
    }
}

void Scene4::onDraw(Renderer& renderer)
{
    Scene::onDraw(renderer);
    renderer.drawCube(glm::vec3(0.0f, 0.0f, groundHeight - 0.1f),
                      glm::quat(1.0f, 0.0f, 0.0f, 0.0f),
                      glm::vec3(12.0f, 12.0f, 0.2f),
                      glm::vec4(0.35f, 0.35f, 0.4f, 1.0f));
    for (const RigidBody& body : bodies)
        body.onDraw(renderer);
}
