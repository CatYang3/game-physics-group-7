#include "Scene3.h"

#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include <util/CollisionDetection.h>

#include <iostream>


namespace
{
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
}

void Scene3::init()
{
    constexpr float pi = 3.14159265358979323846f;
    constexpr float cornerSupport = 0.8f / glm::root_two<float>();

    for (RigidBody* body : {&bodyA, &bodyB})
    {
        body->mass = 2.0f;
        body->extent = glm::vec3(1.0f, 0.6f, 0.5f);
        body->velocity = glm::vec3(0.0f);
        body->angularVelocity = glm::vec3(0.0f);
        body->angularMomentum = glm::vec3(0.0f);
        body->calculateInertia();
    }

    bodyA.color = glm::vec4(0.1f,0.7f, 0.17f,1.0f);

    // A's +X face is at x=0.3. B's unique leftmost corner is aimed at
    // (0.3, 0, 0), with a 1.25-unit gap and no initial angular velocity.
    bodyA.position = glm::vec3(0.0f);
    bodyA.orientation = glm::angleAxis(0.5f * pi, glm::vec3(0, 0, 1));

    bodyB.orientation = glm::angleAxis(0.25f * pi, glm::vec3(0, 0, 1));
    bodyB.position = glm::vec3(
        0.3f + cornerSupport + 1.25f,
        0.1f / glm::root_two<float>(),
        0.25f
    );
    bodyB.velocity = glm::vec3(-1.0f, 0.0f, 0.0f);

    dt = 0.01f;
    collisionReported = false;
}

void Scene3::simulateStep()
{
    const glm::vec3 noForce(0.0f);
    bodyA.integrate(noForce, bodyA.position, dt);
    bodyB.integrate(noForce, bodyB.position, dt);

    glm::mat4 worldFromA = makeWorldTransform(bodyA);
    glm::mat4 worldFromB = makeWorldTransform(bodyB);
    const CollisionInfo collision =
        collisionTools::checkCollisionSAT(worldFromA, worldFromB);

    if (!collision.isColliding)
        return;

    const glm::vec3 normal = glm::normalize(collision.normalWorld);
    const glm::vec3 rA = collision.collisionPointWorld - bodyA.position;
    const glm::vec3 rB = collision.collisionPointWorld - bodyB.position;
    const glm::vec3 relativeVelocity =
        velocityAtPoint(bodyA, collision.collisionPointWorld) -
        velocityAtPoint(bodyB, collision.collisionPointWorld);
    const float relativeNormalSpeed = glm::dot(relativeVelocity, normal);

    if (relativeNormalSpeed < -1e-5f)
    {
        constexpr float restitution = 1.0f;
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
        const float impulseMagnitude =
            -(1.0f + restitution) * relativeNormalSpeed /
            effectiveInverseMass;
        const glm::vec3 impulseOnA = impulseMagnitude * normal;

        bodyA.velocity += impulseOnA * inverseMassA;
        bodyB.velocity -= impulseOnA * inverseMassB;
        bodyA.angularMomentum += glm::cross(rA, impulseOnA);
        bodyB.angularMomentum -= glm::cross(rB, impulseOnA);
        bodyA.angularVelocity = inverseInertiaA * bodyA.angularMomentum;
        bodyB.angularVelocity = inverseInertiaB * bodyB.angularMomentum;

        if (!collisionReported)
        {
            std::cout << "\n===== Scene 3: Collision =====\n"
                      << "Contact point: "
                      << collision.collisionPointWorld.x << ", "
                      << collision.collisionPointWorld.y << ", "
                      << collision.collisionPointWorld.z << "\n"
                      << "Impulse direction on A: "
                      << normal.x << ", " << normal.y << ", " << normal.z << "\n"
                      << "Pre-impact relative contact velocity: "
                      << relativeVelocity.x << ", " << relativeVelocity.y << ", "
                      << relativeVelocity.z << "\n"
                      << "Impulse on A: "
                      << impulseOnA.x << ", " << impulseOnA.y << ", "
                      << impulseOnA.z << "\n"
                      << "Post-impact velocity A: "
                      << bodyA.velocity.x << ", " << bodyA.velocity.y << ", "
                      << bodyA.velocity.z << "\n"
                      << "Post-impact velocity B: "
                      << bodyB.velocity.x << ", " << bodyB.velocity.y << ", "
                      << bodyB.velocity.z << "\n"
                      << "==============================\n";
            collisionReported = true;
        }
    }

    // Correct only the overlap; collision depth is not part of the impulse.
    constexpr float penetrationSlop = 0.001f;
    constexpr float correctionPercent = 0.8f;
    const float inverseMassA = 1.0f / bodyA.mass;
    const float inverseMassB = 1.0f / bodyB.mass;
    const float correctionDepth =
        glm::max(collision.depth - penetrationSlop, 0.0f) * correctionPercent;
    const glm::vec3 correction =
        correctionDepth / (inverseMassA + inverseMassB) * normal;
    bodyA.position += correction * inverseMassA;
    bodyB.position -= correction * inverseMassB;
}

void Scene3::onGUI()
{
    ImGui::Text("Two rigid bodies: corner-to-face collision");
    ImGui::SliderFloat("Time Step", &dt, 0.001f, 0.05f, "%.4f");
    ImGui::Text("Body A velocity: (%.3f, %.3f, %.3f)",
                bodyA.velocity.x, bodyA.velocity.y, bodyA.velocity.z);
    ImGui::Text("Body B velocity: (%.3f, %.3f, %.3f)",
                bodyB.velocity.x, bodyB.velocity.y, bodyB.velocity.z);
    ImGui::Text("Body B angular velocity: (%.3f, %.3f, %.3f)",
                bodyB.angularVelocity.x, bodyB.angularVelocity.y,
                bodyB.angularVelocity.z);
}

void Scene3::onDraw(Renderer& renderer)
{
    Scene::onDraw(renderer);
    bodyA.onDraw(renderer);
    bodyB.onDraw(renderer);
}
