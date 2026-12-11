#include "task.h"
#include "const.h"
#include "debug.h"
#include "robot.h"
#include <box2d/b2_distance.h>
#include <box2d/b2_math.h>
#include <box2d/box2d.h>

#include <box2d/box2d.h>
#include <cmath>

float getFixtureArea (const b2Fixture *fixture)
{
    if (!fixture)
        return 0.0f;

    const b2Shape *shape = fixture->GetShape ();

    switch (shape->GetType ())
    {
    case b2Shape::e_circle:
    {
        const b2CircleShape *circle
            = static_cast<const b2CircleShape *> (shape);
        return b2_pi * circle->m_radius * circle->m_radius;
    }

    case b2Shape::e_polygon:
    {
        const b2PolygonShape *poly
            = static_cast<const b2PolygonShape *> (shape);
        float area = 0.0f;
        int32 count = poly->m_count;

        // Shoelace formula
        for (int32 i = 0; i < count; ++i)
        {
            b2Vec2 p1 = poly->m_vertices[i];
            b2Vec2 p2 = poly->m_vertices[(i + 1) % count];
            area += b2Cross (p1, p2); // p1.x * p2.y - p1.y * p2.x
        }

        return std::abs (area) * 0.5f;
    }

    case b2Shape::e_edge:
    case b2Shape::e_chain:
    default:
        return 0.0f;
    }
}

////////////////////////////////////////////////////////////////////////////////////////////////

AbstractTask::Threats
AbstractTask::CloseObjectDetector::detect (std::shared_ptr<b2World> world,
                                           Robot _robot)
{
    robot = _robot;
    robotPos = robot.getPosition ();
    bratlogger.log ("Running: AbstractTask::CloseObjectDetector::detect.");
    b2AABB aabb;
    aabb.lowerBound
        = robotPos - b2Vec2 (maxDetectionRadius, maxDetectionRadius);
    aabb.upperBound
        = robotPos + b2Vec2 (maxDetectionRadius, maxDetectionRadius);
    threats.nLeft = 0;
    threats.nRight = 0;
    world->QueryAABB (this, aabb);
    return threats;
}

bool AbstractTask::CloseObjectDetector::ReportFixture (b2Fixture *fixture)
{
    bratlogger.log (
        "Running: AbstractTask::CloseObjectDetector::ReportFixture.");
    b2Body *body = fixture->GetBody ();

    // Skip sensors or the robot's own chassis
    if ((fixture->IsSensor ()) || robot.isItMe (body)
        || (body->GetUserData ().pointer == ROBOT_FLAG))
    {
        return true; // Keep searching
    }

    b2Vec2 obstaclePos = body->GetPosition ();
    b2Vec2 delta = obstaclePos - robotPos;
    float distance = delta.Length ();
    bratlogger.log (
        "AbstractTask::CloseObjectDetector::ReportFixture: Distance = "
        "%f, bodyflag=%d, area=%f",
        distance, (int)(body->GetUserData ().pointer),
        getFixtureArea (fixture));

    // beyond detection radius
    if (distance > maxDetectionRadius)
        return true;

    bratlogger.log ("AbstractTask::CloseObjectDetector: We are close!");

    // Transform world delta vector into robot's local space
    b2Vec2 localDelta = b2MulT (robot.getTransform ().q, delta);

    // Calculate relative angle (-PI to +PI). 0 is dead ahead.
    const float relativeThreatAngle = b2Atan2 (localDelta.y, localDelta.x);

    if (fabs (relativeThreatAngle) > maxDetectionAngle)
    {
        bratlogger.log (
            "AbstractTask::CloseObjectDetector: But out of sight: %f > %f.",
            relativeThreatAngle, maxDetectionAngle);
        return true;
    }

    if (relativeThreatAngle > 0)
        threats.nLeft++;
    if (relativeThreatAngle < 0)
        threats.nRight++;

    bratlogger.log (
        "AbstractTask::CloseObjectDetector: In field of view: detected!");

    return true;
}

//////////////////////////////////////////////////////////////////////////////////////////

void AvoidTask::onLIDARworld (std::shared_ptr<b2World> world,
                              Robot robot)
{
    targetTracker->onLIDARworld(world, robot);
    
    // We create a Braitenberg escape behaviour
    CloseObjectDetector braitenbergAvoider (nearbyObstacleDetectionRadius * 1.5,
                                           nearbyMaxObstacleDetectionAngle);

    threats = braitenbergAvoider.detect (world, robot);

    if (threats.hasThreats())
    {
        float escapeAngularVel = RELATIVE_AVOID_STEERING_GAIN
                                 * getMaxAngularVelocity ();

        if (RIGHT == avoidDirection)
        {
            escapeAngularVel = -escapeAngularVel;
        }

        bratlogger.log (
            "====> avoid, dir=%d, detrad=%f, ang vel = %f\n",
            avoidDirection, nearbyObstacleDetectionRadius,
            escapeAngularVel);

        setAngularVelocity (escapeAngularVel);
        nSamplesWithoutThreat = 0;
    }
    else
    {
        nSamplesWithoutThreat++;
        if (nSamplesWithoutThreat > (minLidarAvoidSamples / 2))
            setAngularVelocity (0);
        if (nSamplesWithoutThreat > minLidarAvoidSamples)
        {
            TerminationMessage tm (TerminationMessage::ObstacleAvoided,
                                   shared_from_this ());
            terminatedEvent (tm);
        }
    }
}
std::string AbstractTask::TerminationMessage::toString (
    AbstractTask::TerminationMessage::TerminationReason reason)
{
    using Reason = AbstractTask::TerminationMessage::TerminationReason;
    switch (reason)
    {
    case Reason::INVALID:
        return "INVALID";
    case Reason::ObstacleDetected:
        return "ObstacleDetected";
    case Reason::ObstacleAvoided:
        return "ObstacleAvoided";
    case Reason::TargetReached:
        return "TargetReached";
    case Reason::TargetDetected:
        return "TargetDetected";
    case Reason::HardCollision:
        return "HardCollision";
    case Reason::MaxDurationExceeded:
        return "MaxDurationExceeded";
    default:
        return "Unknown";
    }
}
std::string AbstractTask::TerminationMessage::toColor (
    AbstractTask::TerminationMessage::TerminationReason reason)
{
    using Reason = AbstractTask::TerminationMessage::TerminationReason;
    switch (reason)
    {
    case Reason::TargetReached:
        return "#80ffff"; // cyan
    case Reason::TargetDetected:
    case Reason::ObstacleAvoided:
        return "#80ff80"; // green
    case Reason::ObstacleDetected:
        return "#ffff80"; // Soft yellow
    case Reason::HardCollision:
    case Reason::MaxDurationExceeded:
    case Reason::INVALID:
        return "#ff8080"; // red
    default:
        return "#f0f0f0"; // Neutral gray
    }
}
void AbstractTask::emitTwoWheeledEvent ()
{
    if (!motorEvent)
        return;
    float r = 0;
    float l = 0;
    // max angular possible velocity at a given linear speed
    const float maxAngularVel = getMaxAngularVelocity ();
    if (fabs (linearSpeed) > 0)
    {
        // turning behaviour the robot from -1..+1
        // -1 or +1 the robot rotates on its spot with max angular velocity
        const float servoAngularVelocity = angularVelocity / maxAngularVel;
        // speed in continous servo units from -1..+1
        const float contServoSpeed
            = linearSpeed * REAL_SPEED_TO_CONT_SERVO_SPEED;
        l = contServoSpeed - contServoSpeed * servoAngularVelocity;
        r = contServoSpeed + contServoSpeed * servoAngularVelocity;
    }
    bratlogger.log ("emitTwoWheeledEvent: l=%f, r=%f, linearSpeed=%f, "
                    "angularVel=%f, maxAngVel=%f",
                    l, r, linearSpeed, angularVelocity, maxAngularVel);
    motorEvent (l, r);
}
void TargetTask::DistancePredictor::update (float distance,
                                            TimePoint timestamp)
{
    if (!position)
    {
        lastTime = timestamp;
        position = distance;
        velocity = 0;
        return;
    }

    dt = std::chrono::duration<float> (timestamp - lastTime).count ();
    if (fabs (dt.value ()) < 1E-11)
        return;

    // Prediction step
    float predictedPosition = position.value () + velocity * dt.value ();

    // Residual (prediction error)
    float residual = distance - predictedPosition;

    // Correction step
    position = predictedPosition + alpha * residual;
    velocity = velocity + (beta / dt.value ()) * residual;

    lastTime = timestamp;
}
std::optional<float>
TargetTask::DistancePredictor::predict (TimePoint timestamp) const
{
    if ((!position) || (!dt))
        return std::optional<float> ();
    double dt = std::chrono::duration<float> (timestamp - lastTime).count ();
    return position.value () + velocity * dt;
}
