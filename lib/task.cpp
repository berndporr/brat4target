#include "task.h"
#include "const.h"
#include "debug.h"
#include "robot.h"
#include <box2d/b2_distance.h>
#include <box2d/b2_math.h>
#include <box2d/box2d.h>

#include <box2d/box2d.h>
#include <cmath>

AbstractTask::Threats AbstractTask::CloseObjectDetector::detect (
    const std::shared_ptr<b2World> world, const Robot &_robot)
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
        "%f, bodyflag=%d",
        distance, (int)(body->GetUserData ().pointer));

    // beyond detection radius
    if (distance > maxDetectionRadius)
        return true;

    bratlogger.log ("AbstractTask::CloseObjectDetector: We are close!");

    // Transform world delta vector into robot's local space
    b2Vec2 localDelta = b2MulT (robot.getTransform ().q, delta);

    // Calculate relative angle (-PI to +PI). 0 is dead ahead.
    const float relativeThreatAngle = b2Atan2 (localDelta.y, localDelta.x);

    // Can we see it?
    if (fabs (relativeThreatAngle) > maxDetectionAngle)
    {
        bratlogger.log (
            "AbstractTask::CloseObjectDetector: But out of sight: %f > %f.",
            relativeThreatAngle, maxDetectionAngle);
        return true;
    }

    // Saving the rel coordinates for our adaptive avoider
    threats.threatCoords.push_back(localDelta);

    if (relativeThreatAngle > 0)
        threats.nLeft++;
    if (relativeThreatAngle < 0)
        threats.nRight++;

    bratlogger.log (
        "AbstractTask::CloseObjectDetector: In field of view: detected!");

    return true;
}

//////////////////////////////////////////////////////////////////////////////////////////

void AvoidTask::onLIDARworld (const std::shared_ptr<b2World> world,
                              const Robot &robot)
{
    targetTracker->onLIDARworld (world, robot);

    // We create a Braitenberg escape behaviour
    CloseObjectDetector braitenbergAvoider (
        obstacleDetectionRadius, maxObstacleDetectionAngle);

    threats = braitenbergAvoider.detect (world, robot);

    float escapeAngularVel
        = RELATIVE_AVOID_STEERING_GAIN * getMaxAngularVelocity ();

    bool hasThreats = false;
    if (RIGHT == avoidDirection)
    {
        escapeAngularVel = -escapeAngularVel;
        hasThreats = threats.nLeft > 0;
    }
    else if (LEFT == avoidDirection)
    {
        hasThreats = threats.nRight > 0;
    }

    if (hasThreats)
    {
        bratlogger.log ("====> avoid, dir=%d, detrad=%f, ang vel = %f\n",
                        avoidDirection, obstacleDetectionRadius,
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

const std::string AbstractTask::TerminationMessage::toString (
    const AbstractTask::TerminationMessage::TerminationReason reason)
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

const std::string AbstractTask::TerminationMessage::toColor (
    const AbstractTask::TerminationMessage::TerminationReason reason)
{
    using Reason = AbstractTask::TerminationMessage::TerminationReason;
    switch (reason)
    {
    case Reason::TargetReached:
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

void TargetTask::DistancePredictor::update (const float distance)
{
    const TimePoint timestamp = Clock::now ();

    // first call to update() we just set the position
    if (!position)
    {
        lastTime = timestamp;
        position = distance;
        return;
    }

    // 2nd call to update() we enable the velocity and set it to zero as our 1st guess
    if (!velocity)
        velocity = 0;

    // time elapsed between update() calls
    const float dt
        = std::chrono::duration<float> (timestamp - lastTime).count ();
    if (dt < 0)
        return;

    // Prediction step
    const float predictedPosition = position.value () + velocity.value () * dt;

    // Residual (prediction error)
    const float residual = distance - predictedPosition;

    // Correction step
    position = predictedPosition + alpha * residual;
    velocity = velocity.value () + (beta / dt) * residual;

    lastTime = timestamp;
}

std::optional<float> TargetTask::DistancePredictor::predict () const
{
    // We don't return anything till we have both a position and velocity estimate.
    if ((!position) || (!velocity))
        return std::optional<float> ();
    const float dt
        = std::chrono::duration<float> (Clock::now () - lastTime).count ();
    return position.value () + velocity.value () * dt;
}
