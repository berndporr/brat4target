#pragma once

#include "const.h"
#include "debug.h"
#include "robot.h"
#include "targettracker.h"
#include <box2d/b2_body.h>
#include <box2d/b2_fixture.h>
#include <box2d/b2_math.h>
#include <box2d/b2_world.h>
#include <box2d/b2_world_callbacks.h>
#include <functional>
#include <memory>
#include <optional>
#include <unistd.h>
#include <vector>

/**
 * @brief Target tracker using the gyro to correct the target angle
 * This tracker gets its target angles from the event onTargetDetected
 * but if that's not happening it's corrected by onGyroTurn.
 */
class SimpleTargetTracker : public TargetTrackerInterface
{
  public:
    /**
     * @brief Event: new target detected
     * 
     * @param phi Angle of the target
     */
    void onTargetDetected (const float phi) override { targetAngle = phi; };

    /**
     * @brief Event: new gyro readings (robot's rotation)
     * 
     * @param dphi The robot's rotation in rad reflecting its turning behaviour.
     */
    void onGyroTurn (const float dphi) override
    {
        if (targetAngle)
        {
            targetAngle = keepAngleSymmetric (targetAngle.value () - dphi);
        }
    }

    /**
     * @brief Event: new LIDAR scan
     * 
     * @param world The box2d World generated from the LIDAR scan.
     * @param robot The location of the robot in the world.
     */
    void onLIDARworld (const std::shared_ptr<b2World> world,
                       const Robot &robot) override {};

    /**
     * @brief Override clone to invoke the copy constructor via std::make_shared
     * 
     * @return std::shared_ptr<TargetTrackerInterface> 
     */
    std::shared_ptr<TargetTrackerInterface> clone () const override
    {
        return std::make_shared<SimpleTargetTracker> (*this);
    }
};

////////////////////////////////////////////////////////////////////////////////////

/**
 * @brief Turns sensor events into motor outputs.
 * This is an abstract task which has all common features of the derived classes
 * such as attracion or avoidance.
 * Input units are physical units. The Speed is in m/s. The angular velocity is rad/s.
 * Output units are servo units (-1..+1).
 * This must be created with std::make_shared.
 */
class AbstractTask : public std::enable_shared_from_this<AbstractTask>
{
  public:
    /**
   * @brief Gets the name of the task in a human readable format
   * 
   * @return const std::string The name of the task.
   */
    virtual const std::string getTaskName () const = 0;

    /**
     * @brief Distance to target which warrants arrival triggers the arrival event.
     */
    float targetArrivedDistance = TARGET_ARRIVED_DISTANCE;

    /**
     * @brief Motor event callback which drives the wheels of the robot. 
     * Values of l and r are between -1 and +1. Not physical speed but servo speed.
     */
    using MotorEvent = std::function<void (const float l, const float r)>;

    /**
     * @brief Registers the motor callback with the physical robot.
     * @param me MotorEvent which is called if there is a change in wheel speed.
     */
    void registerMotorEvent (MotorEvent me) { motorEvent = me; }

    /**
     * @brief Termination message emitted by the task.
     * Message emitted when the task decides to terminate for the reasons below.
     * Contains also a pointer to itself so that the configurator can inspect the
     * task and the next task can aquire values from the terminated task.
     */
    struct TerminationMessage
    {
        /**
         * @brief List of termination reasons why a task has been terminated.
         */
        enum TerminationReason
        {
            INVALID,
            ObstacleDetected,
            ObstacleAvoided,
            TargetReached,
            TargetDetected,
            HardCollision,
            MaxDurationExceeded
        };

        /**
         * @brief Converts the message to a string.
         * 
         * @param reason The termination reason.
         * @return std::string The reason as a string.
         */
        static const std::string toString (
            const AbstractTask::TerminationMessage::TerminationReason reason);

        /**
         * @brief Turns the message into a colour for documentation purposes.
         * 
         * @param reason The termination reasin.
         * @return std::string The colour in standard HTML notation.
         */
        static const std::string toColor (
            const AbstractTask::TerminationMessage::TerminationReason reason);

        /**
         * @brief The termination reason why this has happened here.
         */
        TerminationReason terminationReason = INVALID;

        /** 
         * @brief The task which has sent the termination message.
         */
        std::shared_ptr<AbstractTask> taskWhichSentMessage = nullptr;

        /** 
         * @brief Constructor which fills both the reason and pointer to this class.
         */
        TerminationMessage (
            const TerminationReason _tr,
            const std::shared_ptr<AbstractTask> _taskWhichSentMessage)
            : terminationReason (_tr),
              taskWhichSentMessage (_taskWhichSentMessage)
        {
        }

        /** 
         * @brief Default constructor which constructs an invalid message.
         */
        TerminationMessage () = default;

        /**
         * @brief Construct a new Termination Message
         * 
         * @param _task The task which just terminated and emitted the message.
         */
        TerminationMessage (const std::shared_ptr<AbstractTask> _task)
        {
            taskWhichSentMessage = _task;
        }
    };

    /**
     * @brief Termination event with the termination message.
     */
    using TerminatedEvent = std::function<void (const TerminationMessage)>;

    /**
     * @brief Register a callback of the termination event.
     */
    void registerTerminated (const TerminatedEvent te)
    {
        terminatedEvent = te;
    }

    /**
     * @brief Current max angular velocity.
     * Gets the max anglular velocity of the robot which depends on its wheel
     * speed. At max angular velocity the robot just rotates around its axis.
     */
    float getMaxAngularVelocity () const
    {
        return 2.0f * linearSpeed / BETWEEN_WHEELS;
    }

  protected:
    /**
     * @brief Converts the phys speeds into servo speeds and sends them to the motors.
     * This is hardware specific and converts the linear speeds into continous
     * servo speeds. The mapping form speed in m/s to contionous servo speeds (-1..+1)
     * is in REAL_SPEED_TO_CONT_SERVO_SPEED and defined in const.h
     */
    void emitTwoWheeledEvent ();

  public:
    /**
     * @brief Sets the Angular velocity and triggers a motor event. 
     * @param a The new anglular velocity in rad/sec.
     */
    void setAngularVelocity (const float a)
    {
        bratlogger.log ("Setting angular vel to: %f.", a);
        angularVelocity = a;
        emitTwoWheeledEvent ();
    }

    /**
     * @brief Sets the linear speed in m/s. 
     * It's converted to motor units and triggers a motor event.
     * @param s The linear speed in m/s.
     */
    void setLinearSpeed (const float s)
    {
        linearSpeed = s;
        emitTwoWheeledEvent ();
    }

    /**
     * @brief Gets the linear speed in m/s.
     * @returns The linear speed in m/s.
     */
    float getLinearSpeed () const { return linearSpeed; }

    /**
     * @brief Event: new LIDAR scan.
     * Task needs to react to the LIDAR world. Needs to be filled with content
     * by its derived classes.
     * @param world Fresh LIDAR scan turned into box2d objects
     * @param robot The robot in the world. For real world it's always at 0,0.
     * Provides a LIDAR scan and the robot in it. The robot has already been
     * placed in the world and if simulated might have already been travelled.
     * For real world events the robot always sits at the centre of the world at 0,0.
     */
    virtual void onLIDARworld (const std::shared_ptr<b2World> world,
                               const Robot &robot)
        = 0;

    /**
    * @brief Event: new target distance and angle.
    * Task needs to incorporate new target direction from the camera.
    * @param r The distance from the target (that's just a rough estimate).
    * @param phi The direction of the target (should be precise).
    * @param targetIndex No used yet. Ignore.
    */
    virtual void onTargetDetected (const float r, const float phi,
                                   const int targetIndex = 0)
        = 0;

    /**
     * @brief Event: new gyro rotation.
     * Gyro rotation of the robot. Called from the gyro driver.
     * Needs to be implemented by actual tasks below.
     * @param dphi The rotation of the robot in rad.
     * This is the change of orientation of the robot since the last call of
     * onGyroTurn. Can be used to correct the target angle if no
     * target detection is possible.
     */
    virtual void onGyroTurn (const float dphi) = 0;

    /**
    * @brief Event: called when the task is being started.
    * Must be called before task receives any events.
    */
    virtual void onStart () = 0;

    /**
     * @brief Gets the angular velocity.
     * @returns The angular velocity in rad/sec.
     */
    float getangularVelocity () const { return angularVelocity; }

    /**
     * @brief If the robot is moving (speed > 0).
     * @returns Is true if the robot's lin speed is greater than zero.
     */
    bool isMoving () const { return fabs (linearSpeed) > 0; }

    /**
     * @brief Records the number of threats in the proximity of the robot.
     * This is filled by the proximity detector and keeps track if there are
     * any threats to the left or right of the robot.
     */
    struct Threats
    {
        int nLeft = 0;
        int nRight = 0;
        std::vector<b2Vec2> threatCoords;
        /**
         * @brief Returns if there are any threats either to the left or right.
         * 
         * @return true There are threats left / right or in front of it.
         * @return false There are no threats.
         */
        bool hasThreats () const { return (nLeft > 0) || (nRight > 0); }
    };

  protected:
    /**
     * @brief Detects objects which the robot will crash into.
     * This is used to terminate a task and signal an obstacle.
     */
    class CloseObjectDetector : public b2QueryCallback
    {
      public:
        /**
         * @brief Constructor which sets the detection radius and field of view.
         * @param maxDetectionRadius The detection radius which triggers a detection.
         * @param maxDetectionAngle The detection angle +/- basically like a camera angle.
         */
        CloseObjectDetector (const float maxDetectionRadius,
                             const float maxDetectionAngle)
            : maxDetectionRadius (maxDetectionRadius),
              maxDetectionAngle (maxDetectionAngle)
        {
        }

        /**
         * @brief Returns the threat angle if there is a threat.
         * Detects threats close to the robot in its world.
         * @param world The world we'd like to detect threats.
         * @param robot The robot in the world.
         **/
        Threats detect (const std::shared_ptr<b2World> world,
                        const Robot &robot);

      protected:
        // This is called by Box2D for every fixture found in the AABB
        bool ReportFixture (b2Fixture *fixture) override;

      private:
        Robot robot;
        const float maxDetectionRadius;
        const float maxDetectionAngle;
        b2Vec2 robotPos;
        Threats threats;
    };

  public:
    /**
     * @brief Default constructor.
     * Is used to create the 1st task in a chain of tasks.
     * This won't inherit anything from previous tasks so uses default values.
     */
    AbstractTask () = default;

    /**
     * @brief Destroy the Abstract Task object
     */
    virtual ~AbstractTask () = default;

    /**
     * @brief Constructor receiving data from previous task.
     * Creates a task based on a previous one receiving
     * all the previous internal values such as linear speed
     * or angular velocity. And most importantly where the
     * target is!
     * @param at The task which just has been terminated.
     */
    AbstractTask (const std::shared_ptr<AbstractTask> at)
    {
        if (at)
        {
            linearSpeed = at->linearSpeed;
            angularVelocity = at->angularVelocity;
            motorEvent = at->motorEvent;
            terminatedEvent = at->terminatedEvent;
            targetTracker = at->targetTracker->clone ();
            targetDistance = at->targetDistance;
        }
    }

  public:
    /**
     * @brief Returns the target angle as an optional as it might not know it (yet!).
     * @returns The angle of the target, if it exists.
     */
    std::optional<float> getTargetAngle () const
    {
        return targetTracker->getAngle ();
    };

    /**
     * @brief Returns the target distance as an optional as it might not know it (yet!).
     * @returns The distance of the target, if it exists.
     */
    std::optional<float> getTargetDistance () const { return targetDistance; };

    /**
     * @brief Gets the treats left and right.
     * @returns The threats detected left and right.
     */
    Threats getThreats () const { return threats; }

    /**
     * @brief Replaces the default target tracker with a fancier one!
     * 
     * @param tt The new target tracker.
     */
    void setTargetTracker (std::unique_ptr<TargetTrackerInterface> tt)
    {
        if (!tt)
        {
            bratlogger.log ("BUG! setTargetTracker called with nullptr!");
            return;
        }
        targetTracker = std::move (tt);
    }

  protected:
    // safe logging
    void logTargetAngle ()
    {
        if (targetTracker->getAngle ())
        {
            bratlogger.logVariable ("targetTrackerAngle",
                                    targetTracker->getAngle ().value ());
        }
    }

    /**
         * Predictor for the distance of the target.
         */
    class DistancePredictor
    {
      public:
        using Clock = std::chrono::high_resolution_clock;
        using TimePoint = std::chrono::time_point<Clock>;

        DistancePredictor (const double _alpha = 0.85,
                           const double _beta = 0.05)
            : alpha (_alpha), beta (_beta)
        {
        }

        // Feed a new distance measurement.
        void update (const float distance);

        std::optional<float> predict () const;

        const float alpha;
        const float beta;

        std::optional<float> position;
        std::optional<float> velocity = 0;
        TimePoint lastTime;
    };

    float linearSpeed = 0;
    float angularVelocity = 0;
    MotorEvent motorEvent;
    TerminatedEvent terminatedEvent;
    std::shared_ptr<TargetTrackerInterface> targetTracker
        = std::make_shared<SimpleTargetTracker> ();
    std::optional<float> targetDistance;
    Threats threats;
};

/**
 * @brief Task which is doing nothing till it receives target info.
 * The task idles till the event onTargetDetected() recieves info
 * about the target. Then this task terminates and it emits a message
 * that a target has been detected.
 */
class Waiting4TargetTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "Waiting4TargetTask";
    }

    /**
     * @brief Default constructor with default values.
     */
    Waiting4TargetTask () : AbstractTask () {}

    /**
     * @brief Constructor receiving info from previous task.
     */
    Waiting4TargetTask (const std::shared_ptr<AbstractTask> at)
        : AbstractTask (at)
    {
    }

    /**
     * @brief Event: when the task is starting we set the robot's speed to zero.
     */
    virtual void onStart () override
    {
        setLinearSpeed (0);
        bratlogger.log ("onStart: Waiting4TargetTask");
    }

    /**
     * @brief Event: New LIDAR scan. Nothing to do here.
     * The robot is not moivng so no need to detect obstacles.
     */
    virtual void onLIDARworld (const std::shared_ptr<b2World> world,
                               const Robot &robot) override
    {
    }

    /**
     * @brief Event: new gyro rotation. Nothing to do.
     * We are not moving so no rotation.
     */
    virtual void onGyroTurn (const float dphi) override {}

    /**
     * @brief Event: target detected.
     * Target is detected and that triggers the termination of the stop task
     * and then emits a message that we have a target.
     * @param r The distance from the target (that's just a rough estimate).
     * @param phi The direction of the target (should be precise).
     * @param targetIndex No used yet. Ignore.
     */
    virtual void onTargetDetected (const float r, const float phi,
                                   const int index = 0) override
    {
        targetTracker->onTargetDetected (phi);
        targetDistance = r;
        if (!(targetTracker->getAngle ()))
        {
            bratlogger.log ("BUG in the TargetTracker: No Angle stored after "
                            "onTargetDetected() !");
        }
        if (terminatedEvent)
        {
            TerminationMessage tm (TerminationMessage::TargetDetected,
                                   shared_from_this ());
            terminatedEvent (tm);
        }
    }
};

/**
 * @brief Final task not terminating ever.
 * Task which is doing nothing and won't terminate. This can be created
 * once a target has been reached. Usually the task at the end of a chain
 * of tasks. 
 */
class EndTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "EndTask";
    }

    /**
     * @brief Default constructor with default values.
     */
    EndTask () : AbstractTask () {}

    /**
     * @brief Constructor receiving info from previous task.
     */
    EndTask (const std::shared_ptr<AbstractTask> at) : AbstractTask (at) {}

    virtual void onStart () override
    {
        setLinearSpeed (0);
        bratlogger.log ("onStart: EndTask");
    }
    virtual void onLIDARworld (const std::shared_ptr<b2World> world,
                               const Robot &robot) override
    {
    }
    virtual void onTargetDetected (const float r, const float phi,
                                   const int index = 0) override
    {
    }
    virtual void onGyroTurn (const float dphi) override {}
};

/**
 * @brief Task which is driving towards a target.
 */
class TargetTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "TargetTask";
    }

    /**
     * @brief Default constructor with default values.
     */
    TargetTask () = default;

    /**
     * @brief Constructor receiving info from previous task.
     */
    TargetTask (const std::shared_ptr<AbstractTask> at) : AbstractTask (at) {}

    /** 
     * @brief Steering gain turning the target angle into a steering angle.
     * Default is defined in const.h.
     */
    float targetSteeringGain = TARGET_STEERING_GAIN;

    /**
     * @brief Event: called when the task is starting. 
     * We set the linear speed to the default speed defined in const.h
     */
    virtual void onStart () override
    {
        setLinearSpeed (LINEAR_SPEED_DEFAULT);
        bratlogger.log ("onStart: TargetTask");
    }

    /**
     * @brief Event checks if we have arrived or need to continue targeting.
     * @param r The distance from the target (that's just a rough estimate).
     * @param phi The direction of the target (should be precise).
     * @param targetIndex No used yet. Ignore.
     */
    virtual void onTargetDetected (const float r, const float phi,
                                   const int index = 0) override
    {
        targetTracker->onTargetDetected (phi);
        distancePredictor.update (r);
        targetDistance = r;
        bratlogger.logVariable ("targetDistance", r);
        logTargetAngle ();
        targetAngle2MotorAngularVelocity ();
    }

    /**
     * @brief Event: new robot rotation info.
     * Task needs to take into account the new gyro readings
     */
    virtual void onGyroTurn (const float dphi) override
    {
        // We correct the target angle with the robot rotation.
        targetTracker->onGyroTurn (dphi);
        // loging how that was corrected
        logTargetAngle ();
        if (!getTargetAngle ())
        {
            bratlogger.log (
                "BUG: We are in the TargetTask but we have no target angle.");
        }
        // We generate a new motor event based on the new target angle.
        targetAngle2MotorAngularVelocity ();
    }

    /**
     * @brief Event: New LIDAR scan.
     * We need to check if we are crashing into an obstacle and to terminate
     * the task!
     * @param world The box2d World generated from the LIDAR scan.
     * @param robot The location of the robot in the world.
     */
    void onLIDARworld (const std::shared_ptr<b2World> world,
                       const Robot &robot) override
    {
        targetTracker->onLIDARworld (world, robot);

        bratlogger.logVariable ("distancePred", distancePredictor.predict ());

        // Do we need to terminate the task?
        CloseObjectDetector nearbyBody (NEARBY_OBSTACLE_DETECTION_RADIUS,
                                        NEARBY_MAX_OBSTACLE_DETECTION_ANGLE);

        threats = nearbyBody.detect (world, robot);

        if (terminatedEvent)
        {
            if (threats.hasThreats () > 0)
            {
                auto d = distancePredictor.predict ();
                if (d)
                {
                    if (d.value () < targetArrivedDistance)
                    {
                        if (getTargetAngle ())
                            if (fabs (getTargetAngle ().value ())
                                < TARGET_ARRIVED_MAX_ANGLE)
                            {
                                bratlogger.log (
                                    "onTargetDetected in TargetTask: We have "
                                    "arrived. r=%f < %f",
                                    d.value (), targetArrivedDistance);
                                if (terminatedEvent)
                                {
                                    TerminationMessage tm (
                                        TerminationMessage::TargetReached,
                                        shared_from_this ());
                                    terminatedEvent (tm);
                                }
                                return;
                            }
                    }
                }
                bratlogger.log (
                    "Task terminating because of obstacle: l=%d, r=%d",
                    threats.nLeft, threats.nRight);
                TerminationMessage tm (TerminationMessage::ObstacleDetected,
                                       shared_from_this ());
                // We also need to transmit the world it has happened to allow for
                // simulations in it.
                terminatedEvent (tm);
            }
        }
    }

  private:
    /**
     * @brief Adjusts steering angle that we drive towards the target.
     * Closing the loop: a simple proportional controller translating the
     * angle toewards the target to the angular velocity.
     */
    void targetAngle2MotorAngularVelocity ()
    {
        if (!targetTracker->getAngle ())
            return;
        setAngularVelocity (targetTracker->getAngle ().value ()
                            * targetSteeringGain);
        bratlogger.logVariable ("angularVelocity", angularVelocity);
    }

    DistancePredictor distancePredictor;
};

/**
 * @brief Task which is driving away from an obstacle either to the left or right.
 */
class AvoidTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "AvoidTask";
    }

    /**
     * @brief Number of LIDAR/World callbacks till we decide we are really out of the woods.
     */
    int minLidarAvoidSamples = MIN_LIDAR_AVOID_SAMPLES;

    /**
     * @brief Direction of the avoidance behaviour: to the left or right.
     * This also implies where the obstacles are. For avoiding to the left
     * it avoids till there is nothing on the right (given distance and angle)
     * and vice versa.
     */
    enum AvoidDirecton
    {
        LEFT,
        RIGHT
    };

    /**
     * @brief Distance from which obstacles are detected in the LIDAR input (=world).
     * Default value defined in const.h in meter.
     */
    const float obstacleDetectionRadius;

    /**
     * @brief Viewing angle at which obstacles are detected.
     * Default value defined in const. h in rad.
     */
    const float maxObstacleDetectionAngle;

    /**
     * @brief Avoid task constructor with the direction (left or right).
     * @param ad Sets the avoidance direction either to the left or right.
     * @param _obstacleDetectionRadius The detection radius for obstacle detection.
     * @param _obstacleDetectionAngle The max detection angle +/- in rad.
     * This forces the robot to either veer to the left or right.
     */
    AvoidTask (const AvoidDirecton ad,
               const float _obstacleDetectionRadius
               = NEARBY_OBSTACLE_AVOIDANCE_RADIUS,
               const float _maxObstacleDetectionAngle
               = NEARBY_MAX_OBSTACLE_DETECTION_ANGLE)
        : AbstractTask (), obstacleDetectionRadius (_obstacleDetectionRadius),
          maxObstacleDetectionAngle (_maxObstacleDetectionAngle),
          avoidDirection (ad)
    {
    }

    /**
     * @brief Avoid task constructor absorbing all variables from its predecessor.
      * This takes the previous task and copis over all parameters.
      * @param a Sets the parameters of this task from the previous task.
      * @param _obstacleDetectionRadius The detection radius for obstacle detection.
      * @param _maxObstacleDetectionAngle The max detection angle +/- in rad.
      * @param ad The direction the robot should be avoiding the obstacle: left or right.
     */
    AvoidTask (std::shared_ptr<AbstractTask> a, AvoidDirecton ad,
               const float _obstacleDetectionRadius
               = NEARBY_OBSTACLE_AVOIDANCE_RADIUS,
               const float _maxObstacleDetectionAngle
               = NEARBY_MAX_OBSTACLE_DETECTION_ANGLE)
        : AbstractTask (a), obstacleDetectionRadius (_obstacleDetectionRadius),
          maxObstacleDetectionAngle (_maxObstacleDetectionAngle),
          avoidDirection (ad)
    {
    }

    /**
     * @brief No default constructor as we need to set the direction at least.
     * Doesn't make sense with a default constructor so deleting it.
     */
    AvoidTask () = delete;

    /**
     * @brief Event: Called when the task is starting.
     * Sets the default speed based on const.h.
     */
    virtual void onStart () override { bratlogger.log ("onStart: AvoidTask"); }

    /**
     * @brief Event: Called with a fresh LIDAR scan as World and the robot in it for simulation.
     * In this event the avoidance behaviour is generated. As long as there is an obstacle
     * detected turn to the left or right.
     * @param world The box2d World generated from the LIDAR scan.
     * @param robot The location of the robot in the world.
     */
    virtual void onLIDARworld (const std::shared_ptr<b2World> world,
                               const Robot &robot) override;

    /**
     * @brief gyroEvent allowing to update the target angle.
     * Most likely the camera can't see the target so
     * we correct the target angle with the gyro readings.
     * @param dphi The rotation of the robot in rad.
     */
    void onGyroTurn (const float dphi) override
    {
        targetTracker->onGyroTurn (dphi);
        logTargetAngle ();
    }

    /**
    * @brief Event: new target distance and angle.
    * Since we are avoiding the target direction and distance is just
    * recorded but not acted upon.
    * @param r The distance from the target (that's just a rough estimate).
    * @param phi The direction of the target (should be precise).
    * @param targetIndex No used yet. Ignore.
    */
    void onTargetDetected (const float r, const float phi, const int) override
    {
        targetDistance = r;
        targetTracker->onTargetDetected (phi);
        logTargetAngle ();
    }

  protected:
    int nSamplesWithoutThreat = 0;
    const AvoidDirecton avoidDirection;
};
