#pragma once

#include "configurator.h"
#include "task.h"
#include "tdlambda.h"
#include <box2d/b2_math.h>
#include <cstddef>
#include <vector>

/**
 * @brief Task which is driving towards a target.
 */
class TDTargetTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "TargetTask";
    }

    /**
     * @brief Default constructor with default values.
     */
    TDTargetTask () = default;

    /**
     * @brief Constructor receiving info from previous task.
     */
    TDTargetTask (const std::shared_ptr<AbstractTask> at) : AbstractTask (at)
    {
    }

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
     * @brief Simulates the next steps ahead by using the reactive approach.
     * @param initialTask The initial task to simulate.
     * @param simulator The underlying simulator with the world and robot.
     * @param debugPath A path prefix for all the debug info.
     */
    static std::vector<AbstractTask::TerminationMessage>
    reactive (std::unique_ptr<AbstractTask> initialTask,
              BaseConfigurator::TaskSimulator simulator, int maxDepth,
              const std::string debugPath = "");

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
        const int maxDepth = 10;

        targetTracker->onLIDARworld (world, robot);

        bratlogger.logVariable ("distancePred", distancePredictor.predict ());

        // Do we need to terminate the task?
        CloseObjectDetector nearbyBody (NEARBY_OBSTACLE_DETECTION_RADIUS,
                                        NEARBY_MAX_OBSTACLE_DETECTION_ANGLE);

        threats = nearbyBody.detect (world, robot);

        if (getTargetDistance () && getTargetAngle ())
        {
            BaseConfigurator::TaskSimulator simulator (world);
            simulator.setTarget (getTargetDistance ().value (),
                                 getTargetAngle ().value ());
            auto task = std::make_unique<Waiting4TargetTask> ();
            task->registerMotorEvent (
                [&] (const float, const float) { printf ("."); });
            auto states = reactive (std::move (task), simulator, maxDepth,
                                    "/tmp/tree_TD");
            std::vector<b2Vec2> threatCoords;
            for (auto &v : states)
            {
                auto coords
                    = v.taskWhichSentMessage->getThreats ().threatCoords;
                for (auto &obstaclePos : coords)
                {
                    b2Vec2 delta = obstaclePos - robot.getPosition ();
                    auto r = robot;
                    b2Vec2 localDelta
                        = b2MulT (r.getTransform ().q, delta);
                    threatCoords.push_back (delta);
                }
            }
            bool crash = false;
            auto obs_t = torch::zeros (
                { 1, static_cast<long> (states.size ()), 2 }, torch::kFloat32);
            float *c_ptr = obs_t.data_ptr<float> ();
            for (size_t i = 0; i < states.size (); ++i)
            {
                c_ptr[i * 2 + 0] = threatCoords[i].x;
                c_ptr[i * 2 + 1] = threatCoords[i].y;
            }

            torch::Tensor state
                = torch::tensor ({ { getangularVelocity (), getLinearSpeed (),
                                     threats.nLeft, threats.nRight } });

            float steer = online_avoider.on_lidar_clusters_callback (
                obs_t, state, crash, false);

            setAngularVelocity (steer);
        }

        if (threats.hasThreats () > 0)
        {
            if (terminatedEvent)
            {
                auto d = distancePredictor.predict ();
                if (d)
                {
                    if (d.value () < targetArrivedDistance)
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

    DistancePredictor distancePredictor;
    rl_avoider::RLObstacleAvoider online_avoider;
};

class AvoidancePlanningConfigurator : public BaseConfigurator
{
  public:
    /**
   * @brief Cognitive map
   * A sequence of tasks which have terminated. It's all included in the termination message.
   */
    struct State
    {
        /**
         * @brief Termination reason of the task.
         * This must be set.
         */
        AbstractTask::TerminationMessage terminationMessage;

        /**
         * @brief Default constructor mostly for constructing the tree.
         */
        State () = default;
    };

    /**
     * @brief Turns termination reason into a task.
     * Translates termination reasons from the termination message into
     * a new task. It constructs that new task and returns it.
     * This method is static so that unit tests can test it without
     * creating an instance of the configurator.
     * @param tm is the reason why the task has terminated.
     * @param isLast is set to true if that's the final task.
     **/
    static std::unique_ptr<AbstractTask>
    terminationMessage2task (AbstractTask::TerminationMessage tm,
                             bool &isFinal);

    /**
     * @brief Max number of tasks in a sequence. 
     * If it's more than max tasks the configurator will stop the robot with a EndTask.
     */
    void setMaxTasks (int mt) { maxTasks = mt; }

  protected:
    /**
     * @brief Event: the current task has signalled that it's terminated.
     * Create a new task if the number of max tasks hasn't been reached.
     */
    virtual void
    onTaskTerminated (AbstractTask::TerminationMessage tm) override;

  public:
    /**
     * @brief Export the sequence of states to a .dot file for dataviz.
     */
    static void exportStateTreeToDot (
        const std::vector<AbstractTask::TerminationMessage> &root,
        const std::string &filename);

  private:
    static void
    writeStateDot (const std::vector<AbstractTask::TerminationMessage> &root,
                   std::ofstream &out);
    static std::string
    formatLabel (const AbstractTask::TerminationMessage &node);

  private:
    int maxTasks = 0xfffffff;
    int nTasks = 1;
};
