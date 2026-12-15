#pragma once

#include "debug.h"
#include "lib/const.h"
#include "robot.h"
#include "task.h"
#include <box2d/b2_contact.h>
#include <box2d/b2_math.h>
#include <box2d/b2_world.h>
#include <dirent.h>
#include <memory>
#include <optional>
#include <string>
#include <sys/stat.h>
#include <vector>

/**
 * @brief Decides which task is next after it has terminated.
 * The configurator hosts the current task and decides which
 * task to create next after the task has terminated.
 * The base configurator has all the common functionality transmitting
 * the sensor events to the task but has a pure virual function for the
 * task termination message which needs to be implemented by its
 * children.
 */
class BaseConfigurator
{
  public:
    BaseConfigurator () = default;

    /**
     * @brief Event: new LIDAR scan.
     * Needs to react to the LIDAR world. Feeds this simply to the current task.
     * @param world The LIDAR scan.
     */
    virtual void onLIDARworld (const std::shared_ptr<b2World> world)
    {
        if (currentTask)
            currentTask->onLIDARworld (world, Robot (world));
    }

    /**
      * @brief Event: new target detected.
      * 
      * @param r The distance of the target (approx).
      * @param phi The angle of the target relative to the robot.
      * @param targetIndex The target index of there are many (not used).
      */
    virtual void onTargetDetected (const float r, const float phi,
                                   const int targetIndex = 0)
    {
        if (currentTask)
        {
            currentTask->onTargetDetected (r, phi, targetIndex);
            bratlogger.logVariable ("targetPhi", phi);
        }
    }

    /**
     * @brief Event: New robot rotation event detected.
     * Task needs to take into account the new gyro readings.
     * Feeds it into the current task.
     * @param dphi The change in rad of the robot's rotation.
     */
    virtual void onGyroTurn (const float dphi)
    {
        if (currentTask)
        {
            currentTask->onGyroTurn (dphi);
            bratlogger.logVariable ("dphi", dphi);
        }
    }

    /**
     * @brief Registers the motor event callback.
     * 
     * @param me The motor event which sets the wheel speeds.
     */
    void registerMotorEvent (AbstractTask::MotorEvent me) { motorEvent = me; }

    /**
     * @brief Gets the current task as a shared pointer.
     */
    std::shared_ptr<AbstractTask> getCurrentTask () { return currentTask; }

    /**
     * @brief Sets the initial task of the configurator.
     * This sets the initital task from which the configurator then creates
     * the follow up tasks either reactive or as a plan.
     * 
     * @param initialTask The initial task. That's usually one which is waiting for a target.
     */
    void setInitialTask (std::unique_ptr<AbstractTask> initialTask)
    {
        setCurrentTask (std::move (initialTask));
    }

  protected:
    /**
     * @brief Changes the current task, registers the termination callback,
     * the motor callback and calls the task's "onStart()" telling
     * it's now running.
     * @param task New task which shall be runnung
     * @param targetTracker Sets a new target tracker. Will be passed on.
     */
    void setCurrentTask (const std::shared_ptr<AbstractTask> task)
    {
        currentTask = task;
        currentTask->registerTerminated (
            [&] (AbstractTask::TerminationMessage tm) {
                onTaskTerminated (tm);
            });
        currentTask->registerMotorEvent (motorEvent);
        currentTask->onStart ();
    }

  public:
    /**
     * @brief Simulating one or a chain of tasks in a LIDAR scan.
     * Simulates a task in the gaming engine box2d till it terminates.
     * Then returns the termination message. It's not suggesting the next task but
     * just reports why it has terminated. The configurator flavour needs
     * to then decide what to do next.
     */
    class TaskSimulator
    {
      public:
        /**
         * @brief Constructor receiving the world (=LIDAR scan)
         * The simulator is initialised with the world (LIDAR scan). The LIDAR
         * scan stays always the same while run() can be called multiple times
         * with different tasks.
         * @param _world The world to simulate in.
         * @param _start The position and orientation of the robot at the start.
         */
        TaskSimulator (const std::shared_ptr<b2World> _world,
                       const b2Transform _start = b2Transform_zero)
        {
            world = _world;
            start = _start;
        }

        class Listener : public b2ContactListener
        {

          public:
            Listener () = default;
            void BeginContact (b2Contact *contact)
            {
                b2Fixture *fixtureA = contact->GetFixtureA ();
                b2Fixture *fixtureB = contact->GetFixtureB ();
                b2BodyUserData bodyData = fixtureA->GetBody ()->GetUserData ();
                if (bodyData.pointer == ROBOT_FLAG)
                {
                    if (fixtureA->IsSensor ())
                    {
                        return;
                    }
                    if (fixtureB->IsSensor ())
                    {
                        return;
                    }
                    nCollisions++;
                }
                bodyData = fixtureB->GetBody ()->GetUserData ();
                if (bodyData.pointer == ROBOT_FLAG)
                {
                    if (fixtureB->IsSensor ())
                    {
                        return;
                    }
                    if (fixtureA->IsSensor ())
                    {
                        return;
                    }
                    nCollisions++;
                }
            }
            int nCollisions = 0;
        };

        /**
         * @brief Setting the target locaton (radius and angle).
         * This will then be turned into callbacks onTargetDetected 
         * by the simulator for the task being executed.
         * @param r Distance to target in m
         * @param phi Angle to target in rad
         */
        void setTarget (const float r, const float phi)
        {
            b2Vec2 t;
            t.x = r * cos (phi);
            t.y = r * sin (phi);
            targetPos = std::optional<b2Vec2> (t);
        }

        /**
         * @brief Sets the field of view of the camera.
         * 
         * @param phi The angle in rad.
         */
        void setCameraAngle (const float phi) { cameraAngle = phi; }

        /**
         * @brief Runs the task in box2d till it terminates.
         * Optionally, one can add a file which logs the coordinates of the robot till it terminates.
         * @param task The task which turns sensor events into motor events.
         * @param plan_file An optional filename for dumping the coordinates of the robot.
         * @return AbstractTask::TerminationMessage The reason why it has terminated.
         */
        AbstractTask::TerminationMessage
        run (const std::shared_ptr<AbstractTask> task,
             const std::string plan_file = "");

        float getMaxTargetError ()
        {
            if (targetError.empty ())
                return -100;
            return targetError.back ();
        }

      private:
        float cameraAngle = M_PI / 2;
        void checkTarget (Robot &robot, std::shared_ptr<AbstractTask> task);
        std::shared_ptr<b2World> world;
        b2Transform start = b2Transform_zero;
        std::optional<b2Vec2> targetPos;
        BaseConfigurator::TaskSimulator::Listener listener;
        std::vector<float> targetError;
    };

    /**
     * @brief On task terminated needs to be filled with life when inheriting this
     * base constructor. It needs to decide which task is next!
     */
    virtual void onTaskTerminated (const AbstractTask::TerminationMessage tm)
        = 0;

  private:
    AbstractTask::MotorEvent motorEvent;
    std::shared_ptr<AbstractTask> currentTask = std::make_shared<EndTask> ();
};

