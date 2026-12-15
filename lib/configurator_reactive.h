#pragma once

#include "debug.h"
#include "task.h"
#include <box2d/b2_contact.h>
#include <box2d/b2_math.h>
#include <box2d/b2_world.h>
#include <dirent.h>
#include <memory>
#include <sys/stat.h>
#include "configurator.h"

/**
 * @brief The simplest configurator: a reactive one.
 * The reactive configurator won't use the simulation engine and directly
 * decides which taks is next without imagining what might happen in the future.
 * This implements "onTaskTerminated" which is called after a task has
 * terminated, decides which task is next and then sets a new current task.
 */
class ReactiveConfigurator : public BaseConfigurator
{
  public:
    /**
     * @brief Turns termination reason into a task.
     * Translates termination reasons from the termination message into
     * a new task. It constructs that new task and returns it.
     * This method is static so that unit tests can test it without
     * creating an instance of the configurator.
     **/
    static std::unique_ptr<AbstractTask>
    terminationMessage2task (const AbstractTask::TerminationMessage tm)
    {
        bratlogger.log ("Reactive: onTaskTerminated");
        switch (tm.terminationReason)
        {
        case AbstractTask::TerminationMessage::TargetDetected:
            bratlogger.log (
                "ReactiveConfigurator: Target detected. We are targeting.");
            return std::make_unique<TargetTask> (tm.taskWhichSentMessage);
        case AbstractTask::TerminationMessage::ObstacleDetected:
        {
            const AbstractTask::Threats thr
                = tm.taskWhichSentMessage->getThreats ();
            bratlogger.log (
                "ReactiveConfigurator: Obstacle detected: l=%d, r=%d",
                thr.nLeft, thr.nRight);
            if (thr.nLeft > thr.nRight)
            {
                bratlogger.log ("ReactiveConfigurator: Avoidance to the "
                                "RIGHT b/c obstacle to the left.");
                return std::make_unique<AvoidTask> (
                    tm.taskWhichSentMessage, AvoidTask::AvoidDirecton::RIGHT);
            }
            else
            {
                bratlogger.log ("ReactiveConfigurator: Avoidance to the "
                                "LEFT b/c obstacle to the right.");
                return std::make_unique<AvoidTask> (
                    tm.taskWhichSentMessage, AvoidTask::AvoidDirecton::LEFT);
            }
        }
        break;
        case AbstractTask::TerminationMessage::ObstacleAvoided:
            bratlogger.log ("ReactiveConfigurator: Obstacle avoided. Now "
                            "targeting again.");
            return std::make_unique<TargetTask> (tm.taskWhichSentMessage);
        case AbstractTask::TerminationMessage::TargetReached:
            bratlogger.log ("ReactiveConfigurator: TargetReached: stopping.");
            return std::make_unique<EndTask> (tm.taskWhichSentMessage);
        case AbstractTask::TerminationMessage::INVALID:
            bratlogger.log (
                "ReactiveConfigurator: Message==INVALID (BUG?): stopping.");
            return std::make_unique<EndTask> (tm.taskWhichSentMessage);
        case AbstractTask::TerminationMessage::HardCollision:
            bratlogger.log ("ReactiveConfigurator: Crash: stopping.");
            return std::make_unique<EndTask> (tm.taskWhichSentMessage);
        case AbstractTask::TerminationMessage::MaxDurationExceeded:
            bratlogger.log (
                "ReactiveConfigurator: Endless behaviour: stopping.");
            return std::make_unique<EndTask> (tm.taskWhichSentMessage);
        }
        bratlogger.log (
            "ReactiveConfigurator: Message==??? (BUG?): stopping.");
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    }

    /**
     * @brief Max number of tasks in a sequence. 
     * If it's more than max tasks the configurator will stop the robot with a EndTask.
     */
    void setMaxTasks (const int mt) { maxTasks = mt; }

  protected:
    /**
     * @brief Event: the current task has signalled that it's terminated.
     * Create a new task if the number of max tasks hasn't been reached.
     */
    virtual void
    onTaskTerminated (const AbstractTask::TerminationMessage tm) override
    {
        if (nTasks > maxTasks)
        {
            setCurrentTask (std::make_shared<EndTask> ());
            bratlogger.log ("Reached max tasks. Stopping!");
            return;
        }
        setCurrentTask (terminationMessage2task (tm));
    }

  private:
    int maxTasks = 0xfffffff;
    int nTasks = 1;
};
