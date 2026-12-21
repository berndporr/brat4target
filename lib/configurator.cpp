#include "configurator.h"
#include "debug.h"
#include "lib/const.h"
#include "lib/robot.h"
#include "task.h"
#include <memory>

void BaseConfigurator::TaskSimulator::checkTarget (
    Robot &robot, std::shared_ptr<AbstractTask> task)
{
    if (!targetPos->IsValid ())
        return;
    b2Vec2 robotPos = robot.getPosition ();
    b2Vec2 delta = targetPos.value () - robotPos;
    // Transform world delta vector into robot's local space
    b2Vec2 localDelta = b2MulT (robot.getTransform ().q, delta);

    // Calculate relative angle (-PI to +PI). 0 is dead ahead.
    float relativeTargetAngle = b2Atan2 (localDelta.y, localDelta.x);
    bratlogger.log ("SIM: Relative target angle: %f", relativeTargetAngle);
    targetError.push_back (relativeTargetAngle);
    if (fabs (relativeTargetAngle) > cameraAngle)
    {
        bratlogger.log ("SIM: target out of sight: %f > %f",
                        relativeTargetAngle, cameraAngle);
        return;
    }
    bratlogger.log ("SIM: Target det at r=%f, phi=%f\n", localDelta.Length (),
                    relativeTargetAngle);
    task->onTargetDetected (localDelta.Length (), relativeTargetAngle);
}

AbstractTask::TerminationMessage
BaseConfigurator::TaskSimulator::run (const std::shared_ptr<AbstractTask> task,
                                      const std::string plan_file)
{
    FILE *robotPath = nullptr;
    Robot robot (world, start);
    float theta = start.q.GetAngle ();
    AbstractTask::TerminationMessage simResult (task);
    bool running = true;
    task->registerTerminated ([&] (AbstractTask::TerminationMessage tm) {
        running = false;
        simResult = tm;
        bratlogger.log (
            "BaseConfigurator::TaskSimulator::run Simulation terminating.");
    });
    if (!(plan_file.empty ()))
    {
        robotPath = fopen (plan_file.c_str (), "wt");
    }
    // needs to be called before it can be used. Sets for example the wheel speed.
    task->onStart ();
    int stepb2d = 0;
    listener.nCollisions = 0;
    targetError.clear ();
    world->SetContactListener (&listener);
    for (; running; stepb2d++)
    {
        task->onLIDARworld (world, robot);
        task->onGyroTurn (task->getangularVelocity () / HZ);
        checkTarget (robot, task);
        b2Vec2 instVelocity{ task->getLinearSpeed () * cos (theta),
                             task->getLinearSpeed () * sin (theta) };
        robot.setLinearVelocity (instVelocity);
        robot.setAngularVelocity (task->getangularVelocity ());
        robot.setAngle (theta);
        if (robotPath)
        {
            fprintf (robotPath, "%f\t%f\t%f\t%f\t%f\t%f\n",
                     robot.getPosition ().x, robot.getPosition ().y,
                     instVelocity.x, instVelocity.y, theta,
                     task->getangularVelocity () / HZ); //save predictions/
        }
        world->Step (
            1.0f / HZ, 3,
            8); //time step 100 ms which also is zetabot callback time, possibly put it higher in the future if fast
        theta += task->getangularVelocity () / HZ; //= omega *t
        if (listener.nCollisions > 0)
        {
            running = false;
            simResult.terminationReason
                = AbstractTask::TerminationMessage::HardCollision;
        }
        if (stepb2d > (int)(HZ * MAX_SIM_TIME))
        {
            bratlogger.log ("Max simulation time exceeded: %d > (%d * %f)",
                            stepb2d, HZ, MAX_SIM_TIME);
            running = false;
            simResult.terminationReason
                = AbstractTask::TerminationMessage::MaxDurationExceeded;
        }
    }
    bratlogger.log ("BaseConfigurator::TaskSimulator::run: Termination status:"
                    " step2d = %d, running = %d",
                    stepb2d, running);
    if (robotPath)
    {
        fclose (robotPath);
    }
    start = robot.getTransform ();
    robot.destruct ();
    return simResult;
}

