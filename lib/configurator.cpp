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
    task->onTargetDetected (delta.Length (), relativeTargetAngle);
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

std::vector<AvoidancePlanningConfigurator::State>
AvoidancePlanningConfigurator::simulate (
    std::unique_ptr<AbstractTask> initialTask,
    BaseConfigurator::TaskSimulator simulator, const std::string debugPath)
{
    bratlogger.log ("AvoidancePlanningConfigurator: sim.");
    std::vector<State> states;
    std::unique_ptr<AbstractTask> task;
    task = std::move (initialTask);
    for (int i = 0; i < maxDepth; i++)
    {
        State state;
        std::string debugout;
        if (!debugPath.empty ())
        {
            debugout = std::format ("{}_{}.tsv", debugPath, i);
        }
        state.terminationMessage = simulator.run (std::move (task), debugout);
        states.push_back (state);
        bratlogger.log (
            "AvoidancePlanningConfigurator, Task: %s\n",
            state.terminationMessage.taskWhichSentMessage->getTaskName ()
                .c_str ());
        bool terminate;
        task = terminationMessage2task (state.terminationMessage, terminate);
        if (terminate)
            break;
    }
    return states;
}

std::unique_ptr<AbstractTask>
AvoidancePlanningConfigurator::terminationMessage2task (
    AbstractTask::TerminationMessage tm, bool &terminate)
{
    terminate = false;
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
        bratlogger.log ("ReactiveConfigurator: Obstacle detected: l=%d, r=%d",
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
        terminate = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::INVALID:
        bratlogger.log (
            "ReactiveConfigurator: Message==INVALID (BUG?): stopping.");
        terminate = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::HardCollision:
        bratlogger.log ("AvoidancePlanningConfigurator: Sim?? crashed "
                        "into obstacle. ");
        terminate = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::MaxDurationExceeded:
        bratlogger.log ("ReactiveConfigurator: Endless behaviour: stopping.");
        terminate = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    }
    bratlogger.log ("ReactiveConfigurator: Message==??? (BUG?): stopping.");
    terminate = true;
    return std::make_unique<EndTask> (tm.taskWhichSentMessage);
}

void AvoidancePlanningConfigurator::onTaskTerminated (
    AbstractTask::TerminationMessage tm)
{
    if (nTasks > maxTasks)
    {
        setCurrentTask (std::make_shared<EndTask> ());
        bratlogger.log ("Reached max tasks. Stopping!");
        return;
    }
    bool b;
    setCurrentTask (terminationMessage2task (tm, b));
}

void AvoidancePlanningConfigurator::exportStateTreeToDot (
    const std::vector<State> &root, const std::string &filename)
{
    std::ofstream out (filename);
    if (!out.is_open ())
        return;

    out << "digraph StateTree {\n"
        << "  rankdir=TB;\n"
        << "  node [shape=box, style=\"rounded,filled\", "
           "fontname=\"Arial\", fontsize=11];\n"
        << "  edge [fontname=\"Arial\", fontsize=10];\n\n";

    writeStateDot (root, out);

    out << "}\n";
}

void AvoidancePlanningConfigurator::writeStateDot (
    const std::vector<State> &root, std::ofstream &out)
{
    for (int i = 0; i < (int)root.size (); i++)
    {
        out << std::format ("  \"{}\" [label=\"{}\", fillcolor=\"{}\"];\n", i,
                            formatLabel (root[i]),
                            AbstractTask::TerminationMessage::toColor (
                                root[i].terminationMessage.terminationReason));
        if (i < ((int)root.size () - 1))
        {
            auto edgeLabel
                = root[i + 1]
                      .terminationMessage.taskWhichSentMessage->getTaskName ();
            out << std::format ("  \"{}\" -> \"{}\" [label=\"{}\"];\n", i,
                                i + 1, edgeLabel);
        }
    }
}

std::string AvoidancePlanningConfigurator::formatLabel (const State &node)
{
    auto ta = node.terminationMessage.taskWhichSentMessage->getTargetAngle ();
    const AbstractTask::Threats thr
        = node.terminationMessage.taskWhichSentMessage->getThreats ();
    return std::format ("{}\ntarget@{}rd,threats:l={}/r={}",
                        AbstractTask::TerminationMessage::toString (
                            node.terminationMessage.terminationReason),
                        ta ? ta.value () : -99, thr.nLeft, thr.nRight);
}
