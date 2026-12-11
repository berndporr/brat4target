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
void AvoidancePlanningConfigurator::exportStateTreeToDot (
    const std::shared_ptr<State> &root, const std::string &filename)
{
    std::ofstream out (filename);
    if (!out.is_open ())
        return;

    out << "digraph StateTree {\n"
        << "  rankdir=TB;\n"
        << "  node [shape=box, style=\"rounded,filled\", "
           "fontname=\"Arial\", fontsize=11];\n"
        << "  edge [fontname=\"Arial\", fontsize=10];\n\n";

    std::unordered_set<uintptr_t> visited;
    writeStateDot (root, out, visited);

    out << "}\n";
}
void AvoidancePlanningConfigurator::writeStateDot (
    const std::shared_ptr<State> &node, std::ofstream &out,
    std::unordered_set<uintptr_t> &visited)
{
    if (!node)
        return;

    uintptr_t addr = reinterpret_cast<uintptr_t> (node.get ());
    if (visited.contains (addr))
        return;
    visited.insert (addr);

    out << std::format ("  \"{}\" [label=\"{}\", fillcolor=\"{}\"];\n", addr,
                        formatLabel (node),
                        AbstractTask::TerminationMessage::toColor (
                            node->terminationMessage.terminationReason));

    auto writeEdge = [&] (const std::shared_ptr<State> &child,
                          std::string_view edgeLabel, std::string_view color) {
        if (!child)
            return;
        uintptr_t childAddr = reinterpret_cast<uintptr_t> (child.get ());
        out << std::format ("  \"{}\" -> \"{}\" [label=\"{}\", "
                            "color=\"{}\", fontcolor=\"{}\"];\n",
                            addr, childAddr, edgeLabel, color, color);
        writeStateDot (child, out, visited);
    };

    writeEdge (node->avoidLeft, "avoidLeft", "blue");
    writeEdge (node->avoidRight, "avoidRight", "red");
    writeEdge (node->single, "target", "darkgreen");
}
std::string
AvoidancePlanningConfigurator::formatLabel (std::shared_ptr<State> node)
{
    auto ta = node->terminationMessage.taskWhichSentMessage->getTargetAngle ();
    const AbstractTask::Threats thr
        = node->terminationMessage.taskWhichSentMessage->getThreats ();
    return std::format ("{}\ntarget@{}rd,threats:l={}/r={}",
                        AbstractTask::TerminationMessage::toString (
                            node->terminationMessage.terminationReason),
                        ta ? ta.value () : -99, thr.nLeft, thr.nRight);
}
