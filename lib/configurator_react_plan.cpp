#include "configurator_react_plan.h"

std::vector<AvoidancePlanningConfigurator::State>
AvoidancePlanningConfigurator::reactive (
    std::unique_ptr<AbstractTask> initialTask,
    BaseConfigurator::TaskSimulator simulator, int maxDepth,
    const std::string debugPath)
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
    AbstractTask::TerminationMessage tm, bool &isFinal)
{
    isFinal = false;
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
        isFinal = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::INVALID:
        bratlogger.log (
            "ReactiveConfigurator: Message==INVALID (BUG?): stopping.");
        isFinal = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::HardCollision:
        bratlogger.log ("AvoidancePlanningConfigurator: Sim?? crashed "
                        "into obstacle. ");
        isFinal = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    case AbstractTask::TerminationMessage::MaxDurationExceeded:
        bratlogger.log ("ReactiveConfigurator: Endless behaviour: stopping.");
        isFinal = true;
        return std::make_unique<EndTask> (tm.taskWhichSentMessage);
    }
    bratlogger.log ("ReactiveConfigurator: Message==??? (BUG?): stopping.");
    isFinal = true;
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
