#pragma once

#include "debug.h"
#include "lib/const.h"
#include "robot.h"
#include "task.h"
#include <box2d/b2_contact.h>
#include <box2d/b2_math.h>
#include <box2d/b2_world.h>
#include <dirent.h>
#include <format>
#include <memory>
#include <optional>
#include <string>
#include <sys/stat.h>

#include <cstdint>
#include <cstdlib>
#include <format>
#include <fstream>
#include <memory>
#include <string>
#include <typeinfo>
#include <unordered_set>

#if defined(__GNUC__) || defined(__clang__)
#include <cxxabi.h>
#endif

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
     */
    virtual void onLIDARworld (std::shared_ptr<b2World> world)
    {
        if (currentTask)
            currentTask->onLIDARworld (world, Robot (world));
    }

    /**
     * @brief Event: new target detected.
     * Task needs to incorporate new target angle info from the camera.
     * Feeds it to the current task.
     */
    virtual void onTargetDetected (float r, float phi, int targetIndex = 0)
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
     */
    virtual void onGyroTurn (float dphi)
    {
        if (currentTask)
        {
            currentTask->onGyroTurn (dphi);
            bratlogger.logVariable ("dphi", dphi);
        }
    }

    /**
     * @brief Registers the motor event callback.
     * This in turn then is registered with the current task and sets the wheel speeds of the
     * real robot.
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
    void setCurrentTask (std::shared_ptr<AbstractTask> task)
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
        TaskSimulator (std::shared_ptr<b2World> _world,
                       b2Transform _start = b2Transform_zero)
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
        void setTarget (float r, float phi)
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
        void setCameraAngle (float phi) { cameraAngle = phi; }

        /**
         * @brief Runs the task in box2d till it terminates.
         * Optionally, one can add a file which logs the coordinates of the robot till it terminates.
         * @param task The task which turns sensor events into motor events.
         * @param plan_file An optional filename for dumping the coordinates of the robot.
         * @return AbstractTask::TerminationMessage The reason why it has terminated.
         */
        AbstractTask::TerminationMessage
        run (std::shared_ptr<AbstractTask> task, std::string plan_file = "");

      private:
        float cameraAngle = M_PI / 2;
        void checkTarget (Robot &robot, std::shared_ptr<AbstractTask> task);
        std::shared_ptr<b2World> world;
        b2Transform start = b2Transform_zero;
        std::optional<b2Vec2> targetPos;
        BaseConfigurator::TaskSimulator::Listener listener;
    };

    /**
     * @brief On task terminated needs to be filled with life when inheriting this
     * base constructor. It needs to decide which task is next!
     */
    virtual void onTaskTerminated (AbstractTask::TerminationMessage tm) = 0;

  private:
    AbstractTask::MotorEvent motorEvent;
    std::shared_ptr<AbstractTask> currentTask = std::make_shared<EndTask> ();
};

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
    terminationMessage2task (AbstractTask::TerminationMessage tm)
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
    void setMaxTasks (int mt) { maxTasks = mt; }

  protected:
    /**
     * @brief Event: the current task has signalled that it's terminated.
     * Create a new task if the number of max tasks hasn't been reached.
     */
    virtual void
    onTaskTerminated (AbstractTask::TerminationMessage tm) override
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

class AvoidancePlanningConfigurator : public BaseConfigurator
{
  public:
    /**
   * @brief Cognitive map
   * A binary tree of tasks which have terminated.
   * A state contains a termination reason of the task, the task
   * and has potentially follow up states which in turn 
   * again contain terminated tasks.
   * The follow up state can be a single node when driving
   * to the target or left / right avoidance states.
   */
    struct State
    {
        /**
         * @brief Optional child node which contains an avoidance to the left
         */
        std::shared_ptr<State> avoidLeft;

        /**
         * @brief Optional child node which contains an avoidance to the right
         */
        std::shared_ptr<State> avoidRight;

        /**
         * @brief Optional child node which has only a single option.
         */
        std::shared_ptr<State> single;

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
     * @brief Simulates the next steps ahead by calling itself.
     * It's called with a state which contains a termination resason
     * of a task. Then depening on the termination reason a new task
     * or more tasks are generated and simulated.
     * @param state The current state.
     * @param simulator The underlying simulator with the world and robot.
     * @param depth A string representing the depth with letters of the tasks.
     */
    void simulate (std::shared_ptr<State> state,
                   BaseConfigurator::TaskSimulator simulator,
                   std::string depth = "", std::string debugPath = "")
    {
        bratlogger.log ("AvoidancePlanningConfigurator: sim. Depth = %s",
                        depth.c_str ());
        if ((int)(depth.length ()) > maxDepth)
        {
            bratlogger.log (
                "AvoidancePlanningConfigurator: max depth reached.");
            return;
        }
        switch (state->terminationMessage.terminationReason)
        {
        case AbstractTask::TerminationMessage::TargetDetected:
        {
            bratlogger.log ("AvoidancePlanningConfigurator: Target detected. "
                            "We are targeting.");
            state->single = std::make_shared<State> ();
            auto task = std::make_shared<TargetTask> (
                state->terminationMessage.taskWhichSentMessage);
            depth = depth + "t";
            std::string debugout;
            if (!debugPath.empty ())
            {
                debugout = std::format ("{}_{}.tsv", debugPath, depth);
            }
            state->single->terminationMessage = simulator.run (task, debugout);
            simulate (state->single, simulator, depth, debugPath);
            return;
        }
        case AbstractTask::TerminationMessage::ObstacleDetected:
        {
            bratlogger.log (
                "AvoidancePlanningConfigurator: obstacle detected. depth=%s",
                depth.c_str ());
            state->avoidLeft = std::make_shared<State> ();
            state->avoidRight = std::make_shared<State> ();
            auto taskLeft = std::make_shared<AvoidTask> (
                state->terminationMessage.taskWhichSentMessage,
                AvoidTask::LEFT);
            auto taskRight = std::make_shared<AvoidTask> (
                state->terminationMessage.taskWhichSentMessage,
                AvoidTask::RIGHT);
            BaseConfigurator::TaskSimulator simulatorLeft = simulator;
            BaseConfigurator::TaskSimulator simulatorRight = simulator;
            std::string depthLeft = depth + "l";
            std::string depthRight = depth + "r";
            std::string debugoutLeft;
            if (!debugPath.empty ())
            {
                debugoutLeft = std::format ("{}_{}.tsv", debugPath, depthLeft);
            }
            std::string debugoutRight;
            if (!debugPath.empty ())
            {
                debugoutRight
                    = std::format ("{}_{}.tsv", debugPath, depthRight);
            }
            state->avoidLeft->terminationMessage
                = simulatorLeft.run (taskLeft, debugoutLeft);
            state->avoidRight->terminationMessage
                = simulatorRight.run (taskRight, debugoutRight);
            simulate (state->avoidLeft, simulatorLeft, depthLeft, debugPath);
            simulate (state->avoidRight, simulatorRight, depthRight,
                      debugPath);
            return;
        }
        case AbstractTask::TerminationMessage::ObstacleAvoided:
        {
            bratlogger.log (
                "AvoidancePlanningConfigurator: obstacle avoided. depth=%s",
                depth.c_str ());
            state->single = std::make_shared<State> ();
            auto task = std::make_shared<TargetTask> (
                state->terminationMessage.taskWhichSentMessage);
            depth = depth + "t";
            std::string debugout;
            if (!debugPath.empty ())
            {
                debugout = std::format ("{}_{}.tsv", debugPath, depth);
            }
            state->single->terminationMessage = simulator.run (task, debugout);
            simulate (state->single, simulator, depth, debugPath);
            return;
        }
        case AbstractTask::TerminationMessage::TargetReached:
            // no need to create a follow up state as we have arrived.
            return;
        case AbstractTask::TerminationMessage::INVALID:
            // something went wrong
            return;
        case AbstractTask::TerminationMessage::HardCollision:
            bratlogger.log (
                "AvoidancePlanningConfigurator: Sim crashed into obstacle. ");
            return;
        case AbstractTask::TerminationMessage::MaxDurationExceeded:
            bratlogger.log ("ReactiveConfigurator: Endless behaviour.");
            return;
        }
        bratlogger.log (
            "AvoidancePlanningConfigurator: Message==??? (BUG?): stopping.");
        return;
    }

    /**
     * @brief Turns termination reason into a task.
     * Translates termination reasons from the termination message into
     * a new task. It constructs that new task and returns it.
     * This method is static so that unit tests can test it without
     * creating an instance of the configurator.
     **/
    static std::unique_ptr<AbstractTask>
    terminationMessage2task (AbstractTask::TerminationMessage tm)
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
            bratlogger.log ("AvoidancePlanningConfigurator: Sim?? crashed "
                            "into obstacle. ");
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
    void setMaxTasks (int mt) { maxTasks = mt; }

    /**
     * @brief Set the Max Deph of the recursive simultions
     * 
     * @param _max The max depth.
     */
    void setMaxDepth (int _max) { maxDepth = _max; }

  protected:
    /**
     * @brief Event: the current task has signalled that it's terminated.
     * Create a new task if the number of max tasks hasn't been reached.
     */
    virtual void
    onTaskTerminated (AbstractTask::TerminationMessage tm) override
    {
        if (nTasks > maxTasks)
        {
            setCurrentTask (std::make_shared<EndTask> ());
            bratlogger.log ("Reached max tasks. Stopping!");
            return;
        }
        setCurrentTask (terminationMessage2task (tm));
    }

    // Demangles compiler-specific typeid().name() into a human-readable C++ class name
    std::string demangle (const char *mangledName)
    {
#if defined(__GNUC__) || defined(__clang__)
        int status = 0;
        std::unique_ptr<char, void (*) (void *)> res (
            abi::__cxa_demangle (mangledName, nullptr, nullptr, &status),
            std::free);
        return (status == 0 && res) ? res.get () : mangledName;
#else
        // MSVC's typeid().name() is already demangled (e.g., "class MoveForwardTask")
        std::string name = mangledName;
        if (name.starts_with ("class "))
            name.erase (0, 6);
        if (name.starts_with ("struct "))
            name.erase (0, 7);
        return name;
#endif
    }

    std::string
    toString (AbstractTask::TerminationMessage::TerminationReason reason)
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

    std::string
    getNodeColor (AbstractTask::TerminationMessage::TerminationReason reason)
    {
        using Reason = AbstractTask::TerminationMessage::TerminationReason;
        switch (reason)
        {
        case Reason::TargetReached:
        case Reason::TargetDetected:
        case Reason::ObstacleAvoided:
            return "#d4edda"; // Soft green
        case Reason::ObstacleDetected:
            return "#fff3cd"; // Soft yellow
        case Reason::HardCollision:
        case Reason::MaxDurationExceeded:
        case Reason::INVALID:
            return "#f8d7da"; // Soft red
        default:
            return "#f8f9fa"; // Neutral gray
        }
    }

    std::string formatLabel (const AbstractTask::TerminationMessage &msg)
    {
        std::string taskLabel
            = msg.taskWhichSentMessage
                  ? demangle (typeid (*msg.taskWhichSentMessage).name ())
                  : "No Task";

        return std::format ("{}\\n[{}]", taskLabel,
                            toString (msg.terminationReason));
    }

    void writeStateDot (const std::shared_ptr<State> &node, std::ofstream &out,
                        std::unordered_set<uintptr_t> &visited)
    {
        if (!node)
            return;

        uintptr_t addr = reinterpret_cast<uintptr_t> (node.get ());
        if (visited.contains (addr))
            return;
        visited.insert (addr);

        out << std::format (
            "  \"{}\" [label=\"{}\", fillcolor=\"{}\"];\n", addr,
            formatLabel (node->terminationMessage),
            getNodeColor (node->terminationMessage.terminationReason));

        auto writeEdge = [&] (const std::shared_ptr<State> &child,
                              std::string_view edgeLabel,
                              std::string_view color) {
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
        writeEdge (node->single, "single", "darkgreen");
    }

    public:

    void exportStateTreeToDot (const std::shared_ptr<State> &root,
                               const std::string &filename)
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

  private:
    int maxTasks = 0xfffffff;
    int nTasks = 1;
    int maxDepth = 5;
};
