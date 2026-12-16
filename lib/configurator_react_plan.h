#pragma once

#include "configurator.h"
#include "tdlambda.h"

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
     * @brief Simulates the next steps ahead by using the reactive approach.
     * @param initialTask The initial task to simulate.
     * @param simulator The underlying simulator with the world and robot.
     * @param debugPath A path prefix for all the debug info.
     */
    std::vector<State> simulate (std::unique_ptr<AbstractTask> initialTask,
                                 BaseConfigurator::TaskSimulator simulator,
                                 const std::string debugPath = "");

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
    onTaskTerminated (AbstractTask::TerminationMessage tm) override;

  public:
    /**
     * @brief Export the sequence of states to a .dot file for dataviz.
     */
    void exportStateTreeToDot (const std::vector<State> &root,
                               const std::string &filename);

  private:
    void writeStateDot (const std::vector<State> &root, std::ofstream &out);
    std::string formatLabel (const State &node);

  private:
    int maxTasks = 0xfffffff;
    int nTasks = 1;
    int maxDepth = 5;
    rl_avoider::RLObstacleAvoider online_avoider;
};
