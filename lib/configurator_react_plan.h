#pragma once

#include "configurator.h"
#include "tdlambda.h"

/**
 * @brief Task which is driving away from an obstacle either to the left or right.
 */
class TDAvoidTask : public AbstractTask
{
  public:
    virtual const std::string getTaskName () const override
    {
        return "TDAvoidTask";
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
    TDAvoidTask (const AvoidDirecton ad,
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
    TDAvoidTask (std::shared_ptr<AbstractTask> a, AvoidDirecton ad,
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
    TDAvoidTask () = delete;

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
                               const Robot &robot) override
    {
        bool crash = false;
        float x_dist = 0;
        float y_dist = 0;
        std::vector<Cluster2D> obs = { { x_dist, y_dist } };
        torch::Tensor obs_t = torch::tensor ({ { { x_dist, 0.20f } } });
        // State: [heading_error_rad, current_speed, goal_dx (+forward), goal_dy (+left)]
        torch::Tensor state = torch::tensor (
            { { 0.0f, 0.5f, 2.0f, 0.0f } }); // Goal 2m straight ahead
        float steer = online_avoider.on_lidar_clusters_callback (
            obs, obs_t, state, 0.0f, 0.5f, crash, false);
    }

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
};
