#pragma once

#include "lib/robot.h"
#include <cmath>
#include <optional>

/**
 * @brief Interface definition of a Target Tracker.
 * The tracker has the same event names as throughout and they are being called
 * from within the task.
 */
class TargetTrackerInterface
{
  public:
    TargetTrackerInterface () = default;
    virtual ~TargetTrackerInterface () = default;

    /**
     * @brief Event: new target detected
     * 
     * @param phi Angle of the target
     */
    virtual void onTargetDetected (const float phi) = 0;

    /**
     * @brief Event: new gyro readings (robot's rotation)
     * 
     * @param dphi The robot's rotation in rad reflecting its turning behaviour.
     */
    virtual void onGyroTurn (const float dphi) = 0;

    /**
     * @brief Event: new LIDAR scan
     * 
     * @param world The box2d World generated from the LIDAR scan.
     * @param robot The location of the robot in the world.
     */
    virtual void onLIDARworld (const std::shared_ptr<b2World> world,
                               const Robot &robot)
        = 0;

    /**
     * @brief Get the estimated Angle of the target.
     * 
     * @return std::optional<float> The angle of the target if it exists.
     */
    inline std::optional<float> getAngle () const { return targetAngle; }

    /**
     * @brief Constructs a clone of the derived class.
     * Needs to be implemented by the derived class in this way:
     *     std::shared_ptr<TargetTrackerInterface> clone () const override
     *     {
     *       return std::make_shared<MyDrivedTargetTracker> (*this);
     *     }
     * @return The derived class wrapped in std::shared_ptr<TargetTrackerInterface> 
     */
    virtual std::shared_ptr<TargetTrackerInterface> clone () const = 0;

  protected:
    /**
    * @brief The current estimated target angle
    * Needs to be updated by the derived classes.
    */
    std::optional<float> targetAngle;

    /**
     * Keeps angle between -pi and +pi.
     * @param angle The angle to be corrected.
     */
    static const float keepAngleSymmetric (float angle)
    {
        const float twopi = 2.0f * M_PI;
        while (angle > M_PI)
        {
            angle -= twopi;
        }
        while (angle < -M_PI)
        {
            angle += twopi;
        }
        return angle;
    }
};

// Note the simple target tracker just using the gyro is implemented in task.h