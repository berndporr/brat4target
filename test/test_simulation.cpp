#include "configurator.h"
#include "configurator_react_plan.h"
#include "const.h"
#include "debug.h"
#include "task.h"
#include "worldbuilder.h"
#include <format>
#include <memory>

CoordinateContainer loadLIDARdata (const char *filename)
{
    FILE *f = fopen (filename, "rt");
    CoordinateContainer cc;
    float x, y, q;
    while (fscanf (f, "%f\t%f\t%f\n", &x, &y, &q) > 1)
    {
        cc.push_back ({ x, y });
    };
    fclose (f);
    return cc;
}

void drive_to_target ()
{
    const float target_angle = 0.44;
    const float target_distance = 0.93;

    printf ("Drive to target:\n");
    bratlogger.start ("/tmp", "sim", "drive2target.txt");
    auto task = std::make_shared<TargetTask> ();
    task->setLinearSpeed (LINEAR_SPEED_DEFAULT);
    CoordinateContainer coords = loadLIDARdata ("lidar_scans/far_target.tsv");
    WorldClusterBuilder worldBuilder;
    std::shared_ptr<b2World> world
        = worldBuilder.buildWorld (coords, b2Transform_zero);
    worldBuilder.exportWorldToSVG ("/tmp/test_configur_far_target_bodies.svg");
    worldBuilder.bodies_dump ("/tmp/test_configur_far_target_bodies.tsv");
    task->registerMotorEvent ([&] (const float l, const float r) {
        printf ("Motor event: %f,%f\n", l, r);
    });
    BaseConfigurator::TaskSimulator simulator (world);
    simulator.setTarget (target_distance, target_angle);
    simulator.run (task, "/tmp/test_configur_far_target_sim.tsv");
    printf ("\n");
}

void avoid_obstacle_drive_to_target (AvoidTask::AvoidDirecton ad)
{
    const float target_angle = 0.44;
    const float target_distance = 0.93;

    printf ("->>> Avoid obstacle & drive to target:\n");
    std::string prefix = "/tmp/test_configur_close_obst_far_target_sim_ad";
    auto filename
        = std::format ("avoid_obstacle_drive_to_target{}.txt", (int)ad);
    bratlogger.start ("/tmp/", "sim", filename);
    auto taskAvoid = std::make_shared<AvoidTask> (ad);
    taskAvoid->setLinearSpeed (LINEAR_SPEED_DEFAULT);
    CoordinateContainer coords
        = loadLIDARdata ("lidar_scans/close_obst_far_target.tsv");
    WorldClusterBuilder worldBuilder;
    std::shared_ptr<b2World> world
        = worldBuilder.buildWorld (coords, b2Transform_zero);
    worldBuilder.exportWorldToSVG (
        "/tmp/test_configur_close_obst_far_target_bodies_seq.svg");
    worldBuilder.bodies_dump (
        "/tmp/test_configur_close_obst_far_target_bodies_seq.tsv");
    taskAvoid->registerMotorEvent ([&] (const float l, const float r) {
        printf ("Motor event: %f,%f\n", l, r);
    });
    BaseConfigurator::TaskSimulator simulator (world);
    simulator.setTarget (target_distance, target_angle);
    printf ("->Avoid obstacle:\n");
    filename = std::format ("{}_{}_seq_avoid.tsv", prefix, (int)ad);
    simulator.run (taskAvoid, filename);
    auto taskTarget = std::make_shared<TargetTask> (taskAvoid);
    printf ("->>> Drive to target:\n");
    filename = std::format ("{}_{}_seq_target.tsv", prefix, (int)ad);
    simulator.run (taskTarget, filename);
    printf ("\n");
}

void drive_to_target_td ()
{
    const float target_angle = 0.4;
    const float target_distance = 1.0;

    printf ("Drive to target TD:\n");
    bratlogger.start ("/tmp", "sim", "drive2target_td.txt");
    AvoidancePlanningConfigurator avoidancePlanningConfigurator;
    auto task = std::make_shared<TDTargetTask> (
        avoidancePlanningConfigurator.tdavoider);
    task->setLinearSpeed (LINEAR_SPEED_DEFAULT);
    CoordinateContainer coords
        = loadLIDARdata ("lidar_scans/far_obst_culdesac_far_target_left2.tsv");
    WorldClusterBuilder worldBuilder;
    std::shared_ptr<b2World> world
        = worldBuilder.buildWorld (coords, b2Transform_zero);
    worldBuilder.exportWorldToSVG ("/tmp/test_configur_td.svg");
    auto t0 = std::chrono::steady_clock::now ();
    task->registerMotorEvent ([&] (const float, const float) {
        auto t1 = std::chrono::steady_clock::now ();
        float ms = std::chrono::duration<float, std::milli> (t1 - t0).count ();
        printf ("%d\r", (int)(ms / 1000));
    });
    avoidancePlanningConfigurator.tdavoider.update (world, target_distance,
                                                    target_angle);
    bratlogger.stop ();
    for (int i = 0; i < 500; i++)
    {
        bratlogger.start ("/tmp", "sim",
                          std::format ("drive2target_td{}.txt", i));
        BaseConfigurator::TaskSimulator simulator (world);
        simulator.setTarget (target_distance, target_angle);
        auto msg = simulator.run (
            task, std::format ("/tmp/sim/test_configur_td{}.tsv", i));
        if (msg.terminationReason
            == AbstractTask::TerminationMessage::TargetReached)
        {
            printf ("\nTarget reached.\n");
            break;
        }
        bratlogger.stop ();
    }
    printf ("\n");
}

int main (int, char **)
{
    drive_to_target ();
    avoid_obstacle_drive_to_target (AvoidTask::LEFT);
    avoid_obstacle_drive_to_target (AvoidTask::RIGHT);
    drive_to_target_td ();
}
