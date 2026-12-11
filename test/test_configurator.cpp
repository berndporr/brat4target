#include "configurator.h"
#include "const.h"
#include "task.h"
#include "worldbuilder.h"
#include <memory>

CoordinateContainer loadLIDARdata (const std::string filename)
{
    FILE *f = fopen (filename.c_str (), "rt");
    if (!f)
    {
        fprintf (stderr, "Could not open %s.", filename.c_str ());
        exit (-1);
    }
    CoordinateContainer cc;
    float x, y, q;
    while (fscanf (f, "%f\t%f\t%f\n", &x, &y, &q) > 1)
    {
        cc.push_back ({ x, y });
    }
    fclose (f);
    return cc;
}

void reactive_avoid_obstacle_drive_to_target ()
{
    const float target_angle = 0.44;
    const float target_distance = 1;

    bratlogger.start ("/tmp", "test_configurator_reactive");
    printf ("->>> Reactive configurator test:\n");
    CoordinateContainer coords
        = loadLIDARdata ("lidar_scans/close_obst_far_target.tsv");
    WorldClusterBuilder worldBuilder;
    std::shared_ptr<b2World> world
        = worldBuilder.buildWorld (coords, b2Transform_zero);
    worldBuilder.exportWorldToSVG (
        "/tmp/test_configur_close_obst_far_target_bodies_seq.svg");
    worldBuilder.bodies_dump (
        "/tmp/test_configur_close_obst_far_target_bodies_seq.tsv");
    BaseConfigurator::TaskSimulator simulator (world);
    simulator.setTarget (target_distance, target_angle);
    std::shared_ptr<AbstractTask> task
        = std::make_shared<Waiting4TargetTask> ();
    task->registerMotorEvent ([&] (const float, const float) {
        printf (".");
    });
    for (int i = 0; i < 4; i++)
    {
        char tmp[256];
        sprintf (tmp, "/tmp/test_reactive_configur_simseq%d_target.tsv", i);
        auto msg = simulator.run (task, tmp);
        task = ReactiveConfigurator::terminationMessage2task (msg);
    }
    printf("\n");
}

void plan2avoid_obstacle_drive_to_target (std::string topic)
{
    const float target_angle = 0.41;
    const float target_distance = 1.3;

    bratlogger.start ("/tmp", topic);
    printf ("->>> Planning configurator test:\n");
    CoordinateContainer coords
        = loadLIDARdata (std::format ("lidar_scans/{}.tsv", topic));
    WorldClusterBuilder worldBuilder;
    std::shared_ptr<b2World> world
        = worldBuilder.buildWorld (coords, b2Transform_zero);
    worldBuilder.exportWorldToSVG (
        std::format ("/tmp/{}.svg", topic).c_str ());
    worldBuilder.bodies_dump (
        std::format ("/tmp/{}_bodies.tsv", topic).c_str ());
    BaseConfigurator::TaskSimulator simulator (world);
    simulator.setTarget (target_distance, target_angle);
    AvoidancePlanningConfigurator configurator;
    auto state = std::make_shared<AvoidancePlanningConfigurator::State> ();
    auto task = std::make_shared<Waiting4TargetTask> ();
    task->registerMotorEvent (
        [&] (const float, const float) { printf ("."); });
    state->terminationMessage = simulator.run (task);
    configurator.setMaxDepth (10);
    auto start = std::chrono::steady_clock::now ();
    configurator.simulate (state, simulator, "w", "/tmp/tree_" + topic);
    auto end = std::chrono::steady_clock::now ();
    std::chrono::duration<double> elapsed = end - start;
    std::cout << std::format ("\nBuilding the tree of states took {} sec.\n",
                              elapsed.count ());
    configurator.exportStateTreeToDot (state, "/tmp/tree_" + topic + ".dot");
    printf("\n");
}

int main (int, char **)
{
    reactive_avoid_obstacle_drive_to_target ();
    plan2avoid_obstacle_drive_to_target ("far_obst_far_target_left");
    plan2avoid_obstacle_drive_to_target ("far_obst_culdesac_far_target_left");
}
