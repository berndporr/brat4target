# Tests

Note that there are no unit tests yet but only visualisations.

## Testing the simulator

```
./test_simulation
python plot_simulation.py
```

## Testing the configurators

```
./test_configurator
plot_reactive_configurator.py
plot_planning_configurator.py
xdot /tmp/tree_far_obst_culdesac_far_target_left.dot
xdot /tmp/tree_far_obst_far_target_left.dot
```

The plot commands how the simulation traces. `xdot` plots the decision tree.
