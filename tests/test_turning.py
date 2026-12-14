"""Turning near obstacles in the simulator: the robot's tail must not swing into what is beside it."""
import numpy as np
from world import World, make_flat, new_controller, run


def test_post_beside_the_axle_is_not_hit_when_turning_round():
    occ = make_flat()
    occ[42, 39] = True              # a 5 cm post 1.5 cm from the robot's left side, level with the axle
    wd = World(occ, (2.0, 1.985, 0.0))
    ctl = new_controller(wd, mapped=True)
    wd.occ[42, 39] = True
    ctl.grid = (np.where(make_flat(), 100, 0).astype(np.int8).flatten(), wd.W, wd.H, 0.05, 0.0, 0.0)
    ctl.set_goal(0.6, 1.985)        # behind the robot: it has to turn round
    _, collisions = run(ctl, wd, 600, static_map=True, stop_when=lambda: ctl.mode == "manual")
    assert collisions == 0
