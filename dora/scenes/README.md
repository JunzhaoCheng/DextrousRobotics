
## Files:
1. `DORA_model.ttm`  - The original model from [DORA Coppeliasim](https://github.com/sevag-tafnakaji/DORA_coppeliasim/tree/main)
2. `VS_scene.ttt` - Current working model to be used for the simulation. (Not fully dynamically enabled)
## Comments:
1. The UR10 model from Coppeliasim was used instead of the imported model from `DORA_model.ttm`.
2. The base from `DORA_model.ttm` was modified to convert it into a combination of convex-shapes.
3. The web-page [Designing dynamic simulations](https://www.coppeliarobotics.com/helpFiles/en/designingDynamicSimulations.htm) must be followed as much as possible in order for simulation to occur fast and without errors.
4. In `VS_scene.ttt` the model is not completely dynamically enabled. The base of the arm (named : `UR10`) is designated as *static*. This essentially separates the dynamics of the arm and the base allowing them to move without feeling the effects of each other.
    ![static object](../include/images/static_object.png)
5. Making the entire model *dynamic* causes a force imbalance on the base (due to the position, configuration and weight of the arm), preventing the Physics engines from simulating smooth movement of the base according to the velocity signals sent to the wheels.
6. Different physics engines and their details are available in this web-page. https://www.coppeliarobotics.com/helpFiles/en/physicsEngineDifferences.htm
7. The physics engine for the smoothest movement of the base is *Bullet*. But *Bullet* has a problem with the UR10 joints not generating enough torque to keep the links steady in velocity control mode.
8. This problem with the UR10 arms is not present in *Newton* physics engine but in this engine, the movement of the base is not smooth.
9. This thread can give an overview of the problem and the possible solutions. https://forum.coppeliarobotics.com/viewtopic.php?p=39487#p39487
10. Currently, the physics engine used for the simulations is *Bullet*. Although it has the problem with the unsteady joints (Primary culprit is Joint 2), their movement under zero velocity can be made minimal by changing the mass of the different links and their Moment of Inertia. Any residual movement of the joints during simulation will be considered as an error in the feedback loop and compensated by the Visual Servoing Algorithm.
