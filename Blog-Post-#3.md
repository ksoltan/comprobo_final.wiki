# Planning
We left off last week having a nearly completed implementation, with the exception of a dark cloud of gremlin-infestation and an urgent need to increase efficiency. In this, our final post, we solve all of these problems and even develop an MDP solver that performs faster than python's mdp toolbox!

## Building an MDP: The final gremlin battle
- Change the roadmap to action, shape, shape form.
- The transition matrix had two 1.0 probabilities. Turned out that calling MDP was building the model, and then it was being called again in viz.
- Policy should contain the index of the action rather than actual one -> mdptoolbox style.

![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/Action_From_State.png)

![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/successful_grid_policy_150_states.gif)


mdptoolbox, 10,000 states.
![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/mdp_toolbox_policy_10000_states.png)

![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/successful_policy_10000_states.gif)
## Efficiency