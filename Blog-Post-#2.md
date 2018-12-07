## Project Blog Post #2: Dec. 7
### Mapping

### Planning
We left last week with a defined set of states, actions, transition probabilities, and a big question of how these become an MDP, Markov Decision Process.

#### Value function - Matt

#### Policy Iteration - Katt

#### KD Trees and efficiency - Matt

#### Comparing a Homebrew MDP Implementation and mdptoolbox
Now that we understood how our transition matrix became a policy, we decided to write our own implementation and compare it to Python's [mdptoolbox](https://pymdptoolbox.readthedocs.io/en/latest/api/mdptoolbox.html). We had seen this package earlier, but before understanding what the states, actions, and transitions represented and what format they were expected in, it was not very clear how to start using it. It turns out, mdptoolbox simply requires a transition matrix, with a size of (num_actions, num_states, num_states), a reward vector, and a discount factor (representing how much weight to give rewards farther out into the future). In our own implementation, we tried to transcribe the infinite horizon linear programming approach we discussed above. The resulting policies, where a red state should turn left, green should go forwards, magenta should turn right, and the green sphere the goal state, were as follows:

Homebrew MDP             |  mdptoolbox
:-------------------------:|:-------------------------:
![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/mdp_policy_1000_states.png)  |  ![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/mdp_toolbox_1000_states.png)

Right off the bat, we could see that our implementation of the MDP had some problems: the optimal policy was to turn at every state. There is no way you could reach the target goal like that! Mdptoolbox's method seemed to give a more reasonable policy, with more green go-forwards arrows, suggesting that there was hope. However, looking closely at the green poses, we noticed that most of these had orientations pointing AWAY from the target goal, often going off of the map! Perhaps we got a particularly curious robit algorithm?

To verify that out hunch that the policy we generated would lead the robot to the goal state, we created a simulation of a robot (blue sphere). Given different start states, it would attempt to execute the policy by repetitively completing the action at its current state and approximating which state it transitioned to (updating its current state). The following simulation was done with 1000 states (100 positions, 10 orientations). Curiously, most of start states would generate maybe 2 transitions before staying in the same state infinitely. This particular state was a bit more lively, but the robit absolutely ignores the goal state!

![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/policy_simulation_1000_states.gif)

20 states            |  50 states
:-------------------------:|:-------------------------:
[![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_20_states.png)](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_20_states.png)  |  [![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_50_states.png)](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_50_states.png)
[![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_20_states_fixed.png)](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_20_states_fixed.png)  |  [![](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_50_states_fixed.png)](https://github.com/ksoltan/comprobo_final/blob/matrix_visualization/imgs/transition_probabilities_50_states_fixed.png)


