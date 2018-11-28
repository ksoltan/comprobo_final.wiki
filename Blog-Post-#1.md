Friday Nov. 30.
### Planning

The framing of this project implied using a path planning algorithm to optimally return home after a mission. Based on our past experience, the answer seemed obvious: A* of course! But while A* works great in a controlled environment like a simple video game, the uncertainty of an imprecise robot interacting with the real world means that the plan A* produces becomes irrelevant very quickly. On a more personal note, we also wanted to learn about a different, more complex algorithm. So, after some research, we learned about Markov Decision Processes, aka MDPs. The beauty of the algorithm is that once the policy is computed, the robot can trivially determine what the optimal move is reach the goal, all while encoding the uncertainty of the system. 

- [K] Where we thought we were going: Use a package, then slowly take out functionality, and fill it in.
  - Ran into problems: 1) there is 1 package...and it isn't tested on current ros

And so, we decided that we would more likely succeed if we made the algorithm ourselves. We went through a few resources to understand how MDP works, but settled on replicating the algorithm described in "The Stochastic Motion Roadmap: A Sampling Framework for Planning with Markov Motion Uncertainty" by Ron Alterovitz, Thierry Simeon, and Ken Goldberg. The key appeal of this paper over other sources is that it goes through the specific implementation of a similar problem, rather than describing MDPs at a higher level. It also explains how they formulated their system as a Markov Model by sampling points (states) on the map and making weighted edges between states based on the likelihood of transitioning from one to the other (effectively computed via simulation). They then solve the MDP problem with dynamic programming, producing an optimal planning policy. 

- [K] As of now, we built the Markov Model:
  - This is how we define our states, actions, and why we need to build a roadmap.
  - some cool images.
  - current problems, and ideas for how to solve them (actual implementation in the next post).
### SLAM