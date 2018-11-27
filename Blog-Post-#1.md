Friday Nov. 30.
### Planning
- [M] Why did we choose to do MDP? Vs A* or something like that.
- [K] Where we thought we were going: Use a package, then slowly take out functionality, and fill it in.
  - Ran into problems: 1) there is 1 package...and it isn't tested on current ros
- [M] Found a cool paper on MDP which presented a solution on how to compute it efficiently, especially in a task with some noise/uncertainty.
  - Basic structure is to create a Markov Model, formulate an MDP, and solve it using dynamic programming.
- [K] As of now, we built the Markov Model:
  - This is how we define our states, actions, and why we need to build a roadmap.
  - some cool images.
  - current problems, and ideas for how to solve them (actual implementation in the next post).
### SLAM