
# SLAM
## Functionality
The main goal of our part of the project was to do a deep dive in SLAM, then attempt to implement parts of it.  We spent time figuring out how the Rao-Blackwellized particle filter, the algorithm behind the most popular SLAM implementation: GMapping, worked.  Next we began dissecting GMapping and implementing parts of it in stages. 

We based our final mapper on GMapping's own mapper by looking at the source code and figuring out the various data structures they use, as well as how to use said data structures. Our implementation is based on an occupancy grid, where each pixel has a value representing whether the space is empty, a wall, or unknown. Using trigonometry, each angle of laser scan data maps to a line in the occupancy grid. We fill the occupancy grid along this line with 'empty' cells until we reach a wall, or the maximum distance where we trust the laser scan data. The scan will register that ending point as a wall, all previous cells along the line as empty, and all future cells along that line as unknown.

The next major part we implemented after building the initial map is stitching together the existing map and maps formed from new laser scan data. To do this, the robot position is compared to the origin to determine how much the new scan is translated compared to the original map. Next, if need be, the existing map is expanded to accommodate the new scan. The new scan is then transcribed over to the original map, and goes through a priority value check for the overlapping cells. As opposed to a probabilistic algorithm, which would have come with our next iteration, we utilized a conservative priority algorithm so that our map would be as safe as possible for our planning team. Within this priority algorithm, walls have the highest priority, meaning when stitching two maps together walls will overwrite any conflicting data. Unknown cells have the lowest priority, meaning they will be overwritten by everything in the event of a collision. We only added one other classification of cells: empty (safe to traverse). Theoretically we could have added an arbitrary number of other cell classifications, but we did not find any that we deemed especially valuable.

At this point, we added some headers to the occupancy grid and were able to pass it off as a ROS node compatible occupancy grid on a map server to the planning team. We also found it valuable to save the maps as a png file instead (as opposed to the pgm file from GMapping) for easier real time viewing on our end.

## Architecture
Our dive into mapping consists of a single Python file, Slam.py.  Slam.py consists of two classes, the custom Map_ class, and then Slammer class.  

The Slammer class is simply the run-time manager that acts as an intermediary for ROS by setting its self variables to ROS callback function as well as run the get_map_scan function.  

Meanwhile, the Map class not only stores the occupancy grid data, but also contains multiple functions to modify itself, such as the bound_check() function to increase the size of the map, and the Stitch function to check whether or not the new scan is within bounds, expand the map as necessary, and then copy in the occupancy grid data.  It also contains the function showMap(), which brings up a window with the current map, and saves an image of the map.  

Interestingly, the occupancy grid portion of a map is instantiated outside of the class through the method, create_Empty_Map(), which will create a m x n array list and fill it all with Unknown spaces. 

The other major non-class method is map_from_scan().  This function takes in the laser scan and iterates through each degree to see how far the scan goes.  Scans shorter than the max value are designated empty space up to said value, which is designated wall.  And other space beyond that is designated as unknown space.

## Iteration and Results
In testing and iterating on our algorithm, one of the most troubling issues remained the uncertainty of the robot's laser scan data, and how little we could actually trust it. To best show this issue, we placed the robot in a box and took a single laser scan at a high resolution.

Single laser scan in a box
![](https://github.com/ksoltan/comprobo_final/blob/master/Scans/box.png)

As this image makes apparent, the laser scan misses a significant portion of the walls around it. The worst part about this issue is how consistent it is as well. Leaving the robot in the same place and continuing to take data does not change the position of, nor fix, the missed wall scans. The only way to correct for this is by taking new data at a new pose, either by translating, rotating, or both, and attempting to stitch together the two maps created at these two locations.

Keeping this issue in mind, we had another major decision to make: the resolution we would take data at and store. The higher resolution map we 

Exploring the AC109 Entrance
![](https://github.com/ksoltan/comprobo_final/blob/master/Scans/ac109entrygif.gif)

Exploring the Machine Shop Entrance
![](https://github.com/ksoltan/comprobo_final/blob/master/Scans/machineshopentrygif.gif)

# Planning
We left off last week having a nearly completed implementation, with the exception of a dark cloud of gremlin-infestation and an urgent need to increase efficiency. In this, our final post, we solve all of these problems and even develop an MDP solver that performs faster than python's mdp toolbox!

## Building an MDP: The final gremlin battle
Our first step to fixing our MDP implementation was mimicking mdptoolbox's roadmap structure, (num_actions, num_states, num_states) instead of our intial choice of the (num_states, num_states, num_actions) shape. We then verified that the P matrix and PS matrices were adding up to 1 along their rows (for the dot product with the value function to work). In the process, we noticed that these matrices would actually add up to 2.0 along some of the rows (yellow is probability 1, purple is probability 0).

![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/double_roadmap_building.png)
It turns out that the roadmap was being built twice, once in the constructor of MDP and once manually in the simulation code. Additionally, the start state was actually on the vertical axis and the end state along the horizontal. Otherwise, the matrices seemed to make sense.

The final gremlin we discovered was another arbitrary decision that came back to bite us: our policy stored the actions as their actual values (LEFT:-1, FORWARD:0, RIGHT:1) instead of indices. Because we had first used the visualization code to examine the results of mdptoolbox, it was looking for the indices of the actions in the list of all actions. Once we standardized to using indices, suddenly, everything worked!

A useful simplification we made was generating states in a grid pattern rather than randomly. A grid gave us intuition as to what kind of transitions we should see from each state. On a grid, the moves from any given state should be forwards to the next grid point and left and right turns. Additionally, when we finally visualized a successful policy, it was very easy to verify that the actions the robot took were as expected.
![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/successful_grid_policy_150_states.gif)

100 states is not enough to develop a robust policy to cover a large space. The paper we read generated 20,000 states as good approximation; we started off with generating 5,000. Our MDP policy converged in 9 iterations, taking  1,032 seconds (~17 minutes). The green represents going forwards, red is left, magenta is turning right. The blue marker represents the simulated robot's position:

![](https://github.com/ksoltan/comprobo_final/blob/master/imgs/our_mdp_5000_states_farthest_from_goal.gif)

## Efficiency
### Roadmap

### MDP
To be an effective planning algorithm, the policy iteration cannot take more time that it takes to build all of the possible transitions. We started with building 5,000 states in 17 minutes.

The first couple of changes we made regarded iteration and array indexing. We realized that building the PS matrix was simply taking a plane in the three-dimensional roadmap array, while building the P matrix was combining full rows from the roadmap into a 2D array. It turns out that numpy array native slicing is much faster than for loops! Additionally, we replaced all calls to range() with xrange(), which would generate the next value instead of pre-generating the entire list to loop through.

Next, we decided to try to use sparse matrices...

Realized it was a homogenous system, we could use the solve function... Used the determinant to check, but markov systems should not allow this to happen. As soon as we took out the call to det, life was so much better!