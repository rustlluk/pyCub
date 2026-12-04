# Smooth movements
The task is to perform smooth movements with the arms of the robot. The robot should be able to move in a straight 
line or a circle with a smooth trajectory. In other words, the movement should be continuous and without jerks.

![Smooth Movements](exercise_2.gif)

## Task
Implement function move() in [exercise_2.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_2/exercise_2.py)
that will move the robot's arm in a straight line or a circle.  

   - the function takes four arguments:
     - client - instance of pycub class that controls the simulation
     - action - string "line" or "circle"
     - `axis` is a list of axis indices (0 = x, 1 = y, 2 = z). A line uses one to three distinct axes. A circle uses one axis, perpendicular to its plane.
     - `r` is a list of floats in metres, with one value per axis. Use signed offsets for a line and a positive radius for a circle.
   - example arguments:
     - action=“circle”, axis=[0], r=[0.01] - the end-effector should move in a circle around the x-axis with a 
       radius of 0.01m
     - action=“line”, axis=[1], r=[-0.05] - the end-effector should follow a line in the y-axis with a 
       distance of -0.05m
     - action=“line”, axis=[0, 1], r=[0.05, -0.05] - the end-effector should follow a line in the x-axis for 0.05 m
       and y-axis for -0.05m
       - it should be simultaneous movement in both axes, i.e., it will be one line
   - the function **must** return two values: the start and end poses of the trajectory
     - both should be obtained with `client.end_effector.get_position()`

## Scoring
Measure the start pose after positioning the hand and the end pose on a later simulation step, when the movement finishes. The tester scores both returned poses and the hand positions logged strictly between those steps.

 - you will be given 10 random test cases
   - each earns 1 point if it meets all three criteria for its action
 - both circle and line movements will be evaluated with three sub-criteria:
   - circle:
     - use the mean sampled position as the center. The standard deviation of distances from this center must be < r*0.125
     - the absolute difference between the mean measured radius and the requested radius must be < r*0.1
     - mean distance of all points from the expected plane; must be < 0.1 m
   - line:
     - difference between the measured path length and expected line length; must be < 0.0075 m
     - angle between the requested direction and the sum of the unit directions of all nonzero measured steps; must be < 0.1 rad
     - mean distance of all points from the expected line; must be < 0.01 m
 - **Inspect smoothness separately. The tester checks trajectory geometry.**
 - For a circle, also check that the hand completes a full turn and returns to its start. The three scored metrics only measure radius and plane deviation.
 - If importing or running `move()` or evaluating a case raises an exception, the tester stops and writes a total score of 0, even if earlier cases passed. See `results/results.html` for the error.
 - **the code should be as general as possible to work for any allowed input.** Meaning that it should not be, for example, 
   a long if/else (switch) statement for each axis etc.

## Requirements:
**Those apply mainly for** [exercise_2_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_2/exercise_2_tester.py) **to work correctly**:
  - do not create new client instance, use the one that is passed as an argument
  - do not rename the function or file
  - **return two values:** start and end poses of type `utils.Pose`

**Those apply so that you fulfill the exercise as intended:**
  - **Do not** turn off gravity
  - Make the movement as smooth as possible
