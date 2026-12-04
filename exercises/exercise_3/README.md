# Gaze control  
The goal of this task is to implement gaze controller for the iCub robot that is able to follow a ball moving on a table.  
The task is simplified to 2D case, i.e., the ball can move in _x_ and _y_. The user is given the vector from
the head to the ball (where the robot should look) and the vector where the robot is looking right now.

![Gaze](exercise_3.gif)


## Task
Implement gaze() function in [exercise_3.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_3/exercise_3.py)
that will control the gaze of the robot to follow the ball.  
   - the function takes three arguments:
     - client - instance of pycub class that controls the simulation
     - head_direction - normalized vector representing the view of the robot, i.e., where the robot is looking
     - head_ball_direction - normalized vector representing the direction from the robot to the ball, i.e.,
       where the robot should be looking
   - the function should control the neck joints so the robot follows the ball
     - movements **must be non-blocking**. Use `wait=False` for position commands or use velocity control.
   - you **should not** call `update_simulation()` in this function

## Scoring
Each trial lasts 10 seconds. The tester measures the angular error in degrees at each step. The standalone tester runs 10 trials by default. **Run Exercise Tester** in Studio runs 3 trials for quicker feedback. Each trial starts at 1 point.

| Loss per trial | Mean absolute error | Peak error |
| --- | --- | --- |
| 0% | Below 0.5° | Below 2° |
| 25% | | 2° to below 5° |
| 50% | 0.5° to below 1° | 5° to below 10° |
| 75% | 1° to below 5° | |
| 100% | 5° or more | 10° or more |

Add the two penalties and subtract them from the trial's point. The minimum score per trial is 0.

## Requirements
**Those apply mainly for** [exercise_3_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_3/exercise_3_tester.py) **to work correctly**:
  - do not create new client instance, use the one that is passed as an argument
  - do not rename the function or file
  - **use non-blocking movements**, i.e., use parameter wait=False or use velocity control
  - **do not call** `update_simulation()` in any of your code

**Those apply so that you fulfill the exercise as intended:**
  - **Do not** turn off gravity
