# Grasp It!
The goal of the task is to grasp a ball from the table. The exercise is divided into two parts:  
 - find the ball on a table in the image plane. The ball is in the visual field of the robot and is green.
 - grasp the ball. Use its image position and the depth image to recover its 3D position and grasp it.

![Grasp It!](exercise_5.gif)


## Task
Implement find_the_ball() and grasp() functions in [exercise_5.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_5/exercise_5.py)
that will find and grasp the ball. The function are methods of a class Grasper, that contains several useful methods. 
After grasp, you should move the ball up such that it is at least 5cm above the table.

The class takes two arguments
   - client - instance of pyCub class that controls the simulation
   - eye - camera name, `'l_eye'` (the tester's default) or `'r_eye'`
The two function have predefined arguments and returns:
   - find_the_ball() - takes no arguments and should return (u, v) - center of the ball in image plane
   - grasp() - takes one argument `center` (the 2D center returned by find_the_ball()) and should return 0 in case of successful grasp
You are free to add any method or variable to the class, but only find_the_ball() and grasp() will be called.

The class Grasper contains several helpful methods, e.g., to get RGB and Depth image; to deproject the 2D point; to close fingers.

The ball has a 2.5 cm radius and a green material with RGB values (0, 255, 0). Lighting can change the pixel values in the camera image.

## Scoring
 - To pass, return `0` from `grasp()` with the bottom of the ball at least 5 cm vertically above the tabletop. The tester checks for force-bearing contact with a palm or finger at return.

## Requirements
**Those apply mainly for** [exercise_5_tester.py](https://github.com/rustlluk/pycub/blob/master/exercises/exercise_5/exercise_5_tester.py) **to work correctly**:
  - do not create new client instance, use the one that is passed as an argument to Grasper class
  - keep the names `Grasper`, `find_the_ball()`, `grasp()` and `exercise_5.py`
  - lift and hold the ball in the hand at the required height when `grasp()` returns

**Those apply so that you fulfill the exercise as intended:**
  - **Do not** turn off gravity
