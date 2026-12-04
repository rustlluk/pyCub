"""
Exercise 1 Push the Ball tester

:Author: Lukas Rustler
"""
from icub_pybullet.pycub import pyCub
from math import ceil
import os
import traceback


def write_results(upl_dir: str, msg: str) -> None:
    with open(os.path.join(upl_dir, "results.html"), "w", encoding="utf-8") as f:
        f.write(f"<html>\n  <body>\n      {msg}\n  </body>\n</html>")


def evaluate(client: pyCub, upl_dir: str) -> None:
    c = client.getClosestPoints(client.other_objects[1][0], client.other_objects[2][0], float("inf"))
    if not c:
        write_results(upl_dir, "<h1>Results</h1><p>Could not measure the ball-to-table distance.</p>")
        return
    min_dist = max(0.0, min(point[client.contactPoints["DISTANCE"]] for point in c))
    score = round(min(3, min_dist * 2), 2)
    msg = (
        f"<h1>Results</h1>\n"
        f"<p>The distance of ball to table is: {min_dist:.3f}m</p>\n"
        f"<p>Your score is {score} out of 3</p>\n"
    )
    write_results(upl_dir, msg)
    client.logger.info(f"You moved the ball {min_dist:.3f}m away from the table. Your score is {score}")


def main() -> int:
    results_path = os.path.join(os.path.realpath(os.path.dirname(os.path.basename(__file__))), "results")
    if not os.path.exists(results_path):
        os.makedirs(results_path)

    client = pyCub(config="exercise_1.yaml")

    try:
        from exercise_1 import push_the_ball
    except Exception:
        tr = str(traceback.format_exc())
        client.logger.error("Cannot load function push_the_ball from exercise_1.py")
        msg = (f"<p style='color:red'>Cannot load function push_the_ball from exercise_1.py</p>"
               f"<p style='color:red'>{tr}</p>")
        write_results(results_path, msg)
        return 1

    try:
        push_the_ball(client)
    except Exception:
        tr = str(traceback.format_exc())
        client.logger.error(tr)
        msg = f"<p style='color:red'>{tr}</p>"
        write_results(results_path, msg)
        return 2

    end_step = client.steps_done + ceil(2 / client.config.simulation_step)
    while client.steps_done < end_step and client.is_alive():
        client.update_simulation(0.01)
    if client.steps_done < end_step:
        write_results(results_path, "<h1>Results</h1><p>The simulation stopped before the two-second measurement.</p>")
        return 3
    evaluate(client, results_path)
    return 0


if __name__ == "__main__":
    main()
