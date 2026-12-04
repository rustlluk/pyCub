"""
Exercise 5 Grasp It Tester

:Author: Lukas Rustler
"""

from math import isclose
import os
import time
import cv2
from icub_pybullet.pycub import pyCub
import traceback


BALL_RADIUS = 0.025
TABLETOP_OFFSET = 0.10  # Height of the tabletop above the fixed table mesh's origin.


def write_results(upl_dir: str, msg: str) -> None:
    with open(os.path.join(upl_dir, "results.html"), "w", encoding="utf-8") as f:
        f.write(f"<html>\n  <body>\n      {msg}\n  </body>\n</html>")


def evaluate_grasp(client: pyCub, grasp_result: int) -> tuple[bool, float, bool]:
    """Check the vertical clearance and force-bearing hand contact at return."""
    ball, table = client.other_objects[1][0], client.other_objects[2][0]
    ball_bottom = client.getBasePositionAndOrientation(ball)[0][2] - BALL_RADIUS
    table_top = client.getBasePositionAndOrientation(table)[0][2] + TABLETOP_OFFSET
    clearance = ball_bottom - table_top
    enough_clearance = clearance >= 0.05 or isclose(clearance, 0.05, rel_tol=0, abs_tol=1e-9)

    hand_links = {
        link.robot_link_id for link in client.links
        if link.name in ("l_hand", "r_hand") or link.name.startswith(("l_hand_", "r_hand_"))
    }
    in_hand = any(
        contact[client.contactPoints["INDEXA"]] in hand_links
        and contact[client.contactPoints["FORCE"]] > 0
        for contact in client.getContactPoints(client.robot, ball)
    )
    return grasp_result == 0 and enough_clearance and in_hand, clearance, in_hand


def wait_for_eye(client: pyCub, timeout: float = 10.0) -> str:
    """Wait for an enabled eye to see the ball with valid depth."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        client.update_simulation()
        if not client.gui or not client.is_alive():
            raise RuntimeError("The camera visualizer is unavailable.")
        images = client.get_camera_images()
        if not images:
            raise RuntimeError("Exercise 5 requires an open eye camera.")
        depths = client.get_camera_depth_images()
        for eye, rgb in images.items():
            depth = depths[eye]
            if rgb.ndim != 3 or not rgb.size or depth.shape != rgb.shape[:2]:
                continue
            hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
            green = cv2.inRange(hsv, (35, 120, 70), (85, 255, 255))
            if ((green != 0) & (depth > 0) & (depth < 1)).any():
                return eye
        time.sleep(0.01)
    raise TimeoutError(f"No eye saw the green ball with depth within {timeout:g}s.")


def main() -> int:
    results_path = os.path.join(os.path.realpath(os.path.dirname(os.path.basename(__file__))), "results")
    if not os.path.exists(results_path):
        os.makedirs(results_path)

    try:
        from exercise_5 import Grasper
    except Exception:
        tr = str(traceback.format_exc())
        print("\x1b[31;20m" + "Cannot load class Grasper from exercise_5.py")
        print("\x1b[31;20m" + tr)
        msg = (f"<p style='color:red'>Cannot load class Grasper from exercise_5.py</p>"
               f"<p style='color:red'>{tr}</p>")
        write_results(results_path, msg)
        return 1

    client = pyCub(config="exercise_5.yaml")
    try:
        eye = wait_for_eye(client)
        grasper = Grasper(client, eye)
        center = grasper.find_the_ball()
        grasp_result = grasper.grasp(center)
        passed, clearance, in_hand = evaluate_grasp(client, grasp_result)
    except Exception:
        tr = str(traceback.format_exc())
        client.logger.error(tr)
        msg = f"<p style='color:red'>{tr}</p>"
        write_results(results_path, msg)
        return 2

    clearance_text = f"{clearance * 100:.3f} cm"
    contact_text = "yes" if in_hand else "no"
    result_text = "yes" if grasp_result == 0 else "no"
    client.logger.info(f"Vertical clearance: {clearance_text}. Hand contact: {contact_text}.")
    msg = (
        f"<p>Vertical clearance above the table: {clearance_text} (required: at least 5 cm)</p>"
        f"<p>Force-bearing hand contact: {contact_text}</p>"
        f"<p>grasp() returned 0: {result_text}</p>"
    )
    msg += (
        "<h2 style='color:green'>Test passed</h2>"
        if passed
        else "<h2 style='color:red'>Test failed</h2>"
    )
    write_results(results_path, msg)
    return 0


if __name__ == "__main__":
    main()
