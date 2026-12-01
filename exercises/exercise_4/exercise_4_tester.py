"""
Exercise 4 RRMC tester

:Author: Lukas Rustler
"""
from icub_pybullet.pycub import pyCub
import os
import traceback


def main() -> int:
    """
    Main function to test the exercise

    :return: 0 if successful, 1 if function cannot be loaded, 2 if function throws an exception
    :rtype: int
    """

    # try to load process function from exercise_4.py
    try:
        from exercise_4 import RRMC
    except Exception as e:
        tr = str(traceback.format_exc())
        print("\x1b[31;20m" + tr)

        return 1

    embedded = os.environ.get("PYCUB_EMBEDDED_VIEWER") == "1"
    for test in range(4):
        client = pyCub(config=f"configs/exercise_4_{test}.yaml")
        try:
            client.logger.info(f"Scenario {test + 1} of 4")
            rrmc = RRMC(client)
            last_steps = None
            start_step = client.steps_done
            while client.is_alive():
                # The Studio viewport has no per-scenario window to close.
                if embedded and (client.steps_done - start_step) * client.config.simulation_step >= 2:
                    break
                if last_steps is None or last_steps != client.steps_done:  # if simulation step was done
                    rrmc.process()

                    # we want to call RRMC only if iteration of simulation was done
                    last_steps = client.steps_done

                client.update_simulation(0.01)
        except Exception as e:
            tr = str(traceback.format_exc())
            client.logger.error(tr)
            return 2
        finally:
            client.disconnect()

        if embedded and not client.visualizer.is_alive:
            break

    return 0


if __name__ == "__main__":
    main()
