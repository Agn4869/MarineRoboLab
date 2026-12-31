"""Run the MiniASV prediction example from a source checkout."""
from _checkout import activate

activate()
from marinerobolab.tasks.asv.path_following.prediction import (main, train, evaluate, torch, simulate, forecast,
                                      advance, features, closed_loop, DT, WINDOW, HORIZON, MODEL)


if __name__ == "__main__":
    main()
