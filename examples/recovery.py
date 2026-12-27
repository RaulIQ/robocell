"""Drive straight through one Recovery-v0 episode and record public events."""

import csv
import sys
from argparse import ArgumentParser
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from typing import SupportsFloat, final, override

import gymnasium as gym
import numpy as np
from numpy.typing import NDArray

Observation = dict[str, NDArray[np.float32 | np.int32 | np.int8]]
Environment = gym.Env[Observation, object]
Transition = tuple[Observation, SupportsFloat, bool, bool, dict[str, object]]


@final
@dataclass(frozen=True, slots=True)
class Recovery(Iterable[Transition]):
    """A fixed velocity policy for one bounded run after reset."""

    _environment: Environment

    @override
    def __iter__(self) -> Iterator[Transition]:
        """Advance at 4 cm/s until the episode ends."""
        for _ in range(80):
            result = self._environment.step(np.array([0.04, 0], np.float32))
            yield result
            if result[2] or result[3]:
                return
        message = "Recovery exceeded its 80-step horizon"
        raise RuntimeError(message)


def main() -> None:
    """Write one CSV row per action."""
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("environment")
    parser.add_argument("--limit", type=int, default=80)
    parser.add_argument("--swap", action="store_true")
    args = parser.parse_args()
    sys.stdout.write(
        "time,frame,id,lost,recovered,following,reward,terminated,truncated\n",
    )
    with gym.make(args.environment) as environment:
        environment.reset(
            seed=284,
            options={"swap": args.swap, "limit": args.limit},
        )
        csv.writer(sys.stdout, lineterminator="\n").writerows(
            (
                view["time"][0],
                view["frame"][0],
                view["id"][0],
                info["lost"],
                info["recovered"],
                info["following"],
                reward,
                finished,
                timeout,
            )
            for view, reward, finished, timeout, info in Recovery(environment)
        )


if __name__ == "__main__":
    main()
