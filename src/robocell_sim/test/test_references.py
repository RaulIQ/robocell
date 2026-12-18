"""Check that map references confirm a recovery."""

from hamcrest import assert_that, equal_to
from robocell_sim.references import References


def test_consecutive_corrections_must_agree() -> None:
    """Reject inconsistent corrections before resuming mapping."""
    assert_that(
        References(((0, 19, (0.4, 0, 0)),)).confirmed(
            (47, 0, (0.8, 0.02, 0.01))
        ),
        equal_to(obj=False),
        "inconsistent corrections cannot resume mapping",
    )


def test_two_agreeing_corrections_can_resume_mapping() -> None:
    """Accept two stable map corrections after localization."""
    assert_that(
        References(((0, 19, (0.79, 0.03, 0.01)),)).confirmed(
            (0, 47, (0.8, 0.02, 0.01))
        ),
        equal_to(obj=True),
        "consistent corrections cannot resume mapping",
    )


def test_one_match_cannot_resume_mapping() -> None:
    """A second independent observation must confirm the correction."""
    assert_that(
        References(()).confirmed((65, 0, (0.39, 0.02, -0.07))),
        equal_to(obj=False),
        "mapping did not wait for a second match",
    )


def test_repeated_proximity_to_one_node_cannot_confirm_recovery() -> None:
    """Reproduce the two nearby matches from the inaccurate manual return."""
    assert_that(
        References(((0, 155, (-0.7147, -0.5228, -0.0216)),)).confirmed(
            (0, 155, (-0.7075, -0.5261, -0.0416))
        ),
        equal_to(obj=False),
        "recovery did not require a distinct reference node",
    )


def test_two_methods_on_one_reference_cannot_confirm_the_wrong_pose() -> None:
    """Reject the same-node confirmation seen 38 cm from the simulated pose."""
    assert_that(
        References(((8, 0, (-0.27509, 0.00034, -0.00066)),)).confirmed(
            (8, 8, (-0.2751, 0.00039, -0.00073))
        ),
        equal_to(obj=False),
        "the same node was not rejected as confirmation",
    )


def test_a_second_node_can_confirm_a_repeated_loop_closure() -> None:
    """Accept an independent reference appearing alongside the repeated one."""
    assert_that(
        References(((8, 0, (-0.64, 0.01, 0.0)),)).confirmed(
            (8, 19, (-0.65, 0.01, 0.0))
        ),
        equal_to(obj=True),
        "a new proximity reference did not confirm a consistent pose",
    )


def test_dropped_proximity_cannot_confirm_a_repeated_loop_closure() -> None:
    """Require a new match when a frame only repeats earlier evidence."""
    assert_that(
        References(((47, 19, (-0.65, -0.02, 0.01)),)).confirmed(
            (47, 0, (-0.64, -0.02, 0.01))
        ),
        equal_to(obj=False),
        "recovery did not reject a repeated loop closure",
    )


def test_repeated_proximity_keeps_the_visual_reference_for_confirmation() -> (
    None
):
    """Preserve the global reference across an initially inconsistent scan."""
    reference = (7, 0, (-0.65, 0.02, 0.0))
    assert_that(
        References(
            (References((reference,)).retained((0, 20, (-0.62, 0.02, 0.09))),)
        ).confirmed((0, 20, (-0.64, 0.02, 0.05))),
        equal_to(obj=True),
        "the repeated scan did not preserve the visual reference",
    )
