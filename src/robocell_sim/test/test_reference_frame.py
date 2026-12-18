"""Check reference frame evidence during recovery."""

from hamcrest import assert_that, equal_to
from robocell_sim.reference_frame import ReferenceFrame


def test_rejected_frame_cannot_add_a_confirmation() -> None:
    """A stable transform can persist after a rejected match."""
    assert_that(
        ReferenceFrame(17, (0, 0)).accepted(13),
        equal_to(obj=False),
        "recovery did not discard an unmatched frame",
    )


def test_repeated_match_timestamp_cannot_add_a_confirmation() -> None:
    """Each confirming observation must be newer than the last."""
    assert_that(
        ReferenceFrame(17, (0, 84)).accepted(17),
        equal_to(obj=False),
        "recovery did not discard a repeated match",
    )


def test_a_buffered_mapping_frame_cannot_confirm_post_impact_localization() -> (
    None
):
    """Ignore frames recorded before the mode acknowledgement."""
    assert_that(
        ReferenceFrame(11_832_000_000, (0, 22)).accepted(13_550_000_000),
        equal_to(obj=False),
        "recovery did not discard a frame from before the mode switch",
    )
