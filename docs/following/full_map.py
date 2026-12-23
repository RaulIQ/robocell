"""Build a fixed occupancy map from the static simulation geometry."""

from nav_msgs.msg import OccupancyGrid

from docs.following.occlusion import fixture, walls
from docs.following.scenarios import Scenario, robot_origin


def occupancy(scenario: Scenario) -> OccupancyGrid:
    model = fixture(scenario)
    west, east, south, north = model.numeric("prop_bounds").data
    boxes = walls(model)
    spacing = 0.05
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = spacing
    grid.info.width = round((east - west) / spacing)
    grid.info.height = round((north - south) / spacing)
    x, y, _ = robot_origin(scenario)
    grid.info.origin.position.x = west - x
    grid.info.origin.position.y = south - y
    grid.info.origin.orientation.w = 1.0
    grid.data = [
        100
        if any(
            min(u + spacing, right) - max(u, left) > 1e-9
            and min(v + spacing, top) - max(v, bottom) > 1e-9
            for left, right, bottom, top in boxes
        )
        else 0
        for row in range(grid.info.height)
        for v in (south + row * spacing,)
        for column in range(grid.info.width)
        for u in (west + column * spacing,)
    ]
    return grid
