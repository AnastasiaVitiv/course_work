from uav_nav.cell_map import OccupancyGridMap


def make_grid(width, height, occupied=(), resolution=0.1, margin=0.0, unknown=()):
    data = [0] * (width * height)
    for col, row in unknown:
        data[row * width + col] = -1
    for col, row in occupied:
        data[row * width + col] = 100
    return OccupancyGridMap(data, width, height, resolution, 0.0, 0.0, inflation_radius=margin)
