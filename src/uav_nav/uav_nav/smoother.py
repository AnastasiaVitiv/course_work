import math


def smooth_path(path, grid, mode="until_converged"):
    if len(path) <= 2 or mode == "none":
        return list(path)
    current = list(path)
    while True:
        simplified = [current[0]]
        i = 0
        while i < len(current) - 1:
            j = len(current) - 1
            while j > i + 1 and not grid.line_of_sight(current[i], current[j]):
                j -= 1
            simplified.append(current[j])
            i = j
        if mode == "one_pass" or len(simplified) == len(current):
            return simplified
        current = simplified


def count_turns(path, threshold_deg=10.0):
    turns = 0
    for a, b, c in zip(path, path[1:], path[2:]):
        if a == b or b == c:
            continue
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        angle = abs(math.degrees(math.atan2(math.sin(h2 - h1), math.cos(h2 - h1))))
        if angle >= threshold_deg:
            turns += 1
    return turns
