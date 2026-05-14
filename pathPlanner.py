# Import any libraries required

# AERO60492 AMR Coursework 2 - Path Planning
#
# This file implements the A* algorithm for a 2D occupancy grid.
# Constraints from the coursework:
# - No additional libraries are imported.
# - Motion is restricted to four directions only.
# - Each move has cost 1.
# - The heuristic uses Euclidean distance to the goal.
# - The returned path is a list of (col, row) coordinates from start to goal.


def heuristic(cell, goal):
    """
    Euclidean-distance heuristic h(n).
    No extra library is used, so square-root is calculated with **0.5.
    """
    dx = goal[0] - cell[0]
    dy = goal[1] - cell[1]
    return (dx * dx + dy * dy) ** 0.5


def inside_grid(cell, col_count, row_count):
    """
    Check whether a cell lies inside the grid boundaries.
    """
    col, row = cell
    return 0 <= col < col_count and 0 <= row < row_count


def is_free(cell, grid):
    """
    A free cell has value 1 in the occupancy grid.
    A blocked cell has value 0.
    """
    col, row = cell
    return grid[col][row] == 1


def get_neighbours(cell, grid):
    """
    Return valid four-connected neighbours only:
    left, right, up, down.
    """
    col_count = len(grid)
    row_count = len(grid[0])

    col, row = cell
    candidate_cells = [
        (col - 1, row),
        (col + 1, row),
        (col, row - 1),
        (col, row + 1),
    ]

    neighbours = []
    for neighbour in candidate_cells:
        if inside_grid(neighbour, col_count, row_count) and is_free(neighbour, grid):
            neighbours.append(neighbour)

    return neighbours


def reconstruct_path(parent_map, start, goal):
    """
    Rebuild the final path by tracing parents backwards from the goal
    to the start, then reversing the result.
    """
    path = [goal]
    current = goal

    while current != start:
        current = parent_map[current]
        path.append(current)

    path.reverse()
    return path


def get_best_open_node(open_list, g_cost, goal):
    """
    Select the node in the open list with the lowest f(n)=g(n)+h(n).

    Tie-break:
    1) lower f(n)
    2) lower h(n)
    This gives deterministic behaviour and usually slightly cleaner paths.
    """
    best_node = open_list[0]
    best_h = heuristic(best_node, goal)
    best_f = g_cost[best_node] + best_h

    for node in open_list[1:]:
        node_h = heuristic(node, goal)
        node_f = g_cost[node] + node_h

        if node_f < best_f or (node_f == best_f and node_h < best_h):
            best_node = node
            best_h = node_h
            best_f = node_f

    return best_node


# DO NOT EDIT THIS FUNCTION DECLARATION
def do_a_star(grid, start, end, display_message):
    """
    Main A* search function called by the GUI.

    Parameters:
        grid : occupancy grid with grid[col][row]
               1 = free cell, 0 = obstacle
        start : (col, row)
        end   : (col, row)
        display_message : callback for GUI debug/info messages

    Returns:
        List of (col, row) coordinates from start to end.
        Returns [] if no valid path exists.
    """
    col_count = len(grid)
    row_count = len(grid[0])

    # Basic validation keeps the function robust inside the GUI framework.
    # invalid start/goal or blocked start/goal immediately makes path planning impossible
    if not inside_grid(start, col_count, row_count):
        display_message("Start is outside the grid")
        return []

    if not inside_grid(end, col_count, row_count):
        display_message("Goal is outside the grid")
        return []

    if not is_free(start, grid):
        display_message("Start lies on an obstacle")
        return []

    if not is_free(end, grid):
        display_message("Goal lies on an obstacle")
        return []

    # Trivial case: start already equals goal.
    if start == end:
        display_message("Start equals goal")
        return [start]

    # Open list stores frontier nodes still to be explored.
    # Closed set stores nodes already expanded.
    open_list = [start]
    open_lookup = {start}
    closed_set = set()

    # g_cost[n] is the known path cost from start to node n.
    # parent_map is used to reconstruct the final route.
    g_cost = {start: 0}
    parent_map = {}

    while len(open_list) > 0:
        current = get_best_open_node(open_list, g_cost, end)

        # Goal reached: reconstruct the full path from start to goal.
        if current == end:
            path = reconstruct_path(parent_map, start, end)
            display_message("Path found with {} nodes".format(len(path)))
            return path

        open_list.remove(current)
        open_lookup.remove(current)
        closed_set.add(current)

        neighbours = get_neighbours(current, grid)

        for neighbour in neighbours:
            if neighbour in closed_set:
                continue

            # All allowed moves cost 1 under the coursework motion model.
            tentative_g = g_cost[current] + 1

            # Add newly discovered nodes to the open list.
            if neighbour not in open_lookup:
                open_list.append(neighbour)
                open_lookup.add(neighbour)

            # If this route to the neighbour is not better, ignore it.
            elif tentative_g >= g_cost.get(neighbour, float("inf")):
                continue

            # This is the best route found so far to this neighbour.
            parent_map[neighbour] = current
            g_cost[neighbour] = tentative_g

    # If the open list becomes empty, the search exhausted all reachable cells.
    display_message("No valid path could be found")
    return []


# end of file