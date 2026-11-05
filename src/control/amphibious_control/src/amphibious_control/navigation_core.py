import heapq
import math


class CommandMux:
    def __init__(self, timeout=0.3, manual_hold=1.0):
        self.timeout, self.manual_hold = timeout, manual_hold
        self.commands = {}
        self.auto_permission = (False, -float('inf'))
        self.manual_until = -float('inf')
        self.last_stamp = None

    def receive(self, source, now, stamp, linear, angular):
        if source not in ('manual', 'auto'):
            return False
        if not all(math.isfinite(value) for value in (now, stamp, linear, angular)):
            self.commands.pop(source, None)
            return False
        self.commands[source] = (now, stamp, linear, angular)
        if source == 'manual':
            self.manual_until = now + self.manual_hold
            self.commands.pop('auto', None)
        return True

    def select(self, now, stamp):
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.commands.clear()
            self.auto_permission = (False, -float('inf'))
        self.last_stamp = stamp
        source = 'manual' if now < self.manual_until else 'auto'
        if source == 'auto' and not (self.auto_permission[0] and 0 <= now - self.auto_permission[1] < 0.3):
            self.commands.pop('auto', None)
            return None, 'idle'
        command = self.commands.get(source)
        if command is None or not (0 <= now - command[0] <= self.timeout and 0 <= stamp - command[1] <= self.timeout):
            return None, source if source == 'manual' else 'idle'
        return command, source


class FlatGrid:
    def __init__(self, resolution=0.15, size=20.0, radius=0.38, floor_z=-0.2652,
                 floor_tolerance=0.04, obstacle_min=0.07, obstacle_max=0.7, ttl=30.0):
        values = (resolution, size, radius, floor_tolerance, obstacle_min, obstacle_max, ttl)
        if not all(math.isfinite(value) and value > 0 for value in values) or not math.isfinite(floor_z):
            raise ValueError('Invalid grid limits')
        if size / resolution > 400 or radius > size / 4 or floor_tolerance >= obstacle_min or obstacle_min >= obstacle_max:
            raise ValueError('Invalid footprint, height bands, or grid size')
        self.resolution, self.width = resolution, int(math.ceil(size / resolution))
        self.origin = (-self.width * resolution / 2, -self.width * resolution / 2)
        self.radius, self.floor_z = radius, floor_z
        self.floor_tolerance, self.obstacle_min, self.obstacle_max = floor_tolerance, obstacle_min, obstacle_max
        self.ttl = ttl
        self.support, self.obstacles = {}, {}
        extent = int(math.ceil(radius / resolution))
        self.footprint = [(dx, dy) for dx in range(-extent, extent + 1) for dy in range(-extent, extent + 1)
                          if math.hypot(dx, dy) * resolution <= radius + resolution * math.sqrt(2) / 2]

    def cell(self, point):
        return tuple(int(math.floor((value - origin) / self.resolution)) for value, origin in zip(point[:2], self.origin))

    def center(self, cell):
        return tuple(origin + (value + 0.5) * self.resolution for value, origin in zip(cell, self.origin))

    def inside(self, cell):
        return all(0 <= value < self.width for value in cell)

    def recenter(self, position):
        center = tuple(origin + self.width * self.resolution / 2 for origin in self.origin)
        if max(abs(value - origin) for value, origin in zip(position[:2], center)) < self.width * self.resolution / 4:
            return False
        shift = tuple(int(round((value - origin) / self.resolution)) for value, origin in zip(position[:2], center))
        self.origin = tuple(origin + delta * self.resolution for origin, delta in zip(self.origin, shift))
        def shifted(cells):
            result = {}
            for cell, stamp in cells.items():
                moved = (cell[0] - shift[0], cell[1] - shift[1])
                if self.inside(moved):
                    result[moved] = stamp
            return result
        self.support, self.obstacles = shifted(self.support), shifted(self.obstacles)
        return True

    def observe(self, points, now):
        for point in points:
            if len(point) < 3 or not all(math.isfinite(value) for value in point[:3]):
                continue
            cell = self.cell(point)
            if not self.inside(cell):
                continue
            height = point[2] - self.floor_z
            if abs(height) <= self.floor_tolerance:
                self.support[cell] = now
            elif self.obstacle_min <= height <= self.obstacle_max:
                self.obstacles[cell] = now
        self.support = {cell: stamp for cell, stamp in self.support.items() if 0 <= now - stamp <= self.ttl}
        self.obstacles = {cell: stamp for cell, stamp in self.obstacles.items() if 0 <= now - stamp <= self.ttl}

    def navigable(self, now):
        supported = {cell for cell, stamp in self.support.items() if 0 <= now - stamp <= self.ttl}
        obstacles = {cell for cell, stamp in self.obstacles.items() if 0 <= now - stamp <= self.ttl}
        return {cell for cell in supported if all((cell[0] + dx, cell[1] + dy) in supported
                and (cell[0] + dx, cell[1] + dy) not in obstacles for dx, dy in self.footprint)}

    def plan(self, start, goal, free):
        first, last = self.cell(start), self.cell(goal)
        if first not in free or last not in free:
            return []
        queue, costs, parent = [(0.0, first)], {first: 0.0}, {}
        visited = set()
        while queue:
            _, current = heapq.heappop(queue)
            if current in visited:
                continue
            if current == last:
                path = [current]
                while current in parent:
                    current = parent[current]
                    path.append(current)
                return [tuple(start[:2])] + [self.center(cell) for cell in reversed(path)][1:] + [tuple(goal[:2])]
            visited.add(current)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                neighbor = (current[0] + dx, current[1] + dy)
                if neighbor not in free or (dx and dy and ((current[0] + dx, current[1]) not in free or (current[0], current[1] + dy) not in free)):
                    continue
                cost = costs[current] + math.hypot(dx, dy)
                if cost < costs.get(neighbor, float('inf')):
                    costs[neighbor], parent[neighbor] = cost, current
                    heapq.heappush(queue, (cost + math.dist(neighbor, last), neighbor))
        return []

    def segment_clear(self, first, last, free):
        length = math.dist(first[:2], last[:2])
        steps = max(1, int(math.ceil(length / (self.resolution / 3))))
        return all(self.cell((first[0] + (last[0] - first[0]) * index / steps,
                              first[1] + (last[1] - first[1]) * index / steps)) in free for index in range(steps + 1))



class SpatialProgress:
    def __init__(self, timeout=60.0, cell_size=0.25):
        if not all(math.isfinite(value) and value > 0 for value in (timeout, cell_size)):
            raise ValueError('Invalid spatial progress limits')
        self.timeout, self.cell_size = timeout, cell_size
        self.reset(0.0)

    def reset(self, now):
        self.visited = set()
        self.last_progress = now

    def observe(self, position, now):
        if not all(math.isfinite(value) for value in (*position[:2], now)) or now < self.last_progress:
            raise ValueError('Invalid spatial progress observation')
        cell = tuple(int(math.floor(value / self.cell_size)) for value in position[:2])
        if cell not in self.visited:
            self.visited.add(cell)
            self.last_progress = now
        if now - self.last_progress > self.timeout:
            raise ValueError('No new ground explored; possible local cycling or insufficient sensor support')


class GoalExplorer:
    def __init__(self, grid, approach_radius=1.5):
        self.grid = grid
        self.approach_radius = approach_radius
        self.visited = []
        self.active_goal = None
        self.active_subgoal = None
        extent = int(math.ceil((grid.radius + 0.35) / grid.resolution))
        self.probes = [(dx, dy) for dx in range(-extent, extent + 1) for dy in range(-extent, extent + 1)
                       if grid.radius < math.hypot(dx, dy) * grid.resolution <= grid.radius + 0.35]

    def reset(self):
        self.visited.clear()
        self.active_goal = None
        self.active_subgoal = None

    def mark_visited(self, point, now):
        self.active_subgoal = None
        self.visited.append((tuple(point), now))
        self.visited = self.visited[-200:]

    def choose(self, position, goal, free, now):
        if tuple(goal) != self.active_goal:
            self.reset()
            self.active_goal = tuple(goal)
        grid = self.grid
        first = grid.cell(position)
        if first not in free:
            return [], 'BLOCKED', 'Robot footprint lacks fresh supported free space'
        direct = grid.plan(position, goal, free)
        if direct:
            self.active_subgoal = None
            return direct, 'GOAL', 'Following known route to requested goal'
        queue, costs, parent = [(0.0, first)], {first: 0.0}, {}
        while queue:
            cost, cell = heapq.heappop(queue)
            if cost != costs[cell]:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                neighbor = (cell[0] + dx, cell[1] + dy)
                if neighbor not in free or (dx and dy and ((cell[0] + dx, cell[1]) not in free or (cell[0], cell[1] + dy) not in free)):
                    continue
                candidate = cost + math.hypot(dx, dy) * grid.resolution
                if candidate < costs.get(neighbor, float('inf')):
                    costs[neighbor], parent[neighbor] = candidate, cell
                    heapq.heappush(queue, (candidate, neighbor))

        def route(cell, endpoint):
            cells = [cell]
            while cell in parent:
                cell = parent[cell]
                cells.append(cell)
            return [tuple(position[:2])] + [grid.center(item) for item in reversed(cells)][1:] + [tuple(endpoint)]

        last = grid.cell(goal)
        if last in costs:
            self.active_subgoal = None
            return route(last, goal), 'GOAL', 'Following known route to requested goal'
        obstacles = {cell for cell, stamp in grid.obstacles.items() if 0 <= now - stamp <= grid.ttl}
        supported = {cell for cell, stamp in grid.support.items() if 0 <= now - stamp <= grid.ttl}
        occupied = last in obstacles or (last in supported and any((last[0] + dx, last[1] + dy) in obstacles for dx, dy in grid.footprint))
        if occupied:
            candidates = [cell for cell in costs if math.dist(grid.center(cell), goal) <= self.approach_radius]
            if candidates:
                selected = min(candidates, key=lambda cell: (math.dist(grid.center(cell), goal), costs[cell]))
                self.active_subgoal = None
                return route(selected, grid.center(selected)), 'APPROACH', 'Requested goal is obstacle-blocked; approaching a reachable safe stand-off point'
        supported = {cell for cell, stamp in grid.support.items() if 0 <= now - stamp <= grid.ttl}
        if self.active_subgoal is not None:
            retained = grid.plan(position, self.active_subgoal, free)
            if retained:
                return retained, 'EXPLORE', 'Retaining safe observation subgoal until arrival'
            self.active_subgoal = None
        candidates = []
        for cell in costs:
            point = grid.center(cell)
            if math.dist(point, position[:2]) < 0.25 or any(math.dist(point, visited) < 0.45 for visited, _ in self.visited):
                continue
            unknown = sum((cell[0] + dx, cell[1] + dy) not in supported and
                          (cell[0] + dx, cell[1] + dy) not in obstacles for dx, dy in self.probes)
            if unknown >= 3:
                score = math.dist(point, goal) + 0.35 * costs[cell] - min(unknown, 20) * 0.01
                candidates.append((score, cell))
        if not candidates:
            return [], 'BLOCKED', 'No reachable observation frontier; waiting for new support observations, not driving into unknown'
        _, selected = min(candidates)
        self.active_subgoal = grid.center(selected)
        return route(selected, self.active_subgoal), 'EXPLORE', 'Moving toward goal-directed observation frontier in known safe terrain'


def track_path(position, yaw, path, grid, free, max_linear=0.15, max_angular=0.4, tolerance=0.12):
    if not path or not all(math.isfinite(value) for value in (*position[:2], yaw)):
        return 0.0, 0.0, False
    distance = math.dist(position[:2], path[-1])
    if distance <= tolerance:
        return 0.0, 0.0, True
    nearest = min(range(len(path)), key=lambda index: math.dist(position[:2], path[index]))
    target = path[nearest]
    for candidate in path[nearest:]:
        if not grid.segment_clear(position, candidate, free):
            break
        target = candidate
        if math.dist(position[:2], candidate) >= 0.3:
            break
    if not grid.segment_clear(position, target, free):
        return 0.0, 0.0, False
    angle = math.atan2(target[1] - position[1], target[0] - position[0]) - yaw
    angle = math.atan2(math.sin(angle), math.cos(angle))
    angular = max(-max_angular, min(max_angular, 1.5 * angle))
    linear = min(max_linear, 0.6 * distance) * max(0.0, math.cos(angle)) if abs(angle) < 0.4 else 0.0
    return linear, angular, False
