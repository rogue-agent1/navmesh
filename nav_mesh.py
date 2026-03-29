#!/usr/bin/env python3
"""Navigation mesh — polygon-based AI pathfinding."""
import math, heapq, sys

class NavPoly:
    def __init__(self, pid, vertices, neighbors=None):
        self.id = pid; self.vertices = vertices; self.neighbors = neighbors or []
        cx = sum(v[0] for v in vertices) / len(vertices)
        cy = sum(v[1] for v in vertices) / len(vertices)
        self.center = (cx, cy)
    def contains(self, x, y):
        n = len(self.vertices); inside = False
        j = n - 1
        for i in range(n):
            xi, yi = self.vertices[i]; xj, yj = self.vertices[j]
            if ((yi > y) != (yj > y)) and (x < (xj - xi) * (y - yi) / (yj - yi) + xi):
                inside = not inside
            j = i
        return inside

class NavMesh:
    def __init__(self):
        self.polys = {}
    def add_poly(self, poly): self.polys[poly.id] = poly
    def find_poly(self, x, y):
        for p in self.polys.values():
            if p.contains(x, y): return p
        return None
    def find_path(self, start, goal):
        start_poly = self.find_poly(*start); goal_poly = self.find_poly(*goal)
        if not start_poly or not goal_poly: return None
        if start_poly.id == goal_poly.id: return [start, goal]
        open_set = [(0, start_poly.id)]; came_from = {}; g = {start_poly.id: 0}
        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal_poly.id:
                path = [goal]; n = current
                while n in came_from: n = came_from[n]; path.append(self.polys[n].center)
                path.append(start); return list(reversed(path))
            for nb_id in self.polys[current].neighbors:
                nb = self.polys[nb_id]
                d = math.dist(self.polys[current].center, nb.center)
                new_g = g[current] + d
                if new_g < g.get(nb_id, float('inf')):
                    g[nb_id] = new_g; came_from[nb_id] = current
                    h = math.dist(nb.center, goal_poly.center)
                    heapq.heappush(open_set, (new_g + h, nb_id))
        return None

if __name__ == "__main__":
    mesh = NavMesh()
    mesh.add_poly(NavPoly(0, [(0,0),(50,0),(50,50),(0,50)], [1]))
    mesh.add_poly(NavPoly(1, [(50,0),(100,0),(100,50),(50,50)], [0,2]))
    mesh.add_poly(NavPoly(2, [(50,50),(100,50),(100,100),(50,100)], [1,3]))
    mesh.add_poly(NavPoly(3, [(0,50),(50,50),(50,100),(0,100)], [2]))
    path = mesh.find_path((10, 10), (90, 90))
    print(f"NavMesh path: {len(mesh.polys)} polygons")
    if path:
        print(f"Path ({len(path)} waypoints):")
        for p in path: print(f"  ({p[0]:.0f}, {p[1]:.0f})")
