import osmnx as ox
import random
import heapq
import math

G = None

# ==================================================
# STYLE FUNCTIONS
# ==================================================
def style_unvisited_edge(edge):
    G.edges[edge]["color"] = "gray"
    G.edges[edge]["alpha"] = 1
    G.edges[edge]["linewidth"] = 0.2

def style_visited_edge(edge):
    G.edges[edge]["color"] = "green"
    G.edges[edge]["alpha"] = 1
    G.edges[edge]["linewidth"] = 1

def style_active_edge(edge):
    G.edges[edge]["color"] = "red"
    G.edges[edge]["alpha"] = 1
    G.edges[edge]["linewidth"] = 1

def style_path_edge(edge):
    G.edges[edge]["color"] = "white"
    G.edges[edge]["alpha"] = 1
    G.edges[edge]["linewidth"] = 5


# ==================================================
# PLOT
# ==================================================
def plot_graph():
    ox.plot_graph(
        G,
        node_size=[G.nodes[node]["size"] for node in G.nodes],
        edge_color=[G.edges[edge]["color"] for edge in G.edges],
        edge_alpha=[G.edges[edge]["alpha"] for edge in G.edges],
        edge_linewidth=[G.edges[edge]["linewidth"] for edge in G.edges],
        node_color="white",
        bgcolor="black"
    )


# ==================================================
# HEURISTICS
# ==================================================
def manhattan_heuristic(G,node, dest, max_speed):
    x1, y1 = G.nodes[node]["x"], G.nodes[node]["y"]
    x2, y2 = G.nodes[dest]["x"], G.nodes[dest]["y"]

    dist_gradi = abs(x1 - x2) + abs(y1 - y2)
    distance_m = dist_gradi * 111320

    
    return distance_m / (max_speed/3.6)

def euclidean_heuristic(G,node, dest,max_speed):
    x1, y1 = G.nodes[node]["x"], G.nodes[node]["y"]
    x2, y2 = G.nodes[dest]["x"], G.nodes[dest]["y"]

    dist_gradi = math.sqrt((x1 - x2)**2 + (y1 - y2)**2)
    distance_m = dist_gradi * 111320

   
    return distance_m / (max_speed/3.6)

def haversine_heuristic(G,node, dest,max_speed):
    lat1 = math.radians(G.nodes[node]["y"])
    lon1 = math.radians(G.nodes[node]["x"])
    lat2 = math.radians(G.nodes[dest]["y"])
    lon2 = math.radians(G.nodes[dest]["x"])

    dlat = lat2 - lat1
    dlon = lon2 - lon1

    a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    R = 6371000
    distance_m = R * c

    
    return distance_m / (max_speed/3.6)

# ==================================================
# A*
# ==================================================
def astar(orig, dest, heuristic_func, max_speed):
    for node in G.nodes:
        G.nodes[node]["visited"] = False
        G.nodes[node]["distance"] = float("inf")
        G.nodes[node]["previous"] = None
        G.nodes[node]["size"] = 0

    for edge in G.edges:
        style_unvisited_edge(edge)

    G.nodes[orig]["distance"] = 0
    G.nodes[orig]["size"] = 50
    G.nodes[dest]["size"] = 50

    pq = [(0, orig)]
    step = 0

    while pq:
        _, node = heapq.heappop(pq)

        if node == dest:
            return step

        if G.nodes[node]["visited"]:
            continue

        G.nodes[node]["visited"] = True
        step += 1

        for edge in G.out_edges(node):
            if (edge[0], edge[1], 0) in G.edges:
                style_visited_edge((edge[0], edge[1], 0))
                neighbor = edge[1]
                weight = G.edges[(edge[0], edge[1], 0)]["weight"]

                tentative_g = G.nodes[node]["distance"] + weight

                if G.nodes[neighbor]["distance"] > tentative_g:
                    G.nodes[neighbor]["distance"] = tentative_g
                    G.nodes[neighbor]["previous"] = node

                    h = heuristic_func(G, neighbor, dest, max_speed)
                    f = tentative_g + h

                    heapq.heappush(pq, (f, neighbor))

                    for edge2 in G.out_edges(neighbor):
                        if (edge2[0], edge2[1], 0) in G.edges:
                            style_active_edge((edge2[0], edge2[1], 0))

    return None

# ==================================================
# RECONSTRUCT PATH
# ==================================================
def reconstruct_path(orig, dest, plot=False, algorithm=None):
    for edge in G.edges:
        style_unvisited_edge(edge)

    dist = 0
    speeds = []
    curr = dest

    while curr != orig:
        prev = G.nodes[curr]["previous"]
        dist += G.edges[(prev, curr, 0)]["length"]
        speeds.append(G.edges[(prev, curr, 0)]["maxspeed"])
        style_path_edge((prev, curr, 0))
        if prev is None:
            print("NO PATH FOUND")
            return
        
        style_path_edge((prev, curr, 0))



        if algorithm:
            G.edges[(prev, curr, 0)][f"{algorithm}_uses"] = (
                G.edges[(prev, curr, 0)].get(f"{algorithm}_uses", 0) + 1
            )

        curr = prev

    dist /= 1000


# ==================================================
# PREPARE GRAPH FOR ONE CITY
# ==================================================
def clean_maxspeed(raw_maxspeed, default=40):
    if raw_maxspeed is None:
        return default

    if isinstance(raw_maxspeed, list):
        values = []
        for item in raw_maxspeed:
            try:
                num = float(str(item).replace("km/h", "").replace("mph", "").strip())
                values.append(num)
            except:
                continue
        return max(values) if values else default

   
    if isinstance(raw_maxspeed, str):
        try:
            return float(raw_maxspeed.replace("km/h", "").replace("mph", "").strip())
        except:
            return default

    # if already numeric
    if isinstance(raw_maxspeed, (int, float)):
        return float(raw_maxspeed)

    return default

def prepare_graph(place_name):
    global G

    G = ox.graph_from_place(place_name, network_type="drive")

    max_graph_speed = 1

    for edge in G.edges:
        raw_maxspeed = G.edges[edge].get("maxspeed", 40)
        maxspeed = clean_maxspeed(raw_maxspeed, default=40)

        G.edges[edge]["maxspeed"] = maxspeed
        G.edges[edge]["weight"] = G.edges[edge]["length"] / (maxspeed / 3.6)

        if maxspeed > max_graph_speed:
            max_graph_speed = maxspeed

    G.graph["max_speed_graph"] = max_graph_speed

    for edge in G.edges:
        G.edges[edge]["dijkstra_uses"] = 0
        G.edges[edge]["astar_uses"] = 0

# ==================================================
# RUN A* FOR ONE CITY
# ==================================================
def run_astar_for_city(place_name, runs=10, plot_last=True):
    print("\n" + "=" * 55)
    print("CITY:", place_name)
    print("=" * 55)

    prepare_graph(place_name)
    max_speed_graph = G.graph["max_speed_graph"]

    print("Running A*")
    print("Nodes:", len(G.nodes))
    print("Edges:", len(G.edges))

    nodes = list(G.nodes)

    man_iters = []
    euc_iters = []
    hav_iters = []

    last_start = None
    last_end = None

    for i in range(runs):
        start = random.choice(nodes)
        end = random.choice(nodes)

        while end == start:
            end = random.choice(nodes)

        last_start = start
        last_end = end
        print(f"\nRun {i+1}")

        m = astar(start, end, manhattan_heuristic, max_speed_graph)
        e = astar(start, end, euclidean_heuristic, max_speed_graph)
        h = astar(start, end, haversine_heuristic, max_speed_graph)

        
        print("A*-Manhattan:", m)
        print("A*-Euclidean:", e)
        print("A*-Haversine:", h)

        if m is not None:
            man_iters.append(m)
        if e is not None:
            euc_iters.append(e)
        if h is not None:
            hav_iters.append(h)

        #only plot last one
        if plot_last and i == runs - 1:
            reconstruct_path(start, end, algorithm="astar")
            plot_graph()

    print("\nAverage iterations")

    if man_iters:
        print("A*-Manhattan:", sum(man_iters) / len(man_iters))
    else:
        print("A*-Manhattan: No valid path found")

    if euc_iters:
        print("A*-Euclidean:", sum(euc_iters) / len(euc_iters))
    else:
        print("A*-Euclidean: No valid path found")

    if hav_iters:
        print("A*-Haversine:", sum(hav_iters) / len(hav_iters))
    else:
        print("A*-Haversine: No valid path found")

    print("Done")

# ==================================================
# MAIN
# ==================================================
run_astar_for_city("Turin, Piedmont, Italy", runs=10, plot_last=True)
run_astar_for_city("Aosta, Aosta, Italy", runs=10, plot_last=True)