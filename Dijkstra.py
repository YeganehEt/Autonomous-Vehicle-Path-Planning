#The script loads a driving network from OpenStreetMap (using osmnx), sets each edge’s travel time as its 
#weight (length / maxspeed), runs a Dijkstra shortest-path search (using heapq) between two randomly chosen nodes, 
#styles edges/nodes for visualization while the algorithm runs, reconstructs the found path, increments an 
#edge usage counter (dijkstra_uses) for the path, and finally draws a graph visualization showing visited/active/path 
#edges. The graph object G is a global osmnx MultiDiGraph.

import osmnx as ox
import random
import heapq

import re

def clean_maxspeed(value, default=40):
    if value is None:
        return default

    if isinstance(value, list):
        numbers = []
        for item in value:
            if str(item).lower() == "walk":
                numbers.append(1)
            else:
                m = re.search(r"\d+", str(item))
                if m:
                    numbers.append(int(m.group()))
        return min(numbers) if numbers else default

    text = str(value).lower()
    if text == "walk":
        return 1

    m = re.search(r"\d+", text)
    return int(m.group()) if m else default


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

def plot_graph():
    ox.plot_graph(
        G,
        node_size =  [ G.nodes[node]["size"] for node in G.nodes ],
        edge_color = [ G.edges[edge]["color"] for edge in G.edges ],
        edge_alpha = [ G.edges[edge]["alpha"] for edge in G.edges ],
        edge_linewidth = [ G.edges[edge]["linewidth"] for edge in G.edges ],
        node_color = "white",
        bgcolor = "black"
    )

def dijkstra(orig, dest, plot=False):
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
            print("Iterations:", step)
            return step 
        
        if G.nodes[node]["visited"]: continue
        G.nodes[node]["visited"] = True

        for edge in G.out_edges(node):
            style_visited_edge((edge[0], edge[1], 0))
            neighbor = edge[1]
            weight = G.edges[(edge[0], edge[1], 0)]["weight"]

            if G.nodes[neighbor]["distance"] > G.nodes[node]["distance"] + weight:
                G.nodes[neighbor]["distance"] = G.nodes[node]["distance"] + weight
                G.nodes[neighbor]["previous"] = node
                
                heapq.heappush(pq, (G.nodes[neighbor]["distance"], neighbor))
                
                for edge2 in G.out_edges(neighbor):
                    style_active_edge((edge2[0], edge2[1], 0))
        step += 1
    return step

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
            G.edges[(prev, curr, 0)][f"{algorithm}_uses"] = G.edges[(prev, curr, 0)].get(f"{algorithm}_uses", 0) + 1
        curr = prev
    dist /= 1000

#place_name = "Turin, Piedmont, Italy"
place_name = "Aosta, Aosta, Italy"
G = ox.graph_from_place(place_name, network_type="drive")

for edge in G.edges:
    raw_maxspeed = G.edges[edge].get("maxspeed", 40)
    maxspeed = clean_maxspeed(raw_maxspeed, default=40)

    G.edges[edge]["maxspeed"] = maxspeed
    G.edges[edge]["weight"] = G.edges[edge]["length"] / maxspeed


for edge in G.edges:
    G.edges[edge]["dijkstra_uses"] = 0


print("Running Dijkstra");
print("Nodes: ", len(G.nodes))
print("Edges: ", len(G.edges))

def run_dijkstra_analysis():
    global G

    cities = ["Turin, Piedmont, Italy", "Aosta, Aosta, Italy"]

    for place_name in cities:
        print("\n" + "=" * 55)
        print("CITY:", place_name)
        print("=" * 55)

        G = ox.graph_from_place(place_name, network_type="drive")

        for edge in G.edges:
            raw_maxspeed = G.edges[edge].get("maxspeed", 40)
            maxspeed = clean_maxspeed(raw_maxspeed, default=40)

            G.edges[edge]["maxspeed"] = maxspeed
            G.edges[edge]["weight"] = G.edges[edge]["length"] / (maxspeed / 3.6)

        for edge in G.edges:
            G.edges[edge]["dijkstra_uses"] = 0

        print("Running Dijkstra")
        print("Nodes:", len(G.nodes))
        print("Edges:", len(G.edges))

        nodes = list(G.nodes)
        iterations = []

        last_start = None
        last_end = None

        for i in range(10):
            start = random.choice(nodes)
            end = random.choice(nodes)

            while end == start:
                end = random.choice(nodes)

            last_start = start
            last_end = end

            print(f"\nRun {i+1}")
            it = dijkstra(start, end)
            print("Dijkstra:", it)

            if it is not None:
                iterations.append(it)

        if last_start is not None and last_end is not None:
            dijkstra(last_start, last_end)
            reconstruct_path(last_start, last_end, algorithm="dijkstra")
            plot_graph()

        print("\nAverage iterations")
        if iterations:
            print("Dijkstra:", sum(iterations) / len(iterations))
        else:
            print("Dijkstra: No valid path found")

        print("Done")
        
if __name__ == "__main__":
    run_dijkstra_analysis()