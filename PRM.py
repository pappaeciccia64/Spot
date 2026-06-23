# spotSDK/PRM.py

import time
import numpy as np
from sklearn.neighbors import NearestNeighbors
from easy_walk import check_line_of_sight
import heapq
from bosdyn.client.frame_helpers import get_a_tform_b, VISION_FRAME_NAME, BODY_FRAME_NAME
import movements
from scipy.spatial import cKDTree


def build_prm(pts, cells_fused, terrain_costs, robot_x, robot_y, goal_x, goal_y,
              radius=4.0, n_samples=150, k_neighbors=8):
    """
    Costruisce il grafo PRM tenendo conto sia degli ostacoli (cells_fused)
    che del disagio del terreno (terrain_costs).
    """
    dx = pts[:, 0] - robot_x
    dy = pts[:, 1] - robot_y
    dist = np.sqrt(dx ** 2 + dy ** 2)

    # Filtriamo solo le celle sicure (no_step passata) entro il raggio di competenza
    mask = (dist <= radius) & (cells_fused == 1)
    local_pts = pts[mask]
    local_costs = terrain_costs[mask]  #  Estraiamo anche i costi corrispondenti

    if len(local_pts) == 0:
        print("[PRM] Nessun punto libero nel raggio locale")
        # Ricordati di restituire 5 valori ora!
        return None, None, None, None, None

    # Campionamento spaziale
    if len(local_pts) > n_samples:
        idx = np.random.choice(len(local_pts), size=n_samples, replace=False)
        samples = local_pts[idx]
        sample_costs = local_costs[idx]  # Costi associati ai campioni scelti
    else:
        samples = local_pts.copy()
        sample_costs = local_costs.copy()

    # Creazione dei Nodi (prendiamo solo x, y di samples per il vstack 2D)
    nodes = np.vstack([
        np.array([[robot_x, robot_y]]),  # Start (index 0)
        np.array([[goal_x, goal_y]]),  # Goal (index 1)
        samples[:, :2]
    ])
    start_idx = 0
    goal_idx = 1

    # Creiamo l'array dei costi dei nodi:
    # Assegniamo temporaneamente costo 0.0 al punto esatto in cui si trova il robot
    # e al target (visto che non abbiamo il costo esatto pre-calcolato in quella singola cella,
    # ma il costo degli archi attorno farà il grosso del lavoro).
    node_costs = np.concatenate(([0.0, 0.0], sample_costs))

    edges = []
    nbrs = NearestNeighbors(n_neighbors=min(k_neighbors + 1, len(nodes))).fit(nodes)
    _, indices = nbrs.kneighbors(nodes)

    checked_pairs = set()

    # Build the spatial tree once for the whole map for Line of Sight
    tree = cKDTree(pts[:, :2])

    for i in range(len(nodes)):
        for j_idx in range(1, indices.shape[1]):
            j = indices[i, j_idx]
            if i == j:
                continue

            pair = (min(i, j), max(i, j))
            if pair in checked_pairs:
                continue
            checked_pairs.add(pair)

            x1, y1 = nodes[i]
            x2, y2 = nodes[j]

            # Il controllo ostacoli è qui! Se check_line_of_sight restituisce False,
            # l'arco NON viene creato, risultando in un costo infinito in Dijkstra.
            if check_line_of_sight(x1, y1, x2, y2, tree, cells_fused):
                edges.append((i, j))
                edges.append((j, i))

    # Restituiamo anche node_costs
    return nodes, edges, start_idx, goal_idx, node_costs


def plan_prm_dijkstra(nodes, edges, start_idx, goal_idx, node_costs):
    """
    Algoritmo di Dijkstra pesato. Il peso di un arco è la sua lunghezza reale in metri,
    moltiplicata per un fattore di penalità basato sulla pendenza e rugosità del terreno.
    """
    if nodes is None or edges is None:
        return None

    adj = {i: [] for i in range(len(nodes))}
    for i, j in edges:
        # Distanza euclidea standard
        dist_euclidea = np.linalg.norm(nodes[i] - nodes[j])

        # Novità: Calcoliamo il costo medio del terreno ai due capi dell'arco
        avg_terrain_cost = (node_costs[i] + node_costs[j]) / 2.0

        # Novità: Il peso reale per Dijkstra!
        w = dist_euclidea * (1.0 + avg_terrain_cost)

        adj[i].append((j, w))

    dist = {i: float('inf') for i in range(len(nodes))}
    prev = {i: None for i in range(len(nodes))}
    dist[start_idx] = 0.0

    pq = [(0.0, start_idx)]
    visited = set()

    while pq:
        d, u = heapq.heappop(pq)
        if u in visited:
            continue
        visited.add(u)

        if u == goal_idx:
            break

        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))

    if dist[goal_idx] == float('inf'):
        return None

    # Ricostruisci il path a ritroso
    path = []
    cur = goal_idx
    while cur is not None:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    return path


def follow_prm_path(path_indices, nodes, command_client, robot_state_client, step_pause=0.1):
    # la funzione accetta path_indices e la matrice nodes
    if path_indices is None or len(path_indices) < 2:
        return False

    for i in range(1, len(path_indices)):
        # Recuperiamo le coordinate reali del nodo target
        target_x, target_y = nodes[path_indices[i]]

        # Posizione attuale del robot
        transforms = robot_state_client.get_robot_state().kinematic_state.transforms_snapshot
        vision_tform_body = get_a_tform_b(transforms, VISION_FRAME_NAME, BODY_FRAME_NAME)
        robot_x = vision_tform_body.position.x
        robot_y = vision_tform_body.position.y

        dx = target_x - robot_x
        dy = target_y - robot_y
        dist = np.sqrt(dx ** 2 + dy ** 2)

        if dist < 0.05:
            continue

        # Calcolo rotazione
        target_yaw = np.arctan2(dy, dx)
        quat = vision_tform_body.rotation
        current_yaw = np.arctan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y ** 2 + quat.z ** 2)
        )
        dyaw = np.arctan2(np.sin(target_yaw - current_yaw),
                          np.cos(target_yaw - current_yaw))

        # Ruota sul posto orientandoti verso il prossimo waypoint
        ok_rot, _ = movements.relative_move(0, 0, dyaw, "vision",
                                            command_client, robot_state_client)
        if not ok_rot:
            return False

        # usiamo il frame "body" per muoverci in avanti lungo l'asse X del robot
        ok_move, _ = movements.relative_move(dist, 0, 0, "body",
                                             command_client, robot_state_client)
        if not ok_move:
            return False

        time.sleep(step_pause)

    return True