from flask import Flask, request, jsonify
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import time
import math
import os
from typing import List, Dict, Any, Optional
import logging
from flask_cors import CORS

app = Flask(__name__)
CORS(app)

# Configuration
MAX_MATRIX_SIZE = int(os.getenv('MAX_MATRIX_SIZE', '200'))
SERVICE_VERSION = "1.0.0"

# Set up logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

class VRPInputError(Exception):
    pass

def validate_vrp_input(data: Dict[str, Any]) -> None:
    """Validate VRP input data"""
    # Check required fields
    if 'distance_matrix' not in data:
        raise VRPInputError("Missing required field: distance_matrix")
    if 'vehicle_number' not in data:
        raise VRPInputError("Missing required field: vehicle_number")
    if 'vehicle_capacity' not in data:
        raise VRPInputError("Missing required field: vehicle_capacity")
    
    distance_matrix = data['distance_matrix']
    vehicle_number = data['vehicle_number']
    vehicle_capacity = data['vehicle_capacity']
    
    # Validate matrix
    if not isinstance(distance_matrix, list) or not distance_matrix:
        raise VRPInputError("distance_matrix must be a non-empty list")
    
    n = len(distance_matrix)
    if n > MAX_MATRIX_SIZE:
        raise VRPInputError(f"Matrix size {n} exceeds maximum allowed size {MAX_MATRIX_SIZE}")
    
    for i, row in enumerate(distance_matrix):
        if not isinstance(row, list) or len(row) != n:
            raise VRPInputError(f"distance_matrix must be square NxN, row {i} has length {len(row)}")
        for j, val in enumerate(row):
            if not isinstance(val, (int, float)) or val < 0:
                raise VRPInputError(f"distance_matrix[{i}][{j}] must be non-negative number")
    
    # Validate vehicle parameters
    if not isinstance(vehicle_number, int) or vehicle_number <= 0:
        raise VRPInputError("vehicle_number must be a positive integer")
    
    if not isinstance(vehicle_capacity, (int, float)) or vehicle_capacity <= 0:
        raise VRPInputError("vehicle_capacity must be a positive number")
    
    # Validate clients if provided
    if 'clients' in data and data['clients']:
        clients = data['clients']
        if len(clients) != n:
            raise VRPInputError(f"clients list length {len(clients)} must match matrix size {n}")
        
        for i, client in enumerate(clients):
            if 'id' not in client:
                raise VRPInputError(f"Client {i} missing 'id' field")
            if client['id'] < 0 or client['id'] >= n:
                raise VRPInputError(f"Client id {client['id']} out of range [0, {n-1}]")
    
    # Validate depot index
    depot_index = data.get('depot_index', 0)
    if depot_index < 0 or depot_index >= n:
        raise VRPInputError(f"depot_index {depot_index} out of range [0, {n-1}]")
    
    # Validate indexing
    indexing = data.get('indexing', 'zero')
    if indexing not in ['zero', 'one']:
        raise VRPInputError("indexing must be 'zero' or 'one'")

def convert_indexing(nodes: List[int], indexing: str, to_internal: bool = True) -> List[int]:
    """Convert between external and internal indexing"""
    if indexing == 'zero':
        return nodes
    
    if to_internal:
        return [node - 1 for node in nodes]
    else:
        return [node + 1 for node in nodes]

def create_distance_callback(manager, routing, distance_matrix):
    """Create distance callback function"""
    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return int(distance_matrix[from_node][to_node] * 1000)  # Scale to integers
    return distance_callback

def create_demand_callback(manager, demands):
    """Create demand callback function"""
    def demand_callback(from_index):
        from_node = manager.IndexToNode(from_index)
        return int(demands[from_node] * 1000)  # Scale to integers
    return demand_callback

def create_time_callback(manager, distance_matrix, service_times, speeds=None):
    """Create time callback function for time windows"""
    if speeds is None:
        speeds = [1] * len(distance_matrix)  # Default speed of 1
    
    def time_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        travel_time = distance_matrix[from_node][to_node] / speeds[from_node]
        service_time = service_times[from_node] if from_node != to_node else 0
        return int((travel_time + service_time) * 1000)  # Scale to integers
    return time_callback

@app.route('/healthz', methods=['GET'])
def health():
    return jsonify({"status": "ok", "version": SERVICE_VERSION})

@app.route('/version', methods=['GET'])
def version():
    import ortools
    return jsonify({
        "service_version": SERVICE_VERSION,
        "ortools_version": ortools.__version__,
        "python_version": "3.11+"
    })

@app.route('/solve_vrp', methods=['POST'])
def solve_vrp():
    start_time = time.time()
    
    try:
        req = request.get_json(force=True)
        if not req:
            return jsonify({"error": "Empty JSON body"}), 400
        
        # Validate input
        validate_vrp_input(req)
        
        # Extract parameters
        distance_matrix = req['distance_matrix']
        vehicle_number = req['vehicle_number']
        vehicle_capacity = req['vehicle_capacity']
        depot_index = req.get('depot_index', 0)
        indexing = req.get('indexing', 'zero')
        time_window_mode = req.get('time_window_mode', False)
        service_times_included = req.get('service_times_included', False)
        random_seed = req.get('random_seed', 42)
        max_time_seconds = req.get('max_time_seconds', 10)
        first_solution_strategy = req.get('first_solution_strategy', 'PATH_CHEAPEST_ARC')
        local_search_metaheuristic = req.get('local_search_metaheuristic')
        return_full_routes = req.get('return_full_routes', True)
        
        # Convert indexing if needed
        if indexing == 'one':
            depot_index = depot_index - 1
        
        n = len(distance_matrix)
        
        # Extract client data
        clients = req.get('clients', [])
        demands = [0.0] * n
        service_times = [0.0] * n
        time_windows = [(0, 24 * 3600)] * n  # Default wide windows
        
        if clients:
            for client in clients:
                idx = client['id']
                if indexing == 'one':
                    idx = idx - 1
                if 'demand' in client:
                    demands[idx] = client['demand']
                if 'service' in client:
                    service_times[idx] = client['service']
                if 'tw_start' in client and 'tw_end' in client:
                    time_windows[idx] = (client['tw_start'], client['tw_end'])
        
        # Create routing index manager
        manager = pywrapcp.RoutingIndexManager(
            n, vehicle_number, depot_index
        )
        
        # Create routing model
        routing = pywrapcp.RoutingModel(manager)
        
        # Add distance dimension
        distance_callback = create_distance_callback(manager, routing, distance_matrix)
        transit_callback_index = routing.RegisterTransitCallback(distance_callback)
        routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)
        
        # Add capacity dimension
        demand_callback = create_demand_callback(manager, demands)
        demand_callback_index = routing.RegisterUnaryTransitCallback(demand_callback)
        routing.AddDimensionWithVehicleCapacity(
            demand_callback_index,
            0,  # null capacity slack
            [int(vehicle_capacity * 1000)] * vehicle_number,  # vehicle capacities
            True,  # start cumul to zero
            'Capacity'
        )
        
        # Add time dimension if time windows are enabled
        if time_window_mode:
            time_callback = create_time_callback(manager, distance_matrix, service_times)
            time_callback_index = routing.RegisterTransitCallback(time_callback)
            routing.AddDimension(
                time_callback_index,
                24 * 3600 * 1000,  # allow waiting time
                24 * 3600 * 1000,  # maximum time per vehicle
                False,  # Don't force start cumul to zero
                'Time'
            )
            time_dimension = routing.GetDimensionOrDie('Time')
            
            # Add time window constraints
            for node_idx in range(n):
                index = manager.NodeToIndex(node_idx)
                if node_idx != depot_index:  # Don't constrain depot
                    time_dimension.CumulVar(index).SetRange(
                        int(time_windows[node_idx][0] * 1000),
                        int(time_windows[node_idx][1] * 1000)
                    )
        
        # Set search parameters
        search_parameters = pywrapcp.DefaultRoutingSearchParameters()
        search_parameters.first_solution_strategy = getattr(
            routing_enums_pb2.FirstSolutionStrategy, first_solution_strategy
        )
        
        if local_search_metaheuristic:
            search_parameters.local_search_metaheuristic = getattr(
                routing_enums_pb2.LocalSearchMetaheuristic, local_search_metaheuristic
            )
        
        search_parameters.time_limit.seconds = max_time_seconds
        search_parameters.log_search = False
        search_parameters.random_seed = random_seed
        
        # Solve the problem
        solution = routing.SolveWithParameters(search_parameters)
        
        # Extract solution
        if not solution:
            return jsonify({
                "status": "infeasible",
                "reason": "No solution found within constraints"
            }), 200
        
        routes = []
        total_distance = 0.0
        total_load = 0.0
        
        for vehicle_id in range(vehicle_number):
            index = routing.Start(vehicle_id)
            route_path = []
            route_distance = 0.0
            route_load = 0.0
            
            while not routing.IsEnd(index):
                node_index = manager.IndexToNode(index)
                route_path.append(node_index)
                previous_index = index
                index = solution.Value(routing.NextVar(index))
                route_distance += routing.GetArcCostForVehicle(previous_index, index, vehicle_id) / 1000.0
            
            # Add end node if return_full_routes is True
            if return_full_routes:
                end_node = manager.IndexToNode(index)
                route_path.append(end_node)
            
            # Convert indexing back if needed
            external_path = convert_indexing(route_path, indexing, to_internal=False)
            
            # Calculate route load
            for node_idx in route_path:
                route_load += demands[node_idx]
            
            routes.append({
                "vehicle": vehicle_id + 1,  # 1-based vehicle IDs
                "path": external_path,
                "distance": route_distance,
                "load": route_load
            })
            
            total_distance += route_distance
            total_load += route_load
        
        metrics = {
            "solve_time_seconds": time.time() - start_time,
            "search_parameters": {
                "first_solution_strategy": first_solution_strategy,
                "local_search_metaheuristic": local_search_metaheuristic,
                "random_seed": random_seed,
                "max_time_seconds": max_time_seconds
            }
        }
        
        return jsonify({
            "total_distance": total_distance,
            "total_load": total_load,
            "vehicle_number": vehicle_number,
            "routes": routes,
            "status": "ok",
            "metrics": metrics
        })
        
    except VRPInputError as e:
        logger.warning(f"Input validation error: {str(e)}")
        return jsonify({"error": str(e)}), 400
    except Exception as e:
        logger.error(f"Internal server error: {str(e)}")
        return jsonify({"error": "Internal server error"}), 500

if __name__ == '__main__':
    port = int(os.environ.get('PORT', 8080))
    app.run(host='0.0.0.0', port=port, debug=False)