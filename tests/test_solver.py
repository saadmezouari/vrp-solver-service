
import pytest
import json
from solver_api import app

@pytest.fixture
def client():
    app.config['TESTING'] = True
    with app.test_client() as client:
        yield client

def test_health_endpoint(client):
    """Test health endpoint"""
    response = client.get('/healthz')
    assert response.status_code == 200
    data = json.loads(response.data)
    assert data['status'] == 'ok'
    assert 'version' in data

def test_trivial_3_node_example(client):
    """Test trivial 3-node VRP with 2 vehicles"""
    request_data = {
        "distance_matrix": [
            [0, 10, 15],
            [10, 0, 20],
            [15, 20, 0]
        ],
        "vehicle_number": 2,
        "vehicle_capacity": 50,
        "depot_index": 0,
        "clients": [
            {"id": 0, "demand": 0},
            {"id": 1, "demand": 10},
            {"id": 2, "demand": 15}
        ],
        "max_time_seconds": 5,
        "random_seed": 42
    }
    
    response = client.post('/solve_vrp', json=request_data)
    assert response.status_code == 200
    
    data = json.loads(response.data)
    assert data['status'] == 'ok'
    assert data['total_distance'] > 0
    assert len(data['routes']) == 2
    
    # Check that all nodes are visited exactly once (excluding depot returns)
    visited_nodes = set()
    for route in data['routes']:
        # Skip depot at start and end for counting unique visits
        path = route['path']
        if len(path) > 2:  # If route has more than just depot->depot
            for node in path[1:-1]:  # Exclude start and end depot
                visited_nodes.add(node)
    
    # All non-depot nodes should be visited
    assert visited_nodes == {1, 2}

def test_capacity_infeasible(client):
    """Test capacity infeasible case"""
    request_data = {
        "distance_matrix": [
            [0, 10, 15],
            [10, 0, 20],
            [15, 20, 0]
        ],
        "vehicle_number": 1,
        "vehicle_capacity": 10,
        "depot_index": 0,
        "clients": [
            {"id": 0, "demand": 0},
            {"id": 1, "demand": 8},
            {"id": 2, "demand": 7}
        ]
    }
    
    response = client.post('/solve_vrp', json=request_data)
    assert response.status_code == 200
    
    data = json.loads(response.data)
    assert data['status'] == 'infeasible'

def test_time_windows_feasible(client):
    """Test time windows feasibility"""
    request_data = {
        "distance_matrix": [
            [0, 10, 15, 20],
            [10, 0, 35, 25],
            [15, 35, 0, 30],
            [20, 25, 30, 0]
        ],
        "vehicle_number": 2,
        "vehicle_capacity": 50,
        "depot_index": 0,
        "time_window_mode": True,
        "service_times_included": True,
        "clients": [
            {"id": 0, "demand": 0, "service": 0, "tw_start": 0, "tw_end": 1000},
            {"id": 1, "demand": 10, "service": 5, "tw_start": 10, "tw_end": 100},
            {"id": 2, "demand": 15, "service": 10, "tw_start": 20, "tw_end": 100},
            {"id": 3, "demand": 20, "service": 8, "tw_start": 15, "tw_end": 100}
        ],
        "max_time_seconds": 5,
        "random_seed": 42
    }
    
    response = client.post('/solve_vrp', json=request_data)
    assert response.status_code == 200
    
    data = json.loads(response.data)
    # Should either find a solution or be infeasible, but not crash
    assert data['status'] in ['ok', 'infeasible']

def test_validation_errors(client):
    """Test input validation"""
    # Test missing required field
    request_data = {
        "vehicle_number": 2,
        "vehicle_capacity": 50
    }
    
    response = client.post('/solve_vrp', json=request_data)
    assert response.status_code == 400
    data = json.loads(response.data)
    assert 'error' in data

def test_one_based_indexing(client):
    """Test one-based indexing"""
    request_data = {
        "distance_matrix": [
            [0, 10, 15],
            [10, 0, 20],
            [15, 20, 0]
        ],
        "vehicle_number": 1,
        "vehicle_capacity": 50,
        "depot_index": 1,
        "indexing": "one",
        "clients": [
            {"id": 1, "demand": 0},
            {"id": 2, "demand": 10},
            {"id": 3, "demand": 15}
        ]
    }
    
    response = client.post('/solve_vrp', json=request_data)
    assert response.status_code == 200
    
    data = json.loads(response.data)
    assert data['status'] == 'ok'
    
    # Check that output uses one-based indexing
    route = data['routes'][0]
    assert all(node >= 1 for node in route['path'])