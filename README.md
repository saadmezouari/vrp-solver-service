# VRP Solver Service

A production-ready HTTP API for solving Vehicle Routing Problems using Google OR-Tools.

## Features

- Capacitated VRP (CVRP)
- Time Windows (VRPTW)
- Multiple solution strategies
- Deterministic results
- RESTful JSON API
- Docker support

## Quick Start

### Local Development

```bash
# Install dependencies
pip install -r requirements.txt

# Run locally
python solver_api.py

# Or with gunicorn
gunicorn --bind 0.0.0.0:8080 solver_api:app