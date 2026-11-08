"""World state (Module 3): what each robot is told about the world, as symbols, not raw sensor data.

Everything except world_state_node.py is pure Python (no ROS), tested in a plain venv:

  locate.py      pose -> WorldState.at (a node, or the edge "a->b" being driven)
  sectors.py     LaserScan ranges -> clear / near / blocked per sector
  perception.py  the world's actors (people, boxes) -> what each robot perceives
  blocked.py     which graph edges are blocked, and when that changes
  state.py       all of the above for the whole team, once per tick
"""
