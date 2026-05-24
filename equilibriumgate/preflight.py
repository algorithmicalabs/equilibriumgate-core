"""
EquilibriumGate core preflight checks.
Performs topological, graph-theoretic, and boundary condition sanity checks
on structural assemblies before execution of physical calculations.
"""

import math
from equilibriumgate.primitives import (
    Node,
    Member,
    Constraint,
    OrphanedNodeError,
    IsolatedNodeError,
    KinematicInstabilityError,
    DuplicateNodeError,
)

def validate_graph_integrity(nodes: list[Node], members: list[Member]) -> None:
    """
    Validates structural topology connections.
    - Ensures that every member points to existing start/end node definitions.
    - Ensures that every defined node is connected to at least one structural member.
    """
    node_ids = {n.node_id for n in nodes}
    connected_node_ids = set()

    for member in members:
        if member.node_start not in node_ids:
            raise OrphanedNodeError(
                f"Member '{member.member_id}' references non-existent start node '{member.node_start}'."
            )
        if member.node_end not in node_ids:
            raise OrphanedNodeError(
                f"Member '{member.member_id}' references non-existent end node '{member.node_end}'."
            )
        connected_node_ids.add(member.node_start)
        connected_node_ids.add(member.node_end)

    for node in nodes:
        if node.node_id not in connected_node_ids:
            raise IsolatedNodeError(
                f"Node '{node.node_id}' is defined but is not connected to any members."
            )

def validate_kinematic_stability(nodes: list[Node]) -> None:
    """
    Evaluates basic degree of freedom constraints against rigid body translation
    and rotation in 2D planar space.
    Structure is kinematically unstable if total reaction restrictions < 3.
    """
    reaction_count = 0
    for node in nodes:
        if node.constraint == Constraint.PINNED:
            reaction_count += 2
        elif node.constraint == Constraint.ROLLER:
            reaction_count += 1

    if reaction_count < 3:
        raise KinematicInstabilityError(
            f"Kinematically unstable assembly: total support reaction restrictions ({reaction_count}) < 3."
        )

def validate_node_uniqueness(nodes: list[Node], tolerance: float = 1e-4) -> None:
    """
    Enforces distinct spatial coordinates for all nodes in the assembly.
    Uses spatial tolerance to find duplicate coordinates.
    """
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            node_a = nodes[i]
            node_b = nodes[j]
            dist = math.sqrt((node_a.x - node_b.x) ** 2 + (node_a.y - node_b.y) ** 2)
            if dist < tolerance:
                raise DuplicateNodeError(
                    f"Nodes '{node_a.node_id}' and '{node_b.node_id}' share duplicate spatial "
                    f"coordinates: distance ({dist:.6f} m) is less than tolerance ({tolerance} m)."
                )
