"""
EquilibriumGate core equilibrium solver.
Computes force and moment residuals to audit structural assemblies
against planar vector equilibrium laws (sum of Fx = 0, sum of Fy = 0, sum of M = 0).
"""

from equilibriumgate.primitives import (
    Node,
    Force,
    Member,
    Constraint,
    EquilibriumReport,
    KinematicInstabilityError,
    OrphanedNodeError,
)
from equilibriumgate.preflight import (
    validate_node_uniqueness,
    validate_kinematic_stability,
    validate_graph_integrity,
)

def select_pivot_node(nodes: list[Node]) -> Node:
    """
    Selects a default pivot node for rotation calculations using a deterministic priority:
    1. Sorts all support joints (PINNED or ROLLER) alphabetically by their node_id.
    2. Selects the first PINNED support.
    3. Falls back to the first ROLLER support if no PINNED supports exist.
    """
    supports = [n for n in nodes if n.constraint in (Constraint.PINNED, Constraint.ROLLER)]
    if not supports:
        raise KinematicInstabilityError("No support nodes defined in the assembly.")

    supports.sort(key=lambda n: n.node_id)

    for node in supports:
        if node.constraint == Constraint.PINNED:
            return node

    return supports[0]

def check_equilibrium(
    nodes: list[Node], forces: list[Force], tolerance: float = 1e-3
) -> EquilibriumReport:
    """
    Audits a structural assembly against global force and moment equilibrium laws.
    Sums all applied external loads and support reaction forces.
    """
    rx_residual = 0.0
    ry_residual = 0.0
    moment_residual = 0.0

    node_map = {n.node_id for n in nodes}
    nodes_coords = {n.node_id: n for n in nodes}

    pivot_node = select_pivot_node(nodes)

    for force in forces:
        rx_residual += force.fx
        ry_residual += force.fy

        if force.node_id not in node_map:
            raise OrphanedNodeError(
                f"Force acts on non-existent node '{force.node_id}'."
            )
        force_node = nodes_coords[force.node_id]

        # Calculate lever arm: r = force_node - pivot_node
        rx = force_node.x - pivot_node.x
        ry = force_node.y - pivot_node.y

        # Scalar cross product in 2D: M = rx * fy - ry * fx
        moment_residual += rx * force.fy - ry * force.fx

    is_equilibrium = (
        abs(rx_residual) < tolerance
        and abs(ry_residual) < tolerance
        and abs(moment_residual) < tolerance
    )

    return EquilibriumReport(
        is_equilibrium=is_equilibrium,
        rx_residual=rx_residual,
        ry_residual=ry_residual,
        moment_residual=moment_residual,
        pivot_node_id=pivot_node.node_id,
        tolerance_used=tolerance,
    )

def evaluate_assembly(
    nodes: list[Node], forces: list[Force], tolerance: float = 1e-3
) -> EquilibriumReport:
    """
    Unified validation kernel entry point.
    Executes topological checks and computes structural equilibrium residuals.
    """
    # 1. Topological / geometric sanity guards
    validate_node_uniqueness(nodes)
    validate_kinematic_stability(nodes)

    # Dynamic graph integrity check using sequentially connected auto-members
    members = []
    if len(nodes) > 1:
        for i in range(len(nodes) - 1):
            members.append(
                Member(
                    member_id=f"M_auto_{i}",
                    node_start=nodes[i].node_id,
                    node_end=nodes[i + 1].node_id,
                    profile="AUTO_GENERATED",
                )
            )
    validate_graph_integrity(nodes, members)

    # 2. Physics solver validation
    return check_equilibrium(nodes, forces, tolerance)
