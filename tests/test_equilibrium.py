import pytest
from equilibriumgate.primitives import (
    Constraint,
    Node,
    Force,
    OrphanedNodeError,
    KinematicInstabilityError,
)
from equilibriumgate.equilibrium import (
    select_pivot_node,
    check_equilibrium,
    evaluate_assembly,
)

def test_select_pivot_node_priority():
    node_a = Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.ROLLER)
    node_b = Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.PINNED)
    node_c = Node(node_id="C", x=6.0, y=0.0, constraint=Constraint.ROLLER)
    node_d = Node(node_id="D", x=1.5, y=2.0, constraint=Constraint.FREE)

    # 1. Pinned joint B is selected over rollers A and C
    nodes = [node_a, node_b, node_c, node_d]
    assert select_pivot_node(nodes).node_id == "B"

    # 2. If multiple PINNED supports, choose the first alphabetically (B over E)
    node_e = Node(node_id="E", x=1.0, y=-1.0, constraint=Constraint.PINNED)
    nodes_with_two_pinned = [node_e, node_b, node_a]
    assert select_pivot_node(nodes_with_two_pinned).node_id == "B"

    # 3. If only rollers, choose first alphabetically (A over C)
    nodes_only_rollers = [node_c, node_a, node_d]
    assert select_pivot_node(nodes_only_rollers).node_id == "A"

    # 4. If no support nodes, raise KinematicInstabilityError
    nodes_no_support = [node_d]
    with pytest.raises(KinematicInstabilityError) as exc_info:
        select_pivot_node(nodes_no_support)
    assert "No support nodes defined" in str(exc_info.value)

def test_check_equilibrium_perfect_state():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=4.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="C", x=2.0, y=0.0, constraint=Constraint.FREE),
    ]

    forces = [
        Force(node_id="C", fx=0.0, fy=-1000.0),
        Force(node_id="A", fx=0.0, fy=500.0),
        Force(node_id="B", fx=0.0, fy=500.0),
    ]

    report = check_equilibrium(nodes, forces)
    assert report.is_equilibrium is True
    assert pytest.approx(report.rx_residual) == 0.0
    assert pytest.approx(report.ry_residual) == 0.0
    assert pytest.approx(report.moment_residual) == 0.0
    assert report.pivot_node_id == "A"

def test_check_equilibrium_imbalanced_state():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=4.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="C", x=2.0, y=0.0, constraint=Constraint.FREE),
    ]

    forces = [
        Force(node_id="C", fx=0.0, fy=-1000.0),
        Force(node_id="A", fx=0.0, fy=400.0),
        Force(node_id="B", fx=0.0, fy=400.0),
    ]

    report = check_equilibrium(nodes, forces)
    assert report.is_equilibrium is False
    assert pytest.approx(report.rx_residual) == 0.0
    assert pytest.approx(report.ry_residual) == -200.0
    assert pytest.approx(report.moment_residual) == -400.0

def test_check_equilibrium_orphaned_force():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
    ]
    forces = [
        Force(node_id="X", fx=100.0, fy=0.0),
    ]

    with pytest.raises(OrphanedNodeError) as exc_info:
        check_equilibrium(nodes, forces)
    assert "Force acts on non-existent node 'X'" in str(exc_info.value)

def test_evaluate_assembly_integration():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=4.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="C", x=2.0, y=2.0, constraint=Constraint.FREE)
    ]
    forces = [
        Force(node_id="C", fx=0.0, fy=-1000.0),
        Force(node_id="A", fx=0.0, fy=500.0),
        Force(node_id="B", fx=0.0, fy=500.0)
    ]
    report = evaluate_assembly(nodes, forces)
    assert report.is_equilibrium is True
    assert report.pivot_node_id == "A"
