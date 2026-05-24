import pytest
from equilibriumgate.primitives import (
    Constraint,
    Node,
    Member,
    OrphanedNodeError,
    IsolatedNodeError,
    KinematicInstabilityError,
    DuplicateNodeError,
)
from equilibriumgate.preflight import (
    validate_graph_integrity,
    validate_kinematic_stability,
    validate_node_uniqueness,
)

def test_graph_integrity_success():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="C", x=1.5, y=2.0, constraint=Constraint.FREE),
    ]
    members = [
        Member(member_id="M1", node_start="A", node_end="B", profile="P1"),
        Member(member_id="M2", node_start="B", node_end="C", profile="P1"),
        Member(member_id="M3", node_start="C", node_end="A", profile="P1"),
    ]
    validate_graph_integrity(nodes, members)

def test_graph_integrity_orphaned_node():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.ROLLER),
    ]
    members = [
        Member(member_id="M1", node_start="A", node_end="B", profile="P1"),
        Member(member_id="M2", node_start="B", node_end="C", profile="P1"),
    ]

    with pytest.raises(OrphanedNodeError) as exc_info:
        validate_graph_integrity(nodes, members)
    assert "references non-existent end node 'C'" in str(exc_info.value)

def test_graph_integrity_isolated_node():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="C", x=1.5, y=2.0, constraint=Constraint.FREE),
    ]
    members = [
        Member(member_id="M1", node_start="A", node_end="B", profile="P1"),
    ]

    with pytest.raises(IsolatedNodeError) as exc_info:
        validate_graph_integrity(nodes, members)
    assert "Node 'C' is defined but is not connected to any members" in str(exc_info.value)

def test_kinematic_stability_success():
    nodes_stable_1 = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.ROLLER),
    ]
    validate_kinematic_stability(nodes_stable_1)

    nodes_stable_2 = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.PINNED),
    ]
    validate_kinematic_stability(nodes_stable_2)

def test_kinematic_stability_failure():
    nodes_unstable_1 = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.PINNED),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.FREE),
    ]
    with pytest.raises(KinematicInstabilityError) as exc_info:
        validate_kinematic_stability(nodes_unstable_1)
    assert "total support reaction restrictions (2) < 3" in str(exc_info.value)

    nodes_unstable_2 = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.ROLLER),
        Node(node_id="B", x=3.0, y=0.0, constraint=Constraint.ROLLER),
    ]
    with pytest.raises(KinematicInstabilityError) as exc_info:
        validate_kinematic_stability(nodes_unstable_2)
    assert "total support reaction restrictions (2) < 3" in str(exc_info.value)

def test_node_uniqueness_success():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.FREE),
        Node(node_id="B", x=0.0002, y=0.0, constraint=Constraint.FREE),
    ]
    validate_node_uniqueness(nodes, tolerance=1e-4)

def test_node_uniqueness_failure():
    nodes = [
        Node(node_id="A", x=0.0, y=0.0, constraint=Constraint.FREE),
        Node(node_id="B", x=0.00005, y=0.0, constraint=Constraint.FREE),
    ]

    with pytest.raises(DuplicateNodeError) as exc_info:
        validate_node_uniqueness(nodes, tolerance=1e-4)
    assert "duplicate spatial coordinates" in str(exc_info.value)
