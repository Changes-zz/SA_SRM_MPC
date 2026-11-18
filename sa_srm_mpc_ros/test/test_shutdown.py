"""Ctrl-C should cleanly destroy each ROS node even if rclpy already shut down."""
import pytest
pytest.importorskip('rclpy')
from sa_srm_mpc_ros import node, odom_tf, obstacle_prediction_node


@pytest.mark.parametrize('module,constructor', [
    (node, 'SafeMPC'), (odom_tf, 'OdomTF'), (obstacle_prediction_node, 'PredictionNode')])
def test_sigint_cleans_up_without_repeated_shutdown(monkeypatch, module, constructor):
    events = []
    class FakeNode:
        def destroy_node(self):
            events.append('destroy')
    def interrupt(_):
        raise KeyboardInterrupt
    monkeypatch.setattr(module.rclpy, 'init', lambda **kwargs: events.append('init'))
    monkeypatch.setattr(module.rclpy, 'spin', interrupt)
    monkeypatch.setattr(module.rclpy, 'try_shutdown', lambda: events.append('try_shutdown'))
    monkeypatch.setattr(module, constructor, FakeNode)
    module.main()
    assert events == ['init', 'destroy', 'try_shutdown']
