"""Stamped navigation status for the separate attended hardware bridge.

Includes the global-route/waypoint watchdog and goal-shift gate.
"""
def snapshot(core, mode, use_sim_time, instance, sequence, stamp_ns, wall):
    data = core.status(wall)
    route_ready = (
        data['ready'] and data['localized'] and core.goal is not None
        and core.route_ready(wall)
    )
    data.update(control_contract='p9nav-attended-v1', mode=mode, use_sim_time=use_sim_time,
                node_instance_id=instance, status_sequence=sequence, created_stamp_ns=stamp_ns,
                goal_id=core.goal_gate_ns, route_command_ready=bool(route_ready))
    return data
