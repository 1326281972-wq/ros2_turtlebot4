"""The autonomous mission order, independent of ROS I/O."""

from patrol_config import Waypoint


def execute(mission, robot, report):
    summary = {"result": "incomplete", "visited": [], "doors": {}, "finished": False}
    try:
        robot.prepare(mission.start)
        pending = []
        for stop in mission.stops[:-1]:
            if not robot.go(stop):
                report.event("route_blocked", waypoint=stop.name)
                return summary
            summary["visited"].append(stop.name)
            if not stop.door:
                continue
            door = mission.doors[stop.door]
            result = robot.observe(door, stop.name)
            if result["state"] == "unknown" and door.alternate:
                alternate = Waypoint(f"{door.name}-备用", door.alternate, door.name)
                report.event("door_recheck", door=door.name, waypoint=alternate.name)
                if robot.go(alternate):
                    result = robot.observe(door, alternate.name)
            summary["doors"][door.name] = result
            if result["state"] == "unknown":
                pending.append((door, stop.pose))

        for door, primary in pending:
            revisit = Waypoint(f"{door.name}-回程复查", door.alternate or primary, door.name)
            report.event("door_revisit", door=door.name, waypoint=revisit.name)
            if robot.go(revisit):
                summary["doors"][door.name] = robot.observe(door, revisit.name)

        summary["finished"] = robot.go(mission.stops[-1])
        if summary["finished"] and all(summary["doors"].get(name, {}).get("state") in {"open", "closed", "ajar"}
                                       for name in mission.doors):
            summary["result"] = "complete"
        return summary
    except (RuntimeError, KeyboardInterrupt) as error:
        report.event("mission_aborted", reason=str(error) or "巡检进程中断")
        summary["reason"] = str(error) or "巡检进程中断"
        return summary
    finally:
        try:
            robot.stop()
        finally:
            report.finish(summary)
