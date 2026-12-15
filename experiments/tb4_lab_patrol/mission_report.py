"""Persist progress during a mission and finish with a human-readable summary."""

from datetime import datetime
import json
from pathlib import Path
from zoneinfo import ZoneInfo


MESSAGES = {
    "ready": "自检通过", "depart": "前往路点", "arrived": "到达路点", "person_wait": "发现人员，停车等待",
    "sensor_wait": "感知条件不足，停车等待", "resumed": "确认可通行，继续原目标", "door_result": "门状态",
    "door_recheck": "切换备用观察点", "door_revisit": "回程复查", "route_blocked": "路线受阻",
    "nav_failed": "导航失败", "wait_failed": "停等未解除", "mission_aborted": "任务中止", "report_complete": "报告已保存",
    "camera_restart": "重启相机管线",
}
STATES = {"open": "开启", "closed": "关闭", "ajar": "半开", "unknown": "无法确认"}


class Report:
    def __init__(self, directory, broadcast=None):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.broadcast = broadcast
        self.events = []

    def event(self, kind, **fields):
        row = {"time": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds"), "event": kind, **fields}
        self.events.append(row)
        with (self.directory / "events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(row, ensure_ascii=False) + "\n")
        brief = " ".join(str(fields[key]) for key in ("waypoint", "door", "reason") if fields.get(key))
        if fields.get("state") in STATES:
            brief += " " + STATES[fields["state"]]
        print(f"{row['time']} {MESSAGES.get(kind, kind)} {brief.strip()}", flush=True)
        print("TB4_EVENT " + json.dumps(row, ensure_ascii=False), flush=True)
        if self.broadcast:
            self.broadcast(row)

    def finish(self, summary):
        summary = dict(summary)
        waits = [item["duration_seconds"] for item in self.events
                 if item["event"] in {"resumed", "wait_failed"} and item.get("wait_reason") == "person"]
        summary["person_stops"] = sum(item["event"] == "person_wait" for item in self.events)
        summary["person_wait_seconds"] = round(sum(waits), 2)
        result = "巡检完成" if summary["result"] == "complete" else "巡检未完成"
        lines = [result, "", "已到达路点  " + (" → ".join(summary["visited"]) or "无"),
                 f"已到终点  {'是' if summary['finished'] else '否'}",
                 f"人员停车  {summary['person_stops']} 次，累计 {summary['person_wait_seconds']:.1f} 秒", ""]
        for door in ("D1", "D2"):
            outcome = summary["doors"].get(door, {})
            state = STATES.get(outcome.get("state"), "未检查")
            if outcome.get("method"):
                state += f"  [{outcome['method']}]"
            lines.append(f"{door}  {state}  {outcome.get('evidence_file', '')}".rstrip())
        reason = summary.get("reason")
        if reason:
            lines.extend(["", reason])
        (self.directory / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        (self.directory / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.event("report_complete", reason=result, report=str(self.directory))
